#!/usr/bin/env python3
"""Measure linear and angular duty/speed curves against a local map."""

import json
import math
import os
import statistics
import sys
import threading
from collections import deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Empty, Float32, Float64, Int32, String
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker


DEFAULT_LINEAR_DUTIES = '0.1,-0.1,0.2,-0.2,0.4,-0.4,0.6,-0.6,0.8,-0.8,1.0,-1.0'
DEFAULT_ANGULAR_DUTIES = '0.15,-0.15,0.25,-0.25,0.4,-0.4,0.5,-0.5,0.65,-0.65,1.0,-1.0'


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def slew(current, target, accel_step, decel_step):
    if current * target < 0.0:
        target = 0.0
    step = decel_step if abs(target) < abs(current) else accel_step
    delta = target - current
    if abs(delta) <= step:
        return target
    return current + math.copysign(step, delta)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def median(values):
    return statistics.median(values) if values else 0.0


def trend(samples):
    if len(samples) < 2:
        return 0.0
    t_mean = sum(sample[0] for sample in samples) / len(samples)
    v_mean = sum(sample[1] for sample in samples) / len(samples)
    denominator = sum((sample[0] - t_mean) ** 2 for sample in samples)
    if denominator < 1e-9:
        return 0.0
    return sum((t - t_mean) * (v - v_mean) for t, v in samples) / denominator


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DriveCalibrator(Node):
    def __init__(self):
        super().__init__('drive_calibrator')
        self.declare_parameter('output_path', 'calibration/drive.json')
        self.declare_parameter('duties', DEFAULT_LINEAR_DUTIES)
        self.declare_parameter('angular_duties', DEFAULT_ANGULAR_DUTIES)
        self.declare_parameter('require_warmup', True)
        self.declare_parameter('auto_push', False)
        self.declare_parameter('simulated', True)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('min_keyframes', 2)
        self.declare_parameter('sim_push_distance', 5.5)
        self.declare_parameter('sim_push_speed', 0.65)
        self.declare_parameter('static_time', 2.5)
        self.declare_parameter('run_time', 2.0)
        self.declare_parameter('hold_time', 1.5)
        self.declare_parameter('stop_time', 2.5)
        self.declare_parameter('imu_accel_sign', 1.0)
        self.declare_parameter('max_segment_distance', 20.0)
        self.declare_parameter('halving_iterations', -1)
        self.declare_parameter('max_segment_angle', math.tau)
        self.declare_parameter('max_on_time', 5.0)
        self.declare_parameter('linear_max_on_time', 4.0)
        self.declare_parameter('angular_max_on_time', 3.0)
        self.declare_parameter('workbench_phase', '')
        self.declare_parameter('duty_limit', 0.60)
        self.declare_parameter('linear_accel_rate', 0.35)
        self.declare_parameter('angular_accel_rate', 0.22)
        self.declare_parameter('decel_rate', 0.90)
        self.workbench_phase = self.get_parameter('workbench_phase').value
        self.duty_limit = self.get_parameter('duty_limit').value
        self.linear_accel_rate = float(self.get_parameter('linear_accel_rate').value)
        self.angular_accel_rate = float(self.get_parameter('angular_accel_rate').value)
        self.decel_rate = float(self.get_parameter('decel_rate').value)
        self.iterations = self.get_parameter('halving_iterations').value
        self.max_segment_angle = self.get_parameter('max_segment_angle').value
        self.max_on_time = self.get_parameter('max_on_time').value
        self.linear_max_on_time = float(self.get_parameter('linear_max_on_time').value)
        self.angular_max_on_time = float(self.get_parameter('angular_max_on_time').value)
        if not -1 <= self.iterations <= 10 or any(
                not math.isfinite(v) or v <= 0 for v in (
                    self.max_segment_angle, self.max_on_time,
                    self.linear_max_on_time, self.angular_max_on_time,
                    self.linear_accel_rate, self.angular_accel_rate, self.decel_rate)):
            raise ValueError('invalid experiment limits or number of halvings')
        self.declare_parameter('max_lateral_error', 0.75)
        self.declare_parameter('reverse_origin_margin', 2.0)
        self.declare_parameter('safety_stop_distance', 0.50)
        self.declare_parameter('safety_time_to_collision', 0.45)
        self.declare_parameter('safety_side_margin', 0.15)
        self.declare_parameter('safety_min_points', 4)
        self.declare_parameter('safety_deceleration', 4.0)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('use_scan_left', True)
        self.declare_parameter('use_scan_right', False)

        self.output_path = os.path.abspath(self.get_parameter('output_path').value)
        linear = [float(value.strip()) for value in
                  self.get_parameter('duties').value.split(',') if value.strip()]
        angular = [float(value.strip()) for value in
                   self.get_parameter('angular_duties').value.split(',') if value.strip()]
        self.sequence = [('linear', duty) for duty in linear]
        self.sequence += [('angular', duty) for duty in angular]
        if self.iterations >= 0:
            if self.workbench_phase:
                self.sequence = [(self.workbench_phase, 2.0 ** -index)
                                 for index in range(0, self.iterations + 1)]
            else:
                self.sequence = [(kind, sign * 2.0 ** -index)
                                 for kind in ('linear', 'angular')
                                 for index in range(self.iterations, -1, -1) for sign in (1, -1)]
        if self.workbench_phase:
            if self.workbench_phase not in ('linear', 'angular', 'manual') or not 0.001 <= self.duty_limit <= 1.0:
                raise ValueError('invalid workbench calibration phase or duty limit')
            if self.workbench_phase == 'manual':
                self.sequence = []
            else:
                # ESP32 has one count per 0.001 duty. Merge repeated or zero commands.
                self.sequence = list(dict.fromkeys((kind, round(duty * self.duty_limit, 3))
                                     for kind, duty in self.sequence if kind == self.workbench_phase
                                     and round(duty * self.duty_limit, 3)))
        self.require_warmup = bool(self.get_parameter('require_warmup').value)
        self.simulated = bool(self.get_parameter('simulated').value)
        self.auto_push = self.simulated and bool(self.get_parameter('auto_push').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.min_keyframes = max(1, int(self.get_parameter('min_keyframes').value))
        self.sim_push_speed = clamp(float(self.get_parameter('sim_push_speed').value), 0.2, 1.2)
        self.static_time = float(self.get_parameter('static_time').value)
        self.run_time = float(self.get_parameter('run_time').value)
        self.hold_time = float(self.get_parameter('hold_time').value)
        self.stop_time = float(self.get_parameter('stop_time').value)
        self.imu_accel_sign = float(self.get_parameter('imu_accel_sign').value)
        self.max_segment_distance = float(self.get_parameter('max_segment_distance').value)
        self.max_lateral_error = float(self.get_parameter('max_lateral_error').value)
        self.reverse_origin_margin = max(0.8, float(self.get_parameter('reverse_origin_margin').value))
        self.safety_stop_distance = float(self.get_parameter('safety_stop_distance').value)
        self.safety_time_to_collision = float(self.get_parameter('safety_time_to_collision').value)
        self.safety_side_margin = float(self.get_parameter('safety_side_margin').value)
        self.safety_min_points = int(self.get_parameter('safety_min_points').value)
        self.safety_deceleration = float(self.get_parameter('safety_deceleration').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.use_scan_left = bool(self.get_parameter('use_scan_left').value)
        self.use_scan_right = bool(self.get_parameter('use_scan_right').value)
        if not 0.15 <= self.max_lateral_error <= 3.0 or not 0.10 <= self.safety_stop_distance <= 5.0:
            raise ValueError('invalid lateral or safety stop distance')
        if not 0.0 <= self.safety_time_to_collision <= 3.0 or not 0.0 <= self.safety_side_margin <= 2.0:
            raise ValueError('invalid TTC or side safety margin')
        if not 1 <= self.safety_min_points <= 100 or self.safety_deceleration <= 0.0:
            raise ValueError('invalid safety_min_points or safety_deceleration')
        requested_push = float(self.get_parameter('sim_push_distance').value)
        self.sim_push_distance = max(1.2, requested_push)
        if self.iterations < 0:
            self.sim_push_distance = min(self.sim_push_distance, max(1.2, self.max_segment_distance * 0.75))
        if self.max_segment_distance <= 0.5:
            raise ValueError('max_segment_distance must be greater than 0.5 m')
        if self.workbench_phase != 'manual' and (not self.sequence or any(not 0 < abs(duty) <= 1.0 for _, duty in self.sequence)):
            raise ValueError('duties must contain values in [-1, 1], excluding zero')

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pwm = self.create_publisher(Twist, '/pwm', qos)
        self.push_pub = self.create_publisher(Twist, '/vehicle/push_cmd', qos)
        self.status_pub = self.create_publisher(Marker, '/vehicle/calibration_status', qos)
        self.state_pub = self.create_publisher(String, '/vehicle/calibration_state', qos)
        self.calibration_brake = (self.create_publisher(Empty, '/vehicle/calibration_brake', 1)
                                  if self.workbench_phase else None)

        self.coast_client = self.create_client(SetBool, '/vehicle/coast')
        self.freeze_client = self.create_client(SetBool, '/ndt/freeze_map')
        self.start_srv = self.create_service(
            Trigger, '/vehicle/calibration/start', self._on_start_service)
        self.sim_push_srv = self.create_service(
            Trigger, '/vehicle/calibration/sim_push', self._on_sim_push_service)

        self.create_subscription(Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)
        if self.workbench_phase:
            self.scan_stamps = {}
        else:
            self.create_subscription(LaserScan, '/scan_left', self._on_scan, qos_profile_sensor_data)
            if self.simulated:
                self.create_subscription(LaserScan, '/scan_right', self._on_scan, qos_profile_sensor_data)
            self.scan_stamps = dict.fromkeys(('left', 'right') if self.simulated else ('left',))
        self.scan_points = {}
        self.create_subscription(Int32, '/ndt/keyframes', self._on_keyframes, qos)
        self.create_subscription(Int32, '/ndt/map_points', self._on_map_points, qos)
        self.create_subscription(String, '/ndt/health', self._on_ndt_health, qos)
        self.create_subscription(String, '/ndt/map_state', self._on_map_state, qos)
        self.create_subscription(Float32, '/ndt/transform_probability', self._on_ndt_tp, qos)
        self.create_subscription(String, '/vehicle/motor_state', self._on_motor_state, qos)
        self.create_subscription(Bool, '/vehicle/stop_latched', self._on_stop_latched, qos)

        self.scan_distances = dict.fromkeys(self.scan_stamps, math.inf)
        self.scan_sectors = (math.inf, math.inf, math.inf)
        self.obstacle_distance = math.inf
        self.ndt_keyframes = 0
        self.ndt_map_points = 0
        self.ndt_health = 'waiting'
        self.ndt_map_state = 'empty'
        self.ndt_tp = 0.0
        self.motor_state = 'BRAKE'
        self.latest_lidar_pose = None
        self.latest_ekf_pose = None
        self.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance',
                                 lambda msg: setattr(self, 'latest_lidar_pose', msg), qos)
        self.create_subscription(Odometry, '/ekf/odom',
                                 lambda msg: setattr(self, 'latest_ekf_pose', msg), qos)

        self.state = 'wait_tf'
        self.hint = '等待定位与障碍扫描…'
        self.state_start_ns = None
        self.last_estimate_ns = None
        self.last_tf_ns = None
        self.raw_x = 0.0
        self.raw_y = 0.0
        self.raw_yaw = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.yaw0 = None
        self.warmup_x0 = 0.0
        self.warmup_y0 = 0.0
        self.warmup_yaw0 = 0.0
        self.visited_xy = []
        self.push_path_m = 0.0
        self.explored_back_m = 0.0
        self.explored_front_m = 0.0
        self.sim_push_phase = None
        self.sim_push_phase_ns = None
        self.pending_future = None
        self.pending_deadline_ns = None
        self.stdin_start_requested = False

        self.position = 0.0
        self.lateral = 0.0
        self.start_position = 0.0
        self.start_lateral = 0.0
        self.travel_distance = 0.0
        self.max_lateral_seen = 0.0
        self.pose_history = deque()
        self.last_lidar_yaw = None
        self.lidar_yaw = 0.0
        self.start_lidar_yaw = 0.0
        self.imu_accel = 0.0
        self.imu_wz = 0.0
        self.static_accels = []
        self.accel_bias = 0.0
        self.fused_speed = 0.0
        self.lidar_speed = 0.0
        self.fused_yaw_rate = 0.0
        self.lidar_yaw_rate = 0.0
        self.step_samples = []
        self.experiment_trace = []
        self.samples = []
        self.step_index = 0
        self.exit_code = 0
        self.declare_parameter('wheel_track', 0.30)
        self.declare_parameter('imu_forward_offset', 0.15)
        self.declare_parameter('exit_on_done', True)
        self.wheel_track = float(self.get_parameter('wheel_track').value)
        self.imu_forward_offset = float(self.get_parameter('imu_forward_offset').value)
        if not math.isfinite(self.wheel_track) or self.wheel_track <= 0.0:
            raise ValueError('wheel_track must be positive and finite')
        if not math.isfinite(self.imu_forward_offset):
            raise ValueError('imu_forward_offset must be finite')
        self.exit_on_done = bool(self.get_parameter('exit_on_done').value)
        self.imu_history = deque(maxlen=1000)
        self.static_gyros = []
        self.gyro_bias = 0.0
        self.duty_history = [deque(maxlen=500), deque(maxlen=500)]
        self.brakes = [True, True]
        self.last_sample_ns = None
        self.joy_active = None
        self.base_ok = False
        self.stop_latched = False
        self.base_seen_ns = 0
        self.reposition_target = 0.0
        self.abort_brake_until_ns = 0
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.cmd_stamp_ns = None
        self.confirm_requested = False
        self.await_notice = ''
        self.pending_notice = ''
        self.joy_cal = None
        self.joy_cal_stamp_ns = 0
        self.joy_brake = False
        self.manual_seg = None
        self.manual_segments = []
        self.manual_analysis = None
        self.manual_status = 'warmup'
        self.manual_gyro_samples = deque(maxlen=60)
        if self.workbench_phase:
            self.joy_release_pub = self.create_publisher(Empty, '/joy/release', 1)
            self.create_subscription(Empty, '/joy/confirm', self._on_confirm, 10)
            self.create_subscription(String, '/joy/calibration_state', self._on_joy_cal_state, 10)
            self.create_subscription(Bool, '/joy/active', self._on_joy, 10)
            self.create_subscription(Bool, '/joy/brake', self._on_joy_brake, 10)
            self.create_subscription(Bool, '/vehicle/base_connected', self._on_base, 10)
            self.create_service(Trigger, '/vehicle/calibration/abort', self._on_abort)
            self.create_service(Trigger, '/vehicle/calibration/skip', self._on_skip)
            self.create_service(Trigger, '/vehicle/calibration/complete', self._on_complete)
            self.create_service(Trigger, '/vehicle/calibration/undo', self._on_undo)
            self.create_service(Trigger, '/vehicle/calibration/clear', self._on_clear)
        self.forced_complete = False
        for index, side in enumerate(('left', 'right')):
            self.create_subscription(Float64, '/duty/' + side,
                lambda msg, index=index: self.duty_history[index].append(
                    (self.get_clock().now().nanoseconds, msg.data)), qos)
            self.create_subscription(Bool, '/brake/' + side,
                lambda msg, index=index: self.brakes.__setitem__(index, msg.data), qos)

        if self.require_warmup and not self.auto_start:
            self._start_stdin_watcher()

        self.create_timer(0.02, self._tick)
        self.create_timer(0.2, self._publish_status)
        if self.workbench_phase == 'manual':
            self.hint = '第一步 · 先用 B（普通驾驶）或手推建立局部图，然后点击「确认局部地图」'
            self.get_logger().info('calibration: manual gamepad mode ready')
        else:
            self.get_logger().info(
                'calibration: %d steps (%d linear + %d angular), max linear segment %.2f m'
                % (len(self.sequence), sum(kind == 'linear' for kind, _ in self.sequence),
                   sum(kind == 'angular' for kind, _ in self.sequence), self.max_segment_distance))
            self.get_logger().info(
                'calibration scan input: ' + ('disabled (manual supervision)' if self.workbench_phase else '/scan_left'))

    def _start_stdin_watcher(self):
        if not sys.stdin or not sys.stdin.isatty():
            return

        def watch():
            while rclpy.ok() and self.state in ('wait_tf', 'warmup'):
                try:
                    line = sys.stdin.readline()
                except OSError:
                    return
                if line == '':
                    return
                if self.state == 'warmup':
                    self.stdin_start_requested = True

        threading.Thread(target=watch, daemon=True).start()

    def _publish(self, linear, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pwm.publish(msg)

    def _publish_push(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.push_pub.publish(msg)

    def stop(self):
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.cmd_stamp_ns = None
        if self.calibration_brake is not None:
            self.calibration_brake.publish(Empty())
        self._publish(0.0, 0.0)
        self._publish_push(0.0, 0.0)

    def _publish_ramped(self, linear_target, angular_target, now_ns):
        dt = 0.02 if self.cmd_stamp_ns is None else min(0.1, max(0.0, (now_ns - self.cmd_stamp_ns) * 1e-9))
        self.cmd_stamp_ns = now_ns
        decel_step = self.decel_rate * dt
        self.cmd_linear = slew(self.cmd_linear, linear_target, self.linear_accel_rate * dt, decel_step)
        self.cmd_angular = slew(self.cmd_angular, angular_target, self.angular_accel_rate * dt, decel_step)
        self._publish(self.cmd_linear, self.cmd_angular)

    def _ramp_stop(self, now_ns):
        if self.cmd_linear == 0.0 and self.cmd_angular == 0.0:
            self.stop()
            return
        self._publish_ramped(0.0, 0.0, now_ns)

    def _request_coast_async(self, enable):
        if not self.coast_client.service_is_ready():
            self.coast_client.wait_for_service(timeout_sec=0.2)
        req = SetBool.Request()
        req.data = bool(enable)
        return self.coast_client.call_async(req)

    def _request_freeze_async(self, freeze):
        if not self.freeze_client.service_is_ready():
            self.freeze_client.wait_for_service(timeout_sec=0.2)
        req = SetBool.Request()
        req.data = bool(freeze)
        return self.freeze_client.call_async(req)

    def _on_keyframes(self, msg):
        self.ndt_keyframes = int(msg.data)

    def _on_map_points(self, msg):
        self.ndt_map_points = int(msg.data)

    def _on_ndt_health(self, msg):
        self.ndt_health = msg.data

    def _on_map_state(self, msg):
        self.ndt_map_state = msg.data

    def _on_ndt_tp(self, msg):
        self.ndt_tp = float(msg.data)

    def _on_stop_latched(self, msg):
        self.stop_latched = msg.data
        if msg.data and self.iterations >= 0 and self.state in ('static', 'run', 'hold', 'stop'):
            self._fail('收到急停刹车，标定已中止')

    def _on_joy_brake(self, msg):
        self.joy_brake = bool(msg.data)
        if msg.data and self.state in ('releasing_joy', 'static', 'run', 'hold', 'stop'):
            self._fail('收到手柄刹车，标定已中止')

    def _on_motor_state(self, msg):
        self.motor_state = msg.data

    def _on_confirm(self, _msg):
        if self.state == 'await_a':
            self.confirm_requested = True

    def _enter_await_a(self, now_ns, notice=''):
        self.state = 'await_a'
        self.state_start_ns = now_ns
        self.confirm_requested = False
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.cmd_stamp_ns = None
        self.await_notice = notice

    def _interrupt_step(self, now_ns, reason):
        self.get_logger().warn('calibration step interrupted: %s' % reason)
        self.stop()
        self.experiment_trace = []
        self.step_samples = []
        self._request_freeze_async(False)
        notice = '本档已中断（%s），请重新摆正车头并推顺前轮后按 A 重测' % reason
        if self.joy_active:
            self._enter_await_a(now_ns, notice)
        else:
            self.pending_notice = notice
            self.hint = '本档已中断（%s），正在停稳…' % reason
            self._start_state('cooldown', now_ns)

    def _on_joy(self, msg):
        self.joy_active = msg.data
        if msg.data and self.state in ('locking_map', 'static', 'run', 'hold', 'stop'):
            self._interrupt_step(self.get_clock().now().nanoseconds, '手柄已接管')

    def _on_base(self, msg):
        self.base_ok = msg.data
        self.base_seen_ns = self.get_clock().now().nanoseconds

    def _base_ready(self, now_ns):
        return self.base_ok and now_ns - self.base_seen_ns < 1_500_000_000 and not self.stop_latched

    def _on_abort(self, _request, response):
        if self.state != 'done':
            self._fail('已停止本阶段')
        response.success = True
        return response

    def _on_skip(self, _request, response):
        now_ns = self.get_clock().now().nanoseconds
        if self.state == 'done':
            response.success = False
            response.message = '标定已结束'
            return response
        self.stop()
        self.experiment_trace = []
        self.step_samples = []
        self.get_logger().info('skipping calibration step %d/%d' % (self.step_index + 1, len(self.sequence)))
        self._advance(now_ns, skipped=True)
        response.success = True
        response.message = '已跳过当前档位'
        return response

    def _on_complete(self, _request, response):
        if self.state == 'done':
            response.success = True
            return response
        now_ns = self.get_clock().now().nanoseconds
        self.stop()
        if self.iterations >= 0 and self.step_index < len(self.sequence) and self.experiment_trace:
            self._finish_experiment(*self.sequence[self.step_index], interrupt='manual_finish')
        self.forced_complete = True
        self._save()
        self.hint = '已完成已测档位，结果已保存至 %s' % self.output_path
        self.state = 'done'
        self._publish_status()
        response.success = True
        response.message = '已保存已测档位'
        return response

    def _on_scan(self, msg):
        name = 'left' if msg.header.frame_id == 'scan_left_link' else 'right'
        self.scan_stamps[name] = self.get_clock().now().nanoseconds
        valid = [value for value in msg.ranges
                 if math.isfinite(value) and value >= max(msg.range_min, 0.05)
                 and value <= msg.range_max]
        self.scan_distances[name] = min(valid, default=math.inf)
        self.obstacle_distance = min(self.scan_distances.values())

    def _scans_ready(self, now_ns):
        if self.workbench_phase:
            return True
        if any(stamp is None for stamp in self.scan_stamps.values()):
            return False
        return all(now_ns - stamp <= self.scan_timeout * 1e9
                   for stamp in self.scan_stamps.values())

    def _check_drive_safety(self, now_ns):
        if self.workbench_phase:
            if not self._base_ready(now_ns):
                self._fail('底盘未连接或处于停止状态')
                return False
            return True
        if any(stamp is None for stamp in self.scan_stamps.values()):
            return False
        if any(now_ns - stamp > self.scan_timeout * 1e9
               for stamp in self.scan_stamps.values()):
            self._fail('single-line lidar timed out; emergency brake')
            return False
        speed = max(0.0, self.fused_speed)
        stopping_distance = (self.safety_stop_distance +
                             speed * self.safety_time_to_collision +
                             speed * speed / (2.0 * self.safety_deceleration))
        if self.obstacle_distance <= stopping_distance:
            self._fail('collision risk at %.2f m (limit %.2f m); emergency brake'
                       % (self.obstacle_distance, stopping_distance))
            return False
        if self.ndt_health == 'lost':
            self._fail('NDT localization lost during calibration; emergency brake')
            return False
        return True

    def _can_start_step(self, now_ns):
        if not self._base_ready(now_ns):
            return False, '等待底盘连接或解除停止'
        if self.latest_lidar_pose is None:
            return False, '等待定位位姿'
        return True, 'ok'

    def _can_start_calibration(self, now_ns):
        if self.state != 'warmup':
            return False, '当前不在手推准备阶段（状态：%s）' % self.state
        if not self._scans_ready(now_ns):
            return False, '障碍扫描未就绪或已超时'
        if self.workbench_phase:
            if not self._base_ready(now_ns):
                return False, '等待底盘就绪'
            if self.joy_active is not False:
                return False, '按 START 放行运控'
            self.obstacle_distance = self.scan_sectors[2 if self.workbench_phase == 'angular' else 0]
        clear_limit = self.safety_stop_distance + 0.15
        if self.obstacle_distance <= clear_limit:
            return False, '前方 %.2f m 有障碍，请人员退开跑道后再开始' % self.obstacle_distance
        if self.ndt_health != 'healthy':
            return False, '激光定位尚未稳定'
        if self.ndt_keyframes < self.min_keyframes:
            return False, '请先移动载具建立局部地图（关键帧 %d/%d）' % (self.ndt_keyframes, self.min_keyframes)
        if self.sim_push_phase is not None:
            return False, '仿真手推正在运行，请等待回位停稳'
        if abs(self.lidar_speed) > 0.08 or abs(self.imu_wz) > 0.10:
            return False, '请先将载具完全停稳并摆正车头后再点击开始'
        return True, 'ok'

    def _begin_locking(self, now_ns):
        self.sim_push_phase = None
        self.stop()
        if self.workbench_phase:
            if self.ndt_map_state != 'frozen':
                self._request_freeze_async(True)
            self._lock_runway_origin()
            self.static_gyros.clear()
            self.hint = '正在启动测试…'
            self._start_state('static', now_ns)
            return
        self.pending_future = self._request_coast_async(False)
        self.pending_deadline_ns = now_ns + int(2.5e9)
        self._start_state('locking_coast', now_ns)
        self.hint = '正在恢复电机抱闸并锁定局部地图…'
        self.get_logger().info('warmup complete; switching motor to BRAKE and freezing session map')

    def _on_start_service(self, _request, response):
        now_ns = self.get_clock().now().nanoseconds
        ok, message = self._can_start_calibration(now_ns)
        if not ok:
            self.hint = message
            response.success = False
            response.message = message
            return response
        self._begin_locking(now_ns)
        response.success = True
        response.message = '已锁定局部地图，开始自动油门标定'
        return response

    def _on_sim_push_service(self, _request, response):
        if not self.simulated:
            response.message = '请手推实车建立局部图'
            return response
        now_ns = self.get_clock().now().nanoseconds
        if self.state != 'warmup':
            response.success = False
            response.message = '仅在手推准备阶段可执行仿真手推'
            return response
        if self.sim_push_phase is not None:
            self.sim_push_phase = None
            self._publish_push(0.0, 0.0)
            self.hint = '已停止仿真自动手推，可继续手动推车或锁定开始'
            response.success = True
            response.message = self.hint
            return response
        self._request_coast_async(True)
        self.warmup_x0 = self.raw_x
        self.warmup_y0 = self.raw_y
        self.warmup_yaw0 = self.raw_yaw
        self.sim_push_phase = 'forward'
        self.sim_push_phase_ns = now_ns
        self.hint = '正在仿真自动手推往返（目标 %.1f m）…' % self.sim_push_distance
        self.get_logger().info(
            'starting simulated hand-push %.2f m forward and back' % self.sim_push_distance)
        response.success = True
        response.message = self.hint
        return response

    def _on_joy_cal_state(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict):
            self.joy_cal = data
            self.joy_cal_stamp_ns = self.get_clock().now().nanoseconds

    def _on_undo(self, _request, response):
        if self.workbench_phase != 'manual':
            response.message = 'not in manual calibration mode'
            return response
        self.manual_seg = None
        if not self.manual_segments:
            response.success = False
            response.message = '暂无可撤销的标定段落'
            return response
        removed = self.manual_segments.pop()
        self._manual_analyze()
        self._save_manual()
        self.hint = f'已撤销第 {len(self.manual_segments) + 1} 段（{removed["kind"]} {int(round(removed["gear_duty"] * 100))}%）'
        response.success = True
        response.message = self.hint
        return response

    def _on_clear(self, _request, response):
        if self.workbench_phase != 'manual':
            response.message = 'not in manual calibration mode'
            return response
        self.manual_seg = None
        self.manual_segments.clear()
        self.manual_analysis = None
        self._save_manual()
        self.hint = '已清空标定数据，按手柄 A 开始重新采集'
        response.success = True
        response.message = self.hint
        return response

    @staticmethod
    def _fit_tanh_curve(points):
        pts = sorted((float(u), max(0.0, float(y))) for u, y in points if u > 0.0)
        if not pts:
            return None, 0.025
        if len(pts) < 3:
            u0 = min(0.025, 0.5 * pts[0][0])
            denom = sum((u - u0) ** 2 for u, _ in pts)
            slope = (sum((u - u0) * y for u, y in pts) / denom) if denom > 1e-8 else 0.0
            return (lambda u: round(max(0.0, slope * max(0.0, u - u0)), 4)), u0
        max_u0 = min(0.045, 0.7 * pts[0][0])
        u0_grid = [v for v in (0.015, 0.02, 0.025, 0.03, 0.035, 0.04) if v <= max_u0] or [max_u0]
        k_grid = (0.3, 0.45, 0.6, 0.75, 0.9, 1.1, 1.35, 1.6, 2.0, 2.5, 3.2)

        def eval_fit(u0, k):
            phis = [math.tanh(k * max(0.0, u - u0)) for u, _ in pts]
            denom = sum(p * p for p in phis)
            if denom <= 1e-8:
                return None
            ymax = sum(p * y for p, (_, y) in zip(phis, pts)) / denom
            if ymax <= 0.0:
                return None
            sse = sum((ymax * p - y) ** 2 for p, (_, y) in zip(phis, pts))
            return sse, u0, k, ymax

        best = min((res for u0 in u0_grid for k in k_grid if (res := eval_fit(u0, k)) is not None), default=None)
        if best is None:
            return (lambda _u: 0.0), 0.025
        _, bu0, bk, bymax = best
        for du0 in (-0.004, -0.002, 0.0, 0.002, 0.004):
            u0 = clamp(bu0 + du0, 0.01, max_u0)
            for mk in (0.88, 0.94, 1.0, 1.06, 1.12):
                res = eval_fit(u0, bk * mk)
                if res is not None and res[0] < best[0]:
                    best = res
        _, bu0, bk, bymax = best
        return (lambda u: round(max(0.0, bymax * math.tanh(bk * max(0.0, u - bu0))), 4)), round(bu0, 4)

    def _manual_analyze(self):
        segs = self.manual_segments
        if not segs:
            self.manual_analysis = None
            return None

        straight = [
            s for s in segs
            if s['kind'] in ('forward', 'reverse')
            and abs(abs(s['left_duty']) - abs(s['right_duty'])) < 0.025
            and abs(s['left_duty']) >= 0.08
        ]
        all_spin = [
            s for s in segs
            if s['kind'] in ('spin_ccw', 'spin_cw')
            and abs(abs(s['left_duty']) - abs(s['right_duty'])) < 0.025
        ]
        clean_spin = [
            s for s in all_spin
            if abs(s['speed_mps']) <= max(0.25, 0.45 * 0.5 * self.wheel_track * abs(s['angular_speed_radps']))
        ] or all_spin

        # Paired averaging per gear (forward/reverse or ccw/cw) cancels uneven ground slope bias
        gear_ratios = []
        straight_bins = {}
        for s in straight:
            u = round(0.5 * (abs(s['target_left']) + abs(s['target_right'])), 3)
            straight_bins.setdefault(u, {}).setdefault(s['kind'], []).append(s)
        for u, dirs in sorted(straight_bins.items()):
            dir_ratios = []
            for kind_name in ('forward', 'reverse'):
                runs = dirs.get(kind_name, [])
                if not runs:
                    continue
                vl = sum(abs(r['left_speed_mps']) for r in runs) / len(runs)
                vr = sum(abs(r['right_speed_mps']) for r in runs) / len(runs)
                if vl > 1e-4 and vr > 1e-4:
                    dir_ratios.append(vl / vr)
            if dir_ratios:
                gear_ratios.append(sum(dir_ratios) / len(dir_ratios))

        spin_ratios = []
        spin_bins = {}
        for s in clean_spin:
            uw = round(0.5 * (abs(s['target_left']) + abs(s['target_right'])), 3)
            if uw >= 0.03:
                spin_bins.setdefault(uw, {}).setdefault(s['kind'], []).append(s)
        for uw, dirs in sorted(spin_bins.items()):
            dir_ratios = []
            for kind_name in ('spin_ccw', 'spin_cw'):
                runs = dirs.get(kind_name, [])
                if not runs:
                    continue
                vl = sum(abs(r['left_speed_mps']) for r in runs) / len(runs)
                vr = sum(abs(r['right_speed_mps']) for r in runs) / len(runs)
                if vl > 1e-4 and vr > 1e-4:
                    dir_ratios.append(vl / vr)
            if dir_ratios:
                spin_ratios.append(sum(dir_ratios) / len(dir_ratios))

        ratio = 1.0
        method = 'insufficient'
        matched_count = 0
        if gear_ratios:
            ratio = sum(gear_ratios) / len(gear_ratios)
            method = 'paired_straight'
            matched_count = len(straight)
        elif spin_ratios:
            ratio = sum(spin_ratios) / len(spin_ratios)
            method = 'paired_spin'
            matched_count = len(clean_spin)
        else:
            obs_l = [(max(abs(s['left_duty']) - 0.025, 0.01), abs(s['left_speed_mps']))
                     for s in segs if abs(s['left_duty']) >= 0.15]
            obs_r = [(max(abs(s['right_duty']) - 0.025, 0.01), abs(s['right_speed_mps']))
                     for s in segs if abs(s['right_duty']) >= 0.15]
            if obs_l and obs_r:
                k_l = sum(u * v for u, v in obs_l) / sum(u * u for u, _ in obs_l)
                k_r = sum(u * v for u, v in obs_r) / sum(u * u for u, _ in obs_r)
                if k_l > 1e-4 and k_r > 1e-4:
                    ratio = k_l / k_r
                    method = 'joint_regression'
        ratio = clamp(ratio, 0.5, 2.0)
        if ratio >= 1.0:
            left_pm = max(500, min(1000, round(1000.0 / ratio)))
            right_pm = 1000
        else:
            left_pm = 1000
            right_pm = max(500, min(1000, round(1000.0 * ratio)))
        diff_pct = round((ratio - 1.0) * 100.0, 2)

        # Pair-averaged pure straight points (fallback to composite wheel speeds only if no straight runs yet)
        measured_linear = []
        if straight_bins:
            for u, dirs in sorted(straight_bins.items()):
                dir_speeds = []
                for kind_name in ('forward', 'reverse'):
                    runs = dirs.get(kind_name, [])
                    if runs:
                        avg_v = sum(
                            0.5 * (abs(r['left_speed_mps']) * (left_pm / 1000.0)
                                   + abs(r['right_speed_mps']) * (right_pm / 1000.0))
                            for r in runs
                        ) / len(runs)
                        dir_speeds.append(avg_v)
                if dir_speeds:
                    measured_linear.append({'duty': u, 'speed_mps': round(sum(dir_speeds) / len(dir_speeds), 4)})
        else:
            comp_bins = {}
            for s in segs:
                if s['kind'].startswith('composite'):
                    for dk, sk, pm in (('target_left', 'left_speed_mps', left_pm), ('target_right', 'right_speed_mps', right_pm)):
                        u = round(abs(s[dk]), 2)
                        if u >= 0.05:
                            comp_bins.setdefault(u, []).append(abs(s[sk]) * (pm / 1000.0))
            for u in sorted(comp_bins):
                measured_linear.append({'duty': u, 'speed_mps': round(sum(comp_bins[u]) / len(comp_bins[u]), 4)})

        lin_fn, lin_u0 = self._fit_tanh_curve([(p['duty'], p['speed_mps']) for p in measured_linear])
        curve = []
        if lin_fn is not None:
            grid = sorted({lin_u0, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00})
            prev_v = 0.0
            for u in grid:
                if u < lin_u0:
                    continue
                v = 0.0 if u <= lin_u0 else max(prev_v, lin_fn(u))
                prev_v = v
                curve.append({'duty': round(u, 3), 'speed_mps': round(v, 4)})

        # Pair-averaged pure spin points indexed by actual per-wheel duty u_w
        measured_angular = []
        for uw, dirs in sorted(spin_bins.items()):
            dir_w = []
            for kind_name in ('spin_ccw', 'spin_cw'):
                runs = dirs.get(kind_name, [])
                if runs:
                    dir_w.append(sum(abs(r['angular_speed_radps']) for r in runs) / len(runs))
            if dir_w:
                measured_angular.append({'duty': uw, 'angular_speed_radps': round(sum(dir_w) / len(dir_w), 4)})

        angular_curve = []
        rotation_source = None
        if measured_angular and lin_fn is not None:
            rotation_source = 'measured'
            # Use wheel speed model prior + spin efficiency eta_spin to complete 0..100% cleanly
            ideal = [2.0 * max(0.01, lin_fn(p['duty'])) / self.wheel_track for p in measured_angular]
            obs = [p['angular_speed_radps'] for p in measured_angular]
            denom = sum(x * x for x in ideal)
            eta = clamp((sum(x * y for x, y in zip(ideal, obs)) / denom) if denom > 1e-8 else 1.0, 0.55, 1.25)
            ang_grid = sorted({lin_u0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.40, 0.60, 0.80, 1.00})
            prev_w = 0.0
            for u in ang_grid:
                if u < lin_u0:
                    continue
                w = 0.0 if u <= lin_u0 else max(prev_w, round(eta * 2.0 * lin_fn(u) / self.wheel_track, 4))
                prev_w = w
                angular_curve.append({'duty': round(u, 3), 'angular_speed_radps': w})
        elif measured_angular:
            rotation_source = 'measured'
            ang_fn, ang_u0 = self._fit_tanh_curve([(p['duty'], p['angular_speed_radps']) for p in measured_angular])
            if ang_fn is not None:
                ang_grid = sorted({ang_u0, 0.05, 0.10, 0.15, 0.20, 0.25, 0.40, 0.60, 0.80, 1.00})
                prev_w = 0.0
                for u in ang_grid:
                    if u < ang_u0:
                        continue
                    w = 0.0 if u <= ang_u0 else max(prev_w, ang_fn(u))
                    prev_w = w
                    angular_curve.append({'duty': round(u, 3), 'angular_speed_radps': w})
        elif len(curve) > 1:
            angular_curve = [
                {'duty': row['duty'], 'angular_speed_radps': round(2.0 * row['speed_mps'] / self.wheel_track, 4)}
                for row in curve
            ]
            rotation_source = 'estimated'

        self.manual_analysis = {
            'left_trim_pm': int(left_pm),
            'right_trim_pm': int(right_pm),
            'ratio_left_over_right': round(ratio, 4),
            'diff_pct': diff_pct,
            'trim_method': method,
            'matched_count': matched_count,
            'segment_count': len(segs),
            'rotation_source': rotation_source,
            'measured_linear': measured_linear,
            'measured_angular': measured_angular,
            'curve': curve,
            'angular_curve': angular_curve,
        }
        return self.manual_analysis

    def _save_manual(self):
        analysis = self.manual_analysis or {}
        compact_segs = [{k: v for k, v in s.items() if k != 'trace'} for s in self.manual_segments]
        curve = analysis.get('curve', [])
        complete = any(row.get('duty', 0) > 0 and row.get('speed_mps', 0) > 0 for row in curve)
        document = {
            'version': 3,
            'mode': 'manual_gamepad',
            'model': 'manual plateau calibration with ESP32 NVS L/R trim and symmetric curve',
            'wheel_track_m': self.wheel_track,
            'linear_direction': 'forward_mirrored_reverse',
            'rotation_source': analysis.get('rotation_source'),
            'trim': {
                'left_pm': analysis.get('left_trim_pm', 1000),
                'right_pm': analysis.get('right_trim_pm', 1000),
                'diff_pct': analysis.get('diff_pct', 0.0),
                'method': analysis.get('trim_method', 'insufficient'),
            },
            'curve': curve,
            'angular_curve': analysis.get('angular_curve', []),
            'segments': self.manual_segments,
            'segment_summaries': compact_segs,
            'experiment': {'complete': complete},
        }
        os.makedirs(os.path.dirname(self.output_path), exist_ok=True)
        temporary = self.output_path + '.tmp'
        with open(temporary, 'w', encoding='utf-8') as handle:
            json.dump(document, handle, indent=2, sort_keys=True)
            handle.write('\n')
        os.replace(temporary, self.output_path)

    def _finalize_manual_segment(self):
        seg = self.manual_seg
        if not seg or not seg['trace']:
            self.hint = '平直保持时间太短（无有效 NDT 帧），未记录'
            return
        tgt = seg['target']
        plateau = [
            row for row in seg['trace']
            if row['time_s'] >= 0.20
            and not any(row['brakes'])
            and all(v is not None for v in row['actual_duty'])
            and abs(row['actual_duty'][0] - tgt[0]) <= 0.025
            and abs(row['actual_duty'][1] - tgt[1]) <= 0.025
        ]
        if len(plateau) < 4 or (plateau[-1]['time_s'] - plateau[0]['time_s']) < 0.35:
            dur = (plateau[-1]['time_s'] - plateau[0]['time_s']) if len(plateau) >= 2 else 0.0
            self.hint = f'平直稳态段不足 0.35s（实测 {dur:.2f}s），请推久一点再松手'
            return
        vx = trend([(r['time_s'], r['distance_m']) for r in plateau])
        wz = trend([(r['time_s'], r['angle_rad']) for r in plateau])
        if vx is None or wz is None:
            return
        imu_vals = [r['imu_wz_radps'] for r in plateau if r['imu_wz_radps'] is not None]
        imu_wz = median(imu_vals) if imu_vals else None
        act_l = median([r['actual_duty'][0] for r in plateau])
        act_r = median([r['actual_duty'][1] for r in plateau])
        v_left = vx - 0.5 * self.wheel_track * wz
        v_right = vx + 0.5 * self.wheel_track * wz
        if tgt[0] > 0 and tgt[1] > 0 and abs(tgt[0] - tgt[1]) < 1e-3:
            kind = 'forward'
        elif tgt[0] < 0 and tgt[1] < 0 and abs(tgt[0] - tgt[1]) < 1e-3:
            kind = 'reverse'
        elif tgt[0] < 0 and tgt[1] > 0:
            kind = 'spin_ccw'
        elif tgt[0] > 0 and tgt[1] < 0:
            kind = 'spin_cw'
        elif tgt[0] > 0 and tgt[1] > 0:
            kind = 'composite_fwd_left' if tgt[0] < tgt[1] else 'composite_fwd_right'
        elif tgt[0] < 0 and tgt[1] < 0:
            kind = 'composite_rev_left' if tgt[0] > tgt[1] else 'composite_rev_right'
        else:
            kind = 'composite'
        dur = plateau[-1]['time_s'] - plateau[0]['time_s']
        slot = (round(float(tgt[0]), 2), round(float(tgt[1]), 2))
        entry = {
            'index': 0,
            'slot': f'{slot[0]:+.2f},{slot[1]:+.2f}',
            'kind': kind,
            'gear_duty': round(float(seg['gear']), 2),
            'target_left': round(float(tgt[0]), 4),
            'target_right': round(float(tgt[1]), 4),
            'left_duty': round(float(act_l), 4),
            'right_duty': round(float(act_r), 4),
            'duration_s': round(float(dur), 2),
            'samples': len(plateau),
            'speed_mps': round(float(vx), 4),
            'angular_speed_radps': round(float(wz), 4),
            'imu_wz_radps': round(float(imu_wz), 4) if imu_wz is not None else None,
            'left_speed_mps': round(float(v_left), 4),
            'right_speed_mps': round(float(v_right), 4),
            'trace': plateau,
        }
        kept = [item for item in self.manual_segments if item.get('slot') != entry['slot']]
        replaced = len(kept) < len(self.manual_segments)
        kept.append(entry)
        for idx, item in enumerate(kept, 1):
            item['index'] = idx
        self.manual_segments = kept
        analysis = self._manual_analyze()
        self._save_manual()
        trim_note = ''
        if analysis:
            trim_note = f' · 推荐配平 L={analysis["left_trim_pm"]}‰/R={analysis["right_trim_pm"]}‰ ({analysis["diff_pct"]:+.2f}%)'
        verb = '已覆盖更新' if replaced else '已记录'
        self.hint = (
            f'{verb}第 {entry["index"]} 项（{kind} {int(round(entry["gear_duty"] * 100))}% · {dur:.1f}s）：'
            f'v={vx:+.2f}m/s, ω={wz * 180 / math.pi:+.1f}°/s{trim_note}'
        )
        self.get_logger().info(self.hint)

    def _manual_tick(self, now_ns, pose_updated):
        if self.ndt_map_state != 'frozen':
            if self.manual_seg is not None:
                self._finalize_manual_segment()
                self.manual_seg = None
            self.manual_status = 'warmup'
            return
        if self.manual_seg is None and all(self.brakes) and abs(self.lidar_speed) < 0.02 and abs(self.imu_wz) < 0.02:
            self.manual_gyro_samples.append(self.imu_wz)
            if len(self.manual_gyro_samples) >= 10:
                self.gyro_bias = median(list(self.manual_gyro_samples))

        if self.joy_cal is None or now_ns - self.joy_cal_stamp_ns > 500_000_000:
            if self.manual_seg is not None:
                self._finalize_manual_segment()
                self.manual_seg = None
            self.manual_status = 'waiting_joy'
            return

        joy = self.joy_cal
        joy_mode = joy.get('mode', 'velocity')
        tgt = (float(joy.get('target_left', 0.0)), float(joy.get('target_right', 0.0)))
        settled = bool(joy.get('ramped_settled'))
        braking = bool(joy.get('braking')) or bool(self.joy_brake) or (self.motor_state == 'ESTOP_OPEN')
        non_zero = max(abs(tgt[0]), abs(tgt[1])) >= 0.05

        if self.manual_seg is not None:
            if braking:
                self.manual_seg = None
                self.manual_status = 'braking'
                self.hint = '刹车触发，已丢弃当前未完成段落'
                return
            same_tgt = (
                abs(tgt[0] - self.manual_seg['target'][0]) < 1e-3
                and abs(tgt[1] - self.manual_seg['target'][1]) < 1e-3
            )
            if joy_mode != 'calibration_raw' or not non_zero or not same_tgt or not settled or all(self.brakes):
                self._finalize_manual_segment()
                self.manual_seg = None
                self.manual_status = 'velocity_mode' if joy_mode != 'calibration_raw' else 'armed_idle'
                return
            if pose_updated and self.last_estimate_ns is not None and self.last_estimate_ns != self.manual_seg['last_pose_ns']:
                stamp = self.last_estimate_ns
                self.manual_seg['last_pose_ns'] = stamp
                t = (stamp - self.manual_seg['start_ns']) * 1e-9
                actual = [
                    next((val for tm, val in reversed(history) if tm <= stamp and stamp - tm <= 200_000_000), None)
                    for history in self.duty_history
                ]
                imu = next((row for row in reversed(self.imu_history) if row[0] <= stamp), None)
                self.manual_seg['trace'].append({
                    'time_s': t,
                    'distance_m': self.pose_history[-1][1],
                    'angle_rad': self.lidar_yaw,
                    'actual_duty': actual,
                    'brakes': self.brakes[:],
                    'imu_wz_radps': (imu[2] - self.gyro_bias) if imu else None,
                })
            elapsed = (now_ns - self.manual_seg['start_ns']) * 1e-9
            self.manual_status = 'recording'
            self.hint = f'正在记录平直段（{int(round(self.manual_seg["gear"] * 100))}% · {max(0.0, elapsed - 0.25):.1f}s），松手即保存'
            return

        if joy_mode != 'calibration_raw':
            self.manual_status = 'velocity_mode'
        elif braking:
            self.manual_status = 'braking'
        elif non_zero and settled and not all(self.brakes):
            actual = [
                next((val for tm, val in reversed(history) if now_ns - tm <= 200_000_000), None)
                for history in self.duty_history
            ]
            if all(v is not None for v in actual) and abs(actual[0] - tgt[0]) <= 0.025 and abs(actual[1] - tgt[1]) <= 0.025:
                self.manual_seg = {
                    'target': tgt,
                    'gear': float(joy.get('gear_duty', max(map(abs, tgt)))),
                    'start_ns': now_ns,
                    'last_pose_ns': None,
                    'trace': [],
                }
                self.manual_status = 'recording'
            else:
                self.manual_status = 'ramping'
        elif non_zero:
            self.manual_status = 'ramping'
        else:
            self.manual_status = 'armed_idle'

    def _publish_status(self):
        if self.sequence:
            kind, duty = self.sequence[min(self.step_index, len(self.sequence) - 1)]
        else:
            kind, duty = 'manual', 0.0
        obstacle = ('%.2f' % self.obstacle_distance
                    if math.isfinite(self.obstacle_distance) else '--')
        if self.status_pub.get_subscription_count() > 0:
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'calibration_status'
            marker.id = 0
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.z = 0.9
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.22
            marker.color.r = 1.0 if self.exit_code else (0.95 if self.state == 'warmup' else 0.3)
            marker.color.g = 0.3 if self.exit_code else 0.9
            marker.color.b = 0.45 if self.state == 'warmup' else 0.3
            marker.color.a = 1.0
            marker.lifetime = rclpy.duration.Duration(seconds=0.5).to_msg()
            if self.state in ('wait_tf', 'warmup', 'await_a', 'releasing_joy', 'cooldown', 'locking_coast', 'locking_map') or not self.sequence:
                marker.text = (
                    'CALIB %s | pushed %.1fm | KF %d | %s | obstacle %s m'
                    % (self.state, self.push_path_m, self.ndt_keyframes, self.motor_state, obstacle)
                )
            else:
                marker.text = 'CALIB %d/%d %s %+.2f | %s | v %+.2f | obstacle %s m' % (
                    min(self.step_index + 1, len(self.sequence)), len(self.sequence),
                    kind, duty, self.state, self.fused_speed, obstacle)
            self.status_pub.publish(marker)

        now_ns = self.get_clock().now().nanoseconds
        ready, ready_reason = self._can_start_calibration(now_ns)
        payload = {
            'state': self.state,
            'sim_push_phase': self.sim_push_phase or '',
            'step': min(self.step_index + 1, len(self.sequence)) if self.sequence else 0,
            'total_steps': len(self.sequence),
            'phase_step': sum(step[0] == kind for step in self.sequence[:self.step_index + 1]) if self.sequence else 0,
            'phase_total': sum(step[0] == kind for step in self.sequence) if self.sequence else 0,
            'sim_push_speed': self.sim_push_speed,
            'kind': kind,
            'duty': duty,
            'push_path_m': round(self.push_path_m, 2),
            'position_m': round(self.position, 2),
            'lateral_m': round(self.lateral, 2),
            'speed_mps': round(self.fused_speed, 3),
            'yaw_rate_radps': round(self.fused_yaw_rate, 3),
            'keyframes': self.ndt_keyframes,
            'min_keyframes': self.min_keyframes,
            'map_points': self.ndt_map_points,
            'map_state': self.ndt_map_state,
            'ndt_health': self.ndt_health,
            'ndt_tp': round(self.ndt_tp, 2),
            'motor_state': self.motor_state,
            'obstacle_m': round(self.obstacle_distance, 2) if math.isfinite(self.obstacle_distance) else None,
            'ready_to_start': ready,
            'ready_reason': ready_reason,
            'hint': self.hint,
            'exit_code': self.exit_code,
        }
        if self.workbench_phase == 'manual':
            compact_segs = [{k: v for k, v in s.items() if k != 'trace'} for s in self.manual_segments]
            active_dur = 0.0
            if self.manual_seg is not None:
                active_dur = max(0.0, (now_ns - self.manual_seg['start_ns']) * 1e-9 - 0.25)
            payload.update(
                state=self.manual_status,
                output_path=self.output_path,
                joy_cal=self.joy_cal,
                active_duration_s=round(active_dur, 2),
                active_target=list(self.manual_seg['target']) if self.manual_seg else [0.0, 0.0],
                segments=compact_segs,
                analysis=self.manual_analysis,
                origin=[self.origin_x, self.origin_y, self.yaw0]
                if self.ndt_map_state == 'frozen' and self.yaw0 is not None else None,
            )
        elif self.workbench_phase:
            payload.update(output_path=self.output_path,
                           origin=[self.origin_x, self.origin_y, self.yaw0]
                           if self.state not in ('wait_tf', 'warmup', 'await_a', 'releasing_joy', 'cooldown', 'locking_map') and self.yaw0 is not None else None)
        state_msg = String()
        state_msg.data = json.dumps(payload, ensure_ascii=False)
        self.state_pub.publish(state_msg)

    def _on_imu(self, msg):
        if self.workbench_phase and self.workbench_phase != 'manual' and self.state in ('done', 'wait_tf', 'warmup', 'await_a', 'releasing_joy', 'cooldown'):
            self.imu_wz = msg.angular_velocity.z if math.isfinite(msg.angular_velocity.z) else 0.0
            return
        accel = self.imu_accel_sign * msg.linear_acceleration.x
        wz = msg.angular_velocity.z
        if not math.isfinite(accel) or not math.isfinite(wz):
            return
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        self.imu_history.append((stamp, accel, wz))
        self.imu_accel, self.imu_wz = accel, wz
        if self.state == 'static':
            self.static_accels.append(accel)
            self.static_gyros.append(wz)

    def _collect_sample(self, phase):
        stamp = self.last_estimate_ns
        if stamp is None or stamp == self.last_sample_ns or stamp < self.state_start_ns:
            return
        if self.sequence[self.step_index][0] == 'linear' and any(self.brakes):
            return
        duties = []
        for history in self.duty_history:
            sample = next((row for row in reversed(history) if row[0] <= stamp), None)
            if sample is None or stamp - sample[0] > 150000000:
                return
            if not math.isfinite(sample[1]) or abs(sample[1]) > 1.0:
                self._fail('invalid actual wheel duty')
                return
            duties.append(sample[1])
        self.last_sample_ns = stamp
        self.step_samples.append((
            phase, self.fused_speed, self.lidar_speed, self.fused_yaw_rate,
            self.lidar_yaw_rate, stamp * 1e-9, *duties, *self.brakes))

    def _elapsed(self, now_ns):
        return (now_ns - self.state_start_ns) * 1e-9

    def _start_state(self, state, now_ns):
        self.state = state
        self.state_start_ns = now_ns
        if state == 'run':
            self.start_position = self.position
            self.start_lateral = self.lateral
            self.start_lidar_yaw = self.lidar_yaw
            self.travel_distance = 0.0
            self.max_lateral_seen = 0.0
            self.step_samples = []
            if self.iterations >= 0:
                self.experiment_trace = []
                self.experiment_start = now_ns
                self.brake_time = None
                self.experiment_start_distance = self.pose_history[-1][1]
                self.experiment_start_angle = self.lidar_yaw
                self.movement = 0.0
                self.motion_limit = None
                self.stop_observed_at = None
                self.brake_distance = None
                self.brake_angle = None

    def _lock_runway_origin(self):
        self.origin_x = self.raw_x
        self.origin_y = self.raw_y
        self.yaw0 = self.raw_yaw
        self.lidar_yaw = self.raw_yaw
        self.last_lidar_yaw = self.raw_yaw
        self.position = 0.0
        self.lateral = 0.0
        self.start_position = 0.0
        self.start_lateral = 0.0
        self.travel_distance = 0.0
        self.max_lateral_seen = 0.0
        self.pose_history.clear()
        self.static_accels.clear()
        self.fused_speed = 0.0
        self.lidar_speed = 0.0
        self.fused_yaw_rate = 0.0
        self.lidar_yaw_rate = 0.0

        c = math.cos(self.yaw0)
        s = math.sin(self.yaw0)
        projections = [
            c * (vx - self.origin_x) + s * (vy - self.origin_y)
            for vx, vy in self.visited_xy
        ]
        self.explored_back_m = min(projections, default=0.0)
        self.explored_front_m = max(projections, default=0.0)
        self.get_logger().info(
            'runway origin locked at (%.2f, %.2f, yaw %+.3f rad); pushed corridor [%.2f m, %+.2f m]'
            % (self.origin_x, self.origin_y, self.yaw0,
               self.explored_back_m, self.explored_front_m))

    def _update_estimate(self, now_ns, measurement):
        translation = measurement.pose.pose.position
        rotation = measurement.pose.pose.orientation
        raw_yaw = yaw_from_quaternion(rotation)
        self.raw_x = translation.x
        self.raw_y = translation.y
        self.raw_yaw = raw_yaw

        if self.state == 'warmup':
            if not self.visited_xy:
                self.visited_xy.append((self.raw_x, self.raw_y))
            else:
                last_vx, last_vy = self.visited_xy[-1]
                step_d = math.hypot(self.raw_x - last_vx, self.raw_y - last_vy)
                if step_d >= 0.05:
                    self.push_path_m += step_d
                    self.visited_xy.append((self.raw_x, self.raw_y))

        if self.yaw0 is None:
            self.origin_x = self.raw_x
            self.origin_y = self.raw_y
            self.yaw0 = raw_yaw
            self.lidar_yaw = raw_yaw
            self.last_lidar_yaw = raw_yaw
        else:
            delta = wrap_angle(raw_yaw - self.last_lidar_yaw)
            self.lidar_yaw += delta
            self.last_lidar_yaw = raw_yaw
        c = math.cos(self.yaw0)
        s = math.sin(self.yaw0)
        dx = self.raw_x - self.origin_x
        dy = self.raw_y - self.origin_y
        self.position = c * dx + s * dy
        self.lateral = -s * dx + c * dy
        self.travel_distance = self.position - self.start_position
        self.max_lateral_seen = max(
            self.max_lateral_seen, abs(self.lateral - self.start_lateral))

        now = now_ns * 1e-9
        distance = 0.0
        if self.pose_history:
            previous = self.pose_history[-1]
            yaw_mid = 0.5 * (previous[2] + self.lidar_yaw)
            distance = previous[1] + math.cos(yaw_mid) * (self.raw_x - previous[3])
            distance += math.sin(yaw_mid) * (self.raw_y - previous[4])
        self.pose_history.append((now, distance, self.lidar_yaw, self.raw_x, self.raw_y))
        while self.pose_history and now - self.pose_history[0][0] > 0.8:
            self.pose_history.popleft()
        history = list(self.pose_history)
        self.lidar_speed = trend([(row[0], row[1]) for row in history])
        self.lidar_yaw_rate = trend([(row[0], row[2]) for row in history])
        imu = next((row for row in reversed(self.imu_history) if row[0] <= now_ns), None)
        if not self.workbench_phase and self.state in ('static', 'run', 'hold') and (
                imu is None or now_ns - imu[0] > 100000000):
            self._fail('IMU measurement missing or stale at lidar timestamp')
            return
        wz = imu[2] - self.gyro_bias if imu else self.imu_wz
        accel = (imu[1] if imu else self.imu_accel) - self.accel_bias
        accel += self.imu_forward_offset * wz * wz
        if self.iterations < 0 and self.last_estimate_ns is not None and self.state in ('run', 'hold'):
            before = next((row for row in reversed(self.imu_history)
                           if row[0] <= self.last_estimate_ns), None)
            if before is None:
                self._fail('IMU history does not cover lidar interval')
                return
            cursor = self.last_estimate_ns
            acceleration = before[1] - self.accel_bias + self.imu_forward_offset * (before[2] - self.gyro_bias) ** 2
            delta_speed = 0.0
            for row in self.imu_history:
                if row[0] <= cursor or row[0] > now_ns:
                    continue
                if row[0] - cursor > 100000000:
                    self._fail('IMU measurement gap during calibration')
                    return
                next_accel = row[1] - self.accel_bias + self.imu_forward_offset * (row[2] - self.gyro_bias) ** 2
                delta_speed += 0.5 * (acceleration + next_accel) * (row[0] - cursor) * 1e-9
                cursor, acceleration = row[0], next_accel
            delta_speed += acceleration * (now_ns - cursor) * 1e-9
            predicted = self.fused_speed + delta_speed
            self.fused_speed = 0.70 * predicted + 0.30 * self.lidar_speed
            if abs(self.lidar_speed) < 0.015 and abs(accel) < 0.08:
                self.fused_speed = 0.0
            self.fused_yaw_rate = 0.70 * wz + 0.30 * self.lidar_yaw_rate
        elif self.state == 'warmup' or self.iterations >= 0:
            self.fused_speed = self.lidar_speed
            self.fused_yaw_rate = self.imu_wz
        else:
            self.fused_speed = 0.0
            self.fused_yaw_rate = 0.0
        self.last_estimate_ns = now_ns
        self.last_tf_ns = now_ns

    def _tick_sim_push(self, now_ns):
        if self.sim_push_phase is None:
            return
        c = math.cos(self.warmup_yaw0)
        s = math.sin(self.warmup_yaw0)
        dx = self.raw_x - self.warmup_x0
        dy = self.raw_y - self.warmup_y0
        along = c * dx + s * dy
        lat = -s * dx + c * dy
        yaw_err = wrap_angle(self.raw_yaw - self.warmup_yaw0)

        if self.sim_push_phase == 'forward':
            if self.obstacle_distance < 1.40 or along >= self.sim_push_distance:
                self._publish_push(0.0, 0.0)
                self.sim_push_phase = 'pause'
                self.sim_push_phase_ns = now_ns
                return
            remaining = self.sim_push_distance - along
            weave = 0.12 * math.sin(along * 1.5) if remaining > 1.0 else 0.0
            v_cmd = min(self.sim_push_speed, max(0.22, 0.9 * remaining))
            w_cmd = clamp(-0.9 * lat - 1.4 * yaw_err + weave, -0.40, 0.40)
            self._publish_push(v_cmd, w_cmd)
            return

        if self.sim_push_phase == 'pause':
            self._publish_push(0.0, 0.0)
            if (now_ns - self.sim_push_phase_ns) * 1e-9 >= 0.6:
                self.sim_push_phase = 'backward'
                self.sim_push_phase_ns = now_ns
                self.hint = '正在仿真手推拉回起点…'
            return

        if self.sim_push_phase == 'backward':
            if along > 0.08:
                v_cmd = -min(self.sim_push_speed, max(0.20, 1.0 * along))
                w_cmd = clamp(0.9 * lat - 1.5 * yaw_err, -0.45, 0.45)
                self._publish_push(v_cmd, w_cmd)
                return
            if abs(yaw_err) > 0.025:
                self._publish_push(0.0, clamp(-1.5 * yaw_err, -0.35, 0.35))
                return
            self._publish_push(0.0, 0.0)
            self.sim_push_phase = 'settle'
            self.sim_push_phase_ns = now_ns
            return

        if self.sim_push_phase == 'settle':
            self._publish_push(0.0, 0.0)
            settled = abs(self.lidar_speed) < 0.05 and abs(self.imu_wz) < 0.06
            if (now_ns - self.sim_push_phase_ns) * 1e-9 >= 0.8 and settled:
                self.sim_push_phase = None
                self.hint = (
                    '手推建图就绪（关键帧 %d，已推 %.1f m）。请退开跑道并点击「锁定局部图并开始标定」'
                    % (self.ndt_keyframes, self.push_path_m)
                )
                self.get_logger().info(
                    'simulated hand-push complete: %.2f m pushed, %d keyframes'
                    % (self.push_path_m, self.ndt_keyframes))
                if self.auto_start:
                    self.stdin_start_requested = True

    def _record_experiment(self, kind):
        stamp = self.last_estimate_ns
        if stamp is None or stamp <= self.experiment_start:
            return
        t = (stamp - self.experiment_start) * 1e-9
        if self.experiment_trace and t <= self.experiment_trace[-1]['time_s']:
            return
        distance = self.pose_history[-1][1] - self.experiment_start_distance
        angle = self.lidar_yaw - self.experiment_start_angle
        prior = self.experiment_trace[-1] if self.experiment_trace else {'distance_m': 0, 'angle_rad': 0}
        field = 'distance_m' if kind == 'linear' else 'angle_rad'
        self.movement += abs((distance if kind == 'linear' else angle) - prior[field])
        actual = [next((value for time, value in reversed(history) if time <= stamp
                        and stamp - time <= 150_000_000), None) for history in self.duty_history]
        imu = next((row for row in reversed(self.imu_history) if row[0] <= stamp), None)
        self.experiment_trace.append({
            'time_s': t, 'distance_m': distance, 'angle_rad': angle,
            'actual_duty': actual, 'brakes': self.brakes[:],
            'imu_wz_radps': imu[2] - self.gyro_bias if imu else None,
            'imu_ax_mps2': imu[1] - self.accel_bias if imu else None,
        })

    def _finish_experiment(self, kind, duty, interrupt=None):
        trace = self.experiment_trace
        field = 'distance_m' if kind == 'linear' else 'angle_rad'
        speed_key = 'speed_mps' if kind == 'linear' else 'angular_speed_radps'
        active = [row for row in trace if self.brake_time is None or row['time_s'] < self.brake_time]
        applied = [row for row in active if all(value is not None for value in row['actual_duty'])]
        if applied:
            # Time zero for fitting is the first observed application of duty.
            onset = next((row['time_s'] for row in applied if max(map(abs, row['actual_duty'])) > 0), None)
        else:
            onset = None
        if onset is not None:
            rows = [row for row in applied if row['time_s'] >= onset]
        elif self.workbench_phase and active:
            onset = min(0.25, 0.25 * active[-1]['time_s'])
            rows = [row for row in active if row['time_s'] >= onset]
        else:
            rows = []
        measured = None
        tail = []
        if rows:
            window = 1.2 if self.workbench_phase else 0.85
            tail = [row for row in rows if row['time_s'] >= rows[-1]['time_s'] - window]
            if self.workbench_phase and len(tail) < 2 and len(rows) >= 2:
                tail = rows[len(rows) // 2:]
            if self.workbench_phase:
                if len(tail) >= 2 and tail[-1]['time_s'] - tail[0]['time_s'] >= 0.20:
                    candidate = trend([(row['time_s'], row[field]) for row in tail])
                    if candidate is not None and candidate * duty > 0 and abs(candidate) >= 0.01:
                        measured = candidate
            elif len(tail) >= 7 and tail[-1]['time_s'] - tail[0]['time_s'] >= 0.55:
                middle = len(tail) // 2
                slopes = [trend([(row['time_s'], row[field]) for row in half])
                          for half in (tail[:middle + 1], tail[middle:])]
                candidate = median(slopes)
                if candidate * duty > 0 and abs(candidate) >= 0.02 and abs(slopes[0] - slopes[1]) <= max(0.025, abs(candidate) * 0.12):
                    measured = candidate
        peak = max((abs(row[field]) for row in active), default=0)
        deadzone_limit = 0.025 if kind == 'linear' else 0.04
        min_rate = 0.02 if kind == 'linear' else 0.03
        deadzone = self.workbench_phase and not interrupt and (
            peak < deadzone_limit or measured is None or abs(measured) < min_rate)
        status = ('deadzone' if deadzone else
                  'interrupted' if interrupt and measured is None else
                  'steady' if measured is not None else 'not_started' if peak < 0.025 else 'no_steady_state')
        sample = {
            'kind': kind, 'duty': duty, 'status': status,
            'ending': interrupt or self.motion_limit, 'motion_total': self.movement,
            'trace': trace, 'onset_s': onset, 'stop_command_s': self.brake_time,
            'stop_time_s': None if self.stop_observed_at is None else self.stop_observed_at - self.brake_time,
            'stop_distance_m': abs(trace[-1]['distance_m'] - self.brake_distance)
                if trace and self.brake_distance is not None else None,
            'stop_angle_rad': abs(trace[-1]['angle_rad'] - self.brake_angle)
                if trace and self.brake_angle is not None else None,
        }
        if status == 'steady':
            sample[speed_key] = measured
            if kind == 'linear':
                yaw_rate = trend([(row['time_s'], row['angle_rad']) for row in tail]) or 0.0
                sample['wheels'] = {
                    side: {'duty': median([row['actual_duty'][i] for row in tail if row['actual_duty'][i] is not None] or [duty]),
                           'speed_mps': measured + sign * self.wheel_track * yaw_rate / 2}
                    for i, (side, sign) in enumerate((('left', -1), ('right', 1)))}
        elif status == 'deadzone':
            sample[speed_key] = 0.0
            if kind == 'linear':
                sample['wheels'] = {
                    side: {'duty': median([row['actual_duty'][i] for row in active if row['actual_duty'][i] is not None] or [duty]),
                           'speed_mps': 0.0}
                    for i, side in enumerate(('left', 'right'))}
        self.samples.append(sample)
        self.experiment_trace = []
        self.get_logger().info(f'{kind} duty {duty:+.4f}: {status} ({sample["ending"]})')

    def _experiment_tick(self, kind, duty, now_ns):
        self._record_experiment(kind)
        if self.state == 'run':
            if self.workbench_phase:
                elapsed = self._elapsed(now_ns)
                time_limit = self.linear_max_on_time if kind == 'linear' else self.angular_max_on_time
                field = 'distance_m' if kind == 'linear' else 'angle_rad'
                min_rate = 0.03 if kind == 'linear' else 0.05
                tol_min = 0.03 if kind == 'linear' else 0.04
                steady_reached = False
                if elapsed >= 1.2:
                    recent = [row for row in self.experiment_trace if row['time_s'] >= elapsed - 0.7]
                    if len(recent) >= 5 and recent[-1]['time_s'] - recent[0]['time_s'] >= 0.45:
                        mid = len(recent) // 2
                        v0 = trend([(row['time_s'], row[field]) for row in recent[:mid + 1]])
                        v1 = trend([(row['time_s'], row[field]) for row in recent[mid:]])
                        if v0 > min_rate and v1 > min_rate and abs(v0 - v1) <= max(tol_min, 0.10 * 0.5 * (v0 + v1)):
                            steady_reached = True
                if not steady_reached and elapsed < time_limit:
                    self._publish_ramped(duty if kind == 'linear' else 0.0, duty if kind == 'angular' else 0.0, now_ns)
                    return
                self._ramp_stop(now_ns)
                self.brake_time = elapsed
                self.motion_limit = 'steady_early' if steady_reached else 'time_limit'
                last = self.experiment_trace[-1] if self.experiment_trace else {}
                self.brake_distance = last.get('distance_m')
                self.brake_angle = last.get('angle_rad')
                self._start_state('stop', now_ns)
                return
            limit = self.max_segment_distance if kind == 'linear' else self.max_segment_angle
            # Simulation full-duty braking used about 0.42 m after the last pose sample.
            full_duty_reserve = 0.65 if kind == 'linear' else 1.4
            reserve = min(full_duty_reserve, 0.8 * limit) * abs(duty)
            remaining = limit - self.movement
            if remaining > reserve and self._elapsed(now_ns) < self.max_on_time:
                self._publish_ramped(duty if kind == 'linear' else 0.0, duty if kind == 'angular' else 0.0, now_ns)
                return
            self._ramp_stop(now_ns)
            self.brake_time = self._elapsed(now_ns)
            self.motion_limit = 'motion_limit' if remaining <= reserve else 'time_limit'
            last = self.experiment_trace[-1] if self.experiment_trace else {}
            self.brake_distance = last.get('distance_m')
            self.brake_angle = last.get('angle_rad')
            self._start_state('stop', now_ns)
            return

        self._ramp_stop(now_ns)
        stopped = [row for row in self.experiment_trace if row['time_s'] > self.brake_time]
        tail = [row for row in stopped if stopped[-1]['time_s'] - row['time_s'] <= 0.65]
        still = (len(tail) >= 3 and tail[-1]['time_s'] - tail[0]['time_s'] >= 0.25
                 and max(row['distance_m'] for row in tail) - min(row['distance_m'] for row in tail) < 0.015
                 and max(row['angle_rad'] for row in tail) - min(row['angle_rad'] for row in tail) < 0.03)
        if still and self.stop_observed_at is None:
            self.stop_observed_at = tail[0]['time_s']
        if not still:
            self.stop_observed_at = None
        if self.workbench_phase:
            settled_early = self._elapsed(now_ns) >= 0.7 and all(self.brakes) and abs(self.lidar_speed) < 0.03
            if self._elapsed(now_ns) < min(self.stop_time, 1.2) and not settled_early:
                return
            self._finish_experiment(kind, duty)
            self._advance(now_ns)
            return
        if self._elapsed(now_ns) < self.stop_time:
            return
        if not still:
            self._fail('vehicle did not settle after braking')
            return
        try:
            total_limit = self.max_segment_distance if kind == 'linear' else self.max_segment_angle
            if self.movement > total_limit:
                self._fail('motion budget exceeded during braking')
            else:
                self._finish_experiment(kind, duty)
                self._advance(now_ns)
        except (RuntimeError, OSError, ValueError) as error:
            self._fail(str(error))

    def _advance(self, now_ns, skipped=False):
        self.step_index += 1
        prev = self.samples[-1] if self.samples else {}
        hit_deadzone = self.workbench_phase and not skipped and prev.get('status') == 'deadzone'
        if self.workbench_phase:
            if hit_deadzone:
                self.forced_complete = True
            self._save()
        if hit_deadzone:
            _, duty = self.sequence[self.step_index - 1]
            self.hint = '已测到起步死区（%.1f%% 记为 0 速），标定自动完成' % (abs(duty) * 100)
            self.state = 'done'
            self._publish_status()
            if self.exit_on_done:
                rclpy.shutdown()
            return
        if self.step_index >= len(self.sequence):
            self._save()
            self.hint = '标定完成，结果已保存至 %s' % self.output_path
            self.state = 'done'
            self._publish_status()
            if self.exit_on_done:
                rclpy.shutdown()
        elif self.workbench_phase:
            kind, duty = self.sequence[self.step_index - 1]
            if skipped:
                summary = '已跳过第 %d 档（%.1f%%）' % (self.step_index, abs(duty) * 100)
            elif kind == 'linear' and 'speed_mps' in prev:
                summary = '上一档稳态速度 %.2f m/s' % prev['speed_mps']
            elif kind == 'angular' and 'angular_speed_radps' in prev:
                summary = '上一档角速度 %.1f °/s' % math.degrees(prev['angular_speed_radps'])
            else:
                summary = '上一档（%.1f%%）已记录' % (abs(duty) * 100)
            self._enter_await_a(now_ns, summary)
        else:
            self._begin_sample(now_ns)

    def _runway_reserve(self):
        speed = abs(self.lidar_speed)
        return .16 + .25 * speed + speed * speed / (2.0 * self.safety_deceleration)

    def _begin_sample(self, now_ns):
        self._start_state('run', now_ns)

    def _reposition(self, now_ns):
        self.hint = '正在移动到试跑线另一端' if self.state == 'positioning' else '正在停稳'
        distance = self.reposition_target - self.position
        if self.state == 'positioning':
            if abs(distance) <= self._runway_reserve():
                self._ramp_stop(now_ns)
                self._start_state('position_settle', now_ns)
            elif self._elapsed(now_ns) > max(15.0, self.max_segment_distance / .12):
                self._fail('未能到达试跑线端点')
            else:
                self._publish_ramped(math.copysign(.65 * self.duty_limit, distance), 0.0, now_ns)
        else:
            self._ramp_stop(now_ns)
            if self._elapsed(now_ns) >= self.stop_time:
                if (abs(distance) > min(.65, self.max_segment_distance * .26)
                        or abs(self.lidar_speed) > .05 or abs(self.imu_wz) > .10):
                    self._fail('未在试跑线端点停稳')
                    return
                self._start_state('run', now_ns)

    def _response_time(self, kind):
        field, speed = ('distance_m', 'speed_mps') if kind == 'linear' else ('angle_rad', 'angular_speed_radps')
        experiments = []
        for sample in self.samples:
            if sample['kind'] != kind or speed not in sample or sample[speed] == 0:
                continue
            if sample.get('onset_s') is None or sample.get('stop_command_s') is None:
                continue
            rows = [row for row in sample['trace']
                    if sample['onset_s'] <= row['time_s'] < sample['stop_command_s']]
            if len(rows) >= 8:
                experiments.append((rows, sample[speed], sample['duty']))
        if not experiments:
            return None, None

        def duty_of(row):
            left, right = row['actual_duty']
            return 0.5 * (left + right) if kind == 'linear' else 0.5 * (right - left)

        def residuals(tau, experiment):
            rows, rate, _ = experiment
            tail = [row for row in rows if row['time_s'] >= rows[-1]['time_s'] - 0.85]
            u_steady = median([duty_of(row) for row in tail])
            if abs(u_steady) < 1e-4:
                return [0.0]
            first = rows[0]
            v = 0.0
            x = first[field]
            errors = []
            for prev, row in zip(rows, rows[1:]):
                dt = row['time_s'] - prev['time_s']
                v_target = rate * (duty_of(row) / u_steady)
                v_next = v + (v_target - v) * (-math.expm1(-dt / tau))
                x += 0.5 * (v + v_next) * dt
                v = v_next
                errors.append(row[field] - x)
            return errors

        def error(tau):
            return sum(sum((value / abs(experiment[1])) ** 2 for value in residuals(tau, experiment))
                       for experiment in experiments)

        holdout = experiments.pop() if len(experiments) >= 3 else None
        trials = [0.02 * 1.08 ** i for i in range(66)]
        estimate = min(trials, key=error)
        if estimate in (trials[0], trials[-1]):
            return None, None
        validation = None
        if holdout:
            errors = residuals(estimate, holdout)
            validation = {'duty': holdout[2], 'trajectory_rmse': math.sqrt(statistics.mean(v * v for v in errors)),
                          'unit': 'm' if kind == 'linear' else 'rad'}
        return round(estimate, 4), validation

    def _finish_step(self):
        kind, duty = self.sequence[self.step_index]
        run_samples = [sample for sample in self.step_samples if sample[0] == 'run']
        hold_samples = [sample for sample in self.step_samples if sample[0] == 'hold']
        if len(hold_samples) < 10:
            raise RuntimeError('not enough steady-state lidar/IMU samples')
        sample = {
            'kind': kind,
            'duty': duty,
            'max_lateral_error_m': self.max_lateral_seen,
        }
        if kind == 'linear':
            sample.update({
                'speed_mps': median([sample[1] for sample in hold_samples]),
                'lidar_speed_mps': median([sample[2] for sample in hold_samples]),
                'distance_m': self.travel_distance,
                'acceleration_mps2': trend([(sample[5], sample[1]) for sample in run_samples]),
            })
            self.get_logger().info(
                'linear duty %+.2f: speed %+.3f m/s, distance %+.2f m'
                % (duty, sample['speed_mps'], self.travel_distance))
        else:
            sample.update({
                'angular_speed_radps': median([sample[3] for sample in hold_samples]),
                'lidar_angular_speed_radps': median([sample[4] for sample in hold_samples]),
                'angle_rad': self.lidar_yaw - self.start_lidar_yaw,
                'angular_acceleration_radps2': trend(
                    [(sample[5], sample[3]) for sample in run_samples]),
            })
            self.get_logger().info(
                'angular duty %+.2f: rate %+.3f rad/s, angle %+.2f rad'
                % (duty, sample['angular_speed_radps'], sample['angle_rad']))
        sample.update(
            body_speed_mps=median([row[1] for row in hold_samples]),
            body_yaw_rate_radps=median([row[3] for row in hold_samples]),
            measurement_count=len(hold_samples),
            measurement_span_s=hold_samples[-1][5] - hold_samples[0][5],
            measurement_begin_s=hold_samples[0][5],
            measurement_end_s=hold_samples[-1][5],
            wheels={})
        for index, side in enumerate(('left', 'right')):
            direction = -1.0 if side == 'left' else 1.0
            values = [row[1] + direction * self.wheel_track * row[3] / 2.0 for row in hold_samples]
            lidar_values = [row[2] + direction * self.wheel_track * row[4] / 2.0 for row in hold_samples]
            sample['wheels'][side] = {
                'duty': median([row[6 + index] for row in hold_samples]),
                'speed_mps': median(values),
                'lidar_speed_mps': median(lidar_values),
                'speed_stddev_mps': statistics.pstdev(values),
                'braking_fraction': sum(row[8 + index] for row in hold_samples) / len(hold_samples),
            }
        self.samples.append(sample)

    def _wheel_curve(self, side):
        signs = (1.0,) if self.workbench_phase else (1.0, -1.0)
        curve = []
        for sign in signs:
            points = [sample['wheels'][side] for sample in self.samples
                      if sample['kind'] == 'linear' and 'wheels' in sample
                      and sample['wheels'][side]['duty'] * sign > 0.0]
            if not points and self.iterations < 0:
                raise ValueError(side + ' wheel lacks a forward or reverse calibration')
            previous = 0.0
            for point in sorted(points, key=lambda item: abs(item['duty'])):
                if point['speed_mps'] * sign < -0.03:
                    raise ValueError(side + ' wheel calibration direction mismatch')
                previous = max(previous, max(0.0, point['speed_mps'] * sign))
                curve.append({'duty': point['duty'], 'speed_mps': sign * previous})
        return curve

    def _curve(self, kind):
        signs = (1.0,) if self.workbench_phase else (1.0, -1.0)
        curve = []
        value_name = 'speed_mps' if kind == 'linear' else 'angular_speed_radps'
        for sign in signs:
            previous = 0.0
            samples = [sample for sample in self.samples
                       if sample['kind'] == kind and value_name in sample and sample['duty'] * sign > 0.0]
            for sample in sorted(samples, key=lambda item: abs(item['duty'])):
                value = max(previous, abs(sample[value_name]))
                previous = value
                curve.append({'duty': sample['duty'], value_name: sign * value})
        return curve

    def _save(self):
        document = {
            'version': 3,
            'model': 'straight-line equivalent left/right wheel speeds with body yaw feedforward',
            'wheel_track_m': self.wheel_track,
            'wheel_curves': {side: self._wheel_curve(side) for side in ('left', 'right')},
            'wheel_model_scope': 'linear PWM excitation only; body vx +/- track*wz/2, not encoder speed or skid-slip identification',
            'measurement_sources': ['NDT lidar pose', 'IMU acceleration and yaw rate', 'actual left/right duty'],
            'max_segment_distance_m': self.max_segment_distance,
            'imu_forward_offset_m': self.imu_forward_offset,
            'imu_accel_sign': self.imu_accel_sign,
            'imu_static_bias_mps2': self.accel_bias,
            'imu_static_gyro_bias_radps': self.gyro_bias,
            'warmup': {
                'keyframes': self.ndt_keyframes,
                'map_points': self.ndt_map_points,
                'push_path_m': round(self.push_path_m, 3),
                'explored_back_m': round(self.explored_back_m, 3),
                'explored_front_m': round(self.explored_front_m, 3),
            },
            'samples': self.samples,
            'curve': self._curve('linear'),
            'angular_curve': self._curve('angular'),
        }
        if self.workbench_phase == 'linear':
            document['linear_direction'] = 'forward_mirrored_reverse'
        if self.iterations >= 0:
            linear_tau, linear_validation = self._response_time('linear')
            angular_tau, angular_validation = self._response_time('angular')
            document['experiment'] = {
                'halving_iterations': self.iterations,
                'max_angle_rad': self.max_segment_angle,
                'max_on_time_s': self.linear_max_on_time if self.workbench_phase == 'linear' else (
                    self.angular_max_on_time if self.workbench_phase == 'angular' else self.max_on_time),
                'linear_max_on_time_s': self.linear_max_on_time,
                'angular_max_on_time_s': self.angular_max_on_time,
                'linear_time_constant_s': linear_tau,
                'angular_time_constant_s': angular_tau,
                'validation': {'linear': linear_validation, 'angular': angular_validation},
                'complete': self.forced_complete or self.step_index >= len(self.sequence),
            }
        os.makedirs(os.path.dirname(self.output_path), exist_ok=True)
        temporary = self.output_path + '.tmp'
        with open(temporary, 'w', encoding='utf-8') as handle:
            json.dump(document, handle, indent=2, sort_keys=True)
            handle.write('\n')
        os.replace(temporary, self.output_path)
        self.get_logger().info('calibration curves saved: %s' % self.output_path)

    def _fail(self, message):
        self.get_logger().error('calibration aborted: %s' % message)
        self.hint = '标定已中止：%s' % message
        self.stop()
        if self.workbench_phase:
            self.abort_brake_until_ns = self.get_clock().now().nanoseconds + 1_000_000_000
        if not self.workbench_phase:
            self._request_coast_async(False)
        if self.iterations >= 0 and self.step_index < len(self.sequence) and self.experiment_trace:
            self._finish_experiment(*self.sequence[self.step_index], interrupt=message)
        if self.iterations >= 0 and self.samples:
            try:
                self._save()
            except (OSError, ValueError) as error:
                self.get_logger().error(f'could not save interrupted experiment: {error}')
        self.exit_code = 1
        self.state = 'done'
        self._publish_status()
        if self.exit_on_done:
            rclpy.shutdown()

    def _tick(self):
        if self.state == 'done':
            if self.workbench_phase and self.get_clock().now().nanoseconds < self.abort_brake_until_ns:
                self.stop()
            return
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= 0:
            return

        if self.state in ('static', 'run', 'hold', 'stop', 'positioning', 'position_settle'):
            if not self._check_drive_safety(now_ns):
                return

        measurement = (self.latest_ekf_pose or self.latest_lidar_pose) if self.workbench_phase == 'manual' else self.latest_lidar_pose
        if measurement is None or measurement.header.frame_id != 'map':
            return
        stamp_ns = measurement.header.stamp.sec * 1000000000 + measurement.header.stamp.nanosec
        if not self.workbench_phase:
            if now_ns - stamp_ns > 1_000_000_000:
                if self.state in ('run', 'hold', 'stop', 'positioning', 'position_settle'):
                    self._fail('lidar pose timed out')
                return
        elif now_ns - stamp_ns > 3_500_000_000 and self.state == 'run' and self.iterations >= 0:
            self._ramp_stop(now_ns)
            self.brake_time = self._elapsed(now_ns)
            self.motion_limit = 'pose_gap'
            last = self.experiment_trace[-1] if self.experiment_trace else {}
            self.brake_distance = last.get('distance_m')
            self.brake_angle = last.get('angle_rad')
            self._start_state('stop', now_ns)
            return
        if self.workbench_phase == 'manual':
            pose_updated = stamp_ns > (self.last_estimate_ns or 0)
            if pose_updated:
                self._update_estimate(stamp_ns, measurement)
                if self.state == 'done':
                    return
            self._manual_tick(now_ns, pose_updated)
            return

        if stamp_ns > (self.last_estimate_ns or 0):
            self._update_estimate(stamp_ns, measurement)
            if self.state == 'done':
                return

        if self.state == 'wait_tf':
            if not self._scans_ready(now_ns):
                return
            if not self.workbench_phase:
                self.stop()
            self.warmup_x0 = self.raw_x
            self.warmup_y0 = self.raw_y
            self.warmup_yaw0 = self.raw_yaw
            self.visited_xy = [(self.raw_x, self.raw_y)]
            if self.workbench_phase:
                self._start_state('warmup', now_ns)
                return
            if not self.require_warmup:
                self._begin_locking(now_ns)
                return
            self._request_coast_async(True)
            self._start_state('warmup', now_ns)
            if self.auto_push:
                self.sim_push_phase = 'forward'
                self.sim_push_phase_ns = now_ns
                self.hint = '电机已悬空，正在自动执行仿真往返手推建图…'
            else:
                self.hint = '电机已自动悬空：请前后手推载具建立局部图，停稳后在网页点击「锁定局部图并开始标定」或终端按回车'
            self.get_logger().info(
                'warmup ready: motor set to COAST; push forward/back to build session local map, '
                'then click Start in web dashboard or press Enter')
            return

        if self.state == 'warmup':
            if self.workbench_phase:
                if not self._base_ready(now_ns):
                    self.hint = '等待底盘连接或解除停止…'
                else:
                    self._enter_await_a(now_ns)
                return
            if self.motor_state != 'COAST' and self._elapsed(now_ns) > 0.5:
                self._request_coast_async(True)
            self._tick_sim_push(now_ns)
            if self.stdin_start_requested:
                self.stdin_start_requested = False
                ok, reason = self._can_start_calibration(now_ns)
                if ok:
                    self._begin_locking(now_ns)
                else:
                    self.hint = reason
                    self.get_logger().warn('cannot start calibration yet: %s' % reason)
            elif self.sim_push_phase is None:
                ok, reason = self._can_start_calibration(now_ns)
                if ok:
                    self.hint = (
                        '局部图已就绪（关键帧 %d，已推 %.1f m）。确认前后无障碍后点击「锁定局部图并开始标定」或按回车'
                        % (self.ndt_keyframes, self.push_path_m)
                    )
                else:
                    self.hint = reason
            return

        if self.state == 'await_a':
            ready, reason = self._can_start_step(now_ns)
            kind, duty = self.sequence[self.step_index]
            if not ready:
                self.hint = ('%s · %s' % (self.await_notice, reason)) if self.await_notice else reason
            else:
                if kind == 'linear':
                    label = '前进 %.1f%%' % (abs(duty) * 100)
                    action = '请摆正车头并向前推顺前轮，按手柄 A 键开始'
                else:
                    label = '%s旋转 %.1f%%' % ('逆时针' if duty > 0 else '顺时针', abs(duty) * 100)
                    action = '请确认周围安全，按手柄 A 键开始'
                prompt = '第 %d/%d 档（%s）：%s' % (self.step_index + 1, len(self.sequence), label, action)
                if self.joy_active:
                    prompt += '（按 A 自动放行摇杆）'
                self.hint = ('%s · %s' % (self.await_notice, prompt)) if self.await_notice else prompt
            if self.confirm_requested:
                self.confirm_requested = False
                self.await_notice = ''
                if not ready:
                    self.hint = reason
                elif self.joy_active:
                    self.joy_release_pub.publish(Empty())
                    self._start_state('releasing_joy', now_ns)
                    self.hint = '正在自动放行手柄接管…'
                else:
                    self._begin_locking(now_ns)
            return

        if self.state == 'releasing_joy':
            if self.joy_active is False:
                self._begin_locking(now_ns)
            elif self._elapsed(now_ns) >= 0.6:
                self._enter_await_a(now_ns, '请先松开手柄摇杆和刹车，再按 A 键开始')
            return

        if self.state == 'cooldown':
            self.stop()
            if self._elapsed(now_ns) >= 0.6:
                self._enter_await_a(now_ns, self.pending_notice)
            return

        if self.state in ('locking_coast', 'locking_map'):
            self.stop()
            name = '/vehicle/coast' if self.state == 'locking_coast' else '/ndt/freeze_map'
            if self.pending_future is None:
                self._fail('missing request for ' + name)
                return
            if not self.pending_future.done():
                if now_ns >= self.pending_deadline_ns:
                    self._fail('timed out waiting for ' + name)
                return
            try:
                res = self.pending_future.result()
            except Exception as error:
                self._fail(name + ': ' + str(error))
                return
            if res is None or not res.success:
                self._fail(name + ': ' + (res.message if res else 'no response'))
                return
            if self.state == 'locking_coast':
                self.pending_future = self._request_freeze_async(True)
                self.pending_deadline_ns = now_ns + int(2.5e9)
                self._start_state('locking_map', now_ns)
            else:
                self.pending_future = None
                if not self._check_drive_safety(now_ns):
                    return
                self._lock_runway_origin()
                self.static_gyros.clear()
                self.hint = '局部图已锁定，正在静止采集 IMU 零偏…'
                self._start_state('static', now_ns)
            return

        if self.state == 'static':
            self.stop()
            if self.workbench_phase:
                if self._elapsed(now_ns) >= min(self.static_time, 0.35):
                    self.accel_bias = median(self.static_accels) if self.static_accels else 0.0
                    self.gyro_bias = median(self.static_gyros) if self.static_gyros else 0.0
                    self._begin_sample(now_ns)
                return
            imu_ready = len(self.static_accels) >= 20 and len(self.static_gyros) >= 20
            if (self._elapsed(now_ns) >= self.static_time and imu_ready) or self._elapsed(now_ns) >= self.static_time:
                if not imu_ready:
                    self._fail('insufficient stationary IMU samples')
                    return
                self.accel_bias = median(self.static_accels)
                self.gyro_bias = median(self.static_gyros)
                self.get_logger().info('IMU static bias: %+.4f m/s^2, %+.5f rad/s'
                                       % (self.accel_bias, self.gyro_bias))
                self._begin_sample(now_ns)
            return

        if self.state in ('positioning', 'position_settle'):
            self._reposition(now_ns)
            return

        kind, duty = self.sequence[self.step_index]
        self.hint = '正在标定 %d/%d：%s duty %+.2f（阶段：%s）' % (
            self.step_index + 1, len(self.sequence),
            '线速度' if kind == 'linear' else '角速度', duty, self.state)

        if self.iterations >= 0:
            self._experiment_tick(kind, duty, now_ns)
            return

        if self.state in ('run', 'hold') and kind == 'linear':
            if abs(self.travel_distance) > self.max_segment_distance:
                self._fail('segment distance limit %.2f m reached; use a larger --space for this duty'
                           % self.max_segment_distance)
                return
            if self.position > self.max_segment_distance + 1.0:
                self._fail('forward runway limit %.2f m reached' % self.max_segment_distance)
                return
            reverse_limit = min(self.explored_back_m - 1.5, -self.reverse_origin_margin)
            if self.position < reverse_limit:
                self._fail('reverse drift %.2f m exceeded safe start boundary %.2f m'
                           % (self.position, reverse_limit))
                return
            if self.max_lateral_seen > self.max_lateral_error:
                self._fail('lateral error limit reached; keep the lane clear')
                return

        if self.state in ('run', 'hold'):
            self._publish_ramped(duty if kind == 'linear' else 0.0,
                                 0.0 if kind == 'linear' else duty, now_ns)
            self._collect_sample(self.state)
            if self.state == 'done':
                return
            duration = self.run_time if self.state == 'run' else self.hold_time
            if self._elapsed(now_ns) >= duration:
                hold_count = sum(sample[0] == 'hold' for sample in self.step_samples)
                if self.state == 'hold' and hold_count < 10:
                    self.hint = '有效稳态测量 %d/10，正在延长采集窗…' % hold_count
                    if self._elapsed(now_ns) >= self.hold_time + 3.0:
                        self._fail('only %d independent steady-state measurements after extended hold' % hold_count)
                    return
                self._start_state('hold' if self.state == 'run' else 'stop', now_ns)
            return

        if self.state == 'stop':
            self._ramp_stop(now_ns)
            if self._elapsed(now_ns) >= self.stop_time:
                try:
                    self._finish_step()
                    self._advance(now_ns)
                except (RuntimeError, ValueError, OSError) as error:
                    self._fail(str(error))


def main():
    rclpy.init()
    node = DriveCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.exit_code = 130
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        if rclpy.ok():
            if node.workbench_phase == 'manual' and node.manual_segments:
                node._save_manual()
            if node.workbench_phase != 'manual':
                node.stop()
            if not node.workbench_phase:
                node._request_coast_async(False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(node.exit_code)


if __name__ == '__main__':
    main()
