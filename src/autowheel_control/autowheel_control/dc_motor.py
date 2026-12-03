#!/usr/bin/env python3
"""12 V geared DC motors aligned with the real wheelchair factory curve.

duty in [-1, 1] is the H-bridge command with 0.03 deadzone and nonlinear
saturated speed-duty characteristic matching calibration/real_drive.json
(0.03 -> 0 m/s, 0.50 -> 1.00 m/s, 1.00 -> 1.91 m/s).

Supports the same arbitration surface as real_base:
- /joy/raw_wheels, /joy/cmd_vel, /joy/brake, /joy/release, /joy/connected
- /pwm (open-loop duty) and /cmd_vel (pure open-loop feedforward)
- /vehicle/stop, /vehicle/coast, /vehicle/motor_state, /vehicle/base_connected, /vehicle/trim
"""

import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker

from autowheel_control.drive_feedforward import DriveFeedforward


FACTORY_WHEEL_CURVE = (
    (0.03, 0.0),
    (0.05, 0.04),
    (0.10, 0.15),
    (0.20, 0.37),
    (0.30, 0.58),
    (0.40, 0.80),
    (0.50, 1.00),
    (0.60, 1.20),
    (0.70, 1.39),
    (0.80, 1.57),
    (0.90, 1.74),
    (1.00, 1.91),
)


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def wheel_speed_for_duty(duty, deadzone=0.03):
    mag = abs(duty)
    if mag <= deadzone:
        return 0.0
    sign = 1.0 if duty > 0.0 else -1.0
    pts = FACTORY_WHEEL_CURVE
    if mag <= pts[0][0]:
        return 0.0
    for (d0, v0), (d1, v1) in zip(pts, pts[1:]):
        if mag <= d1:
            ratio = (mag - d0) / max(d1 - d0, 1e-6)
            return sign * (v0 + ratio * (v1 - v0))
    return sign * pts[-1][1]


class DcMotor(Node):
    def __init__(self):
        super().__init__('dc_motor')
        self.declare_parameter('tau_stall', 20.0)
        self.declare_parameter('v_no_load', 1.95)
        self.declare_parameter('deadzone_duty', 0.03)
        self.declare_parameter('wheel_radius', 0.145)
        self.declare_parameter('track', 0.51)
        self.declare_parameter('v_full', 1.91)
        self.declare_parameter('yaw_gain', 2.0)
        self.declare_parameter('min_yaw_duty', 0.05)
        self.declare_parameter('forward_sign', -1.0)
        self.declare_parameter('cmd_timeout', 0.25)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('left_trim_pm', 1000)
        self.declare_parameter('right_trim_pm', 1000)
        self.declare_parameter('brake_torque', 12.0)
        self.declare_parameter('brake_speed_threshold', 0.05)
        self.declare_parameter('gear_damping', 0.8)
        self.declare_parameter('gear_friction', 1.5)
        self.declare_parameter('v_droop', 0.08)
        self.declare_parameter('coast', False)
        self.declare_parameter('left_joint', 'rear_left_wheel_joint')
        self.declare_parameter('right_joint', 'rear_right_wheel_joint')

        self.tau_stall = float(self.get_parameter('tau_stall').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        v_no_load = float(self.get_parameter('v_no_load').value)
        self.omega_nl = v_no_load / self.wheel_radius
        self.deadzone_duty = float(self.get_parameter('deadzone_duty').value)
        self.track = float(self.get_parameter('track').value)
        self.v_full = float(self.get_parameter('v_full').value)
        self.yaw_gain = float(self.get_parameter('yaw_gain').value)
        self.min_yaw_duty = float(self.get_parameter('min_yaw_duty').value)
        self.forward_sign = float(self.get_parameter('forward_sign').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.trim_left_pm = int(self.get_parameter('left_trim_pm').value)
        self.trim_right_pm = int(self.get_parameter('right_trim_pm').value)
        self.brake_torque = float(self.get_parameter('brake_torque').value)
        self.brake_speed_threshold = float(self.get_parameter('brake_speed_threshold').value)
        self.gear_damping = float(self.get_parameter('gear_damping').value)
        self.gear_friction = float(self.get_parameter('gear_friction').value)
        self.v_droop = max(0.02, float(self.get_parameter('v_droop').value))
        self.coast = bool(self.get_parameter('coast').value)
        self.left_joint = self.get_parameter('left_joint').value
        self.right_joint = self.get_parameter('right_joint').value
        self.feedforward = None
        self.angular_feedforward = None
        calibration_file = self.get_parameter('calibration_file').value
        if calibration_file:
            try:
                self._load_calibration(calibration_file)
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().error(f'cannot load feedforward {calibration_file}: {exc}; using factory curve')
        self.add_on_set_parameters_callback(self._set_parameters)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.left_pub = self.create_publisher(
            Float64, '/model/autowheel/joint/rear_left_wheel_joint/cmd_force', qos)
        self.right_pub = self.create_publisher(
            Float64, '/model/autowheel/joint/rear_right_wheel_joint/cmd_force', qos)
        self.left_duty_pub = self.create_publisher(Float64, '/duty/left', qos)
        self.right_duty_pub = self.create_publisher(Float64, '/duty/right', qos)
        self.left_brake_pub = self.create_publisher(Bool, '/brake/left', qos)
        self.right_brake_pub = self.create_publisher(Bool, '/brake/right', qos)
        self.status_pub = self.create_publisher(Marker, '/vehicle/control_status', qos)
        self.motor_state_pub = self.create_publisher(String, '/vehicle/motor_state', qos)
        self.stop_state_pub = self.create_publisher(Bool, '/vehicle/stop_latched', qos)
        self.base_connected_pub = self.create_publisher(Bool, '/vehicle/base_connected', qos)
        self.trim_pub = self.create_publisher(String, '/vehicle/trim', qos)
        self.joy_state_pub = self.create_publisher(String, '/joy/control_state', qos)
        self.cancel_nav_pub = self.create_publisher(Empty, '/web/cancel_navigation', qos)
        self.hand_push_pub = self.create_publisher(Twist, '/hand_push', qos)
        self.hand_push_enabled_pub = self.create_publisher(Bool, '/vehicle/hand_push_enabled', qos)
        self.coast_service = self.create_service(SetBool, '/vehicle/coast', self._set_coast)
        self.stop_service = self.create_service(SetBool, '/vehicle/stop', self._set_stop)
        self.stop_latched = False
        self.web_manual = False
        self.status_ticks = 0

        self.create_subscription(Twist, '/pwm', self._on_pwm, qos)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, qos)
        self.create_subscription(Twist, '/joy/cmd_vel', self._on_joy_cmd, qos)
        self.create_subscription(Twist, '/joy/raw_wheels', self._on_joy_raw, qos)
        self.create_subscription(Bool, '/joy/brake', self._on_joy_brake, qos)
        self.create_subscription(Empty, '/joy/release', self._on_joy_release, qos)
        self.create_subscription(Bool, '/joy/connected', self._on_joy_connected, qos)
        self.create_subscription(String, '/joy/calibration_state', self._on_joy_cal_state, qos)
        self.create_subscription(Bool, '/web/manual_control', self._on_web_manual, qos)
        self.create_subscription(Twist, '/vehicle/push_cmd', self._on_push_cmd, qos)
        self.create_subscription(JointState, '/joint_states', self._on_joints, qos)
        self.create_subscription(Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)

        self._pwm = None
        self._pwm_ns = None
        self._cmd = Twist()
        self._cmd_ns = None
        self._joy_cmd = None
        self._joy_cmd_ns = None
        self._joy_raw = None
        self._joy_raw_ns = None
        self._joy_brake = False
        self._joy_brake_ns = None
        self._joy_connected = False
        self._joy_cal_mode = 'velocity'
        self._joy_takeover = False
        self._push_cmd = Twist()
        self._push_ns = None
        self._push_active = False
        self._omega = {self.left_joint: 0.0, self.right_joint: 0.0}
        self._braking = {self.left_joint: True, self.right_joint: True}
        self._omega_ns = None
        self._miss_ticks = 0
        self._imu_wz = 0.0
        self._imu_ns = None

        period = 1.0 / float(self.get_parameter('publish_rate').value)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            'dc motor: aligned factory curve (0.03 deadzone, 1.91 m/s max, stall %.2f N.m)'
            % self.tau_stall
        )

    def _load_calibration(self, path):
        linear = DriveFeedforward(path) if path else None
        angular = DriveFeedforward(path, kind='angular') if path else None
        self.feedforward, self.angular_feedforward = linear, angular
        if path:
            self.get_logger().info(f'loaded drive calibration {path}')

    def _set_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'calibration_file':
                try:
                    self._load_calibration(parameter.value)
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    return SetParametersResult(successful=False, reason=str(exc))
            elif parameter.name == 'left_trim_pm':
                val = int(parameter.value)
                if not 500 <= val <= 1500:
                    return SetParametersResult(successful=False, reason='left_trim_pm must be in [500, 1500]')
                self.trim_left_pm = val
            elif parameter.name == 'right_trim_pm':
                val = int(parameter.value)
                if not 500 <= val <= 1500:
                    return SetParametersResult(successful=False, reason='right_trim_pm must be in [500, 1500]')
                self.trim_right_pm = val
        return SetParametersResult(successful=True)

    def _take_over(self):
        if not self._joy_takeover:
            self.cancel_nav_pub.publish(Empty())
        self._joy_takeover = True
        self.coast = False
        self._pwm_ns = None
        self._cmd_ns = None

    def _on_pwm(self, msg):
        if self._joy_takeover:
            return
        self._pwm = msg
        self._pwm_ns = self.get_clock().now().nanoseconds

    def _on_web_manual(self, msg):
        if self.web_manual != msg.data:
            self.web_manual = msg.data
            self._cmd_ns = None

    def _on_cmd(self, msg):
        if self.web_manual or self._joy_takeover:
            return
        self._cmd = msg
        self._cmd_ns = self.get_clock().now().nanoseconds

    def _on_joy_cmd(self, msg):
        self._joy_cmd = msg
        self._joy_cmd_ns = self.get_clock().now().nanoseconds
        if not self._joy_brake and (msg.linear.x != 0.0 or msg.angular.z != 0.0):
            self._take_over()

    def _on_joy_raw(self, msg):
        self._joy_raw = msg
        self._joy_raw_ns = self.get_clock().now().nanoseconds
        if not self._joy_brake and (msg.linear.x != 0.0 or msg.linear.y != 0.0):
            self._take_over()

    def _on_joy_brake(self, msg):
        self._joy_brake = bool(msg.data)
        if self._joy_brake:
            self._joy_brake_ns = self.get_clock().now().nanoseconds
            self._take_over()

    def _on_joy_release(self, _msg):
        if not self._joy_brake:
            self._joy_takeover = False
            self._pwm_ns = None
            self._cmd_ns = None

    def _on_joy_connected(self, msg):
        self._joy_connected = bool(msg.data)
        if not self._joy_connected:
            self._joy_takeover = False

    def _on_joy_cal_state(self, msg):
        try:
            mode = json.loads(msg.data).get('mode')
            if mode in ('velocity', 'calibration_raw'):
                self._joy_cal_mode = mode
        except (ValueError, TypeError):
            pass

    def _on_push_cmd(self, msg):
        if not self.coast or self.stop_latched:
            return
        self._push_cmd = msg
        self._push_ns = self.get_clock().now().nanoseconds

    def _on_imu(self, msg):
        self._imu_wz = msg.angular_velocity.z
        self._imu_ns = self.get_clock().now().nanoseconds

    def _on_joints(self, msg):
        for name, vel in zip(msg.name, msg.velocity):
            if name in self._omega:
                self._omega[name] = vel
                self._omega_ns = self.get_clock().now().nanoseconds

    def _fresh(self, stamp_ns):
        if stamp_ns is None:
            return False
        now = self.get_clock().now().nanoseconds
        return (now - stamp_ns) < self.cmd_timeout * 1e9

    def _velocity_to_duties(self, v, w):
        if (abs(v) < 0.04 and abs(w) >= 0.04) or (abs(v) < 0.06 and abs(w) >= 0.15):
            if self.angular_feedforward is not None:
                duty = self.angular_feedforward.duty(w)
            else:
                duty = DriveFeedforward.angular_fallback(w)
            return clamp(-duty, -1.0, 1.0), clamp(duty, -1.0, 1.0)
        track = self.track if (math.isfinite(self.track) and self.track > 0) else 0.51
        offset = w * (track / 2.0)
        left_v = v - offset
        right_v = v + offset
        if self.feedforward is not None:
            left = self.feedforward.duty(left_v)
            right = self.feedforward.duty(right_v)
        else:
            left = DriveFeedforward.fallback(left_v)
            right = DriveFeedforward.fallback(right_v)
        return clamp(left, -1.0, 1.0), clamp(right, -1.0, 1.0)

    def _duties(self):
        if self.stop_latched:
            return 0.0, 0.0
        if (self._joy_brake and self._joy_brake_ns is not None
                and (self.get_clock().now().nanoseconds - self._joy_brake_ns) < 250_000_000):
            return 0.0, 0.0
        if self._joy_takeover:
            if self._joy_cal_mode == 'calibration_raw' and self._fresh(self._joy_raw_ns):
                return clamp(self._joy_raw.linear.x, -1.0, 1.0), clamp(self._joy_raw.linear.y, -1.0, 1.0)
            if self._fresh(self._joy_cmd_ns):
                return self._velocity_to_duties(self._joy_cmd.linear.x, self._joy_cmd.angular.z)
            return 0.0, 0.0
        if self._fresh(self._pwm_ns):
            fwd = self._pwm.linear.x
            yaw = self._pwm.angular.z
            return clamp(fwd - yaw, -1.0, 1.0), clamp(fwd + yaw, -1.0, 1.0)
        if not self._fresh(self._cmd_ns):
            return 0.0, 0.0
        return self._velocity_to_duties(self._cmd.linear.x, self._cmd.angular.z)

    def _torque(self, duty, joint):
        trim_scale = (self.trim_left_pm if joint == self.left_joint else self.trim_right_pm) / 1000.0
        eff_duty = clamp(duty * trim_scale, -1.0, 1.0)
        omega_fwd = self.forward_sign * self._omega.get(joint, 0.0)
        wheel_speed = omega_fwd * self.wheel_radius
        v_target = wheel_speed_for_duty(eff_duty, self.deadzone_duty)
        reversing = (eff_duty * wheel_speed < 0.0 and
                     abs(wheel_speed) > self.brake_speed_threshold)
        braking = abs(v_target) < 1e-4 or reversing
        self._braking[joint] = braking
        if braking:
            if abs(wheel_speed) <= self.brake_speed_threshold:
                return 0.0
            direction = 1.0 if omega_fwd > 0.0 else -1.0
            return -self.forward_sign * self.brake_torque * direction
        omega_target = v_target / self.wheel_radius
        sign = 1.0 if v_target > 0.0 else -1.0
        tau_cap = min(self.tau_stall, 6.0 + max(0.0, self.tau_stall - 6.0) * abs(eff_duty))
        tau = (
            sign * self.gear_friction
            + self.gear_damping * omega_target
            + self.tau_stall * ((v_target - wheel_speed) / self.v_droop)
        )
        tau = clamp(tau, -tau_cap, tau_cap)
        return self.forward_sign * tau

    def _set_stop(self, request, response):
        self.stop_latched = bool(request.data)
        self._pwm_ns = None
        self._cmd_ns = None
        self._push_ns = None
        if self.stop_latched:
            self.coast = False
            self.hand_push_pub.publish(Twist())
            self._push_active = False
        self._publish_push_mode()
        state = 'BRAKE latched' if self.stop_latched else 'BRAKE latch released'
        self.get_logger().info('emergency stop: %s' % state)
        response.success = True
        response.message = state
        return response

    def _set_coast(self, request, response):
        if request.data and self.stop_latched:
            response.success = False
            response.message = 'emergency stop is latched; release it before coasting'
            return response
        self.coast = bool(request.data)
        self._pwm_ns = None
        self._cmd_ns = None
        self._push_ns = None
        if not self.coast:
            self.hand_push_pub.publish(Twist())
            self._push_active = False
        self._publish_push_mode()
        state = 'COAST (H-bridge high/high)' if self.coast else 'BRAKE (H-bridge low/low)'
        self.get_logger().info('motor state requested: %s' % state)
        response.success = True
        response.message = state
        return response

    def _motor_state(self):
        if self.stop_latched:
            return 'ESTOP_LATCHED'
        if self.coast:
            return 'COAST'
        left_braking = self._braking[self.left_joint]
        right_braking = self._braking[self.right_joint]
        if left_braking and right_braking:
            return 'BRAKE'
        if not left_braking and not right_braking:
            return 'DRIVE'
        return 'MIXED'

    def _publish_push_mode(self):
        self.hand_push_enabled_pub.publish(Bool(data=self.coast and not self.stop_latched))

    def _publish_status(self, left_duty, right_duty):
        self.status_ticks += 1
        if self.status_ticks % 10 != 0:
            return
        self._publish_push_mode()
        state = self._motor_state()
        self.motor_state_pub.publish(String(data=state))
        self.stop_state_pub.publish(Bool(data=self.stop_latched))
        self.base_connected_pub.publish(Bool(data=True))
        self.trim_pub.publish(String(data=json.dumps({
            'left_pm': self.trim_left_pm,
            'right_pm': self.trim_right_pm,
            'queried': True,
        })))
        joy_state = 'awaiting_start' if self._joy_takeover else 'released'
        self.joy_state_pub.publish(String(data=joy_state))
        if self.status_pub.get_subscription_count() > 0:
            marker = Marker()
            marker.header.frame_id = 'base_link'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'control_status'
            marker.id = 0
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.z = 0.65
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.22
            marker.color.r = 1.0 if state in ('ESTOP_LATCHED', 'BRAKE', 'MIXED') else 0.35
            marker.color.g = 0.65 if state == 'BRAKE' else (0.35 if state in ('ESTOP_LATCHED', 'MIXED') else 0.9)
            marker.color.b = 0.8 if state == 'COAST' else 0.35
            marker.color.a = 1.0
            marker.lifetime = rclpy.duration.Duration(seconds=0.3).to_msg()
            marker.text = 'v %+.2f m/s | w %+.2f rad/s | L %+.2f R %+.2f | %s' % (
                self._cmd.linear.x, self._imu_wz, left_duty, right_duty, state)
            self.status_pub.publish(marker)

    def _tick(self):
        if self._omega_ns is None:
            self._miss_ticks += 1
            if self._miss_ticks == 800:
                self.get_logger().warn('no joint velocity yet; back-EMF is zero')
        else:
            self._miss_ticks = 0
        left_duty, right_duty = self._duties()
        left = Float64()
        right = Float64()
        left.data = 0.0 if self.coast else self._torque(left_duty, self.left_joint)
        right.data = 0.0 if self.coast else self._torque(right_duty, self.right_joint)
        self.left_pub.publish(left)
        self.right_pub.publish(right)
        dl = Float64()
        dr = Float64()
        dl.data = left_duty
        dr.data = right_duty
        self.left_duty_pub.publish(dl)
        self.right_duty_pub.publish(dr)
        left_brake = Bool()
        right_brake = Bool()
        left_brake.data = False if self.coast else self._braking[self.left_joint]
        right_brake.data = False if self.coast else self._braking[self.right_joint]
        self.left_brake_pub.publish(left_brake)
        self.right_brake_pub.publish(right_brake)
        if self.coast and not self.stop_latched and self._fresh(self._push_ns):
            self.hand_push_pub.publish(self._push_cmd)
            self._push_active = True
        elif self._push_active:
            self.hand_push_pub.publish(Twist())
            self._push_active = False
        self._publish_status(left_duty, right_duty)


def main():
    rclpy.init()
    node = DcMotor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
