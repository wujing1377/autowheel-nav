from collections import deque
from datetime import datetime
import fcntl
import json
import math
import os
import shutil
import socket
import subprocess
from pathlib import Path
import threading
import time
import uuid

from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import GetParameters, SetParameters, SetParametersAtomically
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool, Int8, Int32, String
from std_srvs.srv import SetBool, Trigger
import yaml

from autowheel_control.drive_feedforward import DriveFeedforward
from geo_reference import GeoReference
from h30_calibration import Calibration, H30Serial, planar_fit, stationary_stats, write_json
from hardware_transport import hardware_settings, require_native_ports, serial_defaults, serial_inventory
from cpu_affinity import role_affinity, role_env
from process_groups import ProcessGroup
from sensor_probe import BASE_TOPICS, LOCALIZATION_TOPICS, SENSOR_TOPICS, record_command


class Workflow:
    SCENARIOS = {
        'campus': {
            'label': '校园广场（平地）',
            'world': 'campus.sdf',
            'spawn': {'x': 24.0, 'y': 3.0, 'z': 0.0, 'yaw': 0.0},
        },
        'terrace_courtyard': {
            'label': '坡地庭院园区（深圳实景地形）',
            'world': 'terrace_courtyard.sdf',
            'spawn': {'x': 0.0, 'y': 0.0, 'z': 0.02, 'yaw': 0.0},
        },
    }
    IMU_ACTIONS = {
        'imu_stationary': ('setup',),
        'imu_start_turn': ('ready',),
        'imu_preview': ('turning',),
        'imu_apply': ('preview',),
        'imu_reset': ('ready', 'turning', 'preview'),
    }
    DRIVE_ACTIONS = ('drive_lock_map', 'drive_unlock_map', 'drive_undo', 'drive_clear', 'drive_apply', 'drive_stop')

    def __init__(self, cache, hardware=False, links=None):
        self.hardware = hardware
        self.environment_lock = None
        self.links = links or {}
        if not hardware and (os.environ.get('ROS_DOMAIN_ID') not in ('66', '67', '68') or not os.environ.get('GZ_PARTITION', '').startswith('autowheel-workflow')):
            raise ValueError('workflow requires isolated ROS_DOMAIN_ID 66/67/68 and GZ_PARTITION autowheel-workflow*')
        rmw = os.environ.get('RMW_IMPLEMENTATION')
        transport = os.environ.get('FASTDDS_BUILTIN_TRANSPORTS')
        local_udp = (transport == 'UDPv4' and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
                     and not os.environ.get('ROS_STATIC_PEERS'))
        if not hardware and rmw != 'rmw_cyclonedds_cpp' and (rmw != 'rmw_fastrtps_cpp' or (transport != 'SHM' and not local_udp)):
            raise ValueError('workflow requires local DDS transport; use scripts/run_workflow_dashboard.sh')
        self.cache = cache
        self.node = cache.node
        self.root = Path(__file__).resolve().parents[1]
        self.lock = threading.RLock()
        self.busy = False
        self.closed = False
        self.session = None
        self.session_open = False
        self.action = None
        self.module = None
        self._access_urls = []
        self._access_urls_at = 0.0
        self.status = 'idle'
        self.error = ''
        self.processes = []
        self.world_processes = {}
        self.world_dir = None
        self.world_id = None
        self.world_status = 'idle'
        self.scenario = None
        self.stop_latched = False
        self.base_connected = False
        self.base_received = None
        self.base_state = None
        self.joy_state = None
        self.joy_received = None
        self.joy_cal_state = None
        self.joy_cal_received = None
        self.trim_state = {'left_pm': 1000, 'right_pm': 1000, 'queried': False}
        self.hardware_link = None
        self.active_session_ports = None
        self.active_c16 = False
        self.sim_sensors = {'n10': True, 'gnss': True}
        self.sensor_ages = {}
        self.sensor_rates = {}
        self.sensor_status_received = None
        self.ndt_diag = {}
        self.ndt_history = deque(maxlen=60)
        self.ekf_diag = {}
        self.nav_speed = 0.50
        self.nav_stop_front = 1.06
        self.nav_inflation_radius = 0.85
        self.nav_min_obstacle_height = 0.08
        self.fix = None
        self.fix_history = deque(maxlen=25)
        self.imu = None
        self.imu_heading_origin = None
        self.last_pose = None
        self.fused_pose = None
        self.hand_push = False
        self.imu_calibration = None
        self.imu_firmware = None
        self.drive_calibration = None
        self.h30_received = 0.0
        self.geo_alignment = None
        self.gnss_reference_request = None
        self.map_reference = None
        self.odom_received = None
        self.health_received = None
        self.cleanup = []
        self.clock_received = None
        self.clock_wall_received = 0.0
        self.sim_time = 0.0
        self.pose_received = None
        self.imu_received = None
        self.ndt_health = 'waiting'
        self.ndt_map_state = 'empty'
        self.navigation_ready = False
        self.keyframes = 0
        self.calibration_state = None
        self.settings = {}
        self.selected_artifact = None
        self.saved = False
        self.pwm = self.node.create_publisher(Twist, '/pwm', 10)
        self.push = self.node.create_publisher(Twist, '/vehicle/push_cmd', 10)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.events = self.node.create_publisher(String, '/workflow/events', 10)
        self.cal_arm_pub = self.node.create_publisher(Bool, '/vehicle/calibration_arm', 10)
        cb_group = ReentrantCallbackGroup()
        self.clients = {
            'motor_params': self.node.create_client(
                SetParameters, '/real_base/set_parameters' if hardware else '/dc_motor/set_parameters',
                callback_group=cb_group),
            'motor_get': self.node.create_client(GetParameters, '/real_base/get_parameters', callback_group=cb_group) if hardware else None,
            'gamepad_get': self.node.create_client(GetParameters, '/xbox_gamepad/get_parameters', callback_group=cb_group) if hardware else None,
            'stop': self.node.create_client(SetBool, '/vehicle/stop', callback_group=cb_group),
            'freeze_map': self.node.create_client(SetBool, '/ndt/freeze_map', callback_group=cb_group),
            'drive_abort': self.node.create_client(Trigger, '/vehicle/calibration/abort', callback_group=cb_group),
            'drive_undo': self.node.create_client(Trigger, '/vehicle/calibration/undo', callback_group=cb_group),
            'drive_clear': self.node.create_client(Trigger, '/vehicle/calibration/clear', callback_group=cb_group),
            'drive_finish': self.node.create_client(Trigger, '/vehicle/calibration/complete', callback_group=cb_group),
            'gnss_reference': self.node.create_client(SetParametersAtomically, '/core_ekf/set_parameters_atomically', callback_group=cb_group),
            'save': self.node.create_client(Trigger, '/ndt/save_map', callback_group=cb_group),
            'map_state': self.node.create_client(GetState, '/map_server/get_state', callback_group=cb_group),
            'map_transition': self.node.create_client(ChangeState, '/map_server/change_state', callback_group=cb_group),
            'nav_speed': self.node.create_client(SetParameters, '/controller_server/set_parameters', callback_group=cb_group),
            'local_costmap_params': self.node.create_client(
                SetParameters, '/local_costmap/local_costmap/set_parameters', callback_group=cb_group),
            'global_costmap_params': self.node.create_client(
                SetParameters, '/global_costmap/global_costmap/set_parameters', callback_group=cb_group),
            'collision_monitor_params': self.node.create_client(
                SetParameters, '/collision_monitor/set_parameters', callback_group=cb_group),
            'cancel_pose': self.node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal', callback_group=cb_group),
            'cancel_path': self.node.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal', callback_group=cb_group),
        }
        self.subscriptions = [
            self.node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data),
            self.node.create_subscription(Odometry, '/odom', self.on_odom, 10),
            self.node.create_subscription(Odometry, '/ekf/odom', self.on_fused_pose, 10),
            self.node.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance', self.on_pose, 10),
            self.node.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data),
            self.node.create_subscription(NavSatFix, '/gnss/fix', self.on_fix, qos_profile_sensor_data),
            self.node.create_subscription(Bool, '/vehicle/stop_latched', self.on_stop, 10),
            self.node.create_subscription(Bool, '/vehicle/base_connected', self.on_base, 10),
            self.node.create_subscription(String, '/ndt/health', self.on_health, 10),
            self.node.create_subscription(String, '/ndt/map_state', self.on_map_state, 10),
            self.node.create_subscription(Bool, '/autowheel/navigation_ready', self.on_navigation_ready, 10),
            self.node.create_subscription(Int32, '/ndt/keyframes', self.on_keyframes, 10),
            self.node.create_subscription(String, '/vehicle/calibration_state', self.on_calibration, 10),
            self.node.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 20),
            self.node.create_subscription(String, '/vehicle/motor_state', self.on_base_state, 10),
            self.node.create_subscription(String, '/vehicle/trim', self.on_trim, 10),
            self.node.create_subscription(String, '/joy/control_state', self.on_joy_state, 10),
            self.node.create_subscription(String, '/joy/calibration_state', self.on_joy_cal_state, 10),
            self.node.create_subscription(String, '/sensors/status', self.on_sensors, 10),
        ]
        if hardware:
            from lslidar_msgs.srv import LslidarControl, MotorControl
            from yesense_interface.msg import ImuDataTenAxis
            self.c16_srvs = (LslidarControl, MotorControl)
            self.clients['c16_laser'] = self.node.create_client(LslidarControl, '/lslidar_control')
            self.clients['c16_motor'] = self.node.create_client(MotorControl, '/motor_control')
            self.n10_orders = {
                '/lslidar_order': self.node.create_publisher(Int8, '/lslidar_order', 10),
                '/n10_right/lslidar_order': self.node.create_publisher(Int8, '/n10_right/lslidar_order', 10),
            }
            self.subscriptions.append(
                self.node.create_subscription(ImuDataTenAxis, '/h30/sensor_10axis',
                                              self.on_h30, qos_profile_sensor_data),
            )
        self.worker = None
        self.watchdog = threading.Thread(target=self.monitor, daemon=True)
        self.watchdog.start()

    def ros_now(self):
        ns = self.node.get_clock().now().nanoseconds
        return ns * 1e-9 if ns > 0 else time.monotonic()

    def fresh(self, stamp, window=3.0):
        return stamp is not None and -0.10 <= (self.ros_now() - stamp) < window

    @staticmethod
    def io_low_prio(command):
        return ['ionice', '-c', '2', '-n', '7', *command] if shutil.which('ionice') else command

    def sim_gnss_antenna(self):
        extrinsics = yaml.safe_load((self.root / 'src/autowheel_bringup/config/real_sensors.yaml').read_text())['extrinsics']
        x, y, _ = extrinsics['gnss_link']['xyz']
        return float(x), float(y)

    def on_clock(self, message):
        with self.lock:
            self.sim_time = message.clock.sec + message.clock.nanosec * 1e-9
            self.clock_received = self.sim_time
            self.clock_wall_received = time.monotonic()

    def on_odom(self, _message):
        self.odom_received = self.ros_now()

    def on_fused_pose(self, message):
        if message.header.frame_id == 'map':
            pose = message.pose.pose
            with self.lock:
                self.fused_pose = [pose.position.x, pose.position.y, self.yaw(pose.orientation)]

    def on_pose(self, message):
        with self.lock:
            if message.header.frame_id == 'map':
                self.pose_received = self.ros_now()
                self.last_pose = message

    def on_imu(self, message):
        with self.lock:
            self.imu_received = self.ros_now()
            self.imu = message

    def on_h30(self, message):
        now = time.monotonic()
        raw = message.mag_raw
        magnetic = (raw.x, raw.y, raw.z)
        if not any(magnetic) or not all(map(math.isfinite, magnetic)):
            return
        gyro = message.imu_basic.gyro
        with self.lock:
            self.h30_received = now
            if self.imu_calibration:
                self.imu_calibration.sample(now, (gyro.x, gyro.y, gyro.z), magnetic)

    def on_fix(self, message):
        with self.lock:
            now_ros = self.ros_now()
            self.fix = (message, now_ros)
            if message.status.status >= 0 and all(map(math.isfinite, (message.latitude, message.longitude))):
                cov_known = message.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN
                cov_xy = max(float(message.position_covariance[0]), float(message.position_covariance[4])) if cov_known else 0.0
                self.fix_history.append((now_ros, message.latitude, message.longitude, cov_xy))
            client = self.clients['gnss_reference']
            if (self.geo_alignment is None or self.map_reference or self.gnss_reference_request
                    or self.fused_pose is None or self.ndt_health != 'healthy'
                    or not self.fresh(self.pose_received, 3.0)
                    or not self.fresh(self.imu_received, 3.0) or self.fix_position() is None
                    or not client.service_is_ready()):
                return
            avg_lat, avg_lon = self.fix_position()
            averaged = NavSatFix()
            averaged.status = message.status
            averaged.latitude = avg_lat
            averaged.longitude = avg_lon
            averaged.altitude = message.altitude
            reference = self.geo_alignment.align(averaged, self.yaw(self.imu.orientation), self.fused_pose)
            request = SetParametersAtomically.Request(parameters=[
                Parameter(name, value=value).to_parameter_msg()
                for name, value in self.gnss_parameters(reference).items()])
            future = client.call_async(request)
            self.gnss_reference_request = future
        future.add_done_callback(lambda done: self.on_gnss_reference(done, reference))

    def on_gnss_reference(self, future, reference):
        with self.lock:
            if future is not self.gnss_reference_request:
                return
            self.gnss_reference_request = None
            result = future.result().result
            if not result.successful:
                self.error = result.reason
                return
            self.map_reference = reference
        self.emit('gnss_reference', reference=reference)

    @staticmethod
    def gnss_parameters(reference):
        params = {'gnss.origin_configured': reference is not None}
        if reference:
            for key, config_key in (('latitude', 'origin_latitude'), ('longitude', 'origin_longitude'),
                                    ('x', 'map_x'), ('y', 'map_y'), ('yaw', 'map_yaw'),
                                    ('antenna_x', 'antenna_x'), ('antenna_y', 'antenna_y')):
                params['gnss.' + config_key] = float(reference.get(key, 0.0))
        return params

    def on_stop(self, message):
        with self.lock:
            self.stop_latched = message.data

    def on_base(self, message):
        with self.lock:
            self.base_connected = message.data
            self.base_received = self.ros_now()

    def on_base_state(self, message):
        with self.lock:
            self.base_state = message.data

    def on_joy_state(self, message):
        with self.lock:
            self.joy_state = message.data
            self.joy_received = self.ros_now()

    def on_joy_cal_state(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.joy_cal_state = data
            self.joy_cal_received = self.ros_now()

    def on_trim(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict) and 'left_pm' in data and 'right_pm' in data:
            with self.lock:
                self.trim_state = data

    def on_sensors(self, message):
        try:
            values = json.loads(message.data)
            ages = {key: values.get(key, {}).get('age_s') for key in ('c16', 'n10', 'n10_right', 'imu', 'gnss')}
            rates = {key: values.get(key, {}).get('hz') for key in ('c16', 'n10', 'n10_right', 'imu', 'gnss')}
        except (TypeError, KeyError, ValueError):
            return
        with self.lock:
            self.sensor_ages = ages
            self.sensor_rates = rates
            self.sensor_status_received = self.ros_now()

    def on_diagnostics(self, message):
        def parse_float(kv, key):
            raw = kv.get(key)
            if raw is None:
                return None
            try:
                value = float(raw)
            except (TypeError, ValueError):
                return None
            return value if math.isfinite(value) else None

        def parse_int(kv, key):
            value = parse_float(kv, key)
            return int(round(value)) if value is not None else None

        for status in message.status:
            kv = {item.key: item.value for item in status.values}
            if status.name == 'ndt_node: scan_matching':
                input_points = parse_int(kv, 'input_points') or 0
                target_points = parse_int(kv, 'target_points')
                exec_ms = parse_float(kv, 'execution_time_ms')
                latency_ms = parse_float(kv, 'measurement_age_sim_ms')
                align_ms = parse_float(kv, 'alignment_time_ms')
                target_ms = parse_float(kv, 'target_time_ms')
                score = parse_float(kv, 'transformation_probability')
                nvtl = parse_float(kv, 'nearest_voxel_transformation_likelihood')
                correction_m = parse_float(kv, 'correction_distance_m')
                scan_dt = parse_float(kv, 'scan_interval_s')
                scan_hz = (1.0 / scan_dt) if (scan_dt is not None and scan_dt > 1e-4) else None
                iterations = parse_int(kv, 'iterations')
                rejects = parse_int(kv, 'consecutive_rejects')
                converged = kv.get('converged') == 'true'
                with self.lock:
                    if input_points > 0 and exec_ms is not None:
                        self.ndt_diag.update({
                            'execution_ms': round(exec_ms, 1),
                            'alignment_ms': round(align_ms, 1) if align_ms is not None else None,
                            'target_ms': round(target_ms, 1) if target_ms is not None else None,
                            'latency_ms': round(latency_ms, 1) if latency_ms is not None else None,
                            'score': round(score, 2) if score is not None else None,
                            'nvtl': round(nvtl, 2) if nvtl is not None else None,
                            'iterations': iterations,
                            'correction_m': round(correction_m, 3) if correction_m is not None else None,
                            'scan_hz': round(scan_hz, 1) if scan_hz is not None else None,
                            'input_points': input_points,
                            'target_points': target_points,
                            'converged': converged,
                        })
                        self.ndt_history.append([
                            round(exec_ms, 1),
                            round(latency_ms, 1) if latency_ms is not None else None,
                            round(score, 2) if score is not None else None,
                        ])
                    if rejects is not None:
                        self.ndt_diag['rejects'] = rejects
                    if target_points is not None:
                        self.ndt_diag['target_points'] = target_points
            elif status.name == 'core_ekf: observations':
                accepted = parse_int(kv, 'ndt.accepted')
                rejected = parse_int(kv, 'ndt.rejected')
                with self.lock:
                    if accepted is not None:
                        self.ekf_diag['ndt_accepted'] = accepted
                    if rejected is not None:
                        self.ekf_diag['ndt_rejected'] = rejected

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def fix_position(self, window=2.5):
        now_ros = self.ros_now()
        recent = [item for item in self.fix_history if -0.5 <= now_ros - item[0] <= window]
        if recent:
            lat = sum(item[1] for item in recent) / len(recent)
            lon = sum(item[2] for item in recent) / len(recent)
            return lat, lon
        if self.fix and self.fresh(self.fix[1], 3.0):
            msg = self.fix[0]
            if msg.status.status >= 0 and all(map(math.isfinite, (msg.latitude, msg.longitude))):
                return msg.latitude, msg.longitude
        return None

    def fix_sigma_xy(self, default_sigma=3.5):
        now_ros = self.ros_now()
        covs = [item[3] for item in self.fix_history if -0.5 <= now_ros - item[0] <= 2.5 and item[3] > 0.0]
        if covs:
            reported = math.sqrt(max(covs))
            return max(default_sigma, min(6.0, reported))
        return default_sigma

    @staticmethod
    def local_xy(reference, fix):
        latitude, longitude = reference['latitude'], reference['longitude']
        scale = math.pi / 180 * 6378137.0
        east = (fix[1] - longitude) * scale * math.cos(math.radians(latitude))
        north = (fix[0] - latitude) * scale
        c, s = math.cos(reference['yaw']), math.sin(reference['yaw'])
        return (reference['x'] + c * east + s * north,
                reference['y'] - s * east + c * north)

    def campus_reference(self, origin):
        c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
        ax, ay = self.sim_gnss_antenna()
        return {'latitude': 32.0, 'longitude': 118.0, 'yaw': origin['yaw'],
                'x': -c * origin['x'] - s * origin['y'], 'y': s * origin['x'] - c * origin['y'],
                'antenna_x': ax, 'antenna_y': ay}

    def gnss_seed(self):
        if self.map_reference is None:
            return {'status': 'unreferenced', 'message': '这张地图缺少地理坐标关联'}
        fix = self.fix_position()
        if fix is None:
            return {'status': 'waiting_fix', 'message': '等待有效的 GNSS 定位'}
        if self.imu is None or not self.fresh(self.imu_received, 3.0):
            return {'status': 'waiting_imu', 'message': '等待 IMU / 磁力计航向数据'}
        if self.hardware:
            if self.geo_alignment is None:
                return {'status': 'unreferenced', 'message': '地理航向对齐器未就绪'}
            yaw = self.geo_alignment.map_yaw(self.fix[0], self.yaw(self.imu.orientation), self.map_reference)
        else:
            if self.imu_heading_origin is None or self.scenario not in self.SCENARIOS:
                return {'status': 'waiting_imu', 'message': '等待仿真 IMU 航向基准'}
            world_yaw = self.SCENARIOS[self.scenario]['spawn']['yaw'] + self.yaw(self.imu.orientation) - self.imu_heading_origin
            raw = world_yaw - float(self.map_reference.get('yaw', 0.0))
            yaw = math.atan2(math.sin(raw), math.cos(raw))
        ant_x, ant_y = self.local_xy(self.map_reference, fix)
        ax = float(self.map_reference.get('antenna_x', 0.0))
        ay = float(self.map_reference.get('antenna_y', 0.0))
        x = ant_x - math.cos(yaw) * ax + math.sin(yaw) * ay
        y = ant_y - math.sin(yaw) * ax - math.cos(yaw) * ay
        return {'status': 'ready', 'x': x, 'y': y, 'yaw': yaw,
                'sigma_xy': round(self.fix_sigma_xy(3.5), 2),
                'antenna_x': ax, 'antenna_y': ay}

    def base_link_ready(self):
        return self.base_connected and self.fresh(self.base_received, 2.0)

    def hardware_blocker(self):
        config = self.hardware_link
        if config and config['source'] == 'sensors':
            if not self.active_session_ports:
                return ''
            imu_ok = self.fresh(self.imu_received, 3.0)
            c16_ok = (not self.active_c16) or self.sensor_online('c16')
            return '' if (imu_ok and c16_ok) else '等待 C16 和 IMU 数据'
        if config and config['source'] == 'qemu':
            return 'QEMU 底盘用于通信联调。实车标定、建图和导航需实体底盘。'
        if config and not config['sensors']:
            return '当前只连接了底盘。连接实物传感器后可启动任务。'
        if not self.base_link_ready():
            return '等待 ESP32 串口握手。'
        if config and not config.get('track_m'):
            return '启动任务前需要填写实测轮距。退出环境后可修改。'
        if not self.fresh(self.imu_received, 3.0) or not self.sensor_online('c16'):
            return '等待 IMU 和 3D 雷达数据。'
        if config and 'n10_right' in config.get('sensor_ports', {}) and not all(
                self.sensor_online(key) for key in ('n10', 'n10_right')):
            return '等待双路二维雷达扫描。'
        return ''

    def sensor_online(self, key):
        age = self.sensor_ages.get(key)
        return (self.sensor_status_received is not None
                and isinstance(age, (int, float))
                and (self.ros_now() - self.sensor_status_received) + age < 4.0)

    def hardware_inventory(self):
        try:
            return {'ports': serial_inventory(), 'native': True,
                    'defaults': serial_defaults(), 'error': ''}
        except (RuntimeError, OSError, ValueError) as error:
            return {'ports': [], 'error': str(error)}

    def on_health(self, message):
        with self.lock:
            self.ndt_health = message.data
            self.health_received = self.ros_now()

    def on_map_state(self, message):
        with self.lock:
            self.ndt_map_state = message.data

    def on_navigation_ready(self, message):
        with self.lock:
            self.navigation_ready = message.data

    def on_keyframes(self, message):
        with self.lock:
            self.keyframes = message.data

    def on_calibration(self, message):
        try:
            value = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            if self.module == 'calibration':
                self.calibration_state = value
            elif self.drive_calibration and value.get('output_path') == self.drive_calibration['output']:
                self.calibration_state = value

    def path(self, name):
        path = (self.root / name).resolve()
        if not path.is_relative_to(self.root):
            raise ValueError('artifact path must stay inside the project')
        return path

    def calibration_summary(self, path):
        document = json.loads(path.read_text())
        if document.get('experiment', {}).get('complete') is False:
            raise ValueError('experiment did not complete')
        for side in ('left', 'right'):
            model = DriveFeedforward(path, side=side)
            if any(not group for group in model.groups.values()):
                raise ValueError('incomplete wheel calibration: ' + side)
        metadata_path = path.parent / 'session.json'
        source = json.loads(metadata_path.read_text()).get('environment', 'simulation') if metadata_path.is_file() else 'simulation'
        return {'path': str(path.relative_to(self.root)), 'version': document.get('version', 1),
                'environment': source,
                'samples': len(document.get('samples', [])),
                'separate_wheels': 'wheel_curves' in document,
                'model': document.get('model', ''), 'wheel_curves': document.get('wheel_curves', {}),
                'curve': document.get('curve', []), 'angular_curve': document.get('angular_curve', [])}

    def artifacts(self, force=False):
        now = time.monotonic()
        cached = getattr(self, '_artifacts_cache', None)
        if not force and cached is not None and now - getattr(self, '_artifacts_at', 0.0) < 5.0:
            return cached
        calibrations, maps = [], []
        candidates = list((self.root / 'log/workflow_runs').glob('*/drive.json'))
        for path in (self.root / 'log/workflow_e2e').glob('wheel-calibration-*/drive.json'):
            try:
                if json.loads((path.parent / 'result.json').read_text()).get('passed'):
                    candidates.append(path)
            except (OSError, ValueError):
                continue
        for path in sorted(candidates, reverse=True):
            try:
                calibrations.append(self.calibration_summary(path))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        default_cal = self.root / ('calibration/real_drive.json' if self.hardware else 'calibration/drive.json')
        if default_cal.is_file():
            try:
                summary = self.calibration_summary(default_cal)
                summary['environment'] = 'hardware' if self.hardware else 'simulation'
                calibrations.append(summary)
            except (OSError, ValueError, KeyError, TypeError):
                pass
        for path in sorted((self.root / 'log/workflow_runs').glob('*/session.json'), reverse=True):
            try:
                metadata = json.loads(path.read_text())
                if metadata.get('map_saved') and all((path.parent / ('map.' + suffix)).stat().st_size > 0
                                                    for suffix in ('pcd', 'pgm', 'yaml')):
                    maps.append({'path': str((path.parent / 'map').relative_to(self.root)),
                                 'calibration': metadata['calibration'], 'origin_world': metadata['origin_world'],
                                 'label': metadata.get('map_name') or path.parent.name,
                                 'environment': metadata.get('environment', 'simulation'),
                                 'scenario': metadata.get('scenario'),
                                 'geo_reference': metadata.get('geo_reference')})
            except (OSError, ValueError, KeyError, TypeError):
                continue
        result = {'calibrations': calibrations, 'maps': maps}
        self._artifacts_cache = result
        self._artifacts_at = now
        return result

    def session_page(self):
        with self.lock:
            if not self.session_open:
                return '/setup.html'
            if self.module == 'imu_calibration':
                return '/imu-calibration.html'
            if self.module in ('mapping', 'navigation'):
                return '/navigation.html'
            return '/index.html'

    def imu_calibration_ready(self):
        if self.world_status != 'running':
            return False
        if not self.session_open and (self.hardware_link or {}).get('source') == 'sensors':
            return bool((self.hardware_link.get('sensor_ports') or {}).get('imu'))
        return 'h30' in self.world_processes and time.monotonic() - self.h30_received < 2.0

    def snapshot(self):
        with self.lock:
            now_ros = self.ros_now()
            world = {'kind': 'hardware' if self.hardware else 'simulation', 'status': self.world_status,
                     'id': self.world_id, 'scenarios': self.SCENARIOS, 'links': self.links,
                     'gui_open': bool(self.world_processes.get('gui') and self.world_processes['gui'].process.poll() is None),
                     'base_connected': self.base_link_ready() if self.hardware else self.world_status == 'running',
                     'sensors_fresh': self.fresh(self.imu_received, 3.0)}
            blocker = self.hardware_blocker() if self.hardware else ''
            world['ready'] = self.world_status == 'running' and not blocker
            joy_state = self.joy_state if self.fresh(self.joy_received, 2.0) else None
            sensor_links = {key: self.sensor_online(key) for key in ('c16', 'n10', 'n10_right', 'imu', 'gnss')}
            if self.hardware:
                world.update(hardware=self.hardware_link, task_blocker=blocker, base_state=self.base_state,
                             joy_state=joy_state, sensor_links=sensor_links,
                             imu_calibration_ready=self.imu_calibration_ready())
            else:
                world.update(base_state=self.base_state, joy_state=joy_state,
                             sensor_links=sensor_links, imu_calibration_ready=False)
            if not self.session_open:
                active_sensors = []
            elif self.hardware and self.active_session_ports:
                active_sensors = (['c16'] if self.active_c16 else []) + [
                    key for key in ('imu', 'n10', 'n10_right', 'gnss') if key in self.active_session_ports
                ]
            elif self.module == 'imu_calibration':
                active_sensors = ['imu']
            elif self.module in ('calibration', 'drive_calibration'):
                active_sensors = ['c16', 'imu']
            else:
                active_sensors = [
                    'c16', 'imu',
                    *(('n10', 'n10_right') if self.sim_sensors.get('n10', True) else ()),
                    *(('gnss',) if self.sim_sensors.get('gnss', True) else ()),
                ]
            sensors_fresh = self.fresh(self.imu_received, 3.0) and (self.hardware or self.clock_received is not None)
            payload = {'enabled': True, 'environment': world, 'gnss_seed': self.gnss_seed(),
                       'active_sensors': active_sensors,
                       'saved_map': self.session + '/map' if self.saved and self.module == 'mapping' else None, 'module': self.module, 'status': self.status, 'busy': self.busy,
                       'error': self.error, 'session': self.session, 'session_open': self.session_open,
                       'action': self.action, 'saved': self.saved,
                       'ndt_health': self.ndt_health, 'keyframes': self.keyframes, 'navigation_ready': self.navigation_ready,
                       'sensors_fresh': sensors_fresh,
                       'pose_fresh': self.fresh(self.pose_received, 3.0), 'sim_time_s': self.sim_time,
                       'pose': ([self.last_pose.pose.pose.position.x, self.last_pose.pose.pose.position.y,
                                 self.yaw(self.last_pose.pose.pose.orientation)]
                                if self.last_pose else None),
                       'calibration_state': self.calibration_state, 'cleanup': self.cleanup,
                       'fused_pose': self.fused_pose,
                       'hand_push': self.hand_push,
                       'imu_calibration': self.imu_calibration.snapshot() if self.imu_calibration else None,
                       'imu_firmware': self.imu_firmware,
                       'drive_calibration': self.drive_status() if self.drive_calibration else None,
                       'gnss_tracking': ('off' if self.geo_alignment is None else
                                         'ready' if self.map_reference and self.fix_position() else 'waiting'),
                       'geographic_bearing_deg': (
                           GeoReference.bearing(self.map_reference, self.fused_pose[2])
                           if self.geo_alignment and self.map_reference and self.fused_pose
                           and self.fresh(self.pose_received, 3.0) and self.ndt_health == 'healthy' else None),
                       'settings': dict(self.settings), 'selected_artifact': self.selected_artifact,
                       'telemetry': {
                           'ndt': {
                               **self.ndt_diag,
                               'health': self.ndt_health,
                               'map_state': self.ndt_map_state,
                               'pose_age_ms': round(max(0.0, (now_ros - self.pose_received) * 1000.0), 1)
                               if self.pose_received is not None else None,
                               'history': list(self.ndt_history),
                           },
                           'ekf': dict(self.ekf_diag),
                           'sensors': {
                               key: {
                                   'online': self.sensor_online(key),
                                   'hz': (round(self.sensor_rates[key], 1)
                                          if isinstance(self.sensor_rates.get(key), (int, float))
                                          and math.isfinite(self.sensor_rates[key]) else None),
                                   'age_s': (round(max(0.0, now_ros - self.sensor_status_received + self.sensor_ages[key]), 2)
                                             if self.sensor_status_received is not None
                                             and isinstance(self.sensor_ages.get(key), (int, float))
                                             and math.isfinite(self.sensor_ages[key]) else None),
                               }
                               for key in ('c16', 'n10', 'n10_right', 'imu', 'gnss')
                           },
                           'base': {
                               'connected': self.base_link_ready() if self.hardware else (self.base_link_ready() or self.world_status == 'running'),
                               'state': self.base_state or ('UNKNOWN' if self.hardware else ('READY' if self.world_status == 'running' else 'IDLE')),
                               'stop_latched': self.stop_latched,
                               'trim': dict(self.trim_state),
                           },
                       }}
        payload['artifacts'] = self.artifacts()
        access = self.access_info()
        payload['access_urls'] = access['urls']
        payload['access'] = access
        return payload

    def access_info(self):
        cached = getattr(self, '_access_urls', None)
        if isinstance(cached, dict):
            return dict(cached)
        return {'urls': [], 'url': '', 'ssid': '', 'mode': ''}

    def _refresh_access_info(self):
        now = time.monotonic()
        if now - getattr(self, '_access_urls_at', 0.0) < 10.0 and isinstance(getattr(self, '_access_urls', None), dict):
            return
        port = ((self.links.get('hardware') if self.hardware else self.links.get('simulation')) or [8080])[0] or 8080
        urls = []
        wifi_name = ''
        wifi_mode = ''
        try:
            output = subprocess.run(['ip', '-4', '-o', 'addr', 'show', 'up'],
                                    check=True, capture_output=True, text=True, timeout=1.0).stdout
            candidates = []
            for line in output.splitlines():
                parts = line.split()
                if len(parts) >= 4 and parts[2] == 'inet':
                    iface, cidr = parts[1], parts[3]
                    ip = cidr.split('/')[0]
                    if ip.startswith(('127.', '169.254.')) or cidr.endswith('/32'):
                        continue
                    priority = 0 if iface.startswith(('wl', 'wlan', 'ap')) else 1
                    candidates.append((priority, iface, ip))
            candidates.sort()
            urls = [f'http://{ip}:{port}' for _, _, ip in candidates]
        except (OSError, subprocess.SubprocessError):
            pass
        try:
            nm = subprocess.run(['nmcli', '-t', '-f', 'NAME,TYPE', 'connection', 'show', '--active'],
                                check=True, capture_output=True, text=True, timeout=1.0).stdout
            for line in nm.splitlines():
                if ':802-11-wireless' in line:
                    conn = line.split(':', 1)[0]
                    info = subprocess.run(
                        ['nmcli', '-t', '-g', '802-11-wireless.ssid,802-11-wireless.mode', 'connection', 'show', conn],
                        check=True, capture_output=True, text=True, timeout=1.0).stdout.splitlines()
                    wifi_name = info[0].strip() if len(info) >= 1 and info[0].strip() else conn
                    wifi_mode = info[1].strip() if len(info) >= 2 else ''
                    break
        except (OSError, subprocess.SubprocessError):
            pass
        self._access_urls = {'urls': urls, 'url': urls[0] if urls else '', 'ssid': wifi_name, 'mode': wifi_mode}
        self._access_urls_at = now

    def emit(self, name, **details):
        with self.lock:
            event = {'event': name, 'sim_time_s': self.sim_time, 'wall_time': datetime.now().isoformat(), **details}
            self.events.publish(String(data=json.dumps(event)))
            if self.session:
                with (self.path(self.session) / 'events.jsonl').open('a') as handle:
                    handle.write(json.dumps(event) + '\n')

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while not predicate():
            if self.closed:
                raise RuntimeError('workflow is closing')
            for name, process in (*self.processes, *((n, p) for n, p in self.world_processes.items() if n != 'gui')):
                if process.process.poll() is not None:
                    raise RuntimeError(name + ' exited during ' + label)
            if time.monotonic() >= deadline:
                raise RuntimeError('timeout: ' + label)
            time.sleep(.05)

    def request_service(self, name, request, timeout):
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=min(timeout, 5.0)):
            raise RuntimeError(name + ' service unavailable')
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() >= deadline:
                raise RuntimeError(name + ' service response timed out')
            time.sleep(.02)
        return future.result()

    def service(self, name, value=None, timeout=10.0):
        request = Trigger.Request() if value is None else SetBool.Request(data=value)
        response = self.request_service(name, request, timeout)
        if response is None or not response.success:
            raise RuntimeError(name + ': ' + (response.message if response else 'no response'))
        return response.message

    def stop_stage(self, stop_sensors=True):
        imu_session = self.module == 'imu_calibration'
        drive_session = self.module == 'drive_calibration'
        has_session_sensors = stop_sensors and any(k in self.world_processes for k in ('sensors', 'h30'))
        if not self.processes and not has_session_sensors and not (self.module == 'manual' and self.status == 'running'):
            with self.lock:
                if imu_session:
                    self.imu_calibration = None
                    self.session_open = False
                self.status = 'idle'
            return
        results = []
        try:
            if drive_session:
                self.cal_arm_pub.publish(Bool(data=False))
                if self.drive_running() and self.clients['drive_abort'].service_is_ready():
                    self.service('drive_abort', timeout=3.0)
            if not self.hand_push and not imu_session and not drive_session:
                self.pwm.publish(Twist())
                self.push.publish(Twist())
                self.service('stop', True, timeout=3.0)
            self.emit('stage_stopping')
        except Exception as error:
            results.append({'component': 'task brake', 'error': str(error)})
        stop_targets = []
        if stop_sensors and self.hardware and (self.hardware_link or {}).get('source') == 'sensors':
            try:
                sensors = self.world_processes.get('sensors')
                if sensors and sensors.process.poll() is None:
                    self.disable_lidars(self.active_session_ports)
            except Exception as error:
                results.append({'component': 'sensors disable', 'error': str(error)})
            for key in ('sensors', 'h30'):
                proc = self.world_processes.pop(key, None)
                if proc is not None:
                    stop_targets.append((key, proc, 5.0))
        for name, process in reversed(self.processes):
            stop_targets.append((name, process, 8.0 if name == 'bag' else 5.0))

        remaining = []
        if stop_targets:
            stop_lock = threading.Lock()
            def _stop_one(target):
                comp, proc, grace = target
                try:
                    info = proc.stop(grace=grace)
                    with stop_lock:
                        results.append({'component': comp, **info})
                except Exception as error:
                    with stop_lock:
                        if comp not in ('sensors', 'h30'):
                            remaining.append((comp, proc))
                        results.append({'component': comp, 'error': str(error)})
            threads = [threading.Thread(target=_stop_one, args=(t,), daemon=True) for t in stop_targets]
            for th in threads:
                th.start()
            for th in threads:
                th.join()
        self.processes = list(reversed(remaining))
        with self.lock:
            self.cleanup = results
            self.status = 'idle'
            self.pose_received = None
            self.navigation_ready = False
            self.last_pose = self.map_reference = None
            self.fused_pose = None
            self.hand_push = False
            if stop_sensors and self.hardware and (self.hardware_link or {}).get('source') == 'sensors':
                self.active_session_ports = None
                self.active_c16 = False
                self.sensor_ages = {}
                self.sensor_rates = {}
                self.sensor_status_received = None
                self.imu_received = None
                self.h30_received = 0.0
                self.imu = self.fix = None
            if imu_session:
                self.imu_calibration = None
                self.session_open = bool(remaining)
            if drive_session:
                self.drive_calibration = None
                self.session_open = bool(remaining)
            self.geo_alignment = self.gnss_reference_request = None
        self.cache.clear()
        if remaining:
            raise RuntimeError('owned session processes still alive; cannot start another module')

    def start_process(self, command, name, environment, nice=None, cpu_affinity=None):
        process = ProcessGroup(command, self.root, self.path(self.session) / (name + '.log'),
                               environment, nice=nice, cpu_affinity=cpu_affinity)
        self.processes.append((name, process))

    def start_world_process(self, command, name, environment=None, stop_through_stdin=False, nice=None, cpu_affinity=None):
        if name in self.world_processes:
            self.world_processes[name].stop(grace=5.0)
            del self.world_processes[name]
        env = environment or {**os.environ, 'ROS_LOG_DIR': str(self.world_dir / 'ros')}
        self.world_processes[name] = ProcessGroup(command, self.root, self.world_dir / (name + '.log'), env,
                                                  stop_through_stdin=stop_through_stdin, nice=nice,
                                                  cpu_affinity=cpu_affinity)

    def open_gazebo(self):
        if self.hardware or self.world_status not in ('starting', 'running'):
            raise RuntimeError('请先启动仿真')
        gui = self.world_processes.get('gui')
        if gui and gui.process.poll() is None:
            return
        config = Path(get_package_share_directory('autowheel_gazebo')) / 'config/gui.config'
        env = role_env({**os.environ, 'ROS_LOG_DIR': str(self.world_dir / 'ros')}, 'background')
        # Use WSLg default rendering environment (do not force d3d12 or software fallback).
        if Path('/mnt/wslg').is_dir():
            env.pop('LIBGL_ALWAYS_SOFTWARE', None)
            env.pop('GALLIUM_DRIVER', None)
            env.pop('MESA_D3D12_DEFAULT_ADAPTER_NAME', None)
            env.setdefault('DISPLAY', ':0')
        elif os.environ.get('AUTOWHEEL_DESKTOP_SERVICE') == '1':
            desktop = subprocess.run(['systemctl', '--user', 'show-environment'],
                                     check=True, capture_output=True, text=True, timeout=3)
            for line in desktop.stdout.splitlines():
                name, _, value = line.partition('=')
                if name in {'DISPLAY', 'WAYLAND_DISPLAY', 'XAUTHORITY', 'DBUS_SESSION_BUS_ADDRESS'}:
                    env[name] = value
            if not env.get('DISPLAY'):
                raise RuntimeError('请先登录工控机桌面，再打开 Gazebo 窗口')
        self.start_world_process(['gz', 'sim', '-g', '--gui-config', str(config)], 'gui', env,
                                 nice=10, cpu_affinity=role_affinity('background'))

    def read_imu_firmware(self, imu_port):
        import serial

        with serial.Serial(imu_port, 460800, timeout=.05, write_timeout=.5, exclusive=True) as port:
            info = H30Serial(port).read_firmware_status()
        with self.lock:
            self.imu_firmware = info

    def start_hardware(self, config, environment):
        if config and config['source'] == 'sensors':
            require_native_ports(config['sensor_ports'].values())
            self.read_imu_firmware(config['sensor_ports']['imu'])
            return
        base_exists = bool(self.node.get_publishers_info_by_topic('/vehicle/base_connected'))
        args = ['ros2', 'run', 'autowheel_control', 'real_base', '--ros-args']
        profile = os.environ.get('AUTOWHEEL_REAL_BASE_CONFIG')
        if profile:
            args.extend(['--params-file', profile])

        if config is None:
            # Keep the command-line profile usable for existing deployments.
            if not self.node.get_publishers_info_by_topic('/sensors/status'):
                self.start_sensor_nodes(environment)
            if not base_exists:
                self.start_world_process(args, 'base', environment)
            return

        raise RuntimeError('无效的硬件连接模式')

    def hardware_parameters(self, *names):
        response = self.request_service('motor_get', GetParameters.Request(names=list(names)), 6.0)
        if response is None or len(response.values) != len(names):
            raise RuntimeError('无法读取 ROS 底盘配置')
        return response.values

    def n10_order_topics(self, ports=None):
        if ports is None:
            ports = (self.hardware_link or {}).get('sensor_ports')
        if ports is None:
            return ['/lslidar_order']
        return [topic for key, topic in (('n10', '/lslidar_order'), ('n10_right', '/n10_right/lslidar_order')) if key in ports]

    def enable_c16(self, optional=False):
        params = yaml.safe_load((self.root / 'src/autowheel_bringup/config/real_c16.yaml').read_text())['c16_driver']['ros__parameters']
        device_ip, msop_port, difop_port = params['device_ip'], int(params['msop_port']), int(params['difop_port'])
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as msop:
            msop.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            msop.bind(('', msop_port))
            msop.settimeout(0.35)
            try:
                if msop.recv(1212)[:2] == b'\xff\xee':
                    return
            except TimeoutError:
                pass
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as difop:
                difop.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                difop.bind(('', difop_port))
                difop.settimeout(3.0)
                try:
                    packet = difop.recv(1206)
                except TimeoutError:
                    if optional:
                        return
                    raise
            if len(packet) != 1206 or packet[:4] != b'\xa5\xff\x00\x5a':
                raise RuntimeError('C16 DIFOP 数据包无效')
            command = bytearray(packet)
            command[0:8] = b'\xaa\x00\xff\x11\x22\x22\xaa\xaa'
            command[41] = 0x00
            if command[1196] == 0x03 or (command[1196] == 0x02 and command[1197] >> 4 == 8):
                command[8:10] = b'\x02\x58'
                command[45] = 0x00
            else:
                if command[1198] != 0x07 and (command[1198] & 0x0F) != 4:
                    raise RuntimeError('未知 C16 FPGA 版本')
                command[50] = 0xBB
            msop.sendto(command, (device_ip, msop_port))
            msop.settimeout(15.0)
            while msop.recv(1212)[:2] != b'\xff\xee':
                pass

    def enable_n10(self, ports=None):
        for topic in self.n10_order_topics(ports):
            pub = self.n10_orders[topic]
            self.wait(lambda p=pub: p.get_subscription_count() > 0, 15.0, 'N10 控制订阅')
            pub.publish(Int8(data=1))

    def disable_lidars(self, ports=None):
        lslidar_control, motor_control = self.c16_srvs
        for topic in self.n10_order_topics(ports):
            pub = self.n10_orders[topic]
            if pub.get_subscription_count() > 0:
                pub.publish(Int8(data=0))
        if not self.sensor_online('c16'):
            return
        if not self.request_service('c16_laser', lslidar_control.Request(laser_control=0), 2.0).result:
            raise RuntimeError('C16 关闭激光失败')
        time.sleep(0.6)
        if not self.request_service('c16_motor', motor_control.Request(motor_control=0), 2.0).result:
            raise RuntimeError('C16 停转电机失败')

    def wake_c16(self):
        lslidar_control, motor_control = self.c16_srvs
        if self.clients['c16_motor'].wait_for_service(timeout_sec=8.0):
            for _ in range(3):
                try:
                    if self.request_service('c16_motor', motor_control.Request(motor_control=1), 5.0).result:
                        break
                except Exception:
                    pass
                time.sleep(0.5)
        if self.clients['c16_laser'].wait_for_service(timeout_sec=5.0):
            for _ in range(3):
                try:
                    if self.request_service('c16_laser', lslidar_control.Request(laser_control=1), 5.0).result:
                        break
                except Exception:
                    pass
                time.sleep(0.5)

    def start_sensor_nodes(self, environment, ports=None, c16_enabled=True):
        command = ['bash', str(self.root / 'scripts/run_real_sensors.sh'), 'rviz:=false', 'web:=false',
                   f'c16_enabled:={str(c16_enabled).lower()}']
        separate_h30 = (self.hardware_link or {}).get('source') == 'sensors'
        if ports is not None:
            command.extend(f'{key}_enabled:={str(key in ports).lower()}' for key in ('n10', 'gnss'))
            command.extend(f'{key}_device:={port}' for key, port in ports.items())
        if separate_h30:
            command.append('h30_enabled:=false')
            self.start_h30(ports['imu'], environment)
        if c16_enabled:
            self.enable_c16(optional=separate_h30)
        sensor_env = role_env(environment, 'compute')
        self.start_world_process(command, 'sensors', sensor_env, nice=-5, cpu_affinity=role_affinity('compute'))
        if c16_enabled:
            self.wake_c16()
        self.enable_n10(ports)

    def start_session_sensors(self, module, sensor_opts=None):
        opts = sensor_opts or {}
        if not self.hardware:
            with self.lock:
                self.sim_sensors = {'n10': bool(opts.get('n10', True)), 'gnss': bool(opts.get('gnss', True))}
            return
        if (self.hardware_link or {}).get('source') != 'sensors':
            return
        configured = dict(self.hardware_link.get('sensor_ports') or {})
        ports = {'imu': configured['imu']}
        c16_enabled = module != 'imu_calibration'
        if module in ('mapping', 'navigation'):
            if opts.get('n10', True):
                for key in ('n10', 'n10_right'):
                    if key in configured:
                        ports[key] = configured[key]
            if opts.get('gnss', True) and 'gnss' in configured:
                ports['gnss'] = configured['gnss']
        elif module == 'calibration':
            pass
        with self.lock:
            self.active_session_ports = ports
            self.active_c16 = c16_enabled
            self.sensor_ages = {}
            self.sensor_rates = {}
            self.sensor_status_received = None
            self.imu_received = None
            self.h30_received = 0.0
        if c16_enabled and subprocess.run(
            ['ping', '-c', '1', '-W', '1', '192.168.1.200'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        ).returncode != 0:
            raise RuntimeError('C16 雷达未连接或未上电（192.168.1.200 不可达）')
        environment = {**os.environ, 'OMP_WAIT_POLICY': 'PASSIVE',
                       'ROS_LOG_DIR': str((self.world_dir or self.root / 'log') / 'ros')}
        self.start_hardware_sensors(ports, environment, c16_enabled=c16_enabled)
        if module == 'imu_calibration':
            self.wait(lambda: time.monotonic() - self.h30_received < 2.0, 12.0, 'H30 原始磁场数据')
        else:
            self.wait(lambda: self.fresh(self.imu_received, 3.0) and (not c16_enabled or self.sensor_online('c16')),
                      20.0, 'C16 和 IMU 数据')

    def start_h30(self, port, environment=None):
        env = role_env(environment or {**os.environ, 'ROS_LOG_DIR': str(self.world_dir / 'ros')}, 'compute')
        self.start_world_process(['bash', str(self.root / 'scripts/run_official_sensor.sh'), 'h30', port],
                                 'h30', env, nice=-5, cpu_affinity=role_affinity('compute'))

    def start_hardware_sensors(self, ports, environment, c16_enabled=True):
        require_native_ports(ports.values())
        if self.node.get_publishers_info_by_topic('/sensors/status'):
            raise RuntimeError('实物传感器已运行，请先关闭已有进程')
        self.start_sensor_nodes(environment, ports, c16_enabled=c16_enabled)

    def claim_environment(self):
        if os.environ.get('AUTOWHEEL_DESKTOP_SERVICE') != '1':
            return
        lock = (self.root / 'log/workflow_dashboard/environment.lock').open('a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            lock.close()
            raise RuntimeError('另一个硬件或仿真环境正在运行，请先退出。') from error
        self.environment_lock = lock

    def start_environment(self, scenario, gui=True, hardware=None):
        if self.world_status == 'error':
            self.stop_environment()
        if not self.hardware and time.monotonic() - self.clock_wall_received < 3.0:
            raise RuntimeError('此 ROS 域已有仿真在运行')
        self.claim_environment()
        with self.lock:
            self.world_status = 'starting'
            self.world_id = uuid.uuid4().hex[:8]
            self.scenario = scenario if not self.hardware else None
            self.hardware_link = hardware
        self.world_dir = self.root / 'log/workflow_environments' / self.world_id
        self.world_dir.mkdir(parents=True, exist_ok=False)
        environment = {**os.environ, 'OMP_WAIT_POLICY': 'PASSIVE', 'ROS_LOG_DIR': str(self.world_dir / 'ros')}
        if self.hardware:
            self.start_hardware(hardware, environment)
        else:
            is_wsl = Path('/mnt/wslg').is_dir() or Path('/dev/dxg').exists()
            has_wslg = Path('/mnt/wslg').is_dir() and bool(
                environment.get('DISPLAY') or Path('/mnt/wslg/.X11-unix/X0').exists())
            has_native_dri = (not is_wsl) and os.access('/dev/dri/renderD128', os.R_OK | os.W_OK)
            if has_wslg:
                # Use WSLg default GLX rendering without forcing d3d12 or software overrides.
                environment.pop('LIBGL_ALWAYS_SOFTWARE', None)
                environment.pop('GALLIUM_DRIVER', None)
                environment.pop('MESA_D3D12_DEFAULT_ADAPTER_NAME', None)
                environment.setdefault('DISPLAY', ':0')
                gz_headless = False
            elif has_native_dri:
                environment.pop('LIBGL_ALWAYS_SOFTWARE', None)
                gz_headless = os.environ.get('AUTOWHEEL_DESKTOP_SERVICE') == '1' or not gui
            else:
                environment.pop('GALLIUM_DRIVER', None)
                environment['LIBGL_ALWAYS_SOFTWARE'] = '1'
                environment['LP_NUM_THREADS'] = '4'
                gz_headless = True
            environment.update(AUTOWHEEL_KINEMATIC='0', AUTOWHEEL_URDF_OUTPUT=str(self.world_dir / 'robot.urdf'),
                AUTOWHEEL_GZ_HEADLESS='1' if gz_headless else '0',
                GZ_SIM_SYSTEM_PLUGIN_PATH=str(self.root / 'install/autowheel_gazebo/lib') + ':' +
                                        environment.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''))
            origin = self.SCENARIOS[scenario]['spawn']
            sim_cal = next((p for p in (self.root / 'calibration/active_sim_drive.json', self.root / 'calibration/drive.json') if p.is_file()), None)
            sim_env = role_env(environment, 'compute')
            compute_cpus = role_affinity('compute')
            world_file = self.SCENARIOS[scenario].get('world', 'campus.sdf')
            self.start_world_process(['ros2', 'launch', 'autowheel_gazebo', 'sim.launch.py',
                                      'world:=' + world_file,
                                      'gazebo_gui:=false',
                                      *(['calibration:=' + str(sim_cal)] if sim_cal else []),
                                      *[f'spawn_{k}:={v}' for k, v in origin.items()]],
                                     'gazebo', sim_env, cpu_affinity=compute_cpus)
            self.wait(lambda: time.monotonic() - self.clock_wall_received < 3.0 and
                              self.fresh(self.imu_received, 3.0), 100.0, 'Gazebo sensors')
            self.start_world_process(['python3', str(self.root / 'scripts/lidar_self_filter.py'),
                                      '--ros-args', '-p', 'use_sim_time:=true'],
                                     'self-filter', sim_env, cpu_affinity=compute_cpus)
            self.start_world_process(['python3', str(self.root / 'scripts/real_sensors_node.py'),
                                      '--sim', '--ros-args', '-p', 'use_sim_time:=true'],
                                     'sim-sensors', sim_env, cpu_affinity=compute_cpus)
            self.wait(lambda: self.sensor_status_received is not None, 15.0, '仿真传感器自滤波与状态')
            self.imu_heading_origin = self.yaw(self.imu.orientation)
            if gui:
                self.open_gazebo()
        with self.lock:
            self.world_status = 'running'

    def stop_environment(self):
        failure = None
        if self.processes or self.imu_calibration or (self.module == 'manual' and self.status == 'running'):
            try:
                self.stop_stage()
            except Exception as error:
                failure = error
        sensors = self.world_processes.get('sensors')
        if self.hardware and self.world_status == 'running' and sensors and sensors.process.poll() is None:
            self.disable_lidars()
        for name, process in reversed(list(self.world_processes.items())):
            try:
                process.stop(grace=8.0)
                self.world_processes.pop(name, None)
            except Exception as error:
                failure = error
        with self.lock:
            self.world_status = 'error' if failure else 'idle'
            self.world_id = self.world_id if failure else None
            self.clock_received = self.imu_received = None
            self.clock_wall_received = 0.0
            self.h30_received = 0.0
            self.imu_firmware = None
            self.sim_time = 0.0
            self.fix = self.imu = None
            self.fix_history.clear()
            self.imu_heading_origin = None
            self.base_connected = False
            self.base_received = None
            self.base_state = None
            self.sensor_ages = {}
            self.sensor_status_received = None
            if not failure:
                self.hardware_link = None
                self.session_open = False
        self.cache.clear()
        if failure:
            raise failure
        if self.environment_lock is not None:
            self.environment_lock.close()
            self.environment_lock = None

    def mapping_reference(self):
        if self.hardware:
            return None
        fix = self.fix_position()
        if fix is None or self.imu is None or self.imu_heading_origin is None:
            return None
        heading = self.SCENARIOS[self.scenario]['spawn']['yaw'] + self.yaw(self.imu.orientation) - self.imu_heading_origin
        ax, ay = self.sim_gnss_antenna()
        return {'latitude': fix[0], 'longitude': fix[1], 'yaw': heading, 'x': ax, 'y': ay,
                'antenna_x': ax, 'antenna_y': ay}

    def activate_map_server(self):
        self.wait(lambda: self.clients['map_state'].service_is_ready()
                  and self.clients['map_transition'].service_is_ready(), 35.0, '地图服务连接')
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            if self.closed:
                raise RuntimeError('工作台正在关闭')
            try:
                result = self.request_service('map_state', GetState.Request(), 5.0)
                current = result.current_state.id
                if current == State.PRIMARY_STATE_ACTIVE:
                    self.wait(lambda: self.cache.snapshot() is not None, 10.0, '地图发布')
                    return
                transitions = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
                               State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}
                if current in transitions:
                    self.request_service('map_transition', ChangeState.Request(
                        transition=Transition(id=transitions[current])), 6.0)
            except RuntimeError:
                pass
            time.sleep(0.25)
        raise RuntimeError('地图服务未完成加载和激活')

    def wait_for_localization_input(self):
        self.wait(lambda: self.health_received is not None and self.fresh(self.odom_received, 2.0),
                  35.0, '等待定位器和里程计就绪')

    def seed_handoff(self, pose):
        pose.header.stamp = self.node.get_clock().now().to_msg()
        self.initial_pose.publish(pose)
        self.wait(lambda: self.ndt_health in ('initializing', 'healthy'), 15.0, '确认初始位姿已接收')

    def start_stage(self, module, selected, experiment=None, settings=None, handoff=False, hand_push=False,
                    drive_session=False):
        settings = experiment if module == 'calibration' else settings
        artifacts = self.artifacts()
        calibration = ''
        map_base = None
        origin = self.SCENARIOS[self.scenario]['spawn'] if self.scenario else {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        reference = None
        pose = self.last_pose if handoff and self.fresh(self.pose_received, 3.0) else None
        previous_stop = self.stop_latched
        self.odom_received = None
        previous_stage = bool(self.processes)
        if handoff and pose is None:
            raise RuntimeError('当前建图位姿不可用，请载入地图后重新定位')
        if module == 'mapping' and not hand_push:
            valid = {row['path'] for row in artifacts['calibrations']}
            if selected not in valid:
                raise ValueError('choose a completed calibration before mapping')
            calibration = selected
        elif module == 'navigation':
            row = next((item for item in artifacts['maps'] if item['path'] == selected), None)
            if row is None:
                raise ValueError('choose a saved workflow map before navigation')
            map_base, calibration, origin = row['path'], row['calibration'], row['origin_world']
            self.calibration_summary(self.path(calibration))
            reference = row['geo_reference']
            if reference is None and 'geo_reference' not in json.loads((self.path(map_base).parent / 'session.json').read_text()):
                if row['environment'] == 'simulation':
                    reference = self.campus_reference(origin)
        self.stop_stage(stop_sensors=False)
        self.odom_received = self.health_received = None
        if module == 'mapping' and not hand_push:
            reference = self.mapping_reference()
        geo_alignment = None
        hw_ports = self.active_session_ports or (self.hardware_link or {}).get('sensor_ports', {})
        if self.hardware and 'gnss' in hw_ports and (hand_push or module in ('mapping', 'navigation')):
            extrinsics = yaml.safe_load((self.root / 'src/autowheel_bringup/config/real_sensors.yaml').read_text())['extrinsics']
            geo_alignment = GeoReference(extrinsics, self.imu_north_reference())
        self.cache.clear()
        run = self.root / 'log/workflow_runs' / (datetime.now().strftime('%Y%m%d-%H%M%S-') + module + '-' + uuid.uuid4().hex[:6])
        run.mkdir(parents=True, exist_ok=False)
        metadata = {'module': module, 'calibration': calibration, 'map': map_base,
                    'origin_world': origin, 'map_saved': False, 'settings': settings,
                    'environment': 'hardware' if self.hardware else 'simulation',
                    'scenario': self.scenario, 'geo_reference': reference, 'world_id': self.world_id}
        if drive_session:
            metadata['module'] = 'drive_calibration'
        elif hand_push:
            metadata['hand_push'] = True
            metadata['gnss_enabled'] = geo_alignment is not None
        if self.hardware:
            metadata['sensors'] = list((self.hardware_link or {}).get('sensor_ports', {}))
        (run / 'session.json').write_text(json.dumps(metadata, indent=2) + '\n')
        with self.lock:
            self.session = str(run.relative_to(self.root))
            self.module, self.status = metadata['module'], 'starting'
            self.drive_calibration = ({'phase': None, 'output': None, 'linear': None, 'angular': None,
                                       'estimated': False, 'applied': False,
                                       'settings': self.drive_settings({}, self.default_sprint_duty())} if drive_session else None)
            self.hand_push = hand_push
            self.geo_alignment = geo_alignment
            self.fused_pose = None
            self.settings = dict(settings)
            self.selected_artifact = selected or None
            self.error, self.saved = '', False
            self.pose_received = None
            self.map_reference = reference
            self.ndt_health, self.ndt_map_state, self.keyframes, self.calibration_state = 'waiting', 'empty', 0, None
            self.ndt_diag = {}
            self.ekf_diag = {}
            self.ndt_history.clear()
            self.navigation_ready = False
        environment = dict(os.environ)
        environment['OMP_WAIT_POLICY'] = 'PASSIVE'
        environment['ROS_LOG_DIR'] = str(run / 'ros')
        environment['AUTOWHEEL_KINEMATIC'] = '0'
        environment['AUTOWHEEL_URDF_OUTPUT'] = str(run / 'autowheel.urdf')
        environment['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(self.root / 'install/autowheel_gazebo/lib') + ':' + environment.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
        topics = ['/clock', '/imu/data', '/gnss/fix', '/lidar_16/filtered_points',
                  '/lidar_16/obstacle_points', '/lidar_16/ground_points', '/scan_left', '/scan_right',
                  '/scan_nav', '/ndt/pose_with_covariance', '/ndt/health', '/ndt/keyframes', '/ndt/map_state',
                  '/ndt/map_save_status', '/ndt/initial_alignment', '/autowheel/navigation_ready', '/ekf/pose_with_covariance', '/ekf/odom', '/ekf/twist_with_covariance',
                  '/odom', '/open_loop/twist', '/diagnostics', '/tf', '/tf_static', '/pwm', '/cmd_vel',
                  '/cmd_vel_nav', '/joy/cmd_vel', '/joy/raw_wheels', '/joy/calibration_state',
                  '/duty/left', '/duty/right', '/brake/left', '/brake/right', '/hand_push',
                  '/vehicle/push_cmd', '/vehicle/hand_push_enabled', '/vehicle/motor_state', '/vehicle/stop_latched',
                  '/vehicle/calibration_state', '/vehicle/calibration_arm', '/vehicle/trim', '/initialpose',
                  '/ndt/initialization_progress',
                  '/web/goal_pose', '/web/waypoints', '/web/manual_control', '/web/cancel_navigation',
                  '/web/navigation_status', '/plan', '/local_plan', '/workflow/events', '/workflow/ground_truth',
                  '/navigate_to_pose/_action/status', '/navigate_through_poses/_action/status',
                  '/collision_monitor_state', '/ndt/transform_probability',
                  '/ndt/nearest_voxel_transformation_likelihood', '/ndt/execution_time_ms']
        clock_args = [] if self.hardware else ['--use-sim-time']
        ros_clock = 'false' if self.hardware else 'true'
        if self.hardware:
            topics.extend((*SENSOR_TOPICS, *BASE_TOPICS))
        if not hand_push and (not self.hardware or calibration):
            response = self.request_service('motor_params', SetParameters.Request(parameters=[
                Parameter('calibration_file', value=str(self.path(calibration)) if calibration else '').to_parameter_msg()
            ]), 8.0)
            if not response or not response.results:
                raise RuntimeError('底盘标定服务无响应')
            if not response.results[0].successful:
                raise RuntimeError(response.results[0].reason or '无法加载车辆标定')
        bag_env = role_env(environment, 'background')
        compute_env = role_env(environment, 'compute')
        bg_cpus = role_affinity('background')
        compute_cpus = role_affinity('compute')
        self.start_process(self.io_low_prio(record_command(run / 'bag', topics, (*clock_args, '--include-hidden-topics'))),
                           'bag', bag_env, nice=10, cpu_affinity=bg_cpus)
        base = self.path(map_base) if map_base else run / 'map'
        (run / 'ekf_map_origin.yaml').write_text(yaml.safe_dump(
            {'core_ekf': {'ros__parameters': self.gnss_parameters(reference)}}))
        launch_settings = []
        use_nav = module != 'calibration' and not hand_push
        if use_nav:
            template = Path(get_package_share_directory('autowheel_bringup')) / 'config/nav2_params.yaml'
            nav_params = yaml.safe_load(template.read_text())
            nav_params['controller_server']['ros__parameters']['FollowPath']['vx_max'] = settings['nav_speed_mps']
            local = nav_params['local_costmap']['local_costmap']['ros__parameters']
            glob = nav_params['global_costmap']['global_costmap']['ros__parameters']
            collision = nav_params['collision_monitor']['ros__parameters']
            local['inflation_layer']['inflation_radius'] = settings['inflation_radius']
            glob['inflation_layer']['inflation_radius'] = settings['inflation_radius']
            local['voxel_layer']['lidar_3d']['min_obstacle_height'] = settings['min_obstacle_height']
            if collision['PolygonStop'].get('type') == 'velocity_polygon':
                collision['PolygonStop']['translation_forward']['points'] = self.polygon_stop_points(settings['stop_front_m'])
            else:
                collision['PolygonStop']['points'] = self.polygon_stop_points(settings['stop_front_m'])
            if 'PolygonSlowdown' in collision:
                collision['PolygonSlowdown']['points'] = self.polygon_slowdown_points(settings['stop_front_m'])
            obstacle_layers = [layer for layer in (local.get('obstacle_layer'), glob.get('obstacle_layer')) if layer]
            for layer in obstacle_layers:
                if 'scan_left' in layer:
                    layer['scan_left']['topic'] = '/scan_left/self_filtered'
                if 'scan_right' in layer:
                    layer['scan_right']['topic'] = '/scan_right/self_filtered'
            collision['scan_left']['topic'] = '/scan_left/self_filtered'
            collision['scan_right']['topic'] = '/scan_right/self_filtered'
            disabled = []
            if self.hardware:
                ports = self.active_session_ports or (self.hardware_link or {}).get('sensor_ports', {})
                if 'n10' not in ports:
                    disabled.append('scan_left')
                if 'n10_right' not in ports:
                    disabled.append('scan_right')
            elif not self.sim_sensors.get('n10', True):
                disabled.extend(['scan_left', 'scan_right'])
            if disabled:
                for layer in obstacle_layers:
                    sources = [s for s in layer['observation_sources'].split() if s not in disabled]
                    layer['observation_sources'] = ' '.join(sources)
                collision['observation_sources'] = [s for s in collision['observation_sources'] if s not in disabled]
            config_file = run / 'nav2_params.yaml'
            config_file.write_text(yaml.safe_dump(nav_params, sort_keys=False))
            launch_settings.append(f'nav_params_file:={config_file}')
        if module == 'mapping':
            launch_settings.extend(f'{key}:={settings[key]}' for key in ('grid_min_obstacle_height', 'grid_max_obstacle_height'))
        launch_settings.append('pointcloud_input:=/lidar_16/points')
        # Autoware alignment: non-RTK single-point GNSS is used for geo_reference & initial pose seed,
        # not fused into EKF continuous tracking (prevents multi-meter multipath drift during NDT tracking).
        launch_settings.append('ekf_gnss:=false')
        if hand_push:
            launch_settings.append('ekf_open_loop:=false')
        self.start_process(['ros2', 'launch', 'autowheel_bringup', 'bringup.launch.py',
            'mode:=' + ('localization' if module == 'navigation' else module),
            'use_nav:=' + str(use_nav).lower(), 'use_rviz:=false', 'start_sim:=false',
            'use_sim_time:=' + ros_clock,
            'use_map_server:=' + str(module == 'navigation').lower(), 'manage_saved_map:=false',
            'autosave_interval:=0.0',
            'spawn_x:=' + str(origin['x']), 'spawn_y:=' + str(origin['y']), 'spawn_yaw:=' + str(origin['yaw']),
            'map_path:=' + str(base) + '.pcd', 'grid_path:=' + str(base), 'grid_yaml:=' + str(base) + '.yaml',
            'ekf_config:=' + str(run / 'ekf_map_origin.yaml'), *launch_settings,
            *(['calibration:=' + str(self.path(calibration))] if calibration else [])],
            'launch', compute_env, nice=-5, cpu_affinity=compute_cpus)
        if module == 'navigation':
            self.activate_map_server()
            self.wait_for_localization_input()
        else:
            self.wait(lambda: self.ndt_health == 'healthy' and self.fresh(self.pose_received, 3.0),
                      60.0, 'local map seed')
        if use_nav:
            self.start_process(['ros2', 'run', 'autowheel_control', 'web_navigation', '--ros-args',
                '-p', 'use_sim_time:=' + ros_clock, '-p', 'require_navigation_ready:=true',
                '-p', 'require_known_goal:=' + str(module == 'mapping').lower()],
                'navigation', bag_env, cpu_affinity=bg_cpus)
            self.wait(lambda: self.node.count_publishers('/web/navigation_status') > 0,
                      15.0, 'web navigation interface')
        if drive_session:
            if self.hardware:
                response = self.request_service('motor_get', GetParameters.Request(names=['track_m']), 6.0)
                track = response.values[0].double_value if response and response.values else 0.0
                if not math.isfinite(track) or track <= 0.0:
                    raise RuntimeError('请先在底盘参数文件中配置实测轮距 track_m')
                simulated_arg = 'false'
            else:
                dims = json.loads((self.root / 'src/autowheel_description/models/wheelchair/dimensions.json').read_text())
                track = float(dims['rear_track']) / 1000.0
                simulated_arg = 'true'
            output = str(run / 'manual_drive.json')
            with self.lock:
                self.drive_calibration['output'] = output
            self.start_process(['ros2', 'run', 'autowheel_control', 'drive_calibrator', '--ros-args',
                '-p', f'use_sim_time:={ros_clock}', '-p', 'exit_on_done:=false',
                '-p', f'simulated:={simulated_arg}', '-p', 'workbench_phase:=manual',
                '-p', f'wheel_track:={track}', '-p', f'output_path:={output}'],
                'drive_calibrator', bag_env, cpu_affinity=bg_cpus)
            self.wait(lambda: self.calibration_state is not None, 20.0, 'calibration interface')
        if previous_stage and not previous_stop:
            self.service('stop', False)
            self.wait(lambda: not self.stop_latched, 3.0, '解除驻停')
        if pose is not None:
            self.seed_handoff(pose)
        with self.lock:
            self.status = 'running'
        self.emit('stage_started', module=module, calibration=calibration, map=map_base)

    def save_map(self, name):
        if self.module != 'mapping' or self.status != 'running':
            raise ValueError('请先启动建图')
        was_stopped = self.stop_latched
        self.pwm.publish(Twist())
        self.service('stop', True)
        try:
            for client in ('cancel_pose', 'cancel_path'):
                if self.clients[client].service_is_ready():
                    self.clients[client].call_async(CancelGoal.Request())
            self.emit('map_save_requested')
            self.service('save', timeout=120.0)
            run = self.path(self.session)
            if not all((run / ('map.' + suffix)).stat().st_size > 0 for suffix in ('pcd', 'pgm', 'yaml')):
                raise RuntimeError('地图文件保存不完整')
            metadata = json.loads((run / 'session.json').read_text())
            metadata['map_saved'] = True
            if self.map_reference is not None:
                metadata['geo_reference'] = self.map_reference
            if name:
                metadata['map_name'] = name
            temporary = run / 'session.json.tmp'
            temporary.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + '\n')
            temporary.replace(run / 'session.json')
            with self.lock:
                self.saved = True
            self.emit('map_saved', map=str((run / 'map').relative_to(self.root)), brake_latched=True)
        finally:
            if not was_stopped:
                self.service('stop', False)
                self.wait(lambda: not self.stop_latched, 3.0, '解除保存驻停')

    def default_sprint_duty(self):
        return 0.60

    @staticmethod
    def drive_settings(settings, default_duty=0.60):
        defaults = {
            'duty_limit': default_duty,
            'halving_iterations': 4,
            'linear_max_on_time': 4.0,
            'angular_max_on_time': 3.0,
        }
        if not isinstance(settings, dict) or set(settings) - defaults.keys():
            raise ValueError('仅可设置最大占空比、二分次数、直线最大通电时间和旋转最大通电时间')
        values = {**defaults, **settings}
        if type(values['halving_iterations']) is not int or not 0 <= values['halving_iterations'] <= 10:
            raise ValueError('二分次数须为 0–10 的整数')
        duty_limit = values['duty_limit']
        if type(duty_limit) not in (int, float) or not math.isfinite(duty_limit) or not 0.01 <= duty_limit <= 1.0:
            raise ValueError('最大占空比须在 1%–100% 之间')
        values['duty_limit'] = float(duty_limit)
        for key in ('linear_max_on_time', 'angular_max_on_time'):
            value = values[key]
            if type(value) not in (int, float) or not math.isfinite(value) or not 0.5 <= value <= 30.0:
                raise ValueError('最大通电时间须在 0.5–30.0 秒之间')
            values[key] = float(value)
        return values

    def drive_running(self):
        cal = self.calibration_state or {}
        return bool(self.drive_calibration and cal.get('state') == 'recording')

    def drive_status(self):
        drive = self.drive_calibration
        cal = self.calibration_state or {}
        analysis = cal.get('analysis') or {}
        curve = analysis.get('curve') or []
        angular_curve = analysis.get('angular_curve') or []
        segments = cal.get('segments') or []
        pose = self.last_pose.pose.pose if self.last_pose else None
        joy_cal = self.joy_cal_state if self.fresh(self.joy_cal_received, 2.0) else cal.get('joy_cal')
        has_measured = any(row.get('duty', 0) > 0 and row.get('speed_mps', 0) > 0 for row in curve)
        return {
            'phase': 'manual',
            'running': self.drive_running(),
            'settings': dict(drive['settings']),
            'blocker': self.drive_permission(),
            'map_locked': self.ndt_map_state == 'frozen',
            'ndt_map_state': self.ndt_map_state,
            'pose': [pose.position.x, pose.position.y, self.yaw(pose.orientation)] if pose else None,
            'straight_ready': has_measured,
            'rotation_source': analysis.get('rotation_source'),
            'applied': drive['applied'],
            'has_measured': has_measured,
            'linear_curve': curve,
            'angular_curve': angular_curve,
            'linear_measured': analysis.get('measured_linear') or [],
            'angular_measured': analysis.get('measured_angular') or [],
            'segments': segments,
            'analysis': analysis,
            'trim': dict(self.trim_state),
            'joy_cal': joy_cal,
            'manual_status': cal.get('state', 'warmup'),
            'active_duration_s': cal.get('active_duration_s', 0.0),
            'active_target': cal.get('active_target', [0.0, 0.0]),
        }

    def stop_drive_process(self):
        for index, (name, process) in enumerate(self.processes):
            if name == 'drive_calibrator':
                process.stop(grace=5.0)
                del self.processes[index]
                return

    def drive_permission(self):
        if not self.base_link_ready() or self.stop_latched:
            return '等待底盘连接或解除停止'
        if self.base_state == 'ESTOP_OPEN':
            return '急停跳线已拔出（蓝灯闪烁），请插回急停跳线'
        if not self.fresh(self.joy_received, 2.0) or self.joy_state is None:
            return '等待手柄状态'
        return ''

    def apply_drive_calibration(self):
        drive = self.drive_calibration
        output_path = Path(drive['output']) if drive.get('output') else None
        if not output_path or not output_path.is_file():
            raise RuntimeError('暂无可用标定文件，请先按手柄 A 采集至少一段有效数据')
        result = json.loads(output_path.read_text())
        if not any(row.get('duty', 0) > 0 and row.get('speed_mps', 0) > 0 for row in result.get('curve', [])):
            raise RuntimeError('标定曲线缺少有效正速度档位，请先按手柄 A 采集平直段')
        trim = result.get('trim') or {}
        left_pm = int(trim.get('left_pm', 1000))
        right_pm = int(trim.get('right_pm', 1000))

        output = self.path(self.session) / 'drive.json'
        active = self.root / ('calibration/active_real_drive.json' if self.hardware else 'calibration/active_sim_drive.json')
        compact_result = {k: v for k, v in result.items() if k != 'segments'}
        write_json(output, compact_result)
        active.parent.mkdir(parents=True, exist_ok=True)
        pending = active.with_name(active.stem + '.pending.json')
        write_json(pending, compact_result)
        response = self.request_service('motor_params', SetParameters.Request(parameters=[
            Parameter('left_trim_pm', value=left_pm).to_parameter_msg(),
            Parameter('right_trim_pm', value=right_pm).to_parameter_msg(),
            Parameter('calibration_file', value=str(output)).to_parameter_msg(),
        ]), 8.0)
        if not response or not response.results or any(not item.successful for item in response.results):
            reasons = [item.reason for item in (response.results if response else []) if not item.successful and item.reason]
            raise RuntimeError('; '.join(reasons) if reasons else '底盘未确认应用标定与 NVS 配平')
        pending.replace(active)
        self._artifacts_cache = None
        with self.lock:
            drive['applied'] = True
        self.emit('drive_calibration_applied', rotation_source=result.get('rotation_source'),
                  left_trim_pm=left_pm, right_trim_pm=right_pm)

    def run_drive_action(self, action, settings):
        if action == 'drive_lock_map':
            self.service('freeze_map', True, timeout=8.0)
            with self.lock:
                self.ndt_map_state = 'frozen'
            self.cal_arm_pub.publish(Bool(data=True))
        elif action == 'drive_unlock_map':
            self.cal_arm_pub.publish(Bool(data=False))
            self.service('freeze_map', False, timeout=8.0)
            with self.lock:
                self.ndt_map_state = 'session'
        elif action == 'drive_undo':
            self.service('drive_undo', timeout=3.0)
            with self.lock:
                self.drive_calibration['applied'] = False
        elif action == 'drive_clear':
            self.service('drive_clear', timeout=3.0)
            with self.lock:
                self.drive_calibration['applied'] = False
        elif action == 'drive_stop':
            self.cal_arm_pub.publish(Bool(data=False))
            if self.clients['drive_abort'].wait_for_service(timeout_sec=1.0):
                self.service('drive_abort', timeout=3.0)
            else:
                self.stop_drive_process()
                with self.lock:
                    self.calibration_state = {'state': 'done', 'exit_code': 1, 'hint': '已停止本阶段'}
        else:
            self.apply_drive_calibration()

    @staticmethod
    def polygon_stop_points(front_m):
        # Tight last-resort forward stop envelope outside sensor self-crop box (x in [-0.45, 0.92], y in [-0.42, 0.42]).
        bevel_x = max(0.84, front_m - 0.14)
        return (
            f'[[{front_m:.2f}, 0.28], [{front_m:.2f}, -0.28], [{bevel_x:.2f}, -0.44], '
            f'[-0.32, -0.44], [-0.42, -0.26], [-0.42, 0.26], [-0.32, 0.44], [{bevel_x:.2f}, 0.44]]'
        )

    @staticmethod
    def polygon_slowdown_points(front_m):
        slow_front = max(1.35, front_m + 0.25)
        return f'[[{slow_front:.2f}, 0.58], [{slow_front:.2f}, -0.58], [-0.60, -0.58], [-0.60, 0.58]]'

    @staticmethod
    def navigation_settings(settings, mapping=False, default_speed=0.50, current=None):
        cur = current or {}
        defaults = {
            'nav_speed_mps': float(cur.get('nav_speed_mps', default_speed)),
            'stop_front_m': float(cur.get('stop_front_m', 0.98)),
            'inflation_radius': float(cur.get('inflation_radius', 0.85)),
            'min_obstacle_height': float(cur.get('min_obstacle_height', 0.08)),
        }
        if mapping:
            defaults.update(
                grid_min_obstacle_height=float(cur.get('grid_min_obstacle_height', 0.15)),
                grid_max_obstacle_height=float(cur.get('grid_max_obstacle_height', 1.40)),
            )
        if not isinstance(settings, dict) or set(settings) - defaults.keys():
            raise ValueError('无效的导航或建图参数')
        values = {**defaults, **settings}
        for key, value in values.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f'{key} 必须是有限数值')
            values[key] = float(value)
        if not 0.05 <= values['nav_speed_mps'] <= 1.6:
            raise ValueError('巡航速度须在 0.05–1.60 m/s 之间')
        if not 0.96 <= values['stop_front_m'] <= 1.50:
            raise ValueError('前向停障须在 0.96–1.50 m 之间（须大于自车裁剪 0.92 m）')
        if not 0.25 <= values['inflation_radius'] <= 1.20:
            raise ValueError('膨胀半径须在 0.25–1.20 m 之间')
        if not 0.02 <= values['min_obstacle_height'] <= 0.40:
            raise ValueError('最小障碍高须在 0.02–0.40 m 之间')
        if mapping:
            if not 0 <= values['grid_min_obstacle_height'] < values['grid_max_obstacle_height']:
                raise ValueError('投影高度应满足 0 ≤ 下限 < 上限')
        return values

    def _set_node_parameters(self, client_key, params, label):
        msgs = [Parameter(name, value=val).to_parameter_msg() for name, val in params]
        response = self.request_service(client_key, SetParameters.Request(parameters=msgs), 8.0)
        if response is None or len(response.results) != len(msgs):
            raise RuntimeError(f'{label} 无参数服务响应')
        for result in response.results:
            if not result.successful:
                raise RuntimeError(result.reason or f'{label} 未接受参数更新')

    def set_navigation_speed(self, settings):
        if isinstance(settings, (int, float)):
            settings = {'nav_speed_mps': float(settings)}
        with self.lock:
            prev = dict(self.settings)
        controller_params = []
        local_params = []
        global_params = []
        collision_params = []
        if 'nav_speed_mps' in settings and settings['nav_speed_mps'] != prev.get('nav_speed_mps'):
            controller_params.append(('FollowPath.vx_max', settings['nav_speed_mps']))
        if 'stop_front_m' in settings and settings['stop_front_m'] != prev.get('stop_front_m'):
            collision_params.append(('PolygonStop.translation_forward.points', self.polygon_stop_points(settings['stop_front_m'])))
            collision_params.append(('PolygonSlowdown.points', self.polygon_slowdown_points(settings['stop_front_m'])))
        if 'inflation_radius' in settings and settings['inflation_radius'] != prev.get('inflation_radius'):
            local_params.append(('inflation_layer.inflation_radius', settings['inflation_radius']))
            global_params.append(('inflation_layer.inflation_radius', settings['inflation_radius']))
        if 'min_obstacle_height' in settings and settings['min_obstacle_height'] != prev.get('min_obstacle_height'):
            local_params.append(('voxel_layer.lidar_3d.min_obstacle_height', settings['min_obstacle_height']))
        if controller_params:
            self._set_node_parameters('nav_speed', controller_params, 'MPPI 控制器')
        if collision_params:
            self._set_node_parameters('collision_monitor_params', collision_params, '停障监测')
        if local_params:
            self._set_node_parameters('local_costmap_params', local_params, '局部代价地图')
        if global_params:
            self._set_node_parameters('global_costmap_params', global_params, '全局代价地图')
        with self.lock:
            self.settings.update(settings)
            self.nav_speed = self.settings.get('nav_speed_mps', self.nav_speed)
            self.nav_stop_front = self.settings.get('stop_front_m', self.nav_stop_front)
            self.nav_inflation_radius = self.settings.get('inflation_radius', self.nav_inflation_radius)
            self.nav_min_obstacle_height = self.settings.get('min_obstacle_height', self.nav_min_obstacle_height)
        self.emit('navigation_speed_changed', target_mps=self.nav_speed, settings=dict(self.settings))

    def start_imu_calibration(self):
        self.start_session_sensors('imu_calibration')
        ports = self.active_session_ports or self.hardware_link['sensor_ports']
        name = datetime.now().strftime('%Y%m%d-%H%M%S-imu-') + uuid.uuid4().hex[:6]
        directory = self.root / 'log/imu_calibration' / name
        directory.mkdir(parents=True)
        write_json(directory / 'session.json', {'module': 'imu_calibration', 'sensors': list(ports)})
        with self.lock:
            self.session = str(directory.relative_to(self.root))
            self.module, self.status = 'imu_calibration', 'starting'
        environment = role_env({**os.environ, 'ROS_LOG_DIR': str(directory / 'ros')}, 'background')
        self.start_process(self.io_low_prio(record_command(directory / 'bag', (*SENSOR_TOPICS, *BASE_TOPICS))),
                           'bag', environment, nice=10, cpu_affinity=role_affinity('background'))
        with self.lock:
            self.imu_calibration = Calibration(directory, ports['imu'])
            self.imu_calibration.latest = self.h30_received
            self.status, self.session_open = 'running', True

    def start_manual_session(self):
        self.service('stop', True, timeout=3.0)
        name = datetime.now().strftime('%Y%m%d-%H%M%S-manual-') + uuid.uuid4().hex[:6]
        directory = self.root / 'log/workflow_runs' / name
        directory.mkdir(parents=True)
        write_json(directory / 'session.json', {
            'module': 'manual', 'environment': 'hardware' if self.hardware else 'simulation',
            'sensors': list((self.hardware_link or {}).get('sensor_ports', {})),
        })
        with self.lock:
            self.module, self.status = 'manual', 'starting'
            self.session = str(directory.relative_to(self.root))
            self.selected_artifact = None
            self.settings = {}
            self.saved = self.navigation_ready = False
        topics = (*SENSOR_TOPICS, *LOCALIZATION_TOPICS, *BASE_TOPICS)
        extra = () if self.hardware else ('--use-sim-time',)
        if not self.hardware:
            topics = (*topics, '/clock')
        environment = role_env({**os.environ, 'ROS_LOG_DIR': str(directory / 'ros')}, 'background')
        self.start_process(self.io_low_prio(record_command(directory / 'bag', topics, extra)),
                           'bag', environment, nice=10, cpu_affinity=role_affinity('background'))
        with self.lock:
            self.status, self.session_open = 'running', True

    def imu_north_reference(self):
        path = self.root / 'log/imu_calibration/active.json'
        if path.is_file():
            reference = json.loads(path.read_text())
            port = (self.hardware_link or {}).get('sensor_ports', {}).get('imu')
            if reference['port'] == port and reference.get('north_yaw_rad') is not None:
                return reference
        return None

    def run_imu_action(self, action, north):
        calibration = self.imu_calibration
        if action == 'imu_stationary':
            with self.lock:
                calibration.north = north
                calibration.phase = 'stationary'
                calibration.samples = []
            try:
                until = time.monotonic() + 3.
                self.wait(lambda: time.monotonic() >= until, 4., 'H30 静止采样')
                with self.lock:
                    samples = calibration.samples[:]
                mean, spread = stationary_stats([sample[1:4] for sample in samples])
                calibration.save_samples('stationary.csv', samples)
                if north:
                    calibration.north_xy = tuple(sum(axis) / len(samples) for axis in
                                                  zip(*(sample[4:6] for sample in samples)))
                with self.lock:
                    calibration.gyro = mean
                    calibration.phase = 'ready'
                self.emit('imu_stationary', mean_dps=mean.tolist(), std_dps=spread.tolist(), north=north)
            except Exception:
                with self.lock:
                    calibration.phase = 'setup'
                raise
        elif action == 'imu_start_turn':
            with self.lock:
                calibration.samples = []
                calibration.phase = 'turning'
        elif action == 'imu_preview':
            with self.lock:
                if calibration.coverage < 345:
                    raise ValueError('请沿同一方向转完一整圈')
                samples = calibration.samples[:]
            magnetic, preview = planar_fit([sample[4:6] for sample in samples])
            calibration.save_samples('turn.csv', samples)
            with self.lock:
                calibration.magnetic, calibration.preview = magnetic, preview
                calibration.phase = 'preview'
        elif action == 'imu_apply':
            self.apply_imu_calibration(calibration)
        else:
            with self.lock:
                self.imu_calibration = Calibration(calibration.directory, calibration.port)
                self.imu_calibration.latest = self.h30_received
                self.imu_calibration.north = calibration.north

    def apply_imu_calibration(self, calibration):
        import serial

        with self.lock:
            fix = self.fix[0] if self.fix_position() else None
        declination = None
        if calibration.north and fix is not None:
            extrinsics = yaml.safe_load((self.root / 'src/autowheel_bringup/config/real_sensors.yaml').read_text())['extrinsics']
            declination = GeoReference(extrinsics).declination(fix)
        self.emit('h30_driver_paused')
        self.world_processes['h30'].stop(grace=5.)
        del self.world_processes['h30']
        try:
            with (self.root / '.cache/official_sensors/h30/driver.lock').open('a') as driver_lock:
                fcntl.flock(driver_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with serial.Serial(calibration.port, 460800, timeout=.05, write_timeout=.5, exclusive=True) as port:
                    result = H30Serial(port).apply(calibration)
            result['north_declination_deg'] = declination
            with self.lock:
                calibration.applied, calibration.phase = result, 'applied'
            self.read_imu_firmware(calibration.port)
            write_json(calibration.directory / 'result.json', result)
            write_json(calibration.directory.parent / 'active.json', result)
        finally:
            with self.lock:
                self.h30_received = calibration.latest = 0.
            self.start_h30(calibration.port)
            self.wait(lambda: time.monotonic() - self.h30_received < 2., 10., '恢复 H30 数据')
            self.emit('h30_driver_resumed')

    def submit(self, payload):
        if not isinstance(payload, dict) or set(payload) - {'action', 'artifact', 'experiment', 'settings',
                                                              'scenario', 'gui', 'name', 'hardware', 'north', 'sensors'}:
            raise ValueError('invalid workflow request fields')
        action = payload.get('action')
        stage_starts = ('start_mapping', 'start_navigation')
        starts = (*stage_starts, 'start_imu_calibration', 'start_drive_calibration')
        tasks = (*stage_starts, 'handoff_navigation')
        worlds = ('start_environment', 'attach_hardware', 'stop_environment', 'open_gazebo')
        if action not in (*starts, *tasks, *worlds, *self.IMU_ACTIONS, *self.DRIVE_ACTIONS,
                          'start_manual', 'stop', 'save_map', 'set_navigation_speed'):
            raise ValueError('未知操作')
        if 'north' in payload and (action != 'imu_stationary' or type(payload['north']) is not bool):
            raise ValueError('无效的真北标定选项')
        if action == 'start_environment' and not self.hardware:
            scenario = payload.get('scenario')
            if not isinstance(scenario, str) or scenario not in self.SCENARIOS:
                raise ValueError('请选择仿真场景')
            if type(payload.get('gui', True)) is not bool:
                raise ValueError('无效的 Gazebo 窗口选项')
        if action == 'attach_hardware' and not self.hardware:
            raise ValueError('请进入硬件启动台')
        if 'hardware' in payload:
            if not self.hardware or action not in ('start_environment', 'attach_hardware'):
                raise ValueError('硬件选项仅适用于连接硬件')
            payload = {**payload, 'hardware': hardware_settings(payload['hardware'])}
        if action == 'save_map':
            name = payload.get('name', '')
            if not isinstance(name, str) or len(name) > 80:
                raise ValueError('地图名称最多 80 个字符')
        if not isinstance(payload.get('artifact', ''), str):
            raise ValueError('artifact must be a listed project path')
        if action in ('drive_start_linear', 'drive_start_angular'):
            payload = {**payload, 'experiment': self.drive_settings(payload.get('experiment', {}), self.default_sprint_duty())}
        elif 'experiment' in payload:
            raise ValueError('experiment settings apply to calibration only')
        if action in ('start_mapping', 'start_navigation', 'handoff_navigation', 'set_navigation_speed'):
            is_map = action == 'start_mapping' or (action == 'set_navigation_speed' and self.module == 'mapping')
            base = self.settings or {
                'nav_speed_mps': self.nav_speed,
                'stop_front_m': self.nav_stop_front,
                'inflation_radius': self.nav_inflation_radius,
                'min_obstacle_height': self.nav_min_obstacle_height,
            }
            payload = {**payload, 'settings': self.navigation_settings(
                payload.get('settings', {}), is_map, self.nav_speed, base)}
        elif 'settings' in payload:
            raise ValueError('巡航和地图参数适用于建图或导航')
        artifacts = self.artifacts()
        source = 'hardware' if self.hardware else 'simulation'
        calibrations = {row['path'] for row in artifacts['calibrations'] if row['environment'] == source}
        if action == 'start_mapping' and payload.get('artifact') not in calibrations:
            raise ValueError('请选择当前环境已完成的标定')
        if action == 'start_navigation':
            selected_map = next((item for item in artifacts['maps'] if item['path'] == payload.get('artifact')), None)
            if selected_map is None:
                raise ValueError('请选择已保存的地图')
            if selected_map['calibration'] not in calibrations:
                raise ValueError('这张地图关联的标定与当前环境不符')
        with self.lock:
            if self.closed or self.busy:
                raise RuntimeError('当前操作尚未结束')
            if self.session_open and action in (*starts, 'start_manual', 'start_environment', 'attach_hardware', 'stop_environment'):
                raise RuntimeError('请先结束当前会话')
            if action in ('start_environment', 'attach_hardware') and self.world_status == 'running':
                raise RuntimeError('当前环境已连接')
            if action == 'open_gazebo' and (self.hardware or self.world_status != 'running'):
                raise RuntimeError('请先启动仿真')
            if action in (*tasks, 'start_manual') and self.world_status != 'running':
                raise RuntimeError('请先连接实车传感器' if self.hardware else '请先启动仿真')
            if action == 'start_imu_calibration' and not self.imu_calibration_ready():
                raise RuntimeError('请使用工控机启动台连接 H30，并等待原始磁场数据')
            if action == 'start_drive_calibration' and (
                    self.world_status != 'running' or (self.hardware and self.hardware_blocker())):
                raise RuntimeError('请先连接底盘与传感器' if self.hardware else '请先启动仿真')
            if action in self.DRIVE_ACTIONS:
                if not self.session_open or self.status != 'running' or not self.drive_calibration:
                    raise RuntimeError('请先进入油门标定')
                result = self.drive_status()
                if action == 'drive_apply':
                    if not result['straight_ready']:
                        raise RuntimeError('请先按手柄 A 采集至少一段有效标定数据')
                    blocker = self.drive_permission()
                    if blocker:
                        raise RuntimeError(blocker)
                if action == 'drive_lock_map' and self.last_pose is None:
                    raise RuntimeError('请遥控移动建立局部地图，等待至少一帧定位')
            if action in self.IMU_ACTIONS:
                if not self.session_open or not self.imu_calibration or (
                        self.imu_calibration.phase not in self.IMU_ACTIONS[action]):
                    raise RuntimeError('请按 IMU 标定步骤操作')
                if action != 'imu_reset' and not self.imu_calibration_ready():
                    raise RuntimeError('H30 数据已中断')
            if action == 'start_manual' and self.hardware and (
                    not self.base_link_ready() or (self.hardware_link or {}).get('source') == 'qemu'):
                raise RuntimeError('运控需要已握手的实体底盘')
            if action in tasks and self.hardware:
                blocker = self.hardware_blocker()
                if blocker:
                    raise RuntimeError(blocker)
            if action in ('save_map', 'handoff_navigation'):
                if not self.session_open or self.status != 'running' or self.module != 'mapping':
                    raise RuntimeError('请先启动建图')
                if action == 'handoff_navigation':
                    if not self.saved or not self.fresh(self.pose_received, 3.0):
                        raise RuntimeError('请先保存当前地图并确认车辆位姿可用')
                    payload = {**payload, 'artifact': self.session + '/map'}
            if action == 'set_navigation_speed' and (
                    not self.session_open or self.status != 'running' or self.module not in ('mapping', 'navigation')):
                raise RuntimeError('请先启动建图或导航')
            self.busy = True
            self.action = action
            self.error = ''
            self.worker = threading.Thread(target=self.run_action, args=(payload,), daemon=True)
            self.worker.start()
        return {'accepted': True, 'action': action}

    def run_action(self, payload):
        try:
            action = payload['action']
            if action in ('start_environment', 'attach_hardware'):
                self.start_environment(payload.get('scenario'), payload.get('gui', True), payload.get('hardware'))
            elif action == 'open_gazebo':
                self.open_gazebo()
            elif action == 'stop_environment':
                self.stop_environment()
            elif action == 'start_imu_calibration':
                self.start_imu_calibration()
            elif action == 'start_drive_calibration':
                self.start_session_sensors('calibration', payload.get('sensors'))
                self.start_stage('calibration', '', experiment={}, hand_push=True, drive_session=True)
                with self.lock:
                    self.session_open = True
            elif action in self.DRIVE_ACTIONS:
                self.run_drive_action(action, payload.get('experiment'))
            elif action in self.IMU_ACTIONS:
                self.run_imu_action(action, payload.get('north', False))
            elif action == 'start_manual':
                self.start_manual_session()
            elif action in ('start_mapping', 'start_navigation', 'handoff_navigation'):
                handoff = action == 'handoff_navigation'
                mod = 'navigation' if handoff else action[6:]
                if not handoff:
                    self.start_session_sensors(mod, payload.get('sensors'))
                self.start_stage(mod, payload.get('artifact', ''),
                                 payload.get('experiment'), payload.get('settings'), handoff)
                with self.lock:
                    self.session_open = True
                    if 'settings' in payload:
                        s = payload['settings']
                        self.nav_speed = s['nav_speed_mps']
                        self.nav_stop_front = s['stop_front_m']
                        self.nav_inflation_radius = s['inflation_radius']
                        self.nav_min_obstacle_height = s['min_obstacle_height']
            elif action == 'set_navigation_speed':
                self.set_navigation_speed(payload['settings'])
            elif action == 'save_map':
                self.save_map(payload.get('name', '').strip())
            else:
                resume_idle = (bool(self.processes) and not self.stop_latched and not self.hand_push
                               and self.module not in ('imu_calibration', 'manual'))
                self.stop_stage()
                if resume_idle:
                    self.service('stop', False)
                with self.lock:
                    self.session_open = False
            self.emit('action_finished', action=action)
        except Exception as error:
            self.emit('action_failed', action=payload['action'], message=str(error))
            failed_action = payload['action']
            if failed_action in ('start_environment', 'attach_hardware'):
                try:
                    self.stop_environment()
                except Exception as cleanup_error:
                    self.emit('cleanup_failed', message=str(cleanup_error))
            elif failed_action in ('start_mapping', 'start_navigation',
                                   'start_imu_calibration', 'start_drive_calibration', 'start_manual',
                                   'handoff_navigation'):
                try:
                    self.stop_stage()
                except Exception as cleanup_error:
                    self.emit('cleanup_failed', message=str(cleanup_error))
                with self.lock:
                    self.status = 'error'
                    self.session_open = self.session_open or bool(self.processes)
            with self.lock:
                if failed_action == 'stop':
                    self.status = 'error'
                self.error = str(error)
        finally:
            self._artifacts_at = 0.0
            with self.lock:
                self.action = None
                self.busy = False

    def monitor(self):
        while not self.closed:
            self._refresh_access_info()
            time.sleep(.5)
            with self.lock:
                armed = bool(
                    self.session_open and self.module == 'drive_calibration'
                    and self.status == 'running' and self.ndt_map_state == 'frozen'
                )
            try:
                self.cal_arm_pub.publish(Bool(data=armed))
            except Exception:
                pass
            with self.lock:
                if self.closed or self.busy:
                    continue
                failed = next((name for name, process in self.world_processes.items()
                               if name != 'gui' and process.process.poll() is not None), None)
                failed = failed or next((name for name, process in self.processes if process.process.poll() is not None), None)
                if failed is None:
                    continue
                self.busy = True
                self.action = 'recovering'
                self.worker = threading.Thread(target=self.handle_exit, args=(failed,), daemon=True)
                self.worker.start()

    def handle_exit(self, name):
        message = name + ' exited unexpectedly'
        try:
            self.emit('component_failed', component=name)
            if name in self.world_processes:
                self.stop_environment()
            else:
                self.stop_stage()
        except Exception as error:
            message += '; ' + str(error)
        finally:
            with self.lock:
                self.status, self.error, self.action, self.busy = 'error', message, None, False

    def close(self):
        with self.lock:
            self.closed = True
            worker = self.worker
        if worker:
            worker.join(timeout=125.0)
        self.stop_environment()
        self.watchdog.join(timeout=2.0)
