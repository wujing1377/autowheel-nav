"""Drive the ESP32 base over a local serial port or a TCP bridge."""

import binascii
import json
import math
import socket
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import SetBool

from nav_car_control.drive_feedforward import DriveFeedforward
from nav_car_control.stiction_compensator import StictionBreakawayCompensator, load_imu_extrinsics


DUTY_SCALE = 1000
TRIM_MIN_PM = 500
TRIM_MAX_PM = 1500
TRIM_DEFAULT_PM = 1000
BRAKE = ('B', 0, 0)
MAX_FRAME = 64
ACK_TIMEOUT = 0.30


def command_frame(sequence, mode, left, right):
    body = f'C,{sequence},{mode},{left},{right}'.encode('ascii')
    return body + f'*{binascii.crc_hqx(body, 0xffff):04X}\n'.encode('ascii')


def parse_status(line):
    if len(line) >= MAX_FRAME:
        return None
    try:
        body, checksum = line.split(b'*')
        if len(checksum) != 4 or int(checksum, 16) != binascii.crc_hqx(body, 0xffff):
            return None
        kind, sequence, mode, left, right = body.decode('ascii').split(',')
        sequence, left, right = int(sequence), int(left), int(right)
    except (ValueError, UnicodeError):
        return None
    if kind != 'S' or mode not in ('B', 'C', 'D', 'U', 'T', 'E', 'L') or not 0 <= sequence <= 65535:
        return None
    if mode == 'T':
        if not (TRIM_MIN_PM <= left <= TRIM_MAX_PM and TRIM_MIN_PM <= right <= TRIM_MAX_PM):
            return None
        return sequence, mode, left, right
    if mode in ('D', 'U'):
        if max(abs(left), abs(right)) > DUTY_SCALE or not (left or right):
            return None
        return sequence, mode, left, right
    if left or right:
        return None
    return sequence, mode, left, right


class RealBase(Node):
    def __init__(self):
        super().__init__('real_base')
        startup = ParameterDescriptor(read_only=True)
        self.declare_parameter('serial_port', '', startup)
        self.declare_parameter('host', '127.0.0.1', startup)
        self.declare_parameter('port', 17006, startup)
        self.declare_parameter('serial_startup_delay', 0.0, startup)
        self.declare_parameter('max_duty', 0.25, startup)
        self.declare_parameter('left_sign', 1, startup)
        self.declare_parameter('right_sign', 1, startup)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('track_m', 0.0, startup)
        self.declare_parameter('left_trim_pm', -1)
        self.declare_parameter('right_trim_pm', -1)
        self.declare_parameter('breakaway_enabled', True, startup)
        self.declare_parameter('breakaway_max_boost_duty', 0.06, startup)
        self.declare_parameter('sensors_config_file', '', startup)

        self.serial_port = self.get_parameter('serial_port').value
        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value
        self.serial_startup_delay = self.get_parameter('serial_startup_delay').value
        if not 0 <= self.serial_startup_delay <= 10:
            raise ValueError('serial_startup_delay must be between 0 and 10 seconds')
        self.max_duty = self.get_parameter('max_duty').value
        self.signs = tuple(self.get_parameter(side + '_sign').value for side in ('left', 'right'))
        self.track = self.get_parameter('track_m').value
        if not 0 < self.port <= 65535 or not 0 < self.max_duty <= 1:
            raise ValueError('port and max_duty are out of range')
        if not all(sign in (-1, 1) for sign in self.signs):
            raise ValueError('left_sign and right_sign must be +1 or -1')
        path = self.get_parameter('calibration_file').value
        self.curves = None
        self.angular_curve = None
        if path:
            self._load_calibration(path)
        else:
            self.get_logger().info('Fallback open-loop curve active until calibration_file is loaded.')
        self.add_on_set_parameters_callback(self._set_parameters)

        self.connection = None
        self.reconnect_at = 0.0
        self.serial_ready_at = 0.0
        self.buffer = b''
        self.pending = None
        self.sequence = 0
        self.status_mode = None
        self.trim_queried = False
        self.trim_left_pm = TRIM_DEFAULT_PM
        self.trim_right_pm = TRIM_DEFAULT_PM
        self.trim_pub_tick = 0
        self.status_pub_tick = 0
        self.last_status_sig = None
        self.stop_latched = False
        self.coast = False
        self.manual = False
        self.joy_pwm = None
        self.joy_cmd_vel = None
        self.joy_raw = None
        self.joy_cal_mode = 'velocity'
        self.joy_brake = False
        self.joy_brake_at = 0.0
        self.joy_takeover = False
        self.joy_connected = False
        self.calibration_brake_at = -math.inf
        self.pwm = None
        self.velocity = None

        imu_xyz, imu_rpy = load_imu_extrinsics(self.get_parameter('sensors_config_file').value or None)
        self.breakaway = StictionBreakawayCompensator(
            imu_xyz=imu_xyz,
            imu_rpy=imu_rpy,
            enabled=self.get_parameter('breakaway_enabled').value,
            max_boost_duty=float(self.get_parameter('breakaway_max_boost_duty').value),
        )
        self._last_breakaway_giveups = 0
        self.get_logger().info(
            f'IMU breakaway compensator {"enabled" if self.breakaway.enabled else "disabled"} '
            f'(imu_xyz={imu_xyz}, imu_rpy={imu_rpy}, max_boost={self.breakaway.max_boost_duty:.2f})'
        )

        self.duties = [self.create_publisher(Float64, f'/duty/{side}', 10) for side in ('left', 'right')]
        self.brakes = [self.create_publisher(Bool, f'/brake/{side}', 10) for side in ('left', 'right')]
        self.state_pub = self.create_publisher(String, '/vehicle/motor_state', 10)
        self.stop_pub = self.create_publisher(Bool, '/vehicle/stop_latched', 10)
        self.link_pub = self.create_publisher(Bool, '/vehicle/base_connected', 10)
        self.trim_pub = self.create_publisher(String, '/vehicle/trim', 10)
        self.joy_active_pub = self.create_publisher(Bool, '/joy/active', 10)
        self.joy_state_pub = self.create_publisher(String, '/joy/control_state', 10)
        self.cancel_nav_pub = self.create_publisher(Empty, '/web/cancel_navigation', 10)
        self.create_subscription(Twist, '/joy/pwm', self._on_joy_pwm, 1)
        self.create_subscription(Twist, '/joy/cmd_vel', self._on_joy_cmd_vel, 1)
        self.create_subscription(Twist, '/joy/raw_wheels', self._on_joy_raw_wheels, 1)
        self.create_subscription(String, '/joy/calibration_state', self._on_joy_cal_state, 10)
        self.create_subscription(Bool, '/joy/brake', self._on_joy_brake, 1)
        self.create_subscription(Empty, '/joy/release', self._on_joy_release, 1)
        self.create_subscription(Bool, '/joy/connected', self._on_joy_connection, 10)
        self.create_subscription(Empty, '/vehicle/calibration_brake', self._on_calibration_brake, 1)
        self.create_subscription(Twist, '/pwm', self._on_pwm, 1)
        self.create_subscription(Twist, '/cmd_vel', self._on_velocity, 1)
        self.create_subscription(Bool, '/web/manual_control', self._on_manual, 1)
        self.create_subscription(Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ekf/odom', self._on_odom, 10)
        self.create_service(SetBool, '/vehicle/stop', self._set_stop)
        self.create_service(SetBool, '/vehicle/coast', self._set_coast)
        self.create_timer(0.02, self._tick)

    def _load_calibration(self, path):
        if not path:
            self.curves = None
            self.angular_curve = None
            return
        if not math.isfinite(self.track) or self.track <= 0:
            raise ValueError('请通过底盘参数文件配置实测轮距 track_m')
        curves = tuple(DriveFeedforward(path, side=side) for side in ('left', 'right'))
        if not all(curve.groups[1] and curve.groups[-1] for curve in curves):
            raise ValueError('wheel calibration needs usable points in both directions')
        angular = DriveFeedforward(path, kind='angular')
        self.angular_curve = angular if angular.groups[1] and angular.groups[-1] else None
        self.curves = curves

    def _publish_trim(self):
        self.trim_pub.publish(String(data=json.dumps({
            'left_pm': self.trim_left_pm,
            'right_pm': self.trim_right_pm,
            'queried': self.trim_queried,
        })))

    def _send_and_wait_trim(self, mode, left_val, right_val):
        if self.connection is None:
            raise OSError('ESP32 未连接，无法读写 NVS 油门配平')
        if self.pending is not None:
            deadline = time.monotonic() + ACK_TIMEOUT
            while self.pending is not None and time.monotonic() < deadline:
                self._receive()
                if self.pending is not None:
                    time.sleep(0.005)
            if self.pending is not None:
                raise TimeoutError('ESP32 acknowledgment timeout before trim command')
        self.sequence = (self.sequence + 1) & 0xffff
        target_seq = self.sequence
        frame = command_frame(target_seq, mode, left_val, right_val)
        send = self.connection.write if self.serial_port else self.connection.send
        if send(frame) != len(frame):
            raise ConnectionError('incomplete trim frame')
        deadline = time.monotonic() + ACK_TIMEOUT
        while time.monotonic() < deadline:
            data = self._read_transport()
            if data:
                *lines, self.buffer = (self.buffer + data).split(b'\n')
                if len(self.buffer) >= MAX_FRAME:
                    raise ConnectionError('unterminated ESP32 frame')
                for line in lines:
                    status = parse_status(line)
                    if status is None or status[0] != target_seq:
                        continue
                    if status[1] == 'T':
                        self.trim_left_pm, self.trim_right_pm = status[2], status[3]
                        self.trim_queried = True
                        self._publish_trim()
                        return status[2], status[3]
                    raise RuntimeError(f'ESP32 rejected trim command with status {status[1]}')
            time.sleep(0.005)
        raise TimeoutError('ESP32 trim acknowledgment timeout')

    def _set_parameters(self, parameters):
        next_left = None
        next_right = None
        for parameter in parameters:
            if parameter.name == 'calibration_file':
                try:
                    self._load_calibration(parameter.value)
                except (OSError, ValueError, KeyError, TypeError) as error:
                    return SetParametersResult(successful=False, reason=str(error))
            elif parameter.name == 'left_trim_pm':
                next_left = int(parameter.value)
            elif parameter.name == 'right_trim_pm':
                next_right = int(parameter.value)
        if next_left is not None or next_right is not None:
            l_pm = self.trim_left_pm if next_left is None else next_left
            r_pm = self.trim_right_pm if next_right is None else next_right
            if not (TRIM_MIN_PM <= l_pm <= TRIM_MAX_PM and TRIM_MIN_PM <= r_pm <= TRIM_MAX_PM):
                return SetParametersResult(
                    successful=False,
                    reason=f'trim permille must be within [{TRIM_MIN_PM}, {TRIM_MAX_PM}]',
                )
            try:
                self._send_and_wait_trim('T', l_pm, r_pm)
            except (OSError, RuntimeError, TimeoutError) as error:
                return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _joy_braking(self, now):
        return self.joy_brake and now - self.joy_brake_at < 0.25

    def _take_over(self):
        if not self.joy_takeover:
            self.cancel_nav_pub.publish(Empty())
        self.joy_takeover = True
        self.coast = False
        self.pwm = self.velocity = None

    def _on_joy_brake(self, message):
        now = time.monotonic()
        if message.data:
            self.joy_brake_at = now
            self._take_over()
        self.joy_brake = message.data

    def _on_joy_pwm(self, message):
        now = time.monotonic()
        if not math.isfinite(message.linear.x) or not math.isfinite(message.angular.z):
            return
        self.joy_pwm = (now, message.linear.x, message.angular.z)
        if not self._joy_braking(now) and (message.linear.x != 0.0 or message.angular.z != 0.0):
            self._take_over()

    def _on_joy_cmd_vel(self, message):
        now = time.monotonic()
        if not math.isfinite(message.linear.x) or not math.isfinite(message.angular.z):
            return
        self.joy_cmd_vel = (now, message.linear.x, message.angular.z)
        if not self._joy_braking(now) and (message.linear.x != 0.0 or message.angular.z != 0.0):
            self._take_over()

    def _on_joy_raw_wheels(self, message):
        now = time.monotonic()
        if not math.isfinite(message.linear.x) or not math.isfinite(message.linear.y):
            return
        self.joy_raw = (now, message.linear.x, message.linear.y)
        if not self._joy_braking(now) and (message.linear.x != 0.0 or message.linear.y != 0.0):
            self._take_over()

    def _on_joy_cal_state(self, message):
        try:
            data = json.loads(message.data)
            mode = data.get('mode')
            if mode in ('velocity', 'calibration_raw'):
                self.joy_cal_mode = mode
        except (ValueError, TypeError):
            pass

    def _on_joy_release(self, _message):
        now = time.monotonic()
        if not self._joy_moving(now):
            self.joy_takeover = False
            self.pwm = self.velocity = None

    def _on_joy_connection(self, message):
        if self.joy_connected and not message.data:
            self.joy_takeover = False
            self._clear_commands()
        self.joy_connected = message.data

    def _joy_moving(self, now):
        if self._joy_braking(now):
            return True
        if self.joy_cal_mode == 'calibration_raw':
            return (self.joy_raw is not None and now - self.joy_raw[0] < 0.25
                    and bool(self.joy_raw[1] or self.joy_raw[2]))
        if (self.joy_cmd_vel is not None and now - self.joy_cmd_vel[0] < 0.25
                and bool(self.joy_cmd_vel[1] or self.joy_cmd_vel[2])):
            return True
        return (self.joy_pwm is not None and now - self.joy_pwm[0] < 0.25
                and bool(self.joy_pwm[1] or self.joy_pwm[2]))

    def _on_calibration_brake(self, _message):
        self.calibration_brake_at = time.monotonic()
        self.pwm = self.velocity = None

    def _on_pwm(self, message):
        if self.joy_takeover:
            return
        if not self.stop_latched and not self.coast:
            self.pwm = (time.monotonic(), message.linear.x, message.angular.z)

    def _on_velocity(self, message):
        if self.joy_takeover:
            return
        if not self.manual and not self.stop_latched and not self.coast:
            self.velocity = (time.monotonic(), message.linear.x, message.angular.z)

    def _on_manual(self, message):
        if self.manual != message.data:
            self.velocity = None
            self.breakaway.reset()
        self.manual = message.data

    def _on_imu(self, message):
        q = message.orientation
        g = message.angular_velocity
        a = message.linear_acceleration
        self.breakaway.update_imu(
            time.monotonic(),
            (q.x, q.y, q.z, q.w),
            (g.x, g.y, g.z),
            (a.x, a.y, a.z),
        )

    def _on_odom(self, message):
        self.breakaway.update_odom(
            time.monotonic(),
            message.twist.twist.linear.x,
            message.twist.twist.angular.z,
        )

    def _clear_commands(self):
        self.joy_pwm = self.joy_cmd_vel = self.joy_raw = self.pwm = self.velocity = None
        self.joy_brake = False
        self.joy_brake_at = 0.0
        self.breakaway.reset()

    def _set_stop(self, request, response):
        self.stop_latched = request.data
        if self.stop_latched:
            self.coast = False
        self._clear_commands()
        response.success = True
        response.message = 'brake latched' if self.stop_latched else 'ready for a new command'
        return response

    def _set_coast(self, request, response):
        if request.data and (self.stop_latched or self.status_mode is None):
            response.message = 'release stop on a connected base before coasting'
            return response
        self.coast = request.data
        self._clear_commands()
        response.success = True
        response.message = 'coast requested' if self.coast else 'brake requested'
        return response

    def _velocity_to_duties(self, velocity, yaw):
        if (abs(velocity) < 0.04 and abs(yaw) >= 0.04) or (abs(velocity) < 0.06 and abs(yaw) >= 0.15):
            if self.angular_curve:
                duty = self.angular_curve.duty(yaw)
            else:
                duty = DriveFeedforward.angular_fallback(yaw)
            return -duty, duty
        track = self.track if (math.isfinite(self.track) and self.track > 0) else 0.51
        offset = yaw * (track / 2.0)
        if self.curves:
            return tuple(curve.duty(speed) for curve, speed in zip(self.curves, (velocity - offset, velocity + offset)))
        return DriveFeedforward.fallback(velocity - offset), DriveFeedforward.fallback(velocity + offset)

    def _target(self, now):
        if self.stop_latched:
            return BRAKE
        if self._joy_braking(now):
            return BRAKE
        drive_mode = 'D'
        if self.joy_takeover:
            if self.joy_cal_mode == 'calibration_raw':
                if self.joy_raw and now - self.joy_raw[0] < 0.25:
                    _, left_raw, right_raw = self.joy_raw
                    wheel_duties = left_raw, right_raw
                    drive_mode = 'U'
                else:
                    return 'C', 0, 0
            elif self.joy_cmd_vel and now - self.joy_cmd_vel[0] < 0.25:
                _, velocity, yaw = self.joy_cmd_vel
                if not math.isfinite(velocity) or not math.isfinite(yaw):
                    return BRAKE
                wheel_duties = self._velocity_to_duties(velocity, yaw)
            elif self.joy_pwm and now - self.joy_pwm[0] < 0.25:
                _, forward, yaw = self.joy_pwm
                wheel_duties = forward - yaw, forward + yaw
            else:
                return 'C', 0, 0
        elif self.coast:
            return 'C', 0, 0
        elif now - self.calibration_brake_at < 0.20:
            return BRAKE
        elif self.pwm and now - self.pwm[0] < 0.25:
            _, forward, yaw = self.pwm
            wheel_duties = forward - yaw, forward + yaw
        elif self.velocity and now - self.velocity[0] < 0.25:
            _, velocity, yaw = self.velocity
            if not math.isfinite(velocity) or not math.isfinite(yaw):
                self.breakaway.reset()
                return BRAKE
            left_d, right_d = self._velocity_to_duties(velocity, yaw)
            wheel_duties = self.breakaway.apply(now, velocity, yaw, left_d, right_d)
            if self.breakaway.gave_up_count != self._last_breakaway_giveups:
                self._last_breakaway_giveups = self.breakaway.gave_up_count
                self.get_logger().warning(
                    'Breakaway boost reached cap without vehicle motion; entering cooldown to prevent pushing obstacle',
                    throttle_duration_sec=2.0,
                )
        else:
            self.breakaway.reset()
            return 'C', 0, 0
        if self.joy_takeover or self.coast or (self.pwm and now - self.pwm[0] < 0.25):
            self.breakaway.reset()
        if not all(math.isfinite(duty) for duty in wheel_duties):
            return BRAKE
        left, right = (round(DUTY_SCALE * sign * max(-self.max_duty, min(duty, self.max_duty)))
                       for sign, duty in zip(self.signs, wheel_duties))
        return (drive_mode, left, right) if left or right else ('C', 0, 0)

    def _publish_status(self, mode, left=0, right=0):
        connected = mode is not None
        joy_state = ('awaiting_start' if self.joy_takeover else 'released') if self.joy_connected else 'disconnected'
        self.trim_pub_tick += 1
        if self.trim_pub_tick >= 25:
            self.trim_pub_tick = 0
            self._publish_trim()
        sig = (connected, mode, left, right, self.stop_latched, self.joy_takeover, joy_state)
        self.status_pub_tick += 1
        if sig == self.last_status_sig and self.status_pub_tick < 10:
            return
        self.last_status_sig = sig
        self.status_pub_tick = 0
        self.link_pub.publish(Bool(data=connected))
        self.stop_pub.publish(Bool(data=self.stop_latched))
        self.joy_active_pub.publish(Bool(data=self.joy_takeover))
        self.joy_state_pub.publish(String(data=joy_state))
        if not connected:
            self.state_pub.publish(String(data='DISCONNECTED'))
            return
        if mode == 'E':
            self.state_pub.publish(String(data='ESTOP_OPEN'))
            for duty_pub, brake_pub in zip(self.duties, self.brakes):
                duty_pub.publish(Float64(data=0.0))
                brake_pub.publish(Bool(data=True))
            return
        state = {'B': 'BRAKE', 'C': 'COAST', 'D': 'DRIVE', 'U': 'DRIVE'}[mode]
        if mode in ('D', 'U') and not (left and right):
            state = 'MIXED'
        self.state_pub.publish(String(data=state))
        for duty, sign, duty_pub, brake_pub in zip((left, right), self.signs, self.duties, self.brakes):
            duty_pub.publish(Float64(data=sign * duty / DUTY_SCALE))
            brake_pub.publish(Bool(data=mode != 'C' and duty == 0))

    def close_link(self):
        if self.connection is not None:
            self.connection.close()
        self.connection = None
        self.pending = None
        self.status_mode = None
        self.trim_queried = False
        self.buffer = b''
        self.stop_latched = False
        self.coast = False
        self.calibration_brake_at = -math.inf
        self._clear_commands()

    def _open_transport(self):
        if self.serial_port:
            import serial

            connection = serial.Serial(baudrate=115200, timeout=0, write_timeout=0.05,
                                       exclusive=True, dsrdtr=False, rtscts=False, xonxoff=False)
            connection.port = self.serial_port
            connection.dtr = connection.rts = False
            connection.open()
            self.connection = connection
        else:
            self.connection = socket.create_connection((self.host, self.port), timeout=0.05)
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.setblocking(False)

    def _read_transport(self):
        if self.serial_port:
            return self.connection.read(4096)
        try:
            data = self.connection.recv(4096)
        except BlockingIOError:
            return b''
        if not data:
            raise ConnectionError('bridge disconnected')
        return data

    def _receive(self):
        data = self._read_transport()
        if not data:
            return
        *lines, self.buffer = (self.buffer + data).split(b'\n')
        if len(self.buffer) >= MAX_FRAME:
            raise ConnectionError('unterminated ESP32 frame')
        for line in lines:
            status = parse_status(line)
            if status is None or self.pending is None or status[0] != self.pending[0]:
                continue
            if status[1] == 'L':
                raise ConnectionError('ESP32 needs brake handshake after reset or timeout')
            if status[1] == 'T':
                self.trim_left_pm, self.trim_right_pm = status[2], status[3]
                self.trim_queried = True
                self._publish_trim()
                self.pending = None
                continue
            self.pending = None
            _, self.status_mode, left, right = status
            self._publish_status(self.status_mode, left, right)

    def _tick(self):
        now = time.monotonic()
        if self.connection is None:
            self._publish_status(None)
            if now < self.reconnect_at:
                return
            self.reconnect_at = now + 0.5
            try:
                self._open_transport()
                self.serial_ready_at = time.monotonic() + self.serial_startup_delay
                self.trim_queried = False
            except OSError:
                self.close_link()
                return
        try:
            if now < self.serial_ready_at:
                # The QEMU UART starts the ESP32 ROM on its first client connection.
                # Drain the boot console while leaving the firmware's RX line idle.
                self._read_transport()
                return
            if self.pending is not None and now >= self.pending[1]:
                raise TimeoutError('ESP32 acknowledgment timeout')
            self._receive()
            if self.pending is not None:
                return
            self.sequence = (self.sequence + 1) & 0xffff
            if not self.trim_queried:
                frame = command_frame(self.sequence, 'Q', 0, 0)
                send = self.connection.write if self.serial_port else self.connection.send
                if send(frame) != len(frame):
                    raise ConnectionError('incomplete trim query frame')
                self.pending = self.sequence, time.monotonic() + ACK_TIMEOUT, 'Q'
                return
            mode, left, right = self._target(now)
            if self.joy_takeover:
                mode = mode.lower()
            frame = command_frame(self.sequence, mode, left, right)
            send = self.connection.write if self.serial_port else self.connection.send
            if send(frame) != len(frame):
                raise ConnectionError('incomplete control frame')
            self.pending = self.sequence, time.monotonic() + ACK_TIMEOUT, mode
        except OSError as error:
            self.get_logger().warn(f'Base link lost: {error}', throttle_duration_sec=2.0)
            self.close_link()
            self.reconnect_at = now + 0.5
            self._publish_status(None)


def main():
    rclpy.init()
    node = None
    try:
        node = RealBase()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_link()
            node.destroy_node()
        rclpy.try_shutdown()
