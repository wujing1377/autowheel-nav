"""Xbox-compatible gamepad driver over Linux joydev (/dev/input/js*).

Supports two driving modes:
- Normal driving mode ('velocity', default or switched with B): continuous analog
  control publishing velocity commands on /joy/cmd_vel (m/s, rad/s).
- Calibration raw mode ('calibration_raw', switched with A when armed by
  /vehicle/calibration_arm): stepped fixed duty gears (0.2..1.0 in 0.2 steps via
  D-pad), threshold stick activation to full gear duty, proportional ramping, and
  raw wheel duty output on /joy/raw_wheels.
"""

import errno
import json
import math
import os
import struct

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String


EVENT_FORMAT = '<IhBB'
EVENT_SIZE = struct.calcsize(EVENT_FORMAT)
EVENT_BUTTON = 0x01
EVENT_AXIS = 0x02
AXIS_SCALE = 32767.0
CALIBRATION_GEARS = (0.2, 0.4, 0.6, 0.8, 1.0)


def apply_deadzone(value, deadzone):
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    scaled = min(1.0, (magnitude - deadzone) / (1.0 - deadzone))
    return scaled if value > 0 else -scaled


def shape_curve(value, expo):
    return math.copysign((1.0 - expo) * abs(value) + expo * (value * value), value)


def slew(current, target, accel_step, decel_step):
    if current * target < 0.0:
        target = 0.0
    step = decel_step if abs(target) < abs(current) else accel_step
    delta = target - current
    if abs(delta) <= step:
        return target
    return current + math.copysign(step, delta)


def proportional_slew(current_left, current_right, target_left, target_right, accel_step, decel_step):
    """Ramp two wheel duties proportionally along a ray so both reach target together."""
    cur_mag = max(abs(current_left), abs(current_right))
    tgt_mag = max(abs(target_left), abs(target_right))
    if tgt_mag < 1e-6:
        if cur_mag <= decel_step:
            return 0.0, 0.0
        scale = (cur_mag - decel_step) / cur_mag
        return current_left * scale, current_right * scale

    if cur_mag > 1e-6:
        same_ray = (
            abs(current_left * target_right - current_right * target_left) <= 1e-3 * max(cur_mag, tgt_mag)
            and (current_left * target_left + current_right * target_right) > 0.0
        )
        if not same_ray:
            if cur_mag <= decel_step:
                return 0.0, 0.0
            scale = (cur_mag - decel_step) / cur_mag
            return current_left * scale, current_right * scale

    step = decel_step if tgt_mag < cur_mag else accel_step
    if abs(tgt_mag - cur_mag) <= step:
        return target_left, target_right
    next_mag = cur_mag + math.copysign(step, tgt_mag - cur_mag)
    ratio = next_mag / tgt_mag
    return target_left * ratio, target_right * ratio


class XboxGamepad(Node):
    def __init__(self):
        super().__init__('xbox_gamepad')
        self.declare_parameter('device', '/dev/input/js0')
        self.declare_parameter('deadzone', 0.12)
        self.declare_parameter('normal_speed', 0.50)
        self.declare_parameter('sprint_speed', 1.00)
        self.declare_parameter('reverse_ratio', 0.50)
        self.declare_parameter('max_angular_speed', 0.80)
        self.declare_parameter('linear_expo', 0.50)
        self.declare_parameter('turn_expo', 0.50)
        self.declare_parameter('turn_slowdown', 0.25)
        self.declare_parameter('speed_turn_damp', 0.20)
        self.declare_parameter('accel_rate', 0.55)
        self.declare_parameter('reverse_accel_rate', 0.40)
        self.declare_parameter('turn_accel_rate', 1.40)
        self.declare_parameter('decel_rate', 1.30)
        self.declare_parameter('turn_decel_rate', 2.60)
        self.declare_parameter('raw_accel_rate', 0.60)
        self.declare_parameter('raw_spin_accel_rate', 0.40)
        self.declare_parameter('raw_decel_rate', 0.90)
        self.declare_parameter('spin_duty_ratio', 0.25)
        self.declare_parameter('composite_inner_ratio', 0.50)
        self.declare_parameter('axis_x', 3)
        self.declare_parameter('axis_y', 1)
        self.declare_parameter('dpad_x_axis', 6)
        self.declare_parameter('dpad_y_axis', 7)
        self.declare_parameter('sprint_button', 5)
        self.declare_parameter('brake_button', 4)
        self.declare_parameter('release_button', 7)
        self.declare_parameter('confirm_button', 0)
        self.declare_parameter('cancel_button', 1)
        self.declare_parameter('rate_hz', 50.0)

        self.device = self.get_parameter('device').value
        self.deadzone = float(self.get_parameter('deadzone').value)
        self.normal_speed = float(self.get_parameter('normal_speed').value)
        self.sprint_speed = float(self.get_parameter('sprint_speed').value)
        self.reverse_ratio = float(self.get_parameter('reverse_ratio').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.linear_expo = float(self.get_parameter('linear_expo').value)
        self.turn_expo = float(self.get_parameter('turn_expo').value)
        self.turn_slowdown = float(self.get_parameter('turn_slowdown').value)
        self.speed_turn_damp = float(self.get_parameter('speed_turn_damp').value)
        self.accel_rate = float(self.get_parameter('accel_rate').value)
        self.reverse_accel_rate = float(self.get_parameter('reverse_accel_rate').value)
        self.turn_accel_rate = float(self.get_parameter('turn_accel_rate').value)
        self.decel_rate = float(self.get_parameter('decel_rate').value)
        self.turn_decel_rate = float(self.get_parameter('turn_decel_rate').value)
        self.raw_accel_rate = float(self.get_parameter('raw_accel_rate').value)
        self.raw_spin_accel_rate = float(self.get_parameter('raw_spin_accel_rate').value)
        self.raw_decel_rate = float(self.get_parameter('raw_decel_rate').value)
        self.spin_duty_ratio = float(self.get_parameter('spin_duty_ratio').value)
        self.composite_inner_ratio = float(self.get_parameter('composite_inner_ratio').value)
        self.axis_x = int(self.get_parameter('axis_x').value)
        self.axis_y = int(self.get_parameter('axis_y').value)
        self.dpad_x_axis = int(self.get_parameter('dpad_x_axis').value)
        self.dpad_y_axis = int(self.get_parameter('dpad_y_axis').value)
        self.sprint_button = int(self.get_parameter('sprint_button').value)
        self.brake_button = int(self.get_parameter('brake_button').value)
        self.release_button = int(self.get_parameter('release_button').value)
        self.confirm_button = int(self.get_parameter('confirm_button').value)
        self.cancel_button = int(self.get_parameter('cancel_button').value)
        rate_hz = float(self.get_parameter('rate_hz').value)

        if not 0.0 <= self.deadzone < 1.0:
            raise ValueError('deadzone must be in [0, 1)')
        if not 0.0 < self.normal_speed <= 3.0 or not 0.0 < self.sprint_speed <= 3.0:
            raise ValueError('normal_speed and sprint_speed must be in (0, 3]')
        if not 0.0 < self.reverse_ratio <= 1.0 or not 0.0 < self.max_angular_speed <= 6.0:
            raise ValueError('reverse_ratio or max_angular_speed out of range')
        if not 0.0 <= self.linear_expo <= 1.0 or not 0.0 <= self.turn_expo <= 1.0:
            raise ValueError('linear_expo and turn_expo must be in [0, 1]')
        if not 0.0 <= self.turn_slowdown < 1.0 or not 0.0 <= self.speed_turn_damp < 1.0:
            raise ValueError('turn_slowdown and speed_turn_damp must be in [0, 1)')
        if not 0.0 < self.spin_duty_ratio <= 1.0:
            raise ValueError('spin_duty_ratio must be in (0, 1]')
        if not 0.0 <= self.composite_inner_ratio < 1.0:
            raise ValueError('composite_inner_ratio must be in [0, 1)')
        if min(self.accel_rate, self.reverse_accel_rate, self.turn_accel_rate, self.decel_rate,
               self.turn_decel_rate, self.raw_accel_rate, self.raw_spin_accel_rate,
               self.raw_decel_rate, rate_hz) <= 0.0:
            raise ValueError('ramp rates and rate_hz must be positive')

        self.dt = 1.0 / rate_hz
        self.fd = None
        self.axes = {}
        self.buttons = {}
        self.prev_dpad = (0, 0)
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.raw_left = 0.0
        self.raw_right = 0.0
        self.mode = 'velocity'
        self.calibration_arm = False
        self.gear_index = 0
        self.wait_neutral = False
        self._open_retry_tick = 0
        self._cal_pub_tick = 0
        self._last_cal_sig = None

        self.cmd_vel_pub = self.create_publisher(Twist, '/joy/cmd_vel', 1)
        self.raw_wheels_pub = self.create_publisher(Twist, '/joy/raw_wheels', 1)
        self.cal_state_pub = self.create_publisher(String, '/joy/calibration_state', 10)
        self.brake_pub = self.create_publisher(Bool, '/joy/brake', 1)
        self.connection_pub = self.create_publisher(Bool, '/joy/connected', 10)
        self.release_pub = self.create_publisher(Empty, '/joy/release', 1)
        self.confirm_pub = self.create_publisher(Empty, '/joy/confirm', 1)
        self.create_subscription(Bool, '/vehicle/calibration_arm', self._on_calibration_arm, 10)
        self.create_timer(self.dt, self._tick)

    def _sticks_neutral(self):
        return (
            abs(self.axes.get(self.axis_y, 0.0)) <= self.deadzone
            and abs(self.axes.get(self.axis_x, 0.0)) <= self.deadzone
        )

    def _switch_mode(self, target_mode):
        if target_mode == self.mode:
            return
        self.mode = target_mode
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.raw_left = 0.0
        self.raw_right = 0.0
        self.wait_neutral = not self._sticks_neutral()
        self.cmd_vel_pub.publish(Twist())
        self.raw_wheels_pub.publish(Twist())
        self.get_logger().info(f'Gamepad mode switched to {self.mode} (gear={CALIBRATION_GEARS[self.gear_index]:.1f})')

    def _on_calibration_arm(self, msg):
        armed = bool(msg.data)
        if self.calibration_arm == armed:
            return
        self.calibration_arm = armed
        if not armed and self.mode == 'calibration_raw':
            self._switch_mode('velocity')

    def close_device(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
            self.axes.clear()
            self.buttons.clear()
            self.prev_dpad = (0, 0)
            self.current_linear = 0.0
            self.current_angular = 0.0
            self.raw_left = 0.0
            self.raw_right = 0.0
            self.wait_neutral = False
            self.brake_pub.publish(Bool(data=False))
            self.cmd_vel_pub.publish(Twist())
            self.raw_wheels_pub.publish(Twist())

    def _open_device(self):
        try:
            self.fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
            self.get_logger().info(f'Gamepad connected: {self.device}')
        except FileNotFoundError:
            self.fd = None

    def _handle_dpad_step(self, dx, dy):
        prev_dx, prev_dy = self.prev_dpad
        self.prev_dpad = (dx, dy)
        if self.mode != 'calibration_raw':
            return
        delta = 0
        if dy == -1 and prev_dy != -1:
            delta += 1
        elif dy == 1 and prev_dy != 1:
            delta -= 1
        elif dx == 1 and prev_dx != 1:
            delta += 1
        elif dx == -1 and prev_dx != -1:
            delta -= 1
        if delta:
            next_idx = max(0, min(len(CALIBRATION_GEARS) - 1, self.gear_index + delta))
            if next_idx != self.gear_index:
                self.gear_index = next_idx
                self.get_logger().info(f'Calibration gear: {CALIBRATION_GEARS[self.gear_index] * 100:.0f}%')

    def _poll_events(self):
        while True:
            try:
                data = os.read(self.fd, EVENT_SIZE * 32)
            except BlockingIOError:
                return True
            except OSError as error:
                if error.errno in (errno.ENODEV, errno.EIO, errno.ENXIO):
                    self.get_logger().warn(f'Gamepad disconnected: {error}')
                    self.close_device()
                    return False
                raise
            if not data:
                self.get_logger().warn('Gamepad closed')
                self.close_device()
                return False
            if len(data) % EVENT_SIZE != 0:
                raise RuntimeError(f'unexpected joydev read size: {len(data)}')
            for offset in range(0, len(data), EVENT_SIZE):
                _, value, raw_type, number = struct.unpack_from(EVENT_FORMAT, data, offset)
                is_init = bool(raw_type & 0x80)
                kind = raw_type & ~0x80
                if kind == EVENT_AXIS:
                    self.axes[number] = max(-1.0, min(1.0, value / AXIS_SCALE))
                    if not is_init and number in (self.dpad_x_axis, self.dpad_y_axis):
                        dx = int(round(self.axes.get(self.dpad_x_axis, 0.0)))
                        dy = int(round(self.axes.get(self.dpad_y_axis, 0.0)))
                        self._handle_dpad_step(dx, dy)
                elif kind == EVENT_BUTTON:
                    pressed = bool(value)
                    prev = self.buttons.get(number, False)
                    self.buttons[number] = pressed
                    if not is_init and pressed and not prev:
                        if number == self.release_button:
                            self.release_pub.publish(Empty())
                        elif number == self.confirm_button:
                            if self.calibration_arm:
                                self._switch_mode('calibration_raw')
                            else:
                                self.confirm_pub.publish(Empty())
                        elif number == self.cancel_button:
                            self._switch_mode('velocity')

    def _publish_cal_state(self, target_left, target_right, braking):
        gear = CALIBRATION_GEARS[self.gear_index]
        settled = (
            self.mode == 'calibration_raw'
            and not braking
            and (abs(target_left) > 0.01 or abs(target_right) > 0.01)
            and abs(self.raw_left - target_left) <= 1e-3
            and abs(self.raw_right - target_right) <= 1e-3
        )
        sig = (
            self.fd is not None, self.mode, self.calibration_arm, self.gear_index,
            round(target_left, 4), round(target_right, 4),
            round(self.raw_left, 4), round(self.raw_right, 4),
            settled, braking, self.wait_neutral,
        )
        self._cal_pub_tick += 1
        if sig == self._last_cal_sig and self._cal_pub_tick < 5:
            return
        self._last_cal_sig = sig
        self._cal_pub_tick = 0
        payload = {
            'connected': self.fd is not None,
            'mode': self.mode,
            'armed': self.calibration_arm,
            'gear_index': self.gear_index,
            'gear_duty': gear,
            'gears': list(CALIBRATION_GEARS),
            'target_left': round(target_left, 4),
            'target_right': round(target_right, 4),
            'cmd_left': round(self.raw_left, 4),
            'cmd_right': round(self.raw_right, 4),
            'ramped_settled': settled,
            'braking': braking,
            'wait_neutral': self.wait_neutral,
        }
        self.cal_state_pub.publish(String(data=json.dumps(payload)))

    def _raw_targets(self):
        if self.wait_neutral:
            return 0.0, 0.0
        raw_y = -self.axes.get(self.axis_y, 0.0)
        raw_x = -self.axes.get(self.axis_x, 0.0)
        fwd = 1 if raw_y > self.deadzone else (-1 if raw_y < -self.deadzone else 0)
        yaw = 1 if raw_x > self.deadzone else (-1 if raw_x < -self.deadzone else 0)
        gear = CALIBRATION_GEARS[self.gear_index]
        if fwd == 0 and yaw == 0:
            return 0.0, 0.0
        if fwd != 0 and yaw == 0:
            return fwd * gear, fwd * gear
        if fwd == 0 and yaw != 0:
            spin = gear * self.spin_duty_ratio
            return -yaw * spin, yaw * spin
        # Composite rotation: outer wheel = +-gear, inner wheel = +-composite_inner_ratio * gear.
        inner = fwd * self.composite_inner_ratio * gear
        outer = fwd * gear
        return (inner, outer) if yaw > 0 else (outer, inner)

    def _tick(self):
        if self.fd is None:
            self._open_retry_tick += 1
            if self._open_retry_tick >= 50:
                self._open_retry_tick = 0
                self._open_device()
            if self.fd is None:
                if self._open_retry_tick in (1, 25):
                    self.connection_pub.publish(Bool(data=False))
                    self._publish_cal_state(0.0, 0.0, False)
                return
            self._open_retry_tick = 0
        if not self._poll_events():
            self.connection_pub.publish(Bool(data=False))
            self._publish_cal_state(0.0, 0.0, False)
            return
        self.connection_pub.publish(Bool(data=True))

        if self.wait_neutral and self._sticks_neutral():
            self.wait_neutral = False

        braking = bool(self.buttons.get(self.brake_button))
        self.brake_pub.publish(Bool(data=braking))
        if braking:
            self.current_linear = 0.0
            self.current_angular = 0.0
            self.raw_left = 0.0
            self.raw_right = 0.0
            self.cmd_vel_pub.publish(Twist())
            self.raw_wheels_pub.publish(Twist())
            self._publish_cal_state(0.0, 0.0, True)
            return

        if self.mode == 'calibration_raw':
            target_left, target_right = self._raw_targets()
            pure_spin = abs(target_left + target_right) < 1e-4 and abs(target_left - target_right) > 1e-4
            accel_rate = self.raw_spin_accel_rate if pure_spin else self.raw_accel_rate
            self.raw_left, self.raw_right = proportional_slew(
                self.raw_left, self.raw_right, target_left, target_right,
                accel_rate * self.dt, self.raw_decel_rate * self.dt,
            )
            self.current_linear = 0.0
            self.current_angular = 0.0
            self.cmd_vel_pub.publish(Twist())
            raw_msg = Twist()
            raw_msg.linear.x = self.raw_left
            raw_msg.linear.y = self.raw_right
            self.raw_wheels_pub.publish(raw_msg)
            self._publish_cal_state(target_left, target_right, False)
            return

        # Normal velocity driving mode (B)
        self.raw_left = 0.0
        self.raw_right = 0.0
        self.raw_wheels_pub.publish(Twist())
        if self.wait_neutral:
            linear_target = 0.0
            angular_target = 0.0
        else:
            forward = apply_deadzone(-self.axes.get(self.axis_y, 0.0), self.deadzone)
            yaw = apply_deadzone(-self.axes.get(self.axis_x, 0.0), self.deadzone)
            max_speed = self.sprint_speed if self.buttons.get(self.sprint_button) else self.normal_speed
            if forward < 0.0:
                max_speed *= self.reverse_ratio
                yaw = -yaw
            forward_shaped = shape_curve(forward, self.linear_expo)
            yaw_shaped = shape_curve(yaw, self.turn_expo)
            linear_target = forward_shaped * max_speed * (1.0 - self.turn_slowdown * abs(yaw_shaped))
            angular_target = yaw_shaped * self.max_angular_speed * (1.0 - self.speed_turn_damp * abs(forward_shaped))
        fwd_accel = self.reverse_accel_rate if linear_target < 0.0 else self.accel_rate
        self.current_linear = slew(self.current_linear, linear_target, fwd_accel * self.dt, self.decel_rate * self.dt)
        self.current_angular = slew(self.current_angular, angular_target,
                                    self.turn_accel_rate * self.dt, self.turn_decel_rate * self.dt)
        msg = Twist()
        msg.linear.x = self.current_linear
        msg.angular.z = self.current_angular
        self.cmd_vel_pub.publish(msg)
        self._publish_cal_state(0.0, 0.0, False)


def main():
    rclpy.init()
    node = XboxGamepad()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close_device()
        node.destroy_node()
        rclpy.try_shutdown()
