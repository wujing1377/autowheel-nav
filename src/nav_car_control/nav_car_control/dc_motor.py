#!/usr/bin/env python3
"""12 V geared DC motors driven by PWM duty cycle.

duty in [-1, 1] is the H-bridge command. Torque falls with speed:

    tau = tau_stall * (duty - omega / omega_no_load)

omega is the simulator's joint velocity, used only as the motor's back-EMF.
It is not published as wheel odometry.

/pwm carries a direct duty command (linear.x forward, angular.z differential).
/cmd_vel uses calibrated speed feedforward when available, with gyro yaw feedback.
A fresh /pwm overrides /cmd_vel.
"""

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker

from nav_car_control.drive_feedforward import DriveFeedforward


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


class DcMotor(Node):
    def __init__(self):
        super().__init__('dc_motor')
        self.declare_parameter('tau_stall', 1.0)
        self.declare_parameter('v_no_load', 1.6)
        self.declare_parameter('wheel_radius', 0.065)
        self.declare_parameter('track', 0.30)
        self.declare_parameter('v_full', 4.0)
        self.declare_parameter('yaw_gain', 2.0)
        self.declare_parameter('min_yaw_duty', 0.15)
        self.declare_parameter('forward_sign', -1.0)
        self.declare_parameter('cmd_timeout', 0.25)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('brake_torque', 1.0)
        self.declare_parameter('brake_speed_threshold', 0.05)
        self.declare_parameter('coast', False)
        self.declare_parameter('left_joint', 'rear_left_wheel_joint')
        self.declare_parameter('right_joint', 'rear_right_wheel_joint')

        self.tau_stall = float(self.get_parameter('tau_stall').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        v_no_load = float(self.get_parameter('v_no_load').value)
        self.omega_nl = v_no_load / self.wheel_radius
        self.track = float(self.get_parameter('track').value)
        self.v_full = float(self.get_parameter('v_full').value)
        self.yaw_gain = float(self.get_parameter('yaw_gain').value)
        self.min_yaw_duty = float(self.get_parameter('min_yaw_duty').value)
        self.forward_sign = float(self.get_parameter('forward_sign').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.brake_torque = float(self.get_parameter('brake_torque').value)
        self.brake_speed_threshold = float(self.get_parameter('brake_speed_threshold').value)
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
                self.get_logger().error(f'cannot load feedforward {calibration_file}: {exc}; using built-in model')
        self.add_on_set_parameters_callback(self._set_parameters)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.left_pub = self.create_publisher(
            Float64, '/model/nav_car/joint/rear_left_wheel_joint/cmd_force', qos)
        self.right_pub = self.create_publisher(
            Float64, '/model/nav_car/joint/rear_right_wheel_joint/cmd_force', qos)
        self.left_duty_pub = self.create_publisher(Float64, '/duty/left', qos)
        self.right_duty_pub = self.create_publisher(Float64, '/duty/right', qos)
        self.left_brake_pub = self.create_publisher(Bool, '/brake/left', qos)
        self.right_brake_pub = self.create_publisher(Bool, '/brake/right', qos)
        self.status_pub = self.create_publisher(Marker, '/vehicle/control_status', qos)
        self.motor_state_pub = self.create_publisher(String, '/vehicle/motor_state', qos)
        self.stop_state_pub = self.create_publisher(Bool, '/vehicle/stop_latched', qos)
        self.hand_push_pub = self.create_publisher(Twist, '/hand_push', qos)
        self.hand_push_enabled_pub = self.create_publisher(Bool, '/vehicle/hand_push_enabled', qos)
        self.coast_service = self.create_service(SetBool, '/vehicle/coast', self._set_coast)
        self.stop_service = self.create_service(SetBool, '/vehicle/stop', self._set_stop)
        self.stop_latched = False
        self.web_manual = False
        self.status_ticks = 0

        self.create_subscription(Twist, '/pwm', self._on_pwm, qos)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, qos)
        self.create_subscription(Bool, '/web/manual_control', self._on_web_manual, qos)
        self.create_subscription(Twist, '/vehicle/push_cmd', self._on_push_cmd, qos)
        self.create_subscription(JointState, '/joint_states', self._on_joints, qos)
        self.create_subscription(Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)

        self._pwm = None
        self._pwm_ns = None
        self._cmd = Twist()
        self._cmd_ns = None
        self._push_cmd = Twist()
        self._push_ns = None
        self._push_active = False
        self._omega = {self.left_joint: 0.0, self.right_joint: 0.0}
        self._braking = {self.left_joint: True, self.right_joint: True}
        self._omega_ns = None
        self._miss_ticks = 0
        self._imu_wz = 0.0
        self._imu_ns = None
        self._w_int = 0.0

        period = 1.0 / float(self.get_parameter('publish_rate').value)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            'dc motor: 12 V, stall %.2f N.m, no-load %.2f m/s'
            % (self.tau_stall, v_no_load)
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
        return SetParametersResult(successful=True)

    def _on_pwm(self, msg):
        self._pwm = msg
        self._pwm_ns = self.get_clock().now().nanoseconds

    def _on_web_manual(self, msg):
        if self.web_manual != msg.data:
            self.web_manual = msg.data
            self._cmd_ns = None

    def _on_cmd(self, msg):
        if self.web_manual:
            return
        self._cmd = msg
        self._cmd_ns = self.get_clock().now().nanoseconds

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

    def _duties(self):
        if self.stop_latched:
            return 0.0, 0.0
        if self._fresh(self._pwm_ns):
            fwd = self._pwm.linear.x
            yaw = self._pwm.angular.z
            return clamp(fwd - yaw, -1.0, 1.0), clamp(fwd + yaw, -1.0, 1.0)
        if not self._fresh(self._cmd_ns):
            return 0.0, 0.0
        v = self._cmd.linear.x
        w = self._cmd.angular.z
        if self.feedforward is not None:
            v_duty = self.feedforward.duty(v)
        else:
            v_duty = DriveFeedforward.fallback(v)
        w_duty = self._yaw_duty(w)
        return clamp(v_duty - w_duty, -1.0, 1.0), clamp(v_duty + w_duty, -1.0, 1.0)

    def _yaw_duty(self, w_cmd):
        # Gyro closes the yaw-rate loop. 0.40 duty held about 0.6 rad/s.
        measured = self._imu_wz if self._fresh(self._imu_ns) else 0.0
        error = w_cmd - measured
        if abs(w_cmd) < 0.05 and abs(measured) < 0.08:
            self._w_int = 0.0
            return 0.0
        self._w_int = clamp(self._w_int + error * 0.01, -0.35, 0.35)
        if self.angular_feedforward is not None:
            feedforward = self.angular_feedforward.duty(w_cmd)
        else:
            feedforward = 0.67 * w_cmd
        return clamp(feedforward + 0.9 * error + 0.8 * self._w_int, -0.75, 0.75)

    def _torque(self, duty, joint):
        omega_fwd = self.forward_sign * self._omega.get(joint, 0.0)
        wheel_speed = omega_fwd * self.wheel_radius
        reversing = (duty * wheel_speed < 0.0 and
                     abs(wheel_speed) > self.brake_speed_threshold)
        braking = abs(duty) < 1e-3 or reversing
        self._braking[joint] = braking
        if braking:
            if abs(wheel_speed) <= self.brake_speed_threshold:
                return 0.0
            direction = 1.0 if omega_fwd > 0.0 else -1.0
            return -self.forward_sign * self.brake_torque * direction
        tau = self.tau_stall * (duty - omega_fwd / self.omega_nl)
        tau = clamp(tau, -self.tau_stall, self.tau_stall)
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
            return 'BRAKE'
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
        state_msg = String()
        state_msg.data = state
        self.motor_state_pub.publish(state_msg)
        stop_msg = Bool()
        stop_msg.data = self.stop_latched
        self.stop_state_pub.publish(stop_msg)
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
        marker.color.r = 1.0 if state in ('BRAKE', 'MIXED') else 0.35
        marker.color.g = 0.65 if state == 'BRAKE' else (0.35 if state == 'MIXED' else 0.9)
        marker.color.b = 0.8 if state == 'COAST' else 0.35
        marker.color.a = 1.0
        marker.lifetime = rclpy.duration.Duration(seconds=0.3).to_msg()
        marker.text = 'v %+.2f m/s | w %+.2f rad/s | L %+.2f R %+.2f | %s' % (
            self._cmd.linear.x, self._imu_wz, left_duty, right_duty, state)
        self.status_pub.publish(marker)

    def _tick(self):
        if self._omega_ns is None:
            self._miss_ticks += 1
            # Spawn is a few seconds behind this node. One warning only if
            # joint velocity never shows up.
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
