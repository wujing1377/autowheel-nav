import math

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String

from autowheel_control.drive_feedforward import DriveFeedforward


class OpenLoopOdometry(Node):
    def __init__(self):
        super().__init__('open_loop_odometry')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('speed_stddev', 0.20)
        self.declare_parameter('response_time', 0.20)
        self.declare_parameter('command_timeout', 0.15)
        self.declare_parameter('publish_rate', 50.0)
        self.curves = []
        for side in ('left', 'right'):
            model = DriveFeedforward(self.get_parameter('calibration_file').value, side=side)
            if any(not group for group in model.groups.values()):
                raise ValueError(side + ' open-loop wheel requires forward and reverse curves')
            curves = {}
            for sign, group in model.groups.items():
                points = sorted((duty, speed) for speed, duty in group)
                if any(speed_b < speed_a for (_, speed_a), (_, speed_b) in zip(points, points[1:])):
                    raise ValueError(side + ' open-loop wheel curve must be monotonic')
                if len({duty for duty, _ in points}) != len(points):
                    raise ValueError(side + ' open-loop wheel curve has duplicate duties')
                curves[sign] = [(0.0, 0.0), *points]
            self.curves.append(curves)
        self.duties = [0.0, 0.0]
        self.brakes = [True, True]
        self.stamps = [None, None]
        self.state = None
        self.state_stamp = None
        self.velocities = [0.0, 0.0]
        self.last_time = None
        for index, side in enumerate(('left', 'right')):
            self.create_subscription(Float64, '/duty/' + side,
                                     lambda msg, i=index: self.on_duty(i, msg), 10)
            self.create_subscription(Bool, '/brake/' + side,
                                     lambda msg, i=index: self.on_brake(i, msg), 10)
        self.create_subscription(String, '/vehicle/motor_state', self.on_state, 10)
        self.publisher = self.create_publisher(TwistWithCovarianceStamped, '/open_loop/twist', 10)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.tick)

    def on_duty(self, index, msg):
        if math.isfinite(msg.data) and abs(msg.data) <= 1.0:
            self.duties[index] = msg.data
            self.stamps[index] = self.get_clock().now().nanoseconds / 1e9

    def on_brake(self, index, msg):
        self.brakes[index] = msg.data

    def on_state(self, msg):
        self.state = msg.data
        self.state_stamp = self.get_clock().now().nanoseconds / 1e9

    def speed(self, duty, index=0):
        if abs(duty) < 1e-3:
            return 0.0
        sign = 1 if duty > 0 else -1
        target = abs(duty)
        points = self.curves[index][sign]
        for (duty_a, speed_a), (duty_b, speed_b) in zip(points, points[1:]):
            if target <= duty_b:
                ratio = (target - duty_a) / max(duty_b - duty_a, 1e-6)
                return sign * (speed_a + ratio * (speed_b - speed_a))
        return sign * points[-1][1]

    def tick(self):
        now = self.get_clock().now()
        current = now.nanoseconds / 1e9
        dt = 0.0 if self.last_time is None else current - self.last_time
        self.last_time = current
        timeout = self.get_parameter('command_timeout').value
        fresh = all(stamp is not None and 0.0 <= current - stamp < timeout for stamp in self.stamps)
        fresh = fresh and self.state_stamp is not None and 0.0 <= current - self.state_stamp < 0.30
        if not fresh or self.state == 'COAST' or dt < 0.0:
            self.velocities = [0.0, 0.0]
            return
        response = self.get_parameter('response_time').value
        alpha = 1.0 if response <= 0 else 1.0 - math.exp(-min(dt, 0.1) / response)
        for index in range(2):
            target = 0.0 if self.brakes[index] else self.speed(self.duties[index], index)
            self.velocities[index] += alpha * (target - self.velocities[index])
        msg = TwistWithCovarianceStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.twist.linear.x = sum(self.velocities) / 2.0
        msg.twist.covariance[0] = self.get_parameter('speed_stddev').value ** 2
        for index in (7, 14, 21, 28, 35):
            msg.twist.covariance[index] = 1e6
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = OpenLoopOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
