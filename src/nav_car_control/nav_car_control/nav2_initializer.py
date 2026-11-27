import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class Nav2Initializer(Node):
    def __init__(self):
        super().__init__('nav2_initializer')
        self.client = self.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pending = False
        self.activated = False
        self.cancelled = False
        self.health = 'waiting'
        self.last_health = 0.0
        self.has_map = False
        self.next_start_attempt = 0.0
        self.ready = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_subscription = self.create_subscription(OccupancyGrid, '/map', self.map_changed, map_qos)
        self.ready_pub = self.create_publisher(Bool, '/nav_car/navigation_ready', map_qos)
        self.pwm = self.create_publisher(Twist, '/pwm', 10)
        self.cancel_clients = [
            self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
            self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal'),
        ]
        self.health_subscription = self.create_subscription(
            String, '/ndt/health', self.health_changed, 10)
        self.timer = self.create_timer(0.2, self.check_navigation, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish_ready(False)

    def map_changed(self, msg):
        self.has_map = bool(msg.info.width and msg.info.height and msg.info.resolution > 0)

    def health_changed(self, msg):
        self.health = msg.data
        self.last_health = time.monotonic()
        if self.health in ('lost', 'initializing', 'relocalizing'):
            self.cancel_navigation()

    def publish_ready(self, ready):
        if ready != self.ready:
            self.ready = ready
            self.ready_pub.publish(Bool(data=ready))

    def cancel_navigation(self):
        self.publish_ready(False)
        self.pwm.publish(Twist())
        if not self.activated or self.cancelled:
            return
        self.cancelled = True
        self.get_logger().warning('localization unavailable; cancelling active navigation goals')
        for client in self.cancel_clients:
            if client.service_is_ready():
                request = CancelGoal.Request()
                request.goal_info.goal_id.uuid = [0] * 16
                request.goal_info.stamp = self.get_clock().now().to_msg()
                client.call_async(request)

    def check_navigation(self):
        heartbeat = time.monotonic() - self.last_health < 2.5
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            pose_fresh = tf.header.stamp.sec + tf.header.stamp.nanosec > 0 and -0.10 <= age < 0.85
        except TransformException:
            pose_fresh = False
        ready = heartbeat and self.health == 'healthy' and self.has_map and pose_fresh
        self.publish_ready(ready and self.activated)
        if self.activated:
            if not heartbeat or not pose_fresh or self.health in ('lost', 'initializing', 'relocalizing'):
                self.cancel_navigation()
            elif ready:
                self.cancelled = False
            return
        if not ready or self.pending or time.monotonic() < self.next_start_attempt:
            return
        if not self.client.service_is_ready():
            return
        self.pending = True
        self.next_start_attempt = time.monotonic() + 3.0
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        future = self.client.call_async(request)
        future.add_done_callback(self.started)
        self.get_logger().info('healthy initial pose received; activating Nav2')

    def started(self, future):
        self.pending = False
        try:
            self.activated = future.result().success
            if self.activated:
                self.get_logger().info('Nav2 is active')
            else:
                self.get_logger().error('Nav2 activation failed')
        except Exception as exc:
            self.get_logger().error(f'Nav2 activation failed: {exc}')


def main():
    rclpy.init()
    node = Nav2Initializer()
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
