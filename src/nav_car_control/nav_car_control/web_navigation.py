#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String


class WebNavigation(Node):
    def __init__(self):
        super().__init__('web_navigation')
        self.client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.status_pub = self.create_publisher(String, '/web/navigation_status', 10)
        self.active_pub = self.create_publisher(Bool, '/web/navigation_active', 10)
        self.goal_handle = None
        self.pending = False
        self.cancel_pending = False
        self.localization_interrupted = False
        self.manual = False
        self.stop_latched = False
        self.require_known_goal = self.declare_parameter('require_known_goal', False).value
        self.navigation_ready = not self.declare_parameter('require_navigation_ready', False).value
        if not self.navigation_ready:
            ready_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Bool, '/nav_car/navigation_ready', self.on_ready, ready_qos)
        self.grid = None
        if self.require_known_goal:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(Bool, '/web/manual_control', self.on_manual, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial, 10)
        self.create_subscription(Bool, '/vehicle/stop_latched', self.on_stop, 10)
        self.create_subscription(Empty, '/web/cancel_navigation', lambda _: self.cancel_active(), 10)
        self.health = 'waiting'
        self.last_feedback_ns = 0
        self.create_subscription(Path, '/web/waypoints', self.navigate, 10)
        self.create_subscription(PoseStamped, '/web/goal_pose', self.navigate_pose, 10)
        self.create_subscription(String, '/ndt/health', self.health_changed, 10)
        self.create_timer(0.25, self.publish_activity)
        self.publish_status('待命')

    def publish_activity(self):
        self.active_pub.publish(Bool(data=self.pending or self.goal_handle is not None))

    def on_ready(self, message):
        self.navigation_ready = message.data

    def on_map(self, message):
        self.grid = message

    def goal_is_free(self, goal):
        if self.grid is None or goal.header.frame_id != 'map':
            return False
        info = self.grid.info
        x, y = goal.pose.position.x, goal.pose.position.y
        if not math.isfinite(x) or not math.isfinite(y) or info.resolution <= 0:
            return False
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        col = math.floor((c * dx + s * dy) / info.resolution)
        row = math.floor((-s * dx + c * dy) / info.resolution)
        return (0 <= col < info.width and 0 <= row < info.height
                and self.grid.data[row * info.width + col] == 0)

    def cancel_active(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.pending:
            self.cancel_pending = True

    def on_manual(self, message):
        if self.manual == message.data:
            return
        self.manual = message.data
        if self.manual:
            self.cancel_active()
            self.publish_status('手动驾驶，导航控制已让出')

    def on_stop(self, message):
        if message.data and not self.stop_latched:
            self.cancel_active()
        self.stop_latched = message.data

    def on_initial(self, _message):
        if not self.require_known_goal:
            self.health = 'initializing'
            self.cancel_active()

    def health_changed(self, msg):
        if self.health != msg.data and msg.data in ('lost', 'initializing', 'relocalizing'):
            if self.goal_handle is not None or self.pending:
                self.localization_interrupted = True
                self.publish_status('定位中断，正在停车')
            self.cancel_active()
        self.health = msg.data

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))

    def navigate_pose(self, pose):
        if pose.header.frame_id != 'map':
            self.publish_status('目标必须使用地图坐标')
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.send_goal(self.pose_client, goal)

    def navigate(self, path):
        if not path.poses:
            self.publish_status('路径点为空')
            return
        for waypoint in path.poses:
            if not waypoint.header.frame_id:
                waypoint.header.frame_id = path.header.frame_id
            if waypoint.header.frame_id != 'map':
                self.publish_status('路径点必须使用地图坐标')
                return
        goal = NavigateThroughPoses.Goal()
        goal.poses = path.poses
        self.send_goal(self.client, goal)

    def send_goal(self, client, goal):
        if self.manual or self.stop_latched:
            self.publish_status('请先退出手动驾驶并解除急停')
            return
        targets = [goal.pose] if isinstance(goal, NavigateToPose.Goal) else goal.poses
        if self.require_known_goal and any(not self.goal_is_free(point) for point in targets):
            self.publish_status('目标必须位于已建地图的空闲格')
            return
        if self.health != 'healthy':
            self.publish_status('定位尚未就绪，未执行导航')
            return
        if self.goal_handle is not None or self.pending:
            self.publish_status('已有导航任务，请先取消')
            return
        if not self.navigation_ready or not client.server_is_ready():
            self.publish_status('Nav2 尚未激活，请稍后再试')
            return
        self.pending = True
        self.cancel_pending = False
        self.localization_interrupted = False
        self.last_feedback_ns = 0
        self.publish_status('正在提交导航目标')
        future = client.send_goal_async(goal, feedback_callback=self.feedback)
        future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.pending = False
        try:
            self.goal_handle = future.result()
        except Exception as exc:
            self.publish_status('提交目标失败: %s' % exc)
            return
        if not self.goal_handle.accepted:
            self.goal_handle = None
            self.publish_status('导航目标被拒绝')
            return
        if self.cancel_pending:
            self.goal_handle.cancel_goal_async()
        else:
            self.publish_status('导航中')
        result = self.goal_handle.get_result_async()
        result.add_done_callback(self.finished)

    def feedback(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_feedback_ns < 1_000_000_000:
            return
        self.last_feedback_ns = now_ns
        self.publish_status('导航中，剩余 %.2f m' % msg.feedback.distance_remaining)

    def finished(self, future):
        self.goal_handle = None
        try:
            result = future.result()
            labels = {4: '已到达目标', 5: '导航已取消', 6: '导航失败'}
            text = ('定位中断，已停车' if result.status == 5 and self.localization_interrupted
                    else labels.get(result.status, '导航结束，状态 %d' % result.status))
            if result.status != 4 and result.result.error_msg:
                text += ': ' + result.result.error_msg
            self.publish_status(text)
        except Exception as exc:
            self.publish_status('导航失败: %s' % exc)


def main():
    rclpy.init()
    node = WebNavigation()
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
