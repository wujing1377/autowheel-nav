#!/usr/bin/env python3
import time

import rclpy
from action_msgs.srv import CancelGoal


def main():
    rclpy.init()
    node = rclpy.create_node('nav2_shutdown')
    clients = [
        node.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
        node.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal'),
        node.create_client(CancelGoal, '/follow_path/_action/cancel_goal'),
    ]
    futures = []
    for client in clients:
        if client.wait_for_service(timeout_sec=0.2):
            request = CancelGoal.Request()
            request.goal_info.goal_id.uuid = [0] * 16
            request.goal_info.stamp = node.get_clock().now().to_msg()
            futures.append(client.call_async(request))
    deadline = time.monotonic() + 1.0
    while any(not future.done() for future in futures) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
