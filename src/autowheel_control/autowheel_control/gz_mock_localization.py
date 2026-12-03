#!/usr/bin/env python3
"""Gazebo ground-truth mock localization node.

Replaces the NDT + Core EKF + open-loop odometry localization chain in simulation
by sampling Gazebo's ground-truth odometry at `rate_hz` (default 10 Hz) and
transforming from Gazebo world coordinates into the map frame rooted at
(origin_x, origin_y, origin_z, origin_yaw).
"""

import math

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def _wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _rotate_quat_z_inv(qx, qy, qz, qw, yaw_origin):
    # q_origin_inv = (0, 0, -sin(y/2), cos(y/2)), return q_origin_inv * q
    cz = math.cos(-yaw_origin * 0.5)
    sz = math.sin(-yaw_origin * 0.5)
    rx = cz * qx - sz * qy
    ry = cz * qy + sz * qx
    rz = cz * qz + sz * qw
    rw = cz * qw - sz * qz
    return rx, ry, rz, rw


class GzMockLocalization(Node):
    def __init__(self):
        super().__init__('gz_mock_localization')
        self.declare_parameter('odom_topic', '/sim/ground_truth_odom')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('tf_rate_hz', 50.0)
        self.declare_parameter('planar_tf', True)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('origin_x', 0.0)
        self.declare_parameter('origin_y', 0.0)
        self.declare_parameter('origin_z', 0.0)
        self.declare_parameter('origin_yaw', 0.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.rate_hz = max(1.0, float(self.get_parameter('rate_hz').value))
        self.tf_rate_hz = max(self.rate_hz, float(self.get_parameter('tf_rate_hz').value))
        self.planar_tf = bool(self.get_parameter('planar_tf').value)
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.origin_z = float(self.get_parameter('origin_z').value)
        self.origin_yaw = float(self.get_parameter('origin_yaw').value)

        self.latest_sample = None
        self.held_sample = None

        self.broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.ekf_odom_pub = self.create_publisher(Odometry, '/ekf/odom', 10)
        self.ekf_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/ekf/pose_with_covariance', 10)
        self.ndt_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/ndt/pose_with_covariance', 10)
        self.ndt_pose_stamped_pub = self.create_publisher(PoseStamped, '/ndt/pose', 10)
        self.health_pub = self.create_publisher(String, '/ndt/health', 10)

        self.create_subscription(
            Odometry, self.odom_topic, self._on_odom, qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate_hz, self._on_loc_tick)
        self.create_timer(1.0 / self.tf_rate_hz, self._on_tf_tick)
        self.get_logger().info(
            f'gz_mock_localization active: loc_rate={self.rate_hz:.1f} Hz tf_rate={self.tf_rate_hz:.1f} Hz '
            f'origin=({self.origin_x:.2f}, {self.origin_y:.2f}, {self.origin_yaw:.3f})'
        )

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm < 0.5 or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        dx = p.x - self.origin_x
        dy = p.y - self.origin_y
        dz = p.z - self.origin_z
        c = math.cos(self.origin_yaw)
        s = math.sin(self.origin_yaw)
        mx = c * dx + s * dy
        my = -s * dx + c * dy
        mz = dz
        mqx, mqy, mqz, mqw = _rotate_quat_z_inv(qx, qy, qz, qw, self.origin_yaw)
        myaw = _wrap_angle(_yaw_from_quat(qx, qy, qz, qw) - self.origin_yaw)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        wz = msg.twist.twist.angular.z
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            vx = vy = wz = 0.0
        self.latest_sample = (mx, my, mz, mqx, mqy, mqz, mqw, myaw, vx, vy, wz)

    def _on_loc_tick(self):
        now = self.get_clock().now()
        if now.nanoseconds <= 0 or self.latest_sample is None:
            self.health_pub.publish(String(data='waiting'))
            return
        self.held_sample = self.latest_sample
        stamp = now.to_msg()
        x, y, z, qx, qy, qz, qw, _, vx, vy, wz = self.held_sample

        ekf_odom = Odometry()
        ekf_odom.header.stamp = stamp
        ekf_odom.header.frame_id = self.map_frame
        ekf_odom.child_frame_id = self.base_frame
        ekf_odom.pose.pose.position.x = x
        ekf_odom.pose.pose.position.y = y
        ekf_odom.pose.pose.position.z = z
        ekf_odom.pose.pose.orientation.x = qx
        ekf_odom.pose.pose.orientation.y = qy
        ekf_odom.pose.pose.orientation.z = qz
        ekf_odom.pose.pose.orientation.w = qw
        ekf_odom.twist.twist.linear.x = vx
        ekf_odom.twist.twist.linear.y = vy
        ekf_odom.twist.twist.angular.z = wz
        ekf_odom.pose.covariance[0] = 1e-4
        ekf_odom.pose.covariance[7] = 1e-4
        ekf_odom.pose.covariance[35] = 1e-4
        ekf_odom.twist.covariance[0] = 1e-4
        ekf_odom.twist.covariance[35] = 1e-4
        self.ekf_odom_pub.publish(ekf_odom)

        pose_cov = PoseWithCovarianceStamped()
        pose_cov.header.stamp = stamp
        pose_cov.header.frame_id = self.map_frame
        pose_cov.pose = ekf_odom.pose
        self.ekf_pose_pub.publish(pose_cov)
        self.ndt_pose_pub.publish(pose_cov)

        pose_stamped = PoseStamped()
        pose_stamped.header = pose_cov.header
        pose_stamped.pose = ekf_odom.pose.pose
        self.ndt_pose_stamped_pub.publish(pose_stamped)

        self.health_pub.publish(String(data='healthy'))

    def _on_tf_tick(self):
        now = self.get_clock().now()
        if now.nanoseconds <= 0 or self.held_sample is None:
            return
        stamp = now.to_msg()
        x, y, z, qx, qy, qz, qw, yaw, vx, vy, wz = self.held_sample

        tf_map_odom = TransformStamped()
        tf_map_odom.header.stamp = stamp
        tf_map_odom.header.frame_id = self.map_frame
        tf_map_odom.child_frame_id = self.odom_frame
        tf_map_odom.transform.rotation.w = 1.0

        tf_odom_base = TransformStamped()
        tf_odom_base.header.stamp = stamp
        tf_odom_base.header.frame_id = self.odom_frame
        tf_odom_base.child_frame_id = self.base_frame
        tf_odom_base.transform.translation.x = x
        tf_odom_base.transform.translation.y = y
        if self.planar_tf:
            tf_odom_base.transform.translation.z = 0.0
            tf_odom_base.transform.rotation.z = math.sin(yaw * 0.5)
            tf_odom_base.transform.rotation.w = math.cos(yaw * 0.5)
        else:
            tf_odom_base.transform.translation.z = z
            tf_odom_base.transform.rotation.x = qx
            tf_odom_base.transform.rotation.y = qy
            tf_odom_base.transform.rotation.z = qz
            tf_odom_base.transform.rotation.w = qw
        self.broadcaster.sendTransform([tf_map_odom, tf_odom_base])

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0 if self.planar_tf else z
        if self.planar_tf:
            odom.pose.pose.orientation.z = math.sin(yaw * 0.5)
            odom.pose.pose.orientation.w = math.cos(yaw * 0.5)
        else:
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0] = 1e-4
        odom.pose.covariance[7] = 1e-4
        odom.pose.covariance[35] = 1e-4
        odom.twist.covariance[0] = 1e-4
        odom.twist.covariance[35] = 1e-4
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = GzMockLocalization()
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
