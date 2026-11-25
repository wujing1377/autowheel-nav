#!/usr/bin/env python3
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud, read_points
from tf2_ros import Buffer, TransformException, TransformListener


class LidarSelfFilter(Node):
    def __init__(self):
        super().__init__('lidar_self_filter')
        config = Path(__file__).resolve().parents[1] / 'src/nav_car_bringup/config/real_sensors.yaml'
        config_data = yaml.safe_load(config.read_text())
        bounds = config_data['lidar_self_crop']
        self.min_ranges = {key: float(val) for key, val in config_data.get('sensor_min_range', {}).items()}
        self.minimum = np.array(bounds['min_xyz'], dtype=float)
        self.maximum = np.array(bounds['max_xyz'], dtype=float)
        if (self.minimum.shape != (3,) or self.maximum.shape != (3,)
                or not np.isfinite([self.minimum, self.maximum]).all()
                or np.any(self.minimum >= self.maximum)):
            raise ValueError('lidar_self_crop requires finite, increasing XYZ bounds')
        if any(not np.isfinite(val) or val < 0.0 for val in self.min_ranges.values()):
            raise ValueError('sensor_min_range must be non-negative and finite')

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.subscriptions_list = []
        for topic, sensor_key, kind, filter_message in (
                ('/lidar_16/points', 'lidar_16', PointCloud2, self.filter_cloud),
                ('/scan_left', 'scan_left', LaserScan, self.filter_scan),
                ('/scan_right', 'scan_right', LaserScan, self.filter_scan)):
            publisher = self.create_publisher(kind, topic + '/self_filtered', qos_profile_sensor_data)
            self.subscriptions_list.append(self.create_subscription(
                kind, topic,
                lambda msg, fn=filter_message, pub=publisher, key=sensor_key: self.forward(msg, fn, pub, key),
                qos_profile_sensor_data))

    def inside(self, points, frame):
        transform = self.tf.lookup_transform('base_link', frame, Time()).transform
        x, y, z, w = (transform.rotation.x, transform.rotation.y,
                      transform.rotation.z, transform.rotation.w)
        rotation = np.array([
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
        ])
        translation = transform.translation
        body = points @ rotation.T + [translation.x, translation.y, translation.z]
        return ((body >= self.minimum) & (body <= self.maximum)).all(axis=1)

    def filter_cloud(self, msg, sensor_key='lidar_16'):
        raw = read_points(msg)
        xyz = np.column_stack([raw[axis] for axis in ('x', 'y', 'z')])
        min_range = self.min_ranges.get(sensor_key, 0.0)
        too_close = np.sum(xyz * xyz, axis=1) <= min_range * min_range if min_range > 0.0 else False
        keep = (~too_close) & (~self.inside(xyz, msg.header.frame_id))
        return create_cloud(msg.header, msg.fields, raw[keep], point_step=msg.point_step)

    def filter_scan(self, msg, sensor_key='scan_left'):
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid = np.flatnonzero(np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max))
        angles = msg.angle_min + valid * msg.angle_increment
        distances = ranges[valid]
        min_range = self.min_ranges.get(sensor_key, 0.0)
        too_close = (distances <= min_range) if min_range > 0.0 else False
        points = np.column_stack((distances * np.cos(angles), distances * np.sin(angles), np.zeros(len(valid))))
        ranges[valid[too_close | self.inside(points, msg.header.frame_id)]] = np.nan
        msg.ranges = ranges.tolist()
        return msg

    def forward(self, msg, filter_message, publisher, sensor_key):
        try:
            publisher.publish(filter_message(msg, sensor_key))
        except TransformException as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = LidarSelfFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
