#!/usr/bin/env python3
import json
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, NavSatFix, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


class SensorViewNode(Node):
    def __init__(self):
        super().__init__('sensor_view_node')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.latest = {}
        self.received = {}
        self.cloud = None
        self.cloud_points = []
        self.view_pub = self.create_publisher(String, '/sensors/view', 2)
        self.marker_pub = self.create_publisher(MarkerArray, '/sensors/markers', 2)
        self.subscriptions_list = []
        for name, msg_type, topic in [('c16', PointCloud2, '/lidar_16/points'),
                                       ('n10', LaserScan, '/scan_left'),
                                       ('n10_right', LaserScan, '/scan_right'),
                                       ('imu', Imu, '/imu/data'),
                                       ('gnss', NavSatFix, '/gnss/fix')]:
            self.subscriptions_list.append(self.create_subscription(
                msg_type, topic, lambda msg, key=name: self.receive(key, msg), qos_profile_sensor_data))
        self.status = {}
        self.subscriptions_list.append(self.create_subscription(
            String, '/sensors/status', self.receive_status, 10))
        self.create_timer(0.25, self.publish)

    def receive(self, name, msg):
        self.latest[name] = msg
        self.received[name] = time.monotonic()

    def receive_status(self, msg):
        self.status = json.loads(msg.data)

    def transform(self, points, frame):
        tf = self.tf.lookup_transform('base_link', frame, rclpy.time.Time()).transform
        q = tf.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rotation = np.array([
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])
        return points @ rotation.T + [tf.translation.x, tf.translation.y, tf.translation.z]

    def make_marker(self, ident, kind, position):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'real_sensors'
        marker.id = ident
        marker.type = kind
        marker.pose.orientation.w = 1.0
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
        marker.lifetime = Duration(sec=1)
        marker.color.a = 1.0
        return marker

    def publish(self):
        now = time.monotonic()
        errors = []
        cloud = self.latest.get('c16')
        if cloud is not None and cloud is not self.cloud:
            try:
                dtype = np.dtype({'names': ['x', 'y', 'z'],
                                  'formats': ['<f4'] * 3,
                                  'offsets': [next(f.offset for f in cloud.fields if f.name == name)
                                              for name in ['x', 'y', 'z']],
                                  'itemsize': cloud.point_step})
                raw = np.frombuffer(cloud.data, dtype=dtype)
                raw = raw[::max(1, math.ceil(len(raw) / 6000))]
                points = np.column_stack([raw[name] for name in ['x', 'y', 'z']])
                points = points[np.isfinite(points).all(axis=1)]
                self.cloud_points = np.round(self.transform(points, cloud.header.frame_id), 3).tolist()
                self.cloud = cloud
            except (TransformException, ValueError, StopIteration) as error:
                self.cloud_points = []
                errors.append(str(error))
        scans = {}
        for key in ('n10', 'n10_right'):
            scans[key] = []
            scan = self.latest.get(key)
            if scan is None or now - self.received.get(key, 0) >= 2:
                continue
            try:
                ranges = np.asarray(scan.ranges)
                angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
                valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
                points = np.column_stack([ranges[valid] * np.cos(angles[valid]),
                                          ranges[valid] * np.sin(angles[valid]), np.zeros(valid.sum())])
                scans[key] = np.round(self.transform(points, scan.header.frame_id), 3).tolist()
            except TransformException as error:
                errors.append(str(error))
        data = {'frame': 'base_link', 'extrinsics': 'placeholder', 'timestamp': time.time(),
                'c16': self.cloud_points if now - self.received.get('c16', 0) < 2 else [],
                **scans, 'status': self.status, 'tf_errors': errors, 'imu': None, 'gnss': None}
        markers = []
        imu = self.latest.get('imu')
        if imu is not None and now - self.received['imu'] < 2:
            q = imu.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            roll = math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w*q.y - q.z*q.x))))
            data['imu'] = {'rpy_deg': [math.degrees(v) for v in [roll, pitch, yaw]],
                           'gyro': [imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z],
                           'acceleration': [imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z]}
            arrow = self.make_marker(0, Marker.ARROW, [0.0, 0.0, 0.8])
            arrow.pose.orientation = q
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.8, 0.07, 0.12
            arrow.color.r, arrow.color.g, arrow.color.b = 0.35, 0.85, 0.75
            markers.append(arrow)
        gnss = self.latest.get('gnss')
        gnss_text = 'G60: waiting for data'
        if gnss is not None:
            fresh = now - self.received['gnss'] < 3
            fixed = gnss.status.status >= 0 and math.isfinite(gnss.latitude) and math.isfinite(gnss.longitude)
            data['gnss'] = {'fixed': fixed, 'fresh': fresh, 'status': gnss.status.status,
                            'latitude': gnss.latitude if math.isfinite(gnss.latitude) else None,
                            'longitude': gnss.longitude if math.isfinite(gnss.longitude) else None,
                            'altitude': gnss.altitude if math.isfinite(gnss.altitude) else None}
            gnss_text = (f'G60: {gnss.latitude:.7f}, {gnss.longitude:.7f}' if fixed else 'G60: NO FIX')
            if not fresh:
                gnss_text = 'G60: STALE DATA'
        text = self.make_marker(1, Marker.TEXT_VIEW_FACING, [0.0, 0.0, 1.5])
        text.scale.z = 0.09
        text.color.r, text.color.g, text.color.b = 1.0, 0.75, 0.3
        text.text = gnss_text + '\nTF: placeholder\nIMU: raw attitude'
        markers.append(text)
        self.view_pub.publish(String(data=json.dumps(data, allow_nan=False, separators=(',', ':'))))
        self.marker_pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = SensorViewNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
