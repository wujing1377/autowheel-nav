#!/usr/bin/env python3
import argparse
import json
import math
import time
from collections import Counter

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, NavSatFix, NavSatStatus, PointCloud2
from std_msgs.msg import String


class RealSensorsNode(Node):
    def __init__(self, simulation=False):
        super().__init__('real_sensors_node')
        self.simulation = simulation
        self.counts = Counter()
        self.errors = Counter()
        self.last = {}
        self.previous_counts = Counter()
        self.previous_time = self._now_s()
        self.scan_topics = {'n10': '/scan_left', 'n10_right': '/scan_right'}
        self.pub_status = self.create_publisher(String, '/sensors/status', 10)
        if simulation:
            self.subscriptions_list = [
                self.create_subscription(PointCloud2, '/lidar_16/points', lambda _msg: self.record('c16'), qos_profile_sensor_data),
                self.create_subscription(LaserScan, '/scan_left', lambda _msg: self.record('n10'), qos_profile_sensor_data),
                self.create_subscription(LaserScan, '/scan_right', lambda _msg: self.record('n10_right'), qos_profile_sensor_data),
                self.create_subscription(Imu, '/imu/data', lambda _msg: self.record('imu'), qos_profile_sensor_data),
                self.create_subscription(NavSatFix, '/gnss/fix', lambda _msg: self.record('gnss'), qos_profile_sensor_data),
            ]
        else:
            self.scan_publishers = {'n10': self.create_publisher(LaserScan, '/scan_left', qos_profile_sensor_data)}
            self.pub_imu = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
            self.pub_gnss = self.create_publisher(NavSatFix, '/gnss/fix', qos_profile_sensor_data)
            self.subscriptions_list = [
                self.create_subscription(PointCloud2, '/lidar_16/points',
                                         lambda msg: self.record('c16'), qos_profile_sensor_data),
                *[self.create_subscription(LaserScan, topic + '/vendor',
                                           lambda msg, key=key: self.forward_n10(key, msg), qos_profile_sensor_data)
                  for key, topic in self.scan_topics.items()],
                self.create_subscription(Imu, '/imu/data/vendor', self.forward_imu, qos_profile_sensor_data),
                self.create_subscription(NavSatFix, '/gnss/fix/vendor', self.forward_gnss, qos_profile_sensor_data),
            ]
        self.create_timer(1.0, self.publish_status)
        mode_name = 'Simulation sensor status monitor' if simulation else 'Official C16/N10/H30/G60; ROS message adaptation and sensor status only'
        self.get_logger().info(mode_name)

    def forward_n10(self, key, msg):
        intervals = len(msg.ranges) - 1
        if intervals <= 0 or msg.angle_max <= msg.angle_min:
            self.record(key, error=True)
            self.get_logger().error('Invalid official N10 scan metadata', throttle_duration_sec=5)
            return
        msg.angle_increment = (msg.angle_max - msg.angle_min) / intervals
        msg.time_increment = 0.0
        if key not in self.scan_publishers:
            self.scan_publishers[key] = self.create_publisher(LaserScan, self.scan_topics[key], qos_profile_sensor_data)
        self.scan_publishers[key].publish(msg)
        self.record(key)

    def forward_imu(self, msg):
        q = msg.orientation
        values = [q.w, q.x, q.y, q.z, msg.angular_velocity.x, msg.angular_velocity.y,
                  msg.angular_velocity.z, msg.linear_acceleration.x,
                  msg.linear_acceleration.y, msg.linear_acceleration.z]
        norm = math.sqrt(sum(value * value for value in values[:4]))
        if (not all(math.isfinite(value) for value in values) or not 0.9 < norm < 1.1
                or msg.orientation_covariance[0] < 0):
            self.record('imu', error=True)
            self.get_logger().warning('Invalid official H30 IMU message', throttle_duration_sec=5)
            return
        q.w, q.x, q.y, q.z = [value / norm for value in values[:4]]
        self.pub_imu.publish(msg)
        self.record('imu')

    def forward_gnss(self, msg):
        valid_position = (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)
                          and -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180)
        if msg.status.status >= NavSatStatus.STATUS_FIX and not valid_position:
            self.record('gnss', error=True)
            msg.status.status = NavSatStatus.STATUS_NO_FIX
        if msg.status.status < NavSatStatus.STATUS_FIX:
            msg.latitude = msg.longitude = msg.altitude = float('nan')
            msg.position_covariance = [0.0] * 9
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        elif (not all(math.isfinite(value) for value in msg.position_covariance)
              or any(msg.position_covariance[index] < 0 for index in (0, 4, 8))):
            msg.position_covariance = [0.0] * 9
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub_gnss.publish(msg)
        self.record('gnss')

    def _now_s(self):
        ns = self.get_clock().now().nanoseconds
        return ns * 1e-9 if ns > 0 else time.monotonic()

    def record(self, name, error=False):
        if error:
            self.errors[name] += 1
        else:
            self.counts[name] += 1
            self.last[name] = self._now_s()

    def publish_status(self):
        now = self._now_s()
        dt = now - self.previous_time
        drivers = {'c16': 'Lslidar official', 'n10': 'Lslidar official',
                   'imu': 'Yesense official', 'gnss': 'Wheeltec NMEA official'}
        if self.counts['n10_right'] or self.errors['n10_right']:
            drivers['n10_right'] = 'Lslidar official'
        data = {name: {'count': self.counts[name], 'errors': None,
                       'adapter_errors': self.errors[name], 'driver': driver,
                       'hz': ((self.counts[name] - self.previous_counts[name]) / dt) if dt > 0 else 0.0,
                       'age_s': max(0.0, now - self.last[name]) if name in self.last else None}
                for name, driver in drivers.items()}
        self.previous_counts = self.counts.copy()
        self.previous_time = now
        self.pub_status.publish(String(data=json.dumps(data)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim', action='store_true')
    args, remaining = parser.parse_known_args()
    rclpy.init(args=remaining)
    node = RealSensorsNode(simulation=args.sim)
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
