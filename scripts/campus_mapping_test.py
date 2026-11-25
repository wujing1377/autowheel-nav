#!/usr/bin/env python3
import json
import math
import os
import sys
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from simulation_reference import SimulationReference, stamp_seconds, wrap, yaw_of


SPEED = 4.0
YAW_RATE = 0.25
ROUTE = [
    (24.0, 6.0), (24.0, 3.0), (3.0, 3.0), (3.0, 37.0),
    (45.0, 37.0), (45.0, 3.0), (24.0, 3.0), (24.0, 14.0),
    (19.0, 14.0), (19.0, 26.0), (29.0, 26.0), (29.0, 14.0),
    (24.0, 14.0), (24.0, 6.0),
]


class MappingDriver(Node):
    def __init__(self):
        super().__init__('campus_mapping_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/fk_cmd', 10)
        self.pure_lidar = len(sys.argv) > 2 and sys.argv[2] == '--pure-lidar'
        self.reference = SimulationReference()
        self.pending = deque()
        self.pending_odom = deque()
        self.origin = None
        self.samples = []
        self.odom_samples = []
        self.misses = 0
        self.latest_pose = None
        self.last_pose_stamp = -1.0
        self.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance', self.on_pose, 10)
        if not self.pure_lidar:
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_pose(self, message):
        stamp = stamp_seconds(message.header.stamp)
        if stamp <= self.last_pose_stamp:
            return
        self.last_pose_stamp = stamp
        pose = message.pose.pose
        self.pending.append((stamp, pose.position.x, pose.position.y, yaw_of(pose.orientation)))

    def on_odom(self, message):
        self.pending_odom.append((stamp_seconds(message.header.stamp),
                                  message.pose.pose.position.x, message.pose.pose.position.y,
                                  yaw_of(message.pose.pose.orientation), message.twist.twist.angular.z))

    def map_pose(self, reference):
        _, x0, y0, yaw0 = self.origin
        dx, dy = reference[1] - x0, reference[2] - y0
        c, s = math.cos(yaw0), math.sin(yaw0)
        return (c * dx + s * dy, -s * dx + c * dy, wrap(reference[3] - yaw0))

    def score(self):
        if self.origin is None:
            return
        latest = self.reference.latest()
        if latest is None:
            return
        streams = [(self.pending, self.samples, 'ndt')]
        if not self.pure_lidar:
            streams.append((self.pending_odom, self.odom_samples, 'odom'))
        for pending, output, kind in streams:
            while pending and pending[0][0] < latest[0]:
                pose = pending.popleft()
                truth = self.reference.at(pose[0])
                if truth is None:
                    self.misses += 1
                    continue
                expected = self.map_pose(truth)
                entry = {'time': pose[0], 'pose': pose[1:4], 'expected_pose': expected,
                         'xy_error_m': math.hypot(pose[1] - expected[0], pose[2] - expected[1]),
                         'yaw_error_rad': wrap(pose[3] - expected[2])}
                if kind == 'odom':
                    entry['angular_velocity'] = pose[4]
                else:
                    self.latest_pose = entry
                output.append(entry)

    def hold(self, linear, angular, seconds):
        message = Twist()
        message.linear.x = float(linear)
        message.angular.z = float(angular)
        end = self.get_clock().now().nanoseconds * 1e-9 + seconds
        next_publish = 0.0
        deadline = time.monotonic() + seconds * 5.0 + 10.0
        while rclpy.ok() and self.get_clock().now().nanoseconds * 1e-9 < end:
            if time.monotonic() > deadline:
                raise RuntimeError('simulation clock stopped')
            now = self.get_clock().now().nanoseconds * 1e-9
            if now >= next_publish:
                self.pub.publish(message)
                next_publish = now + 0.02
            self.score()
            rclpy.spin_once(self, timeout_sec=0.01)

    def run(self):
        deadline = time.monotonic() + 20.0
        while self.reference.latest() is None or not self.pending:
            if time.monotonic() > deadline:
                raise RuntimeError('actual simulation pose or NDT pose did not start')
            rclpy.spin_once(self, timeout_sec=0.05)
        self.origin = self.reference.latest()
        if self.pure_lidar and self.count_publishers('/odom') != 0:
            raise RuntimeError('pure-lidar test requires zero /odom publishers')
        self.hold(0.0, 0.0, 1.0)
        segments = []
        length = 0.0
        for index, (tx, ty) in enumerate(ROUTE[1:], start=1):
            truth = self.reference.latest()
            target_yaw = math.atan2(ty - truth[2], tx - truth[1])
            delta = wrap(target_yaw - truth[3])
            if abs(delta) > 0.002:
                self.hold(0.0, math.copysign(YAW_RATE, delta), abs(delta) / YAW_RATE)
            truth = self.reference.latest()
            delta = wrap(target_yaw - truth[3])
            if abs(delta) > 0.002:
                self.hold(0.0, math.copysign(YAW_RATE, delta), abs(delta) / YAW_RATE)
            distance = math.hypot(tx - truth[1], ty - truth[2])
            self.hold(SPEED, 0.0, distance / SPEED)
            length += distance
            self.hold(0.0, 0.0, 0.5)
            if self.latest_pose is None:
                raise RuntimeError('no time-aligned NDT measurements')
            entry = dict(self.latest_pose, index=index)
            segments.append(entry)
            print('route %d/%d, ndt %s, reference %s, error %.2f m' %
                  (index, len(ROUTE) - 1, entry['pose'], entry['expected_pose'], entry['xy_error_m']), flush=True)
        self.hold(0.0, 0.0, 1.0)
        count = len(self.samples)
        rms = math.sqrt(sum(sample['xy_error_m'] ** 2 for sample in self.samples) / count) if count else None
        max_xy = max((sample['xy_error_m'] for sample in self.samples), default=None)
        max_yaw = max((abs(sample['yaw_error_rad']) for sample in self.samples), default=None)
        result = {'route_points': len(ROUTE), 'route_length_m': length, 'speed_mps': SPEED,
                  'reference': 'Gazebo actual pose, interpolated at measurement stamp; evaluation only',
                  'odom_source': ('disabled: no /odom or odom TF input, no IMU prediction'
                                  if self.pure_lidar else
                                  'local EKF from Gazebo IMU, no injected pose or IMU'),
                  'origin': self.origin, 'segments': segments, 'samples': count, 'misses': self.misses,
                  'rms_xy_m': rms, 'max_xy_m': max_xy, 'max_yaw_rad': max_yaw,
                  'ndt_series': self.samples, 'odom_series': self.odom_samples,
                  'odom_max_yaw_rad': max((abs(s['yaw_error_rad']) for s in self.odom_samples), default=None),
                  'odom_max_xy_m': max((math.hypot(*s['pose'][:2]) for s in self.odom_samples), default=None)}
        result['passed'] = count > 100 and rms <= 0.60 and max_xy <= 1.50 and max_yaw <= 0.35
        return result


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'log/mapping_test.json'
    rclpy.init()
    node = MappingDriver()
    try:
        result = node.run()
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(result, handle, indent=2, sort_keys=True)
            handle.write('\n')
        print(json.dumps({key: value for key, value in result.items()
                          if key not in ('ndt_series', 'odom_series')}, indent=2), flush=True)
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.reference.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
