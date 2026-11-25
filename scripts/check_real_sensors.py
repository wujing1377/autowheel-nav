#!/usr/bin/env python3
import argparse
import json
import math
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, NavSatFix, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=10)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('check_real_sensors')
    latest = {}
    counts = {}
    stamps = {}
    failures = []
    subscriptions = []
    pending = {}
    matched = {'imu': 0, 'gnss': 0}
    buffer = Buffer()
    listener = TransformListener(buffer, node)

    def compare(name, vendor, forwarded):
        if vendor.header != forwarded.header:
            failures.append(f'{name}: changed vendor header')
        if name == 'imu':
            if (vendor.angular_velocity != forwarded.angular_velocity
                    or vendor.linear_acceleration != forwarded.linear_acceleration):
                failures.append('imu: changed official acceleration or gyro')
            original = [vendor.orientation.w, vendor.orientation.x, vendor.orientation.y, vendor.orientation.z]
            actual = [forwarded.orientation.w, forwarded.orientation.x, forwarded.orientation.y, forwarded.orientation.z]
            norm = math.sqrt(sum(value * value for value in original))
            if norm == 0 or any(not math.isclose(a, v / norm, abs_tol=1e-12)
                                for a, v in zip(actual, original)):
                failures.append('imu: unexpected quaternion adaptation')
        else:
            if vendor.status != forwarded.status:
                failures.append('gnss: changed official fix status')
            if vendor.status.status < 0:
                if not all(math.isnan(value) for value in
                           [forwarded.latitude, forwarded.longitude, forwarded.altitude]):
                    failures.append('gnss: fabricated NO_FIX position')
            elif any(not math.isclose(getattr(vendor, field), getattr(forwarded, field), abs_tol=1e-12)
                     for field in ['latitude', 'longitude', 'altitude']):
                failures.append('gnss: changed official position')
        matched[name] += 1

    def receive(name, msg):
        counts[name] = counts.get(name, 0) + 1
        latest[name] = msg
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp < stamps.get(name, 0):
                failures.append(f'{name}: non-monotonic stamp')
            stamps[name] = stamp
        key = name.removesuffix('_vendor')
        if key in matched:
            ident = (key, msg.header.stamp.sec, msg.header.stamp.nanosec)
            pair = pending.setdefault(ident, {})
            pair['vendor' if name.endswith('_vendor') else 'forwarded'] = msg
            if len(pair) == 2:
                compare(key, pair['vendor'], pair['forwarded'])
                del pending[ident]
            if len(pending) > 1024:
                del pending[next(iter(pending))]

    for name, kind, topic in [('c16', PointCloud2, '/lidar_16/points'),
                               ('n10', LaserScan, '/scan_left'),
                               ('imu', Imu, '/imu/data'),
                               ('gnss', NavSatFix, '/gnss/fix'),
                               ('imu_vendor', Imu, '/imu/data/vendor'),
                               ('gnss_vendor', NavSatFix, '/gnss/fix/vendor')]:
        subscriptions.append(node.create_subscription(kind, topic, lambda msg, key=name: receive(key, msg), qos_profile_sensor_data))
    for name, kind, topic in [('view', String, '/sensors/view'),
                               ('status', String, '/sensors/status'),
                               ('markers', MarkerArray, '/sensors/markers')]:
        subscriptions.append(node.create_subscription(kind, topic, lambda msg, key=name: receive(key, msg), 10))
    started = time.monotonic()
    try:
        while time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
        for name in ['c16', 'n10', 'imu', 'gnss', 'imu_vendor', 'gnss_vendor', 'view', 'status', 'markers']:
            if counts.get(name, 0) < 2:
                failures.append(f'{name}: missing continuous data')
        for name, count in matched.items():
            if count < 2:
                failures.append(f'{name}: missing matched vendor messages')
        for name, frame in [('c16', 'lidar_16_link'), ('n10', 'scan_left_link'),
                             ('imu', 'imu_link'), ('gnss', 'gnss_link')]:
            if name in latest:
                if latest[name].header.frame_id != frame:
                    failures.append(f'{name}: unexpected frame')
                buffer.lookup_transform('base_link', frame, rclpy.time.Time())
                if abs(time.time() - stamps[name]) > 3:
                    failures.append(f'{name}: stale timestamp')
        details = {'messages': counts, 'matched_vendor_messages': matched}
        cloud = latest.get('c16')
        if cloud is not None:
            if len(cloud.data) != cloud.row_step * cloud.height:
                failures.append('c16: invalid data length')
            dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                              'offsets': [next(f.offset for f in cloud.fields if f.name == name) for name in ['x', 'y', 'z']],
                              'itemsize': cloud.point_step})
            points = np.frombuffer(cloud.data, dtype=dtype)
            distances = np.sqrt(points['x']**2 + points['y']**2 + points['z']**2)
            finite = distances[np.isfinite(distances)]
            details['c16'] = {'points': cloud.width * cloud.height, 'valid_points': len(finite),
                              'median_range_m': float(np.median(finite)) if len(finite) else None,
                              'point_step': cloud.point_step,
                              'fields': [field.name for field in cloud.fields]}
            if len(finite) == 0 or (cloud.is_dense and len(finite) != len(distances)):
                failures.append('c16: empty cloud or invalid dense points')
        scan = latest.get('n10')
        if scan is not None:
            if abs(scan.angle_max - (scan.angle_min + (len(scan.ranges) - 1) * scan.angle_increment)) > 1e-5:
                failures.append('n10: inconsistent angles')
            valid = [value for value in scan.ranges if math.isfinite(value)]
            details['n10'] = {'valid_bins': len(valid), 'minimum_m': min(valid) if valid else None}
            if not valid:
                failures.append('n10: empty scan')
        imu = latest.get('imu')
        if imu is not None:
            q = imu.orientation
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            details['imu'] = {'quaternion_norm': norm, 'az_m_s2': imu.linear_acceleration.z}
            if abs(norm - 1) > 0.001:
                failures.append('imu: invalid quaternion')
        gnss = latest.get('gnss')
        if gnss is not None:
            details['gnss'] = {'status': gnss.status.status, 'fixed': gnss.status.status >= 0}
        if 'view' in latest:
            view = json.loads(latest['view'].data)
            details['view'] = {'c16_points': len(view['c16']), 'n10_points': len(view['n10']), 'tf_errors': view['tf_errors']}
            if view['tf_errors'] or not view['c16'] or not view['n10'] or not view['imu'] or not view['gnss']:
                failures.append('view: missing sensor or TF data')
        if 'status' in latest:
            details['rates'] = json.loads(latest['status'].data)
            for name, status in details['rates'].items():
                if status['errors'] is not None or 'official' not in status['driver']:
                    failures.append(f'{name}: incorrect driver status')
                if status.get('adapter_errors', 0):
                    failures.append(f'{name}: adapter rejected messages')
        expected = {'/lidar_16/points': 'c16_driver', '/scan_left/vendor': 'n10_driver',
                    '/imu/data/vendor': 'h30_driver', '/gnss/fix/vendor': 'g60_driver',
                    '/scan_left': 'real_sensors_node', '/imu/data': 'real_sensors_node',
                    '/gnss/fix': 'real_sensors_node'}
        details['publishers'] = {}
        for topic, name in expected.items():
            publishers = [info.node_name for info in node.get_publishers_info_by_topic(topic)]
            details['publishers'][topic] = publishers
            if publishers != [name]:
                failures.append(f'{topic}: unexpected or duplicate publisher')
        details['failures'] = sorted(set(failures))
        print(json.dumps(details, indent=2, allow_nan=False))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if failures:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
