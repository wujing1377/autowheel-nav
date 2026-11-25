import argparse
import bisect
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from simulation_reference import stamp_seconds, wrap, yaw_of


def stats(values):
    if not values:
        return None
    return {'n': len(values), 'mean': statistics.mean(values),
            'median': statistics.median(values),
            'rms': math.sqrt(statistics.mean(v * v for v in values)),
            'max_abs': max(abs(v) for v in values)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run')
    args = parser.parse_args()
    run = Path(args.run)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types()}
    topics = defaultdict(list)
    counts = defaultdict(int)
    keep = {'/test/ground_truth', '/imu/data', '/gnss/fix', '/open_loop/twist',
            '/ekf/odom', '/odom', '/tf', '/tf_static', '/diagnostics', '/test/reference_initial_pose'}
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        counts[topic] += 1
        if topic in keep:
            msg = deserialize_message(data, types[topic])
            stamp = stamp_seconds(msg.header.stamp) if hasattr(msg, 'header') else timestamp / 1e9
            topics[topic].append((stamp, msg))
    truth = sorted((t, m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
                   for t, m in topics['/test/ground_truth'])
    times = [x[0] for x in truth]

    def pose(t):
        i = bisect.bisect_left(times, t)
        if i == 0 or i == len(times):
            return None
        a, b = truth[i - 1], truth[i]
        if b[0] - a[0] <= 0 or b[0] - a[0] > 0.15:
            return None
        f = (t - a[0]) / (b[0] - a[0])
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
                wrap(a[3] + f * wrap(b[3] - a[3])))

    def motion(t):
        a, p, b = pose(t - 0.06), pose(t), pose(t + 0.06)
        if a is None or b is None or p is None:
            return None
        vx, vy = (b[0] - a[0]) / 0.12, (b[1] - a[1]) / 0.12
        return (math.cos(p[2]) * vx + math.sin(p[2]) * vy,
                -math.sin(p[2]) * vx + math.cos(p[2]) * vy,
                wrap(b[2] - a[2]) / 0.12)

    def map_pose(p):
        a = 1.5708
        dx, dy = p[0] - 24.0, p[1] - 6.0
        return (math.cos(a) * dx + math.sin(a) * dy,
                -math.sin(a) * dx + math.cos(a) * dy, wrap(p[2] - a))

    events = json.loads((run / 'events.json').read_text())
    phases = []
    for e, next_e in zip(events, events[1:]):
        if 'duration' not in e:
            continue
        begin, end = e['sim_time'] + 0.8, next_e['sim_time'] - 0.15
        ref_motion = [motion(t) for t in times if begin <= t <= end]
        ref_motion = [x for x in ref_motion if x is not None]
        item = {'phase': e['phase'], 'steady_interval': [begin, end],
                'truth_vx_mps': stats([x[0] for x in ref_motion]),
                'truth_vy_mps': stats([x[1] for x in ref_motion]),
                'truth_wz_radps': stats([x[2] for x in ref_motion])}
        for topic, key, getter in [('/imu/data', 'imu_wz_radps', lambda m: m.angular_velocity.z),
                                   ('/open_loop/twist', 'open_loop_vx_mps', lambda m: m.twist.twist.linear.x),
                                   ('/ekf/odom', 'ekf_vx_mps', lambda m: m.twist.twist.linear.x),
                                   ('/ekf/odom', 'ekf_wz_radps', lambda m: m.twist.twist.angular.z)]:
            item[key] = stats([getter(m) for t, m in topics[topic] if begin <= t <= end])
        phases.append(item)

    imu_errors, gyro_xyz, accel_xyz, ages, frames = [], [[], [], []], [[], [], []], [], set()
    accel_pairs = [[], [], []]
    for t, m in topics['/imu/data']:
        frames.add(m.header.frame_id)
        ref = motion(t)
        if ref:
            imu_errors.append(m.angular_velocity.z - ref[2])
        for i, axis in enumerate(('x', 'y', 'z')):
            gyro_xyz[i].append(getattr(m.angular_velocity, axis))
            accel_xyz[i].append(getattr(m.linear_acceleration, axis))
        before, after = motion(t - 0.1), motion(t + 0.1)
        if before and after and abs(ref[2] if ref else 1) < 0.1:
            acceleration = (after[0] - before[0]) / 0.2
            if abs(acceleration) > 0.15:
                for i, axis in enumerate(('x', 'y', 'z')):
                    accel_pairs[i].append((acceleration, getattr(m.linear_acceleration, axis)))
    accel_slopes = []
    for pairs in accel_pairs:
        denominator = sum(a * a for a, _ in pairs)
        accel_slopes.append(sum(a * b for a, b in pairs) / denominator if denominator else None)
    gnss_errors, gnss_x, gnss_y, fixes, gnss_frames = [], [], [], defaultdict(int), set()
    for t, m in topics['/gnss/fix']:
        gnss_frames.add(m.header.frame_id)
        fixes[m.status.status] += 1
        if m.status.status < 0:
            continue
        p = pose(t)
        if p is None:
            continue
        east = (m.longitude - 118.0) * math.pi / 180 * 6378137 * math.cos(32 * math.pi / 180)
        north = (m.latitude - 32.0) * math.pi / 180 * 6378137
        c, s = math.cos(1.5708), math.sin(1.5708)
        x, y = -6 + c * east + s * north, 24 - s * east + c * north
        target = map_pose(p)
        for _, static_message in topics['/tf_static']:
            for tf in static_message.transforms:
                if tf.header.frame_id == 'base_link' and tf.child_frame_id == m.header.frame_id:
                    ax, ay = tf.transform.translation.x, tf.transform.translation.y
                    x -= math.cos(target[2]) * ax - math.sin(target[2]) * ay
                    y -= math.sin(target[2]) * ax + math.cos(target[2]) * ay
                    break
        gnss_x.append(x - target[0])
        gnss_y.append(y - target[1])
        gnss_errors.append(math.hypot(x - target[0], y - target[1]))
    ekf_xy, ekf_yaw, local_xy, local_yaw, ekf_vx, ekf_wz = [], [], [], [], [], []
    odom_frames = {}
    for topic in ('/ekf/odom', '/odom'):
        for t, m in topics[topic]:
            odom_frames[topic] = [m.header.frame_id, m.child_frame_id]
            p = pose(t)
            ref = motion(t)
            if p is None:
                continue
            target = map_pose(p)
            position = m.pose.pose.position
            xy_error = math.hypot(position.x - target[0], position.y - target[1])
            yaw_error = wrap(yaw_of(m.pose.pose.orientation) - target[2])
            if topic == '/ekf/odom':
                ekf_xy.append(xy_error)
                ekf_yaw.append(yaw_error)
                if ref:
                    ekf_vx.append(m.twist.twist.linear.x - ref[0])
                    ekf_wz.append(m.twist.twist.angular.z - ref[2])
            else:
                local_xy.append(xy_error)
                local_yaw.append(yaw_error)
    last_diag = topics['/diagnostics'][-1][1] if topics['/diagnostics'] else None
    result = {'counts': dict(counts), 'duration_seconds': times[-1] - times[0],
              'initial_pose_messages': counts['/test/reference_initial_pose'],
              'truth_use': 'one initial pose; no subsequent truth observations; no NDT node',
              'frames': {'imu': sorted(frames), 'gnss': sorted(gnss_frames), 'odometry': odom_frames},
              'imu': {'wz_error_radps': stats(imu_errors),
                      'gyro_xyz_radps': [stats(x) for x in gyro_xyz],
                      'accel_xyz_mps2': [stats(x) for x in accel_xyz],
                      'straight_accel_truth_to_sensor_xyz_slopes': accel_slopes},
              'gnss': {'fix_status_counts': dict(fixes), 'xy_error_m': stats(gnss_errors),
                       'x_error_m': stats(gnss_x), 'y_error_m': stats(gnss_y)},
              'ekf': {'xy_error_m': stats(ekf_xy), 'yaw_error_rad': stats(ekf_yaw),
                      'vx_error_mps': stats(ekf_vx), 'wz_error_radps': stats(ekf_wz),
                      'local_xy_error_m': stats(local_xy), 'local_yaw_error_rad': stats(local_yaw)},
              'last_diagnostics': [{ 'name': s.name, 'message': s.message,
                                    'values': {v.key: v.value for v in s.values}} for s in last_diag.status] if last_diag else [],
              'phases': phases}
    (run / 'analysis.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
