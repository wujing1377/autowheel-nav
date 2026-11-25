"""Record or inspect the real sensor chain using the existing ROS 2 topics."""

import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path


SENSOR_TOPICS = (
    '/sensors/status', '/diagnostics', '/tf_static', '/workflow/events',
    '/h30/sensor_10axis', '/imu/data/vendor', '/imu/data', '/gnss/fix/vendor', '/gnss/fix',
)
LOCALIZATION_TOPICS = (
    '/ndt/pose_with_covariance', '/ndt/health', '/odom', '/ekf/odom',
)
BASE_TOPICS = (
    '/pwm', '/cmd_vel', '/cmd_vel_nav', '/duty/left', '/duty/right', '/brake/left', '/brake/right',
    '/vehicle/motor_state', '/vehicle/stop_latched', '/vehicle/base_connected', '/vehicle/calibration_brake',
    '/joy/pwm', '/joy/brake', '/joy/connected', '/joy/active', '/joy/release', '/joy/control_state',
)
HEADER_TOPICS = {
    '/imu/data/vendor', '/imu/data', '/gnss/fix/vendor', '/gnss/fix',
    '/ndt/pose_with_covariance', '/odom', '/ekf/odom',
}


def record_command(output, topics, extra=()):
    return ['ros2', 'bag', 'record', '-o', str(output), '-s', 'mcap', *extra,
            '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast',
            '--topics', *dict.fromkeys(topics)]


def spread(values):
    import numpy as np

    return dict(zip(('p05', 'median', 'p95'), map(float, np.percentile(values, (5, 50, 95))))) if len(values) else None


def describe_topic(times, clock):
    import numpy as np

    receive = times[:, 0]
    gaps = np.diff(times[:, 1])
    duration = receive[-1] - receive[0]
    return {'messages': len(times), 'sample_clock': clock,
            'recorded_hz': round((len(times) - 1) / duration, 3) if duration > 0 else None,
            'sample_gap_s_p95': float(np.percentile(gaps, 95)) if len(gaps) else None,
            'sample_gap_s_max': float(gaps.max()) if len(gaps) else None,
            'non_increasing_sample_times': int((gaps <= 0).sum())}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def adapter_overlap(times, topic):
    upstream, downstream = (times[name] for name in (topic + '/vendor', topic))
    if not upstream or not downstream:
        return None
    start = max(upstream[0][1], downstream[0][1])
    end = min(upstream[-1][1], downstream[-1][1])
    if start > end:
        return None
    before, after = ({stamp for _, stamp in stream if start <= stamp <= end}
                     for stream in (upstream, downstream))
    return {'overlap_s': round(end - start, 3), 'matching_stamps': len(before & after),
            'vendor_only_stamps': len(before - after), 'adapted_only_stamps': len(after - before)}


def motion_comparison(series, reference):
    import numpy as np

    if any(len(series[key]) < 2 for key in ('ndt', 'health')):
        return {}
    ndt, health = (np.asarray(sorted(series[key])) for key in ('ndt', 'health'))
    nt, ht = ndt[:, 0], health[:, 0]
    yaw = np.unwrap(ndt[:, 3])
    gaps = np.r_[0, np.cumsum(np.diff(nt) > .5)]
    unhealthy = np.r_[0, np.cumsum(health[:, 1] == 0)]

    def continuous(start, end):
        first = np.searchsorted(nt, start, side='right') - 1
        last = np.searchsorted(nt, end)
        before = np.searchsorted(ht, start - .2, side='right') - 1
        after = np.searchsorted(ht, end + .2)
        return ((first >= 0) & (last < len(nt)) & (before >= 0) & (after < len(ht))
                & (gaps[np.clip(first, 0, len(nt) - 1)] == gaps[np.minimum(last, len(nt) - 1)])
                & (unhealthy[np.minimum(after + 1, len(ht))] == unhealthy[np.maximum(before, 0)]))

    def xy(time):
        return np.column_stack((np.interp(time, nt, ndt[:, 1]), np.interp(time, nt, ndt[:, 2])))

    result = {}
    if len(series['gyro']) >= 2:
        gyro = np.asarray(sorted(series['gyro']))
        gt = gyro[:, 0]
        dt = np.diff(gt)
        integral = np.r_[0, np.cumsum(.5 * (gyro[1:, 1] + gyro[:-1, 1]) * dt)]
        gyro_gaps = np.r_[0, np.cumsum(dt > .04)]
        start = np.arange(max(nt[0], gt[0]), min(nt[-1], gt[-1]) - 1)
        end = start + 1
        left = np.maximum(0, np.searchsorted(gt, start, side='right') - 1)
        right = np.minimum(len(gt) - 1, np.searchsorted(gt, end))
        usable = continuous(start, end) & (gyro_gaps[left] == gyro_gaps[right])
        dn = np.degrees(np.interp(end, nt, yaw) - np.interp(start, nt, yaw))
        dg = np.degrees(np.interp(end, gt, integral) - np.interp(start, gt, integral))
        ahrs = np.unwrap(gyro[:, 2])
        da = np.degrees(np.interp(end, gt, ahrs) - np.interp(start, gt, ahrs))
        moving = usable & (np.abs(dn) >= 3)
        still = usable & (np.abs(dn) < 1) & (np.linalg.norm(xy(end) - xy(start), axis=1) < .02)
        result['imu_vs_ndt_1s'] = {
            'turn_windows': int(moving.sum()), 'same_sign': int((dn[moving] * dg[moving] > 0).sum()),
            'abs_turn_difference_deg': spread(np.abs(dn[moving] - dg[moving])),
            'ahrs_abs_turn_difference_deg': spread(np.abs(dn[moving] - da[moving])),
            'near_static_windows': int(still.sum()), 'near_static_gyro_z_deg_s': spread(dg[still]),
        }
    if reference and len(series['fix']) >= 2:
        fix = np.asarray(sorted(series['fix']))
        time = fix[:, 0]
        scale = math.pi / 180 * 6378137.0
        east = (fix[:, 2] - reference['longitude']) * scale * math.cos(math.radians(reference['latitude']))
        north = (fix[:, 1] - reference['latitude']) * scale
        c, s = math.cos(reference['yaw']), math.sin(reference['yaw'])
        gps = np.column_stack((c * east + s * north, -s * east + c * north))
        angle = np.interp(time, nt, yaw)
        cos, sin = np.cos(angle), np.sin(angle)
        ax, ay = reference.get('antenna_x', 0.), reference.get('antenna_y', 0.)
        lid = xy(time) + np.column_stack((cos * ax - sin * ay, sin * ax + cos * ay))
        start = np.arange(len(time))
        end = np.minimum(len(time) - 1, np.searchsorted(time, time + 9.5))
        delta_lid, delta_gps = lid[end] - lid[start], gps[end] - gps[start]
        distance = np.linalg.norm(delta_lid, axis=1)
        usable = continuous(time[start], time[end]) & (time[end] - time[start] >= 9.5) & (time[end] - time[start] <= 10.5)
        moving = usable & (distance >= 2.)
        result['gnss_vs_ndt_10s'] = {
            'move_windows': int(moving.sum()),
            'positive_projection': int(((delta_lid[moving] * delta_gps[moving]).sum(axis=1) > 0).sum()),
            'ndt_displacement_m': spread(distance[moving]),
            'gnss_displacement_m': spread(np.linalg.norm(delta_gps[moving], axis=1)),
        }
    return result


def summarize(bag):
    import numpy as np
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id='mcap'), ConverterOptions('', ''))
    watched = (*SENSOR_TOPICS, *LOCALIZATION_TOPICS)
    entries = {topic.name: topic.type for topic in reader.get_all_topics_and_types() if topic.name in watched}
    reader.set_filter(StorageFilter(topics=list(entries)))
    types = {topic: get_message(kind) for topic, kind in entries.items()}
    times, series = defaultdict(list), defaultdict(list)
    health, faults, stage = Counter(), Counter(), Counter()
    diagnostics, sensor_status = {}, {}
    reference, first_received = None, None
    h30_interruptions = []
    valid_fixes = Counter()
    while reader.has_next():
        topic, serialized, received = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(serialized, types[topic])
        received *= 1e-9
        if first_received is None:
            first_received = received
        time = received
        if topic in HEADER_TOPICS:
            stamp = msg.header.stamp
            time = stamp.sec + stamp.nanosec * 1e-9
        times[topic].append((received, time))
        if topic == '/sensors/status':
            sensor_status = {key: value for key, value in json.loads(msg.data).items() if key in ('imu', 'gnss')}
        elif topic == '/diagnostics':
            for item in msg.status:
                if item.name not in ('ndt_node: scan_matching', 'core_ekf: observations'):
                    continue
                diagnostics[item.name] = {value.key: value.value for value in item.values}
                if item.level not in (0, b'\x00'):
                    faults[f'{item.name} | {item.message}'] += 1
        elif topic == '/workflow/events':
            event = json.loads(msg.data)
            stage[event['event']] += 1
            if event['event'] == 'gnss_reference':
                reference = event['reference']
            elif event['event'] in ('h30_driver_paused', 'h30_driver_resumed'):
                h30_interruptions.append({'event': event['event'], 'bag_time_s': round(received - first_received, 3)})
        elif topic == '/ndt/health':
            health[msg.data] += 1
            series['health'].append((received, msg.data == 'healthy'))
        elif topic == '/ndt/pose_with_covariance':
            pose = msg.pose.pose
            values = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
            if all(map(math.isfinite, values)):
                series['ndt'].append((time, *values))
        elif topic == '/imu/data':
            rate, yaw = msg.angular_velocity.z, yaw_of(msg.orientation)
            if math.isfinite(rate) and math.isfinite(yaw):
                series['gyro'].append((time, rate, yaw))
        elif topic in ('/gnss/fix', '/gnss/fix/vendor'):
            if msg.status.status >= 0 and all(map(math.isfinite, (msg.latitude, msg.longitude))):
                valid_fixes[topic] += 1
                if topic == '/gnss/fix':
                    series['fix'].append((time, msg.latitude, msg.longitude))
                    horizontal = max(msg.position_covariance[0], msg.position_covariance[4])
                    if msg.position_covariance_type and math.isfinite(horizontal) and horizontal > 0:
                        series['gnss_sigma_m'].append(math.sqrt(horizontal))
        elif topic == '/h30/sensor_10axis':
            for field, key, scale in ((msg.mag_raw, 'raw_magnetic_uT', .1),
                                      (msg.mag_norm, 'device_norm_magnetic', 1.)):
                value = math.hypot(field.x, field.y, field.z) * scale
                if math.isfinite(value) and value > 0:
                    series[key].append(value)
    if reference is None and (bag.parent / 'events.jsonl').is_file():
        for line in (bag.parent / 'events.jsonl').read_text().splitlines():
            event = json.loads(line)
            if event.get('event') == 'gnss_reference':
                reference = event['reference']
                break
    streams = {topic: describe_topic(np.asarray(times[topic]), 'header' if topic in HEADER_TOPICS else 'bag_receive')
               if times[topic] else {'messages': 0}
               for topic in watched}
    meta = bag.parent / 'session.json'
    expected = json.loads(meta.read_text()).get('sensors') if meta.is_file() else None
    return {'bag': str(bag), 'selected_sensors': expected, 'streams': streams, 'sensor_status_last': sensor_status,
            'adapter_overlap': {topic: adapter_overlap(times, topic) for topic in ('/imu/data', '/gnss/fix')},
            'diagnostics_last': diagnostics, 'diagnostic_messages': faults, 'workflow_events': stage,
            'h30_driver_events': h30_interruptions,
            'ndt_health': health, 'valid_gnss_fixes': {topic: valid_fixes[topic] for topic in ('/gnss/fix/vendor', '/gnss/fix')},
            'gnss_reported_horizontal_sigma_m': spread(series['gnss_sigma_m']),
            'h30_nonzero_raw_magnetic_samples': len(series['raw_magnetic_uT']),
            'h30_raw_magnetic_magnitude_uT': spread(series['raw_magnetic_uT']),
            'h30_device_normalized_magnetic_magnitude': spread(series['device_norm_magnetic']),
            'trend': motion_comparison(series, reference)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='mode', required=True)
    record = commands.add_parser('record', help='record until Ctrl+C')
    record.add_argument('bag', type=Path)
    report = commands.add_parser('summarize', help='inspect an MCAP bag or a workbench session directory')
    report.add_argument('bag', type=Path)
    args = parser.parse_args()
    if args.mode == 'record':
        command = record_command(args.bag, SENSOR_TOPICS + LOCALIZATION_TOPICS)
        os.execvp(command[0], command)
    bag = args.bag / 'bag' if (args.bag / 'bag').is_dir() else args.bag
    print(json.dumps(summarize(bag), indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
