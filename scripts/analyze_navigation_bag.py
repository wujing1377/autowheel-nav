import argparse
import bisect
import collections
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def stats(values):
    if not values:
        return {'samples': 0}
    values = sorted(values)
    return {'samples': len(values), 'mean': sum(values) / len(values),
            'rms': math.sqrt(sum(v * v for v in values) / len(values)),
            'min': values[0], 'p50': values[len(values) // 2],
            'p95': values[min(len(values) - 1, int(len(values) * .95))], 'max': values[-1]}


class Series:
    def __init__(self, rows):
        self.rows = sorted(dict((r[0], r) for r in rows).values())
        self.times = [r[0] for r in self.rows]

    def at(self, t, max_gap=.2):
        i = bisect.bisect_left(self.times, t)
        if i < len(self.rows) and abs(self.times[i] - t) < 1e-6:
            return self.rows[i]
        if i == 0 or i == len(self.rows):
            return None
        a, b = self.rows[i - 1:i + 1]
        if not 0 < b[0] - a[0] <= max_gap:
            return None
        r = (t - a[0]) / (b[0] - a[0])
        return (t, a[1] + r * (b[1] - a[1]), a[2] + r * (b[2] - a[2]), wrap(a[3] + r * wrap(b[3] - a[3])))

    def before(self, t, max_age):
        i = bisect.bisect_right(self.times, t) - 1
        return self.rows[i] if i >= 0 and t - self.rows[i][0] <= max_age else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    parser.add_argument('--append', action='append', default=[])
    parser.add_argument('--workflow', action='store_true')
    args = parser.parse_args()
    directory = Path(args.directory)
    directories = [directory, *map(Path, args.append)]
    metadata = None
    origin = {'x': 24.0, 'y': 6.0, 'yaw': math.pi / 2}
    if args.workflow:
        metadata = json.loads((directory / 'session.json').read_text())
        if metadata['module'] != 'navigation' or args.append:
            parser.error('--workflow requires a single navigation workflow session')
        origin = metadata['origin_world']
    c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
    truth_topic = '/workflow/ground_truth' if args.workflow else '/e2e/ground_truth'
    event_topic = '/workflow/events' if args.workflow else '/e2e/events'
    types = {}

    def records():
        for source in directories:
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=str(source / 'bag'), storage_id='mcap'),
                        rosbag2_py.ConverterOptions('', ''))
            types.update({topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()})
            while reader.has_next():
                yield reader.read_next()

    counts = collections.Counter()
    truth, poses, odom, map_tf, base_tf, commands, health, events, diagnostics = [], [], [], [], [], [], [], [], []
    cloud_age, tf_age, scan_times, imu_yaw = [], [], [], []
    ekf_poses, ekf_diagnostics = [], []
    seen_status = set()
    for topic, data, timestamp in records():
        t = timestamp * 1e-9
        counts[topic] += 1
        if topic not in [truth_topic, event_topic, '/ndt/pose_with_covariance',
                         '/ekf/pose_with_covariance', '/odom', '/tf',
                         '/cmd_vel', '/ndt/health', '/diagnostics', '/lidar_16/filtered_points', '/imu/data',
                         *(['/initialpose', '/web/goal_pose', '/navigate_to_pose/_action/status'] if args.workflow else [])]:
            continue
        msg = deserialize_message(data, types[topic])
        if topic == truth_topic:
            if args.workflow and msg.header.frame_id != 'world':
                raise ValueError('workflow reference must use world frame')
            p = msg.pose
            dx, dy = p.position.x - origin['x'], p.position.y - origin['y']
            truth.append((stamp(msg.header), c * dx + s * dy, -s * dx + c * dy,
                          wrap(yaw(p.orientation) - origin['yaw'])))
        elif topic == event_topic:
            if not args.workflow:
                events.append(json.loads(msg.data))
        elif topic in ['/initialpose', '/web/goal_pose']:
            if msg.header.frame_id != 'map':
                raise ValueError('workflow input must use map frame')
            p = msg.pose.pose if topic == '/initialpose' else msg.pose
            events.append({'event': 'initialpose' if topic == '/initialpose' else 'goal',
                           'sim_time': stamp(msg.header), 'x': p.position.x, 'y': p.position.y,
                           'yaw': yaw(p.orientation), 'source': topic})
        elif topic == '/navigate_to_pose/_action/status':
            for status in msg.status_list:
                goal_id = bytes(status.goal_info.goal_id.uuid).hex()
                key = (goal_id, status.status)
                if key not in seen_status:
                    seen_status.add(key)
                    events.append({'event': 'action_status', 'sim_time': t,
                                   'goal_id': goal_id, 'status': status.status})
        elif topic in ['/ndt/pose_with_covariance', '/ekf/pose_with_covariance']:
            p = msg.pose.pose
            series = poses if topic == '/ndt/pose_with_covariance' else ekf_poses
            series.append((stamp(msg.header), p.position.x, p.position.y, yaw(p.orientation)))
        elif topic == '/odom':
            p = msg.pose.pose
            odom.append((stamp(msg.header), p.position.x, p.position.y, yaw(p.orientation)))
        elif topic == '/tf':
            for transform in msg.transforms:
                p = transform.transform
                row = (stamp(transform.header), p.translation.x, p.translation.y, yaw(p.rotation))
                if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                    map_tf.append(row)
                    tf_age.append(t - row[0])
                elif transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_footprint':
                    base_tf.append(row)
        elif topic == '/cmd_vel':
            commands.append((t, msg.linear.x, msg.angular.z))
        elif topic == '/ndt/health':
            health.append((t, msg.data))
        elif topic == '/diagnostics':
            for status in msg.status:
                if status.name not in ['ndt_node: scan_matching', 'core_ekf: observations']:
                    continue
                level = int.from_bytes(status.level, 'little') if isinstance(status.level, bytes) else int(status.level)
                target = diagnostics if status.name == 'ndt_node: scan_matching' else ekf_diagnostics
                target.append({'time': stamp(msg.header), 'level': level, 'message': status.message,
                               **{item.key: item.value for item in status.values}})
        elif topic == '/lidar_16/filtered_points':
            cloud_age.append(t - stamp(msg.header))
            scan_times.append(stamp(msg.header))
        elif topic == '/imu/data':
            imu_yaw.append((stamp(msg.header), yaw(msg.orientation)))
    events.sort(key=lambda e: e['sim_time'])
    commands.sort()
    scan_times = sorted(set(scan_times))
    reference = Series(truth)
    initial_event = next((e for e in events if e['event'] == 'initialpose'), None)
    initial_time = initial_event['sim_time'] if initial_event else -math.inf
    initialized = next((e['sim_time'] for e in events if e['event'] == 'health' and
                        e.get('state') == 'healthy' and e['sim_time'] >= initial_time),
                       next((t for t, state in health if state == 'healthy' and t >= initial_time), math.inf))

    def pose_errors(series):
        rows = []
        for p in series:
            if p[0] < initialized:
                continue
            actual = reference.at(p[0])
            if actual is not None:
                rows.append({'time': p[0], 'xy_m': math.hypot(p[1] - actual[1], p[2] - actual[2]),
                             'yaw_rad': abs(wrap(p[3] - actual[3]))})
        return rows

    rows = pose_errors(poses)
    ekf_rows = pose_errors(ekf_poses)
    errors, angles = [r['xy_m'] for r in rows], [r['yaw_rad'] for r in rows]
    tf_errors = []
    map_series, base_series = Series(map_tf), Series(base_tf)
    for actual in reference.rows:
        if actual[0] < initialized:
            continue
        m, b = map_series.before(actual[0], .6), base_series.before(actual[0], .15)
        if m is None or b is None:
            continue
        x = m[1] + math.cos(m[3]) * b[1] - math.sin(m[3]) * b[2]
        y = m[2] + math.sin(m[3]) * b[1] + math.cos(m[3]) * b[2]
        tf_errors.append(math.hypot(x - actual[1], y - actual[2]))
    velocities = []
    for a, b in zip(reference.rows, reference.rows[1:]):
        dt = b[0] - a[0]
        if .005 < dt < .2:
            velocities.append((b[0], math.hypot(b[1] - a[1], b[2] - a[2]) / dt, abs(wrap(b[3] - a[3])) / dt))
    command_times = [c[0] for c in commands]
    cruise_speed, cruise_ratios = [], []
    for t, v, w in velocities:
        i = bisect.bisect_right(command_times, t) - 1
        if i >= 0 and commands[i][1] >= .3 and abs(commands[i][2]) < .08 and w < .08:
            cruise_speed.append(v)
            cruise_ratios.append(v / commands[i][1])
    goals, action_goals = [], {}
    for event in events:
        if event['event'] == 'goal':
            goals.append(dict(event))
        elif event['event'] == 'action_status' and goals:
            goal_id = event['goal_id']
            if event['status'] in [1, 2] and goal_id not in action_goals:
                action_goals[goal_id] = goals[-1]
                goals[-1]['goal_id'] = goal_id
            goal = action_goals.get(goal_id)
            if goal is None or 'end_time' in goal or event['status'] not in [4, 5, 6]:
                continue
            actual = reference.at(event['sim_time'], .3)
            goal.update(status=event['status'], end_time=event['sim_time'])
            if actual:
                goal['true_goal_error_m'] = math.hypot(actual[1] - goal['x'], actual[2] - goal['y'])
                goal['true_goal_yaw_error_rad'] = abs(wrap(actual[3] - goal['yaw']))
    for goal in goals:
        pause_total, pause_longest, pause_run = 0.0, 0.0, 0.0
        motion, gaps = [], []
        start, end = goal['sim_time'], goal.get('end_time', reference.times[-1])
        for a, b in zip(reference.rows, reference.rows[1:]):
            t, dt = b[0], b[0] - a[0]
            if not start + 1 <= t <= end or not 0 < dt <= .2:
                pause_run = 0.0
                continue
            v = math.hypot(b[1] - a[1], b[2] - a[2]) / dt
            w = abs(wrap(b[3] - a[3])) / dt
            motion.append(v)
            i = bisect.bisect_right(command_times, t) - 1
            rotating = i >= 0 and abs(commands[i][2]) >= .1
            away = math.hypot(b[1] - goal['x'], b[2] - goal['y']) > .8
            if away and v < .03 and w < .05 and not rotating:
                pause_run += dt
                pause_total += dt
                pause_longest = max(pause_longest, pause_run)
            else:
                pause_run = 0.0
            if away and i >= 0:
                gaps.append(t - commands[i][0])
        goal.update(duration_sim_s=end - start, motion_speed_mps=stats(motion),
                    stationary_away_from_goal_sim_s=pause_total,
                    longest_stationary_away_from_goal_sim_s=pause_longest,
                    command_age_away_from_goal_sim_s=stats(gaps))
    rejects = [d for d in diagnostics if d['level'] != 0 and d['time'] >= initialized]
    diagnostic_lost = sum(d.get('health') == 'lost' for d in rejects)
    initial_input = next((e for e in events if e['event'] == 'initialpose'), None)
    report = {'recording_sources': [str(source) for source in directories],
              'truth_recording_gaps_sim_s': [b - a for a, b in zip(reference.times, reference.times[1:]) if b - a > .2],
              'topics': dict(counts), 'initial_input': initial_input,
              'initialization_sim_seconds': initialized - initial_input['sim_time'] if initial_input else None,
              'ndt_xy_error_m': stats(errors), 'ndt_yaw_error_rad': stats(angles),
              'ekf_xy_error_m': stats([r['xy_m'] for r in ekf_rows]),
              'ekf_yaw_error_rad': stats([r['yaw_rad'] for r in ekf_rows]),
              'ekf_observations_last': max(ekf_diagnostics, key=lambda d: d['time'], default=None),
              'tf_display_xy_error_m': stats(tf_errors), 'filtered_cloud_age_sim_s': stats(cloud_age),
              'map_tf_age_sim_s': stats(tf_age),
              'scan_interval_sim_s': stats([b - a for a, b in zip(scan_times, scan_times[1:])]),
              'cruise_actual_speed_mps': stats(cruise_speed), 'cruise_speed_ratio': stats(cruise_ratios),
              'odom_xy_extent_m': math.hypot(max((p[1] for p in odom), default=0) - min((p[1] for p in odom), default=0),
                                            max((p[2] for p in odom), default=0) - min((p[2] for p in odom), default=0)),
              'health_counts': dict(collections.Counter(h[1] for h in health)),
              'lost_after_initialization': sum(h[1] == 'lost' and h[0] >= initialized for h in health),
              'diagnostic_lost_after_initialization': diagnostic_lost,
              'goals': goals, 'rejections': rejects,
              'ndt_execution_wall_ms': stats([float(d['execution_time_ms']) for d in diagnostics])}
    report['acceptance_limits'] = {'ndt_rms_m': .25, 'ndt_max_m': .6, 'tf_p95_m': .25, 'tf_max_m': .6,
                                   'goal_xy_m': .4, 'goal_yaw_rad': .15, 'stationary_away_sim_s': .75}
    report['passed'] = bool(initial_input and initialized < math.inf and errors and tf_errors and goals and
                            all(g.get('status') == 4 and g.get('true_goal_error_m', math.inf) <= .4 and
                                g.get('true_goal_yaw_error_rad', math.inf) <= .15 and
                                g['longest_stationary_away_from_goal_sim_s'] <= .75 for g in goals) and
                            report['ndt_xy_error_m']['rms'] <= .25 and report['ndt_xy_error_m']['max'] <= .6 and
                            report['tf_display_xy_error_m']['p95'] <= .25 and report['tf_display_xy_error_m']['max'] <= .6 and
                            report['lost_after_initialization'] == 0 and diagnostic_lost == 0)
    (directory / 'analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    (directory / 'localization_errors.json').write_text(json.dumps(rows) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ['topics', 'rejections']}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
