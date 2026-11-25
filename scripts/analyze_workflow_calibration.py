import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from analyze_navigation_bag import Series, stamp, stats, wrap, yaw


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    directory = args.session.resolve()
    metadata = json.loads((directory / 'session.json').read_text())
    if metadata['module'] != 'calibration':
        parser.error('requires a calibration workflow session')
    document = json.loads((directory / 'drive.json').read_text())
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    counts = Counter()
    truth, poses, states = [], [], []
    origin = metadata['origin_world']
    c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
    while reader.has_next():
        topic, data, _ = reader.read_next()
        counts[topic] += 1
        if topic not in ('/workflow/ground_truth', '/ndt/pose_with_covariance', '/vehicle/calibration_state'):
            continue
        message = deserialize_message(data, types[topic])
        if topic == '/workflow/ground_truth':
            if message.header.frame_id != 'world':
                raise ValueError('reference must use world frame')
            pose = message.pose
            dx, dy = pose.position.x - origin['x'], pose.position.y - origin['y']
            truth.append((stamp(message.header), c * dx + s * dy, -s * dx + c * dy,
                          wrap(yaw(pose.orientation) - origin['yaw'])))
        elif topic == '/ndt/pose_with_covariance':
            pose = message.pose.pose
            poses.append((stamp(message.header), pose.position.x, pose.position.y, yaw(pose.orientation)))
        else:
            states.append(json.loads(message.data))
    reference = Series(truth)
    errors = []
    for pose in poses:
        actual = reference.at(pose[0])
        if actual:
            errors.append(math.hypot(pose[1] - actual[1], pose[2] - actual[2]))
    comparisons = []
    for sample in document['samples']:
        rows = [row for row in reference.rows
                if sample['measurement_begin_s'] <= row[0] <= sample['measurement_end_s']]
        values = []
        for a, b in zip(rows, rows[1:]):
            dt = b[0] - a[0]
            if .001 < dt < .15:
                angle = a[3] + .5 * wrap(b[3] - a[3])
                values.append(((math.cos(angle) * (b[1] - a[1]) + math.sin(angle) * (b[2] - a[2])) / dt,
                               wrap(b[3] - a[3]) / dt))
        if len(values) < 5:
            raise ValueError('insufficient independent reference samples in calibration window')
        v, w = statistics.median(row[0] for row in values), statistics.median(row[1] for row in values)
        comparisons.append({'kind': sample['kind'], 'duty': sample['duty'],
                            'independent_measurements': sample['measurement_count'],
                            'truth_v_mps': v, 'truth_w_radps': w,
                            'v_error_mps': sample['body_speed_mps'] - v,
                            'w_error_radps': sample['body_yaw_rate_radps'] - w})
    frozen = {state['keyframes'] for state in states if state.get('map_state') == 'frozen'}
    maximum_v = max((abs(row['v_error_mps']) for row in comparisons), default=math.inf)
    maximum_w = max((abs(row['w_error_radps']) for row in comparisons), default=math.inf)
    position = stats(errors)
    checks = {
        'version_3_separate_wheels': document['version'] == 3 and all(document.get('wheel_curves', {}).get(side) for side in ('left', 'right')),
        'all_24_points': len(comparisons) == 24,
        'independent_measurements_at_least_10': bool(comparisons) and all(row['independent_measurements'] >= 10 for row in comparisons),
        'map_frozen_during_calibration': len(frozen) == 1 and min(frozen) >= 2,
        'no_open_loop_feedback': counts['/open_loop/twist'] == 0,
        'calibration_completed': any(state.get('state') == 'done' and state.get('exit_code') == 0 for state in states),
        'body_speed_error_below_0_10_mps': maximum_v < .10,
        'yaw_rate_error_below_0_12_radps': maximum_w < .12,
        'local_ndt_position_rms_below_0_25_m': bool(errors) and position['rms'] <= .25,
        'local_ndt_position_max_below_0_60_m': bool(errors) and position['max'] <= .60,
    }
    report = {'passed': all(checks.values()), 'scope': 'Fresh browser-operated calibration only; full dynamics mapping and navigation remain separate acceptance.',
              'truth_role': 'Bag and offline scoring only; no truth initialization or feedback.',
              'session': str(directory), 'checks': checks, 'keyframes_frozen': sorted(frozen),
              'hand_push_distance_m': max((state.get('push_path_m', 0) for state in states), default=0),
              'ndt_position_error_m': position, 'maximum_body_speed_error_mps': maximum_v,
              'maximum_yaw_rate_error_radps': maximum_w, 'comparisons': comparisons, 'topics': dict(counts)}
    (directory / 'calibration_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: value for key, value in report.items() if key not in ('comparisons', 'topics')}, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
