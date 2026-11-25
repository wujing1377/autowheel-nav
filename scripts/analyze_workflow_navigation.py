import argparse
import json
import math
from pathlib import Path
import statistics
import subprocess

from PIL import Image, ImageDraw
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from analyze_navigation_bag import Series, stamp, wrap, yaw


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    directory = args.session.resolve()
    root = Path(__file__).resolve().parents[1]
    metadata = json.loads((directory / 'session.json').read_text())
    if metadata['module'] != 'navigation' or not metadata.get('map'):
        parser.error('requires a navigation workflow session with associated map')
    subprocess.run(['python3', str(root / 'scripts/analyze_navigation_bag.py'), str(directory), '--workflow'], check=True)
    navigation = json.loads((directory / 'analysis.json').read_text())
    map_base = root / metadata['map']
    map_metadata = json.loads((map_base.parent / 'session.json').read_text())
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    truth, plans, push, states = [], [], [], []
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic not in ('/workflow/ground_truth', '/plan', '/vehicle/hand_push_enabled', '/collision_monitor_state'):
            continue
        message = deserialize_message(data, types[topic])
        if topic == '/workflow/ground_truth':
            p = message.pose
            truth.append((stamp(message.header), p.position.x, p.position.y, yaw(p.orientation)))
        elif topic == '/plan':
            plans.append([(p.pose.position.x, p.pose.position.y) for p in message.poses])
        elif topic == '/vehicle/hand_push_enabled':
            push.append(message.data)
        else:
            action = int.from_bytes(message.action_type, 'little') if isinstance(message.action_type, bytes) else int(message.action_type)
            states.append({'time_sim_s': timestamp * 1e-9, 'action_type': action, 'polygon': message.polygon_name})
    reference = Series(truth)
    origin = metadata['origin_world']
    c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])

    def map_xy(x, y):
        dx, dy = x - origin['x'], y - origin['y']
        return c * dx + s * dy, -s * dx + c * dy

    def clearance(row):
        _, x, y, angle = row
        dx, dy = 24.0 - x, 20.0 - y
        bx, by = math.cos(angle) * dx + math.sin(angle) * dy, -math.sin(angle) * dx + math.cos(angle) * dy
        rx, ry = min(.41, max(-.13, bx)), min(.20, max(-.20, by))
        return math.hypot(bx - rx, by - ry) - 2.70

    legs = []
    for goal in navigation['goals']:
        rows = [r for r in reference.rows if goal['sim_time'] <= r[0] <= goal.get('end_time', math.inf)]
        crossing_x = [r[1] for r in rows if abs(r[2] - 20.0) <= .2]
        legs.append({'goal_id': goal.get('goal_id'), 'status': goal.get('status'), 'samples': len(rows),
                     'minimum_body_clearance_m': min(map(clearance, rows), default=-math.inf),
                     'centerline_crossing_world_x': statistics.median(crossing_x) if crossing_x else None,
                     'detour_side': ('west' if statistics.median(crossing_x) < 24.0 else 'east') if crossing_x else None,
                     'path_length_m': sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(rows, rows[1:]) if 0 < b[0] - a[0] <= .2),
                     'world_y_range': [min((r[2] for r in rows), default=None), max((r[2] for r in rows), default=None)]})
    center = map_xy(24.0, 20.0)
    plan_minimum = min((math.hypot(x - center[0], y - center[1]) - 2.70 for path in plans for x, y in path), default=-math.inf)
    initial = navigation['initial_input']
    actual = reference.at(initial['sim_time']) if initial else None
    initial_error = None
    if actual:
        x, y = map_xy(actual[1], actual[2])
        initial_error = {'position_m': math.hypot(initial['x'] - x, initial['y'] - y),
                         'yaw_rad': abs(wrap(initial['yaw'] - wrap(actual[3] - origin['yaw'])))}
    checks = {
        'strict_navigation_acceptance': navigation['passed'],
        'loaded_saved_workflow_map': map_metadata.get('map_saved') is True,
        'same_calibration_as_mapping': metadata['calibration'] == map_metadata['calibration'],
        'same_origin_as_mapping': origin == map_metadata['origin_world'],
        'no_hand_push_bypass': bool(push) and not any(push),
        'no_truth_recording_gaps': bool(reference.rows) and not navigation['truth_recording_gaps_sim_s'],
        'coarse_initial_position_has_at_least_0_30_m_error': bool(initial_error) and initial_error['position_m'] >= .30,
        'two_successful_goals': len(legs) == 2 and all(leg['status'] == 4 for leg in legs),
        'both_legs_cross_centerline_outside_basin': len(legs) == 2 and all(leg['centerline_crossing_world_x'] is not None and abs(leg['centerline_crossing_world_x'] - 24.0) > 2.70 for leg in legs),
        'body_clearance_at_least_0_05_m': bool(legs) and all(leg['minimum_body_clearance_m'] >= .05 for leg in legs),
        'planned_centers_do_not_enter_basin': bool(plans) and plan_minimum >= 0.0,
    }
    grid_meta = yaml.safe_load(map_base.with_suffix('.yaml').read_text())
    image = Image.open(map_base.parent / grid_meta['image']).convert('RGB')
    resolution = grid_meta['resolution']

    def pixel(x, y):
        return (x - grid_meta['origin'][0]) / resolution, image.height - 1 - (y - grid_meta['origin'][1]) / resolution

    draw = ImageDraw.Draw(image)
    for path in plans[::max(1, len(plans) // 20)]:
        if len(path) > 1:
            draw.line([pixel(x, y) for x, y in path], fill=(70, 150, 220), width=2)
    for index, goal in enumerate(navigation['goals']):
        rows = [r for r in reference.rows if goal['sim_time'] <= r[0] <= goal.get('end_time', math.inf)]
        if len(rows) > 1:
            draw.line([pixel(*map_xy(r[1], r[2])) for r in rows], fill=(220, 60, 30) if index == 0 else (20, 160, 80), width=3)
    image.save(directory / 'navigation_preview.png')
    report = {'passed': all(checks.values()), 'checks': checks, 'map': metadata['map'], 'calibration': metadata['calibration'],
              'input_path': 'Browser map drag -> /initialpose and /web/goal_pose -> web_navigation -> Nav2; no detour waypoints.',
              'truth_role': 'Independent Gazebo observation for bag and offline scoring only.',
              'initial_input_error': initial_error, 'legs': legs, 'plan_minimum_center_clearance_m': plan_minimum,
              'collision_monitor_states': states, 'navigation': navigation}
    (directory / 'navigation_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: val for key, val in report.items() if key not in ('navigation', 'collision_monitor_states')}, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
