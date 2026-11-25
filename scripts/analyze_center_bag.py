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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    args = parser.parse_args()
    directory = Path(args.directory).resolve()
    root = Path(__file__).resolve().parent.parent
    capture = directory / 'capture'
    subprocess.run(['python3', str(root / 'scripts/analyze_navigation_bag.py'), str(capture)], check=True)
    navigation = json.loads((capture / 'analysis.json').read_text())
    scenario = json.loads((directory / 'scenario.json').read_text())
    if scenario.get('scenario') != 'center':
        parser.error('requires a center scenario recording')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(capture / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth, plans, states = [], [], []
    for_record = ['/e2e/ground_truth', '/plan', '/collision_monitor_state']
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic not in for_record:
            continue
        msg = deserialize_message(data, types[topic])
        if topic == '/plan':
            plans.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        elif topic == '/collision_monitor_state':
            states.append({'time': timestamp * 1e-9, 'action_type': int(msg.action_type),
                           'polygon_name': msg.polygon_name})
        else:
            pose, q = msg.pose, msg.pose.orientation
            angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            truth.append((t, pose.position.x, pose.position.y, angle))
    truth = sorted({r[0]: r for r in truth}.values())
    cx, cy = scenario['obstacle_world']
    radius = scenario['obstacle_radius_m']

    def clearance(row):
        _, x, y, angle = row
        dx, dy = cx - x, cy - y
        bx = math.cos(angle) * dx + math.sin(angle) * dy
        by = -math.sin(angle) * dx + math.cos(angle) * dy
        rx = min(.41, max(-.13, bx))
        ry = min(.20, max(-.20, by))
        return math.hypot(bx - rx, by - ry) - radius

    legs = []
    for action in scenario.get('actions', []):
        samples = [r for r in truth if action['submitted_sim_s'] <= r[0] <= action['finished_sim_s']]
        crossing_x = [r[1] for r in samples if abs(r[2] - cy) <= .2]
        length = sum(math.hypot(b[1] - a[1], b[2] - a[2])
                     for a, b in zip(samples, samples[1:]) if 0 < b[0] - a[0] <= .2)
        legs.append({'goal_id': action['goal_id'], 'status': action['status'], 'samples': len(samples),
                     'minimum_body_clearance_m': min(map(clearance, samples), default=None),
                     'path_length_m': length,
                     'duration_sim_s': action['finished_sim_s'] - action['submitted_sim_s'],
                     'world_y_range': [min((r[2] for r in samples), default=None),
                                       max((r[2] for r in samples), default=None)],
                     'centerline_crossing_world_x': statistics.median(crossing_x) if crossing_x else None,
                     'detour_side': ('west' if statistics.median(crossing_x) < cx else 'east') if crossing_x else None})
    report = {'passed': False, 'navigation_passed': navigation['passed'],
              'scenario': 'center', 'obstacle_world': [cx, cy], 'obstacle_radius_m': radius,
              'body_model': 'Nav2 conservative rectangle x=[-0.13,0.41], y=[-0.20,0.20]',
              'minimum_clearance_limit_m': .05, 'legs': legs,
              'initialization_sim_seconds': navigation['initialization_sim_seconds'],
              'ndt_xy_error_m': navigation['ndt_xy_error_m'],
              'ndt_yaw_error_rad': navigation['ndt_yaw_error_rad'],
              'tf_display_xy_error_m': navigation['tf_display_xy_error_m'],
              'cruise_actual_speed_mps': navigation['cruise_actual_speed_mps'],
              'cruise_speed_ratio': navigation['cruise_speed_ratio'],
              'goals': navigation['goals'], 'lost_after_initialization': navigation['lost_after_initialization'],
              'diagnostic_lost_after_initialization': navigation['diagnostic_lost_after_initialization'],
              'truth_recording_gaps_sim_s': navigation['truth_recording_gaps_sim_s'],
              'collision_monitor_states': states, 'truth_samples': len(truth), 'planned_paths': len(plans),
              'recorded_min_body_clearance_m': min(map(clearance, truth), default=None),
              'last_truth_world': list(truth[-1][1:]) if truth else None,
              'truth_used_as_input': False, 'kinematic_bypass': False,
              'input_path': '/initialpose and /web/goal_pose through web_navigation; browser clicks not exercised'}
    report['passed'] = bool(navigation['passed'] and scenario.get('actions_succeeded') and len(legs) == 2 and
                            all(leg['status'] == 4 and leg['samples'] >= 100 and
                                leg['minimum_body_clearance_m'] >= .05 and
                                leg['world_y_range'][0] < 17 and leg['world_y_range'][1] > 23 and
                                leg['centerline_crossing_world_x'] is not None and
                                abs(leg['centerline_crossing_world_x'] - cx) > radius for leg in legs))
    image = Image.open(root / 'log/mapping_runs/rear-axle-20261117/campus.pgm').convert('RGB')

    def pixel(x, y):
        return ((x + 10.75) / .05, image.height - 1 - (y + 29.95) / .05)

    a, b = pixel(8.0, 5.5), pixel(20.0, -5.5)
    box = tuple(map(int, [a[0], a[1], b[0], b[1]]))
    scale = 3
    crop = image.crop(box).resize(((box[2] - box[0]) * scale, (box[3] - box[1]) * scale))
    draw = ImageDraw.Draw(crop)

    def local(x, y):
        px, py = pixel(x, y)
        return ((px - box[0]) * scale, (py - box[1]) * scale)

    for path in plans[::max(1, len(plans) // 12)]:
        if len(path) > 1:
            draw.line([local(x, y) for x, y in path], fill=(100, 170, 220), width=2)
    for index, action in enumerate(scenario.get('actions', [])):
        samples = [r for r in truth if action['submitted_sim_s'] <= r[0] <= action['finished_sim_s']]
        if len(samples) > 1:
            draw.line([local(y - 6, 24 - x) for _, x, y, _ in samples],
                      fill=(220, 60, 40) if index == 0 else (30, 160, 80), width=3)
    if not scenario.get('actions') and len(truth) > 1:
        draw.line([local(y - 6, 24 - x) for _, x, y, _ in truth], fill=(220, 60, 40), width=3)
    px, py = local(cy - 6, 24 - cx)
    pr = radius / .05 * scale
    draw.ellipse((px - pr, py - pr, px + pr, py + pr), outline=(190, 30, 160), width=3)
    for index, (x, y, _) in enumerate(scenario['goals_map']):
        px, py = local(x, y)
        draw.ellipse((px - 5, py - 5, px + 5, py + 5), fill=(20, 120, 20))
        draw.text((px + 10, py), f'goal {index + 1}', fill=(20, 100, 20))
    draw.rectangle((0, 0, crop.width, 32), fill='white')
    draw.text((8, 8), 'RED: outbound  GREEN: return  BLUE: plans  MAGENTA: physical basin', fill='black')
    crop.save(directory / 'center-trajectory.png')
    (directory / 'center_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
