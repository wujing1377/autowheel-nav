import argparse
import json
import math
from pathlib import Path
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
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(capture / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth = []
    plans = []
    collision_states = []
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic not in ['/e2e/ground_truth', '/plan', '/collision_monitor_state']:
            continue
        msg = deserialize_message(data, types[topic])
        if topic == '/plan':
            plans.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
            continue
        if topic == '/collision_monitor_state':
            collision_states.append({'time': timestamp * 1e-9, 'action_type': int(msg.action_type),
                                     'polygon_name': msg.polygon_name})
            continue
        pose = msg.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        truth.append((t, pose.position.x, pose.position.y, yaw))
    truth = sorted({row[0]: row for row in truth}.values())
    pillar_x, pillar_y = scenario['pillar_world']
    radius = scenario['pillar_radius_m']
    rows = []
    for t, x, y, angle in truth:
        dx, dy = pillar_x - x, pillar_y - y
        bx = math.cos(angle) * dx + math.sin(angle) * dy
        by = -math.sin(angle) * dx + math.cos(angle) * dy
        closest_x = min(0.41, max(-0.13, bx))
        closest_y = min(0.20, max(-0.20, by))
        clearance = math.hypot(bx - closest_x, by - closest_y) - radius
        corners = [y + math.sin(angle) * a + math.cos(angle) * b
                   for a in [-0.13, 0.41] for b in [-0.20, 0.20]]
        wall_clearance = min(corners) - 15.0 if 5.0 <= x <= 15.0 else None
        rows.append({'time': t, 'pillar_clearance_m': clearance,
                     'wall_clearance_m': wall_clearance, 'world_x': x, 'world_y': y})
    per_goal = []
    for action in scenario.get('actions', []):
        samples = [r for r in rows if action['submitted_sim_s'] <= r['time'] <= action['finished_sim_s']]
        per_goal.append({'goal_id': action['goal_id'], 'samples': len(samples),
                         'min_pillar_clearance_m': min((r['pillar_clearance_m'] for r in samples), default=None),
                         'min_wall_clearance_m': min((r['wall_clearance_m'] for r in samples if r['wall_clearance_m'] is not None), default=None),
                         'max_outward_world_y': max((r['world_y'] for r in samples), default=None),
                         'world_x_range': [min((r['world_x'] for r in samples), default=None),
                                           max((r['world_x'] for r in samples), default=None)]})
    report = {'passed': False, 'navigation_passed': navigation['passed'],
              'pillar_world': scenario['pillar_world'], 'pillar_radius_m': radius,
              'clearance_model': 'Nav2 conservative rectangle x=[-0.13,0.41], y=[-0.20,0.20]',
              'minimum_clearance_limit_m': 0.05, 'per_goal': per_goal,
              'initialization_sim_seconds': navigation['initialization_sim_seconds'],
              'ndt_xy_error_m': navigation['ndt_xy_error_m'],
              'tf_display_xy_error_m': navigation['tf_display_xy_error_m'],
              'goals': navigation['goals'], 'lost_after_initialization': navigation['lost_after_initialization'],
              'diagnostic_lost_after_initialization': navigation['diagnostic_lost_after_initialization'],
              'truth_samples': len(truth), 'planned_paths': len(plans),
              'truth_used_as_input': False, 'input_path': '/initialpose and /web/goal_pose through web_navigation; browser clicks not exercised'}
    report['passed'] = bool(navigation['passed'] and scenario.get('actions_succeeded') and len(per_goal) == 2 and
                            all(g['samples'] >= 20 and g['min_pillar_clearance_m'] >= .05 and
                                g['min_wall_clearance_m'] is not None and g['min_wall_clearance_m'] >= .05 and
                                g['world_x_range'][0] < 6.5 and g['world_x_range'][1] > 7.5 for g in per_goal))
    image = Image.open(root / 'log/mapping_runs/rear-axle-20261117/campus.pgm').convert('RGB')
    x0, y0, resolution = -10.75, -29.95, .05

    def pixel(x, y):
        return ((x - x0) / resolution, image.height - 1 - (y - y0) / resolution)

    bounds = (8.5, 13.9, 12.0, 19.6)
    a, b = pixel(bounds[0], bounds[3]), pixel(bounds[2], bounds[1])
    box = tuple(map(int, [a[0], a[1], b[0], b[1]]))
    crop = image.crop(box).resize(((box[2] - box[0]) * 6, (box[3] - box[1]) * 6))
    draw = ImageDraw.Draw(crop)

    def local(x, y):
        px, py = pixel(x, y)
        return ((px - box[0]) * 6, (py - box[1]) * 6)

    bed_world = [4.7, 15.9, 6.9, 16.7]
    first_path_world = [(24 - y, x + 6) for x, y in plans[0]] if plans else []
    report['collision_monitor_states'] = collision_states
    report['first_plan_centers_inside_flower_bed'] = sum(
        bed_world[0] < x < bed_world[2] and bed_world[1] < y < bed_world[3]
        for x, y in first_path_world)
    report['flower_bed_world_bounds'] = bed_world
    report['recorded_min_pillar_clearance_m'] = min((r['pillar_clearance_m'] for r in rows), default=None)
    report['last_truth_world'] = list(truth[-1][1:]) if truth else None
    bed_top_left = local(bed_world[1] - 6, 24 - bed_world[0])
    bed_bottom_right = local(bed_world[3] - 6, 24 - bed_world[2])
    draw.rectangle((*bed_top_left, *bed_bottom_right), outline=(220, 140, 20), width=3)
    draw.text((bed_top_left[0] + 4, bed_top_left[1] + 6), 'flower bed (SDF)', fill=(160, 90, 0))
    for path in plans[::max(1, len(plans) // 15)]:
        if len(path) >= 2:
            draw.line([local(x, y) for x, y in path], fill=(110, 160, 210), width=2)
    if len(truth) >= 2:
        draw.line([local(y - 6, 24 - x) for _, x, y, _ in truth], fill=(220, 60, 40), width=3)
    cx, cy = local(pillar_y - 6, 24 - pillar_x)
    pr = radius / resolution * 6
    draw.ellipse((cx - pr, cy - pr, cx + pr, cy + pr), outline=(200, 20, 150), width=3)
    for index, (x, y, _) in enumerate(scenario['goals_map']):
        px, py = local(x, y)
        draw.ellipse((px - 6, py - 6, px + 6, py + 6), fill=(20, 150, 50))
        draw.text((px + 9, py), f'goal {index + 1}', fill=(20, 110, 20))
    draw.rectangle((0, 0, crop.width, 34), fill='white')
    draw.text((8, 8), 'RED: measured trajectory  BLUE: Nav2 plans  MAGENTA: pillar', fill='black')
    crop.save(directory / 'pillar-trajectory.png')
    (directory / 'pillar_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
