import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
import statistics

from PIL import Image, ImageDraw, ImageFilter
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml

from analyze_navigation_bag import Series, stamp, stats, wrap, yaw


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    directory = args.session.resolve()
    metadata = json.loads((directory / 'session.json').read_text())
    if metadata['module'] != 'mapping':
        parser.error('requires a mapping workflow session')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    counts = Counter()
    truth, poses, open_loop, pwm, health, push = [], [], [], [], [], []
    origin = metadata['origin_world']
    c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
    topics = ('/workflow/ground_truth', '/ndt/pose_with_covariance', '/open_loop/twist',
              '/pwm', '/ndt/health', '/vehicle/hand_push_enabled')
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        counts[topic] += 1
        if topic not in topics:
            continue
        message = deserialize_message(data, types[topic])
        t = timestamp * 1e-9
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
        elif topic == '/open_loop/twist':
            open_loop.append((stamp(message.header), message.twist.twist.linear.x,
                              message.twist.twist.angular.z, 0.0))
        elif topic == '/pwm':
            pwm.append((t, message.linear.x, message.angular.z))
        elif topic == '/ndt/health':
            health.append((t, message.data))
        else:
            push.append(message.data)
    reference = Series(truth)
    estimated = Series(open_loop)
    errors, angles = [], []
    for pose in poses:
        actual = reference.at(pose[0])
        if actual:
            errors.append(math.hypot(pose[1] - actual[1], pose[2] - actual[2]))
            angles.append(abs(wrap(pose[3] - actual[3])))
    segments, active = [], None
    for t, v, w in sorted(pwm):
        direction = 1 if abs(v - .35) < .001 and abs(w) < .001 else -1 if abs(v + .35) < .001 and abs(w) < .001 else 0
        if active and (direction != active['direction'] or t - active['last'] > .5):
            active['end'] = active['last']
            segments.append(active)
            active = None
        if direction:
            if active is None:
                active = {'begin': t, 'last': t, 'direction': direction}
            active['last'] = t
    if active:
        active['end'] = active['last']
        segments.append(active)
    comparisons = []
    for segment in segments:
        differences, speeds = [], []
        for a, b in zip(reference.rows, reference.rows[1:]):
            dt = b[0] - a[0]
            if not segment['begin'] + .8 <= b[0] <= segment['end'] or not .005 < dt < .1:
                continue
            angle = a[3] + .5 * wrap(b[3] - a[3])
            vx = (math.cos(angle) * (b[1] - a[1]) + math.sin(angle) * (b[2] - a[2])) / dt
            model = estimated.at(b[0])
            if model:
                differences.append(model[1] - vx)
                speeds.append(vx)
        if len(differences) >= 10:
            comparisons.append({'begin_sim_s': segment['begin'], 'end_sim_s': segment['end'],
                                'duty': .35 * segment['direction'], 'samples': len(differences),
                                'truth_v_mps': statistics.median(speeds),
                                'open_loop_v_error_mps': statistics.median(differences)})
    grid_meta = yaml.safe_load((directory / 'map.yaml').read_text())
    image = Image.open(directory / grid_meta['image']).convert('L')
    resolution = grid_meta['resolution']
    ox, oy = grid_meta['origin'][:2]

    def pixel(x, y):
        return math.floor((x - ox) / resolution), image.height - 1 - math.floor((y - oy) / resolution)

    def value(x, y):
        ix, iy = pixel(x, y)
        return image.getpixel((ix, iy)) if 0 <= ix < image.width and 0 <= iy < image.height else 205

    def occupied_near(x, y, radius=.15):
        n = math.ceil(radius / resolution)
        return any(value(x + dx * resolution, y + dy * resolution) == 0
                   for dx in range(-n, n + 1) for dy in range(-n, n + 1)
                   if math.hypot(dx * resolution, dy * resolution) <= radius + 1e-6)

    dx, dy = 24.0 - origin['x'], 20.0 - origin['y']
    cx, cy = c * dx + s * dy, -s * dx + c * dy
    coverage = []
    for quadrant in range(4):
        covered = []
        for i in range(90):
            angle = math.radians(quadrant * 90 + i)
            covered.append(occupied_near(cx + 2.70 * math.cos(angle), cy + 2.70 * math.sin(angle)))
        coverage.append(sum(covered) / len(covered))
    interior = [value(cx + x * .1, cy + y * .1) for x in range(-24, 25) for y in range(-24, 25)
                if math.hypot(x * .1, y * .1) <= 2.4]
    blocked = image.point(lambda v: 0 if v == 254 else 255)
    radius_cells = math.ceil(.46 / resolution)
    inflated = blocked.filter(ImageFilter.MaxFilter(2 * radius_cells + 1))
    locations = {'start': (0.0, 0.0), 'south': (cx, cy - 4.0), 'west': (cx - 4.7, cy),
                 'north': (cx, cy + 4.1), 'east': (cx + 4.8, cy)}
    target_pixels = {name: pixel(*position) for name, position in locations.items()}
    start = target_pixels['start']
    queue, visited = deque(), set()
    if 0 <= start[0] < image.width and 0 <= start[1] < image.height and inflated.getpixel(start) == 0:
        queue.append(start)
        visited.add(start)
    while queue:
        x, y = queue.popleft()
        for nxt in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
            if nxt not in visited and 0 <= nxt[0] < image.width and 0 <= nxt[1] < image.height and inflated.getpixel(nxt) == 0:
                visited.add(nxt)
                queue.append(nxt)
    connected = {name: point in visited for name, point in target_pixels.items()}
    preview = image.convert('RGB')
    draw = ImageDraw.Draw(preview)
    if len(reference.rows) > 1:
        draw.line([pixel(row[1], row[2]) for row in reference.rows], fill=(0, 170, 90), width=3)
    for name, point in target_pixels.items():
        draw.ellipse((point[0] - 4, point[1] - 4, point[0] + 4, point[1] + 4), fill=(220, 50, 30))
        draw.text((point[0] + 5, point[1] + 5), name, fill=(220, 50, 30))
    preview.save(directory / 'mapping_preview.png')
    position, heading = stats(errors), stats(angles)
    max_v = max((abs(row['open_loop_v_error_mps']) for row in comparisons), default=math.inf)
    distance = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(reference.rows, reference.rows[1:]) if 0 < b[0] - a[0] < .1)
    center_free_fraction = sum(v == 254 for v in interior) / len(interior)
    calibration = directory.parents[2] / metadata['calibration']
    document = json.loads(calibration.read_text())
    checks = {
        'saved_pcd_pgm_yaml': metadata.get('map_saved') is True and all((directory / ('map.' + suffix)).stat().st_size > 0 for suffix in ('pcd', 'pgm', 'yaml')),
        'selected_version_3_calibration': document['version'] == 3,
        'no_hand_push_bypass': bool(push) and not any(push),
        'open_loop_present': bool(open_loop),
        'forward_and_reverse_unsampled_0_35_duty': {row['duty'] for row in comparisons} == {-.35, .35},
        'open_loop_speed_error_below_0_10_mps': max_v < .10,
        'ndt_position_rms_below_0_60_m': bool(errors) and position['rms'] <= .60,
        'ndt_position_max_below_1_50_m': bool(errors) and position['max'] <= 1.50,
        'ndt_yaw_max_below_0_35_rad': bool(angles) and heading['max'] <= .35,
        'no_lost_localization': bool(health) and not any(state == 'lost' for _, state in health),
        'center_boundary_all_quadrants_at_least_0_90': min(coverage) >= .90,
        'center_interior_free_fraction_at_most_0_05': center_free_fraction <= .05,
        'all_ring_targets_connected_with_0_46_m_inflation': all(connected.values()),
        'hand_driven_distance_at_least_40_m': distance >= 40.0,
    }
    report = {'passed': all(checks.values()), 'session': str(directory), 'calibration': metadata['calibration'],
              'scope': 'Dynamics manual mapping of center flower-bed loop and south approach; not full campus coverage or navigation acceptance.',
              'truth_role': 'Independent observation for bag and offline scoring only.', 'checks': checks,
              'ndt_position_error_m': position, 'ndt_yaw_error_rad': heading,
              'open_loop_comparisons': comparisons, 'maximum_open_loop_speed_error_mps': max_v,
              'driven_distance_m': distance, 'center_boundary_quadrant_coverage_within_0_15_m': coverage,
              'center_interior_free_fraction': center_free_fraction,
              'connected_targets_with_0_46_m_inflation': connected, 'grid_resolution_m': resolution,
              'grid_size_pixels': image.size, 'topics': dict(counts)}
    (directory / 'mapping_analysis.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: val for key, val in report.items() if key not in ('topics', 'open_loop_comparisons')}, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
