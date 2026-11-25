import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import time

from PIL import Image
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
import yaml

from process_groups import ProcessGroup


def load_grid(base):
    metadata = yaml.safe_load(base.with_suffix('.yaml').read_text())
    image = Image.open(base.with_suffix('.pgm'))
    return image, metadata


def pixel_value(grid, x, y):
    image, metadata = grid
    resolution = metadata['resolution']
    ix = math.floor((x - metadata['origin'][0]) / resolution)
    iy = math.floor((y - metadata['origin'][1]) / resolution)
    if not (0 <= ix < image.width and 0 <= iy < image.height):
        return 205
    return image.getpixel((ix, image.height - 1 - iy))


def occupied_near(grid, x, y, radius=.10):
    return any(pixel_value(grid, x + dx, y + dy) == 0
               for dx in (-radius, -radius / 2, 0, radius / 2, radius)
               for dy in (-radius, -radius / 2, 0, radius / 2, radius))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path)
    parser.add_argument('--domain', default='67', choices=('67', '68'))
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != args.domain or os.environ.get('GZ_PARTITION') != 'nav-car-workflow-grid-test':
        parser.error('requires ROS_DOMAIN_ID matching --domain and GZ_PARTITION=nav-car-workflow-grid-test')
    root = Path(__file__).resolve().parents[1]
    output = (args.output or root / 'log/workflow_e2e' /
              ('map-grid-' + datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    if not output.is_relative_to(root):
        parser.error('output must stay inside the project')
    output.mkdir(parents=True, exist_ok=False)
    environment = dict(os.environ)
    environment['ROS_LOG_DIR'] = str(output / 'ros')
    environment['NAV_CAR_KINEMATIC'] = '0'
    environment['NAV_CAR_URDF_OUTPUT'] = str(output / 'nav_car.urdf')
    environment['GZ_SIM_SYSTEM_PLUGIN_PATH'] = str(root / 'install/nav_car_gazebo/lib') + ':' + environment.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    rclpy.init()
    node = rclpy.create_node('map_grid_e2e')
    messages = {'poses': 0, 'clouds': 0, 'sim_time': 0.0}
    node.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance',
                             lambda msg: messages.update(poses=messages['poses'] + 1), 10)
    node.create_subscription(PointCloud2, '/lidar_16/filtered_points',
                             lambda msg: messages.update(clouds=messages['clouds'] + 1), qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', lambda msg: messages.update(
        sim_time=msg.clock.sec + msg.clock.nanosec * 1e-9), qos_profile_sensor_data)
    health = []
    node.create_subscription(String, '/ndt/health', lambda msg: health.append(msg.data), 10)
    publisher = node.create_publisher(PointCloud2, '/lidar_16/points', qos_profile_sensor_data)
    client = node.create_client(Trigger, '/ndt/save_map')
    processes = []
    result = {'passed': False, 'scope': 'Saved-grid low obstacle and high-ray clearing regression; static real-sensor observation, not complete mapping acceptance.',
              'truth_used_as_input': False, 'cleanup': []}

    def start(command, name):
        process = ProcessGroup(command, root, output / (name + '.log'), environment)
        processes.append((name, process))

    def stop():
        while processes:
            name, process = processes.pop()
            result['cleanup'].append({'name': name, **process.stop(grace=20.0)})

    def wait(predicate, timeout, label, tick=None):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError('timeout: ' + label + ' ' + str(messages))
            if any(p.process.poll() is not None for _, p in processes):
                raise RuntimeError('component exited: ' + label)
            if tick:
                tick()
            rclpy.spin_once(node, timeout_sec=.03)

    def save(base):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('map save unavailable')
        future = client.call_async(Trigger.Request())
        wait(future.done, 90.0, 'map save')
        response = future.result()
        if not response or not response.success:
            raise RuntimeError('map save failed')
        if not all(base.with_suffix('.' + suffix).stat().st_size > 0 for suffix in ('pcd', 'pgm', 'yaml')):
            raise RuntimeError('incomplete saved map')

    try:
        base = output / 'synthetic'
        start(['ros2', 'run', 'nav_car_ndt', 'ndt_node', '--ros-args', '-p', 'mode:=mapping',
               '-p', 'use_odometry:=false', '-p', 'autosave_interval:=0.0',
               '-p', 'map_path:=' + str(base) + '.pcd', '-p', 'grid_path:=' + str(base)], 'synthetic')
        points = [(2.0, i * .025, .12) for i in range(-40, 41)]
        points += [(5.0, i * .025, .8) for i in range(-40, 41)]
        # A ground return in projection behind the low obstacle must not clear its shadow.
        points += [(6.0, i * .025, -.13) for i in range(-40, 41)]
        def publish():
            message = point_cloud2.create_cloud_xyz32(Header(stamp=node.get_clock().now().to_msg(), frame_id='base_link'), points)
            publisher.publish(message)
        wait(lambda: messages['poses'] >= 1, 30, 'synthetic seed', publish)
        wait(lambda: 'lost' in health, 4, 'freshness watchdog after point cloud outage')
        save(base)
        grid = load_grid(base)
        checks = {'low_obstacle_occupied': occupied_near(grid, 2.0, 0),
                  'tall_obstacle_occupied': occupied_near(grid, 5.0, 0),
                  'visible_foreground_free': pixel_value(grid, 1.0, 0) == 254,
                  'behind_low_obstacle_not_free': pixel_value(grid, 4.0, 0) == 205,
                  'occluded_ground_endpoint_unknown': pixel_value(grid, 6.0, 0) == 205,
                  'lost_when_scans_stop': 'lost' in health}
        result['synthetic'] = checks
        if not all(checks.values()):
            raise RuntimeError('synthetic grid regression failed')
        stop()
        messages.update(poses=0, clouds=0, sim_time=0.0)
        base = output / 'real'
        start(['ros2', 'bag', 'record', '-o', str(output / 'bag'), '-s', 'mcap', '--use-sim-time',
               '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast', '--topics',
               '/clock', '/lidar_16/filtered_points', '/imu/data', '/ndt/pose_with_covariance',
               '/ndt/health', '/ndt/keyframes', '/ndt/map_save_status', '/diagnostics', '/tf', '/tf_static'], 'bag')
        start(['ros2', 'launch', 'nav_car_bringup', 'bringup.launch.py', 'mode:=mapping',
               'use_nav:=false', 'use_rviz:=false', 'gazebo_gui:=false', 'use_octomap:=false',
               'use_map_server:=false', 'autosave_interval:=0.0',
               'spawn_x:=5.8', 'spawn_y:=15.5', 'spawn_yaw:=0.0',
               'map_path:=' + str(base) + '.pcd', 'grid_path:=' + str(base),
               'grid_yaml:=' + str(base) + '.yaml'], 'real')
        wait(lambda: messages['poses'] >= 30 and messages['clouds'] >= 30 and messages['sim_time'] >= 8,
             150, 'real LiDAR static map')
        save(base)
        grid = load_grid(base)
        samples = [(-1.0 + i * .05, .40) for i in range(40)]
        coverage = sum(occupied_near(grid, x, y, .10) for x, y in samples) / len(samples)
        result['real'] = {'spawn_world': [5.8, 15.5, 0.0], 'flower_bed_world': [4.7, 15.9, 6.9, 16.7],
                          'front_edge_occupied_coverage_within_0_10m': coverage,
                          'coverage_limit': .70, 'cloud_messages': messages['clouds'],
                          'ndt_pose_messages': messages['poses'], 'sim_time_s': messages['sim_time']}
        if coverage < .70:
            raise RuntimeError('low flower bed boundary coverage insufficient')
        result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        stop()
        node.destroy_node()
        rclpy.shutdown()
        (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
