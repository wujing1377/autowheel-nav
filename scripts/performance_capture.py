import argparse
from collections import defaultdict, deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import psutil
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_msgs.msg import Float32, String
from gz.transport13 import Node as GzNode
from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.world_stats_pb2 import WorldStatistics


def distribution(values):
    values = sorted(values)
    if not values:
        return {'count': 0}
    return {'count': len(values), 'mean': sum(values) / len(values),
            'p50': values[len(values) // 2], 'p95': values[int((len(values) - 1) * .95)],
            'max': values[-1]}


def stamp(value):
    return value.sec * 1_000_000_000 + getattr(value, 'nanosec', getattr(value, 'nsec', 0))


class Capture:
    def __init__(self, root, output):
        self.root, self.output = root, output
        self.processes, self.logs = {}, []
        self.lock = threading.RLock()
        self.received = defaultdict(deque)
        self.timestamps = defaultdict(dict)
        self.latencies = defaultdict(deque)
        self.diagnostics = defaultdict(deque)
        self.stats = deque(maxlen=100000)
        self.health = 'waiting'
        self.node = rclpy.create_node('performance_observer')
        self.subscriptions = []
        self.gz = GzNode()
        self.gz.subscribe(WorldStatistics, '/world/campus/stats', self.gz_stats)
        from gz.transport13 import SubscribeOptions
        clock_options = SubscribeOptions()
        clock_options.msgs_per_sec = 100
        self.gz.subscribe(GzClock, '/world/campus/clock',
                          lambda m: self.receive('gz_clock', stamp(m.sim)), clock_options)
        self.gz.subscribe(PointCloudPacked, '/lidar_16/points/points',
                          lambda m: self.receive('gz_cloud', stamp(m.header.stamp)))
        topics = [('/lidar_16/points', PointCloud2, 'raw_cloud'),
                  ('/lidar_16/filtered_points', PointCloud2, 'filtered_cloud'),
                  ('/scan_nav', LaserScan, 'scan_nav'), ('/imu/data', Imu, 'imu'),
                  ('/ekf/odom', Odometry, 'ekf'),
                  ('/ndt/pose_with_covariance', PoseWithCovarianceStamped, 'ndt_pose'),
                  ('/plan', RosPath, 'plan'), ('/local_plan', RosPath, 'local_plan'),
                  ('/cmd_vel_nav', Twist, 'cmd_nav'), ('/cmd_vel_smoothed', Twist, 'cmd_smooth'),
                  ('/cmd_vel', Twist, 'cmd_final')]
        for topic, kind, name in topics:
            def callback(message, name=name):
                header = getattr(message, 'header', None)
                value = stamp(message.clock) if name == 'ros_clock' else stamp(header.stamp) if header else None
                self.receive(name, value)
            self.subscriptions.append(self.node.create_subscription(kind, topic, callback, qos_profile_sensor_data))
        self.subscriptions.append(self.node.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostic, 100))
        self.subscriptions.append(self.node.create_subscription(String, '/ndt/health', self.set_health, 10))
        self.subscriptions.append(self.node.create_subscription(Float32, '/ndt/execution_time_ms',
            lambda m: self.add_diagnostic('ndt/execution_topic_ms', m.data), 100))
        self.spin_stop = threading.Event()
        self.spin_thread = threading.Thread(target=self.spin, daemon=True)
        self.spin_thread.start()

    def spin(self):
        while not self.spin_stop.is_set():
            rclpy.spin_once(self.node, timeout_sec=.05)

    def gz_stats(self, message):
        with self.lock:
            self.stats.append((time.monotonic(), stamp(message.sim_time) * 1e-9,
                               message.iterations, message.real_time_factor,
                               stamp(message.real_time) * 1e-9))

    def receive(self, name, key):
        now = time.monotonic()
        with self.lock:
            self.received[name].append((now, key))
            if key is None:
                return
            table = self.timestamps[name]
            table[key] = now
            if len(table) > 12000:
                for old in list(table)[:6000]:
                    del table[old]
            for before, after in [('gz_clock', 'ros_clock'), ('gz_cloud', 'raw_cloud'),
                                  ('raw_cloud', 'filtered_cloud'), ('filtered_cloud', 'scan_nav'),
                                  ('filtered_cloud', 'ndt_pose'), ('raw_cloud', 'ndt_pose'),
                                  ('scan_nav', 'web_scan_nav'), ('ndt_pose', 'web_ndt_pose'),
                                  ('ros_clock', 'web_clock')]:
                if name == after and key in self.timestamps[before]:
                    delta = (now - self.timestamps[before][key]) * 1000
                    self.latencies[f'{before}->{after}/receive_ms'].append((now, delta))

    def diagnostic(self, message):
        for status in message.status:
            for item in status.values:
                if item.key.endswith(('_ms', '_points')):
                    try:
                        self.add_diagnostic(f'{status.name}/{item.key}', float(item.value))
                    except ValueError:
                        pass

    def add_diagnostic(self, name, value):
        with self.lock:
            self.diagnostics[name].append((time.monotonic(), value))

    def set_health(self, message):
        self.health = message.data

    def start(self, name, command):
        log = (self.output / f'{name}.log').open('w')
        self.logs.append(log)
        process = subprocess.Popen(command, cwd=self.root, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        self.processes[name] = process
        return process

    def stop(self, name):
        process = self.processes.pop(name, None)
        if process is None or process.poll() is not None:
            return
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=65 if name == 'ndt' else 15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=15)

    def run(self, command):
        result = subprocess.run(command, cwd=self.root, capture_output=True, text=True, timeout=30)
        if result.returncode:
            raise RuntimeError(f'{command}: {result.stdout}\n{result.stderr}')
        return result.stdout

    def wait(self, condition, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            failed = [name for name, process in self.processes.items() if process.poll() is not None]
            if failed:
                raise RuntimeError(f'Exited components while waiting for {label}: {failed}')
            if condition():
                return
            time.sleep(.2)
        raise RuntimeError(f'Timeout: {label}')

    def process_snapshot(self):
        observer = psutil.Process()
        cpu = observer.cpu_times()
        result = {observer.pid: {'label': 'observer', 'name': observer.name(), 'command': observer.cmdline(),
                                 'cpu': cpu.user + cpu.system, 'rss': observer.memory_info().rss,
                                 'threads': {t.id: t.user_time + t.system_time for t in observer.threads()}}}
        for label, parent in list(self.processes.items()):
            try:
                proc = psutil.Process(parent.pid)
                children = [proc] + proc.children(recursive=True)
                for child in children:
                    cpu = child.cpu_times()
                    threads = {t.id: t.user_time + t.system_time for t in child.threads()}
                    result[child.pid] = {'label': label, 'name': child.name(), 'command': child.cmdline(),
                                         'cpu': cpu.user + cpu.system, 'rss': child.memory_info().rss,
                                         'threads': threads}
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        return result

    def measure(self, label, seconds):
        print(f'Measuring {label} for {seconds}s', flush=True)
        time.sleep(4)
        begin = time.monotonic()
        before = self.process_snapshot()
        samples = []
        while time.monotonic() - begin < seconds:
            time.sleep(1)
            failed = [name for name, process in self.processes.items() if process.poll() is not None]
            if failed:
                raise RuntimeError(f'Exited components during {label}: {failed}')
            with self.lock:
                latest = self.stats[-1] if self.stats else None
            samples.append({'wall': time.monotonic(), 'stats': latest,
                            'processes': self.process_snapshot()})
        finish = time.monotonic()
        after = samples[-1]['processes']
        cpu_rows = []
        for pid, row in after.items():
            if pid not in before:
                continue
            elapsed = finish - begin
            hottest = sorted(((tid, 100 * (total - before[pid]['threads'].get(tid, total)) / elapsed)
                               for tid, total in row['threads'].items()), key=lambda x: x[1], reverse=True)[:3]
            cpu_rows.append({'pid': pid, 'component': row['label'], 'name': row['name'],
                             'cpu_percent_one_core_100': 100 * (row['cpu'] - before[pid]['cpu']) / elapsed,
                             'rss_mib': row['rss'] / 2 ** 20, 'top_threads': hottest})
        with self.lock:
            stats = [x for x in self.stats if begin <= x[0] <= finish]
            rates = {}
            for name, values in self.received.items():
                selected = [(t, key) for t, key in values if begin <= t <= finish]
                keys = [key for _, key in selected if key is not None]
                sim_hz = ((len(keys) - 1) / ((keys[-1] - keys[0]) * 1e-9)
                          if len(keys) > 1 and keys[-1] > keys[0] else None)
                rates[name] = {'count': len(selected), 'wall_hz': len(selected) / (finish - begin),
                               'stamp_hz': sim_hz}
            latencies = {name: distribution([value for t, value in values if begin <= t <= finish])
                         for name, values in self.latencies.items()}
            diagnostics = {name: distribution([value for t, value in values if begin <= t <= finish])
                           for name, values in self.diagnostics.items()}
        report = {'stage': label, 'wall_seconds': finish - begin,
                  'real_time_factor': ((stats[-1][1] - stats[0][1]) / (stats[-1][4] - stats[0][4])
                                       if len(stats) > 1 and stats[-1][4] > stats[0][4] else None),
                  'stats_reported_rtf': distribution([x[3] for x in stats]),
                  'effective_wall_ms_per_step': (1000 * (stats[-1][4] - stats[0][4]) /
                                                (stats[-1][2] - stats[0][2]) if len(stats) > 1 and
                                                stats[-1][2] > stats[0][2] else None),
                  'cpu': sorted(cpu_rows, key=lambda x: x['cpu_percent_one_core_100'], reverse=True),
                  'rates': rates, 'receive_latency_ms': latencies, 'internal_diagnostics': diagnostics,
                  'ndt_health': self.health}
        (self.output / f'{label}.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps({'stage': label, 'rtf': report['real_time_factor'],
                          'top_cpu': report['cpu'][:3]}, indent=2), flush=True)
        return report

    def start_websocket(self):
        self.ws_connected = threading.Event()
        def run_client():
            import tornado.ioloop
            import tornado.websocket
            async def receive_messages():
                import asyncio
                deadline = time.monotonic() + 30
                while True:
                    try:
                        connection = await tornado.websocket.websocket_connect('ws://127.0.0.1:9093', connect_timeout=5)
                        break
                    except OSError:
                        if time.monotonic() >= deadline:
                            raise
                        await asyncio.sleep(.5)
                topics = [('/scan_nav', 'sensor_msgs/LaserScan', 'web_scan_nav'),
                          ('/ndt/pose_with_covariance', 'geometry_msgs/PoseWithCovarianceStamped', 'web_ndt_pose'),
                          ('/ndt/trajectory', 'nav_msgs/Path', 'web_trajectory'),
                          ('/local_plan', 'nav_msgs/Path', 'web_local_plan'),
                          ('/clock', 'rosgraph_msgs/Clock', 'web_clock')]
                names = {topic: name for topic, _, name in topics}
                for topic, kind, _ in topics:
                    await connection.write_message(json.dumps({'op': 'subscribe', 'topic': topic,
                        'type': kind, 'throttle_rate': 100, 'queue_length': 1}))
                self.ws_connected.set()
                while True:
                    text = await connection.read_message()
                    if text is None:
                        return
                    data = json.loads(text)
                    if data.get('op') != 'publish' or data.get('topic') not in names:
                        continue
                    message = data['msg']
                    header = message.get('header')
                    clock = message.get('clock')
                    value = header['stamp'] if header else clock
                    key = value['sec'] * 1_000_000_000 + value['nanosec'] if value else None
                    self.receive(names[data['topic']], key)
            loop = tornado.ioloop.IOLoop()
            try:
                loop.run_sync(receive_messages)
            except Exception as error:
                (self.output / 'web-client-error.txt').write_text(str(error))
            finally:
                loop.close()
        self.ws_thread = threading.Thread(target=run_client, daemon=True)
        self.ws_thread.start()

    def cleanup(self):
        for name in list(self.processes)[::-1]:
            self.stop(name)
        self.spin_stop.set()
        self.spin_thread.join(timeout=3)
        self.node.destroy_node()
        for log in self.logs:
            log.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=int, default=25)
    parser.add_argument('--skip-gui', action='store_true')
    parser.add_argument('--resume-backend', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '61' or os.environ.get('GZ_PARTITION') != 'nav-car-performance':
        parser.error('requires isolated ROS_DOMAIN_ID=61 GZ_PARTITION=nav-car-performance')
    root = Path(__file__).resolve().parent.parent
    output = root / 'log/performance' / datetime.now().strftime('%Y%m%d-%H%M%S')
    output.mkdir(parents=True)
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    os.environ['NAV_CAR_KINEMATIC'] = '0'
    full_urdf = subprocess.check_output(['xacro', str(root / 'src/nav_car_description/urdf/nav_car.urdf.xacro')])
    (output / 'robot.urdf').write_bytes(full_urdf)
    robot = ET.fromstring(full_urdf)
    for parent in robot.iter():
        for sensor in list(parent.findall('sensor')):
            parent.remove(sensor)
    ET.ElementTree(robot).write(output / 'robot-no-sensors.urdf')
    world = ET.parse(root / 'src/nav_car_gazebo/worlds/campus.sdf')
    for plugin in list(world.getroot().find('world').findall('plugin')):
        if plugin.get('name') in ['gz::sim::systems::Sensors', 'gz::sim::systems::Imu', 'gz::sim::systems::NavSat']:
            world.getroot().find('world').remove(plugin)
    world.write(output / 'world-physics.sdf')
    rclpy.init()
    capture = Capture(root, output)
    reports = []
    def measure(label, seconds):
        if args.resume_backend and label[:2] in ('03', '04', '05', '06'):
            entry = json.loads((args.resume_backend / f'{label}.json').read_text())
            entry['reused_from'] = str(args.resume_backend)
            return entry
        return capture.measure(label, seconds)
    config = root / 'src/nav_car_bringup/config'
    base = root / 'log/mapping_runs/rear-axle-20261117/campus'
    def start_server(world_path, robot_path):
        capture.start('gazebo', ['gz', 'sim', '-r', '-s', '-v', '2', str(world_path)])
        time.sleep(4)
        capture.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', str(robot_path), '-name', 'nav_car',
                     '-x', '24', '-y', '16', '-z', '0', '-Y', str(math.pi / 2)])
        time.sleep(3)
    def ros_node(name, package, executable, files=(), params=None, remaps=()):
        command = ['ros2', 'run', package, executable, '--ros-args']
        for file in files:
            command += ['--params-file', str(file)]
        for key, value in {'use_sim_time': 'true', **(params or {})}.items():
            command += ['-p', f'{key}:={value}']
        for remap in remaps:
            command += ['-r', remap]
        capture.start(name, command)
    try:
        print(f'Performance output: {output}', flush=True)
        baseline = os.environ.get('NAV_CAR_PROFILE_BASELINE')
        if baseline:
            for stage in ['01_physics_only', '02_physics_sensors']:
                entry = json.loads((Path(baseline) / f'{stage}.json').read_text())
                entry['reused_from'] = baseline
                reports.append(entry)
            start_server(root / 'src/nav_car_gazebo/worlds/campus.sdf', output / 'robot.urdf')
        else:
            start_server(output / 'world-physics.sdf', output / 'robot-no-sensors.urdf')
            reports.append(measure('01_physics_only', args.seconds))
            capture.stop('gazebo')
            with capture.lock:
                capture.stats.clear()
            start_server(root / 'src/nav_car_gazebo/worlds/campus.sdf', output / 'robot.urdf')
            reports.append(measure('02_physics_sensors', args.seconds))
        ros_node('bridge', 'ros_gz_bridge', 'parameter_bridge', params={
            'config_file': str(root / 'src/nav_car_gazebo/config/bridge.yaml'), 'use_sim_time': 'false'})
        import yaml
        rsp_parameters = output / 'state-publisher.yaml'
        rsp_parameters.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'robot_description': full_urdf.decode(), 'use_sim_time': True}}}))
        ros_node('state_publisher', 'robot_state_publisher', 'robot_state_publisher', [rsp_parameters])
        ros_node('motor', 'nav_car_control', 'dc_motor', params={
            'calibration_file': str(root / 'calibration/drive.json')})
        reports.append(measure('03_bridge_motor_tf', args.seconds))
        ros_node('filter', 'nav_car_perception', 'pointcloud_filter', [config / 'perception.yaml'])
        ros_node('scan_slice', 'pointcloud_to_laserscan', 'pointcloud_to_laserscan_node', params={
            'target_frame': 'base_link', 'transform_tolerance': '.3', 'min_height': '-.07', 'max_height': '.25',
            'angle_min': str(-math.pi), 'angle_max': str(math.pi), 'angle_increment': '.00872665',
            'scan_time': '.1', 'range_min': '.28', 'range_max': '20.0', 'use_inf': 'true'},
            remaps=['cloud_in:=/lidar_16/filtered_points', 'scan:=/scan_nav'])
        ros_node('open_loop', 'nav_car_control', 'open_loop_odometry',
                 params={'calibration_file': str(root / 'calibration/drive.json')})
        ros_node('ekf', 'nav_car_localization', 'core_ekf_node',
                 [config / 'core_ekf.yaml', config / 'core_ekf_sim.yaml'],
                 params={'sources.open_loop': 'true', 'sources.gnss': 'true'})
        reports.append(measure('04_filter_slice_ekf', args.seconds))
        ros_node('ndt', 'nav_car_ndt', 'ndt_node', [config / 'core_ndt.yaml'], params={
            'mode': 'localization', 'map_path': str(base) + '.pcd', 'grid_path': str(base),
            'map_voxel': '.10', 'ndt_resolution': '2.0', 'wait_for_initial_pose': 'true',
            'use_odometry': 'true', 'publish_map_tf': 'false', 'use_ekf_prediction': 'true'},
            remaps=['/lidar_16/points:=/lidar_16/filtered_points'])
        capture.start('bag', ['ros2', 'bag', 'record', '-o', str(output / 'bag'), '/clock', '/diagnostics',
            '/ndt/execution_time_ms', '/ndt/pose_with_covariance', '/ndt/health', '/ekf/odom', '/imu/data',
            '/scan_nav', '/plan', '/local_plan', '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel',
            '/tf', '/tf_static'])
        time.sleep(6)
        initial = capture.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        time.sleep(2)
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.pose.pose.position.x, message.pose.pose.position.y = 10.7, .4
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(.1), math.cos(.1)
        message.pose.covariance[0], message.pose.covariance[7], message.pose.covariance[35] = .25, .25, .1
        initialization_start = time.monotonic()
        initial.publish(message)
        capture.wait(lambda: capture.health == 'healthy', 150, 'NDT initial alignment')
        initialization_seconds = time.monotonic() - initialization_start
        reports.append(measure('05_ndt_tracking', args.seconds))
        ros_node('map', 'nav2_map_server', 'map_server', params={'yaml_filename': str(base) + '.yaml'})
        ros_node('map_lifecycle', 'nav2_lifecycle_manager', 'lifecycle_manager',
                 params={'autostart': 'true', 'node_names': '[map_server]'},
                 remaps=['__node:=lifecycle_manager_map'])
        capture.start('nav2', ['ros2', 'launch', 'nav_car_bringup', 'navigation.launch.py',
                               'use_sim_time:=true', 'autostart:=false'])
        ros_node('nav_initializer', 'nav_car_control', 'nav2_initializer')
        client = ActionClient(capture.node, NavigateToPose, '/navigate_to_pose')
        capture.wait(lambda: client.server_is_ready(), 70, 'Nav2 active')
        reports.append(measure('06_nav2_idle', args.seconds))
        if not args.skip_gui:
            capture.start('gui', ['env', 'QT_QPA_PLATFORM=xcb', 'gz', 'sim', '-g', '--gui-config',
                                  str(root / 'src/nav_car_gazebo/config/gui.config')])
            reports.append(measure('07_with_gui_idle', args.seconds))
        capture.start('rosbridge', ['ros2', 'run', 'rosbridge_server', 'rosbridge_websocket', '--port', '9093'])
        capture.start('web', ['python3', 'scripts/web_server.py', '--bind', '127.0.0.1', '--port', '8082'])
        suffix = '_no_gui' if args.skip_gui else ''
        reports.append(measure('08_web_servers_idle' + suffix, args.seconds))
        capture.start_websocket()
        capture.wait(capture.ws_connected.is_set, 40, 'websocket connection')
        reports.append(measure('08b_web_connected' + suffix, args.seconds))
        capture.run(['ros2', 'param', 'set', '/controller_server', 'FollowPath.desired_linear_vel', '.7'])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = 18.0
        goal.pose.pose.orientation.w = 1.0
        future = client.send_goal_async(goal)
        capture.wait(future.done, 15, 'goal acceptance')
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('Navigation goal rejected')
        result = handle.get_result_async()
        reports.append(measure('09_navigation_no_gui' if args.skip_gui else '09_navigation_gui', args.seconds))
        if not result.done():
            cancelled = handle.cancel_goal_async()
            capture.wait(cancelled.done, 10, 'cancel profiling goal')
            capture.wait(result.done, 10, 'navigation cancellation result')
        navigation_status = result.result().status
        if not args.skip_gui:
            capture.stop('gui')
            reports.append(measure('10_gui_removed_idle', args.seconds))
        report = {'initialization_wall_seconds': initialization_seconds,
                  'navigation_status': navigation_status, 'stages': reports,
                  'gui_measured': not args.skip_gui,
                  'method': 'Sequential additive stages; 4s settling then fixed wall-time windows. CPU 100%=one logical core. Receive latency is observer arrival difference for equal source timestamps, not pure callback execution. No real hardware processes touched.'}
        (output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
        print(f'Completed: {output / "summary.json"}', flush=True)
    finally:
        capture.cleanup()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
