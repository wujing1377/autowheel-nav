import argparse
from collections import Counter
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import SetBool

from simulation_reference import SimulationReference, stamp_seconds, wrap, yaw_of


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '64' or os.environ.get('GZ_PARTITION') != 'nav-car-hand-push-e2e':
        parser.error('requires ROS_DOMAIN_ID=64 GZ_PARTITION=nav-car-hand-push-e2e')
    root = Path(__file__).resolve().parent.parent
    output = args.output or root / 'log/workflow_e2e' / ('hand-push-' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    output = output.resolve()
    if not output.is_relative_to(root):
        parser.error('output must be inside the project')
    output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    os.environ['NAV_CAR_KINEMATIC'] = '0'
    rclpy.init()
    node = rclpy.create_node('hand_push_e2e', parameter_overrides=[Parameter('use_sim_time', value=True)])
    push = node.create_publisher(Twist, '/vehicle/push_cmd', 10)
    raw_push = node.create_publisher(Twist, '/hand_push', 10)
    pwm = node.create_publisher(Twist, '/pwm', 10)
    truth_pub = node.create_publisher(PoseStamped, '/workflow/ground_truth', 10)
    event_pub = node.create_publisher(String, '/workflow/events', 10)
    clients = {name: node.create_client(SetBool, topic) for name, topic in
               [('coast', '/vehicle/coast'), ('stop', '/vehicle/stop'), ('freeze', '/ndt/freeze_map')]}
    seen = {'keyframes': 0, 'health': 'waiting', 'enabled': False, 'motor': '', 'pose': None}
    imu_samples, pose_samples, health_samples = [], [], []
    subscriptions = []
    for topic, kind, key in [('/ndt/keyframes', Int32, 'keyframes'), ('/ndt/health', String, 'health'),
                             ('/vehicle/hand_push_enabled', Bool, 'enabled'), ('/vehicle/motor_state', String, 'motor')]:
        subscriptions.append(node.create_subscription(kind, topic,
            lambda message, key=key: seen.__setitem__(key, message.data), 10))
    def imu(message):
        imu_samples.append((stamp_seconds(message.header.stamp), message.angular_velocity.z))
    def pose(message):
        seen['pose'] = message
        pose_samples.append((stamp_seconds(message.header.stamp), message.pose.pose.position.x,
                             message.pose.pose.position.y, yaw_of(message.pose.pose.orientation)))
    subscriptions.append(node.create_subscription(Imu, '/imu/data', imu, qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance', pose, 10))
    subscriptions.append(node.create_subscription(String, '/ndt/health',
        lambda message: health_samples.append((node.get_clock().now().nanoseconds / 1e9, message.data)), 10))
    processes, logs, events = [], [], []
    reference = None
    result = {'passed': False, 'output': str(output), 'truth_role': 'offline scoring only; no pose initialization or sensor injection'}
    stopped = False
    def interrupt(signum, frame):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    def start(command, name):
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
    def check():
        if stopped or any(process.poll() is not None for process in processes):
            raise RuntimeError('interrupted or a capture component exited')
    def wait(condition, timeout, label):
        deadline = time.monotonic() + timeout
        while not condition():
            check()
            if time.monotonic() >= deadline:
                details = {key: value for key, value in seen.items() if key != 'pose'}
                details.update(pose_count=len(pose_samples), imu_count=len(imu_samples),
                               truth=reference.latest() if reference else None,
                               reference_exit=reference.process.poll() if reference else None)
                raise RuntimeError('timeout: ' + label + '; ' + json.dumps(details))
            rclpy.spin_once(node, timeout_sec=.01)
    def service(name, value):
        client = clients[name]
        wait(client.service_is_ready, 20, name + ' service')
        request = SetBool.Request()
        request.data = value
        future = client.call_async(request)
        wait(future.done, 15, name + ' response')
        response = future.result()
        if not response.success:
            raise RuntimeError(name + ': ' + response.message)
    def phase(name, duration, linear=0., angular=0., command='push'):
        begin = node.get_clock().now().nanoseconds / 1e9
        event = {'phase': name, 'begin': begin, 'duration': duration, 'linear': linear,
                 'angular': angular, 'command': command, 'keyframes_before': seen['keyframes']}
        events.append(event)
        event_pub.publish(String(data=json.dumps(event)))
        print(json.dumps(event), flush=True)
        deadline = time.monotonic() + 120
        last_command = last_truth = 0.
        while node.get_clock().now().nanoseconds / 1e9 - begin < duration:
            check()
            now = time.monotonic()
            if now > deadline:
                raise RuntimeError('phase simulation time stalled: ' + name)
            if now - last_command >= .02:
                message = Twist()
                message.linear.x, message.angular.z = linear, angular
                {'push': push, 'raw_push': raw_push, 'pwm': pwm}[command].publish(message)
                last_command = now
            sample = reference.latest()
            if sample and sample[0] > last_truth:
                message = PoseStamped()
                message.header.frame_id = 'world'
                message.header.stamp.sec = int(sample[0])
                message.header.stamp.nanosec = int((sample[0] - int(sample[0])) * 1e9)
                message.pose.position.x, message.pose.position.y = map(float, sample[1:3])
                message.pose.orientation.z, message.pose.orientation.w = math.sin(sample[3] / 2), math.cos(sample[3] / 2)
                truth_pub.publish(message)
                last_truth = sample[0]
            rclpy.spin_once(node, timeout_sec=.005)
        event['end'] = node.get_clock().now().nanoseconds / 1e9
        event['keyframes_after'] = seen['keyframes']
        event['enabled'] = seen['enabled']
    try:
        print('Output: ' + str(output), flush=True)
        start(['ros2', 'launch', 'nav_car_bringup', 'bringup.launch.py', 'mode:=calibration',
               'use_nav:=false', 'use_rviz:=false', 'gazebo_gui:=false', 'use_octomap:=true',
               'use_map_server:=false', 'autosave_interval:=0.0', 'spawn_x:=24.0', 'spawn_y:=3.0',
               'spawn_yaw:=0.0', 'map_path:=' + str(output / 'unused-session.pcd'),
               'grid_path:=' + str(output / 'unused-session'), 'grid_yaml:=' + str(output / 'unused-session.yaml')], 'launch')
        reference = SimulationReference()
        wait(lambda: seen['pose'] is not None and seen['health'] == 'healthy' and
             reference.latest() is not None and len(imu_samples) > 10, 100, 'sensors and local map seed')
        topics = ['/clock', '/imu/data', '/lidar_16/filtered_points', '/ndt/pose_with_covariance',
                  '/ndt/health', '/ndt/keyframes', '/ndt/map_state', '/ekf/pose_with_covariance', '/odom',
                  '/diagnostics', '/tf', '/tf_static', '/vehicle/push_cmd', '/hand_push',
                  '/vehicle/hand_push_enabled', '/vehicle/motor_state', '/vehicle/stop_latched',
                  '/pwm', '/duty/left', '/duty/right', '/brake/left', '/brake/right',
                  '/workflow/ground_truth', '/workflow/events']
        start(['ros2', 'bag', 'record', '-o', str(output / 'bag'), '-s', 'mcap', '--use-sim-time',
               '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast', '--topics', *topics], 'recorder')
        phase('stationary', 2., command='pwm')
        phase('disabled_push', 2., .45, command='raw_push')
        service('coast', True)
        wait(lambda: seen['enabled'], 10, 'hand push enabled')
        phase('forward_push', 6., .45)
        phase('released_push', 1.5)
        phase('reverse_push', 6., -.45)
        phase('released_reverse', 1.5)
        phase('left_push', 2., 0., .3)
        phase('right_push', 2., 0., -.3)
        phase('released_turn', 1.5)
        if seen['keyframes'] < 3:
            raise RuntimeError('hand push did not create enough local-map keyframes')
        service('freeze', True)
        frozen_keyframes = seen['keyframes']
        phase('push_before_emergency', 2., .45)
        service('stop', True)
        wait(lambda: not seen['enabled'], 10, 'emergency disables kinematic push')
        phase('emergency_rejects_push', 2., .45, command='raw_push')
        service('stop', False)
        service('coast', False)
        phase('dynamic_pwm', 4., .35, command='pwm')
        phase('dynamic_brake', 2., command='pwm')
        with reference.lock:
            truth_samples = list(reference.samples)
        phase_results = {}
        for event in events:
            selected = [row for row in truth_samples if event['begin'] + min(1., event['duration'] / 2) <= row[0] <= event['end']]
            velocities = []
            for before, after in zip(selected, selected[1:]):
                dt = after[0] - before[0]
                if not .001 < dt < .15:
                    continue
                yaw = before[3] + .5 * wrap(after[3] - before[3])
                velocities.append(((math.cos(yaw) * (after[1] - before[1]) +
                                    math.sin(yaw) * (after[2] - before[2])) / dt,
                                   wrap(after[3] - before[3]) / dt))
            if len(velocities) < 5:
                raise RuntimeError('insufficient scoring samples: ' + event['phase'])
            phase_results[event['phase']] = {
                'samples': len(velocities), 'body_v_mps': statistics.median(x[0] for x in velocities),
                'body_w_radps': statistics.median(x[1] for x in velocities),
                'imu_w_radps': statistics.median(x[1] for x in imu_samples if event['begin'] + 1. <= x[0] <= event['end']),
                'keyframes': event['keyframes_after'], 'push_enabled': event['enabled']}
        for name in ('stationary', 'disabled_push', 'released_push', 'released_reverse', 'released_turn',
                     'emergency_rejects_push', 'dynamic_brake'):
            assert abs(phase_results[name]['body_v_mps']) < .03, (name, phase_results[name])
            assert abs(phase_results[name]['body_w_radps']) < .04, (name, phase_results[name])
        for name, expected in [('forward_push', .45), ('reverse_push', -.45)]:
            assert abs(phase_results[name]['body_v_mps'] - expected) < .06, (name, phase_results[name])
        for name, expected in [('left_push', .3), ('right_push', -.3)]:
            assert abs(phase_results[name]['body_w_radps'] - expected) < .04, (name, phase_results[name])
            assert abs(phase_results[name]['imu_w_radps'] - expected) < .04, (name, phase_results[name])
        assert phase_results['dynamic_pwm']['body_v_mps'] > .15, phase_results['dynamic_pwm']
        assert seen['keyframes'] == frozen_keyframes, (seen['keyframes'], frozen_keyframes)
        errors = []
        for t, x, y, yaw in pose_samples:
            ref = reference.at(t)
            if ref:
                errors.append(math.hypot(x - (ref[1] - 24.), y - (ref[2] - 3.)))
        if len(errors) < 30:
            raise RuntimeError('insufficient NDT/truth timestamp pairs')
        result.update(phases=phase_results, frozen_keyframes=frozen_keyframes,
                      health_counts=dict(Counter(value for _, value in health_samples)),
                      ndt_position_rms_m=math.sqrt(sum(x * x for x in errors) / len(errors)),
                      ndt_position_max_m=max(errors), ndt_pairs=len(errors))
        assert result['ndt_position_rms_m'] < .25, result
        result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        pwm.publish(Twist())
        push.publish(Twist())
        raw_push.publish(Twist())
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=65)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=15)
        if reference:
            reference.close()
        (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
        (output / 'events.json').write_text(json.dumps(events, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
