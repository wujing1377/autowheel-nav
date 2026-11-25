import argparse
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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistWithCovarianceStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

from nav_car_control.drive_calibrator import DriveCalibrator
from nav_car_control.open_loop_odometry import OpenLoopOdometry
from simulation_reference import SimulationReference, stamp_seconds, wrap


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '65' or os.environ.get('GZ_PARTITION') != 'nav-car-wheel-calibration-e2e':
        parser.error('requires ROS_DOMAIN_ID=65 GZ_PARTITION=nav-car-wheel-calibration-e2e')
    root = Path(__file__).resolve().parents[1]
    output = (args.output or root / 'log/workflow_e2e' / ('wheel-calibration-' + datetime.now().strftime('%Y%m%d-%H%M%S'))).resolve()
    if not output.is_relative_to(root):
        parser.error('output must be inside the project')
    output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    os.environ['NAV_CAR_KINEMATIC'] = '0'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true', '-p', 'auto_push:=true',
                    '-p', 'auto_start:=true', '-p', 'exit_on_done:=false',
                    '-p', 'output_path:=' + str(output / 'drive.json'),
                    '-p', 'calibration_file:=' + str(output / 'drive.json')])
    observer = rclpy.create_node('wheel_calibration_e2e', parameter_overrides=[Parameter('use_sim_time', value=True)])
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    pwm = observer.create_publisher(Twist, '/pwm', 10)
    truth_pub = observer.create_publisher(PoseStamped, '/workflow/ground_truth', 10)
    event_pub = observer.create_publisher(String, '/workflow/events', 10)
    poses, speeds = [], []
    observer.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance', poses.append, 10)
    observer.create_subscription(TwistWithCovarianceStamped, '/open_loop/twist',
        lambda msg: speeds.append((stamp_seconds(msg.header.stamp), msg.twist.twist.linear.x)), 10)
    processes, logs, events = [], [], []
    reference = calibrator = open_loop = None
    interrupted = False
    result = {'passed': False, 'output': str(output), 'truth_role': 'offline scoring only; no truth initialization or feedback'}

    def interrupt(signum, frame):
        nonlocal interrupted
        interrupted = True
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    def start(command, name):
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)

    def spin():
        if interrupted or any(process.poll() is not None for process in processes):
            raise RuntimeError('interrupted or capture component exited')
        executor.spin_once(timeout_sec=.002)
        if reference:
            row = reference.latest()
            if row:
                message = PoseStamped()
                message.header.frame_id = 'world'
                message.header.stamp.sec = int(row[0])
                message.header.stamp.nanosec = int((row[0] - int(row[0])) * 1e9)
                message.pose.position.x, message.pose.position.y = map(float, row[1:3])
                message.pose.orientation.z, message.pose.orientation.w = math.sin(row[3] / 2), math.cos(row[3] / 2)
                if row[0] > spin.last_truth:
                    truth_pub.publish(message)
                    spin.last_truth = row[0]
    spin.last_truth = 0.0

    def wait(condition, timeout, label):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                result['startup_diagnostics'] = {
                    'pose_count': len(poses), 'sim_time_s': sim_time(),
                    'nodes': observer.get_node_names(),
                    'ndt_publishers': observer.count_publishers('/ndt/pose_with_covariance'),
                    'topics': observer.get_topic_names_and_types()}
                raise RuntimeError('timeout: ' + label)
            spin()

    def sim_time():
        return observer.get_clock().now().nanoseconds / 1e9

    def event(name):
        row = {'phase': name, 'time_s': sim_time()}
        events.append(row)
        event_pub.publish(String(data=json.dumps(row)))
        print(json.dumps(row), flush=True)

    def phase(name, duty, duration):
        event(name)
        begin = sim_time()
        deadline = time.monotonic() + 100
        last_command = 0.0
        while sim_time() - begin < duration:
            if time.monotonic() >= deadline:
                raise RuntimeError('simulation stalled: ' + name)
            if time.monotonic() - last_command >= .02:
                message = Twist()
                message.linear.x = float(duty)
                pwm.publish(message)
                last_command = time.monotonic()
            spin()
        return begin + 2.0, sim_time()

    def body_motion(begin, end):
        with reference.lock:
            rows = [row for row in reference.samples if begin <= row[0] <= end]
        values = []
        for a, b in zip(rows, rows[1:]):
            dt = b[0] - a[0]
            if .001 < dt < .15:
                yaw = a[3] + .5 * wrap(b[3] - a[3])
                values.append(((math.cos(yaw) * (b[1] - a[1]) + math.sin(yaw) * (b[2] - a[2])) / dt,
                               wrap(b[3] - a[3]) / dt))
        if len(values) < 5:
            raise RuntimeError('insufficient offline motion samples')
        return statistics.median(row[0] for row in values), statistics.median(row[1] for row in values)

    try:
        print('Output: ' + str(output), flush=True)
        start(['ros2', 'launch', 'nav_car_bringup', 'bringup.launch.py', 'mode:=calibration',
               'use_nav:=false', 'use_rviz:=false', 'gazebo_gui:=false', 'use_octomap:=true',
               'use_map_server:=false', 'autosave_interval:=0.0', 'spawn_x:=24.0', 'spawn_y:=3.0', 'spawn_yaw:=0.0',
               'map_path:=' + str(output / 'local.pcd'), 'grid_path:=' + str(output / 'local'),
               'grid_yaml:=' + str(output / 'local.yaml')], 'launch')
        wait(lambda: len(poses) > 5, 100, 'local map seed')
        reference = SimulationReference()
        wait(lambda: reference.latest() is not None, 15, 'offline reference')
        topics = ['/clock', '/imu/data', '/lidar_16/filtered_points', '/ndt/pose_with_covariance',
                  '/ndt/health', '/ndt/keyframes', '/ndt/map_state', '/ekf/pose_with_covariance',
                  '/ekf/odom', '/odom', '/diagnostics', '/tf', '/tf_static', '/vehicle/push_cmd', '/hand_push',
                  '/vehicle/hand_push_enabled', '/vehicle/motor_state', '/vehicle/stop_latched',
                  '/vehicle/calibration_state', '/pwm', '/duty/left', '/duty/right', '/brake/left', '/brake/right',
                  '/open_loop/twist', '/workflow/ground_truth', '/workflow/events']
        start(['ros2', 'bag', 'record', '-o', str(output / 'bag'), '-s', 'mcap', '--use-sim-time',
               '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast', '--topics', *topics], 'recorder')
        calibrator = DriveCalibrator()
        executor.add_node(calibrator)
        deadline = time.monotonic() + 600
        previous = None
        frozen_keyframes = None
        while calibrator.state != 'done':
            if time.monotonic() >= deadline:
                raise RuntimeError('calibration timed out: ' + calibrator.state)
            if (calibrator.state, calibrator.step_index) != previous:
                previous = calibrator.state, calibrator.step_index
                event('calibration:' + calibrator.state + ':' + str(calibrator.step_index))
            if calibrator.state == 'static' and frozen_keyframes is None:
                frozen_keyframes = calibrator.ndt_keyframes
            spin()
        if calibrator.exit_code:
            raise RuntimeError(calibrator.hint)
        assert frozen_keyframes is not None and frozen_keyframes >= 3
        assert calibrator.ndt_keyframes == frozen_keyframes
        assert len(calibrator.samples) == 24
        assert len(speeds) == 0, 'open-loop feedback was active during calibration'
        document = json.loads((output / 'drive.json').read_text())
        assert document['version'] == 3
        comparisons = []
        for sample in document['samples']:
            v, w = body_motion(sample['measurement_begin_s'], sample['measurement_end_s'])
            comparisons.append({'kind': sample['kind'], 'duty': sample['duty'], 'truth_v_mps': v,
                                'estimated_v_mps': sample['body_speed_mps'], 'truth_w_radps': w,
                                'estimated_w_radps': sample['body_yaw_rate_radps'],
                                'v_error_mps': sample['body_speed_mps'] - v,
                                'w_error_radps': sample['body_yaw_rate_radps'] - w})
        result.update(calibration_comparisons=comparisons, frozen_keyframes=frozen_keyframes,
                      imu_accel_bias_mps2=document['imu_static_bias_mps2'],
                      imu_gyro_bias_radps=document['imu_static_gyro_bias_radps'])
        assert max(abs(row['v_error_mps']) for row in comparisons) < .10, comparisons
        assert max(abs(row['w_error_radps']) for row in comparisons) < .12, comparisons
        executor.remove_node(calibrator)
        calibrator.destroy_node()
        calibrator = None
        open_loop = OpenLoopOdometry()
        executor.add_node(open_loop)
        validation = []
        for name, duty in [('open_loop_forward', .35), ('open_loop_reverse', -.35)]:
            begin, end = phase(name, duty, 6.0)
            truth_v, _ = body_motion(begin, end)
            values = [value for stamp, value in speeds if begin <= stamp <= end]
            if len(values) < 20:
                raise RuntimeError('missing open-loop output')
            estimated_v = statistics.median(values)
            validation.append({'phase': name, 'truth_v_mps': truth_v, 'open_loop_v_mps': estimated_v,
                               'error_mps': estimated_v - truth_v})
            phase(name + '_brake', 0.0, 3.0)
        result['open_loop_validation'] = validation
        assert max(abs(row['error_mps']) for row in validation) < .10, validation
        result['passed'] = True
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        if calibrator:
            calibrator.stop()
        pwm.publish(Twist())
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
        for node in (calibrator, open_loop, observer):
            if node:
                executor.remove_node(node)
                node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
