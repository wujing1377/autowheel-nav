import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String

from simulation_reference import SimulationReference, wrap

TOPICS = ['/clock', '/tf', '/tf_static', '/imu/data', '/gnss/fix', '/joint_states',
          '/pwm', '/cmd_vel', '/duty/left', '/duty/right', '/brake/left', '/brake/right',
          '/vehicle/motor_state', '/open_loop/twist', '/odom', '/ekf/odom',
          '/ekf/pose_with_covariance', '/ekf/twist_with_covariance', '/diagnostics',
          '/test/reference_initial_pose', '/test/ground_truth', '/test/events', '/rosout']
PHASES = [('stationary', 3.0, 0.0, 0.0), ('forward', 6.0, 0.3, 0.0),
          ('brake', 2.0, 0.0, 0.0), ('reverse', 6.0, -0.3, 0.0),
          ('brake', 2.0, 0.0, 0.0), ('left', 3.0, 0.0, 0.3),
          ('brake', 2.0, 0.0, 0.0), ('right', 3.0, 0.0, -0.3),
          ('settle', 3.0, 0.0, 0.0)]


def child_setup():
    signal.signal(signal.SIGINT, signal.SIG_DFL)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--calibration', type=Path)
    args = parser.parse_args()
    if args.calibration:
        if not args.calibration.is_file():
            parser.error('calibration file does not exist')
        os.environ['NAV_CAR_TEST_CALIBRATION'] = str(args.calibration.resolve())
    if os.environ.get('ROS_DOMAIN_ID') != '46' or os.environ.get('GZ_PARTITION') != 'nav-car-ekf-axis-test':
        parser.error('requires isolated ROS_DOMAIN_ID=46 and GZ_PARTITION=nav-car-ekf-axis-test')
    root = Path(__file__).resolve().parent.parent
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ.pop('NAV_CAR_KINEMATIC', None)
    rclpy.init()
    node = rclpy.create_node('ekf_axis_capture', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pwm = node.create_publisher(Twist, '/pwm', 10)
    init_pub = node.create_publisher(PoseWithCovarianceStamped, '/test/reference_initial_pose', 10)
    truth_pub = node.create_publisher(PoseStamped, '/test/ground_truth', 20)
    event_pub = node.create_publisher(String, '/test/events', 10)
    seen = set()
    node.create_subscription(Imu, '/imu/data', lambda m: seen.add('imu'), qos_profile_sensor_data)
    node.create_subscription(NavSatFix, '/gnss/fix', lambda m: seen.add('gnss'), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/ekf/odom', lambda m: seen.add('ekf'), 10)
    events = []
    processes = []
    logs = []
    reference = None
    stopped = [False]
    signal.signal(signal.SIGTERM, lambda s, f: stopped.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda s, f: stopped.__setitem__(0, True))

    def start(command, name):
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, preexec_fn=child_setup)
        processes.append(process)
        return process

    def event(name, **values):
        entry = {'phase': name, 'sim_time': node.get_clock().now().nanoseconds / 1e9, **values}
        events.append(entry)
        event_pub.publish(String(data=json.dumps(entry)))
        print(json.dumps(entry), flush=True)

    previous = [None]

    def truth():
        sample = reference.latest() if reference else None
        if not sample or sample[0] == previous[0]:
            return
        previous[0] = sample[0]
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp.sec = int(sample[0])
        msg.header.stamp.nanosec = round((sample[0] - int(sample[0])) * 1e9)
        if msg.header.stamp.nanosec == 1000000000:
            msg.header.stamp.sec += 1
            msg.header.stamp.nanosec = 0
        msg.pose.position.x, msg.pose.position.y = map(float, sample[1:3])
        msg.pose.orientation.z = math.sin(sample[3] / 2)
        msg.pose.orientation.w = math.cos(sample[3] / 2)
        truth_pub.publish(msg)

    node.create_timer(0.02, truth)

    def spin_for(duration, linear=0.0, angular=0.0):
        begin = node.get_clock().now().nanoseconds / 1e9
        deadline = time.monotonic() + 180
        while node.get_clock().now().nanoseconds / 1e9 - begin < duration:
            if stopped[0] or time.monotonic() > deadline:
                raise RuntimeError('capture interrupted or simulation time stalled')
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('launch or recorder exited unexpectedly')
            msg = Twist()
            msg.linear.x, msg.angular.z = linear, angular
            pwm.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.005)
            time.sleep(0.015)

    try:
        start(['ros2', 'launch', str(root / 'scripts/ekf_axis_test.launch.py')], 'launch')
        reference = SimulationReference()
        deadline = time.monotonic() + 100
        while not {'imu', 'gnss'}.issubset(seen) or reference.latest() is None or init_pub.get_subscription_count() == 0:
            if stopped[0] or time.monotonic() > deadline:
                raise RuntimeError('simulation sensors or EKF initializer not ready: ' + str(seen))
            rclpy.spin_once(node, timeout_sec=0.05)
        start(['ros2', 'bag', 'record', '-o', str(output / 'bag'), '-s', 'mcap',
               '--use-sim-time', '--include-hidden-topics', '--disable-keyboard-controls',
               '--storage-preset-profile', 'zstd_fast', '--topics', *TOPICS], 'recorder')
        spin_for(2.0)
        sample = reference.latest()
        angle = 1.5708
        dx, dy = sample[1] - 24.0, sample[2] - 6.0
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = math.cos(angle) * dx + math.sin(angle) * dy
        msg.pose.pose.position.y = -math.sin(angle) * dx + math.cos(angle) * dy
        heading = wrap(sample[3] - angle)
        msg.pose.pose.orientation.z = math.sin(heading / 2)
        msg.pose.pose.orientation.w = math.cos(heading / 2)
        for index in (0, 7, 35):
            msg.pose.covariance[index] = 0.01
        init_pub.publish(msg)
        event('initialization', mode='one_truth_pose_only', x=msg.pose.pose.position.x,
              y=msg.pose.pose.position.y, yaw=heading)
        spin_for(1.0)
        if 'ekf' not in seen:
            raise RuntimeError('EKF did not initialize')
        for name, duration, linear, angular in PHASES:
            event(name, duration=duration, pwm_linear=linear, pwm_angular=angular)
            spin_for(duration, linear, angular)
        event('complete')
    finally:
        pwm.publish(Twist())
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=15)
        if reference:
            reference.close()
        (output / 'events.json').write_text(json.dumps(events, indent=2) + '\n')
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
