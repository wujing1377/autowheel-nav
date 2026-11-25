import argparse
import json
import math
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from std_msgs.msg import String

from simulation_reference import SimulationReference

TOPICS = ['/clock', '/tf', '/tf_static', '/initialpose', '/goal_pose', '/web/goal_pose',
          '/lidar_16/points', '/lidar_16/filtered_points', '/scan_nav', '/scan_left', '/scan_right',
          '/imu/data', '/gnss/fix', '/odom', '/open_loop/twist',
          '/ekf/odom', '/ekf/pose_with_covariance', '/ekf/twist_with_covariance',
          '/ndt/nearest_voxel_transformation_likelihood', '/ndt/pose_with_covariance', '/ndt/health',
          '/ndt/transform_probability', '/ndt/correction_distance', '/ndt/iterations',
          '/ndt/execution_time_ms', '/ndt/debug_markers', '/diagnostics',
          '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/pwm', '/joint_states',
          '/duty/left', '/duty/right', '/brake/left', '/brake/right',
          '/vehicle/motor_state', '/vehicle/stop_latched', '/plan', '/local_plan',
          '/collision_monitor_state', '/is_rotating_to_heading', '/speed_limit',
          '/navigate_to_pose/_action/status', '/navigate_to_pose/_action/feedback',
          '/web/navigation_status', '/e2e/ground_truth', '/e2e/events', '/parameter_events', '/rosout']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--duration', type=float, default=600)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'bag').exists():
        parser.error('output bag already exists; select a new directory')
    rclpy.init()
    node = rclpy.create_node('navigation_e2e', parameter_overrides=[Parameter('use_sim_time', value=True)])
    reference = SimulationReference()
    truth_pub = node.create_publisher(PoseStamped, '/e2e/ground_truth', 20)
    events_pub = node.create_publisher(String, '/e2e/events', 10)
    events = []
    published_stamp = [None]
    last_health = [None]
    statuses = {}
    running = [True]

    def stop(signum, frame):
        running[0] = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    def event(kind, **values):
        entry = {'event': kind, 'sim_time': node.get_clock().now().nanoseconds / 1e9, **values}
        events.append(entry)
        events_pub.publish(String(data=json.dumps(entry)))
        print(json.dumps(entry), flush=True)

    def pose_event(kind, msg):
        p = msg.pose.pose if kind == 'initialpose' else msg.pose
        q = p.orientation
        event(kind, x=p.position.x, y=p.position.y,
              yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
              frame=msg.header.frame_id)

    def health(msg):
        if msg.data != last_health[0]:
            last_health[0] = msg.data
            event('health', state=msg.data)

    def status(msg):
        for item in msg.status_list:
            goal_id = bytes(item.goal_info.goal_id.uuid).hex()
            if statuses.get(goal_id) != item.status:
                statuses[goal_id] = item.status
                event('action_status', goal_id=goal_id, status=item.status)

    node.create_subscription(PoseWithCovarianceStamped, '/initialpose', lambda msg: pose_event('initialpose', msg), 10)
    node.create_subscription(PoseStamped, '/goal_pose', lambda msg: pose_event('goal', msg), 10)
    node.create_subscription(PoseStamped, '/web/goal_pose', lambda msg: pose_event('goal', msg), 10)
    node.create_subscription(String, '/ndt/health', health, 10)
    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status, 10)

    def truth():
        sample = reference.latest()
        if sample is None or sample[0] == published_stamp[0]:
            return
        published_stamp[0] = sample[0]
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp.sec = int(sample[0])
        msg.header.stamp.nanosec = int((sample[0] - int(sample[0])) * 1e9)
        msg.pose.position.x, msg.pose.position.y = map(float, sample[1:3])
        msg.pose.orientation.z = math.sin(sample[3] / 2)
        msg.pose.orientation.w = math.cos(sample[3] / 2)
        truth_pub.publish(msg)

    node.create_timer(0.05, truth)
    recorder_log = (output / 'recorder.log').open('w')
    recorder = subprocess.Popen(
        ['ros2', 'bag', 'record', '-o', str(output / 'bag'), '-s', 'mcap',
         '--use-sim-time', '--include-hidden-topics', '--disable-keyboard-controls',
         '--storage-preset-profile', 'zstd_fast', '--topics', *TOPICS],
        stdout=recorder_log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic() + args.duration
        print('Recording web E2E; set a rough initial pose and navigation goal in the dashboard.', flush=True)
        while running[0] and time.monotonic() < deadline:
            if recorder.poll() is not None:
                raise RuntimeError(f'bag recorder exited {recorder.returncode}')
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        recorder.send_signal(signal.SIGINT)
        try:
            recorder.wait(timeout=20)
        except subprocess.TimeoutExpired:
            recorder.terminate()
            recorder.wait(timeout=10)
        recorder_log.close()
        (output / 'events.json').write_text(json.dumps(events, indent=2) + '\n')
        reference.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if recorder.returncode == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
