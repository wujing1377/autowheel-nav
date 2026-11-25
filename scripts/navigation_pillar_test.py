import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--scenario', choices=['pillar', 'center'], default='pillar')
    args = parser.parse_args()
    domain, partition = ('50', 'nav-car-center-test') if args.scenario == 'center' else ('49', 'nav-car-pillar-test')
    if os.environ.get('ROS_DOMAIN_ID') != domain or os.environ.get('GZ_PARTITION') != partition:
        parser.error(f'requires isolated ROS_DOMAIN_ID={domain} and GZ_PARTITION={partition}')
    root = Path(__file__).resolve().parent.parent
    output = root / args.output
    if output.exists():
        parser.error('output must not already exist')
    output.mkdir(parents=True)
    base = root / 'log/mapping_runs/rear-axle-20261117/campus'
    processes = []
    logs = []
    result = {'passed': False, 'pillar_world': [7.0, 15.55], 'pillar_radius_m': 0.16,
              'spawn_world': [5.6, 15.65, 0.0], 'rough_initial_map': [10.35, 18.8, -1.3707963267948966],
              'goals_map': [[9.65, 15.2, -math.pi / 2], [9.65, 18.4, math.pi / 2]],
              'kinematic_bypass': False, 'truth_used_as_input': False}
    result['scenario'] = args.scenario
    if args.scenario == 'center':
        result.pop('pillar_world')
        result.pop('pillar_radius_m')
        result.update(obstacle_world=[24.0, 20.0], obstacle_radius_m=2.70,
                      spawn_world=[24.0, 16.0, math.pi / 2],
                      rough_initial_map=[10.7, 0.4, 0.2],
                      goals_map=[[18.0, 0.0, 0.0], [10.0, 0.0, math.pi]])

    def reset_signals():
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    def start(name, command):
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, preexec_fn=reset_signals)
        processes.append(process)
        return process

    def stop(process):
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=25)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                pass
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    rclpy.init()
    node = rclpy.create_node('pillar_acceptance', parameter_overrides=[Parameter('use_sim_time', value=True)])
    health = [None]
    statuses = {}
    web_status = [None]
    node.create_subscription(String, '/ndt/health', lambda m: health.__setitem__(0, m.data), 10)
    node.create_subscription(String, '/web/navigation_status', lambda m: web_status.__setitem__(0, m.data), 10)

    def status(msg):
        for item in msg.status_list:
            key = bytes(item.goal_info.goal_id.uuid).hex()
            if statuses.get(key) not in (4, 5, 6):
                statuses[key] = item.status

    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', status, 10)
    initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    goal_pub = node.create_publisher(PoseStamped, '/web/goal_pose', 10)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    def wait(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError(f'{label} timed out; health={health[0]}, web={web_status[0]}')
            if any(p.poll() is not None for p in processes):
                raise RuntimeError(f'{label}: a child process exited')
            rclpy.spin_once(node, timeout_sec=0.05)

    recorder = None
    try:
        os.environ['ROS_LOG_DIR'] = str(output / 'ros')
        os.environ['NAV_CAR_KINEMATIC'] = '0'
        start('navigation', ['ros2', 'launch', 'nav_car_bringup', 'bringup.launch.py',
                            'mode:=localization', 'use_nav:=true', 'use_octomap:=false',
                            'use_map_server:=true', 'gazebo_gui:=false', 'use_rviz:=false',
                            f'spawn_x:={result["spawn_world"][0]}',
                            f'spawn_y:={result["spawn_world"][1]}',
                            f'spawn_yaw:={result["spawn_world"][2]}',
                            f'map_path:={base}.pcd', f'grid_path:={base}', f'grid_yaml:={base}.yaml',
                            f'calibration:={root / "calibration/drive.json"}'])
        start('web_navigation', ['ros2', 'run', 'nav_car_control', 'web_navigation',
                                 '--ros-args', '-p', 'use_sim_time:=true'])
        recorder = start('capture', ['python3', str(root / 'scripts/navigation_e2e.py'),
                                    str(output / 'capture'), '--duration', '1200'])
        wait(lambda: node.get_clock().now().nanoseconds > 0 and health[0] is not None and
             initial_pub.get_subscription_count() >= 2, 120, 'simulation startup')
        ready_at = time.monotonic() + 4
        wait(lambda: time.monotonic() >= ready_at, 10, 'recorder startup')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = result['rough_initial_map'][:2]
        angle = result['rough_initial_map'][2]
        msg.pose.pose.orientation.z = math.sin(angle / 2)
        msg.pose.pose.orientation.w = math.cos(angle / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853891945200942
        result['initial_submit_sim_s'] = node.get_clock().now().nanoseconds / 1e9
        initial_pub.publish(msg)
        print('Submitted deliberately offset initial pose', flush=True)
        wait(lambda: health[0] == 'healthy' and client.server_is_ready() and
             goal_pub.get_subscription_count() >= 2, 300, 'initialization and Nav2 activation')
        from lifecycle_msgs.srv import GetState
        lifecycle = node.create_client(GetState, '/bt_navigator/get_state')
        wait(lifecycle.service_is_ready, 60, 'Nav2 lifecycle service')
        deadline = time.monotonic() + 120
        while True:
            future = lifecycle.call_async(GetState.Request())
            wait(future.done, 20, 'Nav2 lifecycle response')
            if future.result().current_state.id == 3:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Nav2 did not reach ACTIVE lifecycle state')
            until = time.monotonic() + 0.5
            wait(lambda: time.monotonic() >= until, 5, 'Nav2 activation wait')
        result['ready_sim_s'] = node.get_clock().now().nanoseconds / 1e9
        result['actions'] = []
        for coordinates in result['goals_map']:
            before = set(statuses)
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = coordinates[:2]
            msg.pose.orientation.z = math.sin(coordinates[2] / 2)
            msg.pose.orientation.w = math.cos(coordinates[2] / 2)
            submitted = node.get_clock().now().nanoseconds / 1e9
            goal_pub.publish(msg)
            print(f'Submitted pillar-crossing goal {coordinates}', flush=True)
            wait(lambda: bool(set(statuses) - before), 25, 'goal acceptance')
            goal_id = next(iter(set(statuses) - before))
            wait(lambda: statuses[goal_id] in (4, 5, 6), 300, 'navigation result')
            action = {'goal_id': goal_id, 'status': statuses[goal_id], 'goal': coordinates,
                      'submitted_sim_s': submitted, 'finished_sim_s': node.get_clock().now().nanoseconds / 1e9}
            result['actions'].append(action)
            print(json.dumps(action), flush=True)
            if action['status'] != 4:
                raise RuntimeError(f'navigation did not succeed: {action}')
            until = time.monotonic() + 3
            wait(lambda: time.monotonic() >= until and health[0] == 'healthy', 30, 'settling')
        result['actions_succeeded'] = True
    except Exception as exc:
        result['error'] = str(exc)
        print(f'Acceptance failed: {exc}', flush=True)
    finally:
        if recorder is not None:
            stop(recorder)
            processes.remove(recorder)
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()
        (output / 'scenario.json').write_text(json.dumps(result, indent=2) + '\n')
    return 0 if result.get('actions_succeeded') else 1


if __name__ == '__main__':
    raise SystemExit(main())
