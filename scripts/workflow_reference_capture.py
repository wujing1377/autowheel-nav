import argparse
import json
import math
import os
from pathlib import Path
import signal
import time
import urllib.request

from geometry_msgs.msg import PoseStamped
import rclpy

from simulation_reference import SimulationReference


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session')
    parser.add_argument('--http-port', type=int, default=8081)
    parser.add_argument('--timeout', type=float, default=900.0)
    args = parser.parse_args()
    if (os.environ.get('ROS_DOMAIN_ID') != '67' or
            os.environ.get('GZ_PARTITION') != 'nav-car-workflow-test' or
            os.environ.get('FASTDDS_BUILTIN_TRANSPORTS') != 'SHM'):
        parser.error('requires isolated workflow test domain 67, partition nav-car-workflow-test and SHM')
    root = Path(__file__).resolve().parents[1]
    output = (root / args.session).resolve()
    if not output.is_relative_to(root / 'log/workflow_runs') or not (output / 'session.json').is_file():
        parser.error('session must be an existing workflow run')
    document = json.loads((output / 'session.json').read_text())
    rclpy.init()
    node = rclpy.create_node('workflow_offline_reference')
    publisher = node.create_publisher(PoseStamped, '/workflow/ground_truth', 10)
    reference = SimulationReference()
    running = True
    result = {'session': args.session, 'module': document['module'],
              'role': 'Independent Gazebo observation for bag and offline scoring only; no initialization or control.',
              'messages': 0, 'first_sim_time_s': None, 'last_sim_time_s': None}

    def interrupt(signum, frame):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    deadline = time.monotonic() + args.timeout
    check_at = 0.0
    previous = None
    last_sample_received = time.monotonic()
    try:
        while running:
            if time.monotonic() >= deadline:
                raise RuntimeError('reference capture timeout')
            if time.monotonic() >= check_at:
                with urllib.request.urlopen(f'http://localhost:{args.http_port}/workflow/status', timeout=3) as response:
                    status = json.load(response)
                if status['session'] != args.session or status['status'] != 'running':
                    result['ended_by'] = 'workflow stopped or changed'
                    break
                check_at = time.monotonic() + .5
            row = reference.latest()
            if row and row[0] != previous:
                if previous is not None and row[0] < previous:
                    raise RuntimeError('simulation reset within reference session')
                message = PoseStamped()
                message.header.frame_id = 'world'
                message.header.stamp.sec = int(row[0])
                message.header.stamp.nanosec = int((row[0] - int(row[0])) * 1e9)
                message.pose.position.x, message.pose.position.y = map(float, row[1:3])
                message.pose.orientation.z = math.sin(row[3] / 2)
                message.pose.orientation.w = math.cos(row[3] / 2)
                publisher.publish(message)
                previous = row[0]
                last_sample_received = time.monotonic()
                if result['first_sim_time_s'] is None:
                    result['first_sim_time_s'] = row[0]
                result['last_sim_time_s'] = row[0]
                result['messages'] += 1
            if time.monotonic() - last_sample_received > 10:
                raise RuntimeError('Gazebo observation stale')
            rclpy.spin_once(node, timeout_sec=.01)
        result.setdefault('ended_by', 'explicit signal')
    except Exception as error:
        result['error'] = str(error)
        raise
    finally:
        reference.close()
        node.destroy_node()
        rclpy.shutdown()
        (output / 'reference_capture.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
