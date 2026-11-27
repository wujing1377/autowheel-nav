import argparse
from datetime import datetime
import os
from pathlib import Path
import signal
import time

from process_groups import ProcessGroup


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--rosbridge-port', type=int, default=9090)
    parser.add_argument('--hardware', action='store_true')
    args = parser.parse_args()
    if args.port == args.rosbridge_port:
        parser.error('dashboard and bridge ports must be distinct')
    root = Path(__file__).resolve().parents[1]
    output = root / 'log/workflow_dashboard' / datetime.now().strftime('%Y%m%d-%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    environment = dict(os.environ)
    environment['ROS_LOG_DIR'] = str(output / 'ros')
    components = []
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        web_cmd = ['python3', str(root / 'scripts/web_server.py'), '--workflow',
                   '--bind', '0.0.0.0', '--port', str(args.port)]
        if args.hardware:
            web_cmd.extend(['--hardware', '--hardware-port', str(args.port), '--hardware-bridge', str(args.rosbridge_port)])
        else:
            web_cmd.extend(['--simulation-port', str(args.port), '--simulation-bridge', str(args.rosbridge_port)])
        commands = [
            ('rosbridge', ['ros2', 'run', 'rosbridge_server', 'rosbridge_websocket',
                           '--port', str(args.rosbridge_port), '--address', '0.0.0.0',
                           *(['--ros-args', '-p', 'use_sim_time:=true'] if not args.hardware else [])]),
            ('http', web_cmd),
        ]
        for name, command in commands:
            components.append((name, ProcessGroup(command, root, output / (name + '.log'), environment)))
        mode_label = 'hardware' if args.hardware else 'simulation'
        print(f'Wheelchair workbench ({mode_label}): http://localhost:{args.port}/', flush=True)
        print('Logs: ' + str(output), flush=True)
        while not stopping:
            for name, component in components:
                if component.process.poll() is not None:
                    raise RuntimeError(name + ' dashboard component exited')
            time.sleep(.2)
    finally:
        for name, component in reversed(components):
            print(name, component.stop(grace=180.0 if name.endswith('http') else 15.0), flush=True)


if __name__ == '__main__':
    main()
