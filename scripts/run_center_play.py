import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--http-port', type=int, default=8081)
    parser.add_argument('--rosbridge-port', type=int, default=9092)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '50' or os.environ.get('GZ_PARTITION') != 'nav-car-center-play':
        parser.error('requires isolated ROS_DOMAIN_ID=50 and GZ_PARTITION=nav-car-center-play')
    for port in [args.http_port, args.rosbridge_port]:
        with socket.socket() as check:
            check.bind(('127.0.0.1', port))
    root = Path(__file__).resolve().parent.parent
    output = root / 'log/center_play' / datetime.now().strftime('%Y%m%d-%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    os.environ['NAV_CAR_KINEMATIC'] = '0'
    processes, logs = [], []

    def reset_signals():
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        signal.signal(signal.SIGTERM, signal.SIG_DFL)

    def shutdown(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, shutdown)

    def start(name, command):
        log = (output / (name + '.log')).open('w')
        logs.append(log)
        process = subprocess.Popen(command, cwd=root, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True, preexec_fn=reset_signals)
        processes.append(process)
        return process.pid

    def stop(process):
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=8)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    base = root / 'log/mapping_runs/rear-axle-20261117/campus'
    try:
        ids = {}
        ids['navigation'] = start('navigation', [
            'ros2', 'launch', 'nav_car_bringup', 'bringup.launch.py',
            'mode:=localization', 'use_nav:=true', 'use_octomap:=false', 'use_map_server:=true',
            'gazebo_gui:=false', 'use_rviz:=false', 'spawn_x:=24.0', 'spawn_y:=16.0',
            'spawn_yaw:=1.5707963267948966', f'map_path:={base}.pcd', f'grid_path:={base}',
            f'grid_yaml:={base}.yaml', f'calibration:={root / "calibration/drive.json"}'])
        ids['rosbridge'] = start('rosbridge', [
            'ros2', 'run', 'rosbridge_server', 'rosbridge_websocket', '--port', str(args.rosbridge_port)])
        ids['web'] = start('web', ['python3', str(root / 'scripts/web_server.py'),
                                 '--bind', '0.0.0.0', '--port', str(args.http_port)])
        ids['web_navigation'] = start('web_navigation', [
            'ros2', 'run', 'nav_car_control', 'web_navigation', '--ros-args', '-p', 'use_sim_time:=true'])
        (output / 'processes.json').write_text(json.dumps(ids, indent=2) + '\n')
        print(f'Center playground: http://127.0.0.1:{args.http_port}/?rosbridge_port={args.rosbridge_port}', flush=True)
        print(f'Runtime logs: {output}', flush=True)
        while all(p.poll() is None for p in processes):
            time.sleep(1)
        raise RuntimeError('A playground process exited; inspect runtime logs')
    except KeyboardInterrupt:
        pass
    finally:
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()


if __name__ == '__main__':
    main()
