import argparse
from datetime import datetime
import os
from pathlib import Path
import signal
import socket
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from cpu_affinity import role_affinity, role_env
from process_groups import ProcessGroup, reclaim_orphan_owner_processes


def _rosbridge_command(port, hardware):
    args = ['--port', str(port), '--address', '0.0.0.0',
            *(['--ros-args', '-p', 'use_sim_time:=true'] if not hardware else [])]
    try:
        binary = Path(get_package_prefix('rosbridge_server')) / 'lib/rosbridge_server/rosbridge_websocket'
        if binary.is_file():
            return [str(binary), *args]
    except PackageNotFoundError:
        pass
    return ['ros2', 'run', 'rosbridge_server', 'rosbridge_websocket', *args]


def _reclaim_stale_ports(ports):
    """Terminate leftover rosbridge/web_server processes on our target ports if no live dashboard owns them."""
    reclaim_orphan_owner_processes()
    my_pid = os.getpid()
    live_dashboards = set()
    candidates = []
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            pid = int(proc.parent.name)
            if pid == my_pid:
                continue
            cmd = proc.read_bytes().replace(b'\x00', b' ').decode('utf-8', 'ignore')
            if 'workflow_dashboard.py' in cmd:
                live_dashboards.add(pid)
            elif 'rosbridge_websocket' in cmd or 'web_server.py' in cmd:
                ppid = int((proc.parent / 'stat').read_text().rsplit(')', 1)[1].split()[1])
                candidates.append((pid, ppid, cmd))
        except (OSError, ValueError, IndexError):
            continue
    for pid, ppid, cmd in candidates:
        if any(f'--port {p}' in cmd or f'--port={p}' in cmd for p in ports) and ppid not in live_dashboards:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(0.15)
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex(('127.0.0.1', port)) == 0:
                raise RuntimeError(f'port {port} is already in use by another active service')


def _wait_port_listening(port, component, name, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if component.process.poll() is not None:
            raise RuntimeError(f'{name} dashboard component exited')
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            if sock.connect_ex(('127.0.0.1', port)) == 0:
                return
        time.sleep(0.1)
    raise RuntimeError(f'{name} failed to bind port {port} within {timeout:.0f}s')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--rosbridge-port', type=int, default=9090)
    parser.add_argument('--hardware', action='store_true')
    args = parser.parse_args()
    if args.port == args.rosbridge_port:
        parser.error('dashboard and bridge ports must be distinct')
    _reclaim_stale_ports((args.port, args.rosbridge_port))
    root = Path(__file__).resolve().parents[1]
    output = root / 'log/workflow_dashboard' / datetime.now().strftime('%Y%m%d-%H%M%S')
    output.mkdir(parents=True, exist_ok=False)
    environment = role_env(os.environ, 'background')
    environment['ROS_LOG_DIR'] = str(output / 'ros')
    environment['AUTOWHEEL_OWNER_PID'] = str(os.getpid())
    bg_cpus = role_affinity('background')
    components = []
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, stop)
    try:
        web_cmd = ['python3', str(root / 'scripts/web_server.py'), '--workflow',
                   '--bind', '0.0.0.0', '--port', str(args.port)]
        if args.hardware:
            web_cmd.extend(['--hardware', '--hardware-port', str(args.port), '--hardware-bridge', str(args.rosbridge_port)])
        else:
            web_cmd.extend(['--simulation-port', str(args.port), '--simulation-bridge', str(args.rosbridge_port)])
        commands = [
            ('rosbridge', _rosbridge_command(args.rosbridge_port, args.hardware), args.rosbridge_port),
            ('http', web_cmd, args.port),
        ]
        for name, command, port in commands:
            comp = ProcessGroup(command, root, output / (name + '.log'), environment,
                                nice=5, pdeathsig=True, cpu_affinity=bg_cpus)
            components.append((name, comp))
            _wait_port_listening(port, comp, name)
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
            print(name, component.stop(grace=180.0 if name.endswith('http') else 3.0), flush=True)


if __name__ == '__main__':
    main()
