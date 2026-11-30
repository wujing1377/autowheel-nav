import json
import os
from pathlib import Path
import signal
import time

from cpu_affinity import role_affinity, role_env
from process_groups import ProcessGroup


def ros_params(values):
    args = ['--ros-args']
    for key, value in values.items():
        if value is not None and value != '':
            args.extend(['-p', f'{key}:={value}'])
    return args


def main():
    root = Path(__file__).resolve().parents[1]
    profile_path = os.environ['AUTOWHEEL_HARDWARE_PROFILE']
    profile = json.loads(Path(profile_path).read_text())
    active_curve = root / 'calibration/active_real_drive.json'
    default_curve = root / 'calibration/real_drive.json'
    chosen_curve = active_curve if active_curve.is_file() else default_curve
    base_params = {
        'serial_port': profile['serial_port'],
        'serial_startup_delay': 0.5,
        'max_duty': profile.get('max_duty', 1.0),
        'left_sign': profile.get('left_sign', 1),
        'right_sign': profile.get('right_sign', 1),
        'track_m': profile.get('track_m', 0.0),
        'calibration_file': str(chosen_curve) if chosen_curve.is_file() else profile.get('calibration_file', ''),
    }
    gamepad_params = profile.get('gamepad', {})
    log_dir = root / 'log/real_base'
    log_dir.mkdir(parents=True, exist_ok=True)
    environment = role_env(os.environ, 'realtime')
    environment['ROS_LOG_DIR'] = str(log_dir / 'ros')
    rt_cpus = role_affinity('realtime')
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, stop)

    components = [
        ('real_base', ProcessGroup(['ros2', 'run', 'autowheel_control', 'real_base', *ros_params(base_params)],
                                   root, log_dir / 'real_base.log', environment, pdeathsig=True,
                                   cpu_affinity=rt_cpus)),
        ('xbox_gamepad', ProcessGroup(['ros2', 'run', 'autowheel_control', 'xbox_gamepad', *ros_params(gamepad_params)],
                                      root, log_dir / 'xbox_gamepad.log', environment, pdeathsig=True,
                                      cpu_affinity=rt_cpus)),
    ]
    try:
        while not stopping:
            for name, component in components:
                if component.process.poll() is not None:
                    raise RuntimeError(f'{name} exited with code {component.process.returncode}')
            time.sleep(0.2)
    finally:
        for _, component in reversed(components):
            component.stop(grace=10.0)


if __name__ == '__main__':
    main()
