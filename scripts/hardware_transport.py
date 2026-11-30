"""Connection profiles for the hardware dashboard."""

import json
import os
from pathlib import Path
import re


BASE_TCP_PORT = 17006


def serial_defaults():
    config = os.environ.get('AUTOWHEEL_HARDWARE_PROFILE')
    return json.loads(Path(config).read_text()) if config else {}


def serial_inventory():
    aliases = sorted(Path('/dev/serial/by-id').glob('*'))
    if len({port.resolve() for port in aliases}) < len(aliases):
        aliases = sorted(Path('/dev/serial/by-path').glob('*'))
    targets = {port.resolve() for port in aliases}
    raw = [port for pattern in ('ttyUSB*', 'ttyACM*') for port in Path('/dev').glob(pattern)]
    return [str(port) for port in aliases + sorted(set(raw) - targets) if port.exists()]


def serial_port(port):
    if not isinstance(port, str) or not re.fullmatch(
            r'/dev/(?:tty(?:USB|ACM)[0-9]+|serial/by-(?:id|path)/[A-Za-z0-9_.:+-]+)', port):
        raise ValueError('请选择有效的 Linux 串口')
    return port


def require_native_ports(ports):
    missing = [port for port in ports if not Path(port).exists()]
    if missing:
        raise RuntimeError('串口未连接：' + '、'.join(missing))
    unavailable = [port for port in ports if not os.access(port, os.R_OK | os.W_OK)]
    if unavailable:
        raise RuntimeError('串口权限不足，请将运行账户加入 dialout 后重新登录：' + '、'.join(unavailable))


def hardware_settings(value):
    if value is None:
        return None
    allowed = {'source', 'serial_port', 'host', 'port', 'sensors', 'sensor_ports', 'track_m'}
    if not isinstance(value, dict) or set(value) - allowed:
        raise ValueError('无效的硬件连接设置')
    source = value.get('source')
    if source == 'sensors':
        ports = value.get('sensor_ports', {})
        keys = ('imu', 'n10', 'n10_right', 'gnss')
        if not isinstance(ports, dict) or set(ports) - set(keys):
            raise ValueError('无效的传感器串口设置')
        selected = {key: serial_port(port) for key, port in ports.items() if port}
        if 'imu' not in selected:
            raise ValueError('请选择 IMU 串口')
        identities = {Path(port).resolve() for port in selected.values()}
        if len(identities) != len(selected):
            raise ValueError('每个传感器需要独立串口')
        return {'source': source, 'sensors': True, 'sensor_ports': selected}
    raise ValueError('请选择有效的硬件传感配置')
