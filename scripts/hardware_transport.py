"""Connection profiles for the hardware dashboard."""

import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess

SENSOR_PORTS = {'n10': 'COM3', 'imu': 'COM4', 'gnss': 'COM5'}
BASE_TCP_PORT = 17006
QEMU_PORT = 17007
WINDOWS_POWERSHELL = Path('/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe')


def native_serial():
    return not (shutil.which('powershell.exe') or WINDOWS_POWERSHELL.is_file())


def serial_defaults():
    config = os.environ.get('NAV_CAR_HARDWARE_PROFILE')
    if not native_serial():
        return {'sensor_ports': SENSOR_PORTS}
    return json.loads(Path(config).read_text()) if config else {}


def serial_inventory():
    if not native_serial():
        return windows_inventory()
    aliases = sorted(Path('/dev/serial/by-id').glob('*'))
    if len({port.resolve() for port in aliases}) < len(aliases):
        aliases = sorted(Path('/dev/serial/by-path').glob('*'))
    targets = {port.resolve() for port in aliases}
    raw = [port for pattern in ('ttyUSB*', 'ttyACM*') for port in Path('/dev').glob(pattern)]
    return [str(port) for port in aliases + sorted(set(raw) - targets) if port.exists()]


def serial_port(port):
    if not native_serial():
        return com_port(port)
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


def windows_shell():
    executable = shutil.which('powershell.exe') or WINDOWS_POWERSHELL
    if not Path(executable).is_file():
        raise RuntimeError('Windows PowerShell 不可用，请在 WSL 中启动工作台或使用已有 TCP 桥')
    return [str(executable), '-NoProfile', '-NonInteractive']


def windows_inventory(listeners=False):
    command = "[System.IO.Ports.SerialPort]::GetPortNames()"
    if listeners:
        command = (
            "Get-NetTCPConnection -State Listen -LocalPort 17003,17004,17005 "
            "-ErrorAction SilentlyContinue | Select-Object -ExpandProperty LocalPort; exit 0"
        )
    try:
        output = subprocess.run([*windows_shell(), '-Command', command], check=True,
                                capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError('读取 Windows 端口失败，请确认 WSL 互操作可用') from error
    if listeners:
        return {int(line) for line in output.split() if line.isdigit()}
    return sorted(set(re.findall(r'COM[1-9]\d*', output.upper())), key=lambda port: int(port[3:]))


def bridge_command(root, script, *options):
    path = subprocess.check_output(['wslpath', '-w', str(root / 'scripts' / script)], text=True).strip()
    return [*windows_shell(), '-ExecutionPolicy', 'Bypass', '-File', path, *options, '-StopOnStdinClose']


def hardware_settings(value):
    if value is None:
        return None
    allowed = {'source', 'serial_port', 'host', 'port', 'sensors', 'sensor_ports', 'track_m'}
    if not isinstance(value, dict) or set(value) - allowed:
        raise ValueError('无效的硬件连接设置')
    source = value.get('source')
    if source == 'sensors':
        ports = value.get('sensor_ports', {})
        keys = ('imu', 'n10', 'n10_right', 'gnss') if native_serial() else ('imu', 'n10', 'gnss')
        if not isinstance(ports, dict) or set(ports) - set(keys):
            raise ValueError('无效的传感器串口设置')
        selected = {key: serial_port(port) for key, port in ports.items() if port}
        if 'imu' not in selected:
            raise ValueError('请选择 IMU 串口')
        identities = {Path(port).resolve() if native_serial() else port for port in selected.values()}
        if len(identities) != len(selected):
            raise ValueError('每个传感器需要独立串口')
        return {'source': source, 'sensors': True, 'sensor_ports': selected}
    if source not in ('usb', 'tcp', 'qemu'):
        raise ValueError('请选择底盘来源')
    sensors = value.get('sensors', source != 'qemu')
    if type(sensors) is not bool:
        raise ValueError('无效的实物传感器选项')
    defaults = serial_defaults()
    config = {'source': source, 'sensors': sensors}
    if source == 'usb':
        config['serial_port'] = serial_port(value.get('serial_port') or defaults.get('serial_port'))
    if source == 'tcp':
        host = value.get('host', '127.0.0.1')
        port = value.get('port', BASE_TCP_PORT)
        if not isinstance(host, str) or not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.-]{0,252}', host):
            raise ValueError('请输入 TCP 桥的 IPv4 地址或主机名')
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('TCP 端口应在 1–65535 之间')
        config.update(host=host, port=port)
    else:
        config.update(host='127.0.0.1', port=QEMU_PORT if source == 'qemu' else BASE_TCP_PORT)
    if sensors:
        ports = value.get('sensor_ports', {})
        keys = ('n10', 'imu', 'gnss')
        optional = ('n10_right',) if native_serial() else ()
        if not isinstance(ports, dict) or set(ports) - set(keys + optional):
            raise ValueError('无效的传感器串口设置')
        default_ports = defaults.get('sensor_ports', {})
        selected = {key: ports.get(key, default_ports.get(key)) for key in keys + optional}
        config['sensor_ports'] = {key: serial_port(port) for key, port in selected.items() if port or key in keys}
        assigned = [*config['sensor_ports'].values(), *([config['serial_port']] if source == 'usb' else [])]
        identities = {Path(port).resolve() if native_serial() else port for port in assigned}
        if len(identities) != len(assigned):
            raise ValueError('底盘、二维雷达、IMU 和 GNSS 需要各自的串口')
    if source != 'qemu' and 'track_m' in value:
        track = value['track_m']
        if type(track) not in (int, float) or not math.isfinite(track) or track <= 0:
            raise ValueError('轮距必须是大于零的实测值')
        config['track_m'] = float(track)
    return config


def com_port(port):
    if not isinstance(port, str) or not re.fullmatch(r'COM[1-9]\d{0,3}', port.upper()):
        raise ValueError('请选择有效的 Windows COM 口')
    return port.upper()

