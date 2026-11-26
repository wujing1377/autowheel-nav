"""H30 planar magnetic fit, acquisition and serial calibration transactions."""

import csv
from datetime import datetime
import json
import math
import struct
import time

import numpy as np


HEADER = b'\x59\x53'
GYRO_BIAS, PLANAR_MAG = 0x03, 0x07


def checksum(data):
    first = second = 0
    for byte in data:
        first = (first + byte) & 255
        second = (second + first) & 255
    return bytes((first, second))


def command(group, operation, payload):
    body = struct.pack('<BH', group, (len(payload) << 3) | operation) + payload
    return HEADER + body + checksum(body)


def encode_values(values):
    return struct.pack(f'<{len(values)}i', *(int(value * 1e6) for value in values))


def planar_fit(points):
    samples = np.asarray(points, dtype=float)
    x, y = samples.T
    design = np.column_stack((x * y, y * y, x, y, np.ones(len(x))))
    coefficients, _, rank, _ = np.linalg.lstsq(design, -x * x, rcond=None)
    b, c, d, e, f = coefficients
    quadratic = np.array(((1., b / 2), (b / 2, c)))
    if rank < 5 or np.linalg.det(quadratic) <= 0:
        raise ValueError('磁场样本未形成椭圆，请换一处平地重新转圈')
    center = np.linalg.solve(quadratic, -.5 * np.array((d, e)))
    scale = center @ quadratic @ center - f
    if scale <= 0:
        raise ValueError('无法拟合磁场椭圆，请重新采样')
    theta = math.atan2(b, 1 - c)
    if theta > math.pi / 2:
        theta -= math.pi
    elif theta < -math.pi / 2:
        theta += math.pi
    theta *= .5

    def rotation(angle):
        return np.array(((math.cos(angle), math.sin(angle)), (-math.sin(angle), math.cos(angle))))

    align = rotation(theta)
    axes = np.sqrt(np.diag(align @ quadratic @ align.T) / scale)
    # Match YIS Manager's serialized matrix and angle conversion.
    matrix = np.zeros((3, 3))
    matrix[:2, :2] = np.diag(axes) @ rotation(-theta / math.pi * 3.141592)
    offset = np.r_[-matrix[:2, :2] @ center, 0.]
    corrected = samples @ matrix[:2, :2].T + offset[:2]
    angles = np.sort(np.arctan2(corrected[:, 1], corrected[:, 0]))
    gap = np.degrees(np.diff(np.r_[angles, angles[0] + math.tau]).max())
    if gap > 35:
        raise ValueError(f'磁场采样仍有 {gap:.0f}° 的空缺，请再转一圈')

    delta = np.linalg.norm(corrected, axis=1)
    step = max(1, math.ceil(len(samples) / 360))
    return np.r_[matrix.flatten(), offset], {
        'raw_uT': (samples[::step] / 10).tolist(),
        'corrected_uT': (corrected[::step] / (10 * np.mean(axes))).tolist(),
        'center_uT': (center / 10).tolist(),
        'magnitude_spread_pct': float((np.percentile(delta, 95) - np.percentile(delta, 5)) * 100),
        'samples': len(samples),
    }


def stationary_stats(gyro):
    values = np.asarray(gyro)
    if len(values) < 60:
        raise RuntimeError('H30 样本不足，请确认 IMU 在线')
    mean, spread = values.mean(axis=0), values.std(axis=0)
    if np.max(np.abs(mean)) > 1.5 or np.max(spread) > .5:
        raise ValueError('轮椅仍在移动，请停稳后重新采样')
    return mean, spread


class Calibration:
    def __init__(self, directory, port):
        self.directory, self.port = directory, port
        self.phase = 'setup'
        self.north = False
        self.north_xy = None
        self.samples = []
        self.latest = 0.
        self.gyro = None
        self.preview = None
        self.angle = self.minimum = self.maximum = 0.
        self.last_turn_sample = None
        self.magnetic = None
        self.applied = None

    @property
    def coverage(self):
        return min(360., self.maximum - self.minimum)

    def sample(self, timestamp, gyro, magnetic):
        if not all(map(math.isfinite, (*gyro, *magnetic))) or not any(magnetic):
            return
        self.latest = timestamp
        if self.phase not in ('stationary', 'turning'):
            return
        if self.phase == 'turning':
            if self.last_turn_sample is not None:
                previous_time, previous_z = self.last_turn_sample
                dt = timestamp - previous_time
                if 0 < dt < .15:
                    self.angle += (.5 * (gyro[2] + previous_z) - self.gyro[2]) * dt
                    self.minimum = min(self.minimum, self.angle)
                    self.maximum = max(self.maximum, self.angle)
            self.last_turn_sample = (timestamp, gyro[2])
        if len(self.samples) < 40000:
            self.samples.append((timestamp, *gyro, *magnetic))

    def save_samples(self, filename, samples):
        with (self.directory / filename).open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerow(('monotonic_s', 'gyro_x_dps', 'gyro_y_dps', 'gyro_z_dps',
                             'mag_x_mgauss', 'mag_y_mgauss', 'mag_z_mgauss'))
            writer.writerows(samples)

    def snapshot(self):
        return {'phase': self.phase, 'online': time.monotonic() - self.latest < 2.,
                'north': self.north, 'coverage_deg': round(self.coverage),
                'gyro_dps': self.gyro.tolist() if self.gyro is not None else None,
                'preview': self.preview, 'applied': self.applied}


def setting_frames(data, group, operation, payload_size):
    prefix = HEADER + struct.pack('<BH', group, (payload_size << 3) | operation)
    size = len(prefix) + payload_size + 2
    start = data.find(prefix)
    while start >= 0 and start + size <= len(data):
        packet = data[start:start + size]
        if checksum(packet[2:-2]) == packet[-2:]:
            yield bytes(packet[5:-2])
        start = data.find(prefix, start + 1)


def sensor_frames(data):
    start = data.find(HEADER)
    while start >= 0 and start + 7 <= len(data):
        end = start + 5 + data[start + 4]
        if end + 2 > len(data) or checksum(data[start + 2:end]) != data[end:end + 2]:
            start = data.find(HEADER, start + 1)
            continue
        fields = {}
        pos = start + 5
        while pos + 2 <= end:
            tag, size = data[pos:pos + 2]
            pos += 2
            if pos + size > end:
                break
            fields[tag] = bytes(data[pos:pos + size])
            pos += size
        if (pos == end and len(fields.get(0x20, b'')) == 12 and len(fields.get(0x41, b'')) == 16
                and len(fields.get(0x31, b'')) == 12):
            gyro = np.asarray(struct.unpack('<3i', fields[0x20])) * 1e-6
            w, x, y, z = np.asarray(struct.unpack('<4i', fields[0x41])) * 1e-6
            if .9 < w*w + x*x + y*y + z*z < 1.1:
                heading = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
                xy = np.asarray(struct.unpack('<3i', fields[0x31])[:2]) * 1e-3
                yield gyro, heading, xy
        start = data.find(HEADER, end + 2)


class H30Serial:
    def __init__(self, serial_port):
        self.serial = serial_port

    def exchange(self, group, operation, payload, response_size):
        self.serial.reset_input_buffer()
        packet = command(group, operation, payload)
        if self.serial.write(packet) != len(packet):
            raise RuntimeError('H30 串口命令未完整发送')
        data = bytearray()
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            data.extend(self.serial.read(self.serial.in_waiting or 1))
            response = next(setting_frames(data, group, operation, response_size), None)
            if response is not None:
                return response
            del data[:max(0, len(data) - response_size - 6)]
        raise RuntimeError(f'H30 未回复命令 0x{group:02X}/{operation}')

    def read(self, subtype, size):
        reply = self.exchange(5, 0, bytes((subtype,)), size + 2)
        if reply[:2] != bytes((subtype, size)):
            raise RuntimeError('H30 返回的标定参数类型不符')
        return reply[2:]

    def read_firmware_status(self):
        gyro = struct.unpack('<3i', self.read(GYRO_BIAS, 12))
        mag = struct.unpack('<12i', self.read(PLANAR_MAG, 48))
        gyro_dps = [round(v * 1e-6 * 180.0 / math.pi, 4) for v in gyro]
        mag_f = [v * 1e-6 for v in mag]
        center_ut = [round(mag_f[9] * 0.1, 2), round(mag_f[10] * 0.1, 2)]
        matrix = [[round(mag_f[r * 3 + c], 4) for c in range(3)] for r in range(3)]
        gyro_cal = any(abs(v) > 1e-4 for v in gyro_dps)
        mag_cal = any(abs(v) > 1e-2 for v in center_ut) or any(
            abs(matrix[r][c] - (1.0 if r == c else 0.0)) > 1e-3
            for r in range(3) for c in range(3)
        )
        return {
            'gyro_bias_dps': gyro_dps,
            'mag_center_uT': center_ut,
            'gyro_calibrated': gyro_cal,
            'mag_calibrated': mag_cal,
        }

    def save(self, subtype, target, current):
        if target == current:
            return
        values = target
        if subtype == GYRO_BIAS:
            # H30 adds the gyro write payload to its existing user bias.
            axes = zip(struct.unpack('<3i', target), struct.unpack('<3i', current))
            values = struct.pack('<3i', *(wanted - stored for wanted, stored in axes))
        payload = bytes((subtype, len(values))) + values
        reply = self.exchange(5, 2, payload, 1)
        if reply != b'\x00':
            raise RuntimeError(f'H30 拒绝保存参数 0x{subtype:02X}')
        if self.read(subtype, len(target)) != target:
            raise RuntimeError(f'H30 参数 0x{subtype:02X} 回读不一致')

    def stationary(self, seconds):
        self.serial.reset_input_buffer()
        data = bytearray()
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            data.extend(self.serial.read(self.serial.in_waiting or 1))
        rows = list(sensor_frames(data))
        gyro, heading, magnetic = zip(*rows) if rows else ([], [], [])
        mean, _ = stationary_stats(gyro)
        yaw = math.atan2(float(np.mean(np.sin(heading))), float(np.mean(np.cos(heading))))
        return mean, yaw, np.mean(magnetic, axis=0)

    def apply(self, calibration):
        if self.exchange(0x4D, 0, b'\x02', 2) != b'\x02\x01':
            raise RuntimeError('H30 必须启用 AHRS 模式')
        if not int.from_bytes(self.exchange(4, 0, b'', 2), 'little') & 0x20:
            raise RuntimeError('H30 未启用磁场输出')
        previous = {GYRO_BIAS: self.read(GYRO_BIAS, 12), PLANAR_MAG: self.read(PLANAR_MAG, 48)}
        before, _, magnetic_xy = self.stationary(1.5)
        if calibration.north:
            center = np.asarray(calibration.preview['center_uT']) * 10
            anchor, current = calibration.north_xy - center, magnetic_xy - center
            cross = anchor[0] * current[1] - anchor[1] * current[0]
            if abs(math.degrees(math.atan2(cross, anchor @ current))) > 12:
                raise ValueError('请回到开始时的真北方向，再应用标定')
        axes = zip(struct.unpack('<3i', previous[GYRO_BIAS]), struct.unpack('<3i', encode_values(before)))
        gyro_target = struct.pack('<3i', *(stored + correction for stored, correction in axes))
        wanted = {GYRO_BIAS: gyro_target, PLANAR_MAG: encode_values(calibration.magnetic)}
        attempted = [GYRO_BIAS]
        try:
            self.save(GYRO_BIAS, gyro_target, previous[GYRO_BIAS])
            after, _, _ = self.stationary(1.5)
            if np.max(np.abs(after)) > max(.06, np.max(np.abs(before)) * .75):
                raise RuntimeError('H30 零偏复测未改善')
            attempted.append(PLANAR_MAG)
            self.save(PLANAR_MAG, wanted[PLANAR_MAG], previous[PLANAR_MAG])
            time.sleep(1.)
            after, yaw, _ = self.stationary(2.)
        except Exception as error:
            # A command may have reached the device even when the reply was lost.
            failures = []
            for subtype in reversed(attempted):
                original = previous[subtype]
                try:
                    self.save(subtype, original, self.read(subtype, len(original)))
                except (OSError, RuntimeError):
                    failures.append(f'0x{subtype:02X}')
            if failures:
                raise RuntimeError(f'{error}；H30 无法确认恢复参数 ' + '、'.join(failures)) from error
            raise
        return {
            'port': calibration.port, 'saved_at': datetime.now().isoformat(timespec='seconds'),
            'gyro_before_dps': before.tolist(), 'gyro_after_dps': after.tolist(),
            'previous': {f'{key:02x}': value.hex() for key, value in previous.items()},
            'written': {f'{key:02x}': value.hex() for key, value in wanted.items()},
            'north_yaw_rad': yaw if calibration.north else None,
        }


def write_json(path, result):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    temporary.replace(path)
