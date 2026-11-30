import json
import math


class DriveFeedforward:
    def __init__(self, path, kind='linear', side=None):
        with open(path, encoding='utf-8') as handle:
            document = json.load(handle)
        if kind not in ('linear', 'angular') or side not in (None, 'left', 'right'):
            raise ValueError('invalid calibration curve selection')
        self.angular = kind == 'angular'
        curve_name = 'angular_curve' if self.angular else 'curve'
        value_name = 'angular_speed_radps' if self.angular else 'speed_mps'
        if side is not None and 'wheel_curves' in document:
            if self.angular:
                raise ValueError('wheel curves describe linear speed only')
            points = document['wheel_curves'].get(side)
            if not points:
                raise ValueError('missing ' + side + ' wheel calibration')
        else:
            points = document.get(curve_name) or []
            if not points and not self.angular:
                points = [point for point in document.get('samples', []) if value_name in point]
        self.groups = {1: [], -1: []}
        for point in points:
            duty = float(point['duty'])
            value = float(point[value_name])
            if not math.isfinite(duty) or not math.isfinite(value) or abs(duty) > 1.0:
                raise ValueError('invalid calibration curve value')
            if duty * value < 0.0:
                raise ValueError('calibration duty/speed direction mismatch')
            if duty > 0.0:
                self.groups[1].append((abs(value), duty))
            elif duty < 0.0:
                self.groups[-1].append((abs(value), -duty))
        if not self.groups[-1] and self.groups[1]:
            self.groups[-1] = list(self.groups[1])
        elif not self.groups[1] and self.groups[-1]:
            self.groups[1] = list(self.groups[-1])
        for group in self.groups.values():
            group.sort()

    @staticmethod
    def fallback(speed):
        if abs(speed) < 0.04:
            return 0.0
        sign = 1.0 if speed > 0.0 else -1.0
        return sign * min(1.0, max(0.35, abs(speed) / 4.0))

    @staticmethod
    def angular_fallback(speed):
        if abs(speed) < 0.04:
            return 0.0
        sign = 1.0 if speed > 0.0 else -1.0
        return sign * min(0.75, 0.67 * abs(speed))

    def duty(self, speed):
        if abs(speed) < 0.04:
            return 0.0
        sign = 1.0 if speed > 0.0 else -1.0
        points = self.groups[sign]
        if not points:
            return self.angular_fallback(speed) if self.angular else self.fallback(speed)
        target = abs(speed)
        if target <= points[0][0]:
            return sign * points[0][1]
        for (value_a, duty_a), (value_b, duty_b) in zip(points, points[1:]):
            if target <= value_b:
                if value_b - value_a < 1e-6:
                    return sign * duty_b
                ratio = (target - value_a) / (value_b - value_a)
                return sign * (duty_a + ratio * (duty_b - duty_a))
        if len(points) == 1:
            duty = points[0][1] * target / max(points[0][0], 0.05)
        else:
            value_a, duty_a = points[-2]
            value_b, duty_b = points[-1]
            slope = (duty_b - duty_a) / max(value_b - value_a, 0.05)
            duty = duty_b + (target - value_b) * slope
        return sign * min(1.0, max(points[-1][1], duty))
