"""Compose the workbench's straight and rotation measurements."""

import json
import math


def completed(path):
    if path and path.is_file():
        data = json.loads(path.read_text())
        if data.get('experiment', {}).get('complete'):
            return data
    return None


def has_positive(points, field):
    return any(point['duty'] > 0 and point[field] > 0 for point in points)


def linear_complete(document):
    return bool(document and all(has_positive(document['wheel_curves'][side], 'speed_mps')
                                 for side in ('left', 'right')))


def angular_complete(document):
    return bool(document and has_positive(document['angular_curve'], 'angular_speed_radps'))


def wheel_speed(points, duty):
    direction = math.copysign(1., duty)
    knots = sorted((abs(point['duty']), abs(point['speed_mps']))
                   for point in points if point['duty'] > 0 or point['duty'] * direction > 0)
    if not knots or abs(duty) < knots[0][0]:
        return 0.
    for (a, va), (b, vb) in zip(knots, knots[1:]):
        if a <= abs(duty) < b:
            return direction * (va + (vb - va) * (abs(duty) - a) / (b - a))
    return direction * knots[-1][1]


def combine(linear, angular=None):
    if not linear_complete(linear):
        raise ValueError('直线标定需要至少一个有效正速度档位')
    if angular is not None and not angular_complete(angular):
        raise ValueError('旋转标定需要至少一个有效正角速度档位')
    result = dict(linear)
    result['experiment'] = dict(linear['experiment'])
    if angular is not None:
        result['rotation_source'] = 'measured'
        result['angular_curve'] = angular['angular_curve']
        result['samples'] = linear['samples'] + angular['samples']
        result['experiment'].update(angular_halving_iterations=angular['experiment']['halving_iterations'],
                                    angular_max_on_time_s=angular['experiment'].get('angular_max_on_time_s'),
                                    angular_time_constant_s=angular['experiment']['angular_time_constant_s'],
                                    validation={'linear': linear['experiment']['validation']['linear'],
                                                'angular': angular['experiment']['validation']['angular']})
    else:
        result['rotation_source'] = 'estimated'
        left, right = (linear['wheel_curves'][side] for side in ('left', 'right'))
        magnitudes = sorted({abs(point['duty']) for side in (left, right) for point in side})
        result['angular_curve'] = [
            {'duty': magnitude, 'angular_speed_radps': (
                wheel_speed(right, magnitude) + wheel_speed(left, magnitude)
            ) / linear['wheel_track_m']}
            for magnitude in magnitudes
        ]
    return result
