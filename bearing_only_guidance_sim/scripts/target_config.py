"""Read and validate the two visual targets used by the SITL launcher."""

import math
from pathlib import Path

import yaml


def _mapping(value, label, keys):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a mapping')
    missing = set(keys) - set(value)
    if missing:
        raise ValueError(f'{label} is missing {", ".join(sorted(missing))}')
    extra = set(value) - set(keys)
    if extra:
        raise ValueError(f'{label} has unknown fields: {", ".join(sorted(map(str, extra)))}')
    return value


def _number(value, label, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{label} must be a finite number')
    try:
        number = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f'{label} must be a finite number') from exc
    if not math.isfinite(number):
        raise ValueError(f'{label} must be a finite number')
    if positive and number <= 0:
        raise ValueError(f'{label} must be positive')
    return number


def _position(value, label, axes):
    position = _mapping(value, label, axes)
    return {axis: _number(position[axis], f'{label}.{axis}') for axis in axes}


def load_target_config(path):
    """Return a validated config; reject malformed inputs before launching processes."""
    path = Path(path).expanduser()
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'target_config {path}: {exc}') from exc

    try:
        root = _mapping(data, 'config', ('tracked_target', 'targets'))
        targets = _mapping(root['targets'], 'targets', ('target_point', 'target_drone'))
        tracked = root['tracked_target']
        if tracked not in ('target_point', 'target_drone'):
            raise ValueError('tracked_target must be target_point or target_drone')

        point = _mapping(targets['target_point'], 'targets.target_point', ('position',))
        point_position = _position(point['position'], 'targets.target_point.position', ('x', 'y', 'z'))
        drone = _mapping(targets['target_drone'], 'targets.target_drone', ('position', 'motion'))
        drone_position = _position(drone['position'], 'targets.target_drone.position', ('x', 'y', 'z'))
        motion = _mapping(drone['motion'], 'targets.target_drone.motion',
                          ('mode', 'speed', 'line', 'circle'))
        if motion['mode'] not in ('hover', 'line', 'circle'):
            raise ValueError('targets.target_drone.motion.mode must be hover, line, or circle')
        speed = _number(motion['speed'], 'targets.target_drone.motion.speed', positive=True)
        line = _mapping(motion['line'], 'targets.target_drone.motion.line',
                        ('direction', 'length'))
        direction = _position(line['direction'], 'targets.target_drone.motion.line.direction',
                              ('x', 'y'))
        direction_length = math.hypot(direction['x'], direction['y'])
        if not math.isfinite(direction_length) or direction_length == 0:
            raise ValueError('targets.target_drone.motion.line.direction must have finite, nonzero length')
        length = _number(line['length'], 'targets.target_drone.motion.line.length', positive=True)
        circle = _mapping(motion['circle'], 'targets.target_drone.motion.circle', ('radius',))
        radius = _number(circle['radius'], 'targets.target_drone.motion.circle.radius',
                         positive=True)
    except ValueError as exc:
        raise ValueError(f'target_config {path}: {exc}') from exc

    return {
        'tracked_target': tracked,
        'targets': {
            'target_point': {'position': point_position},
            'target_drone': {
                'position': drone_position,
                'motion': {
                    'mode': motion['mode'], 'speed': speed,
                    'line': {'direction': direction, 'length': length},
                    'circle': {'radius': radius},
                },
            },
        },
    }
