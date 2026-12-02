"""Read, validate and resolve the selected visual target for SITL."""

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


def validate_target_config(data):
    """Validate the active mode and every supplied mode preset."""
    if isinstance(data, dict) and ('targets' in data or 'tracked_target' in data):
        raise ValueError('legacy targets/tracked_target: use motion.mode and one of motion.hover, '
                         'motion.straight, motion.sine; put the static position under motion.hover.position')
    motion = _mapping(data, 'config', ('motion',))['motion']
    modes = {
        'hover': ('position',),
        'straight': ('start', 'heading_deg', 'distance_m', 'speed_mps'),
        'sine': ('start', 'axis_heading_deg', 'axis_distance_m', 'speed_mps',
                 'wavelength_m', 'amplitude_m'),
    }
    if not isinstance(motion, dict) or motion.get('mode') not in tuple(modes):
        raise ValueError('motion.mode must be hover, straight, or sine')
    mode = motion['mode']
    extra = motion.keys() - {'mode', *modes}
    if extra:
        raise ValueError(f'motion has unknown fields: {", ".join(sorted(map(str, extra)))}')
    if mode not in motion:
        raise ValueError(f'motion.{mode} is required')
    result = {'mode': mode}
    for name, fields in modes.items():
        if name not in motion:
            continue
        label = f'motion.{name}'
        preset = _mapping(motion[name], label, fields)
        result[name] = {}
        for key in fields:
            field = f'{label}.{key}'
            if key in ('position', 'start'):
                value = _position(preset[key], field, 'xyz')
            else:
                value = _number(preset[key], field, positive=not (
                    key.endswith('_deg') or key == 'amplitude_m'))
                if key.endswith('_deg'):
                    if not 0 <= value <= 360:
                        raise ValueError(f'{field} must be in [0, 360]')
                    value %= 360
                if key == 'amplitude_m' and value < 0:
                    raise ValueError(f'{field} must be nonnegative')
            result[name][key] = value
    return {'motion': result}


def load_target_config(path):
    path = Path(path).expanduser()
    try:
        with path.open(encoding='utf-8') as stream:
            return validate_target_config(yaml.safe_load(stream))
    except (OSError, yaml.YAMLError, ValueError) as exc:
        raise ValueError(f'target_config {path}: {exc}') from exc
