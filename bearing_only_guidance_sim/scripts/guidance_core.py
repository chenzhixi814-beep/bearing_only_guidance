"""PN configuration and simulation-time control period."""
import math
import warnings
from pathlib import Path
import yaml

GUIDANCE_PERIOD_S = 0.02


def validate_parameters(config, maximum):
    """校验 PN 参数：正增益/速度，0 <= 前向预留 <= 需求上限 <= 合额度。"""
    if 'forward_accel_max' in config:
        raise ValueError('forward_accel_max was removed; use public accel_max')
    positive = ('gain', 'closing_speed', 'closing_speed_gain', 'startup_speed')
    bounds = ('forward_accel_min',)
    required = set(positive + bounds)
    allowed = required
    if not required <= set(config) or set(config) - allowed:
        raise ValueError('unknown or missing fields in methods.pn')
    for name in positive + bounds:
        value = config[name]
        if type(value) not in (int, float) or not math.isfinite(value) or (
                value <= 0 if name in positive else value < 0):
            raise ValueError(f'methods.pn.{name} has invalid finite bound')
    if not math.isfinite(maximum) or maximum <= 0 or not (
            0 <= config['forward_accel_min'] <= maximum):
        raise ValueError('PN requires 0 <= forward_accel_min <= accel_max')


def load_limits(path=None, vehicle=None):
    """Merge vehicle calibration; reject retired control configuration."""
    path = path or Path(__file__).resolve().parents[1] / 'config/guidance.yaml'
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict):
        raise ValueError('tracking configuration must be a mapping')
    retired = ('command_mode', 'enable_fov_constraints', 'acceleration_decoupled',
               'jerk_max', 'yaw_rate_max', 'solver_budget_ratio', 'solver_budget_ms',
               'solver_maxiter', 'acceleration_tracking', 'default_method')
    for key in retired:
        if key in config:
            raise ValueError(f'{key} is retired; guidance uses PN attitude control only')
    if 'tilt_max_deg' in config:
        config.pop('tilt_max_deg')
        warnings.warn('deprecated guidance tilt_max_deg ignored; PX4 manages MPC_TILTMAX_AIR',
                      stacklevel=2)
    positive = ('accel_max', 'speed_max', 'hover_thrust', 'thrust_min', 'thrust_max')
    # Resolved session files already contain calibrated vehicle values. Source
    # guidance files obtain them from the vehicle; never duplicate them in YAML.
    vehicle_keys = ('speed_max', 'thrust_min', 'thrust_max', 'hover_thrust')
    if vehicle is not None or any(key not in config for key in vehicle_keys):
        if vehicle is None:
            from vehicle_performance import load_performance
            vehicle = load_performance(Path(__file__).resolve().parents[1]/'config/custom_drone.yaml')
        values = {key: vehicle[key] for key in vehicle_keys if key != 'hover_thrust'}
        values['hover_thrust'] = 1/vehicle['thrust_to_weight']
        config.update(values)
    for key in positive:
        if type(config.get(key)) not in (int, float) or not math.isfinite(config[key]) or config[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')
    if not 0 < config['thrust_min'] < config['hover_thrust'] < config['thrust_max'] <= 1:
        raise ValueError('invalid thrust bounds')
    config.setdefault('align_yaw_to_target', True)
    if type(config['align_yaw_to_target']) is not bool:
        raise ValueError('align_yaw_to_target must be boolean')
    config.setdefault('target_loss_hold_timeout_s', 3.0)
    timeout = config['target_loss_hold_timeout_s']
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or not 0 < timeout <= 3600:
        raise ValueError('target_loss_hold_timeout_s must be finite in (0,3600]')
    if 'allow_unobserved_hold' in config:
        if type(config.pop('allow_unobserved_hold')) is not bool:
            raise ValueError('allow_unobserved_hold must be boolean')
        warnings.warn('deprecated guidance.allow_unobserved_hold ignored', stacklevel=2)
    allowed = {'target_loss_hold_timeout_s', *positive, 'methods', 'thrust_calibration', 'align_yaw_to_target', 'attitude_guidance'}
    if set(config) - allowed:
        raise ValueError(f'unknown guidance fields: {sorted(set(config)-allowed)}')
    methods = config.get('methods')
    if not isinstance(methods, dict):
        raise ValueError('methods must be a mapping containing only pn')
    for key in methods:
        if key != 'pn':
            raise ValueError(f'methods.{key} is retired; only methods.pn is supported')
    if set(methods) != {'pn'} or not isinstance(methods['pn'], dict):
        raise ValueError('methods must contain only the pn mapping')
    pn = methods['pn']
    if type(pn.get('truth')) is not bool:
        raise ValueError('methods.pn.truth must be boolean')
    validate_parameters({k:v for k,v in pn.items() if k != 'truth'}, config['accel_max'])
    mode = config.setdefault('attitude_guidance', {})
    if not isinstance(mode, dict) or set(mode) - {'mode', 'blend_weight'}:
        raise ValueError('invalid attitude_guidance fields')
    mode.setdefault('mode', 'pn')
    mode.setdefault('blend_weight', 0.5)
    if mode['mode'] not in ('pn', 'center', 'blend'):
        raise ValueError('attitude_guidance.mode must be pn, center or blend')
    w = mode['blend_weight']
    if type(w) not in (int, float) or not math.isfinite(w) or not 0 <= w <= 1:
        raise ValueError('attitude_guidance.blend_weight must be finite in [0,1]')
    return config
