#!/usr/bin/env python3
"""Derive physical acceleration/attitude bounds from the calibrated airframe.

Read-only: consumes config/custom_drone.yaml, a vehicle_performance.resolved.json
and optionally a guidance.yaml. It does not change the model or guidance limits.
"""
import argparse
import json
import math
from pathlib import Path

import yaml

G = 9.80665
DEFAULT_AIRFRAME = Path(__file__).resolve().parents[1]/'config/custom_drone.yaml'


def _rotor_arms(allocation):
    arms = []
    index = 0
    while 'CA_ROTOR%d_PX' % index in allocation:
        arms.append((abs(allocation['CA_ROTOR%d_PX' % index]),
                     abs(allocation['CA_ROTOR%d_PY' % index])))
        index += 1
    if not arms:
        return 0., 0.
    return max(pitch for pitch, _ in arms), max(roll for _, roll in arms)


def _rotor_km(allocation):
    values = [abs(allocation[key]) for key in allocation
              if key.endswith('_KM') and 'CA_ROTOR' in key]
    return max(values) if values else 0.


def _diagonal(tensor):
    if isinstance(tensor, list) and len(tensor) == 3:
        return [float(tensor[i][i]) if isinstance(tensor[i], list) else float(tensor[i])
                for i in range(3)]
    raise ValueError('inertia tensor must be 3x3 or 3-vector')


def _thrust_for_horizontal(accel, hover):
    return hover*math.hypot(accel, G)/G


def _finite_positive(value, field):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'{field} must be finite and positive')
    return value


def _finite_unit(value, field):
    value = float(value)
    if not math.isfinite(value) or not 0 < value <= 1:
        raise ValueError(f'{field} must be finite and in (0, 1]')
    return value


def bounds(airframe, report, guidance=None):
    if not isinstance(airframe, dict):
        raise ValueError('airframe must be a mapping')
    report = report or {}
    if not isinstance(report, dict):
        raise ValueError('report must be a mapping')
    frame = airframe.get('airframe', airframe)
    if not isinstance(frame, dict):
        raise ValueError('airframe section must be a mapping')
    config = report.get('config') or {}
    calibration = report.get('calibration') or {}
    if not isinstance(config, dict) or not isinstance(calibration, dict):
        raise ValueError('report config/calibration must be mappings')

    mass = calibration.get('mass_kg')
    if mass is None:
        mass = frame.get('mass_kg')
    if mass is None:
        raise ValueError('mass_kg is required in calibration or airframe')
    mass = _finite_positive(mass, 'mass_kg')

    t_max = report.get('maximum_thrust_n')
    if t_max is None:
        motor = calibration.get('motor_constant')
        max_rot = calibration.get('max_rot_velocity')
        if motor is None or max_rot is None:
            raise ValueError('maximum_thrust_n or calibration.motor_constant/max_rot_velocity is required')
        t_max = 4.*float(motor)*float(max_rot)**2
    t_max = _finite_positive(t_max, 'maximum_thrust_n')

    hover = calibration.get('hover_thrust')
    if hover is None:
        thrust_to_weight = config.get('thrust_to_weight')
        if thrust_to_weight is None:
            thrust_to_weight = airframe.get('thrust_to_weight')
        if thrust_to_weight is None:
            thrust_to_weight = frame.get('thrust_to_weight')
        if thrust_to_weight is None:
            raise ValueError('hover_thrust or thrust_to_weight is required')
        hover = 1./_finite_positive(thrust_to_weight, 'thrust_to_weight')
    hover = _finite_positive(hover, 'hover_thrust')

    drag = config.get('drag_coefficient')
    drag_source = 'report.config.drag_coefficient'
    if drag is None:
        drag = frame.get('drag_coefficient')
        drag_source = 'airframe.drag_coefficient'
    if drag is None:
        drag = airframe.get('drag_coefficient')
        drag_source = 'airframe.drag_coefficient'
    if drag is None:
        drag = report.get('theoretical_drag_coefficient')
        drag_source = 'report.theoretical_drag_coefficient'
    if drag is None:
        raise ValueError('drag_coefficient is required in config, airframe or report')
    drag = _finite_positive(drag, 'drag_coefficient')
    theoretical_drag = report.get('theoretical_drag_coefficient')
    theoretical_drag = (None if theoretical_drag is None
                        else _finite_positive(theoretical_drag, 'theoretical_drag_coefficient'))

    tilt = config.get('tilt_max_deg')
    if tilt is None:
        tilt = airframe.get('tilt_max_deg')
    if tilt is None:
        tilt = frame.get('tilt_max_deg')
    if tilt is None:
        raise ValueError('tilt_max_deg is required')
    tilt = float(tilt)
    if not math.isfinite(tilt) or not 0 < tilt < 90:
        raise ValueError('tilt_max_deg must be finite and in (0, 90)')

    thrust_min = config.get('thrust_min')
    if thrust_min is None:
        thrust_min = airframe.get('thrust_min')
    if thrust_min is None:
        thrust_min = frame.get('thrust_min')
    if thrust_min is None:
        raise ValueError('thrust_min is required')
    thrust_min = _finite_positive(thrust_min, 'thrust_min')

    thrust_max = config.get('thrust_max')
    if thrust_max is None:
        thrust_max = airframe.get('thrust_max')
    if thrust_max is None:
        thrust_max = frame.get('thrust_max')
    if thrust_max is None:
        raise ValueError('thrust_max is required')
    thrust_max = _finite_unit(thrust_max, 'thrust_max')
    if not thrust_min < hover < thrust_max:
        raise ValueError('thrust_min < hover_thrust < thrust_max is required')

    specific = t_max/mass
    drag_per_mass = drag/mass
    physical_xy = math.sqrt(max(0., specific**2-G**2))
    a_xy = min(physical_xy, G*math.sqrt(max(0., (thrust_max/hover)**2-1.)),
               G*math.tan(math.radians(tilt)) if tilt < 90 else math.inf)
    a_up = min(specific, G*thrust_max/hover)-G
    a_down = G*(1.-thrust_min/hover)
    allocation = calibration.get('allocation_parameters') or {}
    if not isinstance(allocation, dict):
        raise ValueError('allocation_parameters must be a mapping')
    pitch_arm, roll_arm = _rotor_arms(allocation)
    km = _rotor_km(allocation)
    rotor_max = t_max/4.
    torque_roll = 2.*rotor_max*roll_arm
    torque_pitch = 2.*rotor_max*pitch_arm
    torque_yaw = 2.*rotor_max*km

    inertia_value = None
    calibration_airframe = calibration.get('airframe')
    if isinstance(calibration_airframe, dict):
        inertia_value = calibration_airframe.get('aggregate_central_inertia_flu_kg_m2')
    if inertia_value is None:
        inertia_value = frame.get('inertia_cad_kg_m2')
    if inertia_value is None:
        inertia_value = airframe.get('inertia_cad_kg_m2')
    if inertia_value is None:
        raise ValueError('inertia tensor is required in calibration or airframe')
    inertia = _diagonal(inertia_value)
    if any(not math.isfinite(value) or value <= 0 for value in inertia):
        raise ValueError('inertia diagonal must be finite and positive')

    derived = dict(
        mass_kg=mass, maximum_thrust_n=t_max, hover_thrust=hover,
        thrust_to_weight=specific/G, specific_thrust_m_s2=specific,
        physical_horizontal_bound_m_s2=physical_xy,
        physical_up_bound_m_s2=specific-G, horizontal_bound_m_s2=a_xy,
        horizontal_bound_tilt_deg=math.degrees(math.atan2(a_xy, G)),
        up_bound_m_s2=a_up, down_bound_thrust_min_m_s2=a_down,
        drag_coefficient=drag, drag_coefficient_source=drag_source,
        theoretical_drag_coefficient=theoretical_drag,
        drag_per_mass_m_inv=drag_per_mass,
        drag_m_s2_at={str(speed): drag_per_mass*speed**2 for speed in (10, 20, 30)},
        zero_thrust_terminal_speed_m_s=math.sqrt(mass*G/drag),
        accel_max_horizontal_tilt_deg=None,
        accel_max_horizontal_thrust=None,
        accel_max_up_thrust=None,
        sustainable_speed_m_s={str(fmax): math.sqrt(fmax/drag_per_mass)
                               for fmax in (8., 10., 12., 15., 20.)},
        rotor_arm_pitch_m=pitch_arm, rotor_arm_roll_m=roll_arm, rotor_km_m=km,
        torque_roll_n_m=torque_roll, torque_pitch_n_m=torque_pitch,
        torque_yaw_n_m=torque_yaw,
        angular_accel_roll_rad_s2=torque_roll/inertia[0],
        angular_accel_pitch_rad_s2=torque_pitch/inertia[1],
        angular_accel_yaw_rad_s2=torque_yaw/inertia[2],
        inertia_diag_kg_m2=inertia,
        tilt_max_deg=tilt, thrust_min=thrust_min, thrust_max=thrust_max,
    )
    if guidance is not None:
        accel_max = float(guidance['accel_max'])
        derived['accel_max_horizontal_tilt_deg'] = math.degrees(math.atan2(accel_max, G))
        derived['accel_max_horizontal_thrust'] = _thrust_for_horizontal(accel_max, hover)
        derived['accel_max_up_thrust'] = (G+accel_max)*hover/G
        derived['accel_max_m_s2'] = accel_max
    warnings = []
    if theoretical_drag is not None and theoretical_drag != drag:
        warnings.append('theoretical drag coefficient differs from configured drag')
    if guidance is not None:
        accel_max = float(guidance['accel_max'])
        tracking = guidance['acceleration_tracking']
        if accel_max > a_xy:
            warnings.append('accel_max exceeds the horizontal thrust bound')
        if accel_max > a_up:
            warnings.append('accel_max exceeds the upward thrust bound')
        if tracking['integral_max'] >= tracking['correction_max']:
            warnings.append('integral_max is equal to or above correction_max')
    return dict(model='calibrated airframe; static bounds ignore attitude/motor transients',
                derived=derived, warnings=warnings)


def load(airframe_path=DEFAULT_AIRFRAME, report_path=None, guidance_path=None):
    airframe = yaml.safe_load(Path(airframe_path).read_text())
    report = json.loads(Path(report_path).read_text()) if report_path else {}
    guidance = yaml.safe_load(Path(guidance_path).read_text()) if guidance_path else None
    return bounds(airframe, report, guidance)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--airframe', type=Path, default=DEFAULT_AIRFRAME)
    parser.add_argument('--vehicle-report', type=Path, required=True)
    parser.add_argument('--guidance-config', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = load(args.airframe, args.vehicle_report, args.guidance_config)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({'warnings': result['warnings'],
                      'mass_kg': result['derived']['mass_kg'],
                      'specific_thrust_m_s2': result['derived']['specific_thrust_m_s2']},
                     indent=2))


if __name__ == '__main__':
    main()
