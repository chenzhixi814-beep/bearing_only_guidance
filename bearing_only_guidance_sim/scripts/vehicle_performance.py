"""Project self-contained performance model; never edits upstream PX4 assets."""
import json
import math
from pathlib import Path
import shutil
import warnings
import xml.etree.ElementTree as ET
import yaml
from thrust_calibration import calibrate_model, G


def load_performance(path):
    path = Path(path).resolve()
    config = yaml.safe_load(path.read_text())
    if isinstance(config, dict) and 'rate_gain_initial' in config:
        raise ValueError('rate_gain_initial 已迁移到 custom_drone.yaml 的 parameters')
    if isinstance(config, dict) and 'tilt_max_deg' in config:
        config.pop('tilt_max_deg')
        warnings.warn('deprecated vehicle tilt_max_deg ignored; PX4 manages MPC_TILTMAX_AIR',
                      stacklevel=2)
    required = {'thrust_to_weight', 'level_speed_m_s', 'drag_coefficient', 'speed_max', 'failure_angle_deg', 'thrust_min', 'thrust_max', 'speed_max_up', 'speed_max_down'}
    if not isinstance(config, dict) or not required <= set(config) or set(config)-required-{'airframe', 'moment_constant', 'parameters'}:
        raise ValueError('invalid vehicle performance fields')
    if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for k, v in config.items() if k not in ('airframe', 'parameters')):
        raise ValueError('performance values must be finite and positive')
    if not (config['thrust_to_weight'] > 1 and 0 < config['failure_angle_deg'] < 90
            and 0 < config['thrust_min'] < 1/config['thrust_to_weight'] < config['thrust_max'] <= 1
            and config['level_speed_m_s'] <= config['speed_max']):
        raise ValueError('invalid performance bounds')
    if 'parameters' in config:
        from vehicle_parameters import load_parameters
        load_parameters(config)
    if 'airframe' in config:
        if not isinstance(config['airframe'], dict):
            raise ValueError('airframe must be a mapping')
        config['airframe_config'] = str(path)
    return config


def prepare_performance(px4_dir, overlay, config, plugin):
    overlay = Path(overlay)
    overlay.mkdir(parents=True, exist_ok=True)
    source = Path(__file__).resolve().parents[1]/'models/custom_drone'
    destination = overlay/'custom_drone'
    shutil.copytree(source, destination)
    model_path = destination/'model.sdf'
    if not config.get('airframe_config'):
        raise ValueError('custom_drone requires airframe configuration')
    from custom_airframe import apply_airframe
    airframe = apply_airframe(model_path, config['airframe_config'])
    original = calibrate_model(model_path)
    tree = ET.parse(model_path)
    model = tree.getroot().find('model')
    thrust = original['mass_kg']*G*config['thrust_to_weight']
    constant = thrust/(4*original['max_rot_velocity']**2)
    for motor in model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']"):
        motor.find('motorConstant').text = str(constant)
        if 'moment_constant' in config:
            moment = motor.find('momentConstant')
            if moment is None:
                moment = ET.SubElement(motor, 'momentConstant')
            moment.text = str(config['moment_constant'])
        for tag in ('rotorDragCoefficient', 'rollingMomentCoefficient'):
            element = motor.find(tag)
            if element is not None:
                element.text = '0'
    drag = ET.SubElement(model, 'plugin', filename=str(plugin), name='bearing_only_guidance::QuadraticDrag')
    ET.SubElement(drag, 'coefficient').text = str(config['drag_coefficient'])
    tree.write(model_path, encoding='unicode', xml_declaration=True)
    calibration = calibrate_model(model_path)
    moments = [float(m.findtext('momentConstant')) for m in model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
               if m.find('momentConstant') is not None]
    if moments:
        if len(moments) != 4 or len(set(moments)) != 1 or not math.isfinite(moments[0]) or moments[0] <= 0:
            raise ValueError('custom allocation requires identical positive moment constants')
        calibration['moment_constant'] = moments[0]
    if airframe:
        from custom_airframe import allocation_parameters
        if not moments:
            raise ValueError('custom allocation requires moment constants')
        calibration['airframe'] = airframe
        calibration['allocation_parameters'] = allocation_parameters(airframe, moments[0])
    report = dict(config=config, calibration=calibration, maximum_thrust_n=thrust,
                  theoretical_drag_coefficient=original['mass_kg']*G*math.sqrt(config['thrust_to_weight']**2-1)/config['level_speed_m_s']**2,
                  pn_forward_at_20_m_s=config['drag_coefficient']*400/original['mass_kg'],
                  status='theoretical_initial_configuration_not_flight_validated')
    (overlay.parent/'vehicle_performance.resolved.json').write_text(json.dumps(report, indent=2)+'\n')
    return calibration
