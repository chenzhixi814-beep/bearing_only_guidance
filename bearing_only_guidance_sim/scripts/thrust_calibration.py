"""Fail-closed calibration for the self-contained project quadrotor SDF."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

G = 9.80665


def calibrate_model(model_path):
    model_path = Path(model_path)
    model = ET.parse(model_path).getroot().find('model')
    base = model
    if model is None or model.findall('include') or model.findall('model'):
        raise ValueError('calibration requires one self-contained model')
    links = model.findall('link')
    if {link.get('name') for link in links} != {'base_link', *(f'rotor_{i}' for i in range(4))}:
        raise ValueError('unsupported model links for thrust calibration')
    def upright(element):
        pose = element.find('pose')
        if pose is None:
            return True
        values = tuple(map(float, (pose.text or '').split()))
        return (len(values) == 6 and all(math.isfinite(v) for v in values)
                and not pose.attrib and all(abs(v) < 1e-9 for v in values[3:]))
    if (not all(upright(e) for e in [model, *links])
            or base.findtext('static', 'false') != 'false'
            or any(link.findtext('gravity', 'true') != 'true' for link in links)):
        raise ValueError('unsupported model orientation/static/gravity for calibration')
    masses = [float(link.findtext('inertial/mass', 'nan')) for link in links]
    motors = model.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    if len(motors) != 4 or {m.findtext('motorNumber') for m in motors} != set('0123'):
        raise ValueError('thrust calibration requires four distinct motors')
    constants, maxima = [], []
    for motor in motors:
        i = motor.findtext('motorNumber')
        joint = base.find(f"joint[@name='rotor_{i}_joint']")
        axis = () if joint is None else tuple(map(float, joint.findtext('axis/xyz', '').split()))
        if (motor.findtext('motorType') != 'velocity' or motor.findtext('linkName') != f'rotor_{i}'
                or motor.findtext('jointName') != f'rotor_{i}_joint' or axis != (0., 0., 1.)
                or not upright(joint) or joint.find('axis/xyz').attrib
                or base.find(f"link[@name='rotor_{i}']/pose") is not None
                and any(abs(v) > 1e-9 for v in map(float, base.findtext(f"link[@name='rotor_{i}']/pose").split()[3:]))):
            raise ValueError('unsupported motor geometry/type for thrust calibration')
        constants.append(float(motor.findtext('motorConstant', 'nan')))
        maxima.append(float(motor.findtext('maxRotVelocity', 'nan')))
    if not all(math.isfinite(v) and v > 0 for v in masses + constants + maxima):
        raise ValueError('invalid model mass/motor parameters')
    if len(set(constants)) != 1 or len(set(maxima)) != 1:
        raise ValueError('thrust calibration requires identical motors')
    mass = sum(masses)
    hover = mass * G / sum(k*w*w for k, w in zip(constants, maxima))
    if not 0 < hover < 1:
        raise ValueError('model cannot hover within normalized thrust bounds')
    return dict(mass_kg=mass, motor_constant=constants[0], max_rot_velocity=maxima[0],
                hover_thrust=hover, base_sdf=str(model_path.resolve()),
                thrust_model_factor=1., motor_min=0.)
