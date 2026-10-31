"""Derived vehicle bounds from the calibrated airframe and performance report."""
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from vehicle_bounds import bounds

AIRFRAME = Path(__file__).resolve().parents[1] / 'config/custom_drone.yaml'


def report():
    return {
        'config': {'thrust_to_weight': 6., 'drag_coefficient': 0.02313784476670373,
                   'tilt_max_deg': 82., 'thrust_min': .03, 'thrust_max': 1.},
        'calibration': {
            'mass_kg': 1.2309012, 'hover_thrust': 1/6,
            'motor_constant': 1.810652587947e-5, 'max_rot_velocity': 1000.,
            'airframe': {'aggregate_central_inertia_flu_kg_m2': [
                [0.0099430067, -2.045312e-5, 4.266409e-5],
                [-2.045312e-5, 0.010027663, 1.598129e-5],
                [4.266409e-5, 1.598129e-5, 0.005744219]]},
            'allocation_parameters': {
                'CA_ROTOR0_PX': 0.083014331, 'CA_ROTOR0_PY': 0.082652048, 'CA_ROTOR0_KM': 0.016,
                'CA_ROTOR1_PX': -0.082448656, 'CA_ROTOR1_PY': -0.082810939, 'CA_ROTOR1_KM': 0.016,
                'CA_ROTOR2_PX': 0.083014331, 'CA_ROTOR2_PY': -0.082810939, 'CA_ROTOR2_KM': -0.016,
                'CA_ROTOR3_PX': -0.082448656, 'CA_ROTOR3_PY': 0.082652048, 'CA_ROTOR3_KM': -0.016}},
        'maximum_thrust_n': 72.42610351788,
        'theoretical_drag_coefficient': 0.02313784476670373,
    }


def guidance(accel=30., command=30., integral=20., correction=20.):
    return {'accel_max': accel, 'acceleration_tracking': {
        'command_accel_max': command, 'integral_max': integral,
        'correction_max': correction}}


def test_derived_bounds():
    result = bounds(yaml.safe_load(AIRFRAME.read_text()), report(), guidance())
    d = result['derived']
    assert d['specific_thrust_m_s2'] == pytest.approx(58.84, abs=.01)
    assert d['horizontal_bound_m_s2'] == pytest.approx(58.02, abs=.01)
    assert d['up_bound_m_s2'] == pytest.approx(49.03, abs=.01)
    assert d['down_bound_thrust_min_m_s2'] == pytest.approx(8.04, abs=.01)
    assert d['drag_per_mass_m_inv'] == pytest.approx(.0187975, abs=1e-6)
    assert d['drag_m_s2_at']['20'] == pytest.approx(7.519, abs=.01)
    assert d['sustainable_speed_m_s']['15.0'] == pytest.approx(28.25, abs=.01)
    assert d['accel_max_horizontal_tilt_deg'] == pytest.approx(71.9, abs=.1)
    assert d['accel_max_horizontal_thrust'] == pytest.approx(.5364, abs=1e-3)
    assert d['angular_accel_roll_rad_s2'] == pytest.approx(301.6, abs=1.)
    assert result['warnings'] == ['integral_max is equal to or above correction_max']


def test_bound_warnings():
    result = bounds(yaml.safe_load(AIRFRAME.read_text()), report(),
                    guidance(accel=60., command=60.))
    assert any('horizontal' in warning for warning in result['warnings'])
    assert any('upward' in warning for warning in result['warnings'])


def test_configuration_limits_bind_before_physical_limits():
    data = report()
    data['config']['tilt_max_deg'] = 45.
    result = bounds(yaml.safe_load(AIRFRAME.read_text()), data)['derived']
    assert result['horizontal_bound_m_s2'] == pytest.approx(9.80665)
    assert result['physical_horizontal_bound_m_s2'] > 50
    data['config']['thrust_max'] = .2
    result = bounds(yaml.safe_load(AIRFRAME.read_text()), data)['derived']
    assert result['horizontal_bound_m_s2'] < 9.80665
