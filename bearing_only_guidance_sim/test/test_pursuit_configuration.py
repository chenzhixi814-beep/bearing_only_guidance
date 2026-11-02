"""Unified pursuit configuration and independent source selection."""
import pytest
import yaml
from algorithm_inputs import fixed_limits, fixed_camera
from guidance_node import Guidance
from static_constraints import load_limits


@pytest.mark.parametrize('truth', [True, False])
def test_source_and_shared_parameters(truth):
    limits = fixed_limits()
    limits['methods']['pursuit']['truth'] = truth
    limits['methods']['pn']['truth'] = not truth
    g = Guidance(method='pursuit', limits=limits, camera=fixed_camera())
    assert g.uses_truth is truth and g.selector.position_input is truth
    assert (g.speed, g.velocity_gain) == (20., 3.)


@pytest.mark.parametrize('value', [0, 1, 'false', None])
def test_truth_is_strict_boolean(tmp_path, value):
    limits = fixed_limits()
    limits['methods']['pursuit']['truth'] = value
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(limits))
    with pytest.raises(ValueError, match='truth must be boolean'):
        load_limits(path)


@pytest.mark.parametrize('name', ['pursuit_los', 'pursuit_truth'])
def test_retired_names_and_duplicate_configuration_rejected(tmp_path, name):
    limits = fixed_limits()
    with pytest.raises(ValueError, match='removed'):
        Guidance(method=name, limits=limits, camera=fixed_camera())
    limits['methods'][name] = dict(speed=1., velocity_gain=1.)
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(limits))
    with pytest.raises(ValueError, match='methods must define'):
        load_limits(path)


def test_pursuit_without_rate_or_observation_velocity():
    from test_los_guidance import feed, tick, T
    from bearing_only_guidance_msgs.msg import LosEstimate
    limits = fixed_limits()
    limits['methods']['pursuit']['truth'] = False
    limits['accel_max'] = 30.
    g = Guidance(method='pursuit', limits=limits, camera=fixed_camera())
    m = feed(g, T, status=LosEstimate.WAITING_RATE, rate=False)
    m.velocity_valid = False
    m.velocity_at_observation = [float('nan')]*3
    m.los_rate_ned = [float('nan')]*3
    assert tick(g, T)[0].state == 'tracking'
    assert g.constraint_diagnostic['nominal'] == pytest.approx([30., 0., 0.])
