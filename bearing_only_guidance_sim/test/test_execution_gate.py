"""Execution-gate regressions: first-frame projection, radial scaling, interfaces."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from acceleration_tracking import envelope_feasible, envelope_reasons, limit_command
from static_constraints import G, acceleration_attitude, load_limits
from algorithm_inputs import make_guidance as Guidance
from test_pn_guidance import feed


def source_limits():
    return load_limits()


def test_first_frame_projection_regression():
    limits = source_limits()
    raw = (4.130603790283203, -55.96089553833008, 21.244203567504883)
    assert envelope_reasons(raw, 0., limits, limits['accel_max']) == ['mapping_invalid']
    final = limit_command(raw, 0., limits, limits['accel_max'])
    assert final == pytest.approx((1.3906, -18.8391, 7.1518), abs=2e-3)
    scale = math.hypot(*final) / math.hypot(*raw)
    assert scale == pytest.approx(0.3366, abs=2e-4)
    assert envelope_feasible(final, 0., limits, limits['accel_max'])
    _, tilt, thrust = acceleration_attitude(final, 0., limits)
    assert math.degrees(tilt) == pytest.approx(82., abs=1e-6)
    assert thrust == pytest.approx(0.3242, abs=2e-4)
    assert math.hypot(*final) == pytest.approx(20.20, abs=5e-3)
    # Radial scaling preserves the raw direction; no lateral/forward reallocation.
    assert all(abs(f - scale*r) <= 2e-5 for f, r in zip(final, raw))


def test_limit_command_noop_for_feasible_command():
    limits = source_limits()
    command = (2., -3., -1.)
    assert envelope_feasible(command, 0., limits, limits['accel_max'])
    final = limit_command(command, 0., limits, limits['accel_max'])
    assert tuple(final) == pytest.approx(command, abs=1e-9)
    zero = limit_command((0., 0., 0.), 0., limits, limits['accel_max'])
    assert tuple(zero) == pytest.approx((0., 0., 0.), abs=1e-12)


def test_limit_command_recovers_thrust_bounds():
    limits = source_limits()
    near_g = (0.5, 0., 9.7)
    assert 'thrust_min' in envelope_reasons(near_g, 0., limits, limits['accel_max'])
    final = limit_command(near_g, 0., limits, limits['accel_max'])
    assert envelope_feasible(final, 0., limits, limits['accel_max'])
    climb = (0., 0., -100.)
    assert 'thrust_max' in envelope_reasons(climb, 0., limits, limits['accel_max'])
    final = limit_command(climb, 0., limits, limits['accel_max'])
    assert envelope_feasible(final, 0., limits, limits['accel_max'])


def test_execution_gate_projects_infeasible_pn_and_marks_diagnostic():
    limits = source_limits()
    g = Guidance(method='pn', limits=limits)
    feed(g, 10**9, True, r=(10., 0., 10.))
    status, hb, sp, _ = g.tick(10**9)
    assert sp is not None
    diagnostic = g.constraint_diagnostic
    assert diagnostic['nominal'][2] > G
    assert diagnostic['execution']['input_feasible'] is False
    assert diagnostic['execution']['output_feasible'] is True
    assert diagnostic['execution']['projected'] is True
    assert 'mapping_invalid' in diagnostic['execution']['limit_reasons']
    assert diagnostic['execution_validation'] is True
    assert diagnostic['execution_constraints_checked'] is True
    assert diagnostic['selected'][:3] == pytest.approx(sp.acceleration, abs=1e-6)
    _, tilt, thrust = acceleration_attitude(sp.acceleration, diagnostic['selected'][3], limits)
    assert tilt <= math.radians(limits['tilt_max_deg']) + 1e-9
    assert limits['thrust_min'] - 1e-9 <= thrust <= limits['thrust_max'] + 1e-9


def test_execution_gate_noop_and_float32_only():
    limits = source_limits()
    g = Guidance(method='pn', limits=limits)
    feed(g, 10**9, True, r=(100., 0., 0.), v=(-95., 0., 0.))
    status, hb, sp, _ = g.tick(10**9)
    assert sp is not None
    diagnostic = g.constraint_diagnostic
    assert diagnostic['execution']['input_feasible'] is True
    assert diagnostic['execution']['output_feasible'] is True
    assert diagnostic['execution']['projected'] is False
    assert diagnostic['nominal'] == pytest.approx(diagnostic['selected'][:3], abs=1e-6)
    if any(a != b for a, b in zip(diagnostic['selected'][:3], diagnostic['nominal'])):
        assert diagnostic['execution']['float32_adjusted'] is True


@pytest.mark.parametrize('method', ['pn', 'pursuit', 'parallel_truth'])
def test_execution_gate_all_methods(method):
    limits = source_limits()
    g = Guidance(method=method, limits=limits)
    feed(g, 10**9, True, r=(10., 0., 10.))
    status, hb, sp, _ = g.tick(10**9)
    if sp is None:
        assert g.constraint_diagnostic['execution_constraints_checked'] is False
        return
    diagnostic = g.constraint_diagnostic
    assert diagnostic['execution_constraints_checked'] is True
    assert diagnostic['execution_validation'] is True
    assert diagnostic['execution']['output_feasible'] is True
    assert math.hypot(*sp.acceleration) <= limits['accel_max'] + 1e-6


def test_holding_and_mapping_wait_are_not_execution_checked():
    limits = source_limits()
    limits['enable_fov_constraints'] = True
    g = Guidance(method='pn', limits=limits)
    feed(g, 10**9, True, r=(0., 0., 10.))
    status, hb, sp, _ = g.tick(10**9)
    if status.state == 'holding':
        assert g.constraint_diagnostic['execution_constraints_checked'] is False
        assert g.constraint_diagnostic['execution_validation'] is None
        assert sp is not None and all(math.isnan(x) for x in sp.acceleration)
    else:
        assert g.constraint_diagnostic['execution_constraints_checked'] is True
