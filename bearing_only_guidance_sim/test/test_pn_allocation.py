"""Selectable PN law dispatch, lateral priority and LOS-rate robustness."""
import json
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import acceleration, geometry
from static_constraints import nominal

A = 30.
CONFIG = dict(gain=6., closing_speed=30., closing_speed_gain=1.,
              forward_accel_min=2., startup_speed=2.)
ALLOCATED = dict(CONFIG)


def diagnostic(**updates):
    base = dict(gain=6., closing_speed=30., closing_speed_gain=1.,
                forward_accel_min=2., startup_speed=2.)
    base.update(updates)
    return base


def test_lateral_priority_retains_lateral_and_fills_forward():
    geo = geometry((10, 0, 0), (-5, 4, 0))
    command, _, d = acceleration(geo, (5., -4., 0.), ALLOCATED, A)
    assert d['forward_desired'] == pytest.approx(25.)
    assert math.hypot(*d['lateral_allocated']) == pytest.approx(12.)
    assert d['forward_allocated'] == pytest.approx(25.)
    assert math.hypot(*command) <= A + 1e-9
    # The lateral request is not scaled by the forward request.
    assert d['lateral_allocated'] == pytest.approx(d['lateral_raw'])


def test_startup_reserve_floors_forward():
    config = diagnostic(closing_speed=6., closing_speed_gain=.1)
    geo = geometry((10, 0, 0), (-5, 4, 0))
    _, _, d = acceleration(geo, (.5, 0., 0.), config, A)
    assert d['startup_reserve_enabled']
    assert d['forward_desired'] == pytest.approx(2.)
    assert d['forward_allocated'] == pytest.approx(2.)


def test_nonpositive_closing_zeroes_lateral_and_keeps_forward():
    geo = geometry((10, 0, 0), (5, 4, 0))
    command, _, d = acceleration(geo, (5., 4., 0.), ALLOCATED, A)
    assert d['lateral_allocated'] == pytest.approx((0., 0., 0.))
    assert d['forward_allocated'] > 0
    assert command[0] == pytest.approx(d['forward_allocated'])


def test_lateral_demand_can_consume_full_budget():
    geo = geometry((10, 0, 0), (-5, 200, 0))
    command, _, d = acceleration(geo, (5., -200., 0.), ALLOCATED, A)
    assert math.hypot(*d['lateral_allocated']) == pytest.approx(A)
    assert d['forward_allocated'] == 0.
    assert math.hypot(*command) == pytest.approx(A)


def test_small_radial_rate_is_projected_and_reported():
    angles = (0., 0., 0., 0., False)
    projected = acceleration(((1., 0., 0.), (1e-5, .2, 0.), 5., angles),
                                (5., 0., 0.), ALLOCATED, A)
    clean = acceleration(((1., 0., 0.), (0., .2, 0.), 5., angles),
                            (5., 0., 0.), ALLOCATED, A)
    assert projected[2]['rate_radial'] == pytest.approx(1e-5)
    assert projected[0] == pytest.approx(clean[0])


def test_gross_radial_rate_is_rejected():
    angles = (0., 0., 0., 0., False)
    with pytest.raises(ValueError, match='orthogonal'):
        acceleration(((1., 0., 0.), (1e-2, .2, 0.), 5., angles),
                        (5., 0., 0.), ALLOCATED, A)


def test_non_unit_los_is_rejected():
    angles = (0., 0., 0., 0., False)
    with pytest.raises(ValueError, match='unit vector'):
        acceleration(((2., 0., 0.), (0., .2, 0.), 5., angles),
                        (5., 0., 0.), ALLOCATED, A)


def test_allocation_diagnostics_are_json_safe():
    _, _, d = acceleration(geometry((10, 0, 0), (-5, 4, 0)),
                              (5., -4., 0.), ALLOCATED, A)
    assert d['formula'] == 'priority_allocation'
    assert d['gain'] == 6. and d['accel_max'] == A and d['saturation_ratio'] is None
    assert 'rate_radial' in d and 'allocation_limited' in d
    json.loads(json.dumps(d, allow_nan=False))


def test_nominal_dispatches_both_pn_methods():
    geo = geometry((10, 0, 0), (-5, 4, 0))
    own = (5., -4., 0.)
    truth = nominal('pn', geo, own, (0., 0., 0.), 1., 1., A, ALLOCATED)
    los = nominal('pn', geo, own, (0., 0., 0.), 1., 1., A, ALLOCATED)
    assert truth == pytest.approx(los)
    assert truth == pytest.approx(acceleration(geo, own, ALLOCATED, A)[0])


def test_guidance_node_reports_allocated_law():
    from algorithm_inputs import fixed_limits as load_limits
    from algorithm_inputs import make_guidance as Guidance
    from test_pn_guidance import feed
    limits = load_limits()
    limits['methods']['pn']['truth'] = True
    g = Guidance(method='pn_truth', limits=limits)
    feed(g, 10**9, True, r=(10., 0., -10.))
    status, _, sp, _ = g.tick(10**9)
    assert status.state == 'tracking' and sp is not None
    d = g.constraint_diagnostic
    assert d['pn_law'] == 'priority_allocation'
    assert d['pn_allocation']['formula'] == 'priority_allocation'
    assert d['saturation_ratio'] is None
    g.published(sp)
    assert json.loads(json.dumps(d, allow_nan=False))['executed'] is not None


@pytest.mark.parametrize('reserve', [0., 2., A])
@pytest.mark.parametrize('speed', [0., 1.999, 2., 2.001])
@pytest.mark.parametrize('closing', [0., 5., 30., 40.])
def test_public_budget_startup_boundaries(reserve, speed, closing):
    config = diagnostic(forward_accel_min=reserve)
    geo = ((1., 0., 0.), (0., 100., 0.), closing, (0., 0., 0., 0., True))
    command, _, d = acceleration(geo, (0., speed, 0.), config, A)
    assert math.hypot(*command) <= A+1e-7
    startup = speed < 2. and closing < 30.
    assert d['startup_reserve_enabled'] == startup
    if startup:
        assert command[0] >= reserve-1e-7
    # Independent legacy allocation with old forward cap equal to public A.
    floor = reserve if startup else 0.
    lateral = min(6.*max(closing, 0.)*100., math.sqrt(A*A-floor*floor))
    forward = min(A, max(floor, max(30.-closing, 0.)), math.sqrt(max(0., A*A-lateral*lateral)))
    assert command == pytest.approx((forward, lateral, 0.))
