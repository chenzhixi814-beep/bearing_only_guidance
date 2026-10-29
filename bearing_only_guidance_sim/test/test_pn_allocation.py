"""Selectable PN law dispatch, lateral priority and LOS-rate robustness."""
import json
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import (LAW_ALLOCATED, LAW_LEGACY, acceleration, acceleration_legacy,
                     geometry, pn_acceleration, validate_law)
from static_constraints import nominal

A = 30.
CONFIG = dict(gain=6., closing_speed=30., closing_speed_gain=1.,
              forward_accel_min=2., forward_accel_max=15., startup_speed=2.)
LEGACY = dict(CONFIG, legacy_forward_accel=20., law=LAW_LEGACY)
ALLOCATED = dict(LEGACY, law=LAW_ALLOCATED)


def diagnostic(**updates):
    base = dict(gain=6., closing_speed=30., closing_speed_gain=1.,
                forward_accel_min=2., forward_accel_max=15., startup_speed=2.)
    base.update(updates)
    return base


def test_dispatch_matches_selected_law():
    geo = geometry((10, 0, 0), (-5, 2, 0))
    own = (5., -2., 0.)
    legacy = pn_acceleration(LAW_LEGACY, geo, own, LEGACY, A)
    assert legacy[0] == pytest.approx(acceleration_legacy(geo, 6., 20., A)[0])
    assert legacy[2]['formula'] == 'legacy_fixed_forward'
    allocated = pn_acceleration(LAW_ALLOCATED, geo, own, ALLOCATED, A)
    assert allocated[0] == pytest.approx(acceleration(geo, own, CONFIG, A)[0])
    assert allocated[2]['formula'] == 'priority_allocation'
    with pytest.raises(ValueError, match='PN law'):
        pn_acceleration('not-a-law', geo, own, ALLOCATED, A)
    assert validate_law(LAW_LEGACY) == LAW_LEGACY


def test_lateral_priority_retains_lateral_and_fills_forward():
    geo = geometry((10, 0, 0), (-5, 4, 0))
    command, _, d = pn_acceleration(LAW_ALLOCATED, geo, (5., -4., 0.), ALLOCATED, A)
    assert d['forward_desired'] == pytest.approx(15.)
    assert math.hypot(*d['lateral_allocated']) == pytest.approx(12.)
    assert d['forward_allocated'] == pytest.approx(15.)
    assert math.hypot(*command) <= A + 1e-9
    # The lateral request is not scaled by the forward request.
    assert d['lateral_allocated'] == pytest.approx(d['lateral_raw'])


def test_startup_reserve_floors_forward():
    config = diagnostic(closing_speed=6., closing_speed_gain=.1, law=LAW_ALLOCATED)
    geo = geometry((10, 0, 0), (-5, 4, 0))
    _, _, d = pn_acceleration(LAW_ALLOCATED, geo, (.5, 0., 0.), config, A)
    assert d['startup_reserve_enabled']
    assert d['forward_desired'] == pytest.approx(2.)
    assert d['forward_allocated'] == pytest.approx(2.)


def test_nonpositive_closing_zeroes_lateral_and_keeps_forward():
    geo = geometry((10, 0, 0), (5, 4, 0))
    command, _, d = pn_acceleration(LAW_ALLOCATED, geo, (5., 4., 0.), ALLOCATED, A)
    assert d['lateral_allocated'] == pytest.approx((0., 0., 0.))
    assert d['forward_allocated'] > 0
    assert command[0] == pytest.approx(d['forward_allocated'])


def test_lateral_demand_can_consume_full_budget():
    geo = geometry((10, 0, 0), (-5, 200, 0))
    command, _, d = pn_acceleration(LAW_ALLOCATED, geo, (5., -200., 0.), ALLOCATED, A)
    assert math.hypot(*d['lateral_allocated']) == pytest.approx(A)
    assert d['forward_allocated'] == 0.
    assert math.hypot(*command) == pytest.approx(A)


def test_small_radial_rate_is_projected_and_reported():
    angles = (0., 0., 0., 0., False)
    projected = pn_acceleration(LAW_ALLOCATED, ((1., 0., 0.), (1e-5, .2, 0.), 5., angles),
                                (5., 0., 0.), ALLOCATED, A)
    clean = pn_acceleration(LAW_ALLOCATED, ((1., 0., 0.), (0., .2, 0.), 5., angles),
                            (5., 0., 0.), ALLOCATED, A)
    assert projected[2]['rate_radial'] == pytest.approx(1e-5)
    assert projected[0] == pytest.approx(clean[0])


def test_gross_radial_rate_is_rejected():
    angles = (0., 0., 0., 0., False)
    with pytest.raises(ValueError, match='orthogonal'):
        pn_acceleration(LAW_ALLOCATED, ((1., 0., 0.), (1e-2, .2, 0.), 5., angles),
                        (5., 0., 0.), ALLOCATED, A)


def test_non_unit_los_is_rejected():
    angles = (0., 0., 0., 0., False)
    with pytest.raises(ValueError, match='unit vector'):
        pn_acceleration(LAW_ALLOCATED, ((2., 0., 0.), (0., .2, 0.), 5., angles),
                        (5., 0., 0.), ALLOCATED, A)


def test_allocation_diagnostics_are_json_safe():
    _, _, d = pn_acceleration(LAW_ALLOCATED, geometry((10, 0, 0), (-5, 4, 0)),
                              (5., -4., 0.), ALLOCATED, A)
    assert d['formula'] == 'priority_allocation'
    assert d['gain'] == 6. and d['accel_max'] == A and d['saturation_ratio'] is None
    assert 'rate_radial' in d and 'allocation_limited' in d
    json.loads(json.dumps(d, allow_nan=False))


def test_nominal_dispatches_both_pn_methods():
    geo = geometry((10, 0, 0), (-5, 4, 0))
    own = (5., -4., 0.)
    truth = nominal('pn_truth', geo, own, (0., 0., 0.), 1., 1., A, ALLOCATED)
    los = nominal('pn_los', geo, own, (0., 0., 0.), 1., 1., A, ALLOCATED)
    assert truth == pytest.approx(los)
    assert truth == pytest.approx(pn_acceleration(LAW_ALLOCATED, geo, own, ALLOCATED, A)[0])


def test_guidance_node_reports_allocated_law():
    from algorithm_inputs import fixed_limits as load_limits
    from algorithm_inputs import make_guidance as Guidance
    from test_pn_guidance import feed
    limits = load_limits()
    limits['methods']['pn_truth']['law'] = LAW_ALLOCATED
    g = Guidance(method='pn_truth', limits=limits)
    feed(g, 10**9, True, r=(10., 0., -10.))
    status, _, sp, _ = g.tick(10**9)
    assert status.state == 'tracking' and sp is not None
    d = g.constraint_diagnostic
    assert d['pn_law'] == LAW_ALLOCATED
    assert d['pn_allocation']['formula'] == 'priority_allocation'
    assert d['saturation_ratio'] is None
    g.published(sp)
    assert json.loads(json.dumps(d, allow_nan=False))['executed'] is not None


def test_load_limits_defaults_and_rejects_bad_law(tmp_path):
    import yaml
    from algorithm_inputs import fixed_limits as load_limits
    config = load_limits()
    assert config['methods']['pn_truth']['law'] == LAW_LEGACY
    assert config['methods']['pn_los']['law'] == LAW_LEGACY
    path = tmp_path/'guidance.yaml'
    config['methods']['pn_truth']['law'] = 'not-a-law'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='PN law'):
        load_limits(path)
    # Archived configs without law still load and keep the legacy default.
    config = load_limits()
    config['methods']['pn_truth'].pop('law')
    config['methods']['pn_los'].pop('law')
    path.write_text(yaml.safe_dump(config))
    loaded = load_limits(path)
    assert 'law' not in loaded['methods']['pn_truth']
    assert 'law' not in loaded['methods']['pn_los']


def test_replay_reproduces_recorded_legacy_nominal(tmp_path):
    import yaml
    from algorithm_inputs import fixed_limits
    from replay_pn_laws import (load_trial, replay, reproduction,
                                summarize_samples, validated_config)
    raw = yaml.safe_load((Path(__file__).resolve().parents[1] /
                          'config/guidance.yaml').read_text())
    (tmp_path/'guidance.yaml').write_text(yaml.safe_dump(raw))
    rows = []
    truth = []
    for i in range(3):
        stamp = 10**9+i*20_000_000
        relative = (10.-i, 0., 0.)
        velocity = (-1., 0., 0.)
        own = (-velocity[0], -velocity[1], -velocity[2])
        geo = geometry(relative, velocity)
        command = pn_acceleration(LAW_LEGACY, geo, own, raw['methods']['pn_truth'],
                                  raw['accel_max'])[0]
        rows.append(dict(control_stamp_ns=stamp, source_stamp_ns=stamp,
                         method='pn_truth', nominal=list(command),
                         executed=dict(interface='tracking', acceleration=list(command))))
        truth.append(dict(stamp_ns=stamp, relative_position=list(relative),
                          relative_velocity=list(velocity), velocity_ned=list(own)))
    (tmp_path/'constraints.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    (tmp_path/'truth.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in truth))
    trial = load_trial(tmp_path, 'tracking')
    config, maximum = validated_config(trial['raw'], 'pn_truth')
    check = reproduction(trial, config, maximum)
    assert check['samples'] == 3
    assert check['max_abs_error'] == pytest.approx(0., abs=1e-6)
    samples, errors = replay(trial, config, maximum, LAW_LEGACY, LAW_ALLOCATED)
    assert len(samples) == 3 and errors == 0
    metrics = summarize_samples(samples, LAW_LEGACY, LAW_ALLOCATED, config, maximum, errors)
    assert metrics['samples'] == 3
    assert metrics['forward_allocated_mean']['a'] > metrics['forward_allocated_mean']['b']
    assert metrics['legacy_scale_mean'] is not None
    json.loads(json.dumps(metrics, allow_nan=False))
