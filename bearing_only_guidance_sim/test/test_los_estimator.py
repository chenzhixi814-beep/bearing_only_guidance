"""Analytic local-NED estimator tests; no Gazebo/world-frame comparison."""
import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from guidance_math import bearing
from los_estimator_core import (LosEstimator, direction, OK, TARGET_LOST,
    WAITING_ATTITUDE, WAITING_RATE, INPUT_TIMEOUT, RESET, INVALID_INPUT)

T = 1_000_000_000


def sample(e, t, az=.2, el=.3, q=(1., 0., 0., 0.), velocity=(3., 1., -2.)):
    u, _ = direction(az, el, 0., 0.)
    beta, alpha = bearing(u, q, e.tilt)
    e.attitude(t, q)
    e.velocity(t, velocity)
    e.observe(t, alpha, beta, True, 'test', 1)
    return e.tick(t)


def test_decoupling_and_second_frame_nonuniform_initialization():
    e = LosEstimator(tilt=.4)
    q = (.5, .5, .5, .5)
    a = sample(e, T, q=q)
    assert a.los_valid and not a.rate_valid and a.velocity_valid
    b = sample(e, T+30_000_000, az=.212, el=.294, q=q)
    assert (b.azimuth_rate, b.elevation_rate) == pytest.approx((.4, -.2))
    c = sample(e, T+70_000_000, az=.228, el=.286, q=q)
    assert c.status == OK
    assert c.los_ned == pytest.approx(direction(.228, .286, 0., 0.)[0])
    assert sum(u*d for u, d in zip(c.los_ned, c.los_rate_ned)) == pytest.approx(0., abs=1e-14)
    eps = 1e-6
    before = direction(c.azimuth-c.azimuth_rate*eps, c.elevation-c.elevation_rate*eps, 0, 0)[0]
    after = direction(c.azimuth+c.azimuth_rate*eps, c.elevation+c.elevation_rate*eps, 0, 0)[0]
    assert c.los_rate_ned == pytest.approx([(b-a)/(2*eps) for a, b in zip(before, after)], abs=1e-9)


def test_standard_alpha_beta_residual():
    e = LosEstimator(alpha=.85, beta=.05)
    sample(e, T, az=0, el=0)
    sample(e, T+20_000_000, az=.02, el=0)
    r = sample(e, T+60_000_000, az=.10, el=0)
    assert r.azimuth == pytest.approx(.06+.85*.04)
    assert r.azimuth_rate == pytest.approx(1+.05*.04/.04)


def test_wrap_duplicate_and_publication_does_not_refilter():
    e = LosEstimator()
    sample(e, T, az=math.pi-.01)
    r = sample(e, T+20_000_000, az=-math.pi+.01)
    assert r.azimuth_rate == pytest.approx(1.)
    e.observe(T+20_000_000, 0., 0., False, 'test', 1)
    again = e.tick(T+25_000_000)
    assert again.los_ned == r.los_ned and again.rate_valid
    assert again.stamp == r.stamp and again.publish_stamp != r.publish_stamp


def test_bracket_no_extrapolation_and_future_samples():
    e = LosEstimator()
    e.attitude(T, (1, 0, 0, 0))
    e.velocity(T, (1, 2, 3))
    beta, alpha = bearing((1, 1, -1), (1, 0, 0, 0))
    e.observe(T+20_000_000, alpha, beta, True)
    assert not e.tick(T).los_valid
    e.attitude(T+40_000_000, (1, 0, 0, 0))
    assert e.tick(T+20_000_000).status == WAITING_ATTITUDE
    r = e.tick(T+40_000_000)
    assert r.los_valid and r.stamp == T+20_000_000
    assert r.velocity_stamp == T
    assert r.velocity_at_observation == (1, 2, 3)
    e = LosEstimator()
    e.attitude(T, (1, 0, 0, 0))
    e.attitude(T+110_000_000, (1, 0, 0, 0))
    e.observe(T+50_000_000, alpha, beta, True)
    assert not e.tick(T+110_000_000).los_valid
    assert e.tick(T+160_000_000).status == INPUT_TIMEOUT


def test_previous_fresh_result_while_waiting_and_no_grace():
    e = LosEstimator()
    old = sample(e, T)
    e.observe(T+20_000_000, .1, .2, True, 'test', 1)
    assert e.tick(T+30_000_000).stamp == old.stamp
    assert e.tick(T+121_000_000).status == INPUT_TIMEOUT


def test_vertical_loss_and_gap_reinitialize_without_reset():
    e = LosEstimator()
    sample(e, T)
    assert sample(e, T+20_000_000).rate_valid
    r = sample(e, T+40_000_000, el=math.pi/2)
    assert r.los_valid and not r.rate_valid
    assert all(math.isnan(x) for x in r.los_rate_ned)
    assert not sample(e, T+60_000_000).rate_valid
    assert sample(e, T+80_000_000).rate_valid
    e.observe(T+100_000_000, math.nan, math.nan, False, 'test', 1)
    assert e.tick(T+100_000_000).status == TARGET_LOST
    assert not sample(e, T+120_000_000).rate_valid
    r = sample(e, T+230_000_000)
    assert r.los_valid and r.status == WAITING_RATE


@pytest.mark.parametrize('kind', ['clock', 'segment', 'attitude', 'velocity', 'observation'])
def test_reset_clears_history(kind):
    e = LosEstimator()
    sample(e, T)
    if kind == 'clock':
        r = e.tick(T-1)
    else:
        if kind == 'segment': e.observe(T+1, 0., 0., True, 'other', 2)
        if kind == 'attitude': e.attitude(T+1, (1, 0, 0, 0), 1)
        if kind == 'velocity': e.velocity(T+1, (1, 0, 0), reset_counter=(1,))
        if kind == 'observation': e.observe(T-1, 0., 0., True, 'test', 1)
        r = e.tick(T+1)
    expected = WAITING_ATTITUDE if kind in ('segment', 'observation') else RESET
    assert r.status == expected and not r.los_valid
    assert e.filter is None and e.result is None


def test_invalid_angles_and_stale_velocity_are_not_valid():
    e = LosEstimator()
    sample(e, T)
    e.observe(T+1, math.nan, 0, True, 'test', 1)
    assert e.tick(T+1).status == INVALID_INPUT
    e = LosEstimator()
    e.attitude(T, (1, 0, 0, 0))
    e.velocity(T-101_000_000, (1, 2, 3))
    e.observe(T, 0, 0, True)
    r = e.tick(T)
    assert r.status == INPUT_TIMEOUT and not r.velocity_valid


def test_older_duplicate_is_ignored_without_reset():
    e = LosEstimator()
    sample(e, T)
    current = sample(e, T+20_000_000)
    e.observe(T, 0, 0, False, 'test', 1)
    assert e.tick(T+40_000_000).los_ned == current.los_ned
    assert e.event is None


def test_never_received_velocity_times_out_after_startup_wait():
    e = LosEstimator()
    for i in range(8):
        t = T+i*20_000_000
        e.attitude(t, (1, 0, 0, 0))
        e.observe(t, 0, 0, True)
        r = e.tick(t)
    assert r.status == INPUT_TIMEOUT and not r.los_valid


def test_filter_config_is_independent_and_strict(tmp_path):
    from los_estimator_core import load_config
    p = tmp_path/'los.yaml'
    p.write_text('alpha: 0.85\nbeta: 0.05\n')
    assert load_config(p) == dict(alpha=.85, beta=.05)
    for text in ('alpha: 0\nbeta: .05\n', 'alpha: .85\nbeta: .05\nspeed: 1\n'):
        p.write_text(text)
        with pytest.raises(ValueError): load_config(p)


@pytest.mark.parametrize('frequency,expected_gain', [(0.5, None), (2., 2**-.5), (4., None)])
def test_configured_rate_bandwidth_with_sinusoidal_observations(frequency, expected_gain):
    """Measure the actual estimator output against a known continuous derivative."""
    from los_estimator_core import load_config
    from algorithm_inputs import CONFIG
    config = load_config(CONFIG/'los_estimator.yaml')
    e = LosEstimator(**config)
    amplitude, dt, count = .001, .02, 2000
    omega = 2*math.pi*frequency
    cosine = sine = 0.
    for i in range(500+count):
        phase = omega*i*dt
        r = sample(e, T+i*20_000_000, az=amplitude*math.sin(phase), el=.2)
        if i >= 500:
            assert r.rate_valid
            cosine += r.azimuth_rate*math.cos(phase)
            sine += r.azimuth_rate*math.sin(phase)
    measured_gain = 2*math.hypot(cosine, sine)/count/(amplitude*omega)
    if expected_gain is not None:
        assert measured_gain == pytest.approx(expected_gain, abs=.002)
    elif frequency < 2:
        assert measured_gain > 2**-.5
    else:
        assert measured_gain < 2**-.5


@pytest.mark.parametrize('status,reason,expected', [(3, 'OUTSIDE_IMAGE', TARGET_LOST),
    (2, 'OUTSIDE_IMAGE', TARGET_LOST), (3, 'BEHIND_CAMERA', TARGET_LOST),
    (2, 'missing truth', INVALID_INPUT), (2, 'invalid geometry', INVALID_INPUT)])
def test_explicit_observation_loss_vs_fault(status, reason, expected):
    e = LosEstimator()
    e.observe(T, math.nan, math.nan, False, 'test', 1, status, reason)
    assert e.tick(T).status == expected
