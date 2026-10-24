"""Check target position and velocity-facing heading at key times."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_drone_trajectory import trajectory, target_velocity, sine_distance  # noqa: E402


START = (80.0, 100.0, 300.0)
CENTER = (100.0, 100.0)


@pytest.mark.parametrize('extent', [200, 173])
@pytest.mark.parametrize('amplitude', [0, 50])
def test_sine_retraces_curve_at_constant_speed(extent, amplitude):
    start = (extent, 23, 50)
    speed = 10
    half_period = sine_distance(2*extent, amplitude, 200)/speed
    def pose(t):
        return trajectory('sine', t, start, CENTER, speed=speed,
                          amplitude=amplitude, wavelength=200)
    endpoint = pose(half_period)
    assert endpoint.x == pytest.approx(-extent)
    for fraction in (.05, .25, .65, .95):
        t = fraction*half_period
        outbound, inbound = pose(t), pose(2*half_period-t)
        assert (outbound.x, outbound.y, outbound.z) == pytest.approx(
            (inbound.x, inbound.y, inbound.z))
        v = target_velocity('sine', outbound, speed, CENTER)
        back_v = target_velocity('sine', inbound, speed, CENTER)
        assert back_v == pytest.approx(tuple(-a for a in v))
        for sample in (t, 2*half_period-t):
            a, b = pose(sample), pose(sample+.0001)
            assert math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))/.0001 == pytest.approx(speed, rel=.001)
        repeat = pose(t+6*half_period)
        assert (repeat.x, repeat.y, repeat.z, repeat.yaw) == pytest.approx(
            (outbound.x, outbound.y, outbound.z, outbound.yaw))
    # One wavelength is 200 m of X displacement, rather than 200 m of arc length.
    cycle = pose(sine_distance(200, amplitude, 200)/speed)
    assert (cycle.x, cycle.y) == pytest.approx((extent-200, 23))
    assert pose(half_period-.001).x > -extent
    assert pose(half_period+.001).x > -extent
    assert target_velocity('sine', pose(half_period-.001), speed, CENTER)[0] < 0
    assert target_velocity('sine', pose(half_period+.001), speed, CENTER)[0] > 0


@pytest.mark.parametrize('elapsed,x,vx', [
    (0, 500, -10), (50, 0, -10), (99.9, -499, -10),
    (100, -500, 10), (100.1, -499, 10), (150, 0, 10),
    (199.9, 499, 10), (200, 500, -10), (200.1, 499, -10),
    (5100, -500, 10),
])
def test_straight_reflects_at_symmetric_endpoints(elapsed, x, vx):
    pose = trajectory('straight', elapsed, (500, 23, 50), CENTER, speed=10)
    assert (pose.x, pose.y, pose.z) == pytest.approx((x, 23, 50))
    assert target_velocity('straight', pose, 10, CENTER) == pytest.approx((vx, 0, 0))


@pytest.mark.parametrize('x', [0, -500, math.inf, math.nan])
def test_straight_rejects_invalid_extent(x):
    with pytest.raises(ValueError, match='start x'):
        trajectory('straight', 0, (x, 0, 50), CENTER)


def test_hover():
    assert trajectory('hover', 123, START, CENTER) == trajectory('hover', 0, START, CENTER)


def test_line_reverses_at_endpoint():
    before = trajectory('line', 19.5, START, CENTER)
    endpoint = trajectory('line', 20, START, CENTER)
    after = trajectory('line', 20.5, START, CENTER)
    assert before.x == pytest.approx(119)
    assert endpoint.x == pytest.approx(120)
    assert after.x == pytest.approx(119)
    assert before.yaw == pytest.approx(0)
    assert abs(endpoint.yaw) == pytest.approx(math.pi)
    assert abs(after.yaw) == pytest.approx(math.pi)


def test_line_custom_direction_and_period():
    pose = trajectory('line', 5, START, CENTER, speed=3,
                      line_direction=(0, 2), line_length=10)
    assert (pose.x, pose.y, pose.z) == pytest.approx((80, 105, 300))
    assert pose.yaw == pytest.approx(-math.pi / 2)
    assert trajectory('line', 20 / 3, START, CENTER, speed=3,
                      line_direction=(0, 2), line_length=10).y == pytest.approx(100)


def test_line_keeps_repeating_after_first_round_trip():
    period = 2 * 40 / 2
    for elapsed in (0.5, 7.25, 19.75, 20.25, 39.5):
        first = trajectory('line', elapsed, START, CENTER)
        for lap in (1, 2, 5):
            repeated = trajectory('line', elapsed + lap * period, START, CENTER)
            assert (repeated.x, repeated.y, repeated.z, repeated.yaw) == pytest.approx(
                (first.x, first.y, first.z, first.yaw))


def test_circle_counterclockwise_and_heading():
    start = trajectory('circle', 0, START, CENTER)
    quarter = trajectory('circle', math.pi / 2, START, CENTER)
    assert (start.x, start.y, start.z) == pytest.approx((98, 100, 300))
    assert start.yaw == pytest.approx(-math.pi / 2)
    assert (quarter.x, quarter.y) == pytest.approx((100, 98))
    assert quarter.yaw == pytest.approx(0)


def test_circle_keeps_repeating_after_first_lap():
    period = 2 * math.pi * 2 / 2
    for elapsed in (0.5, 2.25, 5.75):
        first = trajectory('circle', elapsed, START, CENTER)
        for lap in (1, 2, 5):
            repeated = trajectory('circle', elapsed + lap * period, START, CENTER)
            assert (repeated.x, repeated.y, repeated.z, repeated.yaw) == pytest.approx(
                (first.x, first.y, first.z, first.yaw))


@pytest.mark.parametrize('mode', ['line', 'circle'])
def test_invalid_speed(mode):
    with pytest.raises(ValueError):
        trajectory(mode, 0, START, CENTER, speed=0)
