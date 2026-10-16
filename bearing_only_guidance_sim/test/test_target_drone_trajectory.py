"""Check target position and velocity-facing heading at key times."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_drone_trajectory import trajectory  # noqa: E402


START = (80.0, 100.0, 300.0)
CENTER = (100.0, 100.0)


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
