"""Independent geometry checks for the three target modes."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_drone_trajectory import sine_distance, target_velocity, trajectory, trajectory_settings


@pytest.mark.parametrize('heading,delta', [(0, (0, 20)), (90, (20, 0)),
                                           (180, (0, -20)), (270, (-20, 0)),
                                           (360, (0, 20))])
def test_straight_cardinal_reversal(heading, delta):
    config = {'motion': {'mode': 'straight', 'straight': {
        'start': dict(x=-5, y=3, z=50), 'heading_deg': heading,
        'distance_m': 20, 'speed_mps': 10}}}
    settings = trajectory_settings(config)
    endpoint = trajectory(elapsed=2, **settings)
    assert (endpoint.x, endpoint.y, endpoint.z) == pytest.approx((-5+delta[0], 3+delta[1], 50))
    assert target_velocity('straight', endpoint, 10) == pytest.approx((-delta[0]/2, -delta[1]/2, 0))
    assert trajectory(elapsed=4, **settings) == trajectory(elapsed=0, **settings)


def test_sine_reverses_at_projection_and_retraces():
    diagonal = 1 / math.sqrt(2)
    settings = dict(mode='sine', start=(-5, 3, 50), direction=(diagonal, diagonal),
                    length=250., speed=10., amplitude=50., wavelength=200.)
    end_time = sine_distance(250, 50, 200) / 10
    endpoint = trajectory(elapsed=end_time, **settings)
    assert (endpoint.x, endpoint.y, endpoint.z) == pytest.approx(
        (-5 + 300*diagonal, 3 + 200*diagonal, 50))
    out = trajectory(elapsed=end_time - 1, **settings)
    back = trajectory(elapsed=end_time + 1, **settings)
    assert (out.x, out.y, out.z) == pytest.approx((back.x, back.y, back.z))
    assert target_velocity('sine', back, 10) == pytest.approx(
        tuple(-v for v in target_velocity('sine', out, 10)))


@pytest.mark.parametrize('elapsed', [0, 5, 10, 15, 20])
def test_zero_amplitude_matches_straight(elapsed):
    settings = dict(start=(-50, 20, 30), direction=(0., -1.), length=100., speed=10.)
    sine = trajectory('sine', elapsed, **settings, amplitude=0., wavelength=30.)
    straight = trajectory('straight', elapsed, **settings)
    assert (sine.x, sine.y, sine.z, sine.yaw) == pytest.approx(
        (straight.x, straight.y, straight.z, straight.yaw))


def test_hover():
    position = (50, 30, 20)
    pose = trajectory('hover', 100, position)
    assert (pose.x, pose.y, pose.z) == position
    assert target_velocity('hover', pose, None) == (0, 0, 0)
