"""Check world-frame conversion and configured target velocities."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sim_truth import enu_to_ned, gazebo_orientation_to_ned_frd, ned_to_enu  # noqa: E402
from target_drone_trajectory import target_velocity, trajectory  # noqa: E402


def test_ned_to_enu():
    assert ned_to_enu(2, 3, -4) == (3, 2, 4)
    assert ned_to_enu(-5, 7, 8) == (7, -5, -8)


def test_enu_to_ned_position_and_velocity():
    assert enu_to_ned(3, 2, 4) == (2, 3, -4)
    assert enu_to_ned(0, -2, 0) == (-2, 0, 0)


def test_gazebo_orientation_becomes_frd_to_ned():
    # Gazebo identity points the FLU body east; PX4 heading is east (+90 deg).
    x, y, z, w = gazebo_orientation_to_ned_frd((0, 0, 0, 1))
    assert (x, y) == pytest.approx((0, 0), abs=1e-12)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    assert yaw == pytest.approx(math.pi / 2)


def test_hover_velocity():
    pose = trajectory('hover', 10, (20, 0, 20), (0, 0))
    assert target_velocity('hover', pose, 2, (0, 0)) == (0, 0, 0)


def test_line_velocity_reverses():
    settings = dict(start=(20, 0, 20), center=(0, 0), speed=2,
                    line_direction=(0, 3), line_length=40)
    before = trajectory('line', 19.9, **settings)
    after = trajectory('line', 20, **settings)
    assert target_velocity('line', before, 2, (0, 0)) == pytest.approx((0, 2, 0), abs=1e-12)
    assert target_velocity('line', after, 2, (0, 0)) == pytest.approx((0, -2, 0), abs=1e-12)


def test_circle_tangent():
    settings = dict(start=(20, 0, 20), center=(0, 0), speed=2, circle_radius=2)
    west = trajectory('circle', 0, **settings)
    south = trajectory('circle', math.pi / 2, **settings)
    assert target_velocity('circle', west, 2, (0, 0)) == pytest.approx((0, -2, 0), abs=1e-12)
    assert target_velocity('circle', south, 2, (0, 0)) == pytest.approx((2, 0, 0), abs=1e-12)
