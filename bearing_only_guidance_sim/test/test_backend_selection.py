"""Requested-vs-effective backend selection must not break ROS coupling."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from backend_selection import resolve_backends


def resolve(**overrides):
    values = dict(guidance_backend='ros', enable_guidance=True,
                  enable_los_estimator=False, enable_seeker=True,
                  los_required=True)
    values.update(overrides)
    return resolve_backends(**values)


def test_ros_backend_keeps_seeker_and_estimator_coupling():
    result = resolve()
    assert not result.onboard_active
    assert result.ros_guidance and result.ros_estimator
    assert result.enable_seeker


def test_ros_backend_with_explicit_truth_style_los_uses_requested_values():
    result = resolve(los_required=False, enable_los_estimator=True,
                     enable_seeker=False)
    assert result.ros_guidance and result.ros_estimator
    assert result.enable_seeker


def test_onboard_backend_suppresses_ros_guidance_and_estimator():
    result = resolve(guidance_backend='onboard', enable_los_estimator=True)
    assert result.onboard_active
    assert not result.ros_guidance
    assert not result.ros_estimator
    assert result.ros_estimator_required
    assert result.enable_seeker


def test_onboard_backend_with_total_switch_off_is_not_active():
    result = resolve(guidance_backend='onboard', enable_guidance=False)
    assert not result.onboard_active
    assert not result.ros_guidance
    assert result.ros_estimator


def test_ros_backend_manual_observation_keeps_requested_estimator():
    result = resolve(enable_guidance=False, enable_los_estimator=True,
                     los_required=False)
    assert not result.onboard_active and not result.ros_guidance
    assert result.ros_estimator and result.enable_seeker


def test_total_switch_off_without_estimator_starts_neither_backend():
    result = resolve(enable_guidance=False, enable_los_estimator=False,
                     enable_seeker=False, los_required=False)
    assert not result.onboard_active and not result.ros_guidance
    assert not result.ros_estimator and not result.enable_seeker


def test_onboard_backend_requires_seeker():
    with pytest.raises(ValueError):
        resolve(guidance_backend='onboard', enable_seeker=False)


@pytest.mark.parametrize('backend', ['', 'ROS', 'board', None])
def test_invalid_backend_is_rejected(backend):
    with pytest.raises(ValueError):
        resolve(guidance_backend=backend)


def test_non_boolean_inputs_are_rejected():
    with pytest.raises(ValueError):
        resolve(enable_guidance='true')
