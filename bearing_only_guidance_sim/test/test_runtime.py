"""Synthetic interface messages and actual POSIX process-group fault injection."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from px4_terminal import cleanup_group
from session_monitor import (imu_failure_reason, imu_timestamp_progressed,
                             monitor_failure_reason,
                             simulation_time_went_backward)
from sim_seeker import observation
from bearing_only_guidance_msgs.msg import TruthSnapshot, BearingObservation
from frame_math import gazebo_orientation_to_ned_frd, multiply_quaternions


def rotate(q, v):
    return multiply_quaternions(multiply_quaternions(q, (*v, 0)),
                                (-q[0], -q[1], -q[2], q[3]))[:3]


def test_imu_health_requires_timestamp_progress_and_allows_reset():
    assert imu_timestamp_progressed(None, 100)
    assert not imu_timestamp_progressed(100, 100)
    assert imu_timestamp_progressed(100, 1)


def test_imu_health_timeout_distinguishes_stall_from_interruption():
    assert imu_failure_reason(10.0, 10.9, 11.1, 1.0) == 'PX4 IMU timestamp stopped advancing'
    assert imu_failure_reason(10.0, 10.0, 11.1, 1.0) == 'PX4 IMU stream interrupted'
    assert imu_failure_reason(10.5, 11.0, 11.1, 1.0) is None
    assert imu_failure_reason(10.0, 10.0, 11.1, 1.0, grace_until=11.5) is None


def test_running_session_reports_stale_world_stats_not_init_timeout():
    assert monitor_failure_reason(
        True, False, ['fresh Gazebo world statistics'], 60, 30
    ) == 'Gazebo world statistics stopped updating; pause state is unknown'
    assert monitor_failure_reason(
        False, False, ['fresh Gazebo world statistics'], 60, 30
    ) == 'initialization timeout or lost component: fresh Gazebo world statistics'


def test_reset_detection_uses_world_time_when_ros_clock_stops():
    assert simulation_time_went_backward(106_000_000_000, 4_000_000)
    assert not simulation_time_went_backward(4_000_000, 24_000_000)
    assert not simulation_time_went_backward(None, 4_000_000)


def test_running_session_reports_component_loss_without_startup_timeout():
    assert monitor_failure_reason(
        True, True, ['Gazebo ROS clock'], 120, 30
    ) == 'runtime component lost: Gazebo ROS clock'


@pytest.mark.parametrize('angles', [(0.4, 0, 0), (0, -0.6, 0), (0.4, -0.6, 1.2)])
def test_rotations_and_quaternion_sign(angles):
    roll, pitch, yaw = angles
    q = multiply_quaternions(multiply_quaternions(
        (0, 0, math.sin(yaw/2), math.cos(yaw/2)),
        (0, math.sin(pitch/2), 0, math.cos(pitch/2))),
        (math.sin(roll/2), 0, 0, math.cos(roll/2)))
    converted = gazebo_orientation_to_ned_frd(q)
    negative = gazebo_orientation_to_ned_frd(tuple(-x for x in q))
    for v in [(1, 0, 0), (0, 1, 0), (0, 0, 1)]:
        original = rotate(q, (v[0], -v[1], -v[2]))
        expected = (original[1], original[0], -original[2])
        assert rotate(converted, v) == pytest.approx(expected)
        assert rotate(negative, v) == pytest.approx(expected)


def test_synthetic_seeker_rejects_zero_geometry():
    snapshot = TruthSnapshot()
    snapshot.header.stamp.sec = 123
    snapshot.header.stamp.nanosec = 456
    snapshot.run_id, snapshot.epoch = 'SYNTHETIC_TEST_ONLY', 42
    msg = observation(snapshot)
    assert msg.header.stamp == snapshot.header.stamp
    assert msg.header.frame_id == 'body_guidance_c'
    assert msg.run_id == snapshot.run_id and msg.epoch == 42
    assert not msg.valid and msg.status == BearingObservation.INVALID_GEOMETRY
    assert math.isnan(msg.q_beta) and math.isnan(msg.q_alpha)
    assert set(msg.get_fields_and_field_types()) == {
        'header', 'run_id', 'epoch', 'q_beta', 'q_alpha', 'valid', 'status', 'reason'}


def test_cleanup_kills_sigterm_ignoring_group(tmp_path):
    ready = tmp_path / 'ready'
    code = ('import signal,time,pathlib; signal.signal(signal.SIGTERM, signal.SIG_IGN); '
            f'pathlib.Path({str(ready)!r}).touch(); time.sleep(60)')
    child = subprocess.Popen([sys.executable, '-c', code], start_new_session=True)
    try:
        deadline = time.monotonic() + 5
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert ready.exists()
        start = time.monotonic()
        cleanup_group(child, grace=0.15)
        assert time.monotonic() - start < 3
        assert child.returncode == -signal.SIGKILL
        with pytest.raises(ProcessLookupError): os.killpg(child.pid, 0)
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()


@pytest.mark.parametrize('stalled', [('clock',), ('truth',), ('clock', 'truth')])
def test_independent_time_progress(stalled):
    from session_monitor import TimeProgress
    streams = {name: TimeProgress() for name in ('clock', 'truth')}
    for stream in streams.values(): stream.update(100, 10)
    for name, stream in streams.items():
        stream.update(100 if name in stalled else 200, 12.1)
        assert stream.stale(12.1) == (name in stalled)
        assert not stream.stale(20, paused=True)
        assert not stream.stale(20, grace_until=22)
        assert stream.stale(22.1, grace_until=22)


def test_duplicate_timestamps_never_refresh_progress():
    from session_monitor import TimeProgress
    progress = TimeProgress()
    assert progress.stale(0)
    progress.update(100, 0)
    for tick in range(1, 31):
        progress.update(100, tick / 10)
    assert progress.progress_at == 0
    assert progress.stale(3)
    assert not progress.stale(3, paused=True)
    assert not progress.stale(4.9, grace_until=5)
    assert progress.stale(5, grace_until=5)
    progress.update(101, 5.1)
    assert not progress.stale(5.2)
