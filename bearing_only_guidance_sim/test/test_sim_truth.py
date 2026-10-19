"""Check world-frame conversion and configured target velocities."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sim_truth import enu_to_ned, gazebo_orientation_to_ned_frd, ned_to_enu  # noqa: E402
from target_drone_trajectory import target_velocity, trajectory  # noqa: E402
from sim_truth import EkfRelativeTruth  # noqa: E402
from bearing_only_guidance_msgs.msg import TruthSnapshot  # noqa: E402
from px4_msgs.msg import VehicleLocalPosition  # noqa: E402


def snapshot_at(position, run_id='run-a', epoch=0, stamp_ns=12_000_000_000):
    msg = TruthSnapshot()
    msg.x500_valid = msg.target_point_valid = msg.target_drone_valid = True
    msg.run_id, msg.epoch = run_id, epoch
    msg.header.frame_id = 'gazebo_world_ned'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    msg.x500.header = msg.header
    msg.x500.pose.position.x, msg.x500.pose.position.y, msg.x500.pose.position.z = position
    msg.x500.pose.orientation.w = 1.0
    msg.x500.twist.linear.x = 4.0
    msg.x500.acceleration.linear.x = math.nan
    return msg


def reference_at(stamp_ns):
    msg = VehicleLocalPosition()
    msg.xy_global = msg.z_global = True
    msg.ref_timestamp = stamp_ns // 1000
    # Deliberately unrelated estimates must never become the translation.
    msg.x, msg.y, msg.z = 999.0, -888.0, 777.0
    msg.ref_alt = 1234.0
    msg.timestamp = msg.timestamp_sample = 1_792_000_000_000_000
    return msg


def test_origin_uses_truth_at_ekf_reference_after_spawn_drop():
    frame = EkfRelativeTruth()
    first = snapshot_at((10.0, -20.0, -0.24), stamp_ns=1_000_000_000)
    assert frame.convert(first) is None
    assert frame.convert(snapshot_at((10.0, -20.0, -0.14), stamp_ns=1_020_000_000)) is None
    frame.set_reference(reference_at(1_020_000_000))
    zero = frame.convert(snapshot_at((10.0, -20.0, -0.14), stamp_ns=1_040_000_000))
    assert (zero.pose.position.x, zero.pose.position.y, zero.pose.position.z) == (0, 0, 0)

    later = snapshot_at((13.0, -18.0, -5.14), stamp_ns=2_000_000_000)
    result = frame.convert(later)
    assert (result.pose.position.x, result.pose.position.y, result.pose.position.z) == pytest.approx((3, 2, -5))
    assert result.header.frame_id == 'gazebo_ekf_initial_ned'
    assert result.header.stamp == later.x500.header.stamp
    assert result.pose.orientation == later.x500.pose.orientation
    assert result.twist == later.x500.twist
    assert math.isnan(result.acceleration.linear.x)
    assert later.x500.header.frame_id == 'gazebo_world_ned'
    assert later.x500.pose.position.x == 13.0
    assert first.x500.pose.position.z == -0.24
    assert frame.origin == (10.0, -20.0, -0.14)


def test_delayed_dds_reference_uses_raw_ref_timestamp_and_truth_interpolation():
    frame = EkfRelativeTruth()
    frame.convert(snapshot_at((10.0, 20.0, -0.24), stamp_ns=1_000_000_000))
    frame.convert(snapshot_at((12.0, 22.0, -0.14), stamp_ns=1_020_000_000))
    frame.set_reference(reference_at(1_010_000_000))
    result = frame.convert(snapshot_at((15.0, 25.0, -0.14), stamp_ns=1_040_000_000))
    assert frame.origin == pytest.approx((11.0, 21.0, -0.19))
    assert result.pose.position.z == pytest.approx(0.05)


@pytest.mark.parametrize('run_id,epoch', [('run-a', 1), ('run-b', 0)])
def test_origin_and_pending_reference_are_cleared_on_new_segment(run_id, epoch):
    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    assert frame.convert(snapshot_at((10.0, 20.0, -0.14), stamp_ns=1_000_000_000)) is not None
    assert frame.convert(snapshot_at((100.0, 200.0, -1.0), run_id, epoch, 1_000_000_000)) is None
    assert frame.origin is None and frame.reference_ns is None
    frame.set_reference(reference_at(1_000_000_000))
    result = frame.convert(snapshot_at((100.0, 200.0, -1.0), run_id, epoch, 1_020_000_000))
    assert (result.pose.position.x, result.pose.position.y, result.pose.position.z) == (0, 0, 0)
    assert frame.origin == (100.0, 200.0, -1.0)


def test_missing_reference_history_is_rejected_without_first_sample_fallback():
    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    assert frame.convert(snapshot_at((0.0, 0.0, -0.14), stamp_ns=2_000_000_000)) is None
    assert frame.invalid and frame.origin is None


def test_large_truth_gap_at_reference_is_rejected():
    frame = EkfRelativeTruth()
    frame.convert(snapshot_at((0.0, 0.0, -0.24), stamp_ns=1_000_000_000))
    frame.set_reference(reference_at(1_050_000_000))
    assert frame.convert(snapshot_at((0.0, 0.0, -0.14), stamp_ns=1_100_000_000)) is None
    assert frame.invalid and frame.origin is None


def test_changed_ekf_reference_disables_old_compensation():
    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    frame.convert(snapshot_at((0.0, 0.0, -0.14), stamp_ns=1_000_000_000))
    frame.set_reference(reference_at(1_020_000_000))
    assert frame.convert(snapshot_at((0.0, 0.0, -0.14), stamp_ns=1_040_000_000)) is None
    assert frame.invalid


def test_wait_for_future_truth_and_ignore_invalid_reference():
    frame = EkfRelativeTruth()
    msg = reference_at(1_020_000_000)
    msg.z_global = False
    frame.set_reference(msg)
    assert frame.reference_ns is None
    frame.set_reference(reference_at(1_020_000_000))
    assert frame.convert(snapshot_at((0.0, 0.0, -0.24), stamp_ns=1_000_000_000)) is None
    assert frame.convert(snapshot_at((0.0, 0.0, -0.14), stamp_ns=1_020_000_000)) is not None


def test_pj_uses_compensated_positions_and_world_velocities():
    from xml.etree import ElementTree

    layout = Path(__file__).resolve().parents[2] / 'plotjuggler' / 'IMU_Data.pj4.xml'
    root = ElementTree.parse(layout).getroot()
    assert 'state_spawn_relative' not in layout.read_text()
    for field, topic in [('pose/position', '/sim/truth/x500_0/state'),
                         ('twist/linear', '/sim/truth/x500_0/state')]:
        for axis in ('x', 'y', 'z'):
            assert any(curve.get('field') == f'{field}/{axis}' and curve.get('topic') == topic
                       for curve in root.iter('curve'))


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


def test_missing_targets_only_stop_their_own_monitoring_streams():
    from types import SimpleNamespace
    from sim_truth import SimTruth

    class Publisher:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    node = SimpleNamespace(
        relative_publisher=Publisher(), local_publisher=Publisher(), local_frame=frame,
        publishers_by_entity={name: Publisher() for name in ('target_point', 'target_drone')},
        last_alignment_status=None,
        get_logger=lambda: SimpleNamespace(info=lambda _: None, error=lambda _: None))
    msg = snapshot_at((0., 0., 0.), stamp_ns=1_000_000_000)
    SimTruth.on_snapshot(node, msg)
    msg.target_drone_valid = False
    msg.header.stamp.nanosec = 20_000_000
    SimTruth.on_snapshot(node, msg)
    assert len(node.publishers_by_entity['target_drone'].messages) == 1
    assert len(node.publishers_by_entity['target_point'].messages) == 2
    assert len(node.relative_publisher.messages) == 2
    assert len(node.local_publisher.messages) == 2
    msg.target_point_valid = False
    msg.header.stamp.nanosec = 40_000_000
    SimTruth.on_snapshot(node, msg)
    assert len(node.publishers_by_entity['target_point'].messages) == 2
    assert len(node.relative_publisher.messages) == 2
    assert len(node.local_publisher.messages) == 3
