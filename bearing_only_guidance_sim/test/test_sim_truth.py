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
    msg.custom_drone_valid = msg.target_point_valid = msg.target_drone_valid = True
    msg.run_id, msg.epoch = run_id, epoch
    msg.header.frame_id = 'gazebo_world_ned'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    msg.custom_drone.header = msg.header
    msg.custom_drone.pose.position.x, msg.custom_drone.pose.position.y, msg.custom_drone.pose.position.z = position
    msg.custom_drone.pose.orientation.w = 1.0
    msg.custom_drone.twist.linear.x = 4.0
    msg.custom_drone.acceleration.linear.x = math.nan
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
    assert result.header.stamp == later.custom_drone.header.stamp
    assert result.pose.orientation == later.custom_drone.pose.orientation
    assert result.twist == later.custom_drone.twist
    assert math.isnan(result.acceleration.linear.x)
    assert later.custom_drone.header.frame_id == 'gazebo_world_ned'
    assert later.custom_drone.pose.position.x == 13.0
    assert first.custom_drone.pose.position.z == -0.24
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
    for field, topic in [('pose/position', '/sim/truth/custom_drone_0/state'),
                         ('twist/linear', '/sim/truth/custom_drone_0/state')]:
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


def test_only_selected_target_loss_stops_target_monitoring():
    from types import SimpleNamespace
    from sim_truth import SimTruth

    class Publisher:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    node = SimpleNamespace(
        tracked_target='target_point', target_publisher=Publisher(),
        target_relative_publisher=Publisher(),
        local_publisher=Publisher(), angular_rate_output=Publisher(), local_frame=frame, acceleration_outputs=[Publisher(), Publisher()],
        last_alignment_status=None,
        get_logger=lambda: SimpleNamespace(info=lambda _: None, error=lambda _: None))
    msg = snapshot_at((0., 0., 0.), stamp_ns=1_000_000_000)
    SimTruth.on_snapshot(node, msg)
    msg.target_drone_valid = False
    msg.header.stamp.nanosec = 20_000_000
    SimTruth.on_snapshot(node, msg)
    assert len(node.target_publisher.messages) == 2
    assert len(node.target_relative_publisher.messages) == 2
    assert len(node.local_publisher.messages) == 2
    msg.target_point_valid = False
    msg.header.stamp.nanosec = 40_000_000
    SimTruth.on_snapshot(node, msg)
    assert len(node.target_publisher.messages) == 2
    assert len(node.target_relative_publisher.messages) == 2
    assert len(node.local_publisher.messages) == 3


@pytest.mark.parametrize('selected', ['target_point', 'target_drone'])
def test_selected_target_uses_world_snapshot_and_stops_when_invalid(selected):
    from types import SimpleNamespace
    from sim_truth import SimTruth

    class Publisher:
        def __init__(self): self.messages = []
        def publish(self, msg): self.messages.append(msg)

    frame = EkfRelativeTruth()
    frame.set_reference(reference_at(1_000_000_000))
    node = SimpleNamespace(
        tracked_target=selected, target_publisher=Publisher(), target_relative_publisher=Publisher(),
        local_publisher=Publisher(), angular_rate_output=Publisher(), local_frame=frame, acceleration_outputs=[Publisher(), Publisher()],
        last_alignment_status=None,
        get_logger=lambda: SimpleNamespace(info=lambda _: None, error=lambda _: None))
    msg = snapshot_at((100., 200., -50.), stamp_ns=1_000_000_000)
    other = 'target_drone' if selected == 'target_point' else 'target_point'
    setattr(msg, other + '_valid', False)
    target = getattr(msg, selected)
    target.header = msg.header
    target.pose.position.x, target.pose.position.y, target.pose.position.z = (130., 240., -70.)
    target.twist.linear.x = 10.
    SimTruth.on_snapshot(node, msg)
    assert node.target_publisher.messages[0] == target
    evaluation = node.target_relative_publisher.messages[0]
    assert evaluation.header == msg.header
    assert (evaluation.vector.x, evaluation.vector.y, evaluation.vector.z) == (30., 40., -20.)
    # The EKF-relative host has zero position: evaluation must use the world snapshot.
    assert node.local_publisher.messages[0].pose.position.x == 0.
    msg.custom_drone_valid = False
    SimTruth.on_snapshot(node, msg)
    assert len(node.target_publisher.messages) == 2
    assert len(node.target_relative_publisher.messages) == 1
    setattr(msg, selected + '_valid', False)
    SimTruth.on_snapshot(node, msg)
    assert len(node.target_publisher.messages) == 2
    assert len(node.target_relative_publisher.messages) == 1


def test_layout_target_bindings_do_not_depend_on_target_model_name():
    from xml.etree import ElementTree
    for path in (Path(__file__).resolve().parents[2] / 'plotjuggler').glob('IMU_Data*.pj4.xml'):
        root = ElementTree.parse(path).getroot()
        transform = root.find("data_processors/transform[@id='target_distance']")
        assert transform is not None
        assert {(i.get('topic'), i.get('field')) for i in transform.findall('input')} == {
            ('/sim/evaluation/target/relative_position', 'vector/' + axis) for axis in 'xyz'}
        assert '/sim/evaluation/target_point/' not in path.read_text()
        # Optional sensor inputs must never become mandatory restore dependencies.
        assert {i.get('topic') for i in root.findall('data_processors/transform/input')} <= {
            '/sim/estimate/custom_drone_0/attitude', '/sim/truth/custom_drone_0/state',
            '/sim/estimate/custom_drone_0/velocity',
            '/sim/evaluation/target/relative_position'}
        import json
        speed = root.find("data_processors/transform[@id='speed/estimate/m_s']")
        assert speed is not None
        sources = ['/sim/estimate/custom_drone_0/velocity/vector/' + axis for axis in 'xyz']
        assert [i.get('name') for i in speed.findall('input')] == sources
        assert [(i.get('topic'), i.get('field')) for i in speed.findall('input')] == [
            ('/sim/estimate/custom_drone_0/velocity', 'vector/' + axis) for axis in 'xyz']
        params = json.loads(speed.findtext('params'))
        assert params['sources'] == sources
        assert params['source_series'] == sources[0]
        assert params['extra_sources'] == sources[1:]
        assert params['function_body'] == 'return math.sqrt(value*value + v1*v1 + v2*v2)'
        assert speed.find('output').get('name') == 'speed/estimate/m_s'
        angles = root.find(".//plot[@title='LOS angles [rad]']")
        assert angles is not None
        assert {(c.get('topic'), c.get('field')) for c in angles.findall('curve')} == {
            ('/seeker/observation', 'q_beta'), ('/seeker/observation', 'q_alpha')}

        tab = root.find("tabbed_widget/Tab[@tab_name='target_pos&vel']")
        assert tab is not None
        assert {(c.get('topic'), c.get('field')) for c in tab.findall('.//curve')} == {
            ('/sim/truth/target/state', field + '/' + axis)
            for field in ('pose/position', 'twist/linear') for axis in 'xyz'}


@pytest.mark.parametrize('selected', ['target_point', 'target_drone'])
def test_selected_target_topics_over_ros(selected):
    import time
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Vector3Stamped
    from simulation_interfaces.msg import EntityState
    from sim_truth import SimTruth

    # Independent of any running user SITL and its ROS graph.
    rclpy.init(domain_id=186)
    truth = SimTruth(selected)
    peer = rclpy.create_node('selected_target_test')
    executor = SingleThreadedExecutor()
    executor.add_node(truth)
    executor.add_node(peer)
    states, relatives = [], []
    peer.create_subscription(EntityState, '/sim/truth/target/state', states.append, 10)
    peer.create_subscription(Vector3Stamped, '/sim/evaluation/target/relative_position', relatives.append, 10)
    source = peer.create_publisher(TruthSnapshot, '/sim/truth/snapshot', 10)
    msg = snapshot_at((100., 200., -50.))
    other = 'target_drone' if selected == 'target_point' else 'target_point'
    setattr(msg, other + '_valid', False)
    target = getattr(msg, selected)
    target.header = msg.header
    target.pose.position.x, target.pose.position.y, target.pose.position.z = (130., 240., -70.)
    try:
        deadline = time.monotonic() + 5
        step = 0
        while (not states or not relatives) and time.monotonic() < deadline:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(12_000_000_000 + step*20_000_000, 1_000_000_000)
            target.header = msg.header
            step += 1
            source.publish(msg)
            executor.spin_once(timeout_sec=.02)
        assert states and relatives
        assert states[-1].pose == target.pose
        value = relatives[-1]
        assert value.header.frame_id == msg.header.frame_id
        assert (value.vector.x, value.vector.y, value.vector.z) == (30., 40., -20.)
        assert peer.count_publishers('/sim/truth/target/state') == 1
        assert peer.count_publishers('/sim/evaluation/target/relative_position') == 1
        for model in ('target_point', 'target_drone'):
            assert peer.count_publishers(f'/sim/truth/{model}/state') == 0
        assert peer.count_publishers('/sim/evaluation/target_point/relative_position') == 0
    finally:
        executor.shutdown()
        peer.destroy_node()
        truth.destroy_node()
        rclpy.shutdown()


def test_motion_acceleration_is_same_step_and_rotated_not_differentiated():
    from sim_truth import acceleration_samples
    from simulation_interfaces.msg import EntityState
    state = EntityState()
    state.header.stamp.sec = 7
    state.pose.orientation.w = math.sqrt(.5)
    state.pose.orientation.z = math.sqrt(.5)  # body forward points east
    state.acceleration.linear.x = 1.
    state.acceleration.linear.y = 2.
    state.acceleration.linear.z = 3.
    ned, frd = acceleration_samples(state)
    assert (ned.vector.x, ned.vector.y, ned.vector.z) == (1., 2., 3.)
    assert (frd.vector.x, frd.vector.y, frd.vector.z) == pytest.approx((2., -1., 3.))
    assert ned.header.stamp == frd.header.stamp == state.header.stamp
    assert ned.header.frame_id == 'gazebo_world_ned'
    assert frd.header.frame_id == 'base_link_frd'
    state.acceleration.linear.x = math.nan
    assert acceleration_samples(state) == ()


@pytest.mark.parametrize('yaw', [0., math.pi/2, -math.pi/2, math.pi])
def test_truth_angular_rate_world_ned_to_body_frd(yaw):
    from sim_truth import angular_rate_sample
    msg = snapshot_at((0., 0., 0.)).custom_drone
    msg.pose.orientation.w = math.cos(yaw/2)
    msg.pose.orientation.z = math.sin(yaw/2)
    # Body rate [1, 2, -3] expressed in the world NED frame.
    msg.twist.angular.x = math.cos(yaw) - 2*math.sin(yaw)
    msg.twist.angular.y = math.sin(yaw) + 2*math.cos(yaw)
    msg.twist.angular.z = -3.
    out = angular_rate_sample(msg)
    assert out.header.stamp == msg.header.stamp
    assert out.header.frame_id == 'base_link_frd'
    assert (out.vector.x, out.vector.y, out.vector.z) == pytest.approx((1., 2., -3.))
    msg.twist.angular.x = math.nan
    assert angular_rate_sample(msg) is None
