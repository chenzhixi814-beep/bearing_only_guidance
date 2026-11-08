"""LOS acceleration execution, recovery, freshness, and truth isolation."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from guidance_node import GuidanceNode
from algorithm_inputs import make_guidance as Guidance
from bearing_only_guidance_msgs.msg import LosEstimate
from px4_msgs.msg import VehicleLocalPosition, VehicleControlMode

T = 1_000_000_000


def feed(g, t, status=LosEstimate.OK, offboard=True, rate=True):
    p = VehicleLocalPosition()
    p.timestamp_sample = t//1000
    p.xy_valid = p.z_valid = p.v_xy_valid = p.v_z_valid = True
    p.z, p.heading, p.vx = -10., .4, 2.
    g.position(p)
    m = VehicleControlMode()
    m.timestamp = t//1000
    m.flag_armed = True
    m.flag_control_offboard_enabled = offboard
    g.control_mode(m)
    from px4_msgs.msg import VehicleAttitude
    actual=VehicleAttitude();actual.timestamp_sample=t//1000;actual.q=[1.,0.,0.,0.]
    g.attitude(actual)
    r = LosEstimate()
    r.header.stamp.sec, r.header.stamp.nanosec = divmod(t, 10**9)
    r.header.frame_id = 'local_ned'
    r.publish_stamp = r.header.stamp
    r.velocity_stamp = r.header.stamp
    r.run_id = 'test'
    r.los_ned = [1., 0., 0.]
    r.los_rate_ned = [0., .1, 0.]
    r.velocity_at_observation = [5., 0., 0.]
    r.los_valid = status in (LosEstimate.OK, LosEstimate.WAITING_RATE)
    r.rate_valid, r.velocity_valid = rate, True
    r.status, r.reason = status, 'test status'
    g.estimate(r)
    return r


def tick(g, t):
    result = g.tick(t)
    if result[2] is not None:
        from px4_msgs.msg import VehicleAttitudeSetpoint
        if isinstance(result[2],VehicleAttitudeSetpoint):g.published_attitude(result[2])
        else:g.published(result[2])
    return result


def test_pn_reference_uses_observation_velocity():
    g = Guidance(truth=False)
    feed(g, T, offboard=False)
    assert tick(g, T)[2] is None
    feed(g, T+20_000_000)
    status, hb, sp, sight = tick(g, T+20_000_000)
    assert status.state == 'tracking' and hb.attitude and not hb.velocity
    expected = (25., 1.5, 0.)
    assert g.constraint_diagnostic['nominal'] == pytest.approx(expected)
    assert sp.thrust_body[2] < 0 and len(sp.q_d) == 4
    assert sight.header.frame_id == 'local_ned'
    assert g.constraint_diagnostic['range_m'] is None
    assert g.constraint_diagnostic['closing_speed_source'] == 'v_own_dot_u'
    from rclpy.serialization import serialize_message
    for msg in (status, hb, sp, sight): assert serialize_message(msg)


@pytest.mark.parametrize('wait', [LosEstimate.TARGET_LOST, LosEstimate.WAITING_ATTITUDE, LosEstimate.WAITING_RATE])
def test_transient_wait_holds_and_recovers_without_latching(wait):
    g = Guidance(truth=False)
    feed(g, T); initial = tick(g, T)[2]
    feed(g, T+20_000_000, status=wait, rate=False)
    s, hb, sp, _ = tick(g, T+20_000_000)
    assert s.state == 'holding_last_command' and hb.attitude and not hb.position
    assert list(sp.q_d) == list(initial.q_d)
    assert list(sp.thrust_body) == list(initial.thrust_body)
    assert sp.timestamp > initial.timestamp
    assert not g.locked
    feed(g, T+40_000_000)
    assert tick(g, T+40_000_000)[0].state == 'tracking' and not g.locked


@pytest.mark.parametrize('status', [LosEstimate.RESET, LosEstimate.INPUT_TIMEOUT, LosEstimate.INVALID_INPUT])
def test_fault_latches_until_manual_exit(status):
    g = Guidance(truth=False)
    feed(g, T); tick(g, T)
    feed(g, T+20_000_000, status=status)
    assert tick(g, T+20_000_000)[1] is None and g.locked
    feed(g, T+40_000_000)
    assert tick(g, T+40_000_000)[1] is None
    feed(g, T+60_000_000, offboard=False)
    assert tick(g, T+60_000_000)[1] is not None and not g.locked


@pytest.mark.parametrize('kind', ['publish', 'observation', 'local', 'mode', 'hold', 'gap'])
def test_freshness_and_hold_safety(kind):
    g = Guidance(truth=False)
    feed(g, T); tick(g, T)
    t = T+(1_320_000_000 if kind == 'mode' else 120_000_000)
    if kind == 'mode': g.last_now = t-20_000_000
    r = feed(g, t)
    if kind == 'publish': r.publish_stamp.sec, r.publish_stamp.nanosec = divmod(T, 10**9)
    if kind == 'observation': r.header.stamp.sec, r.header.stamp.nanosec = divmod(T, 10**9)
    if kind == 'local': g.local_history[-1].timestamp_sample = T//1000
    if kind == 'mode': g.mode_history[-1].timestamp = (t-1_201_000_000)//1000
    if kind == 'hold':
        r.status = LosEstimate.TARGET_LOST
        g.local_history[-1].timestamp_sample = T//1000
    # Avoid gap being the reason in other cases.
    if kind != 'gap': g.last_publish_time = t-20_000_000
    s, hb, sp, _ = tick(g, t)
    assert hb is None and sp is None and g.locked


def test_pn_nonclosing_keeps_forward_and_whole_vector_limit():
    g = Guidance(truth=False)
    r = feed(g, T)
    r.velocity_at_observation = [-10., 0., 0.]
    tick(g, T)
    assert g.constraint_diagnostic['nominal'] == pytest.approx([40., 0., 0.])
    r = feed(g, T+20_000_000)
    r.los_rate_ned = [0., 100., 0.]
    sp = tick(g, T+20_000_000)[2]
    nominal = g.constraint_diagnostic['nominal']
    assert math.hypot(*nominal) == pytest.approx(g.limits['accel_max'])
    assert nominal[1] > 0
    assert -sp.thrust_body[2] <= g.limits['thrust_max']
    assert g.constraint_diagnostic['limited']



@pytest.mark.parametrize('truth', [True, False])
def test_node_subscription_isolation(monkeypatch, truth):
    subscriptions = []
    monkeypatch.setattr(GuidanceNode.__bases__[0], '__init__', lambda *a, **k: None)
    monkeypatch.setattr(GuidanceNode, 'create_publisher', lambda *a, **k: None)
    monkeypatch.setattr(GuidanceNode, 'create_subscription', lambda self, kind, topic, *a: subscriptions.append(topic))
    monkeypatch.setattr(GuidanceNode, 'create_timer', lambda *a: None)
    monkeypatch.setattr(GuidanceNode, 'get_logger', lambda self: SimpleNamespace(info=lambda _: None))
    from algorithm_inputs import fixed_camera, fixed_limits
    limits = fixed_limits()
    limits['methods']['pn']['truth'] = truth
    GuidanceNode( camera=fixed_camera(), limits=limits)
    assert ('/sim/truth/snapshot' in subscriptions) is truth
    assert '/seeker/observation' not in subscriptions
    assert ('/sim/guidance/los_estimate' in subscriptions) is (not truth)



def test_retired_method_message():
    with pytest.raises(TypeError, match='method'):
        Guidance(method='velocity_los')


def test_replay_ignores_evaluation_truth():
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    g = Guidance(truth=False)
    feed(g, T)
    first = g.tick(T)[2]
    truth = TruthSnapshot()
    truth.run_id = 'unrelated evaluation'
    truth.target_point.twist.linear.x = math.nan
    g.truth(truth)
    second = g.tick(T)[2]
    assert list(first.q_d) == list(second.q_d)
    assert list(first.thrust_body) == list(second.thrust_body)
    assert not g.truth_history and g.diagnostic is None


def test_los_record_invalid_fields_are_json_null():
    import json
    from record_guidance_comparison import los_record
    m = LosEstimate()
    m.los_ned = m.los_rate_ned = m.velocity_at_observation = [math.nan]*3
    m.azimuth = m.elevation = m.azimuth_rate = m.elevation_rate = math.nan
    record = los_record(m)
    assert record['los_ned'] == [None]*3
    assert record['azimuth_rate'] is None
    assert json.loads(json.dumps(record, allow_nan=False)) == record


def test_estimator_node_has_no_truth_subscription(monkeypatch):
    from los_estimator import LosEstimatorNode
    topics = []
    monkeypatch.setattr(LosEstimatorNode.__bases__[0], '__init__', lambda *a, **k: None)
    monkeypatch.setattr(LosEstimatorNode, 'create_publisher', lambda *a, **k: None)
    monkeypatch.setattr(LosEstimatorNode, 'create_subscription', lambda self, kind, topic, *a: topics.append(topic))
    monkeypatch.setattr(LosEstimatorNode, 'create_timer', lambda *a: None)
    LosEstimatorNode(SimpleNamespace(tilt=.4), dict(alpha=.85, beta=.05))
    assert set(topics) == {'/seeker/observation', '/fmu/out/vehicle_attitude', '/fmu/out/vehicle_local_position_v1'}


def test_estimator_transport_serializes_invalid_and_valid_results():
    from los_estimator import LosEstimatorNode
    from los_estimator_core import LosEstimator
    from test_los_estimator import sample
    from rclpy.serialization import serialize_message
    messages = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=T))
    node = SimpleNamespace(estimator=LosEstimator(), get_clock=lambda: clock,
                           output=SimpleNamespace(publish=messages.append))
    LosEstimatorNode.cycle(node)
    assert not messages[-1].los_valid and serialize_message(messages[-1])
    sample(node.estimator, T)
    LosEstimatorNode.cycle(node)
    assert messages[-1].los_valid and not messages[-1].rate_valid
    assert messages[-1].header.frame_id == 'local_ned'
    assert serialize_message(messages[-1])



def test_heading_reset_latches_active_los_guidance():
    g = Guidance(truth=False)
    feed(g, T); tick(g, T)
    feed(g, T+20_000_000)
    p = g.local_history[-1]
    p.heading_reset_counter = 1
    g.position(p)
    assert tick(g, T+20_000_000)[2] is None and g.locked


@pytest.mark.parametrize('truth', [False, True])
def test_input_source_controls_loss(truth):
    from algorithm_inputs import fixed_limits
    from algorithm_inputs import wide_camera
    from test_pn_guidance import feed as truth_feed
    limits = fixed_limits()
    limits['methods']['pn']['truth'] = truth
    g = Guidance(limits=limits, camera=wide_camera())
    if truth:
        truth_feed(g, T, True, r=(-10.,0.,10.))
    else:
        feed(g, T, status=LosEstimate.TARGET_LOST, rate=False)
    status, hb, sp, _ = tick(g, T)
    assert sp is not None
    if truth:
        assert status.state == 'tracking'
    else:
        assert status.state == 'holding' and hb.position
        feed(g, T+20_000_000)
        assert tick(g, T+20_000_000)[0].state == 'tracking'
