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
        g.published(result[2])
    return result


@pytest.mark.parametrize('method', ['pursuit_los', 'pn_los'])
def test_common_acceleration_formula_current_vs_observation_velocity(method):
    g = Guidance(method=method)
    feed(g, T, offboard=False)
    assert tick(g, T)[2] is None
    feed(g, T+20_000_000)
    status, hb, sp, sight = tick(g, T+20_000_000)
    assert status.state == 'tracking' and hb.acceleration and not hb.velocity
    expected = (54., 0., 0.) if method == 'pursuit_los' else (25., 1.5, 0.)
    assert list(sp.acceleration) == pytest.approx(expected)
    assert all(math.isnan(v) for field in (sp.position, sp.velocity, sp.jerk) for v in field)
    assert sight.header.frame_id == 'local_ned'
    assert g.constraint_diagnostic['range_m'] is None
    assert g.constraint_diagnostic['closing_speed_source'] == 'v_own_dot_u'
    from rclpy.serialization import serialize_message
    for msg in (status, hb, sp, sight): assert serialize_message(msg)


@pytest.mark.parametrize('method', ['pursuit_los', 'pn_los'])
@pytest.mark.parametrize('wait', [LosEstimate.TARGET_LOST, LosEstimate.WAITING_ATTITUDE, LosEstimate.WAITING_RATE])
def test_transient_wait_holds_and_recovers_without_latching(method, wait):
    g = Guidance(method=method)
    feed(g, T); tick(g, T)
    feed(g, T+20_000_000, status=wait, rate=False)
    s, hb, sp, _ = tick(g, T+20_000_000)
    if method == 'pursuit_los' and wait == LosEstimate.WAITING_RATE:
        assert s.state == 'tracking'
    else:
        assert s.state == 'holding' and hb.position and list(sp.position) == [0., 0., -10.]
    assert not g.locked
    feed(g, T+40_000_000)
    assert tick(g, T+40_000_000)[0].state == 'tracking' and not g.locked


@pytest.mark.parametrize('status', [LosEstimate.RESET, LosEstimate.INPUT_TIMEOUT, LosEstimate.INVALID_INPUT])
def test_fault_latches_until_manual_exit(status):
    g = Guidance(method='pn_los')
    feed(g, T); tick(g, T)
    feed(g, T+20_000_000, status=status)
    assert tick(g, T+20_000_000)[1] is None and g.locked
    feed(g, T+40_000_000)
    assert tick(g, T+40_000_000)[1] is None
    feed(g, T+60_000_000, offboard=False)
    assert tick(g, T+60_000_000)[1] is not None and not g.locked


@pytest.mark.parametrize('kind', ['publish', 'observation', 'local', 'mode', 'hold', 'gap'])
def test_freshness_and_hold_safety(kind):
    g = Guidance(method='pn_los')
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
    g = Guidance(method='pn_los')
    r = feed(g, T)
    r.velocity_at_observation = [-10., 0., 0.]
    assert list(tick(g, T)[2].acceleration) == pytest.approx([40., 0., 0.])
    r = feed(g, T+20_000_000)
    r.los_rate_ned = [0., 100., 0.]
    sp = tick(g, T+20_000_000)[2]
    nominal = g.constraint_diagnostic['nominal']
    assert math.hypot(*nominal) == pytest.approx(g.limits['accel_max'])
    # The nominal exceeds thrust_max; the execution gate preserves direction
    # by radial scaling, so the published vector is smaller but still +E.
    assert g.constraint_diagnostic['execution']['input_feasible'] is False
    assert g.constraint_diagnostic['execution']['output_feasible'] is True
    assert g.constraint_diagnostic['execution']['projected'] is True
    assert 'thrust_max' in g.constraint_diagnostic['execution']['limit_reasons']
    scale = math.hypot(*sp.acceleration)/math.hypot(*nominal)
    assert sp.acceleration == pytest.approx([scale*x for x in nominal], rel=1e-5, abs=1e-6)
    assert math.hypot(*sp.acceleration) <= g.limits['accel_max'] + 1e-6
    assert sp.acceleration[1] > 0


@pytest.mark.parametrize('method', ['pn', 'pursuit'])
@pytest.mark.parametrize('truth', [True, False])
def test_node_subscription_isolation(monkeypatch, method, truth):
    subscriptions = []
    monkeypatch.setattr(GuidanceNode.__bases__[0], '__init__', lambda *a, **k: None)
    monkeypatch.setattr(GuidanceNode, 'create_publisher', lambda *a, **k: None)
    monkeypatch.setattr(GuidanceNode, 'create_subscription', lambda self, kind, topic, *a: subscriptions.append(topic))
    monkeypatch.setattr(GuidanceNode, 'create_timer', lambda *a: None)
    monkeypatch.setattr(GuidanceNode, 'get_logger', lambda self: SimpleNamespace(info=lambda _: None))
    from algorithm_inputs import fixed_camera, fixed_limits
    limits = fixed_limits()
    limits['methods'][method]['truth'] = truth
    GuidanceNode(None, method=method, camera=fixed_camera(), limits=limits)
    assert ('/sim/truth/snapshot' in subscriptions) is truth
    assert '/seeker/observation' not in subscriptions
    assert ('/sim/guidance/los_estimate' in subscriptions) is (not truth)



def test_retired_method_message():
    with pytest.raises(ValueError, match='已移除'):
        Guidance(method='velocity_los')


def test_replay_ignores_evaluation_truth():
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    g = Guidance(method='pn_los')
    feed(g, T)
    first = g.tick(T)[2]
    truth = TruthSnapshot()
    truth.run_id = 'unrelated evaluation'
    truth.target_point.twist.linear.x = math.nan
    g.truth(truth)
    second = g.tick(T)[2]
    assert list(first.acceleration) == list(second.acceleration)
    assert first.yaw == second.yaw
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
    g = Guidance(method='pursuit_los')
    feed(g, T); tick(g, T)
    feed(g, T+20_000_000)
    p = g.local_history[-1]
    p.heading_reset_counter = 1
    g.position(p)
    assert tick(g, T+20_000_000)[2] is None and g.locked


@pytest.mark.parametrize('method', ['pn', 'pursuit'])
@pytest.mark.parametrize('truth', [False, True])
@pytest.mark.parametrize('fov', [False, True])
def test_input_source_controls_loss_independently_of_fov(method, truth, fov):
    from algorithm_inputs import fixed_limits
    from test_static_constraints import wide_camera
    from test_pn_guidance import feed as truth_feed
    limits = fixed_limits()
    limits['enable_fov_constraints'] = fov
    limits['methods'][method]['truth'] = truth
    g = Guidance(method=method, limits=limits, camera=wide_camera())
    if truth:
        truth_feed(g, T, True, r=(-10.,0.,10.))
    else:
        feed(g, T, status=LosEstimate.TARGET_LOST, rate=False)
    status, hb, sp, _ = tick(g, T)
    assert sp is not None
    if truth:
        assert status.state == ('holding' if fov else 'tracking')
        assert g.constraint_diagnostic['actual_loss']
        assert g.constraint_diagnostic['fov_applied'] == fov
    else:
        assert status.state == 'holding' and hb.position
        feed(g, T+20_000_000)
        assert tick(g, T+20_000_000)[0].state == 'tracking'
