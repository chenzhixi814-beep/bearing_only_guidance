"""Selected-target geometry and control lifecycle for both guidance methods."""
import math

import pytest
from test_velocity_guidance import feed as velocity_feed
from velocity_guidance import Guidance
from pn_math import geometry, acceleration_legacy


def feed(g, t, offboard=False, armed=True):
    if g.method == 'velocity_los':
        velocity_feed(g, t, offboard, armed)
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from px4_msgs.msg import VehicleControlMode
    mode = VehicleControlMode()
    mode.timestamp = t // 1000
    mode.flag_armed = armed
    mode.flag_control_offboard_enabled = offboard
    g.control_mode(mode)
    if g.method != "velocity_los":
        from px4_msgs.msg import VehicleLocalPosition
        local=VehicleLocalPosition(); local.timestamp_sample=t//1000
        local.xy_valid=local.z_valid=True; local.z=-10.
        g.position(local)
    s = TruthSnapshot()
    s.run_id = 'test'
    s.header.stamp.sec, s.header.stamp.nanosec = divmod(t, 10**9)
    s.x500_valid = s.target_point_valid = True
    s.x500.pose.orientation.w = 1.
    for a, p, v in zip('xyz', (100., 20., -10.), (-8., 3., 1.)):
        setattr(s.target_point.pose.position, a, p)
        setattr(s.target_point.twist.linear, a, v)
    if g.tracked_target == 'target_drone':
        s.target_drone = s.target_point
        s.target_drone_valid = True
    # Both fields are valid with deliberately different geometry.
    other = 'target_drone' if g.tracked_target == 'target_point' else 'target_point'
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    setattr(s, other, getattr(TruthSnapshot(), other))
    getattr(s, other).pose.position.y = -200.
    setattr(s, other + '_valid', True)
    g.truth(s)
    return s


@pytest.mark.parametrize('target', ['target_point', 'target_drone'])
@pytest.mark.parametrize('method', ['velocity_los', 'pn_truth'])
def test_selection_and_lifecycle(target, method):
    g = Guidance(method=method, tracked_target=target)
    for t in range(10**9, 2_040_000_000, 20_000_000):
        feed(g, t)
        status, hb, sp, sight = g.tick(t)
        assert hb is not None and sp is None and sight is not None
        assert g.diagnostic.azimuth == pytest.approx(math.atan2(20, 100))
        if method == 'pn_truth':
            assert g.acceleration_preview is not None
    assert status.ready
    feed(g, 2_040_000_000, True, False)
    assert g.tick(2_040_000_000)[2] is None
    feed(g, 2_060_000_000, True)
    assert g.tick(2_060_000_000)[2] is not None
    feed(g, 2_080_000_000, False)
    assert g.tick(2_080_000_000)[2] is None
    feed(g, 2_100_000_000, True)
    assert g.tick(2_100_000_000)[2] is not None
    if method == 'pn_truth':
        s = feed(g, 2_120_000_000, True)
        setattr(s, target + '_valid', False)
        g.truth(s)
    else:
        o = velocity_feed(g, 2_120_000_000, True)
        o.valid = False
        g.observe(o)
    assert g.tick(2_120_000_000)[1] is None and g.locked
    feed(g, 2_140_000_000, True)
    assert g.tick(2_140_000_000)[1] is None
    feed(g, 2_160_000_000, False)
    assert g.tick(2_160_000_000)[1] is not None and not g.locked


@pytest.mark.parametrize('target', ['target_point', 'target_drone'])
@pytest.mark.parametrize('invalid', ['flag', 'position', 'velocity'])
def test_selected_invalid_and_unselected_ignored(target, invalid):
    g = Guidance(method='pn_truth', tracked_target=target)
    s = feed(g, 10**9)
    other = 'target_drone' if target == 'target_point' else 'target_point'
    setattr(s, other + '_valid', False)
    getattr(s, other).twist.linear.x = math.nan
    g.truth(s)
    assert g.tick(10**9)[1] is not None
    if invalid == 'flag':
        setattr(s, target + '_valid', False)
    elif invalid == 'position':
        getattr(s, target).pose.position.x = math.inf
    else:
        getattr(s, target).twist.linear.y = math.nan
    g.truth(s)
    assert g.tick(10**9)[1] is None


def test_moving_target_relative_velocity_and_common_translation():
    g = Guidance(method='pn_truth', tracked_target='target_drone')
    s = feed(g, 10**9)
    s.x500.twist.linear.x = 10.
    s.x500.twist.linear.y = 0.
    s.x500.twist.linear.z = 0.
    for target_velocity in ((0., 0., 0.), (2., 4., -1.)):
        for a, v in zip('xyz', target_velocity):
            setattr(s.target_drone.twist.linear, a, v)
        g.truth(s)
        expected = geometry((100., 20., -10.), tuple(v-u for v, u in zip(target_velocity, (10., 0., 0.))))
        g.tick(10**9)
        assert (g.acceleration_preview.vector.x, g.acceleration_preview.vector.y,
                g.acceleration_preview.vector.z) == pytest.approx(acceleration_legacy(
                    expected, g.limits['methods']['pn_truth']['gain'],
                    g.limits['methods']['pn_truth']['legacy_forward_accel'],
                    g.limits['methods']['pn_truth']['legacy_accel_max'])[0])
        rates = (g.diagnostic.azimuth_rate, g.diagnostic.elevation_rate)
        if target_velocity == (0., 0., 0.):
            stationary_rates = rates
    assert rates != pytest.approx(stationary_rates)
    for a, shift in zip('xyz', (30., -7., 4.)):
        for state in (s.x500, s.target_drone):
            setattr(state.twist.linear, a, getattr(state.twist.linear, a) + shift)
    g.truth(s); g.tick(10**9)
    assert (g.diagnostic.azimuth_rate, g.diagnostic.elevation_rate) == pytest.approx(rates)


def test_target_validation():
    with pytest.raises(ValueError, match='tracked_target'):
        Guidance(tracked_target='unknown')


@pytest.mark.parametrize('target', ['target_point', 'target_drone'])
def test_velocity_control_independent_of_truth_velocity(target):
    g = Guidance(tracked_target=target)
    for t in range(10**9, 2_040_000_000, 20_000_000):
        feed(g, t)
        g.tick(t)
    s = feed(g, 2_040_000_000, True)
    first = g.tick(2_040_000_000)[2]
    getattr(s, target).twist.linear.x = 900.
    g.truth(s)
    second = g.tick(2_040_000_000)[2]
    assert list(second.velocity) == list(first.velocity) and second.yaw == first.yaw
    getattr(s, target).twist.linear.x = math.nan
    g.truth(s)
    assert list(g.tick(2_040_000_000)[2].velocity) == list(first.velocity)
