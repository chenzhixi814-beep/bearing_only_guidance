"""Analytic geometry, finite differences and truth PN publication/lifecycle contract."""
import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import geometry, acceleration
from algorithm_inputs import make_guidance as Guidance
from bearing_only_guidance_msgs.msg import TruthSnapshot
from px4_msgs.msg import VehicleControlMode, VehicleLocalPosition, VehicleStatus
from camera_up import CameraModel
from algorithm_inputs import fixed_camera as default_camera
from functools import partial
config = default_camera().config
config["tilt_deg"] = 90.
Guidance = partial(Guidance, camera=CameraModel(config))


@pytest.mark.parametrize('r,v', [((10,0,0),(-2,0,0)), ((10,0,0),(-2,3,0)),
                                 ((10,0,0),(0,0,-3)), ((-10,0,2),(0,3,1)),
                                 ((4,-3,-8),(-2,3,4))])
def test_rates_and_reconstruction(r, v):
    u, du, closing, angles = geometry(r, v)
    az, el, da, de, valid = angles
    assert valid
    dt = 1e-5
    plus = geometry(tuple(x+dt*y for x,y in zip(r,v)), v)
    minus = geometry(tuple(x-dt*y for x,y in zip(r,v)), v)
    delta = plus[3][0]-minus[3][0]
    assert math.atan2(math.sin(delta), math.cos(delta))/(2*dt) == pytest.approx(da, abs=1e-9)
    assert (plus[3][1]-minus[3][1])/(2*dt) == pytest.approx(de, abs=1e-9)
    reconstructed = (-math.cos(el)*math.sin(az)*da-math.sin(el)*math.cos(az)*de,
                     math.cos(el)*math.cos(az)*da-math.sin(el)*math.sin(az)*de,
                     -math.cos(el)*de)
    assert reconstructed == pytest.approx(du, abs=1e-12)
    assert sum(x*y for x,y in zip(u,du)) == pytest.approx(0, abs=1e-12)
    assert tuple((a-b)/(2*dt) for a,b in zip(plus[0],minus[0])) == pytest.approx(du, abs=1e-9)


def test_signs_vertical_and_acceleration():
    assert geometry((10,0,0),(0,3,-2))[3][2:4] == pytest.approx((.3,.2))
    geo = geometry((0,0,-10),(2,3,1))
    assert not geo[3][4] and all(math.isnan(x) for x in geo[3][2:4])
    config = dict(gain=3, closing_speed=2, closing_speed_gain=1,
                  forward_accel_min=0, startup_speed=2)
    assert all(math.isfinite(x) for x in acceleration(geo, (0,0,0), config, 5)[0])
    for v in ((0,0,0), (2,3,0), (-2,0,0)):
        command, _, diag = acceleration(geometry((10,0,0),v), (0,0,0), config, 5)
        assert command == pytest.approx((max(2+v[0],0),0,0))
    a, _, _ = acceleration(geometry((10,0,0),(-10,20,0)), (10,-20,0), config, 5)
    assert math.hypot(*a) == pytest.approx(5)
    assert a[1] > 0


def feed(g, t, offboard=False, r=(10.,0.,0.), v=(0.,0.,0.), epoch=0, run='test'):
    m = VehicleControlMode(); m.timestamp=t//1000
    m.flag_armed=True; m.flag_control_offboard_enabled=offboard
    g.control_mode(m)
    from px4_msgs.msg import VehicleAttitude
    actual = VehicleAttitude(); actual.timestamp_sample=t//1000; actual.q=[1.,0.,0.,0.]
    g.attitude(actual)
    local = VehicleLocalPosition(); local.timestamp_sample=t//1000
    local.xy_valid=local.z_valid=True; local.x=1.; local.y=2.; local.z=-3.
    g.position(local)
    s = TruthSnapshot(); s.run_id=run; s.epoch=epoch
    s.header.stamp.sec,s.header.stamp.nanosec=divmod(t,10**9)
    s.custom_drone_valid=s.target_point_valid=True; s.custom_drone.pose.orientation.w=1.
    for axis,x,y in zip('xyz',r,v):
        setattr(s.target_point.pose.position,axis,x)
        setattr(s.custom_drone.twist.linear,axis,-y)
    g.truth(s)
    return s


def tick(g, now):
    result = g.tick(now)
    if result[2] is not None:
        from px4_msgs.msg import VehicleAttitudeSetpoint
        if isinstance(result[2], VehicleAttitudeSetpoint):
            g.published_attitude(result[2])
        else:
            g.published(result[2])
    return result


def prime(g):
    for t in range(10**9,2_040_000_000,20_000_000):
        feed(g,t)
        status,hb,sp,sight=tick(g, t)
        assert hb.attitude and not any((hb.position,hb.velocity,hb.acceleration,hb.body_rate,hb.thrust_and_torque,hb.direct_actuator))
        assert sp is None
    assert status.ready


def test_manual_gate_nan_preview_and_crossing():
    from algorithm_inputs import fixed_limits as load_limits
    limits=load_limits()
    limits['methods']['pn']=dict(gain=3.,closing_speed=10.,closing_speed_gain=1.,
        forward_accel_min=2.,startup_speed=2.)
    g=Guidance(truth=True,limits=limits); prime(g)
    feed(g,2_040_000_000,True)
    status,hb,sp,sight=tick(g, 2_040_000_000)
    assert status.setpoint_published
    assert tuple(g.constraint_diagnostic['nominal'])==pytest.approx((10,0,0))
    assert len(sp.q_d) == 4 and sp.thrust_body[2] < 0
    assert sight.header.frame_id=='gazebo_world_ned'
    assert g.diagnostic.header.stamp==sight.header.stamp
    feed(g,2_060_000_000,True,r=(0.,0.,0.))
    assert tick(g, 2_060_000_000)[2] is not None
    assert g.diagnostic.header.stamp.nanosec==40_000_000
    feed(g,2_080_000_000,True,r=(-1.,0.,0.),v=(-2.,0.,0.))
    sp=tick(g, 2_080_000_000)[2]
    assert tuple(g.constraint_diagnostic['nominal'])==pytest.approx((-12,0,0))
    assert g.state=='tracking' and g.constraint_diagnostic['nominal_yaw']==pytest.approx(math.pi)
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(math.pi)
    from rclpy.serialization import serialize_message
    for msg in (sp,g.diagnostic,g.acceleration_preview): assert serialize_message(msg)


def test_short_truth_gap_holds_position_then_resumes_guidance():
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,True); tick(g,2_040_000_000)
    for t in range(2_060_000_000,2_160_000_000,20_000_000):
        feed(g,t,True,r=(0.,0.,0.)); tick(g,t)
    feed(g,2_160_000_000,True,r=(0.,0.,0.))
    status,hb,sp,_=tick(g,2_160_000_000)
    assert status.state=='holding' and hb.position and not hb.acceleration
    assert list(sp.position)==pytest.approx([1.,2.,-3.])
    assert not g.locked
    feed(g,2_180_000_000,True)
    status,hb,sp,_=tick(g,2_180_000_000)
    assert status.state=='tracking' and hb.attitude
    assert all(math.isfinite(x) for x in sp.q_d)


def test_failsafe_mode_change_does_not_unlock_offboard_fault():
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,True); tick(g,2_040_000_000)
    g.invalidate('injected input fault')
    status=VehicleStatus(); status.nav_state_user_intention=VehicleStatus.NAVIGATION_STATE_OFFBOARD
    g.vehicle_status(status)
    feed(g,2_060_000_000,False)
    tick(g,2_060_000_000)
    assert g.locked
    status.nav_state_user_intention=VehicleStatus.NAVIGATION_STATE_POSCTL
    g.vehicle_status(status)
    feed(g,2_080_000_000,False)
    tick(g,2_080_000_000)
    assert not g.locked


def test_disarmed_offboard_mode_does_not_latch_input_fault():
    g=Guidance(truth=True); prime(g)
    mode=VehicleControlMode(); mode.timestamp=2_040_000
    mode.flag_control_offboard_enabled=True; mode.flag_armed=False
    g.control_mode(mode)
    g.invalidate('post-disarm feedback stale')
    assert not g.locked


def test_estimator_reset_reports_its_cause_without_stale_mode_masking():
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,True); tick(g,2_040_000_000)
    feed(g,2_060_000_000,True)
    local=VehicleLocalPosition(); local.timestamp_sample=2_060_000
    local.xy_valid=local.z_valid=True; local.heading_reset_counter=1
    g.position(local)
    status,hb,sp,_=tick(g,2_060_000_000)
    assert status.state=='fault' and status.reason=='local estimator reset'
    assert hb is sp is None and g.locked


@pytest.mark.parametrize('fault',['stale','clock','epoch','run','sample_time','invalid'])
def test_fault_latch(fault):
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,True); tick(g, 2_040_000_000)
    t=2_060_000_000
    if fault=='stale':
        for t in range(2_060_000_000,2_581_000_000,20_000_000):
            feed(g,t,True,r=(0.,0.,0.)); result=tick(g, t)
    elif fault=='clock': result=tick(g, 1_900_000_000)
    else:
        s=feed(g,t,True,epoch=int(fault=='epoch'),run='new' if fault=='run' else 'test')
        if fault=='sample_time': s.header.stamp.sec=1; g.truth(s)
        if fault=='invalid': s.custom_drone_valid=False; g.truth(s)
        result=tick(g, t)
    assert result[1] is None and result[2] is None and g.locked
    feed(g,2_600_000_000,True); assert tick(g, 2_600_000_000)[1] is None
    feed(g,2_620_000_000,False)
    status,hb,sp,_=tick(g, 2_620_000_000)
    assert hb is not None and not status.ready and sp is None


def test_future_sample_deferred():
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,r=(0.,10.,0.))
    assert tick(g, 2_036_000_000)[3].vector.x==pytest.approx(1)
    assert tick(g, 2_040_000_000)[3].vector.y==pytest.approx(1)
    g=Guidance(truth=True); feed(g,10**9)
    assert tick(g, 900_000_000)[1] is None
    assert tick(g, 1_000_000_000)[1] is not None



def test_vertical_holds_heading():
    g=Guidance(truth=True); prime(g)
    feed(g,2_040_000_000,True,r=(0.,10.,0.)); tick(g, 2_040_000_000)
    feed(g,2_060_000_000,True,r=(0.,0.,-10.))
    assert tick(g, 2_060_000_000)[2] is not None
    assert g.constraint_diagnostic['nominal_yaw']==pytest.approx(math.pi/2)
    assert not g.diagnostic.angle_rates_valid


def test_disabled_target_yaw_latches_px4_heading_until_next_takeover():
    from algorithm_inputs import fixed_limits
    limits = fixed_limits()
    limits['align_yaw_to_target'] = False
    g = Guidance(truth=True, limits=limits)
    prime(g)
    feed(g, 2_040_000_000, True, r=(0., 10., 0.))
    g.local_history[-1].heading = .4
    sp = tick(g, 2_040_000_000)[2]
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(.4)
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(.4)

    feed(g, 2_060_000_000, True, r=(-10., 0., 0.))
    g.local_history[-1].heading = -.7
    sp = tick(g, 2_060_000_000)[2]
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(.4)
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(.4)

    for t in range(2_080_000_000, 2_200_000_000, 20_000_000):
        feed(g, t, True, r=(0., 0., 0.))
        g.local_history[-1].heading = -.7
        status, _, sp, _ = tick(g, t)
    assert status.state == 'holding' and sp.yaw == pytest.approx(.4)
    feed(g, 2_200_000_000, True, r=(0., -10., 0.))
    g.local_history[-1].heading = -.7
    status, _, sp, _ = tick(g, 2_200_000_000)
    assert status.state == 'tracking' and g.constraint_diagnostic['nominal_yaw'] == pytest.approx(.4)

    feed(g, 2_220_000_000, False)
    tick(g, 2_220_000_000)
    assert g.fixed_heading is None
    feed(g, 2_240_000_000, True)
    g.local_history[-1].heading = -.7
    sp = tick(g, 2_240_000_000)[2]
    assert g.constraint_diagnostic['nominal_yaw'] == pytest.approx(-.7)


def test_integrated_pn_layout():
    import xml.etree.ElementTree as ET
    root=ET.parse(Path(__file__).resolve().parents[2]/'plotjuggler/IMU_Data_camera_up.pj4.xml')
    assert root.find("tabbed_widget/Tab[@tab_name='guidance_relative_camera']") is not None
    curves={(c.get('topic'),c.get('field')) for c in root.iter('curve')}
    assert ('/sim/guidance/los_rate_ned','azimuth_rate') in curves
    assert ('/sim/guidance/los_rate_ned','elevation_rate') in curves
    assert ('/sim/guidance/status','ready') in curves
    for axis in 'xyz':
        assert ('/sim/guidance/acceleration_setpoint','vector/'+axis) in curves
        assert ('/sim/guidance/los_ned','vector/'+axis) in curves
