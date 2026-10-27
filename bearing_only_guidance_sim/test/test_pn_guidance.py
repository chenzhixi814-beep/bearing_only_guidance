"""Analytic geometry, finite differences and truth PN publication/lifecycle contract."""
import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import geometry, acceleration
from velocity_guidance import Guidance
from bearing_only_guidance_msgs.msg import TruthSnapshot
from px4_msgs.msg import VehicleControlMode, VehicleLocalPosition
from camera_up import CameraModel, default_camera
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
                  forward_accel_min=0, forward_accel_max=5, startup_speed=2)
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
    local = VehicleLocalPosition(); local.timestamp_sample=t//1000
    local.xy_valid=local.z_valid=True; local.x=1.; local.y=2.; local.z=-3.
    g.position(local)
    s = TruthSnapshot(); s.run_id=run; s.epoch=epoch
    s.header.stamp.sec,s.header.stamp.nanosec=divmod(t,10**9)
    s.x500_valid=s.target_point_valid=True; s.x500.pose.orientation.w=1.
    for axis,x,y in zip('xyz',r,v):
        setattr(s.target_point.pose.position,axis,x)
        setattr(s.x500.twist.linear,axis,-y)
    g.truth(s)
    return s


def tick(g, now):
    result = g.tick(now)
    if result[2] is not None:
        g.published(result[2])
    return result


def prime(g):
    for t in range(10**9,2_040_000_000,20_000_000):
        feed(g,t)
        status,hb,sp,sight=tick(g, t)
        assert hb.acceleration and not any((hb.position,hb.velocity,hb.attitude,hb.body_rate,hb.thrust_and_torque,hb.direct_actuator))
        assert sp is None
    assert status.ready


def test_manual_gate_nan_preview_and_crossing():
    from static_constraints import load_limits
    limits=load_limits()
    limits['methods']['pn_truth']=dict(gain=3.,closing_speed=10.,closing_speed_gain=1.,
        forward_accel_max=20.,forward_accel_min=2.,startup_speed=2.,
        legacy_forward_accel=2.,legacy_accel_max=5.)
    g=Guidance(method='pn_truth',limits=limits); prime(g)
    feed(g,2_040_000_000,True)
    status,hb,sp,sight=tick(g, 2_040_000_000)
    assert status.setpoint_published
    assert tuple(sp.acceleration)==pytest.approx((2,0,0))
    assert all(math.isnan(x) for a in (sp.position,sp.velocity,sp.jerk) for x in a)
    assert sight.header.frame_id=='gazebo_world_ned'
    assert g.diagnostic.header.stamp==sight.header.stamp
    feed(g,2_060_000_000,True,r=(0.,0.,0.))
    assert tick(g, 2_060_000_000)[2] is not None
    assert g.diagnostic.header.stamp.nanosec==40_000_000
    feed(g,2_080_000_000,True,r=(-1.,0.,0.),v=(-2.,0.,0.))
    sp=tick(g, 2_080_000_000)[2]
    assert tuple(sp.acceleration)==pytest.approx((-2,0,0))
    assert g.state=='tracking' and g.constraint_diagnostic['nominal_yaw']==pytest.approx(math.pi)
    from rclpy.serialization import serialize_message
    for msg in (sp,g.diagnostic,g.acceleration_preview): assert serialize_message(msg)


@pytest.mark.parametrize('fault',['stale','clock','epoch','run','sample_time','invalid'])
def test_fault_latch(fault):
    g=Guidance(method='pn_truth'); prime(g)
    feed(g,2_040_000_000,True); tick(g, 2_040_000_000)
    t=2_060_000_000
    if fault=='stale':
        for t in range(2_060_000_000,2_581_000_000,20_000_000):
            feed(g,t,True,r=(0.,0.,0.)); result=tick(g, t)
    elif fault=='clock': result=tick(g, 1_900_000_000)
    else:
        s=feed(g,t,True,epoch=int(fault=='epoch'),run='new' if fault=='run' else 'test')
        if fault=='sample_time': s.header.stamp.sec=1; g.truth(s)
        if fault=='invalid': s.x500_valid=False; g.truth(s)
        result=tick(g, t)
    assert result[1] is None and result[2] is None and g.locked
    feed(g,2_600_000_000,True); assert tick(g, 2_600_000_000)[1] is None
    feed(g,2_620_000_000,False)
    status,hb,sp,_=tick(g, 2_620_000_000)
    assert hb is not None and not status.ready and sp is None


def test_future_sample_deferred():
    g=Guidance(method='pn_truth'); prime(g)
    feed(g,2_040_000_000,r=(0.,10.,0.))
    assert tick(g, 2_036_000_000)[3].vector.x==pytest.approx(1)
    assert tick(g, 2_040_000_000)[3].vector.y==pytest.approx(1)
    g=Guidance(method='pn_truth'); feed(g,10**9)
    assert tick(g, 900_000_000)[1] is None
    assert tick(g, 1_000_000_000)[1] is not None



def test_vertical_holds_heading_and_default_uses_no_truth_for_control():
    from test_velocity_guidance import feed as velocity_feed
    g=Guidance(method='pn_truth'); prime(g)
    feed(g,2_040_000_000,True,r=(0.,10.,0.)); tick(g, 2_040_000_000)
    feed(g,2_060_000_000,True,r=(0.,0.,-10.))
    assert tick(g, 2_060_000_000)[2] is not None
    assert g.constraint_diagnostic['nominal_yaw']==pytest.approx(math.pi/2)
    assert not g.diagnostic.angle_rates_valid
    g=Guidance()
    velocity_feed(g,10**9)
    initial=tick(g, 10**9)[3]
    s=TruthSnapshot(); s.run_id='truth'; s.x500_valid=s.target_point_valid=True
    s.header.stamp.sec=1; s.target_point.pose.position.x=10.
    g.truth(s)
    status,hb,sp,sight=tick(g, 10**9)
    assert hb.velocity and sight==initial and g.diagnostic is not None
    s.epoch=1; g.truth(s)
    assert tick(g, 10**9)[1].velocity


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
