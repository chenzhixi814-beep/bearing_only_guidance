"""Geometry, sample-time interpolation and manual-entry publication contract."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from guidance_math import AttitudeBuffer, bearing, los_ned, rotate
from sim_seeker import observation
from velocity_guidance import Guidance
from bearing_only_guidance_msgs.msg import TruthSnapshot, BearingObservation
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleControlMode


@pytest.mark.parametrize('direction', [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1),(1,2,-3)])
@pytest.mark.parametrize('q', [(1,0,0,0),(.5,.5,.5,.5),(-.5,-.5,-.5,-.5)])
def test_geometry_roundtrip(direction, q):
    beta, alpha = bearing(direction, q)
    norm = math.hypot(*direction)
    assert los_ned(alpha,beta,q) == pytest.approx([v/norm for v in direction],abs=1e-12)


def test_slerp_sign_and_limits():
    b=AttitudeBuffer()
    b.add(1_000_000_000,(1,0,0,0))
    b.add(1_100_000_000,(-math.sqrt(.5),0,0,-math.sqrt(.5)))
    assert rotate(b.at(1_050_000_000),(1,0,0)) == pytest.approx((math.sqrt(.5),math.sqrt(.5),0))
    assert b.at(999_999_999) is None
    assert b.at(1_100_000_001) is None
    b.add(1_300_000_000,(1,0,0,0))
    assert b.at(1_200_000_000) is None
    with pytest.raises(ValueError): b.add(1,(1,0,0,0))
    b.add(4_000_000_000,(1,0,0,0))
    assert len(b.samples)==1


def test_seeker_invalid_geometry_and_provenance():
    s=TruthSnapshot(); s.x500_valid=s.target_point_valid=True; s.run_id='test'; s.epoch=7; s.header.stamp.sec=9
    s.x500.pose.orientation.w=1.
    assert not observation(s).valid
    s.target_point.pose.position.x=3.
    s.target_point.pose.position.z=-3.
    o=observation(s)
    assert o.valid and o.status==BearingObservation.VALID
    assert o.header.stamp==s.header.stamp and (o.run_id,o.epoch)==('test',7)
    assert o.q_alpha==pytest.approx(0, abs=1e-12)
    s.x500.pose.orientation.w=math.nan
    assert not observation(s).valid
    assert math.isnan(observation(s).q_alpha)


def feed(g, t, offboard=False, armed=True, q=(1.,0.,0.,0.)):
    a=VehicleAttitude(); a.timestamp_sample=t//1000; a.q=list(q); g.attitude(a)
    p=VehicleLocalPosition(); p.timestamp_sample=t//1000
    p.v_xy_valid=p.v_z_valid=True; g.position(p)
    m=VehicleControlMode(); m.timestamp=t//1000
    m.flag_armed=armed; m.flag_control_offboard_enabled=offboard; g.control_mode(m)
    o=BearingObservation(); o.header.stamp.sec,o.header.stamp.nanosec=divmod(t,10**9)
    o.valid=True; o.run_id='test'; o.status=BearingObservation.VALID; g.observe(o)
    return o


def prime(g):
    for t in range(1_000_000_000,2_040_000_000,20_000_000):
        feed(g,t)
        status,hb,sp,_=g.tick(t)
        assert hb.velocity and not hb.position and not hb.acceleration and not hb.attitude and not hb.body_rate
        assert sp is None
    assert status.ready


def test_manual_entry_exit_yaw_nan_and_speed():
    g=Guidance(1.); prime(g)
    feed(g,2_040_000_000,True,q=(math.sqrt(.5),0.,0.,math.sqrt(.5)))
    status,hb,sp,sight=g.tick(2_040_000_000)
    assert status.setpoint_published and status.offboard_active
    assert math.hypot(*sp.velocity)==pytest.approx(1.)
    assert all(math.isnan(v) for group in (sp.position,sp.acceleration,sp.jerk) for v in group)
    assert sp.yaw==pytest.approx(math.pi/2) and sp.yawspeed==0.
    from rclpy.serialization import serialize_message
    for msg in (status,hb,sp,sight):
        assert serialize_message(msg)
    assert sp.timestamp==2_040_000
    feed(g,2_060_000_000,True)
    assert g.tick(2_060_000_000)[2].yaw==pytest.approx(0.)  # configured 45-degree camera points forward/up
    feed(g,2_080_000_000,False)
    status,hb,sp,_=g.tick(2_080_000_000)
    assert hb is not None and sp is None and not status.offboard_active
    feed(g,2_100_000_000,True,False)
    assert g.tick(2_100_000_000)[2] is None


def test_delayed_attitude_uses_latest_bracketed_observation():
    g=Guidance(); prime(g)
    feed(g,2_040_000_000)
    o=BearingObservation(); o.header.stamp.sec=2; o.header.stamp.nanosec=50_000_000
    o.run_id='test'; o.valid=True; g.observe(o)
    status,hb,_,sight=g.tick(2_060_000_000)
    assert hb is not None and status.ready
    assert sight.header.stamp.nanosec==40_000_000


@pytest.mark.parametrize('fault', ['stale','nan_angle','nan_velocity','clock','epoch','attitude_time','mode_time'])
def test_fault_clears_and_requires_manual_exit(fault):
    g=Guidance(); prime(g); feed(g,2_040_000_000,True); g.tick(2_040_000_000)
    now=2_060_000_000
    if fault=='stale': now=3_000_000_000
    elif fault=='nan_angle':
        o=feed(g,now,True); o.q_beta=math.nan; g.observe(o)
    elif fault=='nan_velocity':
        p=VehicleLocalPosition(); g.position(p)
    elif fault=='clock': now=1_500_000_000
    elif fault=='epoch':
        o=feed(g,now,True); o.epoch=1; g.observe(o)
    elif fault=='attitude_time':
        a=VehicleAttitude(); a.timestamp_sample=1; a.q=[1.,0.,0.,0.]; g.attitude(a)
    elif fault=='mode_time':
        m=VehicleControlMode(); m.timestamp=1; m.flag_control_offboard_enabled=True; g.control_mode(m)
    status,hb,sp,_=g.tick(now)
    assert hb is None and sp is None and not status.ready
    feed(g,3_020_000_000,True)
    assert g.tick(3_020_000_000)[1] is None
    feed(g,3_040_000_000,False)
    assert g.tick(3_040_000_000)[1] is not None
    assert not g.tick(3_040_000_000)[0].ready


def test_layout_contract():
    root=ET.parse(Path(__file__).resolve().parents[2]/'plotjuggler/IMU_Data.pj4.xml').getroot()
    names={t.get('tab_name') for t in root.iter('Tab')}
    assert {'guidance_seeker','guidance_velocity','guidance_status','guidance_target'} <= names
    transforms={t.get('id'):t for t in root.iter('transform')}
    angles=root.find(".//plot[@title='LOS angles [rad]']")
    assert angles is not None
    assert {(c.get('topic'), c.get('field')) for c in angles.findall('curve')} == {
        ('/seeker/observation', angle) for angle in ('q_beta', 'q_alpha')}
    assert not any(i.get('topic') == '/seeker/observation' for i in root.findall('data_processors/transform/input'))
    assert 'math.sqrt(value*value + v1*v1 + v2*v2)' in transforms['target_distance'].find('script').text


def test_dds_ahead_of_clock_is_deferred_without_priming_reset():
    g=Guidance(); prime(g)
    feed(g,2_040_000_000)
    status,hb,_,sight=g.tick(2_036_000_000)
    assert status.ready and hb is not None
    assert sight.header.stamp.nanosec==20_000_000
    assert g.tick(2_040_000_000)[0].ready


def test_control_mode_600ms_deadline_allows_actual_px4_period():
    g=Guidance(); prime(g)
    feed(g,2_040_000_000,True); g.tick(2_040_000_000)
    old_mode=g.mode
    for t in range(2_060_000_000, 2_641_000_000, 20_000_000):
        feed(g,t,True)
        g.mode_history.clear(); g.mode_history.append(old_mode); g.mode=old_mode
        status,hb,sp,_=g.tick(t)
        assert hb is not None and sp is not None
    feed(g,2_642_000_000,True)
    g.mode_history.clear(); g.mode_history.append(old_mode); g.mode=old_mode
    status,hb,sp,_=g.tick(2_642_000_000)
    assert hb is None and sp is None and g.locked
    assert 'control mode' in status.reason


def test_long_control_cycle_gap_cannot_count_as_continuous_heartbeat():
    g=Guidance(); prime(g)
    feed(g,4_000_000_000)
    status,hb,sp,_=g.tick(4_000_000_000)
    assert hb is None and sp is None and not status.ready


def test_node_publishes_manual_preview_but_gates_px4_trajectory():
    from types import SimpleNamespace
    from velocity_guidance import VelocityGuidance
    from rclpy.serialization import serialize_message

    class Publisher:
        def __init__(self): self.messages=[]
        def publish(self, msg):
            serialize_message(msg)
            self.messages.append(msg)

    g=Guidance(2.)
    now=1_000_000_000
    feed(g,now)
    outputs=[Publisher() for _ in range(4)]
    preview=Publisher()
    node=SimpleNamespace(guidance=g, outputs=outputs, velocity_output=preview,
                         last_reason=None,
                         get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now)),
                         get_logger=lambda:SimpleNamespace(info=lambda _:None))
    VelocityGuidance.cycle(node)
    assert len(preview.messages)==1  # Also before heartbeat priming completes.
    assert not outputs[2].messages
    assert not outputs[0].messages[-1].setpoint_published
    v=preview.messages[-1]
    assert math.hypot(v.vector.x,v.vector.y,v.vector.z)==pytest.approx(2.)
    assert v.header.stamp.sec==1
    prime(g)
    now=2_040_000_000
    feed(g,now,True)
    VelocityGuidance.cycle(node)
    assert len(outputs[2].messages)==1
    assert tuple(outputs[2].messages[-1].velocity)==pytest.approx(
        (preview.messages[-1].vector.x,preview.messages[-1].vector.y,preview.messages[-1].vector.z))
    now=2_060_000_000
    feed(g,now,False)
    VelocityGuidance.cycle(node)
    assert len(outputs[2].messages)==1 and len(preview.messages)==3
    now=3_000_000_000
    VelocityGuidance.cycle(node)
    assert len(preview.messages)==3  # Invalid inputs cannot look freshly valid.


def test_missing_untracked_target_does_not_break_red_ball_observation():
    s=TruthSnapshot()
    s.x500_valid=s.target_point_valid=True
    s.x500.pose.orientation.w=1.
    s.target_point.pose.position.z=-20.
    s.target_point.pose.position.x=20.
    assert not s.target_drone_valid and observation(s).valid
    assert not observation(s, 'target_drone').valid
    s.target_point_valid=False
    result=observation(s)
    assert not result.valid and math.isnan(result.q_alpha)
    assert 'missing' in result.reason
