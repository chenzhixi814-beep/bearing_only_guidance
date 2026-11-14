"""Mode configuration, lifecycle and transport contracts."""
import copy
import math
from pathlib import Path
import sys
import pytest
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from algorithm_inputs import fixed_limits, make_guidance
from guidance_core import load_limits
from test_pn_guidance import feed
from px4_msgs.msg import VehicleAttitude, VehicleAttitudeSetpoint, TrajectorySetpoint


def limits():
    c = fixed_limits()
    return c


def attitude(g,t,q=(1.,0.,0.,0.)):
    m = VehicleAttitude(); m.timestamp_sample=t//1000; m.q=list(q)
    g.attitude(m)




def test_preview_tracking_ack_and_duplicate(monkeypatch):
    g=make_guidance(truth=True,limits=limits())
    t=10**9;feed(g,t)
    status,hb,sp,_=g.tick(t)
    assert hb.attitude and not any((hb.position,hb.velocity,hb.acceleration,hb.body_rate,hb.thrust_and_torque,hb.direct_actuator))
    assert sp is None
    assert g.command_output is not None
    feed(g,t,True);g.mode.flag_armed=False
    status,hb,sp,_=g.tick(t)
    assert hb.attitude and sp is None and not status.offboard_active
    # Neither the old upright mapping nor execution projection is permitted.
    import guidance_node
    t+=20_000_000;feed(g,t,True);attitude(g,t)
    status,hb,sp,_=g.tick(t)
    assert isinstance(sp,VehicleAttitudeSetpoint) and hb.attitude and not hb.acceleration
    assert not status.setpoint_published and g.last_publish_time is None and g.last_attitude_command is None
    assert g.command_output is None
    reference = g.pending_acceleration_reference
    g.published_attitude(sp)
    assert (g.command_output.vector.x, g.command_output.vector.y, g.command_output.vector.z) == pytest.approx(reference)
    assert g.pending_acceleration_reference is None
    assert g.last_publish_time==t and g.last_acceleration_time==t
    assert g.constraint_diagnostic['executed']['interface']=='attitude_tracking'
    assert 'acceleration' not in g.constraint_diagnostic['executed']
    assert g.tick(t)[2] is None
    for _ in range(7):
        t+=20_000_000;feed(g,t,True)
        sp=g.tick(t)[2]
        assert sp is not None  # actual attitude is now stale, but no fallback needs it
        g.published_attitude(sp)


def test_initialization_fault():
    g=make_guidance(truth=True,limits=limits());t=10**9
    feed(g,t,True)
    g.attitude_history.clear()
    status,hb,sp,_=g.tick(t)
    assert hb is sp is None and status.state=='fault'


def test_holding_reacquire():
    g=make_guidance(truth=True,limits=limits());t=10**9
    feed(g,t,True);attitude(g,t)
    g.published_attitude(g.tick(t)[2])
    # Truth remains independent of simulated visibility, but a short truth gap holds.
    t+=20_000_000;feed(g,t,True);g.truth_history.clear()
    status,hb,sp,_=g.tick(t)
    assert status.state=='holding' and hb.position and not hb.attitude
    assert isinstance(sp,TrajectorySetpoint)
    g.published(sp)
    t+=20_000_000;feed(g,t,True);attitude(g,t,(0.,1.,0.,0.))
    status,hb,sp,_=g.tick(t)
    assert status.state=='tracking' and hb.attitude
    assert isinstance(sp,VehicleAttitudeSetpoint)


def test_los_loss_recovery_and_fault():
    from test_los_guidance import feed as los_feed
    from bearing_only_guidance_msgs.msg import LosEstimate
    g=make_guidance(truth=False,limits=limits());t=10**9
    los_feed(g,t);attitude(g,t)
    g.published_attitude(g.tick(t)[2])
    t+=20_000_000;los_feed(g,t,status=LosEstimate.TARGET_LOST)
    s,hb,sp,_=g.tick(t)
    assert s.state=='holding_last_command' and hb.attitude and not hb.position
    assert g.last_attitude_command is not None and not g.locked
    g.published_attitude(sp)
    t+=20_000_000;los_feed(g,t);attitude(g,t)
    s,hb,sp,_=g.tick(t)
    assert s.state=='tracking' and isinstance(sp,VehicleAttitudeSetpoint)
    g.published_attitude(sp)
    t+=20_000_000;los_feed(g,t,status=LosEstimate.INVALID_INPUT)
    assert g.tick(t)[1] is None and g.locked
    t+=20_000_000;los_feed(g,t)
    assert g.tick(t)[1] is None


@pytest.mark.parametrize('failure,offboard', [(False, False), (False, True), (True, True)])
def test_transport_order_and_failure(failure, offboard):
    from types import SimpleNamespace
    from guidance_node import GuidanceNode
    g=make_guidance(truth=True,limits=limits());t=10**9
    feed(g,t,offboard);attitude(g,t)
    events=[]
    class Output:
        def __init__(self,name):self.name=name;self.messages=[]
        def publish(self,msg):
            events.append(self.name)
            if failure and self.name=='attitude':raise RuntimeError('transport failed')
            self.messages.append(msg)
    outputs=[Output(n) for n in ('status','heartbeat','trajectory','los')]
    node=SimpleNamespace(guidance=g,outputs=outputs,attitude_publisher=Output('attitude'),
        last_reason=None,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=t)),
        get_logger=lambda:SimpleNamespace(info=lambda _:None,warning=lambda _:None),preview_attitudes=[],
        **{name:Output(name) for name in ('feedback_publisher','command_publisher','command_body_publisher',
            'constraint_output','rate_output','acceleration_output','acceleration_body_output')})
    if failure:
        with pytest.raises(RuntimeError):GuidanceNode.cycle(node)
        assert g.last_publish_time is None and g.last_attitude_command is None
        assert g.command_output is None and g.pending_acceleration_reference is None
        assert not g.publish_status.setpoint_published
        assert events==['heartbeat','attitude']
    else:
        GuidanceNode.cycle(node)
        assert events[:3] == (['heartbeat','attitude','status'] if offboard else ['heartbeat','status','los'])
        assert not outputs[2].messages
        assert len(node.command_publisher.messages) == len(node.command_body_publisher.messages) == 1
        ned = node.command_publisher.messages[0]
        frd = node.command_body_publisher.messages[0]
        assert ned.header.frame_id == "local_ned"
        assert frd.header.frame_id == "base_link_frd"
        assert (frd.vector.x, frd.vector.y, frd.vector.z) == pytest.approx(
            (ned.vector.x, ned.vector.y, ned.vector.z))
        assert outputs[0].messages[-1].setpoint_published == offboard
        assert bool(node.attitude_publisher.messages) == offboard






@pytest.mark.parametrize('mode,response', [('acceleration',False),('attitude',False),('acceleration',True)])
def test_analysis_required_control_topic(tmp_path,monkeypatch,mode,response):
    import analyze_performance_trial as analysis
    class EmptyReader:
        def open(self,*args):pass
        def get_all_topics_and_types(self):return []
        def has_next(self):return False
    monkeypatch.setattr(analysis.rosbag2_py,'SequentialReader',EmptyReader)
    (tmp_path/'parameters').mkdir()
    (tmp_path/'parameters/guidance.resolved.yaml').write_text(yaml.safe_dump(dict(command_mode=mode)))
    result=analysis.analyze(tmp_path,'target_point',response=response)
    required=result['missing_topics']
    if response:
        assert '/fmu/out/vehicle_attitude_setpoint_v1' in required
    else:
        assert '/fmu/out/vehicle_attitude_setpoint_v1' not in required
        topic='/fmu/in/vehicle_attitude_setpoint_v1' if mode=='attitude' else '/fmu/in/trajectory_setpoint'
        assert topic in required


def test_frozen_worktree_pn_golden():
    import json
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from px4_msgs.msg import VehicleControlMode, VehicleLocalPosition
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera
    golden=json.loads((Path(__file__).parent/'fixtures/algorithm/pn-attitude-golden.json').read_text())
    config=fixed_camera().config;config['tilt_deg']=15.
    g=make_guidance(limits=golden['limits'],camera=CameraModel(config))
    t=10**9
    mode=VehicleControlMode();mode.timestamp=t//1000;mode.flag_armed=mode.flag_control_offboard_enabled=True;g.control_mode(mode)
    local=VehicleLocalPosition();local.timestamp_sample=t//1000;local.xy_valid=local.z_valid=True;g.position(local)
    attitude(g,t)
    truth=TruthSnapshot();truth.run_id='golden';truth.custom_drone_valid=truth.target_point_valid=True
    truth.header.stamp.sec=1;truth.custom_drone.pose.orientation.w=1.
    truth.target_point.pose.position.x=100.;truth.target_point.pose.position.y=5.;truth.target_point.pose.position.z=-50.
    truth.custom_drone.twist.linear.x=10.;truth.target_point.twist.linear.y=2.;g.truth(truth)
    _,hb,sp,_=g.tick(t)
    assert hb.attitude
    assert list(sp.q_d)==pytest.approx(golden['q_d'],abs=1e-6)
    assert list(sp.thrust_body)==pytest.approx(golden['thrust_body'],abs=1e-6)
    assert g.constraint_diagnostic['desired_tilt_rad']==pytest.approx(golden['desired_tilt_rad'],abs=1e-9)
    assert g.constraint_diagnostic['desired_thrust']==pytest.approx(golden['desired_thrust'],abs=1e-9)


@pytest.mark.parametrize('mode',['pn','center','blend'])
def test_one_conversion_per_cycle_and_loss_repeats_published_command(monkeypatch,mode):
    import guidance_node
    from test_los_guidance import feed as los_feed
    from bearing_only_guidance_msgs.msg import LosEstimate
    config=limits();config['attitude_guidance']['mode']=mode
    g=make_guidance(truth=False,limits=config)
    calls=[];original=guidance_node.convert_acceleration
    def convert(*args,**kwargs):
        calls.append(1)
        return original(*args,**kwargs)
    monkeypatch.setattr(guidance_node,'convert_acceleration',convert)
    t=10**9;los_feed(g,t)
    _,hb,sp,_=g.tick(t)
    assert len(calls)==1 and isinstance(sp,VehicleAttitudeSetpoint)
    g.published_attitude(sp)
    assert g.constraint_diagnostic['attitude_mode']==mode
    if mode=='center':assert -sp.thrust_body[2]==pytest.approx(config['thrust_max'])
    t+=20_000_000;los_feed(g,t,status=LosEstimate.TARGET_LOST)
    s,hb,sp,_=g.tick(t)
    assert len(calls)==1 and s.state=='holding_last_command' and hb.attitude
    assert isinstance(sp,VehicleAttitudeSetpoint) and g.last_attitude_command is not None


def test_pn_inverted_tracking_has_no_tilt_gate():
    from attitude_conversion import quaternion_matrix
    g=make_guidance(truth=True)
    t=10**9;feed(g,t,True,r=(0.,0.,10.))
    s,hb,sp,_=g.tick(t)
    assert s.state=='tracking' and hb.attitude
    assert quaternion_matrix(sp.q_d)[2,2]==pytest.approx(-1.)
    assert g.constraint_diagnostic['desired_tilt_rad']==pytest.approx(math.pi)
