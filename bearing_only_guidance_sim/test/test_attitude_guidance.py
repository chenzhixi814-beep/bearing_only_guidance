"""Mode configuration, lifecycle and transport contracts."""
import copy
import math
from pathlib import Path
import sys
import pytest
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from algorithm_inputs import fixed_limits, make_guidance
from static_constraints import load_limits
from test_pn_guidance import feed
from px4_msgs.msg import VehicleAttitude, VehicleAttitudeSetpoint, TrajectorySetpoint


def limits():
    c = fixed_limits()
    c.update(command_mode='attitude', enable_fov_constraints=False)
    c['acceleration_tracking']['enabled'] = False
    return c


def attitude(g,t,q=(1.,0.,0.,0.)):
    m = VehicleAttitude(); m.timestamp_sample=t//1000; m.q=list(q)
    g.attitude(m)


def test_config(tmp_path):
    c = limits(); path=tmp_path/'config.yaml'
    path.write_text(yaml.safe_dump(c))
    assert load_limits(path)==c
    del c['command_mode'];path.write_text(yaml.safe_dump(c))
    assert load_limits(path)['command_mode']=='acceleration'
    for mode,fov,pi in [('bad',False,False),('attitude',True,False),('attitude',False,True)]:
        c.update(command_mode=mode,enable_fov_constraints=fov)
        c['acceleration_tracking']['enabled']=pi
        path.write_text(yaml.safe_dump(c))
        with pytest.raises(ValueError):load_limits(path)


def test_preview_tracking_ack_and_duplicate(monkeypatch):
    g=make_guidance(method='pn_truth',limits=limits())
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
    monkeypatch.setattr(guidance_node,'acceleration_attitude',lambda *a:pytest.fail('upright mapping used'))
    monkeypatch.setattr(guidance_node,'limit_command',lambda *a:pytest.fail('execution gate used'))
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
    g=make_guidance(method='pn_truth',limits=limits());t=10**9
    feed(g,t,True)
    status,hb,sp,_=g.tick(t)
    assert hb is sp is None and status.state=='fault'


def test_holding_reacquire():
    g=make_guidance(method='pn_truth',limits=limits());t=10**9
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
    g=make_guidance(method='pn_los',limits=limits());t=10**9
    los_feed(g,t);attitude(g,t)
    g.published_attitude(g.tick(t)[2])
    t+=20_000_000;los_feed(g,t,status=LosEstimate.TARGET_LOST)
    s,hb,sp,_=g.tick(t)
    assert s.state=='holding' and hb.position and not hb.attitude and not hb.acceleration
    assert g.last_attitude_command is None and not g.locked
    g.published(sp)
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
    g=make_guidance(method='pn_truth',limits=limits());t=10**9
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


def test_launch_mode_contract():
    source=(Path(__file__).resolve().parents[1]/'launch/sitl.launch.py').read_text()
    assert "*(['--require-mapping-ready'] if limits['command_mode'] == 'acceleration' else [])" in source
    assert "px4_parameter_overrides.update(PX4_PARAM_FD_FAIL_R='0', PX4_PARAM_FD_FAIL_P='0')" in source
    assert "configured_failure_angle_deg=performance['failure_angle_deg']" in source


def test_inverted_tracking_ignores_tilt_gate(monkeypatch):
    import guidance_node
    from attitude_conversion import quaternion_matrix
    g=make_guidance(method='pursuit_truth',limits=limits());t=10**9
    monkeypatch.setattr(guidance_node,'nominal',lambda *args:(0.,0.,20.))
    feed(g,t,True);attitude(g,t)
    s,hb,sp,_=g.tick(t)
    assert s.state=='tracking' and isinstance(sp,VehicleAttitudeSetpoint)
    assert quaternion_matrix(sp.q_d)[2,2] == pytest.approx(-1.)
    assert g.constraint_diagnostic['desired_tilt_rad'] == pytest.approx(math.pi)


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
