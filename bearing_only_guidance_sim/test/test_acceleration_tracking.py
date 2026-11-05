"""Independent gravity/sign/time cases, PI plant, protection and ROS lifecycle."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from acceleration_tracking import AccelerationTracking, limit_command, verify_sensor_origin
from static_constraints import G, acceleration_attitude
from guidance_math import rotate
from algorithm_inputs import fixed_limits, make_guidance
from px4_msgs.msg import SensorCombined, VehicleAttitude
from test_pn_guidance import feed


def controller():
    config = copy.deepcopy(fixed_limits()['acceleration_tracking'])
    config['enabled'] = True
    return AccelerationTracking(config)


def attitude(t, q=(1., 0., 0., 0.), reset=0):
    return NS(timestamp_sample=t//1000, q=q, quat_reset_counter=reset)


def sensor(t, specific=(0., 0., -G), relative=0, clipping=0):
    return NS(timestamp=t//1000, accelerometer_timestamp_relative=relative,
              accelerometer_m_s2=specific, accelerometer_clipping=clipping, accel_calibration_count=0)


@pytest.mark.parametrize('q', [(1.,0.,0.,0.), (math.sqrt(.5),math.sqrt(.5),0.,0.),
                               (math.sqrt(.5),0.,math.sqrt(.5),0.), (0.,0.,0.,1.)])
@pytest.mark.parametrize('motion', [(0.,0.,0.), (0.,0.,G), (2.,-3.,-1.)])
def test_motion_recovery(q, motion):
    c=controller(); t=1_000_000_000
    specific=rotate((q[0],-q[1],-q[2],-q[3]), (motion[0],motion[1],motion[2]-G))
    c.attitude(attitude(t,q)); c.sensor(sensor(t,specific))
    assert c.update(t) is None
    assert c.feedback == pytest.approx(motion,abs=1e-12)


def test_relative_sampling_slerp_and_no_extrapolation():
    c=controller(); t=1_000_000_000
    c.attitude(attitude(t)); c.attitude(attitude(t+80_000_000,(0.,0.,0.,1.)))
    c.sensor(sensor(t+50_000_000,(1.,0.,-G),relative=-10000))
    assert c.update(t+40_000_000) is not None  # future right bracket is ineligible
    assert c.update(t+80_000_000) is None
    assert c.feedback_stamp==t+40_000_000
    assert c.feedback==pytest.approx((0.,1.,0.),abs=1e-12)
    c.sensor(sensor(t+90_000_000))
    c.update(t+90_000_000)
    assert c.feedback_stamp==t+40_000_000  # no extrapolation
    assert c.update(t+141_000_000) is not None
    c=controller();c.attitude(attitude(t));c.attitude(attitude(t+101_000_000))
    c.sensor(sensor(t+50_000_000)); assert c.update(t+101_000_000) is not None


def test_duplicate_reorder_clipping_and_filter():
    c=controller();t=10**9
    c.attitude(attitude(t));c.sensor(sensor(t));c.update(t)
    c.attitude(attitude(t+20_000_000));c.sensor(sensor(t+20_000_000,(10.,0.,-G)))
    c.update(t+20_000_000)
    expected=10*(1-math.exp(-2*math.pi*2*.02))
    assert c.feedback[0]==pytest.approx(expected)
    c.sensor(sensor(t+20_000_000,(100.,0.,-G)));c.update(t+20_000_000)
    assert c.feedback[0]==pytest.approx(expected)
    with pytest.raises(ValueError): c.sensor(sensor(t))
    with pytest.raises(ValueError): c.sensor(sensor(t+30_000_000,clipping=1))
    with pytest.raises(ValueError): c.sensor(sensor(t+30_000_000,relative=2147483647))
    with pytest.raises(ValueError): c.attitude(attitude(t+30_000_000,reset=1))
    c.reset(); assert c.feedback is None and not c.references and np.linalg.norm(c.integral)==0


def test_reference_alignment_transaction_and_duplicate_integral():
    c=controller();t=10**9;limits=fixed_limits()
    c.reference(t,(1.,0.,0.));c.reference(t+20_000_000,(8.,0.,0.))
    c.feedback=np.zeros(3);c.feedback_stamp=t
    command=c.propose(t+20_000_000,(8.,0.,0.),0.,limits,True)
    assert c.diagnostic['error']==[1.,0.,0.]
    assert command[0]==pytest.approx(8.15)
    assert not c.diagnostic['limited']  # float32 rounding alone is not saturation
    assert c.consumed is None and not np.any(c.integral)  # failed publication
    c.commit(); assert c.consumed==t
    c.feedback_stamp=t+20_000_000
    c.propose(t+20_000_000,(8.,0.,0.),0.,limits,True)
    assert not np.any(c.integral)
    c.commit(); before=c.integral.copy();assert before[0]==pytest.approx(.08)
    c.propose(t+20_000_000,(8.,0.,0.),0.,limits,True);c.commit()
    assert c.integral==pytest.approx(before)
    c.clear_control();assert not np.any(c.integral) and not c.references


@pytest.mark.parametrize('decoupled',[False,True])
@pytest.mark.parametrize('a',[(100.,0.,0.),(0.,0.,-100.),(0.,0.,100.),(40.,30.,20.),(-20.,8.,-45.)])
def test_envelope(a,decoupled):
    limits=fixed_limits();limits.update(acceleration_decoupled=decoupled,tilt_max_deg=25.,thrust_min=.1,thrust_max=.6)
    command=limit_command(a,.7,limits,30.)
    _,tilt,thrust=acceleration_attitude(command,.7,limits)
    assert np.linalg.norm(command)<=30.+1e-8
    assert tilt<=math.radians(25)+1e-9
    assert .1-1e-9<=thrust<=.6+1e-9


def test_pi_constant_disturbance_and_saturation_exit():
    c=controller();limits=fixed_limits();dt=.02;ref=np.array([3.,0.,0.]);actual=np.zeros(3)
    for i in range(1500):
        t=10**9+i*20_000_000
        c.feedback=actual.copy();c.feedback_stamp=t;c.reference(t,ref)
        sent=np.array(c.propose(t,ref,0.,limits,True));c.commit()
        actual += dt/.15*(sent-np.array([1.,0.,0.])-actual)
    assert actual==pytest.approx(ref,abs=2e-5)
    assert c.integral[0]==pytest.approx(1.,abs=2e-5)
    for i in range(1500,3000):
        t=10**9+i*20_000_000;ref=np.array([100.,0.,0.])
        c.feedback=actual.copy();c.feedback_stamp=t;c.reference(t,ref)
        sent=np.array(c.propose(t,ref,0.,limits,True));c.commit()
        actual += dt/.15*(sent-actual)
        assert np.linalg.norm(c.integral)<=20.+1e-8
    assert c.diagnostic['limited']
    for i in range(3000,5000):
        t=10**9+i*20_000_000;ref=np.zeros(3)
        c.feedback=actual.copy();c.feedback_stamp=t;c.reference(t,ref)
        sent=np.array(c.propose(t,ref,0.,limits,True));c.commit();actual+=dt/.15*(sent-actual)
    assert actual==pytest.approx(ref,abs=1e-5)


def integrated(g,t,engaged=False,specific=(0.,0.,-G)):
    feed(g,t,engaged)
    a=VehicleAttitude();a.timestamp_sample=t//1000;a.q=[1.,0.,0.,0.];g.attitude(a)
    m=SensorCombined();m.timestamp=t//1000;m.accelerometer_m_s2=list(specific);g.sensor(m)
    return g.tick(t)


def test_ready_fault_and_successful_publication():
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits)
    feed(g,10**9);status,hb,sp,_=g.tick(10**9)
    assert not status.ready and hb is None and sp is None
    for t in range(1_020_000_000,2_100_000_000,20_000_000):
        status,hb,sp,_=integrated(g,t)
        assert sp is None and not np.any(g.tracking.integral)
    assert status.ready
    _,hb,sp,_=integrated(g,2_100_000_000,True)
    assert sp is not None and hb.acceleration
    assert g.last_publish_time is None and g.tracking.consumed is None
    g.published(sp);assert g.tracking.consumed==2_100_000_000
    _,_,sp,_=integrated(g,2_120_000_000,True);g.published(sp)
    assert np.linalg.norm(g.tracking.integral)>0
    for t in range(2_140_000_000,2_260_000_000,20_000_000):
        feed(g,t,True);result=g.tick(t)
        if result[2] is not None:g.published(result[2])
    assert result[1] is None and result[2] is None and g.locked
    assert not np.any(g.tracking.integral)
    integrated(g,2_280_000_000,False)
    assert not g.locked


def test_final_constraints_hold_and_reset():
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    limits['enable_fov_constraints']=True
    limits['methods']['pn'].update(closing_speed=.01, startup_speed=.01, forward_accel_min=0.)
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera
    config=fixed_camera().config;config['tilt_deg']=90.
    config['seeker_fov']={'horizontal_fov_deg':1., 'vertical_fov_deg':1.}
    g=make_guidance(limits=limits,camera=CameraModel(config))
    for i in range(55): integrated(g,10**9+i*20_000_000)
    limits['jerk_max']=100000.
    g.limits['jerk_max']=100000.
    g.selector.limits['jerk_max']=100000.
    # Force a large forward feedback error. Final FOV checks must reject
    # even if the original guidance was feasible.
    g.tracking.integral=np.array([20.,0.,0.])
    g.selector.record_execution((.01,0.,0.,0.))
    g.last_acceleration_time=2_080_000_000
    _,hb,sp,_=integrated(g,2_100_000_000,True)
    assert g.state == 'holding' and hb.position and sp is not None
    assert g.constraint_diagnostic['reason'] == 'tracking final FOV validation failed'
    assert g.constraint_diagnostic['fov_applied']
    assert not g.constraint_diagnostic['final_validation']
    assert g.tracking.integral == pytest.approx((0.,0.,0.))
    assert g.tracking.consumed is None
    g.published(sp)
    assert g.tracking.consumed is None


def test_origin_guard(tmp_path):
    path=tmp_path/'model.sdf'
    template='<sdf><model><link name="base_link"><inertial><pose>0 0 .2 0 0 0</pose></inertial><sensor name="imu" type="imu"><pose>0 0 {} 0 0 0</pose></sensor></link></model></sdf>'
    path.write_text(template.format('.2')); assert verify_sensor_origin(path)['position_flu_m']==[0.,0.,.2]
    path.write_text(template.format('0'))
    with pytest.raises(ValueError,match='lever-arm'):verify_sensor_origin(path)


@pytest.mark.parametrize('fault',['clipping','attitude_reset','local_reset','rewind','disarm'])
def test_integrated_resets(fault):
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits)
    for i in range(4):
        t=10**9+i*20_000_000
        _,_,sp,_=integrated(g,t,True)
        g.published(sp)
    assert np.linalg.norm(g.tracking.integral)>0
    t+=20_000_000
    if fault=='clipping':
        m=SensorCombined();m.timestamp=t//1000;m.accelerometer_clipping=1;g.sensor(m)
    elif fault=='attitude_reset':
        m=VehicleAttitude();m.timestamp_sample=t//1000;m.q=[1.,0.,0.,0.];m.quat_reset_counter=1;g.attitude(m)
    elif fault=='local_reset':
        from px4_msgs.msg import VehicleLocalPosition
        m=VehicleLocalPosition();m.timestamp_sample=t//1000;m.xy_valid=m.z_valid=True;m.xy_reset_counter=1;g.position(m)
    elif fault=='rewind':g.tick(t-100_000_000)
    else:
        feed(g,t,False);g.mode.flag_armed=False;g.tick(t)
    assert not np.any(g.tracking.integral) and g.tracking.pending is None
    if fault!='disarm':assert g.locked


def test_delayed_noisy_step_is_bounded_and_settles():
    c=controller();limits=fixed_limits();rng=np.random.default_rng(42)
    states=[np.zeros(3)];measurements=[];commands=[];dt=.02
    for i in range(1800):
        t=10**9+i*20_000_000
        q=attitude(t);c.attitude(q)
        # deterministic 40 ms delivery lag, 0.05 m/s² white measurement noise
        motion=states[-1]+rng.normal(0.,.05,3)
        measurements.append(sensor(t,(motion[0],motion[1],motion[2]-G)))
        if i>=2:c.sensor(measurements[i-2])
        if c.update(t) is not None:
            sent=np.zeros(3)
        else:
            reference=(0.,0.,0.) if i<100 else (3.,0.,0.)
            c.reference(t,reference)
            sent=np.array(c.propose(t,reference,0.,limits,True));c.commit()
        commands.append(sent)
        states.append(states[-1]+dt/.2*(sent-np.array([.7,0.,0.])-states[-1]))
    assert np.max(np.linalg.norm(commands,axis=1))<8.
    assert np.mean(states[-200:],axis=0)==pytest.approx((3.,0.,0.),abs=.03)
    assert np.std(np.array(states[-200:])[:,0])<.05


def test_failed_tracking_transport_does_not_commit():
    from guidance_node import GuidanceNode
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits)
    _,_,sp,_=integrated(g,10**9,True);g.published(sp)
    _,_,_,_=integrated(g,1_020_000_000,True)
    before=g.tracking.integral.copy();previous=g.selector.previous.copy()
    class Output:
        def __init__(self, fail=False):self.fail=fail
        def publish(self,msg):
            if self.fail:raise RuntimeError('transport failed')
    node=NS(guidance=g,outputs=[Output(),Output(),Output(True),Output()],
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=1_020_000_000)))
    with pytest.raises(RuntimeError,match='transport failed'):GuidanceNode.cycle(node)
    assert g.tracking.integral==pytest.approx(before)
    assert g.selector.previous==pytest.approx(previous)
    assert g.last_publish_time==10**9 and g.command_output is None
    assert g.tracking.pending is None
    assert g.tracking.diagnostic['commit_reason']=='publication failed'


def test_monitor_failure_after_trajectory_preserves_commit():
    from guidance_node import GuidanceNode
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits)
    _,_,sp,_=integrated(g,10**9,True);g.published(sp)
    integrated(g,1_020_000_000,True)
    class Output:
        def __init__(self,fail=False):self.fail=fail
        def publish(self,msg):
            if self.fail:raise RuntimeError('monitor failed')
    node=NS(guidance=g,outputs=[Output(),Output(),Output(),Output(True)],
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=1_020_000_000)))
    with pytest.raises(RuntimeError,match='monitor failed'):GuidanceNode.cycle(node)
    assert g.last_publish_time==1_020_000_000
    assert g.tracking.diagnostic['committed']
    assert g.tracking.diagnostic['commit_reason']=='trajectory published'


def test_fov_constraint_sight_remains_a_ros_monitor_message():
    limits=fixed_limits();limits['enable_fov_constraints']=True
    g=make_guidance(limits=limits)
    result=integrated(g,10**9)
    from geometry_msgs.msg import Vector3Stamped
    assert isinstance(result[3],Vector3Stamped)


def test_preview_bypasses_pi_and_exit_preserves_feedback():
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits)
    for i in range(4):
        t=10**9+i*20_000_000
        _,_,sp,_=integrated(g,t,True);g.published(sp)
    assert np.linalg.norm(g.tracking.integral)>0
    for i in range(4,8):
        t=10**9+i*20_000_000
        _,_,sp,_=integrated(g,t,False,specific=(-100.,20.,-G))
        assert sp is None and g.command_output is not None
        assert g.command_output==g.acceleration_preview
        assert g.constraint_diagnostic['command_source']=='open_loop_preview'
        assert not np.any(g.tracking.integral) and g.tracking.pending is None
        assert g.tracking.feedback_stamp==t and g.feedback_output is not None
        assert g.selector.previous is None and g.last_publish_time is None
    _,_,sp,_=integrated(g,t+20_000_000,True)
    assert g.command_output is None
    assert g.tracking.diagnostic['integration_dt_s']==0
    g.published(sp)
    assert g.constraint_diagnostic['command_source']=='closed_loop_execution'
    assert list(sp.acceleration)==pytest.approx([
        g.command_output.vector.x,g.command_output.vector.y,g.command_output.vector.z])


def test_offboard_unarmed_is_preview():
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    g=make_guidance(limits=limits);t=10**9
    integrated(g,t,False)
    g.mode.flag_control_offboard_enabled=True;g.mode.flag_armed=False
    _,_,sp,_=g.tick(t)
    assert sp is None and g.command_output==g.acceleration_preview
    assert g.constraint_diagnostic['command_source']=='open_loop_preview'


def test_quadratic_drag_growth_before_and_after_capacity():
    from audit_acceleration_drag import simulate
    limits=fixed_limits()
    limits['accel_max']=30.  # Preserve this plant's original final budget.
    rows=simulate(limits, .02, seconds=12.)
    free=[r for r in rows if not r['limit_reasons']]
    saturated=[r for r in rows if 'command_norm' in r['limit_reasons']]
    # Growing disturbance produces appreciable error even before any limit.
    assert len(free)>50 and free[-1]['actual_ned'][0]<10.
    assert free[-1]['integral'][0]>free[10]['integral'][0]
    assert saturated and saturated[-1]['command_ned'][0]==pytest.approx(30.)
    assert saturated[-1]['actual_ned'][0]<.01
    assert saturated[-1]['velocity_ned'][0]==pytest.approx(math.sqrt(30/.02),abs=.01)
    assert all(np.linalg.norm(r['integral'])<=20.+1e-8 for r in rows)
    achievable=[r for r in free if r['required_feasible']]
    assert achievable[-1]['actual_ned'][0]<18.
    assert next(r['simulation_s'] for r in rows if not r['required_feasible']) < saturated[0]['simulation_s']


@pytest.mark.parametrize('reference,updates,expected', [
    ((100.,0.,0.),{},'command_norm'),
    ((20.,0.,0.),{'tilt_max_deg':25.},'tilt'),
    ((0.,0.,-20.),{'thrust_max':.2},'thrust_max'),
    ((0.,0.,9.),{'thrust_min':.1},'thrust_min')])
def test_limit_reasons(reference,updates,expected):
    c=controller();limits=fixed_limits();limits.update(updates)
    c.feedback=np.array(reference);c.feedback_stamp=10**9;c.reference(10**9,reference)
    c.propose(10**9,reference,0.,limits,True)
    assert expected in c.diagnostic['limit_reasons']


def test_integral_and_correction_limits_reported_separately():
    c=controller();limits=fixed_limits();c.integral=np.array([20.,0.,0.]);c.consumed=10**9
    c.feedback=np.array([-100.,0.,0.]);c.feedback_stamp=1_020_000_000
    c.reference(c.feedback_stamp,(0.,0.,0.))
    c.propose(c.feedback_stamp,(0.,0.,0.),0.,limits,True)
    assert {'integral_norm','correction_norm'} <= set(c.diagnostic['limit_reasons'])


def test_analysis_uses_filtered_reference_and_feedback_sample_time(tmp_path):
    import json
    from analyze_acceleration_tracking import analyze
    rows=[];truth=[]
    for i in range(3):
        t=10**9+i*20_000_000
        truth.append(dict(stamp_ns=t,acceleration=[float(i),0.,0.],
            relative_position=[10.-i,0.,0.],relative_velocity=[-1.,0.,0.],run_id='test',epoch=0))
        if i:
            rows.append(dict(control_stamp_ns=t,method='pn_truth',nominal=[100.,0.,0.],
                guidance_reference=[float(i),0.,0.,0.],executed=dict(interface='tracking',acceleration=[float(i),0.,0.]),
                acceleration_tracking=dict(feedback_stamp_ns=t-20_000_000,feedback_ned=[float(i-1),0.,0.]),
                actual_loss=False,desired_tilt_rad=None,desired_thrust=None))
    for name,data in [('constraints',rows),('truth',truth)]:
        (tmp_path/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in data))
    report=analyze(tmp_path)
    assert report['rmse_ned']==[0.,0.,0.]
    assert report['feedback_truth_at_sample']['rmse_ned']==[0.,0.,0.]


def test_validate_config_accepts_zero_ki():
    config = copy.deepcopy(fixed_limits()['acceleration_tracking'])
    config['enabled'] = True
    config['ki'] = 0.
    AccelerationTracking(config)
    config['kp'] = 0.
    with pytest.raises(ValueError):
        AccelerationTracking(config)


def test_zero_ki_is_pure_p_under_saturation():
    config = copy.deepcopy(fixed_limits()['acceleration_tracking'])
    config['enabled'] = True
    config['ki'] = 0.
    c = AccelerationTracking(config)
    t0 = 10**9
    c.attitude(attitude(t0, (1., 0., 0., 0.)))
    c.sensor(sensor(t0, specific=(0., 0., -G)))
    assert c.update(t0) is None
    for i in range(5):
        t = t0+i*20_000_000
        if i:
            c.attitude(attitude(t))
            c.sensor(sensor(t))
            assert c.update(t) is None
        c.reference(t, (100., 0., 0.))
        c.propose(t, (100., 0., 0.), 0., fixed_limits(), True)
        c.commit((30., 0., 0.))
    assert np.all(c.integral == 0)
    assert c.diagnostic['proposed_integral'] == [0., 0., 0.]
    assert c.diagnostic['limited']


def test_simulate_accepts_initial_velocity_and_schedule():
    from audit_acceleration_drag import simulate
    limits = fixed_limits()
    base = simulate(limits, .02, seconds=1.)
    assert base[0]['velocity_ned'] == [0., 0., 0.]
    moved = simulate(limits, .02, seconds=1., initial_velocity=(10., 0., 0.))
    assert moved[0]['velocity_ned'] == pytest.approx([10., 0., 0.])
    assert moved[0]['initial_velocity_ned'] == pytest.approx([10., 0., 0.])
    schedule = [(0., (0., 0., 0.)), (1., (5., 0., 0.))]
    stepped = simulate(limits, .02, seconds=2., reference=(0., 0., 0.),
                       schedule=schedule, mode='off')
    assert stepped[0]['command_ned'] == pytest.approx([0., 0., 0.])
    assert stepped[-1]['command_ned'] == pytest.approx([5., 0., 0.])


def test_profile_summary_step_metrics():
    from audit_acceleration_drag import simulate, summarize_profile
    limits = fixed_limits()
    schedule = [(0., (0., 0., 0.)), (1., (5., 0., 0.))]
    rows = simulate(limits, 0., seconds=3., reference=(0., 0., 0.),
                    schedule=schedule, mode='off')
    report = summarize_profile(rows, dict(kind='step', at=1.))
    assert report['kind'] == 'step'
    assert report['rise_time_s'] == pytest.approx(0., abs=.03)
    assert report['overshoot_fraction'] == pytest.approx(0., abs=1e-9)
    assert report['settling_time_s'] == pytest.approx(0., abs=.03)
    assert report['saturation_fraction'] == 0.
    assert report['steady_error_norm'] == pytest.approx(0., abs=1e-9)


def test_profile_summary_ramp_and_saturation_recovery():
    from audit_acceleration_drag import simulate, summarize_profile
    limits = fixed_limits()
    def schedule(t):
        return (0., 0., 0.) if t < 1. else (min(30., (t-1.)*10.), 0., 0.)
    rows = simulate(limits, .02, seconds=5., reference=(0., 0., 0.),
                    schedule=schedule, mode='pi')
    report = summarize_profile(rows, dict(kind='ramp', start=1., seconds=3., rate=10.))
    assert report['kind'] == 'ramp'
    assert math.isfinite(report['ramp_rmse_norm'])
    assert 0. <= report['saturation_fraction'] <= 1.
    assert report['tracking_lag_s'] is not None and math.isfinite(report['tracking_lag_s'])


def test_analysis_reports_takeover_and_miss_fields(tmp_path):
    import json
    from analyze_acceleration_tracking import analyze
    rows=[]; truth=[]
    for i in range(3):
        t=10**9+i*20_000_000
        truth.append(dict(stamp_ns=t, acceleration=[0.,0.,0.],
            relative_position=[10.-i,0.,0.], relative_velocity=[-1.,0.,0.],
            run_id='test', epoch=0))
        if i:
            rows.append(dict(control_stamp_ns=t, method='pn_truth',
                guidance_reference=[0.,0.,0.,0.], nominal=[0.,0.,0.],
                executed=dict(interface='tracking', acceleration=[0.,0.,0.]),
                acceleration_tracking=dict(feedback_stamp_ns=t-20_000_000, feedback_ned=[0.,0.,0.]),
                actual_loss=False, desired_tilt_rad=None, desired_thrust=None))
    for name,data in [('constraints',rows),('truth',truth)]:
        (tmp_path/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in data))
    report=analyze(tmp_path)
    assert report['takeover_ns']==10**9+20_000_000
    assert report['truth_pair_fraction']==1.0
    assert report['first_approach_seconds'] is None
    assert report['miss_sampled_m'] is not None
    assert report['miss_interpolated_m'] is None
    assert report['miss_estimator']=='sampled'
    assert report['tracking_states'] is None


def test_analysis_reports_crossing_seconds_and_interpolated_miss(tmp_path):
    import json
    from analyze_acceleration_tracking import analyze
    truth=[
        dict(stamp_ns=10**9, acceleration=[0.,0.,0.], relative_position=[10.,0.,0.],
             relative_velocity=[-1.,0.,0.], run_id='test', epoch=0),
        dict(stamp_ns=10**9+20_000_000, acceleration=[0.,0.,0.], relative_position=[5.,0.,0.],
             relative_velocity=[-1.,0.,0.], run_id='test', epoch=0),
        dict(stamp_ns=10**9+40_000_000, acceleration=[0.,0.,0.], relative_position=[1.,0.,0.],
             relative_velocity=[1.,0.,0.], run_id='test', epoch=0),
    ]
    rows=[]
    for t in (truth[1]['stamp_ns'], truth[2]['stamp_ns']):
        rows.append(dict(control_stamp_ns=t, method='pn_truth',
            guidance_reference=[0.,0.,0.,0.], nominal=[0.,0.,0.],
            executed=dict(interface='tracking', acceleration=[0.,0.,0.]),
            acceleration_tracking=dict(feedback_stamp_ns=t-20_000_000, feedback_ned=[0.,0.,0.]),
            actual_loss=False, desired_tilt_rad=None, desired_thrust=None))
    for name,data in [('constraints',rows),('truth',truth)]:
        (tmp_path/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in data))
    report=analyze(tmp_path)
    assert report['takeover_ns']==truth[1]['stamp_ns']
    assert report['first_approach_seconds']==pytest.approx(0.02)
    assert report['miss_interpolated_m']==pytest.approx(1.)
    assert report['miss_sampled_m']==pytest.approx(1.)
    assert report['miss_estimator']=='linear_relative_position_chord'


def test_pi_command_has_final_fov_verification():
    limits=fixed_limits();limits['acceleration_tracking']['enabled']=True
    limits['enable_fov_constraints']=True
    g=make_guidance(limits=limits)
    from test_pn_guidance import feed as truth_feed
    previous=None
    for i in range(12):
        t=10**9+i*20_000_000
        truth_feed(g,t,True,r=(0.,0.,-50.))
        g.tracking.feedback=np.zeros(3);g.tracking.feedback_stamp=t
        g.tracking.update=lambda now: None
        status,hb,sp,_=g.tick(t)
        assert g.state=='tracking' and hb.acceleration
        assert sp is not None
        if previous is not None:
            assert all(v>=-1e-7 for v in g.constraint_diagnostic['residuals'].values())
        g.published(sp)
        previous=np.asarray(sp.acceleration).copy()


@pytest.mark.parametrize('method', ['pn_truth', 'pursuit_truth', 'parallel_truth'])
@pytest.mark.parametrize('decoupled', [False, True])
@pytest.mark.parametrize('align', [False, True])
@pytest.mark.parametrize('tracking', [False, True])
def test_independent_switches_through_truth_fov_loss(method, decoupled, align, tracking):
    from algorithm_inputs import fixed_camera
    from camera_up import CameraModel
    limits = fixed_limits()
    limits.update(enable_fov_constraints=True, acceleration_decoupled=decoupled,
                  align_yaw_to_target=align)
    limits['acceleration_tracking']['enabled'] = tracking
    limits['methods']['pursuit'].update(speed=.1, velocity_gain=1.)
    limits['methods']['parallel_truth'].update(closing_speed=.1, velocity_gain=1.)
    limits['methods']['pn'].update(closing_speed=.1, startup_speed=.1, forward_accel_min=0.)
    config = fixed_camera().config
    config['tilt_deg'] = 90.
    g = make_guidance(method=method, limits=limits, camera=CameraModel(config))
    for i, relative in enumerate([(10.,0.,0.), (-10.,0.,0.), (10.,0.,0.)]):
        t = 10**9+i*20_000_000
        feed(g, t, True, r=relative)
        a = VehicleAttitude(); a.timestamp_sample=t//1000; a.q=[1.,0.,0.,0.]; g.attitude(a)
        m = SensorCombined(); m.timestamp=t//1000; m.accelerometer_m_s2=[0.,0.,-G]; g.sensor(m)
        status, hb, sp, _ = g.tick(t)
        assert status.state in ('tracking', 'holding') and sp is not None
        assert g.constraint_diagnostic['actual_visible'] == (i != 1)
        assert g.constraint_diagnostic['fov_applied']
        if status.state == 'tracking':
            assert all(v >= -1e-7 for v in g.constraint_diagnostic['residuals'].values())
        else:
            assert not g.constraint_diagnostic['final_validation'] and hb.position
        assert g.selector.limits['acceleration_decoupled'] == decoupled
        if not align: assert sp.yaw == pytest.approx(g.fixed_heading)
        assert 'jerk' not in g.constraint_diagnostic['residuals']
        if tracking:
            before = g.tracking.integral.copy()
            assert g.tracking.consumed != t
            g.published(sp)
            after = g.tracking.integral.copy()
            g.published(sp)
            assert g.tracking.integral == pytest.approx(after)
        else:
            assert g.tracking.pending is None
            g.published(sp)


@pytest.mark.parametrize('pi', [False, True])
@pytest.mark.parametrize('fov', [False, True])
def test_shared_budget_on_wire_for_all_switches(pi, fov):
    limits=fixed_limits();limits['accel_max']=3.
    limits['acceleration_tracking']['enabled']=pi
    limits['enable_fov_constraints']=fov
    from test_static_constraints import wide_camera
    g=make_guidance(limits=limits, camera=wide_camera())
    for i in range(4):
        t=10**9+i*20_000_000
        _, hb, sp, _=integrated(g,t,True)
        assert sp is not None and hb.acceleration
        assert math.hypot(*sp.acceleration) <= 3.+1e-7
        if fov:
            assert g.constraint_diagnostic['final_validation'] is True
        g.published(sp)


@pytest.mark.parametrize('fov', [False, True])
def test_infeasible_boundary_projects_without_holding(fov, monkeypatch):
    import guidance_node
    from test_static_constraints import wide_camera
    limits=fixed_limits();limits['accel_max']=100.000004
    limits['enable_fov_constraints']=fov
    limits['acceleration_tracking']['enabled']=False
    from camera_up import CameraModel
    config=wide_camera().config;config['tilt_deg']=90.
    g=make_guidance(limits=limits,camera=CameraModel(config))
    original=guidance_node.pn_acceleration
    def boundary(*args):
        _, raw, diagnostic=original(*args)
        return (0.,0.,-limits['accel_max']),raw,diagnostic
    monkeypatch.setattr(guidance_node,'pn_acceleration',boundary)
    if fov:
        assert g.selector.verify((0.,0.,-limits['accel_max'],0.),(10.,0.,0.))[0]
    _,hb,sp,_=integrated(g,10**9,True)
    assert g.state=='tracking' and hb.acceleration
    # (0,0,-accel_max) is a ~100 m/s² climb: thrust ≈ 1.87 > thrust_max.
    # The execution gate must project it instead of publishing the raw value.
    diagnostic=g.constraint_diagnostic['execution']
    assert diagnostic['input_feasible'] is False
    assert diagnostic['output_feasible'] is True
    assert diagnostic['projected'] is True
    assert 'thrust_max' in diagnostic['limit_reasons']
    assert math.hypot(*sp.acceleration) <= limits['accel_max']+1e-6
    assert all(math.isfinite(x) for x in sp.acceleration)


def test_public_budget_preserves_legacy_pi_when_caps_equal():
    # Frozen legacy case: both old nominal and final caps were 30 m/s².
    c=controller();limits=fixed_limits();limits['accel_max']=30.
    c.integral=np.array([1.,0.,0.]);c.consumed=10**9
    c.feedback_stamp=1_020_000_000;c.feedback=np.array([-100.,0.,0.])
    c.reference(c.feedback_stamp,(20.,0.,0.))
    command=c.propose(c.feedback_stamp,(20.,0.,0.),0.,limits,True)
    assert command==pytest.approx((30.,0.,0.))
    c.commit(command)
    # Trial I=2.2, unclamped PI=20.2, antiwindup=(30-40.2)*.02.
    assert c.integral==pytest.approx((1.996,0.,0.))
