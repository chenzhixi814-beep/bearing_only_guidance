"""Independent pinhole boundaries, PX4 mapping, solver/fallback and transport gates."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from camera_up import CameraModel, load_camera_config, image_valid, info_valid
from algorithm_inputs import fixed_camera as configured_camera
from guidance_math import los_ned, camera_axes, rotate
from static_constraints import (StaticSelector, acceleration_attitude,
                                attitude_quaternion, nominal)
from algorithm_inputs import fixed_limits as load_limits
from pn_math import geometry
from sim_seeker import observation
from algorithm_inputs import make_guidance as Guidance
from test_pn_guidance import feed, tick
from test_camera_up import with_fov




def wide_camera():
    """Explicit broad-FOV fixture for legacy guidance scenarios."""
    return CameraModel(with_fov(configured_camera().config, tilt_deg=45., width=640, height=480,
                            horizontal_fov_deg=90., vertical_fov_deg=math.degrees(2*math.atan(.75))))


@pytest.mark.parametrize('tilt', [-30, 0, 45, 90])
@pytest.mark.parametrize('width,height,fov', [(640,480,math.pi/2), (1280,720,1.2), (320,640,2.)])
def test_camera_parameter_chain(tilt, width, height, fov):
    config = wide_camera().config
    config = with_fov(config, tilt_deg=tilt, width=width, height=height, horizontal_fov_deg=math.degrees(fov), vertical_fov_deg=math.degrees(.8))
    camera = CameraModel(config)
    axes = np.array(camera_axes(camera.tilt))
    assert camera.vertical_fov == pytest.approx(.8)
    def point(x, y):
        c = (1, (height/2-y)/camera.fy, (x-width/2)/camera.fx)
        return axes.T @ c
    for x,y in [(width/2,height/2), (camera.mx,camera.my), (.01,height/2), (width+.01,height/2)]:
        r = point(x,y)
        result = camera.project(r, (1,0,0,0))
        assert result['pixel'] == pytest.approx((x,y), abs=1e-10)
        assert result['visible'] == (x < width)
        beta,alpha = __import__('guidance_math').bearing(r,(1,0,0,0),camera.tilt)
        assert los_ned(alpha,beta,(1,0,0,0),camera.tilt) == pytest.approx(r/np.linalg.norm(r))
    assert not camera.project(-axes[0],(1,0,0,0))['visible']
    assert not camera.project(point(.01,height/2),(1,0,0,0))['margin_ok']
    f,fy,cx,cy = camera.fx,camera.fy,width/2,height/2
    info = SimpleNamespace(width=width,height=height,header=SimpleNamespace(frame_id=config['frame_id']),
                           distortion_model='plumb_bob',d=[0.]*5,k=[f,0,cx,0,fy,cy,0,0,1],
                           r=[1,0,0,0,1,0,0,0,1],p=[f,0,cx,0,0,fy,cy,0,0,0,1,0])
    assert info_valid(info,camera)
    info.k[4] += 1
    assert not info_valid(info,camera)
    image = SimpleNamespace(width=width,height=height,encoding='rgb8',step=width*3,
                            data=bytes(width*height*3),header=info.header)
    assert image_valid(image,camera)


@pytest.mark.parametrize('key,value', [('width',0),('height',True),('horizontal_fov_deg',180),
    ('horizontal_fov_deg',math.nan),('margin_x',.5),('margin_y',-.1),('height_m',.1),
    ('height_m',True),('rate',0),('rate',math.inf),('near',math.nan),('far',.01),
    ('frame_id',''),('gz_image_topic',None),('gz_info_topic',' ')])
def test_reject_camera_config(key,value):
    config=wide_camera().config
    if key in ('horizontal_fov_deg', 'vertical_fov_deg'):
        config['seeker_fov'] = dict(config['seeker_fov'], **{key: value})
    else:
        config[key]=value
    with pytest.raises(ValueError): CameraModel(config)


def test_mapping_matches_px4_unsaturated_analytic():
    limits=load_limits()
    for decoupled in (False,True):
        limits['acceleration_decoupled']=decoupled
        for accel in [(0,0,0),(2,-1,-3),(-3,1,2)]:
            matrix,tilt,thrust=acceleration_attitude(accel,.7,limits)
            z=np.array([-accel[0],-accel[1],9.80665 if decoupled else 9.80665-accel[2]])
            z/=np.linalg.norm(z)
            assert matrix[:,2] == pytest.approx(z)
            assert matrix.T@matrix == pytest.approx(np.eye(3))
            assert np.linalg.det(matrix)==pytest.approx(1)
            q=attitude_quaternion(matrix)
            assert rotate(q,(0,0,1))==pytest.approx(z)
            assert thrust*z[2]==pytest.approx((1-accel[2]/9.80665)*limits['hover_thrust'])


def test_nominal_formulas_and_vertical():
    geo=geometry((0,0,-20),(0,0,0))
    own=np.array([1,2,3]); target=np.array([2,1,0]); params=dict(gain=3, closing_speed=2, closing_speed_gain=1, forward_accel_min=0, startup_speed=2)
    assert nominal('pursuit',geo,own,target,10,2,100,params)==pytest.approx((-2,-4,-26))
    assert nominal('parallel_truth',geo,own,target,10,2,100,params)==pytest.approx((2,-2,-26))
    assert nominal('pn',geo,own,target,10,2,100,params)==pytest.approx((0,0,-2))


def test_feasible_passthrough_and_filter_without_centering():
    camera=wide_camera(); selector=StaticSelector(camera,load_limits(),'static_filter')
    sight=np.array([1.,0.,-1.]); sight/=np.linalg.norm(sight)
    result=selector.select((0,0,0,0),sight,(0,0,0))
    assert result.feasible and not result.corrected and result.command==(0,0,0,0)
    # A target near the upper vertical margin requires negative pitch/up tilt.
    sight=np.array([.1,0,-1.]); sight/=np.linalg.norm(sight)
    selector.reset()
    result=selector.select((0,0,0,0),sight,(0,0,0))
    assert result.feasible and result.corrected, result
    assert selector.verify(result.command,sight,(0,0,0),.02)[0]
    projection=camera.project(sight,attitude_quaternion(acceleration_attitude(result.command[:3],result.command[3],selector.limits)[0]))
    assert min(projection['margin_px'])>=-1e-4
    assert abs(projection['pixel'][1]-camera.height/2)>10  # no forced centering


def test_filter_can_correct_acceleration_without_changing_fixed_heading():
    selector = StaticSelector(wide_camera(), load_limits(), 'static_filter')
    sight = np.array([.1, 0., -1.]); sight /= np.linalg.norm(sight)
    result = selector.select((0., 0., 0., .4), sight, (0., 0., 0.))
    assert result.feasible and result.corrected, result
    assert result.command[3] == pytest.approx(.4)
    assert selector.verify(result.command, sight, (0., 0., 0.), .02)[0]


def test_speed_ignored_and_solver_failure_has_no_history_fallback(monkeypatch):
    import static_constraints as module
    sight=np.array([1.,0.,-1.]); sight/=np.linalg.norm(sight)
    selector=StaticSelector(wide_camera(),load_limits(),'static_filter')
    assert selector.select((0,0,0,0),sight,(310,0,0)).feasible
    selector.record_execution((0,0,0,0))
    def fail(*args,**kwargs): raise RuntimeError('solver failed')
    monkeypatch.setattr(module,'minimize',fail)
    result=selector.select((0,0,0,0),-sight,(0,0,0))
    assert result.command is None and 'no feasible candidate' in result.reason


def test_late_or_false_solver_success_rejected(monkeypatch):
    import static_constraints as module
    selector=StaticSelector(wide_camera(),load_limits(),'static_filter')
    sight=np.array([.1,0,-1.]); sight/=np.linalg.norm(sight)
    monkeypatch.setattr(module,'minimize',lambda *a,**kw: SimpleNamespace(success=True,x=np.array([0,0,0,0])))
    assert selector.select((0,0,0,0),sight,(0,0,0)).command is None
    import time
    def late(*args,**kwargs):
        time.sleep(.025)
        return SimpleNamespace(success=True,x=np.array([-3.,0,0,0]))
    monkeypatch.setattr(module,'minimize',late)
    assert selector.select((0,0,0,0),sight,(0,0,0)).command is None


@pytest.mark.parametrize('mode',['off','static_filter'])
@pytest.mark.parametrize('method',['pursuit_truth','pn_truth','parallel_truth'])
def test_unarmed_preview_and_acceleration_only_gate(method,mode):
    limits=load_limits(); limits['enable_fov_constraints']=mode=='static_filter'
    g=Guidance(camera=wide_camera(), method=method,limits=limits)
    for t in range(10**9,2_040_000_000,20_000_000):
        feed(g,t,r=(10.,0.,-10.))
        status,hb,sp,sight=tick(g, t)
        assert hb and hb.acceleration and not hb.velocity and sp is None
        assert g.acceleration_preview is not None
    assert status.ready
    feed(g,2_040_000_000,True,r=(10.,0.,-10.))
    status,hb,sp,_=tick(g, 2_040_000_000)
    assert status.setpoint_published and all(math.isnan(x) for x in sp.velocity)
    assert g.constraint_diagnostic['source']=='synchronous_gazebo_truth'
    if mode=='static_filter':
        feed(g,2_060_000_000,True,r=(-10.,0.,10.))
        status,hb,sp,_=tick(g, 2_060_000_000)
        assert hb.position and sp is not None and not g.locked
        assert status.state=='holding' and g.constraint_diagnostic['fov_applied']


def test_seeker_reports_margin_and_backside():
    camera=wide_camera()
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    s=TruthSnapshot(); s.custom_drone_valid=s.target_point_valid=True; s.custom_drone.pose.orientation.w=1.
    axes=np.array(camera_axes(camera.tilt))
    for c,valid,reason in [((1,0,0),True,'VALID'), ((1,0,.95),True,'MARGIN_VIOLATION'),
                           ((1,0,1.1),False,'OUTSIDE_IMAGE'), ((-1,0,0),False,'BEHIND_CAMERA')]:
        for axis,value in zip('xyz',axes.T@c): setattr(s.target_point.pose.position,axis,float(value))
        msg=observation(s,camera=camera)
        assert msg.valid==valid and msg.reason==reason


def test_exact_image_boundaries_and_margins():
    config=wide_camera().config;config['tilt_deg']=0
    camera=CameraModel(config)
    def project(x,y):
        return camera.project(((y-camera.height/2)/camera.fy,
                               (x-camera.width/2)/camera.fx,-1),(1,0,0,0))
    assert project(0,0)['visible']
    assert not project(camera.width,0)['visible']
    assert not project(0,camera.height)['visible']
    assert project(camera.mx,camera.my)['margin_ok']
    assert not project(camera.mx-.01,camera.my)['margin_ok']


def test_only_fov_residuals_and_history_independence():
    selector=StaticSelector(wide_camera(),load_limits(),'static_filter')
    sight=np.array([1.,0,-1]);sight/=np.linalg.norm(sight)
    baseline=selector.select((1,0,0,.1),sight,(300,0,0))
    selector.previous=np.array([100.,-100,50,3.])
    for key in ('speed_max','tilt_max_deg','thrust_max','jerk_max','yaw_rate_max'):
        selector.limits[key]=1e-9
    result=selector.select((1,0,0,.1),sight,(-300,0,0))
    assert result.command == baseline.command
    assert set(result.checks)=={'accel_budget','depth','left','right','top','bottom'}


def test_truth_state_future_deferral_is_synchronous_and_unarmed_offboard():
    from px4_msgs.msg import VehicleControlMode
    g=Guidance(camera=wide_camera(), method='parallel_truth')
    for t in range(10**9,2_040_000_000,20_000_000):
        feed(g,t,r=(10.,0.,-10.))
        tick(g, t)
    # Future snapshot has different velocity and direction: it must be deferred together.
    feed(g,2_060_000_000,r=(0.,10.,-10.),v=(10.,0.,0.))
    result=tick(g, 2_040_000_000)
    assert result[3].vector.x>0 and abs(result[3].vector.y)<1e-9
    assert g.constraint_diagnostic['speed_m_s']==0
    mode=VehicleControlMode();mode.timestamp=2_060_000
    mode.flag_armed=False;mode.flag_control_offboard_enabled=True;g.control_mode(mode)
    status,hb,sp,_=tick(g, 2_060_000_000)
    assert hb.acceleration and sp is None and not status.offboard_active
    assert g.constraint_diagnostic['speed_m_s']==10


@pytest.mark.parametrize('mode',['off','static_filter'])
def test_nonfinite_command_never_transmitted(mode):
    selector=StaticSelector(wide_camera(),load_limits(),mode)
    assert selector.select((math.nan,0,0,0),(1,0,0),(0,0,0)).command is None
    assert selector.select((0,0,0,0),(1,0,0),(math.inf,0,0)).command is None


@pytest.mark.parametrize('method', ['pn_truth', 'pursuit_truth', 'parallel_truth'])
def test_tracking_hold_resume_fixed_px4_position(method):
    from px4_msgs.msg import VehicleLocalPosition
    limits=load_limits(); limits['enable_fov_constraints']=True
    g = Guidance(camera=wide_camera(), method=method, limits=limits)
    t = 10**9
    def cycle(r=(10.,0.,-10.), offboard=True, position=(12.,34.,-5.), attitude=None):
        nonlocal t
        t += 20_000_000
        truth = feed(g, t, offboard, r=r, v=(2.,0.,0.))
        if attitude:
            truth.custom_drone.pose.orientation.w, truth.custom_drone.pose.orientation.x, truth.custom_drone.pose.orientation.y, truth.custom_drone.pose.orientation.z = attitude
            g.truth(truth)
        local = VehicleLocalPosition(); local.timestamp_sample=t//1000
        local.xy_valid=local.z_valid=True
        local.x, local.y, local.z = position; local.heading=.4
        g.position(local)
        return tick(g, t)
    # Manual computation leaves execution history empty, even with infeasible previews.
    cycle(offboard=False)
    assert g.selector.previous is None and g.constraint_diagnostic['state']=='preview'
    # Armed+Offboard directly executes while moving/tilted, even before heartbeat ready.
    angle = .15
    status, hb, sp, _ = cycle(attitude=(math.cos(angle/2),math.sin(angle/2),0.,0.))
    assert not status.ready and status.state=='tracking' and hb.acceleration
    assert sp and math.hypot(*sp.acceleration)>0
    assert g.selector.previous is not None
    assert g.constraint_diagnostic['executed']['acceleration']==list(sp.acceleration)
    for r in [(-10.,0.,10.), (-10.,0.,10.), (10.,0.,-10.)]:
        status, hb, sp, _ = cycle(r=r)
        assert status.state == ('tracking' if r[0]>0 else 'holding')
        assert not g.locked
        assert 'jerk' not in g.constraint_diagnostic['residuals']
        assert g.constraint_diagnostic['fov_applied']
    cycle(offboard=False)
    assert g.selector.previous is None and g.hold is None


def test_waiting_first_visibility_and_failed_filter_retry(monkeypatch):
    from static_constraints import Selection
    limits=load_limits(); limits['enable_fov_constraints']=True
    g=Guidance(camera=wide_camera(), method='pn_truth', limits=limits)
    feed(g,10**9,True,r=(-10.,0.,10.))
    status,hb,sp,_=tick(g, 10**9)
    assert hb.position and sp and status.state=='holding'
    assert g.constraint_diagnostic['fov_applied']
    original=g.selector.select
    monkeypatch.setattr(g.selector,'select', lambda *args, **kwargs: Selection(None,'solver deadline',False,False,19.,{}))
    feed(g,1_020_000_000,True,r=(10.,0.,-10.))
    status,hb,sp,_=tick(g, 1_020_000_000)
    assert hb.position and sp and not g.locked and 'no candidate' in status.reason
    assert g.constraint_diagnostic['solver_failure'] and not g.constraint_diagnostic['actual_loss']
    monkeypatch.setattr(g.selector,'select',original)
    feed(g,1_040_000_000,True,r=(10.,0.,-10.))
    assert tick(g, 1_040_000_000)[0].state=='tracking'


def test_execution_intervals_repeat_and_gap():
    limits=load_limits(); limits['enable_fov_constraints']=True
    g=Guidance(camera=wide_camera(), method='pn_truth',limits=limits)
    feed(g,10**9,True,r=(10.,0.,-10.));tick(g, 10**9)
    previous=g.selector.previous.copy()
    assert tick(g, 10**9)[2] is None
    assert g.last_acceleration_time==10**9 and np.array_equal(g.selector.previous,previous)
    feed(g,1_060_000_000,True,r=(10.,0.,-10.));tick(g, 1_060_000_000)
    assert g.constraint_diagnostic['command_dt_s']==pytest.approx(.06)
    feed(g,1_161_000_000,True,r=(10.,0.,-10.))
    status,hb,sp,_=tick(g, 1_161_000_000)
    assert status.state=='fault' and hb is sp is None and g.locked
    assert g.constraint_diagnostic['nominal']  # computation survives execution fault
    assert not status.heartbeat_published


@pytest.mark.parametrize('fault', ['truth_age', 'position_age', 'position_invalid', 'heading_nan'])
def test_hold_input_faults(fault):
    limits=load_limits(); limits['enable_fov_constraints']=True
    g=Guidance(camera=wide_camera(), method='pn_truth',limits=limits)
    feed(g,10**9,True,r=(10.,0.,-10.));tick(g, 10**9)
    t=1_020_000_000
    if fault=='truth_age':
        t=1_101_000_000
    else:
        feed(g,t,True,r=(-10.,0.,10.))
        from static_constraints import Selection
        g.selector.select = lambda *a, **k: Selection(None, 'physical infeasible', False, False, 0., {})
        if fault=='position_age': g.local_history.clear()
        elif fault=='position_invalid': g.local_history[-1].xy_valid=False
        else: g.local_history[-1].heading=math.nan
    status,hb,sp,_=tick(g, t)
    assert status.state=='fault' and hb is sp is None and g.locked


def test_next_speed_envelope_and_preview_not_execution():
    limits=load_limits(); limits['speed_max']=30
    selector=StaticSelector(wide_camera(),limits,'off')
    sight=np.array([1.,0,-1.]);sight/=np.linalg.norm(sight)
    checks=selector.constraints((0,1,0,0),sight,(30,0,0),.1)
    assert set(checks)=={'accel_budget','depth','left','right','top','bottom'}
    selector.select((0,0,0,0),sight,(0,0,0))
    assert selector.previous is None


def test_diagnostic_serialization_failure_does_not_stop_control():
    from guidance_node import GuidanceNode
    class Output:
        def __init__(self): self.messages=[]
        def publish(self,msg): self.messages.append(msg)
    g=Guidance(camera=wide_camera(), method='pn_truth')
    feed(g,10**9,True,r=(10.,0.,-10.))
    tick=g.tick
    def corrupt(now):
        result=tick(now)
        g.constraint_diagnostic['bad']=math.nan
        return result
    g.tick=corrupt
    outputs=[Output() for _ in range(4)]
    warnings=[]
    node=SimpleNamespace(guidance=g,outputs=outputs,last_reason=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9)),
        get_logger=lambda: SimpleNamespace(warning=warnings.append,info=lambda _:None),
        preview_attitudes=[], feedback_publisher=Output(), command_publisher=Output(), command_body_publisher=Output(),
        constraint_output=Output(),rate_output=Output(),acceleration_output=Output(),acceleration_body_output=Output())
    GuidanceNode.cycle(node)
    assert outputs[1].messages and outputs[2].messages and warnings
    assert not node.constraint_output.messages


def test_visible_image_edge_does_not_require_margin_or_hover():
    camera=wide_camera()
    # Target center is inside image but outside the desired-pose 5% margin.
    r=np.asarray(camera_axes(camera.tilt)).T @ (1.,0.,.999)
    g=Guidance(camera=wide_camera(), method='pn_truth')
    feed(g,10**9,True,r=tuple(map(float,r)),v=(8.,2.,0.))
    status,hb,sp,_=tick(g, 10**9)
    assert g.constraint_diagnostic['actual']['visible']
    assert not g.constraint_diagnostic['actual']['margin_ok']
    assert status.state=='tracking' and hb.acceleration and sp is not None
    assert not status.ready


def test_hold_local_age_limit_and_disarm_history():
    limits=load_limits(); limits['enable_fov_constraints']=True
    g=Guidance(camera=wide_camera(), method='pn_truth',limits=limits)
    original = g.selector.select
    from static_constraints import Selection
    g.selector.select = lambda *a, **k: Selection(None, 'physical infeasible', False, False, 0., {})
    feed(g,10**9,True,r=(-10.,0.,10.))
    g.local_history[-1].timestamp_sample-=100_000
    assert tick(g, 10**9)[0].state=='holding'
    feed(g,1_020_000_000,True,r=(-10.,0.,10.))
    g.local_history[-1].timestamp_sample-=100_001
    assert tick(g, 1_020_000_000)[0].state=='fault'
    g.selector.select = original
    feed(g,1_040_000_000,False,r=(10.,0.,-10.));tick(g, 1_040_000_000)
    feed(g,1_060_000_000,True,r=(10.,0.,-10.));tick(g, 1_060_000_000)
    assert g.selector.previous is not None
    feed(g,1_080_000_000,True,r=(10.,0.,-10.));g.mode.flag_armed=False
    assert tick(g, 1_080_000_000)[2] is None
    assert g.selector.previous is None and g.hold is None


def test_truth_freshness_100_ms_enters_bounded_position_hold():
    from px4_msgs.msg import VehicleControlMode
    g=Guidance(camera=wide_camera(), method='pn_truth')
    feed(g,10**9,True,r=(10.,0.,-10.));tick(g, 10**9)
    for t in range(1_020_000_000,1_100_000_001,20_000_000):
        mode=VehicleControlMode();mode.timestamp=t//1000
        mode.flag_armed=mode.flag_control_offboard_enabled=True;g.control_mode(mode)
        assert tick(g, t)[0].state=='tracking'
    g.local_history[-1].timestamp_sample = 1_100_001
    status,hb,sp,_=tick(g, 1_100_001_000)
    assert status.state=='holding' and 'truth' in status.reason
    assert hb.position and sp is not None and not g.locked


@pytest.mark.parametrize('method', ['pn_truth', 'pursuit_truth', 'parallel_truth'])
def test_disabled_constraints_bypass_all_checks_and_preserve_execution(method, monkeypatch):
    import static_constraints as module
    limits=load_limits(); limits['accel_max']=20.
    limits['methods']['pn']=dict(gain=3.,closing_speed=10.,closing_speed_gain=1.,
        forward_accel_min=2.,startup_speed=2.)
    limits['methods']['pursuit'] = dict(truth=True, speed=1., velocity_gain=1.)
    limits['methods']['parallel_truth'] = dict(closing_speed=1., velocity_gain=1.)
    g=Guidance(camera=wide_camera(), method=method,limits=limits)
    def forbidden(*args, **kwargs):
        pytest.fail('disabled constraints invoked selector/optimizer/verification or cleared history')
    for name in ('select', 'verify', 'constraints'):
        monkeypatch.setattr(g.selector, name, forbidden)
    monkeypatch.setattr(module, 'minimize', forbidden)
    axes=np.asarray(camera_axes(g.camera.tilt))
    cases=[(axes.T @ c, speed) for c, speed in (
        ((1.,0.,0.),0.), ((1.,0.,2.),0.), ((-1.,0.,0.),0.),
        ((0.,1.,0.),0.), ((1.,0.,0.),40.))]
    # No readiness delay: first cycle is already armed+Offboard.
    for index,(r,speed) in enumerate(cases):
        t=10**9+index*20_000_000
        truth=feed(g,t,True,r=tuple(map(float,r)),v=(speed,3.,-2.))
        # Exercise the target-velocity term independently of the production formulas.
        target=np.array((2.,1.,-.5))
        for axis,value in zip('xyz',target):
            setattr(truth.target_point.twist.linear,axis,float(value))
        g.truth(truth)
        own=np.array((-speed,-3.,2.));r=np.asarray(r)
        u=r/np.linalg.norm(r);relative=target-own
        if method=='pn_truth':
            du=(relative-u*np.dot(relative,u))/np.linalg.norm(r)
            cfg=g.limits['methods']['pn']
            vc=-np.dot(u,relative)
            lateral=cfg['gain']*max(0.,vc)*du
            reserve=cfg['forward_accel_min'] if np.linalg.norm(own)<cfg['startup_speed'] and vc<cfg['closing_speed'] else 0.
            forward=min(limits['accel_max'],max(reserve,cfg['closing_speed_gain']*max(cfg['closing_speed']-vc,0.)))
            raw=lateral+forward*u
            lateral=lateral*min(1.,math.sqrt(limits['accel_max']**2-reserve**2)/max(np.linalg.norm(lateral),1e-12))
            allocated=lateral+min(forward,math.sqrt(max(0.,limits['accel_max']**2-np.linalg.norm(lateral)**2)))*u
        elif method=='pursuit_truth':
            raw=u-own
        else:
            raw=target+u-own
        maximum=g.limits['accel_max']
        expected=raw*min(1.,maximum/max(np.linalg.norm(raw),1e-12))
        if method=='pn_truth': expected=allocated
        previous=None if g.selector.previous is None else g.selector.previous.copy()
        status,hb,sp,_=tick(g,t)
        assert status.state=='tracking' and hb.acceleration and not hb.position
        assert sp.acceleration==pytest.approx(expected)
        assert math.hypot(*sp.acceleration)<=20+2e-6
        assert g.last_acceleration_time==t and g.last_publish_time==t
        assert g.selector.previous[:3]==pytest.approx(sp.acceleration)
        diag=g.constraint_diagnostic
        assert diag['unsaturated']==pytest.approx(raw)
        assert diag['nominal']==pytest.approx(expected)
        assert diag['executed']['acceleration']==pytest.approx(sp.acceleration)
        assert diag['feasible'] is diag['nominal_feasible'] is diag['selected_feasible'] is None
        assert not diag['constraints_checked'] and not diag['solver_failure']
        assert diag['residuals']=={} and diag['elapsed_ms']==0
        if index==0:
            assert not status.ready and diag['actual']['visible']
            monkeypatch.setattr(g.selector,'reset',forbidden)
        elif index<4:
            assert diag['actual_loss']


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('method', ['pn_truth', 'pursuit_truth', 'parallel_truth'])
@pytest.mark.parametrize('fault', ['invalid_truth', 'stale_truth', 'invalid_local'])
def test_switch_preserves_input_faults_and_manual_lifecycle(enabled, method, fault):
    limits=load_limits();limits['enable_fov_constraints']=enabled
    g=Guidance(camera=wide_camera(), method=method,limits=limits)
    feed(g,10**9,r=(10.,0.,-10.))
    assert tick(g,10**9)[2] is None and g.selector.previous is None
    feed(g,1_020_000_000,True,r=(10.,0.,-10.))
    assert tick(g,1_020_000_000)[2] is not None
    # Manual exit clears the history and permits immediate re-entry.
    feed(g,1_040_000_000,False,r=(10.,0.,-10.))
    assert tick(g,1_040_000_000)[2] is None and g.selector.previous is None
    feed(g,1_060_000_000,True,r=(10.,0.,-10.));tick(g,1_060_000_000)
    feed(g,1_080_000_000,True,r=(10.,0.,-10.));g.mode.flag_armed=False
    assert tick(g,1_080_000_000)[2] is None and g.last_publish_time is None
    feed(g,1_100_000_000,True,r=(10.,0.,-10.));tick(g,1_100_000_000)
    if fault=='stale_truth':
        from px4_msgs.msg import VehicleControlMode
        for t in range(1_120_000_000,1_200_000_001,20_000_000):
            mode=VehicleControlMode();mode.timestamp=t//1000
            mode.flag_armed=mode.flag_control_offboard_enabled=True;g.control_mode(mode)
            assert tick(g,t)[2] is not None
        result=tick(g,1_200_001_000)
    else:
        truth=feed(g,1_120_000_000,True,r=(10.,0.,-10.))
        if fault=='invalid_truth':
            truth.custom_drone_valid=False;g.truth(truth)
        else:
            local=g.local;local.xy_valid=False;g.position(local)
        result=tick(g,1_120_000_000)
    assert result[0].state=='fault' and result[1] is result[2] is None and g.locked


@pytest.mark.parametrize('ratio,elapsed,accepted', [(.9,.017,True),(.9,.019,False),(.5,.011,False)])
def test_solver_budget_uses_nominal_period_not_publish_gap(monkeypatch, ratio, elapsed, accepted):
    import static_constraints as module
    limits = load_limits()
    limits['solver_budget_ratio'] = ratio
    selector = StaticSelector(wide_camera(), limits, 'static_filter')
    monkeypatch.setattr(selector, 'verify', lambda *args, **kwargs: (True, {}))
    times = iter([0.])
    monkeypatch.setattr(module.time, 'perf_counter', lambda: next(times, elapsed))
    # A delayed publication must not enlarge the nominal 20 ms budget.
    result = selector.select((0.,0.,0.,0.), (0.,0.,-1.), (0.,0.,0.), dt=1.)
    assert result.feasible is accepted
    if not accepted:
        assert result.reason == 'solver deadline'


@pytest.mark.parametrize('value', [0., -0.1, 1.1, math.inf, math.nan, True])
def test_solver_budget_ratio_bounds(tmp_path, value):
    import yaml
    config = load_limits()
    config['solver_budget_ratio'] = value
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='solver_budget_ratio'):
        load_limits(path)


def test_shared_deadline_rejects_even_nominal_candidate():
    selector=StaticSelector(wide_camera(),load_limits(),'static_filter')
    sight=np.array([1.,0,-1]);sight/=np.linalg.norm(sight)
    result=selector.select((0.,0.,0.,0.), sight, deadline=0.)
    assert result.command is None and result.reason == 'solver deadline'


@pytest.mark.parametrize('decoupled', [False, True])
def test_analytic_nearest_acceleration_and_known_candidate(decoupled):
    config=wide_camera().config; config['tilt_deg']=90.
    camera=CameraModel(config)
    limits=load_limits(); limits.update(acceleration_decoupled=decoupled, solver_budget_ratio=1.)
    selector=StaticSelector(camera,limits,'static_filter')
    half=math.atan((camera.height/2-camera.my)/camera.fy)
    angle=half+.2
    sight=(math.cos(angle),0.,-math.sin(angle))
    k=math.tan(.2); g=9.80665
    analytic=(-g*k,0.,0.) if decoupled else (-g*k/(1+k*k),0.,g*k*k/(1+k*k))
    known=(*analytic,0.)
    assert selector.verify(known,sight)[0]
    result=selector.select((0.,0.,0.,0.),sight)
    assert result.feasible, result
    assert result.command[:3]==pytest.approx(analytic,abs=2e-5)
    assert np.dot(result.command[:3],result.command[:3]) <= np.dot(analytic,analytic)+1e-5
    assert result.command[3]==0.
    selector.record_execution((1e5,-1e5,1e5,2.))
    for key in ('speed_max','tilt_max_deg','thrust_min','thrust_max','jerk_max','yaw_rate_max'):
        selector.limits[key]=1e-9
    repeated=selector.select((0.,0.,0.,0.),sight,(1e5,0.,0.))
    assert repeated.feasible, repeated
    assert repeated.command==pytest.approx(result.command,abs=2e-5)


def test_timely_feasible_unconverged_and_domain_status(monkeypatch):
    import static_constraints as module
    selector=StaticSelector(wide_camera(),load_limits(),'static_filter')
    sight=np.array([1.,0.,-1.]); sight/=np.linalg.norm(sight)
    monkeypatch.setattr(module,'minimize',lambda *a, **k: SimpleNamespace(success=False,x=np.zeros(3)))
    result=selector.select((0.,0.,0.,0.),sight)
    assert result.reason=='nominal'
    # Deliberately infeasible nominal, known feasible solver candidate.
    result=selector.select((50.,0.,0.,0.),sight)
    assert result.feasible and result.reason=='feasible but unconverged'
    assert result.solver_converged is False
    invalid=selector.select((0.,0.,9.80665,0.),sight)
    assert invalid.command is None and 'mapping domain' in invalid.reason


@pytest.mark.parametrize('side', ['left','right','top','bottom'])
def test_fov_margin_boundaries(side):
    camera=wide_camera(); selector=StaticSelector(camera,load_limits(),'static_filter')
    hx=(camera.width/2-camera.mx)/camera.fx
    hy=(camera.height/2-camera.my)/camera.fy
    c=np.array([1., hy if side=='top' else -hy if side=='bottom' else 0.,
                hx if side=='right' else -hx if side=='left' else 0.])
    c/=np.linalg.norm(c)
    sight=selector.axes.T@c
    assert selector.verify((0.,0.,0.,0.),sight)[0]
    assert abs(selector.constraints((0.,0.,0.,0.),sight)[side]) < 1e-12
    c[1 if side in ('top','bottom') else 2]*=1.01
    sight=selector.axes.T@(c/np.linalg.norm(c))
    assert not selector.verify((0.,0.,0.,0.),sight)[0]


@pytest.mark.parametrize('method', ['pn_truth','pursuit_truth','parallel_truth'])
def test_truth_actual_loss_can_publish_fov_feasible_command(method):
    limits=load_limits(); limits['enable_fov_constraints']=True
    g=Guidance(camera=wide_camera(),method=method,limits=limits)
    snapshot=feed(g,10**9,True,r=(10.,0.,-10.))
    # Actual camera points away; desired attitude can still see the same target.
    snapshot.custom_drone.pose.orientation.w=0.
    snapshot.custom_drone.pose.orientation.y=1.
    g.truth(snapshot)
    status,hb,sp,_=tick(g,10**9)
    assert g.constraint_diagnostic['actual_loss']
    assert g.constraint_diagnostic['fov_applied']
    assert status.state=='tracking' and hb.acceleration and sp is not None
    assert g.constraint_diagnostic['final_validation']
    assert all(v>=-1e-7 for v in g.constraint_diagnostic['residuals'].values())


@pytest.mark.parametrize('budget, feasible', [(3., True), (.1, False)])
def test_fov_and_public_sphere_intersection(budget, feasible):
    config=wide_camera().config;config['tilt_deg']=90.
    camera=CameraModel(config)
    limits=load_limits();limits.update(accel_max=budget,solver_budget_ratio=1.)
    selector=StaticSelector(camera,limits,'static_filter')
    angle=math.atan((camera.height/2-camera.my)/camera.fy)+.2
    sight=(math.cos(angle),0.,-math.sin(angle))
    assert not selector.verify((0.,0.,0.,0.),sight)[0]
    result=selector.select((0.,0.,0.,0.),sight)
    assert result.feasible is feasible
    if feasible:
        assert math.hypot(*result.command[:3]) <= budget+1e-7
        assert selector.verify(result.command,sight)[0]
    else:
        assert result.command is None


def test_float32_budget_boundary_uses_same_tolerance():
    from static_constraints import acceleration_within_budget, COMMAND_TOLERANCE
    a=np.array([1.,1.,1.],dtype=np.float32)
    norm=math.sqrt(3.)
    assert acceleration_within_budget(a,norm)
    assert not acceleration_within_budget(a,norm-2*COMMAND_TOLERANCE)
    assert not acceleration_within_budget([math.nan]*3,norm)
