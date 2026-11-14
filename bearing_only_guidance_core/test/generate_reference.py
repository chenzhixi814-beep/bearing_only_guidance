"""Explicit maintenance command: regenerate Python oracle only after reviewing changes."""
import json
import math
from pathlib import Path
import random
import subprocess
import sys
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'bearing_only_guidance_sim/scripts'), str(ROOT/'bearing_only_guidance_sim/test')]
from algorithm_inputs import fixed_limits, fixed_camera, make_guidance
from resolved_core_config import export_resolved_core
from guidance_math import los_ned, AttitudeBuffer
from pn_math import geometry, acceleration
from attitude_conversion import convert_acceleration, apply_attitude_guidance
from los_estimator_core import LosEstimator
from test_los_guidance import feed
from px4_msgs.msg import VehicleAttitudeSetpoint
out = Path(__file__).parent/'fixtures'
out.mkdir(exist_ok=True)
limits=fixed_limits();limits["methods"]["pn"]["truth"]=False;camera=fixed_camera()
config=export_resolved_core(out/'resolved.json', limits, camera.config, dict(alpha=.85,beta=.182144335206))
config['guidance']['target_loss_hold_timeout_s']=None
(out/'reference.json').write_text(json.dumps(config,indent=2)+'\n')
rng=random.Random(50117);events=[];expected=[]
def emit(e, r=None):events.append(e);expected.append(r)
def clean(x):
    if hasattr(x, "item"):x=x.item()
    if isinstance(x, (list,tuple)):return [clean(v) for v in x]
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,float) and not math.isfinite(x):return None
    return x
for i in range(180):
    q=[rng.uniform(-1,1) for _ in range(4)];a=rng.uniform(-math.pi/2,math.pi/2);b=rng.uniform(-math.pi,math.pi)
    emit(dict(type='los',alpha=a,beta=b,q=q),los_ned(a,b,q,camera.tilt))
    r=[rng.uniform(-100,100) for _ in range(3)];v=[rng.uniform(-20,20) for _ in range(3)];own=[rng.uniform(-3,3) for _ in range(3)]
    pn={k:v for k,v in limits['methods']['pn'].items() if k!='truth'}
    command,raw,d=acceleration(geometry(r,v),own,pn,limits['accel_max'])
    result={k:d[k] for k in ('formula','gain','accel_max','saturation_ratio','closing_speed','desired_closing_speed','lateral_raw','lateral_allocated','rate_radial','own_speed','closing_speed_error','lateral_limit','forward_desired','forward_reserve','forward_available','forward_allocated','startup_reserve_enabled','allocation_limited')}
    emit(dict(type='pn',r=r,v=v,own_velocity=own),dict(result,command=command,unsaturated=raw))
    for mode in ('pn','center','blend'):
        # Include free fall and heading degeneracy using an explicit actual attitude.
        acc=([0,0,9.80665] if i%13==0 else [0,-10,9.80665] if i%17==0 else command)
        heading=0 if i%17==0 else rng.uniform(-math.pi,math.pi)
        axis=[1.,0.,0.] if i%19 else [0.,0.,-1.]
        los=los_ned(a,b,q,camera.tilt);weight=rng.random();previous=q if i%2 else None
        c=convert_acceleration(acc,heading,limits,previous,q)
        c=apply_attitude_guidance(c,axis,los,mode=mode,weight=weight,limits=limits,previous=previous)
        emit(dict(type='convert',acceleration=list(acc),heading=heading,previous=previous,actual=q,axis=axis,los=los,mode=mode,weight=weight),dict(quaternion=c.quaternion,tilt=c.tilt,thrust=c.thrust,limited=c.limited,degenerate=c.degenerate,optical_error_rad=c.optical_error_rad,centering_correction_rad=c.centering_correction_rad))
# Deterministic antipodal pointing and exact heading fallback branches.
for mode in ('pn','center','blend'):
    for previous in (None, [1.,0.,0.,0.], [0.,1.,0.,0.]):
        for acc,heading,axis,los in (([0.,0.,0.],0.,[1.,0.,0.],[-1.,0.,0.]),
                ([0.,-10.,9.80665],0.,[0.,0.,-1.],[0.,0.,1.])):
            c=convert_acceleration(acc,heading,limits,previous,[1.,0.,0.,0.])
            c=apply_attitude_guidance(c,axis,los,mode=mode,weight=.5,limits=limits,previous=previous)
            emit(dict(type='convert',acceleration=acc,heading=heading,previous=previous,actual=[1.,0.,0.,0.],axis=axis,los=los,mode=mode,weight=.5),dict(quaternion=c.quaternion,tilt=c.tilt,thrust=c.thrust,limited=c.limited,degenerate=c.degenerate,optical_error_rad=c.optical_error_rad,centering_correction_rad=c.centering_correction_rad))
for angle in (0,1e-6,.02,.07,math.pi,-math.pi):
    b=AttitudeBuffer();q=[math.cos(angle/2),0,0,math.sin(angle/2)];b.add(0,(1,0,0,0));b.add(100000000,q)
    for t in (-1,0,1,50000000,99999999,100000000,100000001):
        emit(dict(type='interpolate',samples=[dict(stamp=0,q=[1,0,0,0]),dict(stamp=100000000,q=q)],stamp=t),b.at(t))
est=LosEstimator(camera.tilt)
for i in range(120):
    t=1000000000+i*20000000;q=(1.,0.,0.,0.)
    est.attitude(t,q,0);emit(dict(type='attitude',stamp=t,q=q,reset_counter=0))
    est.velocity(t,(3.,0.,0.),True,());emit(dict(type='velocity',stamp=t,value=[3.,0.,0.],valid=True,reset_counters=[]))
    valid=not 50<=i<60;alpha=.1+math.sin(i*.01)*.2;beta=.4+i*.002
    est.observe(t,alpha,beta,valid,'oracle',0,None,'');emit(dict(type='observation',stamp=t,alpha=alpha,beta=beta,valid=valid,run_id='oracle',epoch=0,status=None,reason=''))
    r=est.tick(t);d=vars(r).copy();d['los_ned']=d.pop('los_ned');d['los_rate_ned']=d.pop('los_rate_ned')
    emit(dict(type='estimator_tick',now=t),d)
# Arrival-order edge cases: duplicates, future inputs, resets, expired observations.
def attitude_event(t,reset=0):
    est.attitude(t,(1.,0.,0.,0.),reset);emit(dict(type='attitude',stamp=t,q=[1.,0.,0.,0.],reset_counter=reset))
def velocity_event(t,reset=()):
    est.velocity(t,(3.,0.,0.),True,reset);emit(dict(type='velocity',stamp=t,value=[3.,0.,0.],valid=True,reset_counters=list(reset)))
def observation_event(t,valid=True,epoch=0,status=None):
    est.observe(t,.2,.5,valid,'oracle',epoch,status,'');emit(dict(type='observation',stamp=t,alpha=.2,beta=.5,valid=valid,run_id='oracle',epoch=epoch,status=status,reason=''))
def estimator_tick(t):
    emit(dict(type='estimator_tick',now=t),vars(est.tick(t)).copy())
last=1000000000+119*20000000
observation_event(last);estimator_tick(last)  # duplicate ignored
future=last+80000000
attitude_event(future);velocity_event(future);observation_event(future)
estimator_tick(future-20000000);estimator_tick(future)
observation_event(future+20000000,epoch=1);estimator_tick(future+20000000)
attitude_event(future+20000000);velocity_event(future+20000000);estimator_tick(future+20000000)
observation_event(future+40000000,valid=False,epoch=1,status=2);estimator_tick(future+40000000)
attitude_event(future+60000000,1);estimator_tick(future+60000000)
velocity_event(future+60000000,(1,));observation_event(future+60000000,epoch=1);estimator_tick(future+60000000)
attitude_event(future+80000000,1);velocity_event(future+80000000,(1,));observation_event(future+80000000,epoch=1)
estimator_tick(future+200000000)  # >100 ms old observation
estimator_tick(future+100000000)  # clock reversal
# Separate guidance stream, including repeated lost status, recovery and latched faults.
g=make_guidance(truth=False);guidance_events=[];guidance_expected=[]
saved_events,saved_expected=events,expected;events,expected=guidance_events,guidance_expected
for i in range(100):
    t=1000000000+i*20000000;status=1 if 20<=i<40 else 6 if i==80 else 0
    m=feed(g,t,status=status,offboard=i>=5)
    emit(dict(type='local',stamp=t,position=[0,0,-10],velocity=[2,0,0],heading=.4,position_valid=True,velocity_valid=True,reset_counters=[0]*5))
    emit(dict(type='mode',stamp=t,armed=True,offboard=i>=5))
    emit(dict(type='attitude',stamp=t,q=[1,0,0,0],reset_counter=0))
    emit(dict(type='estimate',stamp=t,publish_stamp=t,run_id='test',epoch=0,status=status,reason='test status',los_valid=m.los_valid,rate_valid=m.rate_valid,velocity_valid=True,velocity_stamp=t,los_ned=list(m.los_ned),los_rate_ned=list(m.los_rate_ned),velocity_at_observation=list(m.velocity_at_observation)))
    s,hb,sp,_=g.tick(t)
    d=dict(state=s.state,engaged=s.offboard_active,ready=s.ready,heartbeat=hb is not None,send=sp is not None,interface='attitude' if hb and hb.attitude else 'position' if hb and hb.position else 'none')
    if isinstance(sp,VehicleAttitudeSetpoint):d['attitude']=dict(quaternion=list(sp.q_d),thrust=-float(sp.thrust_body[2]))
    emit(dict(type='tick',now=t),d)
    if sp is not None:
        if isinstance(sp,VehicleAttitudeSetpoint):g.published_attitude(sp)
        else:g.published(sp)
        emit(dict(type='published',stamp=t))
for name,ev,ex in [('math_estimator',saved_events,saved_expected),('guidance',events,expected)]:
    (out/f'{name}.events.jsonl').write_text(''.join(json.dumps(clean(e),allow_nan=False)+'\n' for e in ev))
    (out/f'{name}.expected.jsonl').write_text(''.join(json.dumps(clean(e),allow_nan=False)+'\n' for e in ex))
(out/'provenance.json').write_text(json.dumps(dict(source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),seed=50117,description='Python oracle; baseline tests updated only to current repeat-last-attitude semantics; no algorithm edits'),indent=2)+'\n')
# Independent synchronous-truth state-machine oracle, including short truth gaps.
from test_pn_guidance import feed as truth_feed
import copy
truth_config=copy.deepcopy(config);truth_config['guidance']['methods']['pn']['truth']=True
(out/'truth_reference.json').write_text(json.dumps(truth_config,indent=2)+'\n')
g=make_guidance(truth=True);events=[];expected=[]
for i in range(100):
    t=1000000000+i*20000000;r=[10.,i*.03,-2.];v=[-2.,.2,0.];q=[1.,0.,0.,0.]
    old=list(g.truth_history)
    truth_feed(g,t,i>=5,r=r,v=v,epoch=1 if i>=80 else 0)
    if 20<=i<30:
        g.truth_history.clear();g.truth_history.extend(old)
    emit(dict(type='mode',stamp=t,armed=True,offboard=i>=5))
    emit(dict(type='attitude',stamp=t,q=q,reset_counter=0))
    emit(dict(type='local',stamp=t,position=[1,2,-3],velocity=[0,0,0],heading=0.,position_valid=True,velocity_valid=False,reset_counters=[0]*5))
    if not 20<=i<30:emit(dict(type='truth',stamp=t,relative_position=r,relative_velocity=v,own_velocity=[-x for x in v],q=q,run_id='test',epoch=1 if i>=80 else 0))
    s,hb,sp,_=g.tick(t)
    d=dict(state=s.state,engaged=s.offboard_active,ready=s.ready,heartbeat=hb is not None,send=sp is not None,interface='attitude' if hb and hb.attitude else 'position' if hb and hb.position else 'none')
    if isinstance(sp,VehicleAttitudeSetpoint):d['attitude']=dict(quaternion=list(sp.q_d),thrust=-float(sp.thrust_body[2]))
    elif sp is not None:d.update(position=list(sp.position),heading=float(sp.yaw))
    emit(dict(type='tick',now=t),d)
    if sp is not None:
        if isinstance(sp,VehicleAttitudeSetpoint):g.published_attitude(sp)
        else:g.published(sp)
        emit(dict(type='published',stamp=t))
(out/'truth_guidance.events.jsonl').write_text(''.join(json.dumps(clean(e),allow_nan=False)+'\n' for e in events))
(out/'truth_guidance.expected.jsonl').write_text(''.join(json.dumps(clean(e),allow_nan=False)+'\n' for e in expected))
