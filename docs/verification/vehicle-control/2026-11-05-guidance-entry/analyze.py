"""Offline ULog entry diagnosis. Run with uv run --no-project --python 3.12
--with pyulog --with numpy --with matplotlib python <this file>.
No original logs or flight configuration are modified.
"""
import csv
import json
from pathlib import Path
import numpy as np
from pyulog import ULog
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parent
SESSION = ROOT / 'data/sessions/2026-11-05-09-20-06-892803-lazzy-2520886'
u = ULog(str(next(SESSION.rglob('*.ulg'))))
d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
def at(name, fields, t):
    src = d[name]
    i = max(0, np.searchsorted(src['timestamp']/1e6, t, side='right')-1)
    return np.array([src[k][i] for k in fields], dtype=float)
def vec(name, prefix, t):
    return at(name, [f'{prefix}[{i}]' for i in range(3)], t)
def quat(name, prefix, t):
    return at(name, [f'{prefix}[{i}]' for i in range(4)], t)
def body_z(q):
    w,x,y,z = q
    return np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])
def tilt(q):
    return float(np.degrees(np.arccos(np.clip(body_z(q)[2],-1,1))))
s = d['vehicle_status']
start = float(s['timestamp'][np.flatnonzero(s['nav_state']==14)[0]]/1e6)
perf = json.loads((SESSION/'vehicle_performance.resolved.json').read_text())
# Session model: quadratic force -c |v| v, total mass from resolved calibration.
c = perf['theoretical_drag_coefficient']
mass = 1.2309012
g = 9.80665
rows = []
for t in np.arange(start-1, start+10, .02):
    v = at('vehicle_local_position_groundtruth', ['vx','vy','vz'], t)
    ve = at('vehicle_local_position', ['vx','vy','vz'], t)
    a = vec('trajectory_setpoint','acceleration',t)
    q = quat('vehicle_attitude','q',t)
    qsp = quat('vehicle_attitude_setpoint','q_d',t)
    th = float(np.linalg.norm(vec('vehicle_thrust_setpoint','xyz',t)))
    speed = float(np.linalg.norm(v))
    direction = v/max(speed,1e-9)
    # Requested normalized thrust resolved through actual attitude; motor lag,
    # allocator saturation and aerodynamic terms beyond quadratic drag excluded.
    mapped = -body_z(q)*th*g*6 + np.array([0,0,g])
    vb = at('vehicle_local_position_groundtruth', ['vx','vy','vz'], t-.04)
    va = at('vehicle_local_position_groundtruth', ['vx','vy','vz'], t+.04)
    speed_derivative = (np.linalg.norm(va)-np.linalg.norm(vb))/.08
    rows.append([t-start,speed,np.linalg.norm(ve),*v,*a,tilt(q),tilt(qsp),th,
                 np.dot(a,direction),c/mass*speed**2,np.dot(mapped,direction),
                 speed_derivative,*mapped])
cols = ['relative_sim_s','truth_speed','estimated_speed','vN','vE','vD',
        'command_aN','command_aE','command_aD','actual_tilt_deg','setpoint_tilt_deg',
        'thrust_setpoint','command_along_velocity','quadratic_drag_deceleration',
        'thrust_gravity_along_velocity_model','truth_speed_derivative_80ms',
        'mapped_aN','mapped_aE','mapped_aD']
r = np.array(rows)
with (OUT/'entry.csv').open('w') as f:
    w=csv.writer(f); w.writerow(cols); w.writerows(rows)
fig, ax = plt.subplots(3,2,figsize=(12,10),sharex=True)
for axis, indices, labels in [
    (ax[0,0],[1,2],['Simulator truth','EKF']),
    (ax[0,1],[6,7,8],['North','East','Down']),
    (ax[1,0],[9,10],['Actual','Setpoint']),
    (ax[1,1],[11],['Thrust setpoint']),
    (ax[2,0],[12,13,14],['Command along v','Drag magnitude','Thrust+gravity along v (model)']),
    (ax[2,1],[15],['Truth speed derivative (80 ms)'])]:
    for i,label in zip(indices,labels): axis.plot(r[:,0],r[:,i],label=label)
    axis.axvline(0,color='k',lw=.7);axis.grid();axis.legend(fontsize=8)
for axis,title in zip(ax.flat,['Speed [m/s]','Acceleration command NED [m/s2]',
    'Tilt [deg]','Normalized thrust','Speed-axis components [m/s2]', 'Truth speed derivative [m/s2]']):
    axis.set_title(title)
for axis in ax[-1]: axis.set_xlabel('Simulation seconds since Offboard entry')
fig.tight_layout();fig.savefig(OUT/'entry.png',dpi=160);plt.close(fig)
local=d['vehicle_local_position_groundtruth']; ts=local['timestamp']/1e6
sp=np.sqrt(sum(local[k]**2 for k in ['vx','vy','vz']))
ix=np.flatnonzero((ts>=start)&(ts<start+8)); low=ix[np.argmin(sp[ix])]
summary = dict(start_sim_s=start,dropouts=len(u.dropouts),mass_kg=mass,
    drag_coefficient=c,minimum_first_8s=float(sp[low]),minimum_after_s=float(ts[low]-start),
    snapshots=[dict(zip(cols,map(float,r[np.argmin(abs(r[:,0]-t))])))
               for t in [-.1,0,.1,.2,.5,1,2,3,5,8]],
    logged_topics={name: list(d[name]) for name in ['takeoff_status','vehicle_constraints','control_allocator_status']})
summary['first_records'] = {}
for name in ['trajectory_setpoint','takeoff_status','vehicle_attitude_setpoint','vehicle_local_position_setpoint','vehicle_thrust_setpoint']:
    src=d[name]
    ix=np.flatnonzero((src['timestamp']/1e6>=start)&(src['timestamp']/1e6<start+.3))
    summary['first_records'][name]=[
        {k:float(src[k][i]) for k in src if k in ['timestamp','tilt_limit','takeoff_state',
            'thrust[2]','acceleration[0]','acceleration[1]','acceleration[2]',
            'thrust_body[2]','xyz[2]']} for i in ix[:4]]
summary['px4_initial_parameters']={k:v for k,v in u.initial_parameters.items() if k in
    ['MPC_TILTMAX_AIR','MPC_ACC_DECOUPLE','MPC_THR_HOVER','MPC_USE_HTE']}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
