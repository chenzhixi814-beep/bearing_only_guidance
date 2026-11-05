"""Read one preserved SITL ULog; write transition summaries and figures here."""
import csv
import json
from pathlib import Path
import numpy as np
from pyulog import ULog
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[4]
SESSION = ROOT/'data/sessions/2026-11-04-18-11-12-592466-lazzy-2063332'
OUT = Path(__file__).resolve().parent
ulog = ULog(str(next(SESSION.rglob('*.ulg'))))
data = {d.name: d.data for d in ulog.data_list if d.multi_id == 0}

def at(name, fields, time):
    d = data[name]
    i = max(0, np.searchsorted(d['timestamp']/1e6, time, side='right')-1)
    return np.array([d[k][i] for k in fields], dtype=float)

def angle(q):
    w, x, y, z = q
    return float(np.degrees(np.arcsin(np.clip(2*(w*y-z*x), -1, 1))))

status = data['vehicle_status']
times = status['timestamp']/1e6
changes = np.flatnonzero(np.r_[True, np.diff(status['nav_state']) != 0])
summary = []
fig, axes = plt.subplots(4, 2, figsize=(13, 12), sharex=True)
for ordinal, j in enumerate(i for i in range(len(changes)) if status['nav_state'][changes[i]] == 14):
    start = float(times[changes[j]])
    end = float(times[changes[j+1]]) if j+1 < len(changes) else ulog.last_timestamp/1e6
    local = data['vehicle_local_position']
    indices = np.flatnonzero((local['timestamp']/1e6 >= start) & (local['timestamp']/1e6 < min(end, start+8)))
    speeds = np.sqrt(sum(local[k]**2 for k in ('vx', 'vy', 'vz')))
    low = indices[np.argmin(speeds[indices])]
    traj = data['trajectory_setpoint']
    ti = np.flatnonzero(traj['timestamp']/1e6 >= start)[0]
    acc = [float(traj[f'acceleration[{k}]'][ti]) for k in range(3)]
    sample = np.arange(start-.2, min(end, start+8), .02)
    rows = []
    for t in sample:
        vel = at('vehicle_local_position', ['vx', 'vy', 'vz'], t)
        truth = at('vehicle_local_position_groundtruth', ['vx', 'vy', 'vz'], t)
        a = at('trajectory_setpoint', [f'acceleration[{k}]' for k in range(3)], t)
        q = at('vehicle_attitude', [f'q[{k}]' for k in range(4)], t)
        qsp = at('vehicle_attitude_setpoint', [f'q_d[{k}]' for k in range(4)], t)
        thrust = np.linalg.norm(at('vehicle_thrust_setpoint', [f'xyz[{k}]' for k in range(3)], t))
        rows.append([t-start, np.linalg.norm(vel), np.linalg.norm(truth), *a, angle(q), angle(qsp), thrust])
    with (OUT/f'entry_{ordinal+1}.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['relative_sim_s', 'estimate_speed_m_s', 'truth_speed_m_s', 'aN_command', 'aE_command', 'aD_command', 'pitch_deg', 'pitch_setpoint_deg', 'normalized_thrust_setpoint'])
        writer.writerows(rows)
    row = dict(entry=ordinal+1, start_sim_s=start, end_sim_s=end,
               entry_speed_m_s=float(np.linalg.norm(at('vehicle_local_position', ['vx', 'vy', 'vz'], start))),
               minimum_first_8s_m_s=float(speeds[low]), minimum_after_s=float(local['timestamp'][low]/1e6-start),
               first_logged_command_sim_s=float(traj['timestamp'][ti]/1e6), first_acceleration_ned=acc)
    summary.append(row)
    r = np.array(rows); color = f'C{ordinal}'
    for ax, col in [(axes[0,0],1),(axes[0,1],2),(axes[1,0],6),(axes[1,1],7),(axes[2,0],8),(axes[2,1],5)]:
        ax.plot(r[:,0], r[:,col], color=color, label=f'{ordinal+1}: {start:.3f}s')
    axes[3,0].plot(r[:,0],np.linalg.norm(r[:,3:5],axis=1),color=color)
    axes[3,1].plot(r[:,0],r[:,1]-r[:,2],color=color)
for ax, title in zip(axes.flat, ['Estimated speed [m/s]','PX4 simulator truth speed [m/s]','Actual pitch [deg]','Attitude setpoint pitch [deg]','Thrust setpoint [normalized]','Down acceleration command [m/s2]','Horizontal acceleration command [m/s2]','Estimate minus truth speed [m/s]']):
    ax.set_title(title);ax.axvline(0,color='k',lw=.7);ax.grid(True)
axes[0,0].legend(fontsize=8)
axes[2,1].axhline(9.80665,ls='--',color='k')
for ax in axes[-1]: ax.set_xlabel('Simulation seconds since Offboard entry')
fig.tight_layout();fig.savefig(OUT/'transitions.png',dpi=160);plt.close(fig)
(OUT/'summary.json').write_text(json.dumps(dict(session=str(SESSION),ulog_dropouts=len(ulog.dropouts),entries=summary),indent=2)+'\n')
print(json.dumps(summary,indent=2))
