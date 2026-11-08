import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
SRC = OUT.parents[1] / 'plotjuggler/data/rate_para_tune_Thover_20max.csv'
with SRC.open() as f:
    rows = list(csv.DictReader(f))
start = float(rows[0]['time'])
signals = {}
summary = {'source': str(SRC), 'time_origin': start, 'rows': len(rows), 'signals': {}, 'axes': {}}
for k in rows[0]:
    if k == 'time':
        continue
    a = np.array([(float(r['time'])-start, float(r[k])) for r in rows if r[k]])
    assert np.all(np.diff(a[:, 0]) > 0)
    signals[k] = a
    dt = np.diff(a[:, 0])
    summary['signals'][k] = dict(n=len(a), duration=float(np.ptp(a[:, 0])), median_dt=float(np.median(dt)), max_gap=float(max(dt)), min=float(min(a[:, 1])), max=float(max(a[:, 1])))

def get(kind, axis):
    return signals[f'body_rates/{kind}/{axis}_deg_s/value'].T

fig, axs = plt.subplots(3, 2, figsize=(16, 10), sharex=True)
for i, axis in enumerate('xyz'):
    tx, target = get('target', axis)
    tf, feedback = get('feedback', axis)
    tt, truth = get('truth', axis)
    t = np.arange(max(tx[0], tf[0], tt[0]), min(tx[-1], tf[-1], tt[-1]), .02)
    # Commands are zero-order held. Measurements are linearly interpolated.
    u = target[np.searchsorted(tx, t, side='right')-1]
    y = np.interp(t, tf, feedback)
    z = np.interp(t, tt, truth)
    e = y-u
    m = dict(rmse=float(np.sqrt(np.mean(e**2))), mae=float(np.mean(abs(e))), p95_abs_error=float(np.percentile(abs(e),95)), max_abs_error=float(max(abs(e))), feedback_truth_rmse=float(np.sqrt(np.mean((y-z)**2))))
    # Lag is an empirical waveform match, not a pure transport delay.
    active = abs(u) > 2
    m['active_fraction'] = float(np.mean(active))
    for label, v in [('feedback', y), ('truth', z)]:
        scores=[]
        for lag in np.arange(0, .501, .01):
            valid=(t-lag >= tx[0])
            delayed=target[np.maximum(0, np.searchsorted(tx,t-lag,side='right')-1)]
            scores.append(float(np.mean((v[valid]-delayed[valid])**2)))
        j=int(np.argmin(scores))
        m[label+'_best_lag_s']=round(j*.01,3)
        m[label+'_lag_rmse']=float(np.sqrt(scores[j]))
    # Active episodes, allowing short near-zero crossings inside a maneuver.
    mask=abs(u)>2
    from scipy.ndimage import binary_closing
    mask=binary_closing(mask, structure=np.ones(11))
    edges=np.diff(np.r_[False, mask, False].astype(int))
    events=[]
    for lo, hi in zip(np.where(edges==1)[0],np.where(edges==-1)[0]):
        if t[hi-1]-t[lo] < .15:
            continue
        end=t[hi-1]
        post=(t>=end)&(t<=end+3)&(abs(u)<=2)
        quiet=(abs(u)<=.5)
        # Require one second of zero command before scoring baseline.
        for j in range(1,51):
            quiet[j:] &= (abs(u[:-j])<=.5)
        quiet[:50]=False
        settle=None
        for j in np.where((t>=end)&(t<=end+3))[0]:
            if j+15<=len(t) and np.all(abs(u[j:j+15])<=2) and np.all(abs(y[j:j+15])<=2):
                settle=float(t[j]-end); break
        events.append(dict(start=float(t[lo]),end=float(end), command_peak=float(max(abs(u[lo:hi]))), feedback_peak=float(max(abs(y[lo:hi]))), post_peak=float(max(abs(y[post]))) if np.any(post) else None, settling_s=settle))
    m['episodes']=events
    if np.any(quiet):
        m['quiet_n']=int(sum(quiet)); m['quiet_rms']=float(np.sqrt(np.mean(y[quiet]**2)));m['quiet_peak']=float(max(abs(y[quiet])));m['quiet_truth_rms']=float(np.sqrt(np.mean(z[quiet]**2)))
    summary['axes'][axis]=m
    for kind,color in [('target','#2864c8'),('feedback','#159653'),('truth','#d84c38')]:
        a,b=get(kind,axis)
        axs[i,0].plot(a,b,color=color,lw=.85,label=kind,alpha=.85)
    axs[i,0].set_ylabel(f'{axis.upper()} ({["roll","pitch","yaw"][i]}) [deg/s]')
    axs[i,1].plot(t,e,lw=.7,label='feedback - target')
    axs[i,1].plot(t,y-z,lw=.7,alpha=.8,label='feedback - truth')
    axs[i,1].set_ylabel('Error [deg/s]')
    for ax in axs[i]:
        ax.grid(alpha=.25); ax.legend(loc='upper right',ncol=2)
axs[0,0].set_title('Body rates: original sample timestamps')
axs[0,1].set_title('Comparison on 50 Hz grid (command held, measurements interpolated)')
for ax in axs[-1]: ax.set_xlabel('Elapsed simulation time [s]')
fig.tight_layout();fig.savefig(OUT/'overview.png',dpi=170)
(OUT/'metrics.json').write_text(json.dumps(summary,indent=2))
detail={}
fig, axs=plt.subplots(3,2,figsize=(15,10))
for i,(axis,window,zoom) in enumerate([('x',(49,66),(49,54)),('y',(24,37),(24,30)),('z',(73,100),(73,83))]):
    tx,u=get('target',axis);tf,y=get('feedback',axis);tt,z=get('truth',axis)
    valid=(tf>=window[0])&(tf<=window[1])
    held=u[np.maximum(0,np.searchsorted(tx,tf,side='right')-1)]
    err=y[valid]-held[valid]
    d=dict(window=window,rmse=float(np.sqrt(np.mean(err**2))),mae=float(np.mean(abs(err))),peak=float(max(abs(y[valid]))))
    # Plateau score after 0.4 s continuously at the same +/-20 target.
    stable=[]
    for j in np.where(valid)[0]:
        k=np.searchsorted(tx,tf[j],side='right')-1
        a=np.searchsorted(tx,tf[j]-.4,side='right')-1
        if a>=0 and abs(abs(u[k])-20)<.05 and np.all(abs(u[a:k+1]-u[k])<.05): stable.append(j)
    d['plateau_mean_abs_error']=float(np.mean(abs(y[stable]-held[stable])))
    # Direct return-to-zero events; don't merge across opposite-sign pulses.
    stops=[]
    for k in range(1,len(tx)):
        pre=(tx>=tx[k]-.3)&(tx<tx[k])
        if not(window[0]<=tx[k]<=window[1] and abs(u[k])<=.5 and abs(u[k-1])>.5 and np.any(abs(u[pre])>10)): continue
        jnext=next((j for j in range(k+1,len(tx)) if abs(u[j])>2),len(tx)-1)
        end=min(tx[k]+1.5,tx[jnext])
        ix=np.where((tf>=tx[k])&(tf<end))[0]
        settle=None
        for j in ix:
            jj=(tf>=tf[j])&(tf<=tf[j]+.3)
            if tf[j]+.3<=end and np.all(abs(y[jj])<=2):settle=float(tf[j]-tx[k]);break
        sign=np.sign(u[k-1]); opposite=max(0,float(max(-sign*y[ix]))) if len(ix) else None
        stops.append(dict(time=float(tx[k]),prior_command=float(u[k-1]),zero_window=float(end-tx[k]),reverse_peak=opposite,settle_s=settle))
    d['stops']=stops;detail[axis]=d
    for col,limits in enumerate([window,zoom]):
        ax=axs[i,col]
        for kind,color in [('target','#2864c8'),('feedback','#159653'),('truth','#d84c38')]:
            a,b=get(kind,axis);m=(a>=limits[0])&(a<=limits[1]);ax.plot(a[m],b[m],label=kind,color=color,lw=1)
        ax.set(xlim=limits,ylabel=f'{axis.upper()} [deg/s]',xlabel='Elapsed simulation time [s]')
        ax.grid(alpha=.25);ax.legend(ncol=3)
fig.tight_layout();fig.savefig(OUT/'single_axis.png',dpi=170)
summary['single_axis']=detail
summary['spikes']={axis:[list(map(float,row)) for row in signals[f'body_rates/target/{axis}_deg_s/value'] if abs(row[1])>40] for axis in 'xyz'}
(OUT/'metrics.json').write_text(json.dumps(summary,indent=2))
print(json.dumps({'single_axis':detail,'spikes':summary['spikes']},indent=2))
