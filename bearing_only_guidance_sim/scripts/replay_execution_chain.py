#!/usr/bin/env python3
"""Read-only legacy PN ULog replay. Requires the existing pyulog analysis tool.

Static target only. ULog groundtruth is sampled separately from ROS truth: this
reconstruction is approximate and cannot prove exact ROS snapshot alignment.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import yaml
from pyulog import ULog


def replay(path):
    session = next(p for p in path.parents if (p/'launch.resolved.json').is_file())
    launch = json.loads((session/'launch.resolved.json').read_text())
    targets = yaml.safe_load((session/'targets.resolved.yaml').read_text())
    limits = yaml.safe_load((session/'guidance.resolved.yaml').read_text())
    if targets['tracked_target'] != 'target_point' or launch['guidance_method'] != 'pn_truth':
        raise ValueError('legacy replay only supports static-point PN sessions')
    if 'forward_accel_max' in limits.get('methods', {}).get('pn_truth', {}):
        raise ValueError('legacy replay uses fixed-forward PN only; new allocation sessions are unsupported')
    point = targets['targets']['target_point']['position']
    target = np.array([point['y'],point['x'],-point['z']])
    ulog = ULog(str(path))
    def data(name): return ulog.get_dataset(name).data
    gt = data('vehicle_local_position_groundtruth')
    sp = data('trajectory_setpoint'); mode = data('vehicle_control_mode')
    adopted = data('vehicle_local_position_setpoint'); local = data('vehicle_local_position')
    def nearest(dataset, t):
        i = np.searchsorted(dataset['timestamp'],t)
        return min((j for j in (i-1,i) if 0 <= j < len(dataset['timestamp'])),
                   key=lambda j: abs(int(dataset['timestamp'][j])-int(t)))
    samples=[]; holds=[]
    for i,t in enumerate(sp['timestamp']):
        m = np.searchsorted(mode['timestamp'],t,side='right')-1
        if m < 0 or not mode['flag_control_offboard_enabled'][m] or not mode['flag_armed'][m]: continue
        acceleration=np.array([sp[f'acceleration[{a}]'][i] for a in range(3)])
        if not np.isfinite(acceleration).all():
            position=[float(sp[f'position[{a}]'][i]) for a in range(3)]
            if np.isfinite(position).all(): holds.append(dict(timestamp_us=int(t),position=position))
            continue
        j=nearest(gt,t)
        p=np.array([gt[a][j] for a in ('x','y','z')]);v=np.array([gt[a][j] for a in ('vx','vy','vz')])
        r=target-p; distance=np.linalg.norm(r)
        if distance < 1e-6: continue
        direction=r/distance; relative=-v
        closing=-float(direction@relative)
        rate=(relative-direction*(direction@relative))/distance
        raw=float(launch['pn_gain'])*max(closing,0)*rate+float(launch['pn_forward_accel'])*direction
        # Explicitly replay the legacy hidden cap, not the repaired config semantics.
        maximum=min(float(launch['pn_accel_max']),limits['accel_max'])
        nominal=raw*min(1.,maximum/np.linalg.norm(raw))
        k=nearest(adopted,t); l=nearest(local,t)
        used=[float(adopted[f'acceleration[{a}]'][k]) for a in range(3)]
        measured=[float(local[a][l]) for a in ('ax','ay','az')]
        if not np.isfinite(used+measured).all(): continue
        samples.append(dict(timestamp_us=int(t),truth_offset_us=int(gt['timestamp'][j])-int(t),
            adopted_offset_us=int(adopted['timestamp'][k])-int(t),
            estimated_offset_us=int(local['timestamp'][l])-int(t),
            raw=raw.tolist(),capped_nominal=nominal.tolist(),received=acceleration.tolist(),
            adopted=used,estimated_actual=measured,speed_m_s=float(np.linalg.norm(v)),
            reconstruction_error=float(np.linalg.norm(nominal-acceleration))))
    errors=[s['reconstruction_error'] for s in samples]
    return dict(log=str(path),alignment='nearest ULog groundtruth; not identical ROS snapshot',
        requested_accel_max=float(launch['pn_accel_max']),effective_accel_max=maximum if samples else None,
        initial_mapping={key:ulog.initial_parameters.get(key) for key in
            ('THR_MDL_FAC','SIM_GZ_EC_MIN1','MPC_THR_HOVER','MC_AIRMODE','MAN_ARM_GESTURE')},
        acceleration_samples=len(samples),hold_samples=len(holds),
        reconstruction_median_error=float(np.median(errors)) if errors else None,
        reconstruction_max_error=max(errors,default=None),
        entry_speed_m_s=samples[0]['speed_m_s'] if samples else None,
        first_hold_after_first_accel_s=(holds[0]['timestamp_us']-samples[0]['timestamp_us'])/1e6 if holds and samples else None,
        samples=samples,holds=holds)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs',nargs='+',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    args.output.write_text(json.dumps([replay(path) for path in args.logs],indent=2,allow_nan=False))


if __name__=='__main__': main()
