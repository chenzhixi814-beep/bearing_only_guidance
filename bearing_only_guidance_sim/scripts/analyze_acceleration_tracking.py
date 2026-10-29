#!/usr/bin/env python3
"""Summarize isolated manual_los_flight trials using simulation timestamps."""
import argparse
import bisect
import json
from pathlib import Path
import numpy as np
import yaml
from first_approach import FirstApproach


def analyze(directory):
    directory = Path(directory)
    rows = [json.loads(line) for line in (directory/'constraints.jsonl').read_text().splitlines()]
    truth = [json.loads(line) for line in (directory/'truth.jsonl').read_text().splitlines()]
    rows = [r for r in rows if (r.get('executed') or {}).get('interface') == 'tracking']
    if not rows:
        return dict(directory=str(directory), error='no published tracking samples')
    stamps = [t['stamp_ns'] for t in truth]
    paired=[]
    for row in rows:
        stamp=row['control_stamp_ns']
        i=bisect.bisect_left(stamps,stamp)
        choices=[j for j in (i-1,i) if 0<=j<len(stamps)]
        if not choices:continue
        i=min(choices,key=lambda j:abs(stamps[j]-stamp))
        if abs(stamps[i]-stamp)<=20_000_000:paired.append((row,truth[i]))
    if not paired:
        return dict(directory=str(directory), error='no truth within 20 ms of published commands')
    approach=FirstApproach()
    for state in truth:
        if state['stamp_ns']<rows[0]['control_stamp_ns']:continue
        if approach.update(state['stamp_ns'],state['relative_position'],state['relative_velocity'],
                           (state['run_id'],state['epoch'])):break
    reference=np.array([r['nominal'] for r,_ in paired])
    actual=np.array([t['acceleration'] for _,t in paired])
    error=reference-actual
    sent=np.array([r['executed']['acceleration'] for r,_ in paired])
    tail=np.array([r['control_stamp_ns'] for r,_ in paired])>=rows[-1]['control_stamp_ns']-2_000_000_000
    tracking=[r.get('acceleration_tracking') or {} for r,_ in paired]
    return dict(directory=str(directory),algorithm=rows[0]['method'],sample_pairs=len(paired),
        simulation_start_ns=rows[0]['control_stamp_ns'], simulation_end_ns=rows[-1]['control_stamp_ns'],
        truth_match_max_ms=20, rmse_ned=np.sqrt(np.mean(error**2,axis=0)).tolist(),
        final_2s_bias_ned=np.mean(error[tail],axis=0).tolist(),
        final_2s_acceleration_peak_to_peak_ned=np.ptp(actual[tail],axis=0).tolist(),
        correction_mean_norm=float(np.mean(np.linalg.norm(sent-reference,axis=1))),
        correction_nonzero_fraction=float(np.mean(np.linalg.norm(sent-reference,axis=1)>1e-4)),
        limited_fraction=float(np.mean([np.linalg.norm(d.get('antiwindup', [0.,0.,0.]))>1e-5 for d in tracking])),
        tilt_boundary_fraction=float(np.mean([r['desired_tilt_rad'] is not None and
            r['desired_tilt_rad']>=np.radians(r['common_parameters']['tilt_max_deg'])-1e-5 for r,_ in paired])),
        thrust_boundary_fraction=float(np.mean([r['desired_thrust'] is not None and
            min(r['desired_thrust']-r['common_parameters']['thrust_min'],
                r['common_parameters']['thrust_max']-r['desired_thrust'])<=1e-5 for r,_ in paired])),
        actual_loss_fraction=float(np.mean([r['actual_loss'] for r,_ in paired])),
        first_approach=approach.result(),
        note='Entire published tracking window; final 2 s can include target passage. Not a steady-state bandwidth calibration.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials',nargs='+',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    report=dict(trials=[analyze(p) for p in args.trials])
    configs=[yaml.safe_load((p/'guidance.yaml').read_text()) for p in args.trials]
    for config in configs:config['acceleration_tracking'].pop('enabled')
    report['same_guidance_parameters_except_enabled']=all(c==configs[0] for c in configs)
    args.output.write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
