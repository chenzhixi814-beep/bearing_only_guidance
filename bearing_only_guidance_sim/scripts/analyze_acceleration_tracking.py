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
    if any(r.get('command_mode', 'acceleration') == 'attitude' for r in rows):
        return dict(directory=str(directory), command_mode='attitude',
                    error='attitude mode has no executed acceleration records; reference is not execution')
    truth = [json.loads(line) for line in (directory/'truth.jsonl').read_text().splitlines()]
    rows = [r for r in rows if (r.get('executed') or {}).get('interface') == 'tracking']
    if not rows:
        return dict(directory=str(directory), error='no published tracking samples')
    stamps = [t['stamp_ns'] for t in truth]
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        return dict(directory=str(directory), error='non-monotonic truth timestamps')
    if len({(t['run_id'], t['epoch']) for t in truth}) != 1:
        return dict(directory=str(directory), error='truth run/epoch changed')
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
    reference=np.array([(r.get('guidance_reference') or r['nominal'])[:3] for r,_ in paired])
    actual=np.array([t['acceleration'] for _,t in paired])
    error=reference-actual
    sent=np.array([r['executed']['acceleration'] for r,_ in paired])
    tail=np.array([r['control_stamp_ns'] for r,_ in paired])>=rows[-1]['control_stamp_ns']-2_000_000_000
    tracking=[r.get('acceleration_tracking') or {} for r,_ in paired]
    feedback_pairs=[]
    used=set()
    for row in rows:
        d=row.get('acceleration_tracking') or {}
        stamp=d.get('feedback_stamp_ns')
        if stamp is None or stamp in used or d.get('feedback_ned') is None:continue
        i=bisect.bisect_left(stamps,stamp)
        choices=[j for j in (i-1,i) if 0<=j<len(stamps)]
        if not choices:continue
        j=min(choices,key=lambda j:abs(stamps[j]-stamp))
        if abs(stamps[j]-stamp)>20_000_000:continue
        used.add(stamp)
        feedback_pairs.append((d,truth[j],abs(stamps[j]-stamp)))
    feedback_report=None
    if feedback_pairs:
        delta=np.array([np.array(d['feedback_ned'])-t['acceleration'] for d,t,_ in feedback_pairs])
        feedback_report=dict(unique_samples=len(delta),
            match_max_ms=max(gap for _,_,gap in feedback_pairs)/1e6,
            bias_ned=delta.mean(axis=0).tolist(),rmse_ned=np.sqrt((delta**2).mean(axis=0)).tolist(),
            note='Filtered feedback minus unfiltered truth at IMU sample time; includes filter lag, not sensor bias alone.')
    seconds=(np.array([r['control_stamp_ns'] for r,_ in paired])-paired[0][0]['control_stamp_ns'])/1e9
    def slope(values):
        return np.polyfit(seconds,values,1)[0].tolist() if np.ptp(seconds)>0 else None
    crossing=approach.result().get('crossing_ns')
    takeover_ns=rows[0]['control_stamp_ns']
    first_approach_seconds=None if crossing is None else (crossing-takeover_ns)/1e9
    approach_result=approach.result()
    sampled=(approach_result.get('sampled_minimum') or {}).get('range_m')
    interpolated=(approach_result.get('interpolated_minimum') or {}).get('range_m')
    miss_estimator=('linear_relative_position_chord' if interpolated is not None else
                    'sampled' if sampled is not None else None)
    status_path=directory/'status.jsonl'
    tracking_states=None
    if status_path.exists():
        states=[json.loads(line).get('state') for line in status_path.read_text().splitlines()
                if line.strip()]
        tracking_states={state: states.count(state) for state in sorted(set(states)) if state}
    first=np.array([r['control_stamp_ns'] for r,_ in paired]) <= (crossing or rows[-1]['control_stamp_ns'])
    first_window=dict(samples=int(first.sum()),
        rmse_ned=np.sqrt(np.mean(error[first]**2,axis=0)).tolist(),
        vector_rmse=float(np.sqrt(np.mean(np.sum(error[first]**2,axis=1)))),
        mean_correction_norm=float(np.mean(np.linalg.norm(sent[first]-reference[first],axis=1))),
        limited_fraction=float(np.mean([np.linalg.norm(d.get('antiwindup',[0.,0.,0.]))>1e-5
            for d,keep in zip(tracking,first) if keep])),
        actual_loss_fraction=float(np.mean([r['actual_loss'] for (r,_),keep in zip(paired,first) if keep])))
    return dict(directory=str(directory),algorithm=rows[0]['method'],sample_pairs=len(paired),
        truth_pair_fraction=len(paired)/len(rows),
        takeover_ns=takeover_ns, simulation_start_ns=rows[0]['control_stamp_ns'],
        simulation_end_ns=rows[-1]['control_stamp_ns'],
        truth_match_max_ms=20, rmse_ned=np.sqrt(np.mean(error**2,axis=0)).tolist(),
        error_trend_ned_m_s3=slope(error),correction_trend_ned_m_s3=slope(sent-reference),
        feedback_truth_at_sample=feedback_report,
        first_approach_window=first_window,
        first_approach_seconds=first_approach_seconds,
        miss_sampled_m=sampled, miss_interpolated_m=interpolated,
        miss_estimator=miss_estimator, tracking_states=tracking_states,
        limit_reason_fractions={reason:float(np.mean([reason in d.get('limit_reasons',[]) for d in tracking]))
            for reason in sorted({reason for d in tracking for reason in d.get('limit_reasons',[])})},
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
