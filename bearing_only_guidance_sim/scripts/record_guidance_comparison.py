#!/usr/bin/env python3
"""Read-only manually entered PX4 trial recorder; never arms or changes mode."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from std_msgs.msg import String
from bearing_only_guidance_msgs.msg import GuidanceStatus, LosEstimate, TruthSnapshot
from first_approach import FirstApproach
from archive_performance_trial import snapshot_parameters


def finite_json(value):
    """JSON has no NaN; retain invalid fields as null alongside validity flags."""
    if isinstance(value, dict):
        return {k: finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def los_record(msg):
    stamp = lambda t: t.sec*10**9+t.nanosec
    result = dict(stamp_ns=stamp(msg.header.stamp), publish_stamp_ns=stamp(msg.publish_stamp),
                  velocity_stamp_ns=stamp(msg.velocity_stamp), frame_id=msg.header.frame_id)
    for field in ('run_id', 'epoch', 'azimuth', 'elevation', 'azimuth_rate', 'elevation_rate',
                  'los_valid', 'rate_valid', 'velocity_valid', 'status', 'reason'):
        result[field] = getattr(msg, field)
    for field in ('los_ned', 'los_rate_ned', 'velocity_at_observation'):
        result[field] = list(map(float, getattr(msg, field)))
    return finite_json(result)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--wall-timeout',type=float,default=300)
    parser.add_argument('--stop-mode', choices=('10m', 'first-approach'), default='10m')
    parser.add_argument('--target', choices=('target_point', 'target_drone'), default='target_point')
    parser.add_argument('--post-approach-seconds', type=float, default=2.)
    parameters = parser.add_mutually_exclusive_group(required=True)
    parameters.add_argument('--session-dir', type=Path, help='launch log directory containing resolved configuration')
    parameters.add_argument('--parameter-snapshot', type=Path, help='existing parameters/snapshot.json from the trial archiver')
    args=parser.parse_args()
    if not math.isfinite(args.post_approach_seconds) or args.post_approach_seconds < 2:
        parser.error('--post-approach-seconds must be finite and at least 2')
    if not math.isfinite(args.wall_timeout) or args.wall_timeout<=0:
        parser.error('--wall-timeout must be finite and positive')
    output=Path(args.output);output.parent.mkdir(parents=True,exist_ok=True)
    if args.session_dir is not None:
        parameter_path = output.with_suffix(output.suffix+'.parameters')
        parameter_snapshot = snapshot_parameters(args.session_dir, parameter_path)
        parameter_path = parameter_path/'snapshot.json'
    else:
        parameter_path = args.parameter_snapshot.resolve()
        parameter_snapshot = json.loads(parameter_path.read_text())
    if not parameter_snapshot.get('complete'):
        parser.error('session parameter snapshot is incomplete; start a fresh launch session')
    rclpy.init();node=rclpy.create_node('guidance_comparison_recorder')
    start_stamp=None; segment=None; latest_status=None; finished=False; wall_start=time.monotonic()
    summary=dict(parameter_snapshot=str(parameter_path), target=args.target,
                 stop_mode=args.stop_mode, wall_timeout_s=args.wall_timeout,
                 post_approach_sim_s=args.post_approach_seconds, source=None,active_samples=0,stop='wall_timeout',
                 corrections=0,actual_loss=0,solver_failure=0,holding_samples=0,desired_loss=0,nominal_saturation=0,
                 minimum_range_m=None,minimum_actual_margin_px=None,minimum_desired_margin_px=None,
                 maximum_selector_ms=0.,maximum_compute_ms=0.,over_20ms=0)
    approach = FirstApproach(args.post_approach_seconds)
    latest_los = None
    with output.open('x') as stream, output.with_suffix(output.suffix+'.los.jsonl').open('x') as los_stream:
        def truth(msg):
            nonlocal finished
            if args.stop_mode != 'first-approach' or start_stamp is None:
                return
            if not msg.custom_drone_valid or not getattr(msg, args.target+'_valid'):
                summary['truth_missing_samples'] = summary.get('truth_missing_samples', 0)+1
                return
            own, target = msg.custom_drone, getattr(msg, args.target)
            position = [getattr(target.pose.position, a)-getattr(own.pose.position, a) for a in 'xyz']
            velocity = [getattr(target.twist.linear, a)-getattr(own.twist.linear, a) for a in 'xyz']
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            try:
                if approach.update(stamp, position, velocity, (msg.run_id, msg.epoch)):
                    summary['stop'] = 'first_approach_plus_post_window'
                    finished = True
            except ValueError as exc:
                summary['stop'] = str(exc)
                finished = True
        def estimate(msg):
            nonlocal latest_los
            latest_los = los_record(msg)
            los_stream.write(json.dumps(latest_los, allow_nan=False)+'\n')
            los_stream.flush()
        def status(msg):
            nonlocal latest_status,finished
            latest_status=dict(ready=msg.ready,offboard_active=msg.offboard_active,
                               setpoint_published=msg.setpoint_published,reason=msg.reason)
            if start_stamp is not None and (not msg.offboard_active or msg.state == 'fault'):
                summary['stop']='gate_lost: '+msg.reason
                finished=True
        def sample(msg):
            nonlocal start_stamp,segment,finished
            value=json.loads(msg.data)
            summary['source'] = value['source']
            summary['command_mode'] = value.get('command_mode', 'acceleration')
            value['gate']=latest_status
            value['los_estimate']=latest_los if (value['method'].endswith('_los') or value['source']=='los_estimate') else None
            stream.write(json.dumps(value,allow_nan=False)+'\n');stream.flush()
            if not latest_status or not latest_status['offboard_active']:
                return
            current_segment=(value['run_id'],value['epoch'])
            if start_stamp is None:
                start_stamp=value['stamp_ns'];segment=current_segment
                summary.update(run_id=segment[0],epoch=segment[1],method=value['method'],mode=value['mode'],active_start_ns=start_stamp)
            if segment!=current_segment:
                summary['stop']='segment_changed';finished=True;return
            elapsed=(value['stamp_ns']-start_stamp)/1e9
            summary['elapsed_sim_s']=elapsed
            summary['active_samples']+=1
            summary['corrections']+=value['corrected']
            summary['solver_failure']+=value['solver_failure']
            summary['holding_samples']+=value['state']=='holding'
            summary['nominal_saturation']+=value['nominal_at_accel_limit']
            if value['range_m'] is not None:
                summary['minimum_range_m']=min(summary['minimum_range_m'] or math.inf,value['range_m'])
            for kind in ('actual','desired'):
                projection=value[kind]
                if projection is None:continue
                summary[kind+'_loss']+=not projection['visible']
                if projection.get('margin_px') is not None:
                    name='minimum_'+kind+'_margin_px'; margin=min(projection['margin_px'])
                    summary[name]=margin if summary[name] is None else min(summary[name],margin)
            summary['maximum_selector_ms']=max(summary['maximum_selector_ms'],value['elapsed_ms'])
            summary['maximum_compute_ms']=max(summary['maximum_compute_ms'],value['cycle_compute_ms'])
            summary['over_20ms']+=value['cycle_compute_ms']>20
            if args.stop_mode == '10m' and value['range_m'] is not None and value['range_m']<=10:summary['stop']='10m';finished=True
            elif elapsed>=120:summary['stop']='120s';finished=True
        node.create_subscription(TruthSnapshot,'/sim/truth/snapshot',truth,10)
        node.create_subscription(LosEstimate,'/sim/guidance/los_estimate',estimate,10)
        node.create_subscription(String,'/sim/guidance/constraints',sample,10)
        node.create_subscription(GuidanceStatus,'/sim/guidance/status',status,10)
        try:
            while not finished and time.monotonic()-wall_start<args.wall_timeout:
                rclpy.spin_once(node,timeout_sec=.1)
        except KeyboardInterrupt:summary['stop']='interrupted'
    node.destroy_node();rclpy.shutdown()
    summary['first_approach'] = approach.result()
    output.with_suffix(output.suffix+'.summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(f'Recorded {output}; evaluation ended={finished}; no vehicle command sent')


if __name__=='__main__':main()
