#!/usr/bin/env python3
"""Read-only manually entered PX4 trial recorder; never arms or changes mode."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from std_msgs.msg import String
from bearing_only_guidance_msgs.msg import GuidanceStatus


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--wall-timeout',type=float,default=300)
    args=parser.parse_args()
    if not math.isfinite(args.wall_timeout) or args.wall_timeout<=0:
        parser.error('--wall-timeout must be finite and positive')
    rclpy.init();node=rclpy.create_node('guidance_comparison_recorder')
    output=Path(args.output);output.parent.mkdir(parents=True,exist_ok=True)
    start_stamp=None; segment=None; latest_status=None; finished=False; wall_start=time.monotonic()
    summary=dict(source='synchronous_gazebo_truth',active_samples=0,stop='wall_timeout',
                 corrections=0,actual_loss=0,solver_failure=0,holding_samples=0,desired_loss=0,nominal_saturation=0,
                 minimum_range_m=None,minimum_actual_margin_px=None,minimum_desired_margin_px=None,
                 maximum_selector_ms=0.,maximum_compute_ms=0.,over_20ms=0)
    with output.open('w') as stream:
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
            value['gate']=latest_status
            stream.write(json.dumps(value,allow_nan=False)+'\n');stream.flush()
            if not latest_status or not latest_status['offboard_active']:
                return
            current_segment=(value['run_id'],value['epoch'])
            if start_stamp is None:
                start_stamp=value['stamp_ns'];segment=current_segment
                summary.update(run_id=segment[0],epoch=segment[1],method=value['method'],mode=value['mode'])
            if segment!=current_segment:
                summary['stop']='segment_changed';finished=True;return
            elapsed=(value['stamp_ns']-start_stamp)/1e9
            summary['elapsed_sim_s']=elapsed
            summary['active_samples']+=1
            summary['corrections']+=value['corrected']
            summary['solver_failure']+=value['solver_failure']
            summary['holding_samples']+=value['state']=='holding'
            summary['nominal_saturation']+=value['nominal_at_accel_limit']
            summary['minimum_range_m']=min(summary['minimum_range_m'] or math.inf,value['range_m'])
            for kind in ('actual','desired'):
                projection=value[kind]
                if projection is None:continue
                summary[kind+'_loss']+=not projection['visible']
                if projection['margin_px'] is not None:
                    name='minimum_'+kind+'_margin_px'; margin=min(projection['margin_px'])
                    summary[name]=margin if summary[name] is None else min(summary[name],margin)
            summary['maximum_selector_ms']=max(summary['maximum_selector_ms'],value['elapsed_ms'])
            summary['maximum_compute_ms']=max(summary['maximum_compute_ms'],value['cycle_compute_ms'])
            summary['over_20ms']+=value['cycle_compute_ms']>20
            if value['range_m']<=10:summary['stop']='10m';finished=True
            elif elapsed>=120:summary['stop']='120s';finished=True
        node.create_subscription(String,'/sim/guidance/constraints',sample,10)
        node.create_subscription(GuidanceStatus,'/sim/guidance/status',status,10)
        try:
            while not finished and time.monotonic()-wall_start<args.wall_timeout:
                rclpy.spin_once(node,timeout_sec=.1)
        except KeyboardInterrupt:summary['stop']='interrupted'
    node.destroy_node();rclpy.shutdown()
    output.with_suffix(output.suffix+'.summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(f'Recorded {output}; evaluation ended={finished}; no vehicle command sent')


if __name__=='__main__':main()
