#!/usr/bin/env python3
"""Explicit isolated SITL smoke flight: arms, takes off, enters Offboard, then requests landing.

Run only with no other PX4 session. Uses ROS domain 183 and a dedicated GZ partition.
Disables RC requirement and GCS-loss action only in the session rootfs.
--loss-recovery moves the simulated target outside the FOV and back.
"""
import os,sys,time,signal,subprocess,json,math
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import LosEstimate,GuidanceStatus,TruthSnapshot
from px4_msgs.msg import VehicleLocalPosition,VehicleGlobalPosition,VehicleCommand,VehicleControlMode
from std_msgs.msg import String
import argparse

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('method', choices=['pursuit_los','pn_los','pn_truth'])
    parser.add_argument('output', type=Path)
    parser.add_argument('--loss-recovery', action='store_true')
    parser.add_argument('--tracking', choices=['on', 'off'], help='override only acceleration_tracking.enabled for an isolated comparison')
    parser.add_argument('--guidance-config', type=Path, help='explicit trial YAML; copied into the trial archive')
    parser.add_argument('--flight-seconds', type=float, default=5.)
    args=parser.parse_args()
    method=args.method
    loss_recovery=args.loss_recovery
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    os.environ['ROS_DOMAIN_ID']='183';os.environ['GZ_PARTITION']='los_probe_'+method
    os.environ['ROS_LOG_DIR']=str(out/'ros')
    base=Path(__file__).resolve().parents[1]
    config=yaml.safe_load((base/'config/targets.yaml').read_text());config['tracked_target']='target_point';config['targets']['target_point']['position']={'x':60,'y':0,'z':60}
    (out/'targets.yaml').write_text(yaml.safe_dump(config))
    limits=yaml.safe_load((args.guidance_config or base/'config/guidance.yaml').read_text());limits['enable_fov_constraints']=loss_recovery
    if args.tracking is not None:
        limits['acceleration_tracking']['enabled'] = args.tracking == 'on'
    (out/'guidance.yaml').write_text(yaml.safe_dump(limits))
    rclpy.init();node=rclpy.create_node('los_flight_probe',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    samples={k:[] for k in ('estimate','status','local','global','mode','constraints')}
    for kind,topic,key in ((LosEstimate,'/sim/guidance/los_estimate','estimate'),(GuidanceStatus,'/sim/guidance/status','status'),(VehicleLocalPosition,'/fmu/out/vehicle_local_position_v1','local'),(VehicleGlobalPosition,'/fmu/out/vehicle_global_position','global'),(VehicleControlMode,'/fmu/out/vehicle_control_mode','mode'),(String,'/sim/guidance/constraints','constraints')):
        node.create_subscription(kind,topic,samples[key].append,qos_profile_sensor_data)
    truth_samples=[]
    def truth(msg):
        target=msg.target_point
        if not (msg.x500_valid and msg.target_point_valid):return
        truth_samples.append(dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            run_id=msg.run_id, epoch=msg.epoch,
            relative_position=[getattr(target.pose.position,a)-getattr(msg.x500.pose.position,a) for a in 'xyz'],
            relative_velocity=[getattr(target.twist.linear,a)-getattr(msg.x500.twist.linear,a) for a in 'xyz'],
            velocity_ned=[getattr(msg.x500.twist.linear,a) for a in 'xyz'],
            attitude_xyzw=[getattr(msg.x500.pose.orientation,a) for a in 'xyzw'],
            acceleration=[getattr(msg.x500.acceleration.linear,a) for a in 'xyz']))
    node.create_subscription(TruthSnapshot,'/sim/truth/snapshot',truth,10)
    pub=node.create_publisher(VehicleCommand,'/fmu/in/vehicle_command',10)
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    def wait(pred,timeout):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:
            if proc.poll() is not None:raise RuntimeError('launch exited: '+logpath.read_text()[-3000:])
            spin(.1)
        return pred()
    def command(cmd,**params):
        m=VehicleCommand();m.timestamp=node.get_clock().now().nanoseconds//1000;m.command=cmd
        m.target_system=m.source_system=1;m.target_component=m.source_component=1;m.from_external=True
        for key,value in params.items():setattr(m,key,float(value))
        pub.publish(m);spin(.3)
    logpath=out/'launch.log';log=logpath.open('w')
    proc=subprocess.Popen(['ros2','launch','bearing_only_guidance_sim','sitl.launch.py','world:=default','enable_gui:=false','enable_qgc:=false','enable_bridge:=false','enable_camera:=false','enable_guidance:=true','guidance_method:='+method,'target_config:='+str(out/'targets.yaml'),'guidance_config:='+str(out/'guidance.yaml')],stdout=log,stderr=log,start_new_session=True)
    report={'method':method,'closed_loop':False, 'tracking_override':args.tracking, 'flight_seconds':args.flight_seconds}
    try:
        assert wait(lambda: samples['status'] and samples['status'][-1].ready and (method.endswith('_truth') or (samples['estimate'] and samples['estimate'][-1].rate_valid)),100), 'no ready estimator'
        print('READY',method,flush=True)
        report.update(ready=True,valid_estimates=sum(m.rate_valid for m in samples['estimate']))
        # Only this isolated SITL session is modified; do not require a physical RC source.
        param=os.environ.get('PX4_PARAM', str(Path.home()/'Projects/PX4-Autopilot/build/px4_sitl_default/bin/px4-param'))
        subprocess.run([param,'set','COM_RC_IN_MODE','4'],check=True,stdout=subprocess.DEVNULL)
        subprocess.run([param,'set','NAV_DLL_ACT','0'],check=True,stdout=subprocess.DEVNULL)
        spin(2)
        command(400,param1=1)
        assert wait(lambda:samples['mode'] and samples['mode'][-1].flag_armed,8),'arming failed'
        assert wait(lambda:len(samples['global'])>0,5),'no global position'
        command(22,param4=math.nan,param5=math.nan,param6=math.nan,param7=samples['global'][-1].alt+10.)
        assert wait(lambda:samples['local'] and samples['local'][-1].z < -8,20),'takeoff failed'
        print('AIRBORNE',method,flush=True)
        command(176,param1=1,param2=6)
        assert wait(lambda:samples['status'] and samples['status'][-1].state=='tracking',8),'tracking failed'
        if loss_recovery:
            def move(x):
                result=subprocess.run(['gz','service','-s','/world/default/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','3000','--req',f'name: \"target_point\", position: {{x: {x}, y: 0, z: 60}}'],capture_output=True,text=True,check=True)
                assert 'true' in result.stdout, result.stdout
            move(-60)
            assert wait(lambda:samples['status'][-1].state=='holding',5), 'no hold on target loss'
            spin(1)
            move(60)
            assert wait(lambda:samples['status'][-1].state=='tracking',8), 'no automatic recovery'
            report['loss_recovery']=True
        start=node.get_clock().now().nanoseconds;z0=samples['local'][-1].z
        assert wait(lambda:node.get_clock().now().nanoseconds-start>=args.flight_seconds*1e9,max(15.,args.flight_seconds*3))
        active=[s for s in samples['status'] if s.setpoint_published]
        report.update(closed_loop=True,tracking_samples=sum(s.state=='tracking' for s in active),holding_samples=sum(s.state=='holding' for s in active),faults=[s.reason for s in samples['status'] if s.offboard_active and s.state=='fault'],z_start=z0,z_end=samples['local'][-1].z,velocity_end=[samples['local'][-1].vx,samples['local'][-1].vy,samples['local'][-1].vz])
        command(21)
        spin(2)
    except Exception as exc:
        report['error']=str(exc)
        report['last_status']=[(m.state,m.reason) for m in samples['status'][-5:]]
    finally:
        report['test_parameter_overrides'] = {'COM_RC_IN_MODE': 4, 'NAV_DLL_ACT': 0}
        report['state_transitions'] = []
        for m in samples['status']:
            if not report['state_transitions'] or m.state != report['state_transitions'][-1]['state']:
                report['state_transitions'].append(dict(state=m.state, reason=m.reason,
                    stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec))
        report['estimate_status_counts']={str(code):sum(m.status==code for m in samples['estimate']) for code in range(7)}
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:proc.wait(timeout=20)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        report['launch_returncode']=proc.returncode
        with (out/'truth.jsonl').open('w') as f:
            for m in truth_samples:f.write(json.dumps(m)+'\n')
        (out/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        with (out/'constraints.jsonl').open('w') as f:
            for m in samples['constraints']:f.write(m.data+'\n')
        node.destroy_node();rclpy.shutdown();log.close()
    print(json.dumps(report),flush=True)

    if not report['closed_loop'] or report.get('faults') or report['launch_returncode']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
