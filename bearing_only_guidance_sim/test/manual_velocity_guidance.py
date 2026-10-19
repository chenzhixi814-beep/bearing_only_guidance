#!/usr/bin/env python3
"""Read-only SITL acceptance probe; do not switch modes or arm the vehicle."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import BearingObservation, GuidanceStatus
from geometry_msgs.msg import Vector3Stamped
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=12)
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    rclpy.init(); node=Node('manual_velocity_guidance_probe')
    counts=Counter(); reasons=Counter(); ready=[]; heartbeat_stamps=[]; observations={}; evaluations={}; los={}
    errors=[]
    def stamp(msg): return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    def received(topic,msg):
        counts[topic]+=1
        if topic=='status':
            reasons[msg.reason]+=1
            if msg.ready: ready.append(stamp(msg))
            elif ready: errors.append('readiness interrupted after initial ready')
            if msg.offboard_active or msg.setpoint_published: errors.append('vehicle must remain manual for this probe')
        elif topic=='heartbeat':
            heartbeat_stamps.append(msg.timestamp)
            if not msg.velocity or any((msg.position,msg.acceleration,msg.attitude,msg.body_rate,msg.thrust_and_torque,msg.direct_actuator)):
                errors.append('wrong heartbeat control flags')
        elif topic=='trajectory': errors.append('PX4 trajectory published in manual mode')
        elif topic=='velocity_setpoint':
            if not all(math.isfinite(v) for v in (msg.vector.x,msg.vector.y,msg.vector.z)):
                errors.append('non-finite velocity preview')
        elif topic=='observation':
            observations[stamp(msg)]=(msg.q_alpha,msg.q_beta)
            if not msg.valid or msg.status!=BearingObservation.VALID or not all(math.isfinite(v) for v in (msg.q_alpha,msg.q_beta)):
                errors.append('invalid observation')
        elif topic=='relative': evaluations[stamp(msg)]=(msg.vector.x,msg.vector.y,msg.vector.z)
        elif topic=='los': los[stamp(msg)]=(msg.vector.x,msg.vector.y,msg.vector.z)
    for topic,kind,name in (
        ('/seeker/observation',BearingObservation,'observation'),
        ('/sim/guidance/status',GuidanceStatus,'status'),
        ('/sim/guidance/los_ned',Vector3Stamped,'los'),
        ('/sim/guidance/velocity_setpoint',Vector3Stamped,'velocity_setpoint'),
        ('/sim/evaluation/target_point/relative_position',Vector3Stamped,'relative'),
        ('/fmu/in/offboard_control_mode',OffboardControlMode,'heartbeat'),
        ('/fmu/in/trajectory_setpoint',TrajectorySetpoint,'trajectory')):
        node.create_subscription(kind,topic,lambda msg,name=name:received(name,msg),qos_profile_sensor_data)
    start=time.monotonic()
    while rclpy.ok() and time.monotonic()-start<args.duration:
        rclpy.spin_once(node,timeout_sec=.1)
    shared=sorted(observations.keys() & evaluations.keys() & los.keys())
    angular_errors=[]
    for t in shared:
        p=evaluations[t]; norm=math.hypot(*p)
        angular_errors.append(math.acos(max(-1.,min(1.,sum(a*b/norm for a,b in zip(p,los[t]))))))
        if abs(math.hypot(*los[t])-1)>1e-6: errors.append('LOS not unit length')
    if any(counts[name]<10 for name in ('status','observation','heartbeat','relative','los','velocity_setpoint')): errors.append('insufficient streams')
    if len(ready)<10: errors.append('guidance did not become ready')
    if len(shared)<10: errors.append('insufficient shared acquisition timestamps')
    if any(b-a>40_000 for a,b in zip(heartbeat_stamps,heartbeat_stamps[1:])):
        errors.append('heartbeat gap exceeds 40 ms')
    result={'counts':dict(counts),'reasons':dict(reasons),'ready_cycles':len(ready),
            'shared_sample_timestamps':len(shared),
            'max_los_truth_error_rad':max(angular_errors,default=None),
            'heartbeat_max_interval_sim_us':max((b-a for a,b in zip(heartbeat_stamps,heartbeat_stamps[1:])),default=None),
            'errors':sorted(set(errors))}
    Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    node.destroy_node(); rclpy.shutdown()
    return bool(errors)


if __name__=='__main__':
    raise SystemExit(main())
