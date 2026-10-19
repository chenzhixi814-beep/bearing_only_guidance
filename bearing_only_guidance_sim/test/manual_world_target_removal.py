#!/usr/bin/env python3
"""Destructive target-deletion probe for a dedicated, unarmed test SITL only."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from bearing_only_guidance_msgs.msg import TruthSnapshot, BearingObservation, GuidanceStatus
from px4_msgs.msg import OffboardControlMode, VehicleControlMode
from gz.transport import Node as GzNode
from gz.msgs.entity_pb2 import Entity
from gz.msgs.boolean_pb2 import Boolean


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',default='default')
    parser.add_argument('--output',required=True)
    args=parser.parse_args()
    rclpy.init(); node=Node('world_target_removal_probe'); transport=GzNode()
    samples=[]; clocks=[]; observations=[]; statuses=[]; heartbeats=[]; modes=[]
    for typ,topic,items in (
        (Clock,'/clock',clocks),(TruthSnapshot,'/sim/truth/snapshot',samples),
        (BearingObservation,'/seeker/observation',observations),
        (GuidanceStatus,'/sim/guidance/status',statuses),
        (OffboardControlMode,'/fmu/in/offboard_control_mode',heartbeats),
        (VehicleControlMode,'/fmu/out/vehicle_control_mode',modes)):
        node.create_subscription(typ,topic,items.append,qos_profile_sensor_data)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    def clock_ns(c):return c.clock.sec*10**9+c.clock.nanosec
    result={}
    try:
        spin(2)
        assert modes and not modes[-1].flag_armed, 'Use a dedicated unarmed SITL'
        assert samples and all((samples[-1].x500_valid,samples[-1].target_point_valid,samples[-1].target_drone_valid))
        for name in ('target_drone','target_point'):
            request=Entity(name=name,type=Entity.MODEL)
            sent,reply=transport.request(f'/world/{args.world}/remove',request,Entity,Boolean,2000)
            assert sent and reply.data
            spin(.8)  # Drain pre-deletion DDS queues and the old control mode interval.
            for items in (samples,clocks,observations,statuses,heartbeats):items.clear()
            spin(2)
            assert samples and samples[-1].x500_valid
            assert not getattr(samples[-1],name+'_valid')
            assert clocks and clock_ns(clocks[-1])>clock_ns(clocks[0])
            assert node.count_publishers('/clock')==1
            assert statuses and observations
            if name=='target_drone':
                assert samples[-1].target_point_valid and all(o.valid for o in observations)
                assert all(s.ready for s in statuses) and heartbeats
            else:
                assert not any(o.valid for o in observations)
                assert not any(s.ready or s.setpoint_published for s in statuses)
                assert not heartbeats
            result[name]={'snapshots':len(samples),'clock_ticks':len(clocks),
                          'x500_valid':samples[-1].x500_valid,
                          'target_point_valid':samples[-1].target_point_valid,
                          'target_drone_valid':samples[-1].target_drone_valid,
                          'seeker_valid':observations[-1].valid,
                          'guidance_ready':statuses[-1].ready,'heartbeats':len(heartbeats)}
        result['ok']=True
    finally:
        Path(args.output).write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
