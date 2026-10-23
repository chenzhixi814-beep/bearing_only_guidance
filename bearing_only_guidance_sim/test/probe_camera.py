#!/usr/bin/env python3
"""Measure camera delivery in wall and simulation time; print machine-readable JSON."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_up import image_valid, info_valid
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--gazebo', action='store_true', help='Also measure the Gazebo source before ROS bridging')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('camera_probe')
    stamps, arrivals, errors, info_stamps = [], [], [], set()
    gz_stamps = []
    if args.gazebo:
        from gz.transport import Node as GzNode
        from gz.msgs.image_pb2 import Image as GzImage
        gz = GzNode()
        gz.subscribe(GzImage, '/sim/camera/up/image_raw',
                     lambda msg: gz_stamps.append(msg.header.stamp.sec*10**9 + msg.header.stamp.nsec))
    def image(msg):
        if not image_valid(msg): errors.append('invalid image')
        stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        arrivals.append(time.monotonic())
    def info(msg):
        if not info_valid(msg): errors.append('invalid calibration')
        info_stamps.add(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
    node.create_subscription(Image, '/sim/camera/up/image_raw', image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/sim/camera/up/camera_info', info, qos_profile_sensor_data)
    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=.1)
    gaps = [b-a for a, b in zip(stamps, stamps[1:])]
    sim_span = (stamps[-1]-stamps[0])/1e9 if len(stamps)>1 else 0
    wall_span = arrivals[-1]-arrivals[0] if len(arrivals)>1 else 0
    result = dict(images=len(stamps), errors=errors[:10],
                  matched_info=sum(t in info_stamps for t in stamps),
                  sim_hz=(len(stamps)-1)/sim_span if sim_span else 0,
                  wall_hz=(len(stamps)-1)/wall_span if wall_span else 0,
                  real_time_factor=sim_span/wall_span if wall_span else 0,
                  intervals_ns=dict(Counter(gaps)),
                  missing_20ms_slots=sum(max(0, round(t/20_000_000)-1) for t in gaps),
                  non_increasing=sum(t<=0 for t in gaps))
    result['configured_hz'] = 50
    if len(gz_stamps) > 1:
        result['gazebo_sim_hz'] = (len(gz_stamps)-1)/((gz_stamps[-1]-gz_stamps[0])/1e9)
        result['gazebo_intervals_ns'] = dict(Counter(b-a for a, b in zip(gz_stamps, gz_stamps[1:])))
    output=json.dumps(result, indent=2)
    print(output)
    if args.output: args.output.write_text(output+'\n')
    node.destroy_node()
    rclpy.shutdown()
    return int(not stamps or bool(errors) or any(t<=0 for t in gaps))

if __name__ == '__main__':
    raise SystemExit(main())
