#!/usr/bin/env python3
"""Run against a stationary live SITL; verify clock domain, rates and pause."""
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from gz.transport import Node as GzNode
from gz.msgs.world_control_pb2 import WorldControl
from gz.msgs.physics_pb2 import Physics
from gz.msgs.boolean_pb2 import Boolean
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from plot_samples import OUTPUT_TYPES

rclpy.init()
node = rclpy.create_node('plot_time_acceptance')
gz = GzNode()
samples = {topic: [] for topic in OUTPUT_TYPES}
clocks = []
def stamp(msg): return msg.sec * 10**9 + msg.nanosec
for topic, kind in OUTPUT_TYPES.items():
    node.create_subscription(kind, topic, lambda msg, topic=topic: samples[topic].append(stamp(msg.header.stamp)), 1000)
node.create_subscription(Clock, '/clock', lambda msg: clocks.append(stamp(msg.clock)), qos_profile_sensor_data)
def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.01)
def request(service, msg, kind):
    ok, response = gz.request('/world/baylands/'+service, msg, kind, Boolean, 2000)
    assert ok and response.data
report = {}
try:
    for rate in [.5, 1., 2.]:
        request('set_physics', Physics(real_time_factor=rate), Physics)
        spin(2)
        start = clocks[-1]; wall = time.monotonic(); spin(3)
        measured = (clocks[-1]-start)/1e9/(time.monotonic()-wall)
        assert .7*rate < measured < 1.3*rate, (rate, measured)
        for topic, values in samples.items():
            assert values and 0 < values[-1] < 10**14, topic
            assert abs(clocks[-1]-values[-1]) < 1_000_000_000, (topic, clocks[-1], values[-1])
        report[str(rate)] = {'measured_rate': measured, 'clock_ns': clocks[-1], 'sample_ns': {k:v[-1] for k,v in samples.items()}}
    request('control', WorldControl(pause=True), WorldControl); spin(1)
    start = clocks[-1]; spin(2)
    assert clocks[-1] == start
    report['pause'] = 'clock held for 2 seconds'
    request('control', WorldControl(pause=False), WorldControl); spin(2)
    assert clocks[-1] > start
    report['resume'] = 'clock and output samples resumed'
    print(json.dumps(report, indent=2))
finally:
    request('control', WorldControl(pause=False), WorldControl)
    request('set_physics', Physics(real_time_factor=1.), Physics)
    node.destroy_node(); rclpy.shutdown()
