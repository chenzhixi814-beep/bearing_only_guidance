"""Isolated ROS domain: delayed rate delivery must preserve original timestamps."""
import os
os.environ['ROS_DOMAIN_ID'] = '185'
import json
from pathlib import Path
import subprocess
import sys
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleAngularVelocity, VehicleRatesSetpoint
from geometry_msgs.msg import Vector3Stamped

rclpy.init()
node = rclpy.create_node('body_rate_delay_probe')
pubs = [node.create_publisher(kind, topic, qos_profile_sensor_data) for kind, topic in (
    (VehicleAngularVelocity, '/fmu/out/vehicle_angular_velocity'),
    (VehicleRatesSetpoint, '/fmu/out/vehicle_rates_setpoint'))]
received = [[], []]
for i, topic in enumerate(('/sim/estimate/custom_drone_0/angular_velocity_frd',
                           '/sim/control/body_rates_setpoint')):
    node.create_subscription(Vector3Stamped, topic, lambda msg, i=i: received[i].append(msg), 10)
process = subprocess.Popen([sys.executable, str(Path(__file__).resolve().parents[1] / 'scripts/plot_samples.py')])
try:
    deadline = time.monotonic()+10
    while not all(p.get_subscription_count() for p in pubs) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    assert all(p.get_subscription_count() for p in pubs)
    feedback = VehicleAngularVelocity(timestamp=2_000_000, timestamp_sample=1_234_567)
    feedback.xyz = [1., -2., 3.]
    target = VehicleRatesSetpoint(timestamp=1_230_000, roll=.5, pitch=-1., yaw=2.)
    time.sleep(.25)
    for pub, msg in zip(pubs, (feedback, target)):
        pub.publish(msg)
    deadline = time.monotonic()+5
    while not all(received) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    assert all(received)
    stamps = [messages[0].header.stamp.sec*1_000_000_000 + messages[0].header.stamp.nanosec for messages in received]
    assert stamps == [1_234_567_000, 1_230_000_000]
    print(json.dumps({'injected_wall_delay_s': .25, 'feedback_sample_ns': stamps[0],
                      'target_generation_ns': stamps[1], 'replaced_by_receipt_time': False}, indent=2))
finally:
    process.terminate()
    process.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
