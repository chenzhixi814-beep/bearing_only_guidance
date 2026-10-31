#!/usr/bin/env python3
"""Passive landing recorder; sends no commands. Stop with Ctrl+C."""
import argparse
import json
from pathlib import Path
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Bool
from bearing_only_guidance_msgs.msg import TruthSnapshot, GuidanceStatus
from px4_msgs.msg import (VehicleLandDetected, VehicleStatus, VehicleCommandAck,
                          ActuatorMotors, OffboardControlMode, TrajectorySetpoint)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('qgc_landing_recorder')
    streams = []
    for kind, topic in (
        (TruthSnapshot, '/sim/truth/snapshot'),
        (Bool, '/sim/px4/offboard_mapping_ready'),
        (GuidanceStatus, '/sim/guidance/status'),
        (VehicleLandDetected, '/fmu/out/vehicle_land_detected'),
        (VehicleStatus, '/fmu/out/vehicle_status_v4'),
        (VehicleCommandAck, '/fmu/out/vehicle_command_ack_v1'),
        (ActuatorMotors, '/fmu/out/actuator_motors'),
        (OffboardControlMode, '/fmu/in/offboard_control_mode'),
        (TrajectorySetpoint, '/fmu/in/trajectory_setpoint')):
        stream = (args.output/(topic.replace('/', '_').strip('_')+'.jsonl')).open('x')
        streams.append(stream)
        def receive(msg, stream=stream):
            stream.write(json.dumps(dict(wall_ns=time.time_ns(), message=message_to_ordereddict(msg)))+'\n')
            stream.flush()
        node.create_subscription(kind, topic, receive, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for stream in streams:
            stream.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
