#!/usr/bin/env python3
"""Operator-triggered small acceleration steps; no arming or mode commands.

Publish geometry_msgs/Vector3 to /sim/interface_test/command: zero or a single
NED axis at +/-1 or +/-2 m/s^2. Only armed+Offboard publishes trajectories.
The session launch must select this tool instead of the guidance controller.
"""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool
from px4_msgs.msg import VehicleControlMode, VehicleLocalPosition, OffboardControlMode, TrajectorySetpoint
from bearing_only_guidance_msgs.msg import TruthSnapshot


def validate_step(values):
    return (len(values) == 3 and all(v in (-2., -1., 0., 1., 2.) for v in values)
            and sum(v != 0 for v in values) <= 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--require-mapping-ready', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('acceleration_interface_test', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    command = mode = local = previous = None
    mapping_ready = False
    mapping_received = 0.
    def mapping(msg):
        nonlocal mapping_ready, mapping_received
        mapping_ready, mapping_received = msg.data, node.get_clock().now().nanoseconds
    if args.require_mapping_ready:
        node.create_subscription(Bool, '/sim/px4/offboard_mapping_ready', mapping, 10)
    heading = None
    last_publication = None
    hb_pub = node.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
    sp_pub = node.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
    def step(msg):
        nonlocal command
        values = (msg.x, msg.y, msg.z)
        if not validate_step(values):
            node.get_logger().error('Rejected step: use zero or one NED axis at +/-1 or +/-2')
            return
        command = values
        node.get_logger().info(f'Operator selected NED acceleration {values}')
    def control(msg):
        nonlocal mode
        mode = msg
    def position(msg):
        nonlocal local
        local = msg
    node.create_subscription(Vector3, '/sim/interface_test/command', step, 10)
    node.create_subscription(VehicleControlMode, '/fmu/out/vehicle_control_mode', control, qos_profile_sensor_data)
    node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', position, qos_profile_sensor_data)
    with Path(args.output).open('w') as stream:
        def truth(msg):
            nonlocal previous
            t = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            v = tuple(getattr(msg.custom_drone.twist.linear, a) for a in 'xyz')
            if not msg.custom_drone_valid or not all(math.isfinite(x) for x in v):
                previous = None
                return
            if previous and 0 < t-previous[0] <= .1:
                a = [(x-y)/(t-previous[0]) for x,y in zip(v,previous[1])]
                q = msg.custom_drone.pose.orientation
                tilt = math.acos(max(-1., min(1., 1-2*(q.x*q.x+q.y*q.y))))
                active = bool(mode and mode.flag_armed and mode.flag_control_offboard_enabled)
                stream.write(json.dumps(dict(stamp_s=t, command=command, measured_acceleration=a,
                    velocity=v, tilt_rad=tilt, active=active, last_publication=last_publication), allow_nan=False)+'\n')
                stream.flush()
            previous = (t,v)
        node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', truth, 10)
        def cycle():
            nonlocal heading, last_publication
            now = node.get_clock().now().nanoseconds//1000
            if (command is None or mode is None or local is None
                    or not 0 <= now-mode.timestamp <= 600_000
                    or not 0 <= now-local.timestamp_sample <= 100_000
                    or not local.xy_valid or not local.z_valid or not math.isfinite(local.heading)):
                return
            hb = OffboardControlMode(); hb.timestamp = now; hb.acceleration = True
            hb_pub.publish(hb)
            if not (mode.flag_armed and mode.flag_control_offboard_enabled):
                heading = None
                return
            if heading is None:
                heading = local.heading
            sp = TrajectorySetpoint(); sp.timestamp = now
            sp.position = sp.velocity = sp.jerk = [math.nan]*3
            blocked = args.require_mapping_ready and (not mapping_ready or not 0 <= now*1000-mapping_received <= 500_000_000)
            sp.acceleration = [0.]*3 if blocked else list(command)
            sp.yaw = heading; sp.yawspeed = math.nan
            sp_pub.publish(sp)
            last_publication = dict(timestamp_us=now, acceleration=list(command))
        node.create_timer(.02, cycle)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
