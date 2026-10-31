#!/usr/bin/env python3
"""Keep flight acceleration coupled; decouple for accepted Land/Return modes."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import ManualControlSetpoint, VehicleStatus
from std_msgs.msg import Bool


# Controller tuning gains are initial values, not fixed actuator mappings.
TUNABLE_PARAMETERS = frozenset(f'MC_{axis}RATE_K' for axis in ('ROLL', 'PITCH', 'YAW'))


def read_parameters(binary, requested):
    actual = {}
    for name, expected in requested.items():
        result = subprocess.run([str(binary), 'show', '-q', name], capture_output=True,
                                text=True, timeout=2, check=True)
        actual[name] = float(result.stdout.strip())
        if not math.isfinite(actual[name]):
            raise ValueError(f'Invalid PX4 parameter: {name}={actual[name]}')
        if name not in TUNABLE_PARAMETERS and abs(actual[name]-float(expected)) > 1e-4:
            raise ValueError(f'PX4 mapping changed: {name}={actual[name]}, expected {expected}')
    return actual


def decoupling_for_mode(nav_state):
    return int(nav_state in (
        VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
        VehicleStatus.NAVIGATION_STATE_AUTO_RTL,
        VehicleStatus.NAVIGATION_STATE_AUTO_PRECLAND))


def coupled_mapping_ready(desired, readback, elapsed_ns):
    return desired == 0 and readback == 0 and elapsed_ns >= 1_200_000_000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-param', required=True)
    parser.add_argument('--log-dir', required=True)
    args = parser.parse_args()
    directory = Path(args.log_dir)
    requested = json.loads((directory / 'px4_parameters.requested.json').read_text())
    rclpy.init()
    node = rclpy.create_node('px4_mapping_monitor', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    publisher = node.create_publisher(Bool, '/sim/px4/offboard_mapping_ready', 10)
    status = None
    status_ns = 0
    desired = None
    verified = None
    changed_ns = None
    next_read_ns = 0
    def vehicle_status(msg):
        nonlocal status, status_ns
        status = msg
        status_ns = node.get_clock().now().nanoseconds
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', vehicle_status,
                             qos_profile_sensor_data)
    joystick_seen = False
    def manual(msg):
        nonlocal joystick_seen
        if msg.valid:
            joystick_seen = True
    node.create_subscription(ManualControlSetpoint, '/fmu/out/manual_control_setpoint', manual,
                             qos_profile_sensor_data)
    def mapping():
        nonlocal desired, verified, changed_ns, next_read_ns
        now = node.get_clock().now().nanoseconds
        if status is None:
            publisher.publish(Bool(data=False))
            return
        status_fresh = 0 <= now-status_ns <= 2_000_000_000
        # Missing mode evidence must not invent a Land/Return transition.
        target = decoupling_for_mode(status.nav_state) if status_fresh else desired
        if target is None:
            publisher.publish(Bool(data=False))
            return
        if target != desired:
            publisher.publish(Bool(data=False))
            subprocess.run([args.px4_param, 'set', 'MPC_ACC_DECOUPLE', str(target)],
                           check=True, capture_output=True, timeout=2)
            desired, verified, changed_ns, next_read_ns = target, None, now, now
        if now >= next_read_ns:
            verified = read_parameters(args.px4_param, {'MPC_ACC_DECOUPLE': desired})['MPC_ACC_DECOUPLE']
            next_read_ns = now+500_000_000
            with (directory/'px4_acceleration_mapping.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(sim_ns=now, nav_state=status.nav_state,
                    requested=desired, readback=verified, status_fresh=status_fresh))+'\n')
        # mc_pos_control consumes parameter_update with a 1 s simulation-time interval.
        # Prepare during manual/Hold flight, rather than after Offboard entry.
        ready = status_fresh and coupled_mapping_ready(desired, verified, now-changed_ns)
        publisher.publish(Bool(data=ready))
    node.create_timer(.1, mapping)
    def check():
        if joystick_seen and desired is not None:
            expected = dict(requested, MPC_ACC_DECOUPLE=desired)
            actual = read_parameters(args.px4_param, expected)
            (directory / 'px4_parameters.after_joystick.json').write_text(json.dumps(
                dict(wall_time=time.time(), actual=actual, joystick_seen=True,
                     tuning_changes={name: dict(initial=float(requested[name]), actual=actual[name])
                                     for name in TUNABLE_PARAMETERS & requested.keys()
                                     if abs(actual[name]-float(requested[name])) > 1e-4}), indent=2))
    node.create_timer(2., check)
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
