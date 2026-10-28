#!/usr/bin/env python3
"""Read live PX4 parameters after valid joystick input; never change parameters."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import ManualControlSetpoint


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-param', required=True)
    parser.add_argument('--log-dir', required=True)
    args = parser.parse_args()
    directory = Path(args.log_dir)
    requested = json.loads((directory / 'px4_parameters.requested.json').read_text())
    rclpy.init()
    node = rclpy.create_node('px4_mapping_monitor')
    joystick_seen = False
    def manual(msg):
        nonlocal joystick_seen
        if msg.valid:
            joystick_seen = True
    node.create_subscription(ManualControlSetpoint, '/fmu/out/manual_control_setpoint', manual,
                             qos_profile_sensor_data)
    def check():
        if joystick_seen:
            actual = read_parameters(args.px4_param, requested)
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
