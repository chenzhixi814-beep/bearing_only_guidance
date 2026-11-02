#!/usr/bin/env python3
"""Keep flight acceleration coupled; decouple for accepted Land/Return modes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import subprocess
import time
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import SingleThreadedExecutor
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


# A read starts every 0.5 simulation seconds and each PX4 CLI call times out
# after 2 wall seconds. Never keep advertising an indefinitely cached readback.
VERIFICATION_MAX_AGE_NS = 2_000_000_000


def install_monitor(node, binary, directory, requested):
    """Keep ROS callbacks free of I/O; at most one background job per check."""
    heartbeat_group = MutuallyExclusiveCallbackGroup()
    workers = ThreadPoolExecutor(max_workers=2, thread_name_prefix="px4_mapping_io")
    pending = {"mapping": None, "audit": None}
    lock = threading.Lock()
    fault = False
    status = None
    status_ns = 0
    desired = None
    generation = 0
    verified = None
    verified_ns = None
    verified_wall_ns = None
    changed_ns = None
    next_read_ns = 0
    joystick_seen = False
    publisher = node.create_publisher(Bool, '/sim/px4/offboard_mapping_ready', 10)

    def guarded(callback):
        def run():
            nonlocal fault
            with lock:
                if fault:
                    return
            try:
                callback()
            except Exception:
                with lock:
                    fault = True
                    publisher.publish(Bool(data=False))
                raise
        return run

    def vehicle_status(msg):
        nonlocal status, status_ns, desired, generation, verified, changed_ns
        now = node.get_clock().now().nanoseconds
        target = decoupling_for_mode(msg.nav_state)
        with lock:
            if target != desired or now < status_ns:
                generation += 1
                desired, verified, changed_ns = target, None, None
                # Invalidate before a pending read can commit an old result.
                publisher.publish(Bool(data=False))
            status, status_ns = msg, now

    def manual(msg):
        nonlocal joystick_seen
        if msg.valid:
            with lock:
                joystick_seen = True

    def heartbeat():
        with lock:
            now = node.get_clock().now().nanoseconds
            wall_ns = time.monotonic_ns()
            status_fresh = status is not None and 0 <= now-status_ns <= 2_000_000_000
            read_fresh = (verified_ns is not None and verified_wall_ns is not None
                          and 0 <= now-verified_ns <= VERIFICATION_MAX_AGE_NS
                          and 0 <= wall_ns-verified_wall_ns <= VERIFICATION_MAX_AGE_NS)
            ready = (not fault and status_fresh and read_fresh and changed_ns is not None
                     and coupled_mapping_ready(desired, verified, now-changed_ns))
            publisher.publish(Bool(data=bool(ready)))

    def mapping():
        nonlocal verified, verified_ns, verified_wall_ns, changed_ns, next_read_ns
        now = node.get_clock().now().nanoseconds
        with lock:
            if status is None or not 0 <= now-status_ns <= 2_000_000_000:
                return
            target, version, nav_state = desired, generation, status.nav_state
            needs_set = changed_ns is None
            if not needs_set and now < next_read_ns:
                return
        if needs_set:
            subprocess.run([binary, 'set', 'MPC_ACC_DECOUPLE', str(target)],
                           check=True, capture_output=True, timeout=2)
            completed_ns = node.get_clock().now().nanoseconds
            with lock:
                if fault or generation != version:
                    return
                changed_ns = completed_ns
        # Timestamp the start, not completion: a slow result cannot refresh its own age.
        read_ns = node.get_clock().now().nanoseconds
        read_wall_ns = time.monotonic_ns()
        readback = read_parameters(binary, {'MPC_ACC_DECOUPLE': target})['MPC_ACC_DECOUPLE']
        completed_ns = node.get_clock().now().nanoseconds
        read_wall_s = (time.monotonic_ns()-read_wall_ns)/1e9
        with lock:
            if fault or generation != version:
                return
            verified, verified_ns, verified_wall_ns = readback, read_ns, read_wall_ns
            next_read_ns = read_ns+500_000_000
        # File and subprocess I/O never hold the shared state lock.
        with (directory/'px4_acceleration_mapping.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(sim_ns=now, nav_state=nav_state,
                requested=target, readback=readback, status_fresh=True,
                completed_sim_ns=completed_ns, read_wall_s=read_wall_s))+'\n')

    def check():
        with lock:
            enabled = joystick_seen and desired is not None
        if enabled:
            expected = {name: value for name, value in requested.items()
                        if name != 'MPC_ACC_DECOUPLE'}
            actual = read_parameters(binary, expected)
            (directory / 'px4_parameters.after_joystick.json').write_text(json.dumps(
                dict(wall_time=time.time(), actual=actual, joystick_seen=True,
                     tuning_changes={name: dict(initial=float(requested[name]), actual=actual[name])
                                     for name in TUNABLE_PARAMETERS & requested.keys()
                                     if abs(actual[name]-float(requested[name])) > 1e-4}), indent=2))

    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', vehicle_status,
                             qos_profile_sensor_data, callback_group=heartbeat_group)
    node.create_subscription(ManualControlSetpoint, '/fmu/out/manual_control_setpoint', manual,
                             qos_profile_sensor_data, callback_group=heartbeat_group)
    heartbeat, mapping, check = map(guarded, (heartbeat, mapping, check))
    def poll():
        # Executed only on the ROS thread. Worker failures reach executor.spin()
        # within one heartbeat tick, including when the fault latch is already set.
        for future in pending.values():
            if future is not None and future.done():
                future.result()

    def pulse():
        poll()
        heartbeat()

    def schedule(name, callback):
        poll()
        with lock:
            if fault:
                return
        future = pending[name]
        if future is None or future.done():
            pending[name] = workers.submit(callback)

    node.create_timer(.1, pulse, callback_group=heartbeat_group)
    node.create_timer(.1, lambda: schedule('mapping', mapping), callback_group=heartbeat_group)
    node.create_timer(2., lambda: schedule('audit', check), callback_group=heartbeat_group)
    return pulse, mapping, check, workers.shutdown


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
    _, _, _, stop_workers = install_monitor(node, args.px4_param, directory, requested)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        stop_workers(wait=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
