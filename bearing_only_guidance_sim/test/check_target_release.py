#!/usr/bin/env python3
"""Unarmed release-gate integration check; never sends an arm command."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import TruthSnapshot
from px4_msgs.msg import VehicleControlMode
from std_msgs.msg import Bool


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--vehicle-config', type=Path, default=Path(__file__).resolve().parents[1]/'config/custom_drone.yaml')
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='184', GZ_PARTITION='target_release_check', ROS_LOG_DIR=str(out/'ros'))
    rclpy.init()
    node = rclpy.create_node('target_release_check')
    rows, modes = [], []
    def receive(msg):
        if not msg.target_drone_valid:
            return
        target = msg.target_drone
        rows.append(dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                         run_id=msg.run_id, epoch=msg.epoch,
                         p=[getattr(target.pose.position, a) for a in 'xyz'],
                         v=[getattr(target.twist.linear, a) for a in 'xyz']))
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', receive, 10)
    node.create_subscription(VehicleControlMode, '/fmu/out/vehicle_control_mode',
                             lambda msg: modes.append(bool(msg.flag_armed)), qos_profile_sensor_data)
    pub = node.create_publisher(Bool, '/sim/target/release', 10)
    command = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py',
               'world:=default', 'enable_guidance:=false', 'data_dir:='+str(out/'sessions'),
               'target_release_gate:=true', 'enable_gui:=false', 'enable_qgc:=false',
               'enable_bridge:=false', 'enable_camera:=false']
    target_config = out / 'target.yaml'
    target_config.write_text(json.dumps({'motion': {'mode': 'straight', 'straight': {
        'start': {'x': 200, 'y': 0, 'z': 50}, 'heading_deg': 270,
        'distance_m': 400, 'speed_mps': 10,
    }}}))
    command += ['target_config:=' + str(target_config),
                'vehicle_performance_config:=' + str(args.vehicle_config.resolve())]
    (out/'vehicle.yaml').write_bytes(args.vehicle_config.read_bytes())
    (out/'command.json').write_text(json.dumps(command, indent=2)+'\n')
    result = dict(acceptance_passed=False)
    log = (out/'launch.log').open('w')
    proc = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
    def wait(predicate, timeout=15):
        end = time.monotonic()+timeout
        while not predicate():
            if proc.poll() is not None:
                raise RuntimeError('launch exited')
            if any(modes):
                raise RuntimeError('unexpected armed state; no arm command was sent')
            if time.monotonic() >= end:
                raise RuntimeError('wall-clock timeout')
            rclpy.spin_once(node, timeout_sec=.05)
    try:
        wait(lambda: rows and modes, 120)
        begin = len(rows)-1
        wait(lambda: rows[-1]['stamp_ns']-rows[begin]['stamp_ns'] >= 10**9)
        held = rows[begin:]
        assert all(math.dist(r['p'], [0, 200, -50]) <= .01 and math.hypot(*r['v']) <= .01 for r in held), 'target not held'
        stamp = rows[-1]['stamp_ns']
        pub.publish(Bool(data=True))
        wait(lambda: len([r for r in rows if r['stamp_ns'] > stamp and abs(math.hypot(*r['v'])-10) <= .2]) >= 3)
        assert rows[-1]['stamp_ns']-stamp <= 2*10**9, 'release too late'
        before = rows[-1]
        pub.publish(Bool(data=True))
        wait(lambda: rows[-1]['stamp_ns']-before['stamp_ns'] >= 10**9)
        after = rows[-1]
        dt = (after['stamp_ns']-before['stamp_ns'])/1e9
        assert math.dist(after['p'], [p+v*dt for p, v in zip(before['p'], before['v'])]) <= .1, 'repeated release reset motion'
        assert all(b['stamp_ns'] > a['stamp_ns'] for a, b in zip(rows, rows[1:])), 'nonmonotonic truth'
        assert len({(r['run_id'], r['epoch']) for r in rows}) == 1, 'segment changed'
        assert modes and not any(modes), 'unarmed evidence missing'
        result['checks_passed'] = True
    except Exception as exc:
        result['error'] = str(exc)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            result['cleanup_error'] = 'shutdown timeout'
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=10)
        result['launch_returncode'] = proc.returncode
        result['acceptance_passed'] = bool(result.get('checks_passed') and proc.returncode == 0 and not result.get('cleanup_error'))
        (out/'truth.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        (out/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown(); log.close()
    print(json.dumps(result))
    return 0 if result['acceptance_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
