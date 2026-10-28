#!/usr/bin/env python3
"""Isolated SITL hover and small acceleration-step probe; explicitly arms SITL.

No guidance publisher. Does not tune PID. Archives failed trials too.
"""
import argparse
from datetime import datetime, timezone
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (VehicleCommand, VehicleLocalPosition, VehicleGlobalPosition,
                          VehicleControlMode, VehicleAttitude, VehicleAttitudeSetpoint,
                          OffboardControlMode, TrajectorySetpoint)
from bearing_only_guidance_msgs.msg import TruthSnapshot
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.optimize import least_squares


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('/home/lazzzy/Projects/ros2_ws/experiment_data/performance_6to1_200kph/response'))
    parser.add_argument('--performance-config', type=Path, default=Path(__file__).resolve().parents[1]/'config/custom_drone.yaml')
    parser.add_argument('--axis', choices=('pitch','yaw'), default='pitch')
    args = parser.parse_args()
    out = args.root/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'_hover_step_r01')
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='186', GZ_PARTITION='response_'+out.name, ROS_LOG_DIR=str(out/'ros'))
    base = Path(__file__).resolve().parents[1]
    cmd = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', 'world:=default',
           'enable_gui:=false', 'enable_qgc:=false', 'enable_bridge:=false', 'enable_camera:=false',
           'enable_guidance:=false', 'target:=target_point', 'vehicle_performance_config:='+str(args.performance_config.resolve())]
    (out/'command.json').write_text(json.dumps(cmd, indent=2))
    rclpy.init()
    node = rclpy.create_node('performance_response_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    latest = {}; rows = []; attitude = []; desired = []
    raw = (out/'states.jsonl').open('x')
    def receive(key, msg):
        latest[key] = msg
        now = node.get_clock().now().nanoseconds
        raw.write(json.dumps(dict(kind=key, receipt_sim_ns=now, message=message_to_ordereddict(msg)), allow_nan=True)+'\n')
        if key == 'attitude': attitude.append((now/1e9, tuple(msg.q)))
        if key == 'desired': desired.append((now/1e9, tuple(msg.q_d)))
    topics = [(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', 'local'),
              (VehicleGlobalPosition, '/fmu/out/vehicle_global_position', 'global'),
              (VehicleControlMode, '/fmu/out/vehicle_control_mode', 'mode'),
              (VehicleAttitude, '/fmu/out/vehicle_attitude', 'attitude'),
              (VehicleAttitudeSetpoint, '/fmu/out/vehicle_attitude_setpoint_v1', 'desired'),
              (TruthSnapshot, '/sim/truth/snapshot', 'truth')]
    for kind, topic, key in topics:
        node.create_subscription(kind, topic, lambda msg, key=key: receive(key, msg), qos_profile_sensor_data)
    command_pub = node.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
    heartbeat = node.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
    trajectory = node.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
    active = False; acceleration = 0.; yaw_target = 0.
    def yaw(q):
        w,x,y,z = q
        return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    def publish():
        if not active: return
        stamp = node.get_clock().now().nanoseconds//1000
        mode = OffboardControlMode(); mode.timestamp = stamp; mode.acceleration = True
        target = TrajectorySetpoint(); target.timestamp = stamp
        target.position = target.velocity = [math.nan]*3
        target.acceleration = [acceleration, 0., 0.]; target.yaw = yaw_target; target.yawspeed = math.nan
        heartbeat.publish(mode); trajectory.publish(target)
    node.create_timer(.02, publish)
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
    log = (out/'launch.log').open('w'); baglog = (out/'bag.log').open('w')
    bag_topics = ['/clock', '/fmu/in/vehicle_command', '/fmu/in/offboard_control_mode', '/fmu/in/trajectory_setpoint']+[t for _, t, _ in topics]
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(out/'rosbag'), '--topics', *bag_topics], stdout=baglog, stderr=baglog)
    proc = subprocess.Popen(cmd, stdout=log, stderr=log, start_new_session=True)
    report = dict(acceptance_passed=False, phase='startup', started_utc=datetime.now(timezone.utc).isoformat(), topics=bag_topics)
    def wait(predicate, seconds):
        end = time.monotonic()+seconds
        while not predicate() and time.monotonic() < end:
            if proc.poll() is not None: raise RuntimeError('launch exited')
            spin(.1)
        if not predicate(): raise RuntimeError('timeout during '+report['phase'])
    def command(number, **params):
        msg = VehicleCommand(); msg.timestamp = node.get_clock().now().nanoseconds//1000; msg.command = number
        msg.target_system = msg.source_system = 1; msg.target_component = msg.source_component = 1; msg.from_external = True
        for key, value in params.items(): setattr(msg, key, float(value))
        command_pub.publish(msg); spin(.3)
    try:
        wait(lambda: 'truth' in latest and 'global' in latest and 'mode' in latest and '[READY]' in (out/'launch.log').read_text(), 110)
        if bag.poll() is not None: raise RuntimeError('bag initialization failed')
        with (out/'qos.txt').open('w') as stream:
            for topic in bag_topics:
                subprocess.run(['ros2', 'topic', 'info', '--verbose', topic], stdout=stream, stderr=subprocess.STDOUT)
        report['initial_truth'] = message_to_ordereddict(latest['truth'])
        param = Path.home()/'Projects/PX4-Autopilot/build/px4_sitl_default/bin/px4-param'
        from px4_mapping_monitor import read_parameters
        requested_path = next((out/'ros').glob('*/px4_parameters.requested.json'))
        actual = read_parameters(param, json.loads(requested_path.read_text()))
        (out/'px4_parameters.verified.json').write_text(json.dumps(actual, indent=2)+'\n')
        report['test_overrides'] = dict(COM_RC_IN_MODE=4, NAV_DLL_ACT=0)
        for name, value in report['test_overrides'].items():
            subprocess.run([str(param), 'set', name, str(value)], check=True, stdout=subprocess.DEVNULL)
        spin(2)
        report['phase'] = 'arming'; command(400, param1=1)
        wait(lambda: latest['mode'].flag_armed, 10)
        report['phase'] = 'takeoff'
        command(22, param4=math.nan, param5=math.nan, param6=math.nan, param7=latest['global'].alt+10.)
        wait(lambda: latest.get('local') and latest['local'].z < -8., 25)
        spin(3)
        yaw_target = yaw(latest['attitude'].q)
        active = True; spin(2); command(176, param1=1, param2=6)
        report['phase'] = 'hover'
        wait(lambda: latest['mode'].flag_control_offboard_enabled, 8)
        hover_z = latest['truth'].x500.pose.position.z
        start = node.get_clock().now().nanoseconds
        wait(lambda: node.get_clock().now().nanoseconds-start >= 3_000_000_000, 15)
        report['hover_end_truth'] = message_to_ordereddict(latest['truth'])
        truth = latest['truth'].x500
        report['hover_drift_m'] = truth.pose.position.z-hover_z
        report['hover_vertical_speed_m_s'] = truth.twist.linear.z
        if abs(report['hover_drift_m']) > 2 or abs(truth.twist.linear.z) > .5:
            raise RuntimeError('hover response inadequate: height drift or vertical speed exceeds gate')
        if args.axis == 'yaw':
            report['phase'] = 'yaw_steps'
            report['yaw_steps'] = []
            anchor = yaw_target
            for degrees in (10., -10., 0.):
                yaw_target = anchor+math.radians(degrees)
                stamp = node.get_clock().now().nanoseconds
                wait(lambda: node.get_clock().now().nanoseconds-stamp >= 3_000_000_000, 15)
                actual_yaw = yaw(latest['attitude'].q)
                error = math.atan2(math.sin(yaw_target-actual_yaw),math.cos(yaw_target-actual_yaw))
                report['yaw_steps'].append(dict(start_sim_ns=stamp, target_yaw_rad=yaw_target,
                    actual_yaw_rad=actual_yaw, final_error_deg=math.degrees(error)))
                if abs(error) > math.radians(3):
                    raise RuntimeError('yaw tracking error exceeds 3 deg after 3 s')
                if abs(latest['truth'].x500.pose.position.z-hover_z) > 2:
                    raise RuntimeError('height drift during yaw probe')
        else:
            report['phase'] = 'step'
            acceleration = 1.
            step = node.get_clock().now().nanoseconds/1e9
            report['step_sim_s'] = step
            wait(lambda: node.get_clock().now().nanoseconds/1e9-step >= 2., 12)
            acceleration = 0.
            spin(1)
            # Fit actual pitch response to its measured pre-step/late-step levels.
            def pitch(q):
                w, x, y, z = q
                return math.asin(max(-1., min(1., 2*(w*y-z*x))))
            before = [pitch(q) for t, q in attitude if step-.5 <= t < step]
            after = [pitch(q) for t, q in attitude if step+1.5 <= t <= step+2.]
            if not before or not after: raise RuntimeError('missing attitude step coverage')
            y0, y1 = sum(before)/len(before), sum(after)/len(after)
            if abs(y1-y0) < .03: raise RuntimeError('attitude response too small')
            samples = [(t-step, (pitch(q)-y0)/(y1-y0)) for t, q in attitude if step <= t <= step+1.5]
            fit = least_squares(lambda x: [1-math.exp(-max(0., t-x[1])/x[0])-y for t, y in samples], [.1, .02], bounds=([.001, 0.], [2., 1.]))
            tau, delay = map(float, fit.x)
            rms = math.sqrt(sum(v*v for v in fit.fun)/len(samples))
            report['response'] = dict(time_constant_s=tau, delay_s=delay, normalized_fit_rms=rms,
                 pitch_before_rad=y0, pitch_after_rad=y1,
                 candidate_gains={str(g): dict(product=g*(tau+delay), passes=g*(tau+delay)<=.2 and rms<.15) for g in (1, 2, 3)})
            with (out/'response.csv').open('w') as stream:
                writer = csv.writer(stream); writer.writerow(['sim_since_step_s', 'normalized_pitch'])
                writer.writerows(samples)
        report['phase'] = 'completed_response_only'
    except Exception as exc:
        report['error'] = repr(exc)
    finally:
        if proc.poll() is None and latest.get('mode') and latest['mode'].flag_armed:
            command(21); active = False
            try: wait(lambda: not latest['mode'].flag_armed, 30)
            except Exception as exc: report['landing_error'] = repr(exc)
        active = False
        if proc.poll() is None: proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=35)
        except subprocess.TimeoutExpired: os.killpg(proc.pid, signal.SIGTERM); proc.wait(timeout=10)
        bag.send_signal(signal.SIGINT); bag.wait(timeout=25)
        raw.close(); log.close(); baglog.close()
        node.destroy_node(); rclpy.shutdown()
        report['ended_utc'] = datetime.now(timezone.utc).isoformat()
        report['launch_returncode'] = proc.returncode
        report['files'] = []
        for path in out.rglob('*'):
            if path.is_file() and not path.is_symlink():
                digest = hashlib.sha256()
                with path.open('rb') as stream:
                    for block in iter(lambda: stream.read(1024*1024), b''): digest.update(block)
                report['files'].append(dict(path=str(path.relative_to(out)),size=path.stat().st_size,sha256=digest.hexdigest()))
        (out/'result.json').write_text(json.dumps(report, indent=2)+'\n')
        print(out, json.dumps({k:v for k,v in report.items() if k not in ('files','initial_truth','hover_end_truth')}), flush=True)
    return 0 if report['phase'] == 'completed_response_only' else 1


if __name__ == '__main__':
    raise SystemExit(main())
