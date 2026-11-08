#!/usr/bin/env python3
"""Explicit isolated SITL trial: arms, takes off, gates takeover, enters Offboard, lands.

Run only with no other PX4 session. Uses ROS domain 183 and a dedicated GZ partition.
--target-point keeps the historical static-point smoke path; --target-drone supports
straight/sine motion with a release gate and frozen takeover tolerances.
--loss-recovery moves the simulated target_point outside the FOV and back.
"""
import argparse
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from analyze_tuning_campaign import load_manifest, verify_campaign, safe_analyze
from first_approach import FirstApproach
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import LosEstimate, GuidanceStatus, TruthSnapshot
from px4_msgs.msg import (VehicleLocalPosition, VehicleGlobalPosition, VehicleCommand,
                          VehicleControlMode)
from std_msgs.msg import Bool, String


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git_commit(base):
    try:
        return subprocess.check_output(['git', '-C', str(base), 'rev-parse', 'HEAD'],
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def target_config(base, args):
    config = yaml.safe_load((base/'config/targets.yaml').read_text())
    config['tracked_target'] = args.target
    if args.target == 'target_point':
        config['targets']['target_point']['position'] = dict(
            zip('xyz', args.target_point))
    else:
        motion = config['targets']['target_drone']['motion']
        motion['mode'] = args.target_path
        motion['speed'] = args.target_speed
        motion['scenario']['start_distance'] = args.target_start_distance
        motion['scenario']['route_offset'] = args.target_route_offset
        motion['scenario']['amplitude'] = args.target_amplitude
        motion['scenario']['wavelength'] = args.target_wavelength
        config['targets']['target_drone']['position'] = {
            'x': args.target_start_distance, 'y': args.target_route_offset, 'z': 50.}
    return config


def subset(requested, resolved):
    if isinstance(requested, dict):
        return (isinstance(resolved, dict) and
                all(key in resolved and subset(value, resolved[key])
                    for key, value in requested.items()))
    return requested == resolved


def resolved_config(out, requested):
    matches = sorted((out/'ros').rglob('guidance.resolved.yaml')) if (out/'ros').exists() else []
    if not matches:
        return None, None, None
    path = matches[0]
    try:
        return str(path), sha256(path), subset(requested, yaml.safe_load(path.read_text()))
    except (OSError, yaml.YAMLError):
        return str(path), None, None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('method', choices=['pursuit', 'pn'])
    parser.add_argument('output', type=Path)
    parser.add_argument('--loss-recovery', action='store_true')
    parser.add_argument('--tracking', choices=['on', 'off'])
    parser.add_argument('--guidance-config', type=Path)
    parser.add_argument('--flight-seconds', type=float, default=5.)
    parser.add_argument('--stop-at-first-approach', action='store_true',
                        help='Stop the SITL session once the first closest approach is measured')
    parser.add_argument('--landing-timeout', type=float, default=120., help='wall-clock observation budget, not a physical landing failure threshold')
    parser.add_argument('--end-command', choices=('land', 'return'), default='land',
                        help='exit Offboard with Land or return to the known launch position')
    parser.add_argument('--target', choices=['target_point', 'target_drone'], default='target_point')
    parser.add_argument('--target-point', nargs=3, type=float, default=(60., 0., 60.),
                        metavar=('X', 'Y', 'Z'), help='static point ENU, default historical 60,0,60')
    parser.add_argument('--target-path', choices=['straight', 'sine'], default='straight')
    parser.add_argument('--target-speed', type=float, choices=[10., 20.], default=10.)
    parser.add_argument('--target-start-distance', type=float, default=200.)
    parser.add_argument('--target-amplitude', type=float, default=50.)
    parser.add_argument('--target-wavelength', type=float, default=200.)
    parser.add_argument('--target-route-offset', type=float, default=0.)
    parser.add_argument('--release-gate', action='store_true',
                        help='hold target_drone at phase 0 until after Offboard takeover')
    parser.add_argument('--takeoff-altitude-m', type=float, default=10.)
    parser.add_argument('--takeover-hold-seconds', type=float, default=1.)
    parser.add_argument('--takeover-timeout', type=float, default=30.)
    parser.add_argument('--takeover-max-position-error', type=float, default=.5)
    parser.add_argument('--takeover-max-speed', type=float, default=.5)
    parser.add_argument('--takeover-max-heading-deg', type=float, default=5.)
    parser.add_argument('--takeover-heading-deg', type=float, default=0.)
    parser.add_argument('--command-heading', action='store_true')
    parser.add_argument('--takeover-max-target-phase-m', type=float, default=1.)
    parser.add_argument('--camera-config', type=Path)
    parser.add_argument('--vehicle-config', type=Path)
    parser.add_argument('--scenario-id')
    parser.add_argument('--trial-id')
    parser.add_argument('--config-tag')
    parser.add_argument('--campaign-manifest', type=Path)
    parser.add_argument('--parameter-delta')
    parser.add_argument('--comparison-id')
    parser.add_argument('--repeat', type=int)
    parser.add_argument('--side', choices=['incumbent', 'candidate'])
    parser.add_argument('--attempt', type=int, default=1)
    args = parser.parse_args()
    if not math.isfinite(args.landing_timeout) or args.landing_timeout <= 0:
        parser.error('--landing-timeout must be positive and finite')
    args.target_point = tuple(args.target_point)
    if args.loss_recovery and args.target != 'target_point':
        parser.error('--loss-recovery is supported only for target_point')
    if args.release_gate and args.target != 'target_drone':
        parser.error('--release-gate requires --target target_drone')
    if args.campaign_manifest and args.target == 'target_drone' and not args.release_gate:
        parser.error('campaign moving targets require --release-gate')
    if args.campaign_manifest:
        manifest = load_manifest(args.campaign_manifest)
        errors = verify_campaign(manifest, args.campaign_manifest.parent)
        if errors:
            parser.error('; '.join(errors))
        scenario = manifest['scenarios'].get(args.scenario_id)
        if not scenario or args.method != manifest.get('method'):
            parser.error('scenario or method mismatch')
        if args.target != scenario['target'] or args.flight_seconds != scenario['seconds']:
            parser.error('target or duration mismatch')
        if args.target == 'target_drone':
            actual = dict(start_distance=args.target_start_distance, route_offset=args.target_route_offset,
                          amplitude=args.target_amplitude, wavelength=args.target_wavelength)
            if actual != scenario['geometry'] or args.target_path != scenario['motion'] or args.target_speed != scenario['speed']:
                parser.error('target geometry/motion mismatch')
        if not args.comparison_id or not args.repeat or args.side is None:
            parser.error('campaign requires comparison-id, positive repeat, and side')
    method = args.method
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = '183'; os.environ['GZ_PARTITION'] = 'los_probe_'+method
    os.environ['ROS_LOG_DIR'] = str(out/'ros')
    base = Path(__file__).resolve().parents[1]
    config = target_config(base, args)
    (out/'targets.yaml').write_text(yaml.safe_dump(config))
    (out/'targets.requested.yaml').write_text(yaml.safe_dump(config))
    limits = yaml.safe_load((args.guidance_config or base/'config/guidance.yaml').read_text())
    uses_truth = limits['methods'][method]['truth']
    if args.loss_recovery and limits.get('command_mode', 'acceleration') == 'acceleration':
        limits['enable_fov_constraints'] = True
    if args.tracking is not None:
        limits['acceleration_tracking']['enabled'] = args.tracking == 'on'
    camera_source = args.camera_config or base/'config/camera_up.yaml'
    (out/'camera.yaml').write_bytes(camera_source.read_bytes())
    (out/'vehicle.yaml').write_bytes((args.vehicle_config or base/'config/custom_drone.yaml').read_bytes())
    args.camera_config = out/'camera.yaml'
    (out/'guidance.yaml').write_text(yaml.safe_dump(limits))
    requested_sha = sha256(out/'guidance.yaml')
    campaign_sha = sha256(args.campaign_manifest) if args.campaign_manifest else None
    rclpy.init()
    node = rclpy.create_node('los_flight_probe', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    samples = {key: [] for key in ('estimate', 'status', 'local', 'global', 'mode', 'constraints')}
    for kind, topic, key in (
            (LosEstimate, '/sim/guidance/los_estimate', 'estimate'),
            (GuidanceStatus, '/sim/guidance/status', 'status'),
            (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', 'local'),
            (VehicleGlobalPosition, '/fmu/out/vehicle_global_position', 'global'),
            (VehicleControlMode, '/fmu/out/vehicle_control_mode', 'mode'),
            (String, '/sim/guidance/constraints', 'constraints')):
        node.create_subscription(kind, topic, samples[key].append, qos_profile_sensor_data)
    truth_samples = []
    target_samples = []
    status_samples = []
    first_approach = FirstApproach()
    first_tracking_state = {}

    def stamp_ns(msg):
        return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

    def truth(msg):
        name = args.target
        target = getattr(msg, name, None)
        if target is None or not (msg.custom_drone_valid and getattr(msg, name+'_valid', False)):
            return
        row = dict(stamp_ns=stamp_ns(msg), run_id=msg.run_id, epoch=msg.epoch, target=name,
            relative_position=[getattr(target.pose.position, a)-getattr(msg.custom_drone.pose.position, a)
                               for a in 'xyz'],
            relative_velocity=[getattr(target.twist.linear, a)-getattr(msg.custom_drone.twist.linear, a)
                               for a in 'xyz'],
            velocity_ned=[getattr(msg.custom_drone.twist.linear, a) for a in 'xyz'],
            attitude_xyzw=[getattr(msg.custom_drone.pose.orientation, a) for a in 'xyzw'],
            acceleration=[getattr(msg.custom_drone.acceleration.linear, a) for a in 'xyz'],
            own_position_ned=[getattr(msg.custom_drone.pose.position, a) for a in 'xyz'],
            target_position_ned=[getattr(target.pose.position, a) for a in 'xyz'],
            target_velocity_ned=[getattr(target.twist.linear, a) for a in 'xyz'])
        truth_samples.append(row)
        start_ns = takeover.get('takeover_ns')
        if args.stop_at_first_approach and start_ns is not None and row['stamp_ns'] >= start_ns:
            first_approach.update(row['stamp_ns'], row['relative_position'],
                                  row['relative_velocity'], (row['run_id'], row['epoch']))
        target_samples.append(dict(stamp_ns=row['stamp_ns'], target=name,
            position_ned=row['target_position_ned'], velocity_ned=row['target_velocity_ned']))

    def status(msg):
        if msg.state == 'tracking' and msg.setpoint_published and not any(
                row['state'] == 'tracking' and row['setpoint_published'] for row in status_samples):
            first_tracking_state.update(own=own_state(), target=target_state(),
                                        own_ok=own_ok(), target_ok=target_ok(),
                                        observed_sim_ns=node.get_clock().now().nanoseconds)
        status_samples.append(dict(stamp_ns=stamp_ns(msg), state=msg.state, reason=msg.reason,
            ready=msg.ready, offboard_active=msg.offboard_active,
            setpoint_published=msg.setpoint_published))

    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', truth, 10)
    node.create_subscription(GuidanceStatus, '/sim/guidance/status', status, qos_profile_sensor_data)
    pub = node.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
    release_pub = node.create_publisher(Bool, '/sim/target/release', 10)

    def spin(sec):
        end = time.monotonic()+sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def wait(pred, timeout):
        end = time.monotonic()+timeout
        while not pred() and time.monotonic() < end:
            if proc.poll() is not None:
                raise RuntimeError('launch exited: '+logpath.read_text()[-3000:])
            spin(.1)
        return pred()

    def command(cmd, **params):
        m = VehicleCommand(); m.timestamp = node.get_clock().now().nanoseconds//1000
        m.command = cmd
        m.target_system = m.source_system = 1
        m.target_component = m.source_component = 1
        m.from_external = True
        for key, value in params.items():
            setattr(m, key, float(value))
        pub.publish(m); spin(.3)

    def publish_release():
        msg = Bool(); msg.data = True
        takeover['release_command_ns'] = node.get_clock().now().nanoseconds
        deadline = time.monotonic()+5.
        while time.monotonic() < deadline:
            release_pub.publish(msg); spin(.05)
            recent = [r for r in target_samples if r['stamp_ns'] >= takeover['release_command_ns']]
            if len(recent) >= 3 and all(abs(math.hypot(*r['velocity_ned'])-args.target_speed)
                                      <= .02*args.target_speed for r in recent[-3:]):
                takeover['motion_observed_ns'] = recent[-3]['stamp_ns']
                return
        raise RuntimeError('target release confirmation timed out')

    def own_state():
        if not samples['local']:
            return None
        p = samples['local'][-1]
        return dict(position_ned=[p.x, p.y, p.z], speed=math.hypot(p.vx, p.vy, p.vz),
                    heading=p.heading, stamp_ns=int(p.timestamp)*1000)

    def target_state():
        if args.target != 'target_drone' or not target_samples:
            return None
        row = target_samples[-1]
        return dict(position_ned=row['position_ned'], velocity_ned=row['velocity_ned'],
                    speed=math.hypot(*row['velocity_ned']), stamp_ns=row['stamp_ns'])

    def own_ok():
        state = own_state()
        if state is None or not (0 <= node.get_clock().now().nanoseconds-state['stamp_ns'] <= 500_000_000) or not all(math.isfinite(v) for v in
                                    (*state['position_ned'], state['speed'], state['heading'])):
            return False
        return (abs(state['position_ned'][0]) <= args.takeover_max_position_error and
                abs(state['position_ned'][1]) <= args.takeover_max_position_error and
                abs(state['position_ned'][2]+args.takeoff_altitude_m) <= args.takeover_max_position_error and
                state['speed'] <= args.takeover_max_speed and
                abs(wrap(state['heading']-math.radians(args.takeover_heading_deg))) <=
                math.radians(args.takeover_max_heading_deg))

    def target_ok():
        if args.target != 'target_drone':
            return True
        state = target_state()
        if state is None or not (0 <= node.get_clock().now().nanoseconds-state['stamp_ns'] <= 500_000_000):
            return False
        position = config['targets']['target_drone']['position']
        start = (position['y'], position['x'], -position['z'])   # ENU (200,0,50) in NED
        return (abs(state['position_ned'][0]-start[0]) <= args.takeover_max_target_phase_m and
                abs(state['position_ned'][1]-start[1]) <= args.takeover_max_target_phase_m and
                abs(state['position_ned'][2]-start[2]) <= .1 and
                (state['speed'] <= .01 if args.release_gate else
                 abs(state['speed']-args.target_speed) <= .02*args.target_speed))

    def stable(pred, seconds):
        end = time.monotonic()+args.takeover_timeout
        since = None
        while time.monotonic() < end:
            if pred():
                since = since or time.monotonic()
                if time.monotonic()-since >= seconds:
                    return True
            else:
                since = None
            spin(.05)
        return False

    logpath = out/'launch.log'; log = logpath.open('w')
    launch = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py',
              'world:=default', 'enable_gui:=false', 'enable_qgc:=false',
              'enable_bridge:=false', 'enable_camera:=false', 'enable_guidance:=true',
              'guidance_method:='+method, 'target_config:='+str(out/'targets.yaml'),
              'vehicle_performance_config:='+str((args.vehicle_config or base/'config/custom_drone.yaml').resolve()),
              'guidance_config:='+str(out/'guidance.yaml'), 'target:='+args.target]
    if args.target == 'target_drone':
        launch += ['target_path:='+args.target_path,
                   'target_speed:=%g' % args.target_speed,
                   'target_route_offset:=%g' % args.target_route_offset]
        if args.release_gate:
            launch.append('target_release_gate:=true')
    if args.camera_config is not None:
        launch.append('camera_config:='+str(args.camera_config))
    proc = subprocess.Popen(launch, stdout=log, stderr=log, start_new_session=True)
    report = dict(method=method, closed_loop=False, tracking_override=args.tracking,
                  flight_seconds=args.flight_seconds, target=args.target,
                  scenario_id=args.scenario_id, trial_id=args.trial_id,
                  config_tag=args.config_tag, campaign_sha=campaign_sha,
                  requested_config_sha=requested_sha, parameter_delta=args.parameter_delta,
                  release_gate=args.release_gate, commit=git_commit(base))
    takeover = dict(scenario_id=args.scenario_id, trial_id=args.trial_id,
                    campaign_sha=campaign_sha, requested_config_sha=requested_sha,
                    release_gate=args.release_gate, valid=False)
    try:
        assert wait(lambda: samples['status'] and samples['status'][-1].ready and
                    (uses_truth or (samples['estimate'] and (method == 'pursuit' or samples['estimate'][-1].rate_valid))),
                    100), 'no ready estimator'
        print('READY', method, flush=True)
        report.update(ready=True, valid_estimates=sum(m.rate_valid for m in samples['estimate']))
        param = os.environ.get('PX4_PARAM', str(Path.home()/'Projects/PX4-Autopilot/build/px4_sitl_default/bin/px4-param'))
        subprocess.run([param, 'set', 'COM_RC_IN_MODE', '4'], check=True, stdout=subprocess.DEVNULL)
        subprocess.run([param, 'set', 'NAV_DLL_ACT', '0'], check=True, stdout=subprocess.DEVNULL)
        spin(2)
        command(400, param1=1)
        assert wait(lambda: samples['mode'] and samples['mode'][-1].flag_armed, 8), 'arming failed'
        assert wait(lambda: len(samples['global']) > 0, 5), 'no global position'
        command(22, param4=math.nan, param5=math.nan, param6=math.nan,
                param7=samples['global'][-1].alt+args.takeoff_altitude_m)
        assert wait(lambda: samples['local'] and
                    samples['local'][-1].z < -(args.takeoff_altitude_m-2), 20), 'takeoff failed'
        print('AIRBORNE', method, flush=True)
        if args.command_heading:
            command(179, param1=args.takeover_heading_deg, param2=30., param3=1., param4=0.)
        if args.target == 'target_drone' and not args.release_gate:
            assert stable(target_ok, 0), 'target phase gate failed (no release gate)'
        assert stable(own_ok, args.takeover_hold_seconds), 'own takeover state gate failed'
        takeover.update(own=own_state(), target=target_state(), own_stable_seconds=args.takeover_hold_seconds)
        command(176, param1=1, param2=6)
        assert wait(lambda: samples['status'] and samples['status'][-1].offboard_active and
                    samples['status'][-1].state == 'tracking', 8), 'tracking failed'
        # The target is still held here; record its phase before releasing it.
        target_phase_ok = bool(first_tracking_state.get('target_ok') and first_tracking_state.get('own_ok'))
        takeover['target_phase_ok'] = target_phase_ok
        takeover['own_at_takeover'] = first_tracking_state.get('own')
        takeover['target_at_takeover'] = first_tracking_state.get('target')
        takeover['state_observed_sim_ns'] = first_tracking_state.get('observed_sim_ns')
        if not target_phase_ok:
            raise RuntimeError('first tracking state out of tolerance')
        if args.release_gate:
            publish_release()
            # Command and observed motion timestamps are recorded separately.
        first = next((s for s in status_samples if s['state'] == 'tracking' and
                      s['setpoint_published']), None)
        takeover['takeover_ns'] = None if first is None else first['stamp_ns']
        takeover['valid'] = first is not None and target_phase_ok
        if not takeover['valid']:
            takeover['invalid_reason'] = 'takeover state or target phase out of tolerance'
            raise RuntimeError(takeover['invalid_reason'])
        (out/'takeover.json').write_text(json.dumps(takeover, indent=2)+'\n')
        if args.loss_recovery:
            def move(x):
                result = subprocess.run(['gz', 'service', '-s', '/world/default/set_pose',
                    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '3000', '--req',
                    f'name: "target_point", position: {{x: {x}, y: 0, z: 60}}'],
                    capture_output=True, text=True, check=True)
                assert 'true' in result.stdout, result.stdout
            move(-60)
            assert wait(lambda: samples['status'][-1].state == 'holding', 5), 'no hold on target loss'
            spin(1)
            move(60)
            assert wait(lambda: samples['status'][-1].state == 'tracking', 8), 'no automatic recovery'
            report['loss_recovery'] = True
        start = takeover['takeover_ns']; z0 = samples['local'][-1].z
        if args.stop_at_first_approach:
            assert wait(lambda: first_approach.crossing_ns is not None or
                        node.get_clock().now().nanoseconds-start >= args.flight_seconds*1e9,
                        max(15., args.flight_seconds*3)), 'first approach observation timed out'
            if first_approach.crossing_ns is None:
                raise RuntimeError('no first approach within trial window')
        else:
            assert wait(lambda: node.get_clock().now().nanoseconds-start >= args.flight_seconds*1e9,
                        max(15., args.flight_seconds*3))
        active = [s for s in samples['status'] if s.setpoint_published]
        report.update(closed_loop=True,
            tracking_samples=sum(s.state == 'tracking' for s in active),
            holding_samples=sum(s.state == 'holding' for s in active),
            faults=[s.reason for s in samples['status'] if s.offboard_active and s.state == 'fault'],
            z_start=z0, z_end=samples['local'][-1].z,
            velocity_end=[samples['local'][-1].vx, samples['local'][-1].vy,
                          samples['local'][-1].vz])
        if args.stop_at_first_approach:
            report['landing_outcome'] = 'not_requested_first_approach_stop'
        else:
            report['land_command_sim_ns'] = node.get_clock().now().nanoseconds
            report['landing_observation_budget_wall_s'] = args.landing_timeout
            command(20 if args.end_command == 'return' else 21)
            report['landing_passed'] = wait(lambda: samples['mode'] and not samples['mode'][-1].flag_armed, args.landing_timeout)
            if report['landing_passed']:
                disarm_ns = node.get_clock().now().nanoseconds
                report['disarm_sim_ns'] = disarm_ns
                report['land_to_disarm_sim_s'] = (disarm_ns-report['land_command_sim_ns'])/1e9
                report['landing_outcome'] = 'normal_disarm_observed'
                if not wait(lambda: node.get_clock().now().nanoseconds-disarm_ns >= 10_000_000_000, 30):
                    raise RuntimeError('post-disarm observation incomplete')
            if not report['landing_passed']:
                report['failure_kind'] = 'observation_timeout'
                report['landing_outcome'] = 'not_observed_to_completion'
                raise RuntimeError('landing observation budget exhausted; physical landing outcome unconfirmed')
    except Exception as exc:
        report['error'] = str(exc)
        report['invalid_reason'] = str(exc)
        report.setdefault('failure_kind', 'performance' if takeover.get('valid') else 'infrastructure')
        report['failure_reason'] = str(exc)
        report['last_status'] = [(m.state, m.reason) for m in samples['status'][-5:]]
    finally:
        if (not args.stop_at_first_approach and proc.poll() is None and samples['mode'] and samples['mode'][-1].flag_armed
                and report.get('landing_outcome') != 'not_observed_to_completion'):
            command(20 if args.end_command == 'return' else 21)
            if not wait(lambda: not samples['mode'][-1].flag_armed, args.landing_timeout):
                report['failure_kind'] = 'observation_timeout'
                report['landing_outcome'] = 'not_observed_to_completion'
                report['failure_reason'] = 'landing observation incomplete'
        report['test_parameter_overrides'] = {'COM_RC_IN_MODE': 4, 'NAV_DLL_ACT': 0}
        report['state_transitions'] = []
        for m in samples['status']:
            if not report['state_transitions'] or m.state != report['state_transitions'][-1]['state']:
                report['state_transitions'].append(dict(state=m.state, reason=m.reason,
                    stamp_ns=stamp_ns(m)))
        report['estimate_status_counts'] = {str(code): sum(m.status == code for m in samples['estimate'])
                                            for code in range(7)}
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL); proc.wait()
        report['launch_returncode'] = proc.returncode
        if proc.returncode:
            report['failure_kind'] = 'cleanup'
            report['failure_reason'] = 'launch did not exit cleanly'
        if report.get('faults') or report.get('holding_samples', 0) and not args.loss_recovery:
            report.setdefault('failure_kind', 'performance')
            report.setdefault('failure_reason', 'fault or holding after takeover')
        resolved_path, resolved_sha, matches = resolved_config(out, limits)
        configuration_checks = {}
        for name, requested_name in (('targets', 'targets.yaml'), ('camera', 'camera.yaml')):
            paths = sorted((out/'ros').rglob(name+'.resolved.yaml'))
            configuration_checks[name] = bool(len(paths) == 1 and subset(
                yaml.safe_load((out/requested_name).read_text()), yaml.safe_load(paths[0].read_text())))
        report['configuration_checks'] = configuration_checks
        if not all(configuration_checks.values()) or matches is not True:
            report.setdefault('failure_kind', 'infrastructure')
            report.setdefault('failure_reason', 'resolved configuration mismatch')
        report.update(resolved_config=resolved_path, resolved_config_sha=resolved_sha,
                      resolved_matches_requested=matches)
        takeover.update(resolved_config_sha=resolved_sha, resolved_matches_requested=matches)
        environment = next(iter(sorted((out/'ros').rglob('environment.json'))), None) \
            if (out/'ros').exists() else None
        environment_sha = sha256(environment) if environment is not None else None
        (out/'trial.json').write_text(json.dumps(dict(
            comparison_id=args.comparison_id, repeat=args.repeat, side=args.side, attempt=args.attempt,
            method=method, release_gate=args.release_gate,
            target_config=config,
            campaign_sha=campaign_sha, scenario_id=args.scenario_id, trial_id=args.trial_id,
            config_tag=args.config_tag, parameter_delta=args.parameter_delta,
            requested_config_sha=requested_sha, resolved_config_sha=resolved_sha,
            resolved_matches_requested=matches, target=args.target,
            flight_seconds=args.flight_seconds, commit=report.get('commit'),
            environment=str(environment) if environment else None,
            environment_sha=environment_sha,
            configuration_checks=configuration_checks,
            snapshot_hashes={name: sha256(out/name) for name in ('guidance.yaml', 'targets.yaml', 'camera.yaml', 'vehicle.yaml')}), indent=2)+'\n')
        with (out/'truth.jsonl').open('w') as f:
            for row in truth_samples: f.write(json.dumps(row)+'\n')
        with (out/'target.jsonl').open('w') as f:
            for row in target_samples: f.write(json.dumps(row)+'\n')
        with (out/'status.jsonl').open('w') as f:
            for row in status_samples: f.write(json.dumps(row)+'\n')
        (out/'result.json').write_text(json.dumps(report, indent=2)+'\n')
        (out/'takeover.json').write_text(json.dumps(takeover, indent=2)+'\n')
        with (out/'constraints.jsonl').open('w') as f:
            for msg in samples['constraints']: f.write(msg.data+'\n')
        if args.campaign_manifest and report.get('closed_loop'):
            analysis = safe_analyze(out)
            if analysis.get('error'):
                report.setdefault('failure_kind', 'infrastructure')
                report.setdefault('failure_reason', analysis['error'])
            elif analysis.get('first_approach_seconds') is None:
                report.setdefault('failure_kind', 'performance')
                report.setdefault('failure_reason', 'no first approach within trial window')
            elif analysis.get('miss_interpolated_m') is None:
                report.setdefault('failure_kind', 'infrastructure')
                report.setdefault('failure_reason', 'missing interpolated miss')
            (out/'result.json').write_text(json.dumps(report, indent=2)+'\n')
        node.destroy_node(); rclpy.shutdown(); log.close()
    print(json.dumps(report), flush=True)
    if (report.get('failure_kind') or not report['closed_loop'] or report.get('faults') or report['launch_returncode'] or
            not takeover.get('valid', False)):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
