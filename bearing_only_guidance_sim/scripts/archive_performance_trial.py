#!/usr/bin/env python3
"""Read-only trial capture. Start before arming; never sends vehicle commands.

Copies a completed launch session (including isolated PX4 ULogs) on exit.
Missing/invalid raw streams always leave acceptance false.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

from session_lifecycle import read_status

TOPICS = ['/clock', '/sim/truth/snapshot', '/sim/guidance/status',
          '/sim/guidance/constraints', '/fmu/in/offboard_control_mode',
          '/fmu/in/trajectory_setpoint', '/fmu/in/vehicle_attitude_setpoint_v1', '/fmu/out/vehicle_local_position_v1',
          '/fmu/out/vehicle_attitude', '/fmu/out/vehicle_attitude_setpoint_v1',
          '/fmu/out/vehicle_status_v4', '/fmu/out/failsafe_flags']


def wait_for_shutdown(session_dir, timeout, poll_interval=.5):
    """Return (status, complete, unknown) for the specified session only."""
    path = Path(session_dir)/'session-status.json'
    deadline = time.monotonic()+timeout
    last = None
    while time.monotonic() < deadline:
        status = read_status(path)
        if status is not None:
            last = status
            if 'shutdown_complete' not in status:
                return status, False, True
            if status.get('shutdown_complete') is True:
                return status, True, False
        time.sleep(poll_interval)
    status = read_status(path)
    if status is not None:
        last = status
        if 'shutdown_complete' not in status:
            return status, False, True
        if status.get('shutdown_complete') is True:
            return status, True, False
    return last, False, last is None


def snapshot_parameters(session_dir, destination):
    """Copy resolved session inputs, never mutable source YAML, before recording."""
    session_dir, destination = Path(session_dir), Path(destination)
    destination.mkdir(parents=True, exist_ok=False)
    files = []
    for path in sorted(session_dir.rglob('*')):
        if path.is_file() and ('.resolved.' in path.name or path.name == 'build_provenance.json'):
            relative = path.relative_to(session_dir)
            target = destination / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
            files.append(dict(path=str(relative), sha256=hashlib.sha256(target.read_bytes()).hexdigest()))
    names = {Path(item['path']).name for item in files}
    required = {'launch.resolved.json', 'guidance.resolved.yaml', 'camera.resolved.yaml', 'targets.resolved.yaml'}
    missing = sorted(required - names)
    # An enabled estimator requires its own filter snapshot; disabled is explicit.
    launch_files = list(destination.rglob('launch.resolved.json'))
    if len(launch_files) == 1:
        launch = json.loads(launch_files[0].read_text())
        if str(launch.get('enable_los_estimator', 'false')).lower() == 'true' and 'los_estimator.resolved.yaml' not in names:
            missing.append('los_estimator.resolved.yaml')
        if launch.get('vehicle_performance_config') and 'vehicle_performance.resolved.json' not in names:
            missing.append('vehicle_performance.resolved.json')
    report = dict(source='launch_session_resolved_files', files=files,
                  complete=not missing, missing=missing)
    (destination / 'snapshot.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default='/home/lazzzy/Projects/ros2_ws/experiment_data/performance_6to1_200kph')
    parser.add_argument('--campaign', required=True)
    parser.add_argument('--trial', required=True, help='method_scene_repeat, e.g. pursuit_static_r01')
    parser.add_argument('--session-dir', required=True, type=Path)
    parser.add_argument('--launch-command', required=True)
    parser.add_argument('--target', choices=('target_point', 'target_drone'), default='target_point')
    parser.add_argument('--wall-timeout', type=float, default=300.)
    parser.add_argument('--session-close-timeout', type=float, default=120.)
    args = parser.parse_args()
    for value in (args.campaign, args.trial):
        if not re.fullmatch(r'[A-Za-z0-9_-]+', value):
            parser.error('campaign/trial must be plain identifiers')
    if not args.session_dir.is_dir():
        parser.error('session directory does not exist')
    directory = Path(args.root)/args.campaign/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'_'+args.trial)
    directory.mkdir(parents=True, exist_ok=False)
    manifest = dict(start_utc=datetime.now(timezone.utc).isoformat(), command=sys.argv,
                    launch_command=args.launch_command, acceptance_passed=False,
                    reason='capture_incomplete', topics=TOPICS)
    (directory/'request.json').write_text(json.dumps(manifest, indent=2)+'\n')
    processes = []
    manifest['parameter_snapshot'] = snapshot_parameters(args.session_dir, directory/'parameters')
    (directory/'request.json').write_text(json.dumps(manifest, indent=2)+'\n')
    if not manifest['parameter_snapshot']['complete']:
        manifest['reason'] = 'missing_resolved_parameters'
        (directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        print('Missing session parameters: '+', '.join(manifest['parameter_snapshot']['missing']), file=sys.stderr)
        return 1
    try:
        with (directory/'topics.txt').open('w') as stream:
            subprocess.run(['ros2', 'topic', 'list', '-t'], stdout=stream, stderr=subprocess.STDOUT, check=True)
        with (directory/'qos.txt').open('w') as stream:
            for topic in TOPICS:
                subprocess.run(['ros2', 'topic', 'info', '--verbose', topic], stdout=stream, stderr=subprocess.STDOUT)
        with (directory/'bag.log').open('w') as bag_log, (directory/'recorder.log').open('w') as recorder_log:
            bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(directory/'rosbag'), '--topics', *TOPICS], stdout=bag_log, stderr=subprocess.STDOUT)
            processes.append(bag)
            # Fail early if storage initialization failed; no arming is performed here.
            time.sleep(1)
            if bag.poll() is not None:
                raise RuntimeError('rosbag failed to start; inspect bag.log')
            recorder = subprocess.Popen([sys.executable, str(Path(__file__).with_name('record_guidance_comparison.py')),
                '--output', str(directory/'diagnostics.jsonl'), '--parameter-snapshot', str(directory/'parameters/snapshot.json'), '--stop-mode', 'first-approach',
                '--target', args.target, '--wall-timeout', str(args.wall_timeout)], stdout=recorder_log, stderr=subprocess.STDOUT)
            processes.append(recorder)
            recorder.wait()
            manifest['reason'] = 'recorded_requires_offline_validation' if recorder.returncode == 0 else 'recorder_failed'
    except KeyboardInterrupt:
        manifest['reason'] = 'interrupted'
    except Exception as exc:
        manifest['reason'] = repr(exc)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=10)
                    manifest['reason'] = 'forced_shutdown'
        # Let the operator close the launch session, so ULog and parameters are flushed.
        print('Recorder closed. Stop the simulation to finalize the session archive.', flush=True)
        status, complete, unknown = wait_for_shutdown(args.session_dir, args.session_close_timeout)
        shutil.copytree(args.session_dir, directory/'session', symlinks=False,
                        ignore=shutil.ignore_patterns('gz_env.sh', 'etc', 'meshes', 'materials'), dirs_exist_ok=False)
        with (directory/'bag-info.txt').open('w') as stream:
            result = subprocess.run(['ros2', 'bag', 'info', str(directory/'rosbag')], stdout=stream, stderr=subprocess.STDOUT)
        manifest['mcap_metadata_readable'] = result.returncode == 0
        manifest['ulog_files'] = [str(p.relative_to(directory)) for p in (directory/'session').rglob('*.ulg')]
        manifest['ulog_parse_verified'] = False
        manifest['session_shutdown_complete'] = True if complete else (None if unknown else False)
        manifest['session_closed_before_snapshot'] = complete
        if status is not None:
            manifest['session_status'] = {key: status.get(key) for key in
                                          ('status', 'shutdown_complete', 'pending_components')}
        if not complete:
            manifest['reason'] = ('session_shutdown_unknown_snapshot_may_have_open_ulog'
                                  if unknown else
                                  'session_shutdown_incomplete_snapshot_may_have_open_ulog')
        manifest['end_utc'] = datetime.now(timezone.utc).isoformat()
        manifest['files'] = []
        for path in sorted(directory.rglob('*')):
            if path.is_file():
                digest = hashlib.sha256()
                with path.open('rb') as stream:
                    for block in iter(lambda: stream.read(1024*1024), b''):
                        digest.update(block)
                manifest['files'].append(dict(path=str(path.relative_to(directory)), size=path.stat().st_size, sha256=digest.hexdigest()))
        (directory/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        print(directory)
    return 0 if manifest['reason'] == 'recorded_requires_offline_validation' else 1


if __name__ == '__main__':
    raise SystemExit(main())
