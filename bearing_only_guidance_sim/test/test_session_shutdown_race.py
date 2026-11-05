"""Launch-level shutdown completion races; starts only short local processes."""
import json
from pathlib import Path
import subprocess
import sys

SCRIPTS = Path(__file__).resolve().parents[1]/'scripts'


SCRIPT = r'''
import json
import sys
from pathlib import Path

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import Shutdown

from session_lifecycle import SessionLifecycle, write_status
from tracked_process import TrackedExecuteProcess

run_dir = Path(sys.argv[1])
mode = sys.argv[2]
lifecycle = SessionLifecycle()
status_path = run_dir/'session-status.json'
write_status(status_path, lifecycle.status())


def started(name):
    def callback(_event, _context):
        lifecycle.process_started(name)
        write_status(status_path, lifecycle.status())
    return callback


def exited(name):
    def callback(event, _context):
        lifecycle.process_exit(name, event.returncode)
        write_status(status_path, lifecycle.status())
    return callback


def shutdown(_event, _context):
    lifecycle.shutdown()
    write_status(run_dir/'shutdown-snapshot.json', lifecycle.status())


def tracked(cmd, name, **kwargs):
    return TrackedExecuteProcess(
        cmd=cmd, name=name, output='screen', lifecycle=lifecycle,
        component_name=name, status_path=status_path, **kwargs)


def handlers(action):
    return [
        RegisterEventHandler(OnProcessStart(target_action=action, on_start=started(action.component_name))),
        RegisterEventHandler(OnProcessExit(target_action=action, on_exit=exited(action.component_name))),
    ]


if mode == 'pending':
    running = tracked([sys.executable, '-c', 'import time; time.sleep(.5)'], 'running')
    delayed = tracked([sys.executable, '-c', 'import time; time.sleep(.1)'], 'delayed')
    description = [
        *handlers(running), *handlers(delayed),
        RegisterEventHandler(OnShutdown(on_shutdown=shutdown)),
        running,
        TimerAction(period=5.0, actions=[delayed]),
        TimerAction(period=.1, actions=[EmitEvent(event=Shutdown(reason='test'))]),
    ]
elif mode == 'start_failed':
    bad = tracked(['/definitely/not/a/real/executable'], 'bad')
    description = [
        *handlers(bad),
        RegisterEventHandler(OnShutdown(on_shutdown=shutdown)),
        bad,
    ]
else:
    running = tracked([sys.executable, '-c', 'import time; time.sleep(.5)'], 'running')
    description = [
        *handlers(running),
        RegisterEventHandler(OnShutdown(on_shutdown=shutdown)),
        running,
        TimerAction(period=.1, actions=[EmitEvent(event=Shutdown(reason='test'))]),
    ]

service = LaunchService()
service.include_launch_description(LaunchDescription(description))
raise SystemExit(service.run())
'''


def run_race(tmp_path, mode):
    script = tmp_path/'race.py'
    script.write_text(f'import sys\nsys.path.insert(0, {str(SCRIPTS)!r})\n' + SCRIPT)
    result = subprocess.run([sys.executable, str(script), str(tmp_path), mode],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    status = json.loads((tmp_path/'session-status.json').read_text())
    snapshot = json.loads((tmp_path/'shutdown-snapshot.json').read_text())
    return status, snapshot


def test_pending_action_is_canceled_but_running_blocks_completion(tmp_path):
    status, snapshot = run_race(tmp_path, 'pending')
    assert snapshot['shutdown_complete'] is False
    assert set(snapshot['pending_components']) == {'running'}
    assert status['shutdown_complete'] is True
    assert status['component_states']['delayed'] == 'canceled'
    assert status['component_states']['running'] == 'exited'


def test_running_process_blocks_completion_until_exit(tmp_path):
    status, snapshot = run_race(tmp_path, 'running')
    assert snapshot['shutdown_complete'] is False
    assert status['shutdown_complete'] is True
    assert status['component_states']['running'] == 'exited'


def test_start_failure_is_terminal_and_completes(tmp_path):
    status, _snapshot = run_race(tmp_path, 'start_failed')
    assert status['status'] == 'failed'
    assert status['component_states']['bad'] == 'start_failed'
    assert status['shutdown_complete'] is True
