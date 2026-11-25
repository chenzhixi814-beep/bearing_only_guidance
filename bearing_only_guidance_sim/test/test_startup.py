"""Regression checks for stale shells, generated type support, and failure reporting."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
from ament_index_python.packages import get_package_prefix

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from runtime_preflight import run_preflight
from session_lifecycle import SessionLifecycle, read_status, write_status
from session_recording import default_data_dir, source_root


@pytest.fixture
def prefix():
    return Path(get_package_prefix('bearing_only_guidance_sim'))


def test_preflight_serializes_real_messages(prefix, tmp_path):
    result = run_preflight(prefix, tmp_path)
    assert result['ok']
    assert set(result['serialized_bytes']) == {
        'EntityState', 'SensorCombined', 'Clock', 'TruthSnapshot', 'BearingObservation', 'LosRateNed', 'LosEstimate'}
    assert all(size > 0 for size in result['serialized_bytes'].values())
    assert result['python_executable'] == sys.executable
    assert (tmp_path / 'preflight.log').is_file()
    assert set(result['environment']) == {
        'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH'}


def stale_environment():
    env = dict(os.environ)
    package_path = Path(importlib.util.find_spec('bearing_only_guidance_msgs').origin).parent.parent
    env['PYTHONPATH'] = os.pathsep.join(
        path for path in env.get('PYTHONPATH', '').split(os.pathsep)
        if path and Path(path).resolve() != package_path.resolve())
    return env


def test_stale_shell_is_actionable(prefix, tmp_path):
    with pytest.raises(RuntimeError, match='source install/setup.bash'):
        run_preflight(prefix, tmp_path, env=stale_environment())
    result = json.loads((tmp_path / 'preflight.json').read_text())
    assert not result['ok']
    assert 'bearing_only_guidance_msgs' in result['error']
    assert 'Traceback' in (tmp_path / 'preflight.log').read_text()


def test_python_messages_without_native_type_support(prefix, tmp_path):
    source = Path(importlib.util.find_spec('bearing_only_guidance_msgs').origin).parent
    shadow = tmp_path / 'shadow'
    shutil.copytree(source, shadow / source.name,
                    ignore=shutil.ignore_patterns('*.so', '__pycache__'))
    env = dict(os.environ)
    env['PYTHONPATH'] = str(shadow) + os.pathsep + env.get('PYTHONPATH', '')
    with pytest.raises(RuntimeError):
        run_preflight(prefix, tmp_path / 'logs', env=env)
    result = json.loads((tmp_path / 'logs/preflight.json').read_text())
    assert not result['ok']
    assert result['stage'] == 'import and serialize bearing_only_guidance_msgs.msg.TruthSnapshot'
    assert 'typesupport' in (result['error'] + result['traceback'])


def test_missing_sampler_uses_temporary_prefix(tmp_path):
    with pytest.raises(RuntimeError, match='Missing sampler library'):
        run_preflight(tmp_path / 'empty_prefix', tmp_path / 'logs')
    result = json.loads((tmp_path / 'logs/preflight.json').read_text())
    assert result['stage'] == 'Gazebo sampler library'


def test_preflight_has_wall_timeout(prefix, tmp_path):
    with pytest.raises(RuntimeError, match='TimeoutExpired'):
        run_preflight(prefix, tmp_path, timeout=.001)
    assert json.loads((tmp_path / 'preflight.json').read_text())['error_type'] == 'TimeoutExpired'


def test_first_failure_survives_shutdown_cascade():
    session = SessionLifecycle()
    assert session.process_exit('target creation', 0, one_shot=True) is None
    assert session.process_exit('sim_truth', 1) == 'sim_truth exited with code 1'
    assert session.process_exit('PX4', 130) is None
    assert session.process_exit('QGC', -2) is None
    session.shutdown()
    assert session.failure == 'sim_truth exited with code 1'


def test_normal_shutdown_has_no_failure():
    session = SessionLifecycle()
    session.shutdown()
    assert session.process_exit('PX4', 130) is None
    assert session.failure is None


def test_source_root_comes_from_build_provenance(tmp_path):
    package = tmp_path / 'share'
    package.mkdir()
    (package / 'build_provenance.json').write_text(json.dumps(
        {'source': {'root_at_build': '/repo'}}))
    assert source_root(package) == Path('/repo')
    assert default_data_dir(package) == '/repo/data/sessions'


def test_launch_declares_onboard_backend_and_source_defaults():
    source = (Path(__file__).resolve().parents[1] / 'launch/sitl.launch.py').read_text()
    assert "DeclareLaunchArgument('guidance_backend', default_value='ros'" in source
    assert 'resolve_backends(' in source
    assert 'expected_components' in source
    assert 'onboard_runtime' in source and 'onboard_vision_config' in source
    assert 'probe_runtime(onboard_runtime)' in source
    assert "px4_parameter_overrides['PX4_PARAM_MAV_FWDEXTSP'] = '1'" in source
    assert "ONBOARD_SHUTDOWN_WAIT_FILE" in source
    assert 'onboard_odometry_delay_ms' in source
    assert "'--odometry-delay-ms'" in source


def test_launch_rejects_stale_shell_before_starting_components(tmp_path):
    launch_script = tmp_path / 'invoke_launch.py'
    launch_file = Path(__file__).resolve().parents[1] / 'launch/sitl.launch.py'
    launch_script.write_text(f'''
import importlib.util
from launch import LaunchService
spec = importlib.util.spec_from_file_location('sitl_launch_under_test', {str(launch_file)!r})
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
service = LaunchService()
from launch.actions import SetLaunchConfiguration
from launch import LaunchDescription
service.include_launch_description(LaunchDescription([SetLaunchConfiguration('data_dir', {str(tmp_path / 'session_data')!r})]))
service.include_launch_description(module.generate_launch_description())
raise SystemExit(service.run())
''')
    env = stale_environment()
    env['ROS_LOG_DIR'] = str(tmp_path / 'ros_logs')
    result = subprocess.run([sys.executable, str(launch_script)], env=env, cwd=tmp_path,
                            capture_output=True, text=True, timeout=20)
    output = result.stdout + result.stderr
    assert result.returncode != 0, output
    assert 'source install/setup.bash' in output
    assert 'process started with pid' not in output
    reports = list((tmp_path / 'session_data').rglob('preflight.json'))
    assert len(reports) == 1
    assert not json.loads(reports[0].read_text())['ok']
    assert list((tmp_path / 'session_data').rglob('startup-error.log'))


def test_shutdown_records_crashes_and_all_exits():
    session = SessionLifecycle()
    session.shutdown()
    for name, code in [('monitor', 0), ('gazebo', -2), ('bridge', -11), ('agent', -15)]:
        assert session.process_exit(name, code) is None
    result = session.status()
    assert result['status'] == 'stopped'
    assert result['first_failure'] is None
    assert len(result['component_exits']) == 4
    assert [e['component'] for e in result['shutdown_errors']] == ['bridge']


def test_runtime_failure_survives_shutdown_crash():
    session = SessionLifecycle()
    session.process_exit('monitor', 1)
    session.shutdown()
    session.process_exit('bridge', -11)
    session.process_exit('gazebo', 0)
    result = session.status()
    assert result['status'] == 'failed'
    assert result['component'] == 'monitor'
    assert result['first_failure']['returncode'] == 1
    assert result['shutdown_errors'][0]['returncode'] == -11


def test_shutdown_summary_keeps_crashes_abnormal():
    session = SessionLifecycle()
    session.shutdown()
    session.process_exit('camera ros_gz_bridge', -11)
    status = session.status()
    assert status['status'] == 'stopped'
    assert not status['clean_shutdown']
    assert status['shutdown_errors'][0]['returncode'] == -11


def test_shutdown_complete_waits_for_scheduled_and_running_components():
    session = SessionLifecycle(['PX4', 'QGC'])
    session.process_scheduled('PX4')
    session.process_started('PX4')
    session.process_scheduled('QGC')
    session.shutdown()
    status = session.status()
    assert status['status'] == 'stopped'
    assert status['clean_shutdown'] is True
    assert status['shutdown_complete'] is False
    assert status['pending_components'] == ['PX4', 'QGC']
    session.process_exit('PX4', 130)
    assert session.status()['shutdown_complete'] is False
    session.process_exit('QGC', 0)
    status = session.status()
    assert status['shutdown_complete'] is True
    assert status['pending_components'] == []


def test_pending_components_are_canceled_on_shutdown():
    session = SessionLifecycle(['delayed'])
    assert session.status()['component_states'] == {'delayed': 'pending'}
    session.shutdown()
    status = session.status()
    assert status['component_states'] == {'delayed': 'canceled'}
    assert status['shutdown_complete'] is True


def test_scheduled_is_not_canceled_by_shutdown_alone():
    session = SessionLifecycle(['starting'])
    session.process_scheduled('starting')
    session.shutdown()
    status = session.status()
    assert status['component_states']['starting'] == 'scheduled'
    assert status['shutdown_complete'] is False


def test_scheduled_without_async_task_can_be_canceled_explicitly():
    session = SessionLifecycle(['starting'])
    session.process_scheduled('starting')
    session.process_canceled('starting', allow_scheduled=True)
    session.shutdown()
    status = session.status()
    assert status['component_states']['starting'] == 'canceled'
    assert status['shutdown_complete'] is True


def test_start_failure_blocks_until_other_components_exit():
    session = SessionLifecycle(['PX4', 'monitor'])
    session.process_scheduled('PX4')
    session.process_scheduled('monitor')
    assert session.process_start_failed('PX4') == 'PX4 failed to start'
    assert session.status()['status'] == 'failed'
    assert session.status()['shutdown_complete'] is False
    session.shutdown()
    session.process_exit('monitor', 0)
    status = session.status()
    assert status['status'] == 'failed'
    assert status['shutdown_complete'] is True
    assert status['component_states']['PX4'] == 'start_failed'


def test_degraded_start_failure_does_not_fail_the_session():
    session = SessionLifecycle(['seeker'])
    session.process_scheduled('seeker')
    assert session.process_start_failed('seeker', degraded=True) is None
    assert session.status()['status'] == 'running'
    session.shutdown()
    status = session.status()
    assert status['status'] == 'stopped'
    assert status['shutdown_complete'] is True


def test_exit_without_start_event_is_terminal():
    session = SessionLifecycle()
    session.process_exit('PX4', 0)
    assert session.status()['component_states'] == {'PX4': 'exited'}
    session.shutdown()
    assert session.status()['shutdown_complete'] is True


def test_duplicate_exit_is_idempotent():
    session = SessionLifecycle()
    session.process_exit('PX4', 1)
    session.process_exit('PX4', 1)
    assert len(session.component_exits) == 1
    assert session.failure == 'PX4 exited with code 1'


def test_write_status_is_atomic_and_read_status_tolerates_partial(tmp_path):
    path = tmp_path/'session-status.json'
    write_status(path, {'value': 1})
    write_status(path, {'value': 2})
    assert json.loads(path.read_text()) == {'value': 2}
    assert not (tmp_path/'session-status.json.tmp').exists()
    path.write_text('{"value":')
    assert read_status(path) is None
