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
from session_lifecycle import SessionLifecycle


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
    reports = list((tmp_path / 'ros_logs').rglob('preflight.json'))
    assert len(reports) == 1
    assert not json.loads(reports[0].read_text())['ok']
    assert list((tmp_path / 'ros_logs').rglob('startup-error.log'))


def test_real_traceback_is_on_screen_and_in_launch_log(tmp_path):
    script = tmp_path / 'failing_launch.py'
    script.write_text('''
import sys
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
service = LaunchService()
service.include_launch_description(LaunchDescription([
    ExecuteProcess(cmd=[sys.executable, '-c', 'raise RuntimeError("SYNTHETIC_TRACEBACK_TEST")'], output='both')]))
service.run()
''')
    env = dict(os.environ, ROS_LOG_DIR=str(tmp_path / 'logs'))
    result = subprocess.run([sys.executable, str(script)], env=env, capture_output=True,
                            text=True, timeout=10)
    screen = result.stdout + result.stderr
    logs = '\n'.join(path.read_text() for path in (tmp_path / 'logs').rglob('launch.log'))
    for output in (screen, logs):
        assert 'Traceback (most recent call last)' in output
        assert 'RuntimeError: SYNTHETIC_TRACEBACK_TEST' in output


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


def test_vehicle_defaults_and_explicit_overrides():
    """Resolve real launch declarations, including an intentionally empty override."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.substitutions import LaunchConfiguration
    launch_file = SCRIPTS.parent / 'launch/sitl.launch.py'
    spec = importlib.util.spec_from_file_location('sitl_defaults_under_test', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    declarations = [action for action in module.generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument)]
    for override in (None, '/tmp/explicit-performance.yaml', ''):
        context = LaunchContext()
        if override is not None:
            context.launch_configurations['vehicle_performance_config'] = override
        for declaration in declarations:
            declaration.execute(context)
        selected = LaunchConfiguration('vehicle_performance_config').perform(context)
        if override is None:
            assert Path(selected).name == 'custom_drone.yaml'
            assert Path(selected).is_file()
        else:
            assert selected == override
        assert LaunchConfiguration('enable_guidance').perform(context) == 'true'
        assert LaunchConfiguration('enable_seeker').perform(context) == 'true'
        assert LaunchConfiguration('enable_los_estimator').perform(context) == 'true'
        assert Path(LaunchConfiguration('guidance_config').perform(context)).name == 'guidance.yaml'
