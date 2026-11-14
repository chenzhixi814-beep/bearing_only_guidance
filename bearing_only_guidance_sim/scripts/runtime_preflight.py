#!/usr/bin/env python3
"""Validate the exact inherited Python/ROS environment before starting SITL."""
import argparse
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import traceback

ENVIRONMENT_KEYS = (
    'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH',
)
MESSAGE_TYPES = (
    ('simulation_interfaces.msg', 'EntityState'),
    ('px4_msgs.msg', 'SensorCombined'),
    ('rosgraph_msgs.msg', 'Clock'),
    ('bearing_only_guidance_msgs.msg', 'TruthSnapshot'),
    ('bearing_only_guidance_msgs.msg', 'BearingObservation'),
    ('bearing_only_guidance_msgs.msg', 'LosRateNed'),
    ('bearing_only_guidance_msgs.msg', 'LosEstimate'),
)


def environment_details():
    return {
        'python_executable': sys.executable,
        'python_version': sys.version,
        'environment': {key: os.environ.get(key) for key in ENVIRONMENT_KEYS},
    }


def probe(prefix):
    """Import and serialize in a fresh interpreter, without creating ROS nodes."""
    details = environment_details()
    details.update(ok=False, stage='package lookup', prefixes={}, modules={})
    try:
        from ament_index_python.packages import get_package_prefix
        for name in ('bearing_only_guidance_sim', 'bearing_only_guidance_msgs'):
            details['prefixes'][name] = get_package_prefix(name)
        details['stage'] = 'rclpy import'
        import rclpy
        from rclpy.serialization import serialize_message
        details['modules']['rclpy'] = rclpy.__file__
        details['serialized_bytes'] = {}
        for module_name, class_name in MESSAGE_TYPES:
            details['stage'] = f'import and serialize {module_name}.{class_name}'
            module = importlib.import_module(module_name)
            details['modules'][module_name] = module.__file__
            message = getattr(module, class_name)()
            details['serialized_bytes'][class_name] = len(serialize_message(message))
        for module_name in ('cv2', 'gz.msgs.image_pb2', 'gz.transport', 'gz.msgs.boolean_pb2',
                            'gz.msgs.entity_factory_pb2', 'gz.msgs.empty_pb2',
                            'gz.msgs.scene_pb2'):
            details['stage'] = f'import {module_name}'
            module = importlib.import_module(module_name)
            details['modules'][module_name] = module.__file__
        details['stage'] = 'Gazebo sampler library'
        library = Path(prefix) / 'lib/libguidance_truth_system.so'
        details['sampler_library'] = str(library)
        if not library.is_file():
            raise FileNotFoundError(f'Missing sampler library: {library}')
        details['stage'] = 'C++ runtime executable'
        executable = Path(prefix) / 'lib/bearing_only_guidance_sim/core_nodes'
        if not executable.is_file() or not os.access(executable, os.X_OK):
            raise RuntimeError(f'Missing or non-executable runtime: {executable}; rebuild bearing_only_guidance_sim')
        details.update(ok=True, stage='complete')
    except Exception as exc:
        details['error_type'] = type(exc).__name__
        details['error'] = str(exc)
        details['traceback'] = traceback.format_exc()
    return details


def run_preflight(prefix, log_dir, *, timeout=15, env=None):
    """Run the same interpreter/environment used by launch ExecuteProcess nodes."""
    log_dir = Path(log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    report_path = log_dir / 'preflight.json'
    text_path = log_dir / 'preflight.log'
    cmd = [sys.executable, str(Path(__file__).resolve()), '--probe', str(prefix)]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)
        try:
            details = json.loads(result.stdout)
        except (ValueError, TypeError):
            details = {'ok': False, 'stage': 'probe process', 'error_type': 'ProbeError',
                       'error': result.stderr.strip() or result.stdout.strip() or 'No JSON result'}
        details['returncode'] = result.returncode
        details['stderr'] = result.stderr
        if result.returncode:
            details['ok'] = False
    except subprocess.TimeoutExpired as exc:
        details = {'ok': False, 'stage': 'probe process', 'error_type': 'TimeoutExpired',
                   'error': f'Runtime checks exceeded {timeout} wall seconds',
                   'stdout': (exc.stdout or b'').decode(errors='replace'),
                   'stderr': (exc.stderr or b'').decode(errors='replace')}
    except OSError as exc:
        details = {'ok': False, 'stage': 'probe process', 'error_type': type(exc).__name__,
                   'error': str(exc)}
    details['selected_sim_prefix'] = str(prefix)
    details.setdefault('python_executable', sys.executable)
    details.setdefault('python_version', sys.version)
    details.setdefault('environment', {key: (env if env is not None else os.environ).get(key)
                                       for key in ENVIRONMENT_KEYS})
    report_path.write_text(json.dumps(details, indent=2) + '\n')
    text_path.write_text(json.dumps(details, indent=2) + '\n')
    if not details['ok']:
        raise RuntimeError(
            f"Runtime preflight failed at {details['stage']}: "
            f"{details.get('error_type', 'Error')}: {details.get('error', 'unknown failure')}\n"
            f'Python: {sys.executable}\nSelected simulation prefix: {prefix}\n'
            'In the terminal used to launch, run:\n'
            '  cd /home/lazzzy/Projects/ros2_ws\n'
            '  source /opt/ros/lyrical/setup.bash\n'
            '  source install/setup.bash\n'
            'If messages or the sampler have not been built, first run:\n'
            '  colcon build --packages-up-to bearing_only_guidance_sim --cmake-args '
            '-DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3\n'
            'Then source install/setup.bash again.\n'
            f'Diagnostics: {text_path}')
    return details


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', required=True, type=Path)
    args = parser.parse_args()
    result = probe(args.probe)
    print(json.dumps(result))
    raise SystemExit(0 if result['ok'] else 1)
