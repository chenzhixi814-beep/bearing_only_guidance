"""Start PX4 Gazebo SITL, QGC, and the ROS 2 Foxglove Bridge."""

import os
import math
import shlex
import shutil
import socket
import sys
import traceback
import json
import yaml
from dataclasses import asdict
from pathlib import Path

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.logging import get_logger, launch_config
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_config import load_target_config  # noqa: E402
from environment_manifest import capture
from runtime_preflight import run_preflight
from session_lifecycle import SessionLifecycle, write_status
from tracked_process import TrackedExecuteProcess
from camera_up import prepare_camera, load_camera_config, resolve_camera_geometry, CameraModel
from guidance_core import load_limits
from vehicle_performance import load_performance, prepare_performance
from guidance_math import camera_optical_quaternion
from vehicle_identity import MODEL_NAME, ENTITY_NAME, AIRFRAME_ID
from vehicle_parameters import load_parameters, snapshot_vehicle, sha256
from install_custom_airframe import check_built, NAME as AIRFRAME_NAME
from backend_selection import resolve_backends, expected_component_states
from onboard_backend import load_control_config, probe_runtime
from vision_v1 import LOOPBACK, load_vision_config
from yolo_preview import load_config as load_yolo_config
from session_recording import default_data_dir, relocate_session, source_root


# SDL's default gamepad mapping treats the TX16S throttle (a2) as a trigger.
# Triggers expose only 0..32767, while QGC calibration needs -32768..32767.
_TX16S_SDL_MAPPING = (
    '030055ac09120000544f000011010000,OpenTX TX16SMK3 Joystick,'
    'a:b0,b:b1,x:b3,y:b4,back:b10,guide:b12,start:b11,'
    'leftstick:b13,rightstick:b14,leftshoulder:b6,rightshoulder:b7,'
    'leftx:a0,lefty:a1,rightx:a3,righty:a2,righttrigger:a5,'
)
_PX4_LOCAL_PORT = 14580
_PX4_REMOTE_PORT = 14540

_ROS_WORDMARK = r""" _____      ____      _____          ___
|  __ \    / __ \    / ____|        |__ \
| |__) |  | |  | |  | (___             ) |
|  _  /   | |  | |   \___ \           / /
| | \ \   | |__| |   ____) |         / /_
|_|  \_\   \____/   |_____/         |____|"""

_QGC_WORDMARK = r"""  ____      _____     _____
 / __ \    / ____|   / ____|
| |  | |  | |  __   | |
| |  | |  | | |_ |  | |
| |__| |  | |__| |  | |____
 \___\_\   \_____/   \_____|"""

_ROS_OFFBOARD_WORDMARK = (
    r"""[BACKEND] ROS 2 Offboard
  ____    ______   ______   ____     ____       _      _____    _____
 / __ \  |  ____| |  ____| |  _ \   / __ \     / \    |  __ \  |  __ \
| |  | | | |__    | |__    | |_) | | |  | |   / _ \   | |__) | | |  | |
| |  | | |  __|   |  __|   |  _ <  | |  | |  / /_\ \  |  _  /  | |  | |
| |__| | | |      | |      | |_) | | |__| | |  ___  | | | \ \  | |__| |
 \____/  |_|      |_|      |____/   \____/  |_|   |_| |_|  \_\ |_____/"""
)

_ONBOARD_WORDMARK = (
    r"""[BACKEND] Onboard
  ____    _   _   ____     ____       _      _____    _____
 / __ \  | \ | | |  _ \   / __ \     / \    |  __ \  |  __ \
| |  | | |  \| | | |_) | | |  | |   / _ \   | |__) | | |  | |
| |  | | | . ` | |  _ <  | |  | |  / /_\ \  |  _  /  | |  | |
| |__| | | |\  | | |_) | | |__| | |  ___  | | | \ \  | |__| |
 \____/  |_| \_| |____/   \____/  |_|   |_| |_|  \_\ |_____/"""
)

_PROCESS_WORDMARKS = {
    'QGC': _QGC_WORDMARK,
    'guidance_node': _ROS_OFFBOARD_WORDMARK,
    'onboard_backend': _ONBOARD_WORDMARK,
}


def _executable(name):
    path = shutil.which(name)
    if path is None:
        raise RuntimeError(f'{name} is not on PATH')
    return path


def _foxglove_prefix():
    local_prefix = (
        Path(get_package_share_directory('bearing_only_guidance_sim'))
        / 'third_party/foxglove_bridge_lyrical/opt/ros/lyrical'
    )
    prefixes = [local_prefix]
    try:
        prefixes.append(Path(get_package_prefix('foxglove_bridge')))
    except PackageNotFoundError:
        pass

    for prefix in prefixes:
        executable = prefix / 'lib/foxglove_bridge/foxglove_bridge'
        if executable.is_file():
            return prefix, executable

    raise RuntimeError(
        'foxglove_bridge is unavailable. Run the project installer at '
        'bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh, '
        'then rebuild bearing_only_guidance_sim.'
    )


def _start(context):
    # Persist errors raised before any ExecuteProcess has been scheduled.
    try:
        return _start_session(context)
    except Exception:
        path = Path(launch_config.log_dir) / 'startup-error.log'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(traceback.format_exc())
        get_logger('sitl').error(f'[STARTUP FAILED] Diagnostics: {path}')
        raise


def _start_session(context):
    run_dir = relocate_session(launch_config.log_dir, LaunchConfiguration('data_dir').perform(context))
    # Child rclpy logs belong to this session too; launch retains its alias.
    os.environ['ROS_LOG_DIR'] = str(run_dir / 'node_logs')
    print(f'[SESSION DATA] {run_dir}', flush=True)
    px4_dir = Path(LaunchConfiguration('px4_dir').perform(context)).expanduser()
    qgc_appimage = Path(LaunchConfiguration('qgc_appimage').perform(context)).expanduser()
    camera_follow = LaunchConfiguration('camera_follow').perform(context).lower()
    world = LaunchConfiguration('world').perform(context)
    qgc_display_backend = LaunchConfiguration('qgc_display_backend').perform(context).lower()
    foxglove_port = LaunchConfiguration('foxglove_port').perform(context)
    package_share = Path(get_package_share_directory('bearing_only_guidance_sim'))
    for name in ('target', 'target_path', 'target_speed', 'target_route_offset'):
        if name in context.launch_configurations:
            raise ValueError(f'{name} is retired; use target_config YAML (motion.mode and its preset)')
    config = load_target_config(LaunchConfiguration('target_config').perform(context))
    def enabled(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ('true', 'false'):
            raise RuntimeError(f'{name} must be true or false')
        return value == 'true'
    record_data = enabled('record_data')
    trace_gazebo_timing = enabled('trace_gazebo_timing')
    enable_qgc = enabled('enable_qgc')
    enable_bridge = enabled('enable_bridge')
    enable_gui = enabled('enable_gui')
    enable_camera = enabled('enable_camera')
    guidance_backend = LaunchConfiguration('guidance_backend').perform(context).strip().lower()
    enable_yolo = enabled('enable_yolo')
    if enable_yolo:
        if not enable_camera:
            raise RuntimeError('YOLO preview requires enable_camera:=true')
        yolo_config = Path(LaunchConfiguration('yolo_config').perform(context)).expanduser().resolve()
        yolo_model, yolo_python, yolo_settings = load_yolo_config(
            yolo_config, model_override=LaunchConfiguration('yolo_model').perform(context),
            python_override=LaunchConfiguration('yolo_python').perform(context))
        context.launch_configurations.update(
            yolo_config=str(yolo_config), yolo_model=yolo_model, yolo_python=yolo_python)
        print('[CONFIG] YOLO display-only preview enabled', flush=True)
    enable_guidance = enabled('enable_guidance')
    enable_seeker = enabled('enable_seeker')
    for name in ('guidance_method', 'guidance_speed', 'guidance_interface_test',
                 'constraint_mode', 'pn_gain', 'pn_forward_accel', 'pn_accel_max'):
        if name in context.launch_configurations:
            raise RuntimeError(f'{name} is retired; use guidance_config YAML (PN attitude only)')
    if 'parameter_baseline' in context.launch_configurations:
        raise ValueError('parameter_baseline 已移除；请使用 vehicle_performance_config 指定完整机型配置')
    performance_path = LaunchConfiguration('vehicle_performance_config').perform(context)
    # ros2 launch rejects a bare name:=; accept a literal quoted empty value.
    if performance_path in ("''", '""'):
        performance_path = ''
        context.launch_configurations['vehicle_performance_config'] = ''
    if not performance_path:
        raise ValueError('vehicle_performance_config cannot be empty; use native make px4_sitl gz_x500 for X500')
    performance = load_performance(performance_path)
    check_built(px4_dir, package_share / 'environment/px4/airframes' / AIRFRAME_NAME)
    limits = load_limits(LaunchConfiguration('guidance_config').perform(context), vehicle=performance)
    los_required = enable_guidance and (
        guidance_backend == 'onboard' or not limits['methods']['pn']['truth'])
    backends = resolve_backends(
        guidance_backend=guidance_backend,
        enable_guidance=enable_guidance,
        enable_los_estimator=enabled('enable_los_estimator'),
        enable_seeker=enable_seeker,
        los_required=los_required)
    onboard_active = backends.onboard_active
    ros_guidance = backends.ros_guidance
    ros_estimator = backends.ros_estimator
    enable_seeker = backends.enable_seeker
    los_config = LaunchConfiguration('los_estimator_config').perform(context)
    from los_estimator_config import load_config as load_los_config
    estimator_config = load_los_config(los_config) if ros_estimator else None
    if onboard_active:
        source = source_root(package_share)
        build_hint = source / 'rk3588_onboard/tools/build_runtime.sh'
        onboard_runtime = Path(LaunchConfiguration('onboard_runtime').perform(context)).expanduser()
        control_source = Path(LaunchConfiguration('onboard_control_config').perform(context)).expanduser().resolve()
        try:
            onboard_control = load_control_config(control_source)
        except (OSError, ValueError) as exc:
            raise RuntimeError(f'invalid onboard control config {control_source}: {exc}') from exc
        estimator_config = onboard_control['los_estimator']
        onboard_vision_config = Path(LaunchConfiguration('onboard_vision_config').perform(context)).expanduser()
        if not onboard_runtime.is_file() or not os.access(onboard_runtime, os.X_OK):
            raise RuntimeError(
                f'onboard runtime missing or not executable: {onboard_runtime}; '
                f'run sh {build_hint}')
        try:
            probe_runtime(onboard_runtime)
        except RuntimeError as exc:
            raise RuntimeError(f'{exc}; rebuild with sh {build_hint}') from exc
        if not onboard_vision_config.is_file():
            raise RuntimeError(f'onboard vision config missing: {onboard_vision_config}')
        vision_source = onboard_vision_config
        vision_mapping, vision_config = load_vision_config(vision_source)
        onboard_vision_config = run_dir / 'vision.resolved.json'
        onboard_baud = LaunchConfiguration('onboard_baud').perform(context)
        if onboard_baud not in ('57600', '115200', '460800', '921600'):
            raise RuntimeError('onboard_baud must be 57600/115200/460800/921600')
        onboard_seconds = LaunchConfiguration('onboard_seconds').perform(context)
        if not onboard_seconds.isdecimal() or not 1 <= int(onboard_seconds) <= 3600:
            raise RuntimeError('onboard_seconds must be 1..3600')
        onboard_odometry_delay_ms = LaunchConfiguration('onboard_odometry_delay_ms').perform(context)
        try:
            delay_ms = float(onboard_odometry_delay_ms)
        except ValueError as exc:
            raise RuntimeError('onboard_odometry_delay_ms must be numeric') from exc
        if not 0 <= delay_ms <= 100:
            raise RuntimeError('onboard_odometry_delay_ms must be 0..100')
    else:
        onboard_runtime = onboard_vision_config = None
        onboard_baud = onboard_seconds = onboard_odometry_delay_ms = None
    world_timeout = LaunchConfiguration('world_timeout').perform(context)
    init_timeout = LaunchConfiguration('init_timeout').perform(context)
    imu_timeout = LaunchConfiguration('imu_timeout').perform(context)
    for value in (world_timeout, init_timeout, imu_timeout):
        if not 0 < float(value) < float('inf'):
            raise RuntimeError('timeouts must be finite and positive')

    if not (px4_dir / 'Makefile').is_file():
        raise RuntimeError(f'PX4 source directory is missing or has no Makefile: {px4_dir}')
    if enable_qgc and not qgc_appimage.is_file():
        raise RuntimeError(f'QGC AppImage does not exist: {qgc_appimage}')
    if enable_qgc and not qgc_appimage.stat().st_mode & 0o111:
        raise RuntimeError(f'QGC AppImage is not executable: {qgc_appimage}')
    if camera_follow not in ('true', 'false'):
        raise RuntimeError("camera_follow must be 'true' or 'false'")
    if not world or '/' in world or not (px4_dir / 'Tools/simulation/gz/worlds' / f'{world}.sdf').is_file():
        raise RuntimeError(f'Gazebo world is unavailable in PX4 source: {world}')
    if qgc_display_backend not in ('auto', 'wayland', 'xcb'):
        raise RuntimeError("qgc_display_backend must be 'auto', 'wayland', or 'xcb'")
    if not foxglove_port.isdecimal() or not 1 <= int(foxglove_port) <= 65535:
        raise RuntimeError('foxglove_port must be a TCP port from 1 to 65535')
    camera_config = load_camera_config(LaunchConfiguration('camera_config').perform(context))
    if onboard_active:
        camera_config['tilt_deg'] = onboard_control['camera_tilt_deg']
    camera_tilt = math.radians(camera_config['tilt_deg'])
    qw, qx, qy, qz = camera_optical_quaternion(camera_tilt)
    run_dir.mkdir(parents=True, exist_ok=True)
    camera_path = str(run_dir / 'camera.resolved.yaml')
    if ros_estimator or onboard_active:
        los_config = str(run_dir / 'los_estimator.resolved.yaml')
        Path(los_config).write_text(yaml.safe_dump(estimator_config))
    guidance_path = str(run_dir / 'guidance.resolved.yaml')
    runtime = run_preflight(get_package_prefix('bearing_only_guidance_sim'), run_dir)
    agent_executable = _executable('MicroXRCEAgent')
    foxglove_prefix, foxglove_executable = _foxglove_prefix() if enable_bridge else (Path('/'), Path('/bin/true'))
    ports = [('0.0.0.0', 8888, socket.SOCK_DGRAM)]
    if enable_bridge:
        ports.append(('0.0.0.0', int(foxglove_port), socket.SOCK_STREAM))
    if onboard_active:
        onboard_ports = (_PX4_LOCAL_PORT, _PX4_REMOTE_PORT, vision_mapping.port)
        if len(set(onboard_ports + (8888,))) != 4:
            raise RuntimeError(f'vision port {vision_mapping.port} conflicts with a SITL UDP port')
        ports.extend((LOOPBACK, port, socket.SOCK_DGRAM) for port in onboard_ports)
    for address, port, kind in ports:
        with socket.socket(socket.AF_INET, kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind((address, port))
            except OSError as exc:
                raise RuntimeError(f'Port {port} is already occupied: {exc}') from exc
    onboard_config_evidence = {}
    if onboard_active:
        onboard_vision_config.write_text(json.dumps(vision_config, indent=2) + '\n')
        onboard_config_evidence['onboard_effective'] = {
            'runtime': str(onboard_runtime.resolve()),
            'runtime_sha256': sha256(onboard_runtime),
            'control_source': str(control_source),
            'control_sha256': sha256(control_source),
            'vision_source': str(vision_source.resolve()),
            'vision_snapshot': str(onboard_vision_config),
            'vision_address': LOOPBACK,
            'vision_port': vision_mapping.port,
            'px4_local_port': _PX4_LOCAL_PORT,
            'px4_remote_port': _PX4_REMOTE_PORT,
        }
    _executable('gz')

    lifecycle = SessionLifecycle()
    status_path = run_dir / 'session-status.json'
    write_status(status_path, lifecycle.status())

    overlay = run_dir / 'models'
    calibration = prepare_performance(px4_dir, overlay, performance,
        Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib/libguidance_quadratic_drag.so')
    final_base = overlay / MODEL_NAME / 'model.sdf'
    limits['hover_thrust'] = calibration['hover_thrust']
    limits['thrust_calibration'] = calibration
    if not limits['thrust_min'] < limits['hover_thrust'] < limits['thrust_max']:
        raise RuntimeError('calibrated hover thrust is outside configured thrust bounds')
    vehicle_model, vehicle_entity = MODEL_NAME, ENTITY_NAME
    camera_processes = []
    camera_env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join([str(overlay), os.environ.get('GZ_SIM_RESOURCE_PATH', '')])}
    camera_dds_env = {}
    if enable_camera:
        bridge_exe = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
        tf_exe = Path(get_package_prefix('tf2_ros')) / 'lib/tf2_ros/static_transform_publisher'
        for executable in (bridge_exe, tf_exe):
            if not executable.is_file():
                raise RuntimeError(f'Camera dependency missing: {executable}')
        overlay, bridge_config, camera_config = prepare_camera(
            final_base, run_dir, camera_config, native_seeker=enable_yolo)
        camera_env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join([
            str(overlay), os.environ.get('GZ_SIM_RESOURCE_PATH', '')])}
        # Fast DDS defaults to a ~512 KiB SHM segment, smaller than one RGB frame.
        # Apply the same participant profile to the publisher and image consumers.
        dds_profile = run_dir / 'camera_fastdds.xml'
        shutil.copy2(package_share / 'config/camera_fastdds.xml', dds_profile)
        camera_dds_env = {'FASTDDS_DEFAULT_PROFILES_FILE': str(dds_profile)}
        (run_dir / 'camera.environment.json').write_text(json.dumps(
            {**camera_env, **camera_dds_env}, indent=2))
        camera_processes = [
            TrackedExecuteProcess(cmd=[str(bridge_exe), '--ros-args', '-p', f'config_file:={bridge_config}',
                                '-p', 'use_sim_time:=true'], additional_env=camera_dds_env, output='both',
                                lifecycle=lifecycle, component_name='camera ros_gz_bridge',
                                status_path=status_path),
            TrackedExecuteProcess(cmd=[str(tf_exe), '--x', str(camera_config['position_flu_m'][0]), '--y', str(camera_config['position_flu_m'][1]), '--z', str(camera_config['position_flu_m'][2]),
                                '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(qw),
                                '--frame-id', 'base_link', '--child-frame-id', camera_config['frame_id'],
                                '--ros-args', '-p', 'use_sim_time:=true'], output='both',
                                lifecycle=lifecycle, component_name='camera optical static TF',
                                status_path=status_path)]

    if enable_camera:
        camera_processes.append(TrackedExecuteProcess(
            cmd=[sys.executable, str(package_share / 'scripts/camera_fov_overlay.py'),
                 '--camera-config', camera_path,
                 *(['--yolo-model', yolo_model, '--yolo-python', yolo_python,
                    '--yolo-settings', json.dumps(yolo_settings),
                    '--yolo-output', str(run_dir)] if enable_yolo else [])],
            additional_env=camera_dds_env, output='both',
            lifecycle=lifecycle, component_name='camera FOV overlay',
            status_path=status_path))

    target_config_path = str(run_dir / 'targets.resolved.yaml')
    Path(target_config_path).write_text(yaml.safe_dump(config, sort_keys=False))
    environment = capture(px4_dir, qgc_appimage, runtime=runtime,
                          package_share=package_share, prefix=get_package_prefix('bearing_only_guidance_sim'))
    (run_dir / 'environment.json').write_text(json.dumps(environment, indent=2))
    camera_config = resolve_camera_geometry(camera_config, final_base)
    Path(camera_path).write_text(yaml.safe_dump(camera_config))
    video_camera = CameraModel(camera_config, view='video')
    seeker_camera = CameraModel(camera_config, view='seeker')
    (run_dir / 'camera.resolved.json').write_text(json.dumps(dict(camera_config,
        video_width=video_camera.width, video_height=video_camera.height,
        seeker_width=seeker_camera.width, seeker_height=seeker_camera.height,
        native_seeker_enabled=enable_camera and enable_yolo,
        com_to_optical_frd_m=video_camera.lever_frd), indent=2))
    seeker_fov = camera_config['seeker_fov']
    print(f"[CONFIG] camera tilt={camera_config['tilt_deg']:.1f}deg "
          f"seeker_fov={seeker_fov['horizontal_fov_deg']:g}x{seeker_fov['vertical_fov_deg']:g}deg "
          f"video={video_camera.width}x{video_camera.height} "
          f"seeker={seeker_camera.width}x{seeker_camera.height}@{camera_config['rate']:g}Hz "
          '-> camera.resolved.json', flush=True)
    active_guidance = onboard_control['guidance'] if onboard_active else limits
    Path(guidance_path).write_text(yaml.safe_dump(active_guidance))
    from resolved_core_config import export_resolved_core
    guidance_files = 'guidance.resolved.yaml'
    if ros_guidance or ros_estimator or onboard_active:
        # Retain shared-core replay fields for session tools. The board reads control_source.
        export_resolved_core(run_dir / 'core.resolved.json', limits | active_guidance, camera_config, estimator_config)
        guidance_files += ', core.resolved.json'
    if enable_guidance or not enable_yolo:
        pn = active_guidance['methods']['pn']
        source = 'truth' if pn['truth'] else 'los'
        print(f"[CONFIG] guidance pn.source={source} gain={pn['gain']:g} "
              f"accel_max={active_guidance['accel_max']:g}m/s² "
              f"hover={active_guidance['hover_thrust']:.4f} "
              f"thrust=[{active_guidance['thrust_min']:g},{active_guidance['thrust_max']:g}] "
              f"px4.speed_max={limits['speed_max']:g}m/s "
              f"-> {guidance_files}", flush=True)
    px4_parameter_overrides = {
        'PX4_PARAM_SYS_AUTOSTART': str(AIRFRAME_ID),
        'PX4_PARAM_MAV_SYS_ID': '1',
        'PX4_PARAM_MAV_COMP_ID': '1',
        'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
        # Gazebo GPS is sampled at publish time. Without this, PX4 back-dates
        # timestamp_sample by SENS_GPS0_DELAY (default 110 ms), which biases
        # GNSS velocity fusion during high-acceleration flight.
        'PX4_PARAM_SENS_GPS0_DELAY': '0',
        # FPV-style low-throttle authority on roll, pitch and yaw.
        'PX4_PARAM_MC_AIRMODE': '2',
        'PX4_PARAM_MAN_ARM_GESTURE': '0',
        # Disable aggregate speed knobs so they cannot overwrite these limits.
        'PX4_PARAM_MPC_XY_VEL_ALL': '-1',
        'PX4_PARAM_MPC_Z_VEL_ALL': '-1',
        'PX4_PARAM_MPC_XY_VEL_MAX': str(limits['speed_max']),
        'PX4_PARAM_MPC_Z_VEL_MAX_UP': str(limits['speed_max']),
        'PX4_PARAM_MPC_Z_VEL_MAX_DN': str(limits['speed_max']),
    }
    if onboard_active:
        px4_parameter_overrides['PX4_PARAM_MAV_FWDEXTSP'] = '1'
        # Let the onboard SITL standby wait for a target without an arming timeout.
        px4_parameter_overrides['PX4_PARAM_COM_DISARM_PRFLT'] = '-1'
    if performance:
        # Vertical limits are independent vehicle parameters.
        for name, key in (('MPC_Z_VEL_MAX_UP', 'speed_max_up'), ('MPC_Z_VEL_MAX_DN', 'speed_max_down')):
            px4_parameter_overrides['PX4_PARAM_' + name] = str(performance[key])
        px4_parameter_overrides.update({
            'PX4_PARAM_FD_FAIL_R': str(performance['failure_angle_deg']),
            'PX4_PARAM_FD_FAIL_P': str(performance['failure_angle_deg'])})
    px4_parameter_overrides.update(PX4_PARAM_FD_FAIL_R='0', PX4_PARAM_FD_FAIL_P='0')
    attitude_guidance = active_guidance.get('attitude_guidance', {})
    attitude_mode = attitude_guidance.get('mode', 'pn')
    blend_weight = attitude_guidance.get('blend_weight', 0.5)
    (run_dir / 'guidance_interface.resolved.json').write_text(json.dumps(dict(
        interface='attitude', attitude_mode=attitude_mode, blend_weight=blend_weight,
        blend_weight_effective={'pn':0., 'center':1., 'blend':blend_weight}[attitude_mode],
        configured_failure_angle_deg=performance['failure_angle_deg'] if performance else None,
        effective_fd_request={k: v for k, v in px4_parameter_overrides.items() if 'FD_FAIL_' in k}), indent=2))
    if performance and calibration.get('allocation_parameters'):
        px4_parameter_overrides.update({'PX4_PARAM_'+name: str(value)
            for name, value in calibration['allocation_parameters'].items()})
    px4_parameter_overrides.update({'PX4_PARAM_THR_MDL_FAC': '1'})
    for i in range(1, 5):
        px4_parameter_overrides[f'PX4_PARAM_SIM_GZ_EC_MIN{i}'] = '0'
        px4_parameter_overrides[f'PX4_PARAM_SIM_GZ_EC_MAX{i}'] = str(calibration['max_rot_velocity'])
    px4_parameter_overrides.update({
        'PX4_PARAM_MPC_ACC_DECOUPLE': '1',
        'PX4_PARAM_MPC_THR_HOVER': str(limits['hover_thrust']),
        'PX4_PARAM_MPC_THR_MIN': str(limits['thrust_min']),
        'PX4_PARAM_MPC_THR_MAX': str(limits['thrust_max']),
    })
    parameters = load_parameters(performance,
        forced={key.removeprefix('PX4_PARAM_') for key in px4_parameter_overrides})
    snapshot_vehicle(performance_path, run_dir)
    import subprocess
    record = dict(path=str(Path(performance_path).resolve()), config_sha256=sha256(performance_path),
        vehicle=MODEL_NAME, airframe_id=AIRFRAME_ID, parameters=parameters, vehicle_id=1, component_id=1,
        px4_head=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=px4_dir, text=True).strip())
    (run_dir / 'vehicle_parameters.resolved.json').write_text(json.dumps(record, indent=2))
    px4_parameter_overrides.update({'PX4_PARAM_'+name: str(value) for name,value in parameters.items()})
    (run_dir / 'launch.resolved.json').write_text(json.dumps({
        name: LaunchConfiguration(name).perform(context) for name in (
            'record_data', 'trace_gazebo_timing', 'data_dir', 'px4_dir', 'qgc_appimage', 'camera_follow', 'world', 'qgc_display_backend',
            'foxglove_port', 'enable_qgc', 'enable_bridge', 'enable_gui', 'enable_seeker',
            'world_timeout', 'init_timeout', 'imu_timeout', 'joystick_mapping',
            'enable_los_estimator', 'los_estimator_config', 'enable_guidance', 'vehicle_performance_config', 'guidance_config',
            'enable_camera', 'enable_yolo', 'yolo_config', 'yolo_model', 'yolo_python',
            'guidance_backend', 'onboard_runtime', 'onboard_control_config', 'onboard_vision_config',
            'onboard_baud', 'onboard_seconds', 'onboard_odometry_delay_ms')
        } | px4_parameter_overrides | {
            'backend_effective': asdict(backends),
            'expected_components': expected_component_states(backends),
        } | onboard_config_evidence, indent=2))
    parameter_dir = run_dir / 'px4_parameters'
    parameter_dir.mkdir(exist_ok=True)
    shutil.copy2(package_share / 'environment/px4/airframes' / AIRFRAME_NAME, parameter_dir / AIRFRAME_NAME)

    qgc_env = {'SDL_GAMECONTROLLERCONFIG': LaunchConfiguration('joystick_mapping').perform(context)}
    if qgc_display_backend == 'wayland' or (
        qgc_display_backend == 'auto' and os.environ.get('XDG_SESSION_TYPE') == 'wayland'
    ):
        # The QGC AppImage launcher forces xcb when it sees a Wayland session.
        # Its Wayland Qt backend avoids joystick packet batching observed with
        # xcb when Gazebo has focus on this machine.
        qgc_env.update({'XDG_SESSION_TYPE': 'x11', 'QT_QPA_PLATFORM': 'wayland'})
    elif qgc_display_backend == 'xcb':
        qgc_env['QT_QPA_PLATFORM'] = 'xcb'

    agent = TrackedExecuteProcess(
        cmd=[agent_executable, 'udp4', '-p', '8888'],
        output={'both': 'log'},
        sigterm_timeout='10',
        lifecycle=lifecycle, component_name='MicroXRCEAgent',
        status_path=status_path,
    )
    foxglove = TrackedExecuteProcess(
        cmd=[str(foxglove_executable), '--ros-args', '-p', f'port:={foxglove_port}',
             '-p', 'topic_whitelist:=["^/(fmu|sim|seeker)/.*$"]',
             '-p', 'sysinfo:=false'],
        additional_env={
            **camera_dds_env,
            'AMENT_PREFIX_PATH': f"{foxglove_prefix}:{os.environ.get('AMENT_PREFIX_PATH', '')}",
            'LD_LIBRARY_PATH': os.pathsep.join([
                str(foxglove_prefix / 'lib'),
                str(foxglove_prefix / 'lib/x86_64-linux-gnu'),
                os.environ.get('LD_LIBRARY_PATH', ''),
            ]),
        },
        output={'both': 'log'},
        sigterm_timeout='10',
        lifecycle=lifecycle, component_name='Foxglove Bridge',
        tracked=enable_bridge, status_path=status_path,
    )
    px4_command = [sys.executable, str(package_share / 'scripts/px4_terminal.py')]
    px4_cwd = px4_dir
    # No MPC_USE_HTE switch in this revision. Stop HTE after rcS, before
    # the interactive shell is available; preserve upstream source scripts.
    startup = run_dir / 'px4_guidance_startup.sh'
    requested = {key.removeprefix('PX4_PARAM_'): value for key, value in px4_parameter_overrides.items()}
    (run_dir / 'px4_parameters.requested.json').write_text(json.dumps(requested, indent=2))
    # Read live values; metadata bounds cannot establish runtime clipping.
    actual_path = shlex.quote(str(run_dir / 'px4_parameters.actual.tsv'))
    hte_path = shlex.quote(str(run_dir / 'px4_hte.actual.txt'))
    checks = [f'printf "{name}\\t" >> {actual_path}\nparam show -q {name} >> {actual_path}'
              for name in requested]
    startup.write_text('. etc/init.d-posix/rcS\nmc_hover_thrust_estimator stop\n'
                       + f': > {actual_path}\n' + '\n'.join(checks)
                       + f'\nmc_hover_thrust_estimator status > {hte_path} 2>&1\n'
                       + 'echo complete > ' + shlex.quote(str(run_dir / 'px4_parameters.initial.complete')) + '\n')
    px4_build = px4_dir / 'build/px4_sitl_default'
    px4_cwd = run_dir / 'px4_rootfs'
    px4_cwd.mkdir()
    # Fresh rootfs: rcS supplies SITL calibration IDs; never inherit shared BSON.
    (px4_cwd / 'gz_env.sh').write_text(
        '. ' + shlex.quote(str(px4_build / 'rootfs/gz_env.sh')) + '\n'
        + 'export PX4_GZ_MODELS=' + shlex.quote(str(overlay)) + '\n')
    px4_command += [str(px4_build / 'bin/px4'), '-w', str(px4_cwd),
                    '-s', str(startup), str(px4_build / 'etc')]
    px4 = TrackedExecuteProcess(
        cmd=px4_command,
        cwd=str(px4_cwd),
        lifecycle=lifecycle, component_name='PX4',
        status_path=status_path,
        additional_env={
            'PX4_SIM_MODEL': 'gz_' + vehicle_model,
            'PX4_RAW_LOG': str(run_dir / 'px4_console.log'),
            'PX4_SYS_AUTOSTART': str(AIRFRAME_ID),
            'PX4_GZ_MODELS': str(overlay),
            'GZ_IP': '127.0.0.1',
            # follow_camera.py owns the follow request. PX4's built-in request
            # would otherwise set a rigid (-2,-2,2) offset with unity gains.
            'PX4_GZ_NO_FOLLOW': '1',
            'PX4_GZ_WORLD': world,
            'PX4_GZ_MODEL_POSE': '0,0,0.2,0,0,0',
            **px4_parameter_overrides,
            **camera_env,
            'BOG_GAZEBO_STEP_TRACE': str(run_dir / 'gazebo-step-timing.csv') if trace_gazebo_timing else '',
            **({'ONBOARD_SHUTDOWN_WAIT_FILE': str(run_dir / 'onboard' / 'px4_release'),
                'PX4_SITL_ODOMETRY_TX_TRACE': str(run_dir / 'px4-odometry-tx.csv'),
                'PX4_SITL_ODOMETRY_TX_PORT': str(_PX4_REMOTE_PORT)}
               if onboard_active else {}),
            'HEADLESS': '' if enable_gui else '1',
            'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join([
                str(Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib'),
                str(package_share / 'scripts'),
                os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            ]),
        },
        output={'both': 'log'},
        sigterm_timeout='35' if onboard_active else '10',
    )
    drone = TrackedExecuteProcess(
        cmd=[
            sys.executable,
            str(package_share / 'scripts/move_target_drone.py'),
            world,
            str(package_share / 'models/target_drone/model.sdf'),
            '--world-timeout', world_timeout,
            target_config_path,
        ],
        output='both',
        lifecycle=lifecycle, component_name='target_drone creation', one_shot=True,
        status_path=status_path,
    )
    release_gate = LaunchConfiguration('target_release_gate').perform(context)
    if release_gate not in ('true', 'false'):
        raise RuntimeError("target_release_gate must be 'true' or 'false'")
    world_system = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/load_world_system.py'),
             world, target_config_path, '--world-timeout', world_timeout, '--vehicle-entity', vehicle_entity]
            + (['--release-gate'] if release_gate == 'true' else []), output='both',
        lifecycle=lifecycle, component_name='world system attachment', one_shot=True,
        status_path=status_path)
    truth = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/sim_truth.py')],
        output='both',
        sigterm_timeout='10',
        lifecycle=lifecycle, component_name='sim_truth', status_path=status_path,
    )
    plotting = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/plot_samples.py')],
        output='both', sigterm_timeout='10',
        lifecycle=lifecycle, component_name='plot_samples', status_path=status_path)
    camera_action = []
    if camera_follow == 'true' and enable_gui:
        camera_action.append(TrackedExecuteProcess(
            cmd=[
                sys.executable,
                str(package_share / 'scripts/follow_camera.py'),
                world,
                vehicle_entity,
            ],
            output='both',
            lifecycle=lifecycle, component_name='camera follow', one_shot=True, degraded=True,
            status_path=status_path,
        ))
    qgc = TrackedExecuteProcess(
        cmd=[str(qgc_appimage)],
        additional_env=qgc_env,
        output={'both': 'log'},
        sigterm_timeout='10',
        lifecycle=lifecycle, component_name='QGC',
        tracked=enable_qgc, status_path=status_path,
    )
    logger = get_logger('sitl')

    target_label = 'YOLO preview target' if enable_yolo and not enable_guidance else 'tracking selection'
    print(f"[STARTING] {target_label}: target_drone ({config['motion']['mode']}); "
          f'component details: {launch_config.log_dir}/launch.log', flush=True)
    print(_ROS_WORDMARK, flush=True)

    def process_started(name):
        def callback(_event, _context):
            lifecycle.process_started(name)
            write_status(status_path, lifecycle.status())
            wordmark = _PROCESS_WORDMARKS.get(name)
            if wordmark:
                print(wordmark, flush=True)
        return callback

    def process_exit(name, *, one_shot=False, degraded=False):
        def callback(event, _context):
            reason = lifecycle.process_exit(name, event.returncode, one_shot=one_shot, degraded=degraded)
            write_status(status_path, lifecycle.status())
            if lifecycle.shutdown_errors and lifecycle.shutdown_errors[-1]['component'] == name:
                logger.error(f'[SHUTDOWN ERROR] {name} exited with code {event.returncode}; logs: {run_dir}')
            if degraded and not lifecycle.stopping and not (one_shot and event.returncode == 0):
                logger.warning(f'[DEGRADED] {name} exited with code {event.returncode}; logs: {run_dir}')
            if reason is None:
                return []
            logger.error(f'[SESSION FAILED] {reason}; logs: {run_dir}')
            return [EmitEvent(event=Shutdown(reason=reason))]
        return callback

    def stop_console(_event, _context):
        lifecycle.shutdown()
        write_status(status_path, lifecycle.status())
        logger.info('[SHUTDOWN] Stopping remaining components')

    def show_px4_output(event):
        # ROS launch buffers unterminated lines; write raw bytes so pxh> stays visible.
        os.write(sys.stdout.fileno(), event.text)

    monitor = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/session_monitor.py'), world,
             '--world-timeout', world_timeout, '--init-timeout', init_timeout,
             '--imu-timeout', imu_timeout,
             *(['--enable-camera'] if enable_camera else []), '--camera-config', camera_path,
             *(['--record-px4-mode'] if onboard_active else []),
             '--bridge-port', foxglove_port if enable_bridge else '0', '--log-dir', str(run_dir)],
        additional_env=camera_dds_env, output='both',
        lifecycle=lifecycle, component_name='session_monitor', status_path=status_path)
    seeker_cmd = [sys.executable, str(package_share / 'scripts/sim_seeker.py'),
                  '--camera-config', camera_path]
    if onboard_active:
        seeker_cmd += ['--vision-config', str(onboard_vision_config)]
    seeker = TrackedExecuteProcess(cmd=seeker_cmd, output='both',
                                   lifecycle=lifecycle, component_name='sim_seeker',
                                   tracked=enable_seeker, status_path=status_path)

    core_executable = str(Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib/bearing_only_guidance_sim/core_nodes')
    estimator_command = [core_executable, 'estimator', str(run_dir / 'core.resolved.json')]
    guidance_command = [core_executable, 'guidance', str(run_dir / 'core.resolved.json')]
    estimator = TrackedExecuteProcess(cmd=estimator_command, output='both',
                                    lifecycle=lifecycle, component_name='los_estimator',
                                    degraded=not los_required, tracked=ros_estimator,
                                    status_path=status_path)

    guidance = TrackedExecuteProcess(cmd=guidance_command, output='both',
                                   lifecycle=lifecycle, component_name='guidance_node',
                                   tracked=ros_guidance, status_path=status_path)

    onboard = None
    if onboard_active:
        onboard = TrackedExecuteProcess(
            cmd=[sys.executable, str(package_share / 'scripts/onboard_backend.py'),
                 '--runtime', str(onboard_runtime),
                 '--config', str(control_source),
                 '--session-parent', str(run_dir / 'onboard'),
                 '--vision-config', str(onboard_vision_config),
                 '--px4-local-port', str(_PX4_LOCAL_PORT),
                 '--px4-remote-port', str(_PX4_REMOTE_PORT),
                 '--baud', str(onboard_baud),
                 '--seconds', str(onboard_seconds),
                 '--odometry-delay-ms', str(onboard_odometry_delay_ms)],
            output='both', sigterm_timeout='30',
            additional_env={'PX4_FIRMWARE_REVISION': environment.get('px4_head', {}).get('stdout') or 'unknown'},
            lifecycle=lifecycle, component_name='onboard_backend',
            status_path=status_path)

    motors = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/motor_monitor.py'), vehicle_entity], output='both',
        lifecycle=lifecycle, component_name='motor_monitor', status_path=status_path)

    from session_recording import recorder_command
    recorder = TrackedExecuteProcess(cmd=recorder_command(run_dir), output='both',
                              sigterm_timeout='30', sigkill_timeout='10',
                              lifecycle=lifecycle, component_name='ROS data recorder',
                              tracked=record_data, status_path=status_path) if record_data else None
    (run_dir / 'recording.json').write_text(json.dumps(dict(
        enabled=record_data, format='mcap', scope='all discoverable ROS topics including hidden topics, excluding image payloads',
        excluded_topic_types=['sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'],
        output=str(run_dir / 'rosbag')), indent=2))
    all_components = [
        *camera_processes, agent, foxglove, px4, drone, world_system,
        truth, plotting, *camera_action, qgc, monitor, seeker, estimator,
        guidance, motors,
        *([onboard] if onboard is not None else []),
        *([recorder] if recorder is not None else []),
    ]
    process_handlers = []
    for action in all_components:
        name = action.component_name
        process_handlers.extend([
            RegisterEventHandler(OnProcessStart(
                target_action=action,
                on_start=process_started(name))),
            RegisterEventHandler(OnProcessExit(
                target_action=action,
                on_exit=process_exit(name, one_shot=action.one_shot,
                                     degraded=action.degraded))),
        ])
    return [
        *process_handlers,
        RegisterEventHandler(OnProcessIO(target_action=px4, on_stdout=show_px4_output)),
        RegisterEventHandler(OnShutdown(on_shutdown=stop_console)),
        *([recorder] if recorder is not None else []),
        agent,
        TimerAction(period=1.0, actions=[foxglove] if enable_bridge else []),
        TimerAction(period=2.0, actions=[*camera_processes, px4, world_system, drone, truth, plotting, motors, monitor, *([qgc] if enable_qgc else []),
                                          *([seeker] if enable_seeker else []),
                                          *([estimator] if ros_estimator else []),
                                          *([guidance] if ros_guidance else []),
                                          *camera_action]),
        TimerAction(period=5.0, actions=[onboard] if onboard is not None else []),
    ]


def generate_launch_description():
    package_share = get_package_share_directory('bearing_only_guidance_sim')
    source = source_root(package_share)
    return LaunchDescription([
        DeclareLaunchArgument('record_data', default_value='false', description='Record ROS topics excluding Image and CompressedImage to MCAP'),
        DeclareLaunchArgument('trace_gazebo_timing', default_value='false',
                              description='Record per-step wall time and ROS publish durations in the session directory'),
        DeclareLaunchArgument('data_dir', default_value=default_data_dir(package_share), description='Root for per-session logs, PX4 ULog and optional MCAP'),
        DeclareLaunchArgument('px4_dir', default_value='/home/lazzzy/Projects/PX4-Autopilot'),
        DeclareLaunchArgument('qgc_appimage', default_value='/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage'),
        DeclareLaunchArgument('target_release_gate', default_value='false',
                              description='Hold target_drone at phase 0 until /sim/target/release'),
        DeclareLaunchArgument('camera_config',
                              default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim'))
                                               / 'config/camera_up.yaml'),
                              description='Camera geometry YAML; default camera_up.yaml'),
        DeclareLaunchArgument('enable_qgc', default_value='true'),
        DeclareLaunchArgument('enable_bridge', default_value='true'),
        DeclareLaunchArgument('enable_gui', default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_yolo', default_value='false',
                              description='Enable display-only GPU YOLO camera preview'),
        DeclareLaunchArgument('yolo_config',
                              default_value=str(source / 'bearing_only_guidance_sim/config/yolo.yaml'),
                              description='YOLO model and inference configuration YAML'),
        DeclareLaunchArgument('yolo_model', default_value='',
                              description='Override local .pt weights for the YOLO camera preview'),
        DeclareLaunchArgument('yolo_python', default_value='',
                              description='Override the CUDA-enabled Ultralytics Python interpreter'),
        DeclareLaunchArgument('enable_seeker', default_value='true'),
        DeclareLaunchArgument('enable_los_estimator', default_value='true'),
        DeclareLaunchArgument('los_estimator_config', default_value=str(get_package_share_directory('bearing_only_guidance_sim') + '/config/los_estimator.yaml')),
        DeclareLaunchArgument('enable_guidance', default_value='true',
                              description='Start PN attitude tracking and finite-FOV sensor'),
        DeclareLaunchArgument('guidance_backend', default_value='ros',
                              description='Guidance backend: ros or onboard'),
        DeclareLaunchArgument('onboard_runtime',
                              default_value=str(source / 'rk3588_onboard/artifacts/build/runtime/onboard_runtime'),
                              description='Host-built onboard_runtime used by guidance_backend:=onboard'),
        DeclareLaunchArgument('onboard_control_config',
                              default_value=str(source / 'rk3588_onboard/config/flight-control.json'),
                              description='Control JSON read by onboard_runtime in SITL'),
        DeclareLaunchArgument('onboard_vision_config',
                              default_value=str(source / 'rk3588_onboard/config/flight-vision.json'),
                              description='Shared hezi v1 mapping for sensor encoder and onboard decoder'),
        DeclareLaunchArgument('onboard_baud', default_value='460800',
                              description='Onboard control PTY baud: 57600/115200/460800/921600'),
        DeclareLaunchArgument('onboard_seconds', default_value='3600',
                              description='Onboard control session limit in seconds (1..3600)'),
        DeclareLaunchArgument('onboard_odometry_delay_ms', default_value='10',
                              description='Optional sim-only ODOMETRY delivery delay in ms (0..100)'),
        DeclareLaunchArgument('vehicle_performance_config',
                              default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim')) / 'config/custom_drone.yaml'),
                              description='Required custom_drone physical configuration'),
        DeclareLaunchArgument('guidance_config', default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim')) / 'config/guidance.yaml')),
        DeclareLaunchArgument('world_timeout', default_value='600'),
        DeclareLaunchArgument('init_timeout', default_value='30'),
        DeclareLaunchArgument('imu_timeout', default_value='2',
                              description='Maximum wall-clock interval without advancing PX4 IMU time'),
        DeclareLaunchArgument('joystick_mapping', default_value=_TX16S_SDL_MAPPING),
        DeclareLaunchArgument('camera_follow', default_value='true'),
        DeclareLaunchArgument('world', default_value='baylands'),
        DeclareLaunchArgument('qgc_display_backend', default_value='auto'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument(
            'target_config',
            default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim'))
                              / 'config/targets.yaml'),
            description='Path to the YAML configuration for target_drone motion',
        ),
        OpaqueFunction(function=_start),
    ])
