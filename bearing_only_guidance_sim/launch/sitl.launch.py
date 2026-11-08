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
from target_config import load_target_config, resolve_target_config  # noqa: E402
from environment_manifest import capture
from runtime_preflight import run_preflight
from session_lifecycle import SessionLifecycle, write_status
from tracked_process import TrackedExecuteProcess
from camera_up import prepare_camera, load_camera_config, resolve_camera_geometry, CameraModel
from static_constraints import load_limits
from thrust_calibration import calibrate_x500
from vehicle_performance import load_performance, prepare_performance
from guidance_math import camera_optical_quaternion
from vehicle_identity import MODEL_NAME, ENTITY_NAME, UPSTREAM_ENTITY_NAME, export_custom_model


# SDL's default gamepad mapping treats the TX16S throttle (a2) as a trigger.
# Triggers expose only 0..32767, while QGC calibration needs -32768..32767.
_TX16S_SDL_MAPPING = (
    '030055ac09120000544f000011010000,OpenTX TX16SMK3 Joystick,'
    'a:b0,b:b1,x:b3,y:b4,back:b10,guide:b12,start:b11,'
    'leftstick:b13,rightstick:b14,leftshoulder:b6,rightshoulder:b7,'
    'leftx:a0,lefty:a1,rightx:a3,righty:a2,righttrigger:a5,'
)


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
    from session_recording import relocate_session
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
    config = load_target_config(LaunchConfiguration('target_config').perform(context))
    config = resolve_target_config(config, *(LaunchConfiguration(name).perform(context)
        for name in ('target', 'target_speed', 'target_path', 'target_route_offset')))
    target_config_path = LaunchConfiguration('target_config').perform(context)
    def enabled(name):
        value = LaunchConfiguration(name).perform(context).lower()
        if value not in ('true', 'false'):
            raise RuntimeError(f'{name} must be true or false')
        return value == 'true'
    record_data = enabled('record_data')
    enable_qgc = enabled('enable_qgc')
    enable_bridge = enabled('enable_bridge')
    enable_gui = enabled('enable_gui')
    enable_camera = enabled('enable_camera')
    enable_guidance = enabled('enable_guidance')
    interface_test = enabled('guidance_interface_test')
    enable_seeker = enabled('enable_seeker')
    legacy = {'guidance_speed': 'methods.<method>.speed / closing_speed',
              'constraint_mode': 'enable_fov_constraints', 'pn_gain': 'methods.pn.gain',
              'pn_forward_accel': 'accel_max', 'pn_accel_max': 'accel_max'}
    for name, field in legacy.items():
        if LaunchConfiguration(name).perform(context):
            raise RuntimeError(f'{name} is retired; set {field} in guidance_config YAML')
    performance_path = LaunchConfiguration('vehicle_performance_config').perform(context)
    # ros2 launch rejects a bare name:=; accept a literal quoted empty value.
    if performance_path in ("''", '""'):
        performance_path = ''
        context.launch_configurations['vehicle_performance_config'] = ''
    performance = load_performance(performance_path) if performance_path else None
    limits = load_limits(LaunchConfiguration('guidance_config').perform(context), vehicle=performance or False)
    if limits['acceleration_decoupled']:
        raise RuntimeError('Offboard guidance requires acceleration_decoupled=false; non-Offboard mapping is managed automatically')
    guidance_method = LaunchConfiguration('guidance_method').perform(context) or limits['default_method']
    if guidance_method in ('pursuit_los', 'pursuit_truth'):
        raise RuntimeError('pursuit_los/pursuit_truth removed; use guidance_method:=pursuit and methods.pursuit.truth')
    if guidance_method == 'velocity_los':
        raise RuntimeError('velocity_los 已移除，pursuit 使用加速度接口及对应 PX4 标定路径。')
    if guidance_method not in limits['methods']:
        raise RuntimeError('unknown guidance_method')
    limits['default_method'] = guidance_method
    acceleration_experiment = enable_guidance or performance is not None
    los_required = enable_guidance and (guidance_method in ('pn', 'pursuit') and not limits['methods'][guidance_method]['truth'])
    enable_los_estimator = enabled('enable_los_estimator') or los_required
    enable_seeker = enable_seeker or enable_los_estimator
    los_config = LaunchConfiguration('los_estimator_config').perform(context)
    from los_estimator_core import load_config as load_los_config
    if enable_los_estimator:
        estimator_config = load_los_config(los_config)
    if interface_test and not acceleration_experiment:
        raise RuntimeError('guidance_interface_test requires enable_guidance and an acceleration method')
    world_timeout = LaunchConfiguration('world_timeout').perform(context)
    init_timeout = LaunchConfiguration('init_timeout').perform(context)
    imu_timeout = LaunchConfiguration('imu_timeout').perform(context)
    for value in (world_timeout, init_timeout, imu_timeout):
        if not 0 < float(value) < float('inf'):
            raise RuntimeError('timeouts must be finite and positive')
    tracked_target = config['tracked_target']
    point_position = config['targets']['target_point']['position']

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
    camera_tilt = math.radians(camera_config['tilt_deg'])
    qw, qx, qy, qz = camera_optical_quaternion(camera_tilt)
    run_dir.mkdir(parents=True, exist_ok=True)
    camera_path = str(run_dir / 'camera.resolved.yaml')
    if enable_los_estimator:
        los_config = str(run_dir / 'los_estimator.resolved.yaml')
        Path(los_config).write_text(yaml.safe_dump(estimator_config))
    guidance_path = str(run_dir / 'guidance.resolved.yaml')
    runtime = run_preflight(get_package_prefix('bearing_only_guidance_sim'), run_dir)
    agent_executable = _executable('MicroXRCEAgent')
    foxglove_prefix, foxglove_executable = _foxglove_prefix() if enable_bridge else (Path('/'), Path('/bin/true'))
    for port, kind in [(8888, socket.SOCK_DGRAM)] + ([(int(foxglove_port), socket.SOCK_STREAM)] if enable_bridge else []):
        with socket.socket(socket.AF_INET, kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(('0.0.0.0', port))
            except OSError as exc:
                raise RuntimeError(f'Port {port} is already occupied: {exc}') from exc
    _executable('gz')

    lifecycle = SessionLifecycle()
    status_path = run_dir / 'session-status.json'
    write_status(status_path, lifecycle.status())

    camera_processes = []
    camera_env = {}
    camera_dds_env = {}
    if enable_camera:
        bridge_exe = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
        tf_exe = Path(get_package_prefix('tf2_ros')) / 'lib/tf2_ros/static_transform_publisher'
        for executable in (bridge_exe, tf_exe):
            if not executable.is_file():
                raise RuntimeError(f'Camera dependency missing: {executable}')
        overlay, bridge_config, camera_config = prepare_camera(px4_dir, run_dir, camera_config)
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
                 '--camera-config', camera_path, '--target', tracked_target],
            additional_env=camera_dds_env, output='both',
            lifecycle=lifecycle, component_name='camera FOV overlay',
            status_path=status_path))

    target_config_path = str(run_dir / 'targets.resolved.yaml')
    Path(target_config_path).write_text(yaml.safe_dump(config, sort_keys=False))
    (run_dir / 'environment.json').write_text(json.dumps(capture(
        px4_dir, qgc_appimage, runtime=runtime,
        package_share=package_share, prefix=get_package_prefix('bearing_only_guidance_sim')),
        indent=2))
    if acceleration_experiment:
        if enable_camera:
            (overlay / 'x500').symlink_to(px4_dir / 'Tools/simulation/gz/models/x500', target_is_directory=True)
        else:
            overlay = run_dir / 'calibrated_models'
            overlay.mkdir()
            for name in ('x500', 'x500_base'):
                (overlay / name).symlink_to(px4_dir / 'Tools/simulation/gz/models' / name, target_is_directory=True)
            camera_env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([
                str(overlay), os.environ.get('GZ_SIM_RESOURCE_PATH', '')])
        base = overlay / 'x500_base/model.sdf'
        if performance:
            calibration = prepare_performance(px4_dir, overlay, performance,
                Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib/libguidance_quadratic_drag.so')
        else:
            calibration = calibrate_x500(px4_dir, base)
        limits['hover_thrust'] = calibration['hover_thrust']
        limits['thrust_calibration'] = calibration
        if not limits['thrust_min'] < limits['hover_thrust'] < limits['thrust_max']:
            raise RuntimeError('calibrated hover thrust is outside configured thrust bounds')
    vehicle_model = MODEL_NAME if performance else 'x500'
    vehicle_entity = ENTITY_NAME if performance else UPSTREAM_ENTITY_NAME
    if performance:
        export_custom_model(px4_dir, overlay)
    final_base = (overlay / 'x500_base/model.sdf' if enable_camera or acceleration_experiment
                  else px4_dir / 'Tools/simulation/gz/models/x500_base/model.sdf')
    if enable_guidance and limits['acceleration_tracking']['enabled']:
        from acceleration_tracking import verify_sensor_origin
        (run_dir / 'acceleration_tracking_origin.json').write_text(
            json.dumps(verify_sensor_origin(final_base), indent=2))
    camera_config = resolve_camera_geometry(camera_config, final_base)
    Path(camera_path).write_text(yaml.safe_dump(camera_config))
    (run_dir / 'camera.resolved.json').write_text(json.dumps(camera_config, indent=2))
    print('[CAMERA GEOMETRY] ' + json.dumps(dict(camera_config,
        com_to_optical_frd_m=CameraModel(camera_config).lever_frd)), flush=True)
    Path(guidance_path).write_text(yaml.safe_dump(limits))
    print('[GUIDANCE CONFIG] ' + yaml.safe_dump(limits), flush=True)
    px4_parameter_overrides = {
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
    if performance:
        # Vertical limits are independent vehicle parameters.
        for name, key in (('MPC_Z_VEL_MAX_UP', 'speed_max_up'), ('MPC_Z_VEL_MAX_DN', 'speed_max_down')):
            px4_parameter_overrides['PX4_PARAM_' + name] = str(performance[key])
        px4_parameter_overrides.update({
            'PX4_PARAM_FD_FAIL_R': str(performance['failure_angle_deg']),
            'PX4_PARAM_FD_FAIL_P': str(performance['failure_angle_deg'])})
    if limits['command_mode'] == 'attitude':
        px4_parameter_overrides.update(PX4_PARAM_FD_FAIL_R='0', PX4_PARAM_FD_FAIL_P='0')
    (run_dir / 'command_mode.resolved.json').write_text(json.dumps(dict(
        command_mode=limits['command_mode'],
        configured_failure_angle_deg=performance['failure_angle_deg'] if performance else None,
        effective_fd_request={k: v for k, v in px4_parameter_overrides.items() if 'FD_FAIL_' in k}), indent=2))
    if performance and calibration.get('allocation_parameters'):
        px4_parameter_overrides.update({'PX4_PARAM_'+name: str(value)
            for name, value in calibration['allocation_parameters'].items()})
    if performance and 'rate_gain_initial' in performance:
        for axis in ('ROLL', 'PITCH', 'YAW'):
            px4_parameter_overrides[f'PX4_PARAM_MC_{axis}RATE_K'] = str(performance['rate_gain_initial'])
    if acceleration_experiment:
        px4_parameter_overrides.update({'PX4_PARAM_THR_MDL_FAC': '1'})
        for i in range(1, 5):
            px4_parameter_overrides[f'PX4_PARAM_SIM_GZ_EC_MIN{i}'] = '0'
            px4_parameter_overrides[f'PX4_PARAM_SIM_GZ_EC_MAX{i}'] = str(calibration['max_rot_velocity'])
        px4_parameter_overrides.update({
            'PX4_PARAM_MPC_ACC_DECOUPLE': '1',
            'PX4_PARAM_MPC_THR_HOVER': str(limits['hover_thrust']),
            'PX4_PARAM_MPC_THR_MIN': str(limits['thrust_min']),
            'PX4_PARAM_MPC_THR_MAX': str(limits['thrust_max']),
            'PX4_PARAM_MPC_TILTMAX_AIR': str(limits['tilt_max_deg']),
        })
    (run_dir / 'launch.resolved.json').write_text(json.dumps({
        name: LaunchConfiguration(name).perform(context) for name in (
            'record_data', 'data_dir', 'px4_dir', 'qgc_appimage', 'camera_follow', 'world', 'qgc_display_backend',
            'foxglove_port', 'enable_qgc', 'enable_bridge', 'enable_gui', 'enable_seeker',
            'world_timeout', 'init_timeout', 'imu_timeout', 'joystick_mapping',
            'enable_los_estimator', 'los_estimator_config', 'enable_guidance', 'guidance_interface_test', 'vehicle_performance_config', 'guidance_config', 'guidance_speed', 'guidance_method', 'constraint_mode',
            'pn_gain', 'pn_forward_accel', 'pn_accel_max', 'enable_camera')
        } | px4_parameter_overrides, indent=2))
    parameter_dir = run_dir / 'px4_parameters'
    parameter_dir.mkdir(exist_ok=True)
    for pattern in ('build/px4_sitl_default/rootfs/parameters*',
                    'ROMFS/px4fmu_common/init.d-posix/airframes/4001*'):
        for path in px4_dir.glob(pattern):
            if path.is_file():
                shutil.copy2(path, parameter_dir / path.name)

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
    if acceleration_experiment:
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
                           + f'cat {actual_path} {hte_path}\n')
        px4_build = px4_dir / 'build/px4_sitl_default'
        px4_cwd = run_dir / 'px4_rootfs'
        px4_cwd.mkdir()
        # Keep calibrations, but contain experiment parameter writes in this session.
        for path in parameter_dir.glob('parameters*'):
            shutil.copy2(path, px4_cwd / path.name)
        if performance:
            # PX4 spawns the selected model via an absolute PX4_GZ_MODELS URI.
            # Override only after sourcing its generated environment script.
            (px4_cwd / 'gz_env.sh').write_text(
                '. ' + shlex.quote(str(px4_build / 'rootfs/gz_env.sh')) + '\n'
                + 'export PX4_GZ_MODELS=' + shlex.quote(str(overlay)) + '\n')
        else:
            (px4_cwd / 'gz_env.sh').symlink_to(px4_build / 'rootfs/gz_env.sh')
        px4_command += [str(px4_build / 'bin/px4'), '-w', str(px4_cwd),
                        '-s', str(startup), str(px4_build / 'etc')]
    px4 = TrackedExecuteProcess(
        cmd=px4_command,
        cwd=str(px4_cwd),
        lifecycle=lifecycle, component_name='PX4',
        status_path=status_path,
        additional_env={
            'PX4_SIM_MODEL': 'gz_' + vehicle_model,
            'PX4_SYS_AUTOSTART': '4001',
            'GZ_IP': '127.0.0.1',
            # follow_camera.py owns the follow request. PX4's built-in request
            # would otherwise set a rigid (-2,-2,2) offset with unity gains.
            'PX4_GZ_NO_FOLLOW': '1',
            'PX4_GZ_WORLD': world,
            'PX4_GZ_MODEL_POSE': '0,0,0.2,0,0,0',
            **px4_parameter_overrides,
            **camera_env,
            'HEADLESS': '' if enable_gui else '1',
            'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join([
                str(Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib'),
                str(package_share / 'scripts'),
                os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            ]),
        },
        output={'both': 'log'},
        sigterm_timeout='10',
    )
    target = TrackedExecuteProcess(
        cmd=[
            sys.executable,
            str(package_share / 'scripts/spawn_target.py'),
            world,
            str(package_share / 'models/target_point/model.sdf'),
            *(str(point_position[axis]) for axis in ('x', 'y', 'z')),
            '--world-timeout', world_timeout,
        ],
        output='both',
        lifecycle=lifecycle, component_name='target_point creation', one_shot=True,
        tracked=tracked_target == 'target_point', status_path=status_path,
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
        tracked=tracked_target == 'target_drone', status_path=status_path,
    )
    selected_target = target if tracked_target == 'target_point' else drone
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
        cmd=[sys.executable, str(package_share / 'scripts/sim_truth.py'), target_config_path],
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
            lifecycle=lifecycle, component_name='camera follow', degraded=True,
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

    print(f'[STARTING] Agent, Bridge, PX4/Gazebo, QGC, targets, truth states; tracking selection: {tracked_target}; component details: {launch_config.log_dir}/launch.log', flush=True)

    def process_started(name, announce=False):
        def callback(_event, _context):
            lifecycle.process_started(name)
            write_status(status_path, lifecycle.status())
            if announce:
                print(f'[STARTED] {name} process started', flush=True)
        return callback

    def process_exit(name, *, one_shot=False, degraded=False):
        def callback(event, _context):
            reason = lifecycle.process_exit(name, event.returncode, one_shot=one_shot, degraded=degraded)
            write_status(status_path, lifecycle.status())
            if lifecycle.shutdown_errors and lifecycle.shutdown_errors[-1]['component'] == name:
                logger.error(f'[SHUTDOWN ERROR] {name} exited with code {event.returncode}; logs: {run_dir}')
            if degraded and not lifecycle.stopping:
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
             '--imu-timeout', imu_timeout, '--target', tracked_target,
             *(['--enable-camera'] if enable_camera else []), '--camera-config', camera_path,
             '--bridge-port', foxglove_port if enable_bridge else '0', '--log-dir', str(run_dir)],
        additional_env=camera_dds_env, output='both',
        lifecycle=lifecycle, component_name='session_monitor', status_path=status_path)
    seeker = TrackedExecuteProcess(cmd=[sys.executable, str(package_share / 'scripts/sim_seeker.py'),
                                 target_config_path, '--camera-config', camera_path], output='both',
                                 lifecycle=lifecycle, component_name='sim_seeker',
                                 tracked=enable_seeker, status_path=status_path)

    estimator = TrackedExecuteProcess(cmd=[sys.executable, str(package_share / 'scripts/los_estimator.py'),
                                    '--camera-config', camera_path, '--config', los_config], output='both',
                                    lifecycle=lifecycle, component_name='los_estimator',
                                    degraded=not los_required, tracked=enable_los_estimator,
                                    status_path=status_path)

    guidance = TrackedExecuteProcess(cmd=[sys.executable, str(package_share / 'scripts/guidance_node.py'),
                                   '--target-config', target_config_path,
                                   '--method', guidance_method,
                                   '--camera-config', camera_path, '--guidance-config', guidance_path,
                                   *(['--require-mapping-ready'] if limits['command_mode'] == 'acceleration' else []),
                                   ], output='both',
                                   lifecycle=lifecycle, component_name='guidance_node',
                                   tracked=enable_guidance, status_path=status_path)

    if interface_test:
        guidance = TrackedExecuteProcess(cmd=[sys.executable, str(package_share / 'scripts/acceleration_interface_test.py'),
                                      '--output', str(run_dir / 'interface-test.jsonl'), '--require-mapping-ready'], output='both',
                                      lifecycle=lifecycle, component_name='guidance_node',
                                      tracked=enable_guidance, status_path=status_path)

    mapping_monitor = TrackedExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/px4_mapping_monitor.py'),
             '--px4-param', str(px4_dir / 'build/px4_sitl_default/bin/px4-param'),
             '--log-dir', str(run_dir)], output='both',
        lifecycle=lifecycle, component_name='PX4 mapping monitor',
        tracked=acceleration_experiment, status_path=status_path)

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
        *camera_processes, agent, foxglove, px4, target, drone, world_system,
        truth, plotting, *camera_action, qgc, monitor, seeker, estimator,
        guidance, mapping_monitor, motors,
        *([recorder] if recorder is not None else []),
    ]
    announce = {'MicroXRCEAgent', 'Foxglove Bridge', 'QGC'}
    process_handlers = []
    for action in all_components:
        name = action.component_name
        process_handlers.extend([
            RegisterEventHandler(OnProcessStart(
                target_action=action,
                on_start=process_started(name, announce=name in announce))),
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
        TimerAction(period=2.0, actions=[*camera_processes, px4, world_system, selected_target, truth, plotting, motors, monitor, *([qgc] if enable_qgc else []),
                                          *([seeker] if enable_seeker else []),
                                          *([estimator] if enable_los_estimator else []),
                                          *([guidance] if enable_guidance else []),
                                          *([mapping_monitor] if acceleration_experiment else []), *camera_action]),
    ]


def generate_launch_description():
    from session_recording import default_data_dir
    return LaunchDescription([
        DeclareLaunchArgument('record_data', default_value='false', description='Record ROS topics excluding Image and CompressedImage to MCAP'),
        DeclareLaunchArgument('data_dir', default_value=default_data_dir(get_package_share_directory('bearing_only_guidance_sim')), description='Root for per-session logs, PX4 ULog and optional MCAP'),
        DeclareLaunchArgument('px4_dir', default_value='/home/lazzzy/Projects/PX4-Autopilot'),
        DeclareLaunchArgument('qgc_appimage', default_value='/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage'),
        DeclareLaunchArgument('target', default_value='',
                              description='target_point or target_drone; empty uses YAML tracked_target'),
        DeclareLaunchArgument('target_speed', default_value='', description='Drone speed: 10 or 20 m/s'),
        DeclareLaunchArgument('target_path', default_value='', description='Drone path: straight or sine'),
        DeclareLaunchArgument('target_route_offset', default_value='',
                              description='Route centerline north of fixed takeoff origin: 0 or 400 m'),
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
        DeclareLaunchArgument('enable_seeker', default_value='true'),
        DeclareLaunchArgument('enable_los_estimator', default_value='true'),
        DeclareLaunchArgument('los_estimator_config', default_value=str(get_package_share_directory('bearing_only_guidance_sim') + '/config/los_estimator.yaml')),
        DeclareLaunchArgument('guidance_interface_test', default_value='false',
                              description='Replace guidance with operator-triggered acceleration steps'),
        DeclareLaunchArgument('enable_guidance', default_value='true',
                              description='Start guidance and finite-FOV seeker; select interface with guidance_method'),
        DeclareLaunchArgument('vehicle_performance_config',
                              default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim')) / 'config/custom_drone.yaml'),
                              description='Vehicle performance YAML; empty restores the original X500 baseline'),
        DeclareLaunchArgument('guidance_config', default_value=str(Path(get_package_share_directory('bearing_only_guidance_sim')) / 'config/guidance.yaml')),
        DeclareLaunchArgument('guidance_speed', default_value=''),
        DeclareLaunchArgument('guidance_method', default_value=''),
        DeclareLaunchArgument('constraint_mode', default_value=''),
        DeclareLaunchArgument('pn_gain', default_value=''),
        DeclareLaunchArgument('pn_forward_accel', default_value=''),
        DeclareLaunchArgument('pn_accel_max', default_value=''),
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
            description='Path to the YAML configuration for target_point and target_drone',
        ),
        OpaqueFunction(function=_start),
    ])
