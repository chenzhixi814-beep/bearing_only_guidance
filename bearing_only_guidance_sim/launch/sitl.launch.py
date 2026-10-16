"""Start PX4 Gazebo SITL, QGC, and the ROS 2 Foxglove Bridge."""

import os
import shutil
import socket
import sys
import threading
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
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_config import load_target_config  # noqa: E402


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


def _check_readiness(port, stop):
    """Report a listening Bridge and one actual PX4 IMU sample, once each."""
    while not stop.is_set():
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.5):
                break
        except OSError:
            stop.wait(0.5)
    if stop.is_set():
        return
    print(f'[READY] Foxglove Bridge is reachable at ws://localhost:{port}', flush=True)

    try:
        import rclpy
        from px4_msgs.msg import SensorCombined
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        ros_context = rclpy.context.Context()
        rclpy.init(context=ros_context)
        node = rclpy.create_node('sitl_imu_readiness', context=ros_context)
        executor = SingleThreadedExecutor(context=ros_context)
        executor.add_node(node)
        received = threading.Event()
        node.create_subscription(
            SensorCombined,
            '/fmu/out/sensor_combined',
            lambda _msg: received.set(),
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        try:
            while not stop.is_set() and not received.is_set():
                executor.spin_once(timeout_sec=0.5)
            if received.is_set() and not stop.is_set():
                print('[READY] Received IMU data on /fmu/out/sensor_combined', flush=True)
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=ros_context)
    except Exception as exc:
        print(f'[CHECK FAILED] Could not verify IMU data: {exc}; see the ROS launch log.', flush=True)


def _start(context):
    px4_dir = Path(LaunchConfiguration('px4_dir').perform(context)).expanduser()
    qgc_appimage = Path(LaunchConfiguration('qgc_appimage').perform(context)).expanduser()
    camera_follow = LaunchConfiguration('camera_follow').perform(context).lower()
    world = LaunchConfiguration('world').perform(context)
    qgc_display_backend = LaunchConfiguration('qgc_display_backend').perform(context).lower()
    foxglove_port = LaunchConfiguration('foxglove_port').perform(context)
    package_share = Path(get_package_share_directory('bearing_only_guidance_sim'))
    config = load_target_config(LaunchConfiguration('target_config').perform(context))
    target_config_path = LaunchConfiguration('target_config').perform(context)
    tracked_target = config['tracked_target']
    point_position = config['targets']['target_point']['position']
    drone_position = config['targets']['target_drone']['position']
    motion = config['targets']['target_drone']['motion']
    line = motion['line']

    if not (px4_dir / 'Makefile').is_file():
        raise RuntimeError(f'PX4 source directory is missing or has no Makefile: {px4_dir}')
    if not qgc_appimage.is_file():
        raise RuntimeError(f'QGC AppImage does not exist: {qgc_appimage}')
    if not qgc_appimage.stat().st_mode & 0o111:
        raise RuntimeError(f'QGC AppImage is not executable: {qgc_appimage}')
    if camera_follow not in ('true', 'false'):
        raise RuntimeError("camera_follow must be 'true' or 'false'")
    if not world or '/' in world or not (px4_dir / 'Tools/simulation/gz/worlds' / f'{world}.sdf').is_file():
        raise RuntimeError(f'Gazebo world is unavailable in PX4 source: {world}')
    if qgc_display_backend not in ('auto', 'wayland', 'xcb'):
        raise RuntimeError("qgc_display_backend must be 'auto', 'wayland', or 'xcb'")
    if not foxglove_port.isdecimal() or not 1 <= int(foxglove_port) <= 65535:
        raise RuntimeError('foxglove_port must be a TCP port from 1 to 65535')
    agent_executable = _executable('MicroXRCEAgent')
    foxglove_prefix, foxglove_executable = _foxglove_prefix()
    _executable('gz')

    qgc_env = {'SDL_GAMECONTROLLERCONFIG': _TX16S_SDL_MAPPING}
    if qgc_display_backend == 'wayland' or (
        qgc_display_backend == 'auto' and os.environ.get('XDG_SESSION_TYPE') == 'wayland'
    ):
        # The QGC AppImage launcher forces xcb when it sees a Wayland session.
        # Its Wayland Qt backend avoids joystick packet batching observed with
        # xcb when Gazebo has focus on this machine.
        qgc_env.update({'XDG_SESSION_TYPE': 'x11', 'QT_QPA_PLATFORM': 'wayland'})
    elif qgc_display_backend == 'xcb':
        qgc_env['QT_QPA_PLATFORM'] = 'xcb'

    agent = ExecuteProcess(
        cmd=[agent_executable, 'udp4', '-p', '8888'],
        output={'both': 'log'},
        sigterm_timeout='10',
    )
    foxglove = ExecuteProcess(
        cmd=[str(foxglove_executable), '--ros-args', '-p', f'port:={foxglove_port}'],
        additional_env={
            'AMENT_PREFIX_PATH': f"{foxglove_prefix}:{os.environ.get('AMENT_PREFIX_PATH', '')}",
            'LD_LIBRARY_PATH': os.pathsep.join([
                str(foxglove_prefix / 'lib'),
                str(foxglove_prefix / 'lib/x86_64-linux-gnu'),
                os.environ.get('LD_LIBRARY_PATH', ''),
            ]),
        },
        output={'both': 'log'},
        sigterm_timeout='10',
    )
    px4 = ExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/px4_terminal.py')],
        cwd=str(px4_dir),
        additional_env={
            'PX4_GZ_NO_FOLLOW': '1' if camera_follow == 'false' else '',
            'PX4_GZ_WORLD': world,
            'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join([
                str(package_share / 'scripts'),
                os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            ]),
        },
        output={'both': 'log'},
        sigterm_timeout='10',
    )
    target = ExecuteProcess(
        cmd=[
            sys.executable,
            str(package_share / 'scripts/spawn_target.py'),
            world,
            str(package_share / 'models/target_point/model.sdf'),
            *(str(point_position[axis]) for axis in ('x', 'y', 'z')),
        ],
        output='screen',
    )
    drone = ExecuteProcess(
        cmd=[
            sys.executable,
            str(package_share / 'scripts/move_target_drone.py'),
            world,
            str(package_share / 'models/target_drone/model.sdf'),
            '--mode', motion['mode'],
            '--x', str(drone_position['x']),
            '--y', str(drone_position['y']),
            '--z', str(drone_position['z']),
            '--center-x', str(point_position['x']),
            '--center-y', str(point_position['y']),
            '--speed', str(motion['speed']),
            '--line-dir-x', str(line['direction']['x']),
            '--line-dir-y', str(line['direction']['y']),
            '--line-length', str(line['length']),
            '--circle-radius', str(motion['circle']['radius']),
        ],
        output='screen',
    )
    truth = ExecuteProcess(
        cmd=[sys.executable, str(package_share / 'scripts/sim_truth.py'),
             world, target_config_path],
        output='screen',
        sigterm_timeout='10',
    )
    camera_action = []
    if camera_follow == 'true':
        camera_action.append(ExecuteProcess(
            cmd=[
                sys.executable,
                str(package_share / 'scripts/follow_camera.py'),
                world,
                'x500_0',
            ],
            output='screen',
        ))
    qgc = ExecuteProcess(
        cmd=[str(qgc_appimage)],
        additional_env=qgc_env,
        output={'both': 'log'},
        sigterm_timeout='10',
    )
    console_stop = threading.Event()

    print(f'[STARTING] Agent, Bridge, PX4/Gazebo, QGC, targets, truth states; tracking selection: {tracked_target}; component details: {launch_config.log_dir}/launch.log', flush=True)

    def report_started(name):
        def callback(_event, _context):
            print(f'[STARTED] {name} process started', flush=True)
        return callback

    def report_exit(name):
        def callback(event, _context):
            if not console_stop.is_set():
                print(f'[PROCESS EXIT] {name} exited (return code {event.returncode}); see {launch_config.log_dir}/launch.log', flush=True)
        return callback

    def start_readiness(_event, _context):
        threading.Thread(
            target=_check_readiness,
            args=(int(foxglove_port), console_stop),
            name='sitl-readiness',
            daemon=True,
        ).start()

    def stop_console(_event, _context):
        console_stop.set()

    def show_px4_output(event):
        # ROS launch buffers unterminated lines; write raw bytes so pxh> stays visible.
        os.write(sys.stdout.fileno(), event.text)

    return [
        RegisterEventHandler(OnProcessStart(target_action=agent, on_start=report_started('MicroXRCEAgent'))),
        RegisterEventHandler(OnProcessStart(target_action=foxglove, on_start=report_started('Foxglove Bridge'))),
        RegisterEventHandler(OnProcessStart(target_action=foxglove, on_start=start_readiness)),
        RegisterEventHandler(OnProcessStart(target_action=qgc, on_start=report_started('QGC'))),
        RegisterEventHandler(OnProcessIO(target_action=px4, on_stdout=show_px4_output)),
        RegisterEventHandler(OnShutdown(on_shutdown=stop_console)),
        RegisterEventHandler(OnProcessExit(target_action=agent, on_exit=report_exit('MicroXRCEAgent'))),
        RegisterEventHandler(OnProcessExit(target_action=agent, on_exit=[EmitEvent(event=Shutdown(reason='MicroXRCEAgent exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=foxglove, on_exit=report_exit('Foxglove Bridge'))),
        RegisterEventHandler(OnProcessExit(target_action=foxglove, on_exit=[EmitEvent(event=Shutdown(reason='Foxglove Bridge exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=px4, on_exit=[EmitEvent(event=Shutdown(reason='PX4 exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=qgc, on_exit=report_exit('QGC'))),
        RegisterEventHandler(OnProcessExit(target_action=qgc, on_exit=[EmitEvent(event=Shutdown(reason='QGC exited'))])),
        RegisterEventHandler(OnProcessExit(target_action=truth, on_exit=report_exit('sim_truth'))),
        RegisterEventHandler(OnProcessExit(target_action=truth, on_exit=[EmitEvent(event=Shutdown(reason='sim_truth exited'))])),
        agent,
        TimerAction(period=1.0, actions=[foxglove]),
        TimerAction(period=2.0, actions=[px4, qgc, target, drone, truth, *camera_action]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('px4_dir', default_value='/home/lazzzy/Projects/PX4-Autopilot'),
        DeclareLaunchArgument('qgc_appimage', default_value='/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage'),
        DeclareLaunchArgument('camera_follow', default_value='false'),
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
