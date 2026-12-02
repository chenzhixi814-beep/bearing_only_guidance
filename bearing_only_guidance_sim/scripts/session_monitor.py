#!/usr/bin/env python3
"""Bounded functional readiness and ongoing truth/clock health checks."""
import argparse
import base64
import hashlib
import json
import os
import socket
import time
import signal
from pathlib import Path
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from gz.transport import Node as GzNode
from gz.msgs import world_stats_pb2
from px4_msgs.msg import SensorCombined, VehicleControlMode
from sensor_msgs.msg import Image, CameraInfo
from camera_up import image_valid, info_valid, camera_stream_stale, CameraModel, load_camera_config
from plot_samples import OUTPUT_TYPES
from rosgraph_msgs.msg import Clock
from bearing_only_guidance_msgs.msg import TruthSnapshot

def imu_timestamp_progressed(previous, current):
    """Return whether this sample advances or resets the IMU time base."""
    return previous is None or current != previous


def imu_failure_reason(progress_received, last_received, now, timeout, grace_until=0):
    if now < grace_until:
        return None
    if progress_received is None or now - progress_received > timeout:
        if last_received is not None and now - last_received <= timeout:
            return 'PX4 IMU timestamp stopped advancing'
        return 'PX4 IMU stream interrupted'
    return None


def monitor_failure_reason(ready, stats_fresh, missing, now, init_deadline):
    if ready and not stats_fresh:
        return 'Gazebo world statistics stopped updating; pause state is unknown'
    if ready and missing:
        return 'runtime component lost: ' + ', '.join(missing)
    if missing and now > init_deadline:
        return 'initialization timeout or lost component: ' + ', '.join(missing)
    return None


def simulation_time_went_backward(previous, current):
    return previous is not None and current < previous


class TimeProgress:
    """Health is based on advancing timestamps, never message arrival alone."""
    def __init__(self):
        self.stamp = None
        self.progress_at = None

    def update(self, stamp, now):
        if self.stamp is None or stamp > self.stamp:
            self.progress_at = now
        self.stamp = stamp

    def stale(self, now, paused=False, grace_until=0):
        return (not paused and now >= grace_until and
                (self.progress_at is None or now - self.progress_at > 2))


def bridge_ready(port):
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=0.5) as connection:
            connection.settimeout(0.5)
            key = base64.b64encode(os.urandom(16)).decode()
            connection.sendall((f'GET / HTTP/1.1\r\nHost: localhost:{port}\r\n'
                'Upgrade: websocket\r\nConnection: Upgrade\r\n'
                f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n'
                'Sec-WebSocket-Protocol: foxglove.sdk.v1, foxglove.websocket.v1\r\n\r\n').encode())
            deadline = time.monotonic() + 0.5
            header = bytearray()
            while b'\r\n\r\n' not in header:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or len(header) > 65536:
                    return False
                connection.settimeout(remaining)
                chunk = connection.recv(2048)
                if not chunk:
                    return False
                header.extend(chunk)
            lines = bytes(header).split(b'\r\n')
            expected = base64.b64encode(hashlib.sha1(
                (key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest())
            headers = {line.split(b':', 1)[0].lower(): line.split(b':', 1)[1].strip()
                       for line in lines[1:] if b':' in line}
            return b' 101 ' in lines[0] and headers.get(b'sec-websocket-accept') == expected
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('--world-timeout', type=float, default=600)
    parser.add_argument('--init-timeout', type=float, default=30)
    parser.add_argument('--imu-timeout', type=float, default=2.0)
    parser.add_argument('--enable-camera', action='store_true')
    parser.add_argument('--camera-config')
    parser.add_argument('--bridge-port', type=int, default=0)
    parser.add_argument('--log-dir', default='ROS launch log')
    parser.add_argument('--record-px4-mode', action='store_true')
    args = parser.parse_args()
    camera = CameraModel(load_camera_config(args.camera_config), view='video') if args.camera_config else None
    if not 0 < args.imu_timeout < float('inf'):
        parser.error('--imu-timeout must be finite and positive')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = Node('session_monitor', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    gz = GzNode()
    imu_timestamp = None
    imu_progress_received = None
    imu_last_received = None
    world_stats_received = None
    world_sim_ns = None
    world_paused = False
    imu_resume_grace_until = 0
    camera_resume_grace_until = 0
    camera_received = None
    camera_stamp = None
    from collections import deque
    camera_info_stamps = deque(maxlen=128)
    camera_info_stamp = None
    camera_matched = False
    sample = None
    clock_ns = None
    plotting_received = set()
    ready = False
    parameters_verified = False
    epoch = None
    reset_reason = None
    truth_progress = TimeProgress()
    clock_progress = TimeProgress()
    time_resume_grace_until = 0
    sample_stamp_ns = None
    world_deadline = time.monotonic() + args.world_timeout
    init_deadline = None
    last_check = 0
    last_bridge_check = 0
    bridge_ok = not args.bridge_port
    mode_log = Path(args.log_dir) / 'px4-control-mode.jsonl' if args.record_px4_mode else None
    last_mode = None

    def on_control_mode(msg):
        nonlocal last_mode, mode_log
        received_ns = time.monotonic_ns()
        mode = (bool(msg.flag_armed), bool(msg.flag_control_offboard_enabled))
        if mode_log is None or mode == last_mode:
            return
        row = {
            'received_monotonic_ns': received_ns,
            'message_timestamp_us': msg.timestamp,
            'armed': mode[0],
            'offboard': mode[1],
        }
        try:
            with mode_log.open('a', encoding='utf-8') as output:
                output.write(json.dumps(row) + '\n')
        except OSError as exc:
            node.get_logger().warning(f'Cannot record PX4 control mode: {exc}')
            mode_log = None
        last_mode = mode

    def on_imu(msg):
        nonlocal imu_timestamp, imu_progress_received, imu_last_received
        now = time.monotonic()
        timestamp = msg.timestamp
        imu_last_received = now
        if imu_timestamp_progressed(imu_timestamp, timestamp):
            # A timestamp decrease starts a new PX4 time segment after reset.
            imu_timestamp = timestamp
            imu_progress_received = now

    def on_world_stats(msg):
        nonlocal world_stats_received, world_sim_ns, world_paused, imu_resume_grace_until, camera_resume_grace_until, time_resume_grace_until
        now = time.monotonic()
        sim_ns = msg.sim_time.sec * 10**9 + msg.sim_time.nsec
        if simulation_time_went_backward(world_sim_ns, sim_ns):
            record_reset('Gazebo world statistics time moved backward')
        world_sim_ns = sim_ns
        if world_paused and not msg.paused:
            imu_resume_grace_until = now + args.imu_timeout
            camera_resume_grace_until = now + 2
            time_resume_grace_until = now + 2
        world_stats_received = now
        world_paused = msg.paused

    def on_sample(msg):
        nonlocal sample, epoch, sample_stamp_ns
        if not all(state.header == msg.header for state in (msg.custom_drone, msg.target_drone)):
            raise RuntimeError('snapshot contains mismatched timestamps or frames')
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        now = time.monotonic()
        new_epoch = (msg.run_id, msg.epoch)
        if epoch is not None and new_epoch != epoch:
            record_reset('truth epoch changed')
            return
        elif sample_stamp_ns is not None and stamp_ns < sample_stamp_ns:
            record_reset('truth timestamp moved backward')
            return
        if not msg.custom_drone_valid or not msg.target_drone_valid:
            sample = None
            return
        sample = stamp_ns
        sample_stamp_ns = stamp_ns
        epoch = new_epoch
        truth_progress.update(stamp_ns, now)

    def on_clock(msg):
        nonlocal clock_ns
        ns = msg.clock.sec * 10**9 + msg.clock.nanosec
        if simulation_time_went_backward(clock_ns, ns):
            record_reset('Gazebo clock moved backward')
        clock_progress.update(ns, time.monotonic())
        clock_ns = ns

    def record_reset(reason):
        nonlocal reset_reason
        if reset_reason is None:
            reset_reason = reason

    def on_image(msg):
        nonlocal camera_received, camera_stamp, camera_matched
        if not image_valid(msg, camera):
            raise RuntimeError('invalid camera image format or optical frame')
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if camera_stamp is not None and stamp <= camera_stamp:
            raise RuntimeError('camera timestamp did not advance')
        camera_stamp = stamp
        camera_received = time.monotonic()
        camera_matched |= stamp in camera_info_stamps

    def on_camera_info(msg):
        nonlocal camera_info_stamp, camera_matched
        if not info_valid(msg, camera):
            raise RuntimeError('invalid camera calibration or optical frame')
        camera_info_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        camera_info_stamps.append(camera_info_stamp)
        camera_matched |= camera_stamp == camera_info_stamp

    if args.enable_camera:
        node.create_subscription(Image, '/sim/camera/up/image_fov', on_image, qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/sim/camera/up/camera_info', on_camera_info, qos_profile_sensor_data)
    if args.record_px4_mode:
        node.create_subscription(VehicleControlMode, '/fmu/out/vehicle_control_mode',
                                 on_control_mode, qos_profile_sensor_data)
    node.create_subscription(SensorCombined, '/fmu/out/sensor_combined', on_imu, qos_profile_sensor_data)
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', on_sample, 10)
    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    for topic, kind in OUTPUT_TYPES.items():
        node.create_subscription(kind, topic, lambda msg, topic=topic: plotting_received.add(topic), 10)
    gz.subscribe(world_stats_pb2.WorldStatistics,
                 f'/world/{args.world}/stats', on_world_stats)
    executor = rclpy.executors.SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop_requested:
            executor.spin_once(timeout_sec=0.1)
            if stop_requested:
                break
            if reset_reason is not None:
                raise RuntimeError(f'simulation reset detected: {reset_reason}; restart the SITL session')
            now = time.monotonic()
            if now - last_check < 0.5:
                continue
            last_check = now
            if init_deadline is None:
                if f'/world/{args.world}/create' in gz.service_list():
                    init_deadline = now + args.init_timeout
                    print('[WORLD AVAILABLE] Waiting for IMU, motion, synchronous truth and Bridge', flush=True)
                elif now > world_deadline:
                    raise RuntimeError(f'world unavailable after {args.world_timeout}s')
                continue
            if args.bridge_port and now - last_bridge_check >= 5:
                bridge_ok = bridge_ready(args.bridge_port)
                last_bridge_check = now
            clocks = node.count_publishers('/clock')
            if clocks > 1:
                raise RuntimeError(f'{clocks} /clock publishers; exactly one is allowed')
            if not parameters_verified:
                from vehicle_parameters import verify_startup
                parameters_verified = verify_startup(args.log_dir)
                if parameters_verified:
                    verified_path = Path(args.log_dir) / 'px4_parameters.initial.verified.json'
                    count = len(json.loads(verified_path.read_text()))
                    print(f'[PX4 PARAMS] verified {count} applied parameters -> '
                          'px4_parameters.actual.tsv', flush=True)
            missing = [topic for topic in OUTPUT_TYPES if topic not in plotting_received]
            if not parameters_verified:
                missing.append('verified startup vehicle parameters')
            stats_timeout = max(args.imu_timeout, 2.0)
            stats_fresh = (world_stats_received is not None
                           and now - world_stats_received <= stats_timeout)
            if not stats_fresh: missing.append('fresh Gazebo world statistics')
            imu_ready = imu_progress_received is not None
            if not imu_ready: missing.append('PX4 IMU')
            if sample is None: missing.append('valid vehicle + target_drone truth / world system')
            if clock_ns is None or clocks != 1: missing.append('Gazebo ROS clock')
            if not bridge_ok: missing.append('Foxglove WebSocket handshake')
            if args.enable_camera and not camera_matched:
                missing.append('valid camera image and matching calibration')
            if ready and stats_fresh and not world_paused:
                if args.enable_camera and camera_stream_stale(
                        now, camera_received, world_paused, camera_resume_grace_until):
                    raise RuntimeError('camera image stream interrupted for more than 2s')
                reason = imu_failure_reason(imu_progress_received, imu_last_received,
                                            now, args.imu_timeout, imu_resume_grace_until)
                if reason:
                    raise RuntimeError(f'{reason} for more than {args.imu_timeout:g}s')
            if stats_fresh:
                for label, progress in (('clock', clock_progress), ('truth', truth_progress)):
                    if progress.stale(now, world_paused, time_resume_grace_until):
                        if ready:
                            raise RuntimeError(f'{label} timestamp stopped advancing for more than 2s')
                        missing.append(label + ' time progress')
            reason = monitor_failure_reason(ready, stats_fresh, missing, now, init_deadline)
            if reason:
                raise RuntimeError(reason)
            if not missing and not ready:
                ready = True
                print(f'[READY] Complete session: IMU, targets/motion, synchronous truth, clock, {len(OUTPUT_TYPES)} plotting sample streams and enabled Bridge', flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    except Exception as exc:
        print(f'[SESSION FAILED] {exc}; logs: {args.log_dir}', flush=True)
        return 1
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
