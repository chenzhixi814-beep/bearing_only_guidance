#!/usr/bin/env python3
"""Finite rectangular field-of-view, optical-origin bearing sensor from synchronous truth.

Optionally also emits the hezi v1 32-byte UDP frames consumed by the onboard
control runtime.  The ROS topic remains the existing sim path; `--vision-udp`
is only passed by the onboard launch backend.
"""
import argparse
import math
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from bearing_only_guidance_msgs.msg import BearingObservation, TruthSnapshot
from target_config import load_target_config
from guidance_math import bearing
from camera_up import CameraModel, load_camera_config, default_camera
from vision_v1 import LOOPBACK, UdpSender, load_vision_config


def observation(snapshot, tracked_target="target_point", camera=None):
    camera = camera or default_camera()
    msg = BearingObservation()
    msg.header.stamp = snapshot.header.stamp
    msg.header.frame_id = 'body_guidance_c'
    msg.run_id, msg.epoch = snapshot.run_id, snapshot.epoch
    msg.q_beta = msg.q_alpha = math.nan
    msg.valid = False
    msg.status = BearingObservation.NOT_IMPLEMENTED
    try:
        if not snapshot.custom_drone_valid or not getattr(snapshot, tracked_target + '_valid'):
            raise ValueError('missing or invalid custom_drone / ' + tracked_target)
        source = snapshot.custom_drone.pose
        target = getattr(snapshot, tracked_target).pose.position
        relative = tuple(getattr(target, a)-getattr(source.position, a) for a in 'xyz')
        q = source.orientation
        relative = camera.relative_from_com(relative, (q.w, q.x, q.y, q.z))
        projection = camera.project(relative, (q.w, q.x, q.y, q.z))
        if not projection['visible']:
            msg.status = BearingObservation.TARGET_LOST
            msg.reason = 'BEHIND_CAMERA' if projection['depth'] <= 0 else 'OUTSIDE_IMAGE'
            return msg
        msg.q_beta, msg.q_alpha = bearing(relative, (q.w, q.x, q.y, q.z), camera.tilt)
        msg.valid, msg.status, msg.reason = True, BearingObservation.VALID, ('VALID' if projection['margin_ok'] else 'MARGIN_VIOLATION')
    except ValueError as exc:
        msg.status, msg.reason = BearingObservation.INVALID_GEOMETRY, str(exc)
    return msg


def parse_udp(value):
    if ':' in value:
        host, port_text = value.rsplit(':', 1)
    else:
        host, port_text = '127.0.0.1', value
    host = host or '127.0.0.1'
    port = int(port_text)
    if host != LOOPBACK or not 1 <= port <= 65535:
        raise ValueError('vision UDP must use loopback with port 1..65535')
    return host, port


def load_udp_sender(parser, udp_value, config_path):
    if not config_path:
        parser.error('--vision-config is required with --vision-udp')
    try:
        mapping, _ = load_vision_config(config_path)
        host, port = parse_udp(udp_value) if udp_value else (LOOPBACK, mapping.port)
        if port != mapping.port:
            raise ValueError(f'vision config port {mapping.port} does not match --vision-udp {port}')
    except (OSError, ValueError) as exc:
        parser.error(f'vision UDP setup failed: {exc}')
    return UdpSender(mapping, host, port)


class SimSeeker(Node):
    def __init__(self, tracked_target, camera, sender=None):
        super().__init__('sim_seeker', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tracked_target = tracked_target
        self.camera = camera
        self.sender = sender
        self.output = self.create_publisher(BearingObservation, '/seeker/observation', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.on_snapshot, 10)
        self.get_logger().info(f'Finite-FOV optical-origin sensor enabled; selected {tracked_target}; angles rad')
        if sender is not None:
            self.get_logger().info(
                f'Vision v1 UDP output -> {sender.address[0]}:{sender.address[1]}, '
                f'mode 0x{sender.mapping.mode:02x}')

    def on_snapshot(self, msg):
        observation_msg = observation(msg, self.tracked_target, camera=self.camera)
        if self.sender is not None:
            result_ns = time.monotonic_ns()
            had_source_changed = self.sender.source_changed
            self.sender.send(observation_msg, msg.capture_monotonic_ns, result_ns)
            if not had_source_changed and self.sender.source_changed:
                self.get_logger().error(
                    'Vision sample source changed. Restart the SITL session to resume vision UDP.')
        self.output.publish(observation_msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target_config')
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--vision-udp',
                        help='optional loopback endpoint assertion for hezi v1 output')
    parser.add_argument('--vision-config',
                        help='enable hezi v1 output using this mapping JSON')
    args = parser.parse_args()
    camera = CameraModel(load_camera_config(args.camera_config), view='seeker')
    config = load_target_config(args.target_config)
    sender = load_udp_sender(parser, args.vision_udp, args.vision_config) if args.vision_config or args.vision_udp else None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = SimSeeker(config['tracked_target'], camera, sender=sender)
    executor = rclpy.executors.SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    try:
        while not stop_requested and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if sender is not None:
            node.get_logger().info(
                f'Vision UDP summary: sent={sender.sent} lost={sender.lost} '
                f'skipped={sender.skipped} errors={sender.errors}')
            sender.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
