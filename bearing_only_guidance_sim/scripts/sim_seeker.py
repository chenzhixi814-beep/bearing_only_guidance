#!/usr/bin/env python3
"""Finite rectangular field-of-view, optical-origin bearing sensor from synchronous truth."""
import argparse
import math
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from bearing_only_guidance_msgs.msg import BearingObservation, TruthSnapshot
from target_config import load_target_config
from guidance_math import bearing, camera_axes
from camera_up import CameraModel, load_camera_config, default_camera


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


class SimSeeker(Node):
    def __init__(self, tracked_target, camera):
        super().__init__('sim_seeker', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tracked_target = tracked_target
        self.camera = camera
        self.output = self.create_publisher(BearingObservation, '/seeker/observation', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.on_snapshot, 10)
        self.get_logger().info(f'Finite-FOV optical-origin seeker enabled; selected {tracked_target}; angles rad')

    def on_snapshot(self, msg):
        self.output.publish(observation(msg, self.tracked_target, camera=self.camera))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target_config')
    parser.add_argument('--camera-config', required=True)
    args = parser.parse_args()
    camera = CameraModel(load_camera_config(args.camera_config), view='seeker')
    config = load_target_config(args.target_config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = SimSeeker(config['tracked_target'], camera)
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
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
