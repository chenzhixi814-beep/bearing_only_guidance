#!/usr/bin/env python3
"""Publish world truth and truth relative to the EKF reference event."""
from collections import deque
from copy import deepcopy
import math
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import TruthSnapshot
from px4_msgs.msg import VehicleLocalPosition
from simulation_interfaces.msg import EntityState
from geometry_msgs.msg import Vector3Stamped
from guidance_math import rotate
from frame_math import enu_to_ned, ned_to_enu, gazebo_orientation_to_ned_frd


class EkfRelativeTruth:
    """Freeze truth at PX4's reference timestamp, never at an estimated position.

    On this Gazebo lockstep build, ref_timestamp is raw HRT microseconds (the
    DDS serializer adjusts timestamp/timestamp_sample only). It shares the
    Gazebo simulation epoch. Retain bounded history to allow DDS delivery lag.
    """

    def __init__(self):
        self.segment = None
        self.origin = None
        self.reference_ns = None
        self.history = deque(maxlen=3000)  # 60 simulation seconds at 50 Hz.
        self.invalid = False
        self.status = 'Waiting for EKF local reference and matching Gazebo truth'

    def set_reference(self, msg):
        if not (msg.xy_global and msg.z_global and msg.ref_timestamp > 0
                and math.isfinite(msg.ref_alt)):
            return
        reference_ns = int(msg.ref_timestamp) * 1000
        if self.reference_ns is not None and reference_ns != self.reference_ns:
            self.invalid = True
            self.status = 'EKF reference changed; restart SITL to rebuild the comparison frame'
            return
        self.reference_ns = reference_ns

    def find_origin(self):
        if self.reference_ns is None or self.invalid:
            return
        if self.reference_ns < self.history[0][0]:
            self.invalid = True
            self.status = 'EKF reference predates available truth; restart SITL (no extrapolation)'
            return
        previous = None
        for stamp, position in self.history:
            if stamp == self.reference_ns:
                self.origin = position
                break
            if stamp > self.reference_ns and previous is not None:
                before, p_before = previous
                if stamp - before > 40_000_000:
                    self.invalid = True
                    self.status = 'Truth gap at EKF reference exceeds 40 ms; origin unavailable'
                    return
                fraction = (self.reference_ns - before) / (stamp - before)
                self.origin = tuple(a + fraction * (b - a) for a, b in zip(p_before, position))
                break
            previous = (stamp, position)
        if self.origin is not None:
            self.status = (f'X500 comparison origin from Gazebo truth: {self.origin} m NED; '
                           f'EKF reference sim_time={self.reference_ns / 1e9:.6f} s; '
                           f'run_id={self.segment[0]}, epoch={self.segment[1]}')

    def convert(self, snapshot):
        segment = (snapshot.run_id, snapshot.epoch)
        if segment != self.segment:
            if self.segment is not None:
                self.reference_ns = None
            self.segment = segment
            self.origin = None
            self.history.clear()
            self.invalid = False
            self.status = 'Waiting for EKF local reference and matching Gazebo truth'
        stamp = snapshot.header.stamp.sec * 1_000_000_000 + snapshot.header.stamp.nanosec
        p = snapshot.custom_drone.pose.position
        if self.history and stamp <= self.history[-1][0]:
            self.invalid = True
            self.status = 'Truth time did not advance; restart SITL to rebuild the comparison frame'
        self.history.append((stamp, (p.x, p.y, p.z)))
        if self.origin is None:
            self.find_origin()
        if self.origin is None or self.invalid:
            return None
        state = deepcopy(snapshot.custom_drone)
        state.header.frame_id = 'gazebo_ekf_initial_ned'
        p = state.pose.position
        p.x -= self.origin[0]
        p.y -= self.origin[1]
        p.z -= self.origin[2]
        return state


def acceleration_samples(state):
    """Same-step COM motion acceleration; never substitute IMU specific force."""
    a = state.acceleration.linear
    q = state.pose.orientation
    values = (a.x, a.y, a.z)
    if not all(math.isfinite(v) for v in (*values, q.w, q.x, q.y, q.z)):
        return ()
    try:
        body = rotate((q.w, -q.x, -q.y, -q.z), values)
    except ValueError:
        return ()
    samples = []
    for frame, v in (('gazebo_world_ned', values), ('base_link_frd', body)):
        sample = Vector3Stamped()
        sample.header = deepcopy(state.header)
        sample.header.frame_id = frame
        sample.vector.x, sample.vector.y, sample.vector.z = v
        samples.append(sample)
    return samples


def angular_rate_sample(state):
    """Rotate same-step world NED angular velocity into body FRD (rad/s)."""
    a, q = state.twist.angular, state.pose.orientation
    if not all(math.isfinite(v) for v in (a.x, a.y, a.z, q.w, q.x, q.y, q.z)):
        return None
    try:
        body = rotate((q.w, -q.x, -q.y, -q.z), (a.x, a.y, a.z))
    except ValueError:
        return None
    sample = Vector3Stamped()
    sample.header = deepcopy(state.header)
    sample.header.frame_id = 'base_link_frd'
    sample.vector.x, sample.vector.y, sample.vector.z = body
    return sample


class SimTruth(Node):
    def __init__(self, tracked_target="target_point"):
        super().__init__('sim_truth', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tracked_target = tracked_target
        self.target_publisher = self.create_publisher(EntityState, '/sim/truth/target/state', 10)
        self.target_relative_publisher = self.create_publisher(
            Vector3Stamped, '/sim/evaluation/target/relative_position', 10)
        self.acceleration_outputs = [self.create_publisher(Vector3Stamped, topic, 10) for topic in (
            '/sim/truth/custom_drone_0/acceleration_ned', '/sim/truth/custom_drone_0/acceleration_frd')]
        self.angular_rate_output = self.create_publisher(
            Vector3Stamped, '/sim/truth/custom_drone_0/angular_velocity_frd', 10)
        self.local_frame = EkfRelativeTruth()
        self.last_alignment_status = None
        self.local_publisher = self.create_publisher(
            EntityState, '/sim/truth/custom_drone_0/state', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.on_snapshot, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.local_frame.set_reference, qos_profile_sensor_data)

    def on_snapshot(self, msg):
        target_valid = getattr(msg, self.tracked_target + '_valid')
        target = getattr(msg, self.tracked_target)
        if target_valid:
            self.target_publisher.publish(target)
        if msg.custom_drone_valid and target_valid:
            evaluation = Vector3Stamped()
            evaluation.header = msg.header
            for axis in 'xyz':
                setattr(evaluation.vector, axis,
                        getattr(target.pose.position, axis) - getattr(msg.custom_drone.pose.position, axis))
            self.target_relative_publisher.publish(evaluation)
        if not msg.custom_drone_valid:
            return
        for output, sample in zip(self.acceleration_outputs, acceleration_samples(msg.custom_drone)):
            output.publish(sample)
        angular = angular_rate_sample(msg.custom_drone)
        if angular is not None:
            self.angular_rate_output.publish(angular)
        relative = self.local_frame.convert(msg)
        if self.local_frame.status != self.last_alignment_status:
            log = self.get_logger().error if self.local_frame.invalid else self.get_logger().info
            log(self.local_frame.status)
            self.last_alignment_status = self.local_frame.status
        if relative is not None:
            self.local_publisher.publish(relative)


def main():
    import argparse
    from target_config import load_target_config
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target_config')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = SimTruth(load_target_config(args.target_config)['tracked_target'])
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
