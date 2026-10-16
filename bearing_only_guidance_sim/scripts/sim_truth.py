#!/usr/bin/env python3
"""Publish the three Gazebo world NED entity states at 50 simulation Hz."""

import argparse
import math
import threading
import time

import rclpy
from gz.msgs.clock_pb2 import Clock
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from simulation_interfaces.msg import EntityState

from target_config import load_target_config
from target_drone_trajectory import Pose, target_velocity


def ned_to_enu(x, y, z):
    return (y, x, -z)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def multiply_quaternions(left, right):
    """Hamilton product of quaternions in geometry_msgs (x, y, z, w) order."""
    x1, y1, z1, w1 = left
    x2, y2, z2, w2 = right
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def gazebo_orientation_to_ned_frd(orientation):
    """Convert Gazebo FLU-to-ENU orientation to PX4 FRD-to-NED."""
    half_turn = math.sqrt(0.5)
    enu_to_ned_rotation = (half_turn, half_turn, 0.0, 0.0)
    flu_to_frd_rotation = (1.0, 0.0, 0.0, 0.0)
    return multiply_quaternions(
        multiply_quaternions(enu_to_ned_rotation, orientation),
        flu_to_frd_rotation,
    )


class SimTruth(Node):
    def __init__(self, world, config):
        super().__init__('sim_truth')
        self.lock = threading.Lock()
        self.sim_ns = None
        self.last_publish_ns = None
        self.poses = {}
        self.groundtruth = None
        self.groundtruth_received = 0.0
        self.motion = config['targets']['target_drone']['motion']
        point = config['targets']['target_point']['position']
        self.center = (point['x'], point['y'])
        self.state_publishers = {
            name: self.create_publisher(EntityState, f'/sim/truth/{name}/state', 10)
            for name in ('x500_0', 'target_point', 'target_drone')
        }
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_groundtruth_v1',
            self.on_groundtruth,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.gz = GazeboNode()
        scene_service = f'/world/{world}/scene/info'
        self.get_logger().info(f'Waiting for Gazebo service {scene_service}')
        while scene_service not in self.gz.service_list():
            time.sleep(1)
        self.gz.subscribe(Clock, f'/world/{world}/clock', self.on_clock)
        self.gz.subscribe(Pose_V, f'/world/{world}/pose/info', self.on_poses)
        self.create_timer(0.02, self.publish_states)
        self.get_logger().info(f'Waiting for Gazebo clock and poses in world {world}, and PX4 ground truth')

    def on_clock(self, msg):
        ns = msg.sim.sec * 1_000_000_000 + msg.sim.nsec
        with self.lock:
            self.sim_ns = ns

    def on_poses(self, msg):
        poses = {}
        for item in msg.pose:
            if item.name in self.state_publishers:
                p, q = item.position, item.orientation
                poses[item.name] = (
                    (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                )
        with self.lock:
            self.poses.update(poses)

    def on_groundtruth(self, msg):
        with self.lock:
            self.groundtruth = msg
            self.groundtruth_received = time.monotonic()

    @staticmethod
    def state(stamp_ns, position, orientation, velocity):
        state = EntityState()
        state.header.stamp.sec, state.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        state.header.frame_id = 'gazebo_world_ned'
        state.pose.position.x, state.pose.position.y, state.pose.position.z = position
        state.pose.orientation.x, state.pose.orientation.y, state.pose.orientation.z, state.pose.orientation.w = orientation
        state.twist.linear.x, state.twist.linear.y, state.twist.linear.z = velocity
        unavailable = math.nan
        state.twist.angular.x = state.twist.angular.y = state.twist.angular.z = unavailable
        state.acceleration.linear.x = state.acceleration.linear.y = state.acceleration.linear.z = unavailable
        state.acceleration.angular.x = state.acceleration.angular.y = state.acceleration.angular.z = unavailable
        return state

    def publish_states(self):
        with self.lock:
            stamp_ns = self.sim_ns
            if stamp_ns is None:
                return
            if self.last_publish_ns is not None and stamp_ns < self.last_publish_ns:
                self.poses.clear()
                self.groundtruth = None
                self.last_publish_ns = None
            if self.last_publish_ns is not None and stamp_ns - self.last_publish_ns < 20_000_000:
                return
            self.last_publish_ns = stamp_ns
            poses = dict(self.poses)
            truth = self.groundtruth
            truth_fresh = time.monotonic() - self.groundtruth_received < 0.5

        for name in ('target_point', 'target_drone'):
            if name not in poses:
                continue
            position, orientation = poses[name]
            if name == 'target_point':
                velocity = (0.0, 0.0, 0.0)
            else:
                qx, qy, qz, qw = orientation
                yaw = math.atan2(2 * (qw * qz + qx * qy),
                                 1 - 2 * (qy * qy + qz * qz))
                pose = Pose(*position, yaw)
                velocity = target_velocity(self.motion['mode'], pose,
                                           self.motion['speed'], self.center)
            self.state_publishers[name].publish(self.state(
                stamp_ns, enu_to_ned(*position),
                gazebo_orientation_to_ned_frd(orientation), enu_to_ned(*velocity)))

        if 'x500_0' in poses and truth is not None and truth_fresh:
            _, orientation = poses['x500_0']
            position = (truth.x, truth.y, truth.z)
            velocity = (truth.vx, truth.vy, truth.vz)
            self.state_publishers['x500_0'].publish(self.state(
                stamp_ns, position, gazebo_orientation_to_ned_frd(orientation), velocity))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('target_config')
    args = parser.parse_args()
    config = load_target_config(args.target_config)
    rclpy.init()
    node = SimTruth(args.world, config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
