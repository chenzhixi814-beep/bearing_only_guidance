#!/usr/bin/env python3
"""ROS transport for the truth-independent LOS estimator."""
import argparse
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from bearing_only_guidance_msgs.msg import BearingObservation, LosEstimate
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from camera_up import CameraModel, load_camera_config
from los_estimator_core import LosEstimator, load_config


class LosEstimatorNode(Node):
    def __init__(self, camera, config):
        super().__init__('los_estimator', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.estimator = LosEstimator(tilt=camera.tilt, **config)
        self.output = self.create_publisher(LosEstimate, '/sim/guidance/los_estimate', 10)
        self.create_subscription(BearingObservation, '/seeker/observation', self.observe, qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
            lambda m: self.estimator.attitude(m.timestamp_sample*1000, m.q, m.quat_reset_counter), qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            lambda m: self.estimator.velocity(m.timestamp_sample*1000, (m.vx, m.vy, m.vz),
                m.v_xy_valid and m.v_z_valid, (m.xy_reset_counter, m.z_reset_counter, m.vxy_reset_counter, m.vz_reset_counter, m.heading_reset_counter)), qos_profile_sensor_data)
        self.create_timer(.02, self.cycle)

    def observe(self, m):
        self.estimator.observe(m.header.stamp.sec*10**9+m.header.stamp.nanosec,
            m.q_alpha, m.q_beta, m.valid and m.status == BearingObservation.VALID, m.run_id, m.epoch, m.status, m.reason)

    def cycle(self):
        r = self.estimator.tick(self.get_clock().now().nanoseconds)
        m = LosEstimate()
        m.header.frame_id = 'local_ned'
        for target, value in ((m.header.stamp, r.stamp), (m.publish_stamp, r.publish_stamp), (m.velocity_stamp, r.velocity_stamp)):
            target.sec, target.nanosec = divmod(value, 10**9)
        for name in ('run_id', 'epoch', 'los_ned', 'los_rate_ned', 'azimuth', 'elevation',
                     'azimuth_rate', 'elevation_rate', 'velocity_at_observation',
                     'los_valid', 'rate_valid', 'velocity_valid', 'status', 'reason'):
            value = getattr(r, name)
            setattr(m, name, list(value) if isinstance(value, tuple) else value)
        self.output.publish(m)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = LosEstimatorNode(CameraModel(load_camera_config(args.camera_config), view='seeker'), load_config(args.config))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
