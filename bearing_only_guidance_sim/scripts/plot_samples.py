#!/usr/bin/env python3
"""Copy PX4 values into plotting messages stamped at acquisition, never receipt."""
import math

import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, Vector3Stamped, QuaternionStamped
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude, SensorCombined, VehicleAngularVelocity, VehicleRatesSetpoint

OUTPUT_TYPES = {
    '/sim/control/body_rates_setpoint': Vector3Stamped,
    '/sim/estimate/custom_drone_0/angular_velocity_frd': Vector3Stamped,
    '/sim/estimate/custom_drone_0/position': PointStamped,
    '/sim/estimate/custom_drone_0/velocity': Vector3Stamped,
    '/sim/estimate/custom_drone_0/attitude': QuaternionStamped,
    '/sim/imu/gyro': Vector3Stamped,
    '/sim/imu/acceleration': Vector3Stamped,
}


def stamped(message_type, microseconds, values, member, frame):
    if microseconds <= 0 or microseconds // 1_000_000 > 2**31 - 1:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    msg = message_type()
    msg.header.stamp.sec, remainder = divmod(int(microseconds), 1_000_000)
    msg.header.stamp.nanosec = remainder * 1000
    msg.header.frame_id = frame
    for field, value in zip('xyzw', values):
        setattr(getattr(msg, member), field, float(value))
    return msg


def local_samples(msg):
    frame = 'gazebo_ekf_initial_ned'
    position = stamped(PointStamped, msg.timestamp_sample, (msg.x, msg.y, msg.z), 'point', frame) if msg.xy_valid and msg.z_valid else None
    velocity = stamped(Vector3Stamped, msg.timestamp_sample, (msg.vx, msg.vy, msg.vz), 'vector', frame) if msg.v_xy_valid and msg.v_z_valid else None
    return position, velocity


def attitude_sample(msg):
    w, x, y, z = msg.q
    return stamped(QuaternionStamped, msg.timestamp_sample, (x, y, z, w), 'quaternion', 'gazebo_ekf_initial_ned')


def imu_samples(msg):
    gyro = stamped(Vector3Stamped, msg.timestamp, msg.gyro_rad, 'vector', 'base_link_frd')
    relative = msg.accelerometer_timestamp_relative
    acceleration = None if relative == SensorCombined.RELATIVE_TIMESTAMP_INVALID else stamped(
        Vector3Stamped, msg.timestamp + relative, msg.accelerometer_m_s2, 'vector', 'base_link_frd')
    return gyro, acceleration


def rate_setpoint_sample(msg):
    return stamped(Vector3Stamped, msg.timestamp, (msg.roll, msg.pitch, msg.yaw),
                   'vector', 'base_link_frd')


def angular_velocity_sample(msg):
    return stamped(Vector3Stamped, msg.timestamp_sample, msg.xyz, 'vector', 'base_link_frd')


class PlotSamples(Node):
    def __init__(self):
        super().__init__('plot_samples')
        self.outputs = {topic: self.create_publisher(kind, topic, 10) for topic, kind in OUTPUT_TYPES.items()}
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.local, qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.attitude, qos_profile_sensor_data)
        self.create_subscription(VehicleRatesSetpoint, '/fmu/out/vehicle_rates_setpoint',
                                 lambda msg: self.publish('/sim/control/body_rates_setpoint', rate_setpoint_sample(msg)), qos_profile_sensor_data)
        self.create_subscription(VehicleAngularVelocity, '/fmu/out/vehicle_angular_velocity',
                                 lambda msg: self.publish('/sim/estimate/custom_drone_0/angular_velocity_frd', angular_velocity_sample(msg)), qos_profile_sensor_data)
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.imu, qos_profile_sensor_data)

    def publish(self, topic, msg):
        if msg is not None:
            self.outputs[topic].publish(msg)

    def local(self, msg):
        position, velocity = local_samples(msg)
        self.publish('/sim/estimate/custom_drone_0/position', position)
        self.publish('/sim/estimate/custom_drone_0/velocity', velocity)

    def attitude(self, msg):
        self.publish('/sim/estimate/custom_drone_0/attitude', attitude_sample(msg))

    def imu(self, msg):
        gyro, acceleration = imu_samples(msg)
        self.publish('/sim/imu/gyro', gyro)
        self.publish('/sim/imu/acceleration', acceleration)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = PlotSamples()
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
