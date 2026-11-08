"""Read-only live SITL audit: Gazebo physical IMU stamp -> PX4 -> plotting."""
import json
import math
import os
os.environ.setdefault('GZ_IP', '127.0.0.1')
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3Stamped
from rosgraph_msgs.msg import Clock
from px4_msgs.msg import VehicleAngularVelocity, VehicleRatesSetpoint, VehicleStatus, SensorCombined
from gz.transport import Node
from gz.msgs.imu_pb2 import IMU

rclpy.init()
node = rclpy.create_node('body_rate_sample_time_audit')
gazebo = Node()
imu_stamps = set()
def imu(msg):
    imu_stamps.add(msg.header.stamp.sec*1_000_000 + msg.header.stamp.nsec//1000)
assert gazebo.subscribe(IMU, '/world/baylands/model/custom_drone_0/link/base_link/sensor/imu_sensor/imu', imu)
raw = []; targets = []; status = []; clocks = []; combined = []; gyro_plot = []; acceleration_plot = []
node.create_subscription(SensorCombined, '/fmu/out/sensor_combined', combined.append, qos_profile_sensor_data)
node.create_subscription(Vector3Stamped, '/sim/imu/gyro', gyro_plot.append, qos_profile_sensor_data)
node.create_subscription(Vector3Stamped, '/sim/imu/acceleration', acceleration_plot.append, qos_profile_sensor_data)
node.create_subscription(VehicleAngularVelocity, '/fmu/out/vehicle_angular_velocity', raw.append, qos_profile_sensor_data)
node.create_subscription(VehicleRatesSetpoint, '/fmu/out/vehicle_rates_setpoint', targets.append, qos_profile_sensor_data)
node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', status.append, qos_profile_sensor_data)
node.create_subscription(Clock, '/clock', lambda m: clocks.append(m.clock.sec*1_000_000 + m.clock.nanosec//1000), qos_profile_sensor_data)
topics = ['/sim/control/body_rates_setpoint', '/sim/estimate/custom_drone_0/angular_velocity_frd',
          '/sim/truth/custom_drone_0/angular_velocity_frd']
outputs = {t: [] for t in topics}
for topic in topics:
    node.create_subscription(Vector3Stamped, topic, lambda m, topic=topic: outputs[topic].append(m), 1000)
try:
    end = time.monotonic()+6
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)
    gazebo.unsubscribe('/world/baylands/model/custom_drone_0/link/base_link/sensor/imu_sensor/imu')
    assert len(imu_stamps) > 100 and raw and targets and clocks and status
    assert all(m.arming_state == VehicleStatus.ARMING_STATE_DISARMED for m in status)
    compared = [m for m in raw if min(imu_stamps) <= m.timestamp_sample <= max(imu_stamps)]
    assert len(compared) > 100
    unmatched = [m.timestamp_sample for m in compared if m.timestamp_sample not in imu_stamps]
    assert not unmatched, unmatched[:10]
    def stamp_us(msg):
        return msg.header.stamp.sec*1_000_000 + msg.header.stamp.nanosec//1000
    raw_map = {m.timestamp_sample: tuple(m.xyz) for m in raw}
    feedback = outputs[topics[1]]
    pairs = [(m, raw_map[stamp_us(m)]) for m in feedback if stamp_us(m) in raw_map]
    assert len(pairs) > 100
    assert all((m.vector.x, m.vector.y, m.vector.z) == values for m, values in pairs)
    gyro_raw = {m.timestamp: tuple(m.gyro_rad) for m in combined}
    acceleration_raw = {m.timestamp + m.accelerometer_timestamp_relative: tuple(m.accelerometer_m_s2)
                        for m in combined if m.accelerometer_timestamp_relative != SensorCombined.RELATIVE_TIMESTAMP_INVALID}
    legacy_pairs = {}
    for label, messages, source in (('gyro', gyro_plot, gyro_raw), ('acceleration', acceleration_plot, acceleration_raw)):
        matching = [m for m in messages if stamp_us(m) in source]
        physical = [m for m in matching if min(imu_stamps) <= stamp_us(m) <= max(imu_stamps)]
        assert len(physical) > 100, label
        assert all(stamp_us(m) in imu_stamps for m in physical), label
        assert all((m.vector.x, m.vector.y, m.vector.z) == source[stamp_us(m)] for m in physical), label
        legacy_pairs[label] = len(physical)
    assert abs(clocks[-1]-raw[-1].timestamp_sample) < 100_000
    assert abs(clocks[-1]-targets[-1].timestamp) < 100_000
    report = {'armed': False, 'gazebo_physical_imu_samples': len(imu_stamps),
              'feedback_samples_compared_to_gazebo': len(compared),
              'unmatched_physical_sample_stamps': len(unmatched),
              'feedback_plot_pairs_exact_stamp_and_values': len(pairs),
              'legacy_imu_pairs_physical_stamps_and_exact_values': legacy_pairs,
              'clock_us': clocks[-1], 'feedback_sample_us': raw[-1].timestamp_sample,
              'target_generation_us': targets[-1].timestamp, 'outputs': {}}
    for topic, messages in outputs.items():
        stamps = [stamp_us(m) for m in messages]
        assert len(stamps) > 100
        assert all(b > a for a, b in zip(stamps, stamps[1:]))
        assert all(math.isfinite(v) for m in messages for v in (m.vector.x, m.vector.y, m.vector.z))
        report['outputs'][topic] = {'samples': len(stamps), 'first_sample_us': stamps[0],
                                  'last_sample_us': stamps[-1],
                                  'hz_per_sim_second': (len(stamps)-1)*1e6/(stamps[-1]-stamps[0])}
    print(json.dumps(report, indent=2))
finally:
    gazebo.unsubscribe('/world/baylands/model/custom_drone_0/link/base_link/sensor/imu_sensor/imu')
    del gazebo
    node.destroy_node()
    rclpy.shutdown()
