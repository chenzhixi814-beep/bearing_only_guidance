#!/usr/bin/env python3
"""Publish advancing IMU timestamps and inject one backward reset for manual SITL acceptance."""
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import SensorCombined


class TimestampResetPublisher(Node):
    def __init__(self):
        super().__init__('manual_imu_timestamp_reset')
        self.timestamp = 1_000_000_000
        self.reset_requested = threading.Event()
        self.reset_injected = False
        self.publisher = self.create_publisher(
            SensorCombined, '/fmu/out/sensor_combined', qos_profile_sensor_data)
        self.timer = self.create_timer(0.02, self.publish_sample)
        threading.Thread(target=self.wait_for_reset, daemon=True).start()

    def wait_for_reset(self):
        input('After stopping PX4 uXRCE-DDS, press Enter to move the timestamp backward: ')
        self.reset_requested.set()

    def publish_sample(self):
        if self.reset_requested.is_set() and not self.reset_injected:
            previous = self.timestamp
            self.timestamp = 1
            self.reset_injected = True
            print(f'[INJECTED] IMU timestamp moved backward from {previous} to 1', flush=True)
        msg = SensorCombined()
        msg.timestamp = self.timestamp
        self.publisher.publish(msg)
        self.timestamp += 20_000


def main():
    rclpy.init()
    node = TimestampResetPublisher()
    print('[PUBLISHING] Synthetic IMU timestamp stream at 50 Hz', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
