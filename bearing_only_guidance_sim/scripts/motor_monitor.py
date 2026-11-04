#!/usr/bin/env python3
"""Plot vehicle motor speed commands, not measured speed or electrical power."""
import math
import sys
from vehicle_identity import ENTITY_NAME
from threading import Lock

import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from gz.transport import Node as GzNode
from gz.msgs.actuators_pb2 import Actuators
from sensor_msgs.msg import JointState


def motor_sample(values, stamp):
    """Gazebo commands are rad/s in motor index order; reject incomplete samples."""
    if len(values) != 4 or not all(math.isfinite(v) for v in values):
        return None
    msg = JointState()
    msg.header.stamp = stamp
    msg.name = [f'motor_{i}' for i in range(4)]
    msg.velocity = list(values)
    return msg


class MotorMonitor(Node):
    def __init__(self, entity=ENTITY_NAME):
        super().__init__('motor_monitor', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.output = self.create_publisher(JointState, '/sim/motors/speed_command', 10)
        self.lock = Lock()
        self.pending = None
        self.gz = GzNode()
        self.topic = f'/{entity}/command/motor_speed'
        if not self.gz.subscribe(Actuators, self.topic, self.receive):
            raise RuntimeError('Cannot subscribe to vehicle motor commands')
        self.create_timer(.02, self.publish)

    def receive(self, msg):
        # PX4's Gazebo command has no sample timestamp. Explicitly use ROS
        # simulation time at receipt; do not present this as acquisition time.
        stamp = self.get_clock().now().to_msg()
        sample = motor_sample(tuple(msg.velocity), stamp)
        with self.lock:
            self.pending = sample

    def publish(self):
        # Latest sample only, at most 50 Hz simulation time. Never refresh/repeat
        # stale commands; a stopped input must leave a gap in the plot.
        with self.lock:
            sample, self.pending = self.pending, None
        if sample is not None and (sample.header.stamp.sec or sample.header.stamp.nanosec):
            self.output.publish(sample)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = MotorMonitor(sys.argv[1] if len(sys.argv) > 1 else ENTITY_NAME)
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
        node.gz.unsubscribe(node.topic)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
