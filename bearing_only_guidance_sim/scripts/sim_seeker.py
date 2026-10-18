#!/usr/bin/env python3
"""Interface skeleton only: no bearing, tracking, evaluation or control math."""
import argparse
import math
import rclpy
from rclpy.node import Node
from bearing_only_guidance_msgs.msg import BearingObservation, TruthSnapshot
from target_config import load_target_config


def observation(snapshot):
    msg = BearingObservation()
    msg.header.stamp = snapshot.header.stamp
    msg.header.frame_id = 'body_guidance_c'
    msg.run_id, msg.epoch = snapshot.run_id, snapshot.epoch
    msg.q_beta = msg.q_alpha = math.nan
    msg.valid = False
    msg.status = BearingObservation.NOT_IMPLEMENTED
    msg.reason = 'NOT_IMPLEMENTED'
    return msg


class SimSeeker(Node):
    def __init__(self, tracked_target):
        super().__init__('sim_seeker', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.tracked_target = tracked_target
        self.output = self.create_publisher(BearingObservation, '/seeker/observation', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.on_snapshot, 10)
        self.get_logger().info(f'Interface skeleton enabled; selected {tracked_target}; all observations invalid')

    def on_snapshot(self, msg):
        # Resolve selection now; the future sensor implementation belongs here.
        selected = getattr(msg, self.tracked_target)
        self.output.publish(observation(msg))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target_config')
    args = parser.parse_args()
    config = load_target_config(args.target_config)
    rclpy.init()
    node = SimSeeker(config['tracked_target'])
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
