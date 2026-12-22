"""Drive the installed C++ ROS adapters with a synthetic PX4 and simulation clock."""
import math
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from bearing_only_guidance_msgs.msg import BearingObservation, GuidanceStatus, LosEstimate
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleAttitudeSetpoint,
                          VehicleControlMode, VehicleOdometry)
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from algorithm_inputs import fixed_camera, fixed_limits
from resolved_core_config import export_resolved_core


@pytest.mark.parametrize('tracking_mode', ['pn', 'center'])
def test_installed_visual_guidance_loss_and_recovery(tmp_path, tracking_mode):
    limits = fixed_limits()
    limits['methods']['pn']['truth'] = False
    limits['attitude_guidance']['mode'] = tracking_mode
    limits['target_loss_hold_timeout_s'] = .1
    config = tmp_path / 'core.resolved.json'
    export_resolved_core(config, limits, fixed_camera().config, dict(alpha=.85, beta=.18))
    binary = Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib/bearing_only_guidance_sim/core_nodes'
    domain = 100 + os.getpid() % 100
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    env.pop('BOG_TEST_OBSERVATION_GATE', None)
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('core_nodes_contract', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    processes = []
    log_path = tmp_path / 'core_nodes.log'
    estimates, statuses, heartbeats, attitudes, positions = [], [], [], [], []

    try:
        clock = node.create_publisher(Clock, '/clock', 10)
        odometry = node.create_publisher(VehicleOdometry, '/fmu/out/vehicle_odometry', qos_profile_sensor_data)
        mode = node.create_publisher(VehicleControlMode, '/fmu/out/vehicle_control_mode', qos_profile_sensor_data)
        camera = node.create_publisher(BearingObservation, '/seeker/observation', qos_profile_sensor_data)
        for kind, topic, received in (
            (LosEstimate, '/sim/guidance/los_estimate', estimates),
            (GuidanceStatus, '/sim/guidance/status', statuses),
            (OffboardControlMode, '/fmu/in/offboard_control_mode', heartbeats),
            (VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint_v1', attitudes),
            (TrajectorySetpoint, '/fmu/in/trajectory_setpoint', positions),
        ):
            node.create_subscription(kind, topic, received.append, 20)

        def wait(predicate, timeout=5.):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                assert all(child.poll() is None for child in processes), log_path.read_text()
            assert predicate(), (
                log_path.read_text(),
                [(s.header.stamp, s.state) for s in statuses[-5:]],
                [(e.publish_stamp, e.status) for e in estimates[-5:]],
            )

        with log_path.open('w') as log:
            for role in ('estimator', 'guidance'):
                processes.append(subprocess.Popen([str(binary), role, str(config)],
                                                  env=env, stdout=log, stderr=subprocess.STDOUT))
            wait(lambda: camera.get_subscription_count() >= 1 and mode.get_subscription_count() >= 1
                 and odometry.get_subscription_count() >= 2 and clock.get_subscription_count() >= 2,
                 timeout=10.)
            wait(lambda: all(node.count_publishers(topic) for topic in (
                '/sim/guidance/los_estimate', '/sim/guidance/status',
                '/fmu/in/offboard_control_mode', '/fmu/in/vehicle_attitude_setpoint_v1',
                '/fmu/in/trajectory_setpoint')))

            step_ns = 40_000_000

            def cycle(index, *, visible=True, x=0., offboard=True, reset_counter=0):
                sec, nanosec = divmod(5_000_000_000 + index * step_ns, 1_000_000_000)
                stamp_us = sec * 1_000_000 + nanosec // 1000
                odometry.publish(VehicleOdometry(timestamp=stamp_us, timestamp_sample=stamp_us,
                                                 pose_frame=VehicleOdometry.POSE_FRAME_NED,
                                                 velocity_frame=VehicleOdometry.VELOCITY_FRAME_NED,
                                                 q=[1., 0., 0., 0.], position=[x, 0., -10.],
                                                 velocity=[2., 0., 0.], reset_counter=reset_counter))
                mode.publish(VehicleControlMode(timestamp=stamp_us, flag_armed=True,
                                                flag_control_offboard_enabled=offboard))
                obs = BearingObservation(run_id='core-nodes-test', q_alpha=.15, q_beta=.04,
                                         valid=visible, status=(BearingObservation.VALID if visible
                                                                 else BearingObservation.TARGET_LOST),
                                         reason='' if visible else 'OUTSIDE_IMAGE')
                obs.header.stamp.sec, obs.header.stamp.nanosec = sec, nanosec
                camera.publish(obs)
                # Deliver the input before advancing the independent ROS simulation clock.
                deadline = time.monotonic() + .035
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.005)
                tick = Clock()
                tick.clock.sec, tick.clock.nanosec = sec, nanosec
                clock.publish(tick)
                wait(lambda: any(s.header.stamp == tick.clock for s in statuses)
                     and any(e.publish_stamp == tick.clock for e in estimates))
                return stamp_us, obs.header.stamp

            # Start ROS time and let the timers rebase on the first clock jump.
            for i in range(10):
                tick = Clock()
                tick.clock.sec, tick.clock.nanosec = 4, i * step_ns
                clock.publish(tick)
                executor.spin_once(timeout_sec=.02)
            wait(lambda: bool(statuses) and bool(estimates))
            cycle(0, offboard=False)
            cycle(1, offboard=False)
            cycle(2, offboard=False)
            assert not attitudes and not positions
            for i in range(3, 8):
                cycle(i)
            wait(lambda: statuses[-1].state == 'tracking' and bool(attitudes))
            _, stamp = cycle(8)
            if tracking_mode == 'center':
                assert any(e.header.stamp == stamp and e.los_valid and e.direction_only
                           and not e.rate_valid and not e.velocity_valid for e in estimates)
            else:
                wait(lambda: any(e.header.stamp == stamp and e.rate_valid for e in estimates))
                assert any(e.header.stamp == stamp and e.velocity_stamp == stamp
                           and e.los_valid and e.rate_valid and e.velocity_valid
                           and e.velocity_at_observation == pytest.approx([2., 0., 0.])
                           for e in estimates)
            tracking = attitudes[-1]
            assert tracking.thrust_body[2] < 0.
            if tracking_mode == 'center':
                assert tracking.thrust_body[2] == pytest.approx(-limits['thrust_max'])
            assert heartbeats[-1].attitude and not heartbeats[-1].position

            for i in range(9, 18):
                cycle(i, visible=False, x=float(i))
            wait(lambda: statuses[-1].state == 'holding' and len(positions) >= 2)
            assert any(s.state == 'holding_last_command' for s in statuses)
            assert attitudes[-1].q_d == pytest.approx(tracking.q_d)
            assert attitudes[-1].thrust_body == pytest.approx(tracking.thrust_body)
            assert heartbeats[-1].position and not heartbeats[-1].attitude
            assert positions[-1].position == pytest.approx(positions[-2].position)
            assert positions[-1].position[0] < 17
            assert all(math.isnan(x) for x in positions[-1].velocity)

            for i in range(18, 30):
                cycle(i)
            wait(lambda: statuses[-1].state == 'tracking' and attitudes[-1].timestamp > tracking.timestamp)

            cycle(30, reset_counter=1)
            assert estimates[-1].status == LosEstimate.RESET
            assert statuses[-1].state == 'fault'
            assert not statuses[-1].heartbeat_published and not statuses[-1].setpoint_published
            cycle(31, reset_counter=1)
            assert statuses[-1].state == 'fault'
    finally:
        for child in processes:
            if child.poll() is None:
                child.terminate()
        for child in processes:
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
