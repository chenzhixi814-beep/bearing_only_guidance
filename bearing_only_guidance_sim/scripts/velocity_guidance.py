#!/usr/bin/env python3
"""Manual-entry velocity Offboard; never sends vehicle commands or reads truth."""
from collections import deque
import argparse
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3Stamped
from bearing_only_guidance_msgs.msg import BearingObservation, GuidanceStatus
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleControlMode
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
from guidance_math import AttitudeBuffer, los_ned, yaw


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vector(stamp, values):
    msg = Vector3Stamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    msg.header.frame_id = 'local_ned'
    msg.vector.x, msg.vector.y, msg.vector.z = map(float, values)
    return msg


class Guidance:
    def __init__(self, speed=1.):
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('guidance speed must be finite and positive')
        self.speed = speed
        self.attitudes = AttitudeBuffer()
        self.observation = self.local = self.mode = None
        self.pending = deque(maxlen=100)
        self.local_history = deque(maxlen=100)
        self.mode_history = deque(maxlen=10)
        self.segment = None
        self.last_now = None
        self.since = None
        self.locked = False
        self.active = False
        self.heading = None
        self.fault = 'waiting for inputs'

    def invalidate(self, reason):
        self.locked |= self.active or bool(self.mode and self.mode.flag_control_offboard_enabled)
        self.attitudes.samples.clear()
        self.pending.clear()
        self.local_history.clear()
        self.mode_history.clear()
        self.observation = self.local = self.mode = None
        self.since = self.heading = None
        self.active = False
        self.fault = reason

    def attitude(self, msg):
        try:
            if self.attitudes.samples and msg.quat_reset_counter != self.reset_counter:
                raise ValueError('attitude estimator reset')
            self.attitudes.add(msg.timestamp_sample * 1000, msg.q)
            self.reset_counter = msg.quat_reset_counter
        except ValueError as exc:
            self.invalidate(str(exc))

    def observe(self, msg):
        segment = (msg.run_id, msg.epoch)
        if self.segment is not None and segment != self.segment:
            self.invalidate('observation segment changed')
        elif self.observation and stamp_ns(msg.header.stamp) < stamp_ns(self.observation.header.stamp):
            self.invalidate('observation time moved backward')
        self.segment = segment
        if not msg.valid or msg.status != BearingObservation.VALID or not all(
                math.isfinite(a) for a in (msg.q_alpha, msg.q_beta)):
            self.invalidate('invalid observation: ' + msg.reason)
            return
        self.observation = msg
        self.pending.append(msg)

    def position(self, msg):
        if not (msg.v_xy_valid and msg.v_z_valid and all(math.isfinite(v) for v in (msg.vx, msg.vy, msg.vz))):
            self.invalidate('invalid velocity estimate')
            return
        if self.local and msg.timestamp_sample < self.local.timestamp_sample:
            self.invalidate('velocity time moved backward')
        self.local = msg
        self.local_history.append(msg)

    def control_mode(self, msg):
        if self.mode and msg.timestamp < self.mode.timestamp:
            self.invalidate('control mode time moved backward')
        self.mode = msg
        self.mode_history.append(msg)

    def tick(self, now):
        if self.last_now is not None and now < self.last_now:
            self.invalidate('simulation time moved backward')
        elif self.last_now is not None and now-self.last_now > 500_000_000:
            self.invalidate('control cycle gap exceeded 0.5 s')
        self.last_now = now
        # /clock and DDS can arrive in either order within a physics step.
        # Defer future samples; never reinterpret them as time regressions.
        observation = next((m for m in reversed(self.pending) if stamp_ns(m.header.stamp) <= now), None)
        local = next((m for m in reversed(self.local_history) if m.timestamp_sample*1000 <= now), None)
        mode = next((m for m in reversed(self.mode_history) if m.timestamp*1000 <= now), None)
        attitude_time = next((t for t, _ in reversed(self.attitudes.samples) if t <= now), None)
        if mode and not mode.flag_control_offboard_enabled:
            self.locked = False
        if mode and not (mode.flag_control_offboard_enabled and mode.flag_armed):
            self.active = False
            self.heading = None
        status = GuidanceStatus()
        status.header.stamp.sec, status.header.stamp.nanosec = divmod(now, 1_000_000_000)
        status.header.frame_id = 'local_ned'
        status.observation_age = math.nan if observation is None else (now-stamp_ns(observation.header.stamp))/1e9
        status.offboard_active = bool(mode and mode.flag_control_offboard_enabled and mode.flag_armed)
        heartbeat = setpoint = sight = None
        reason = self.fault
        if observation and local and mode and attitude_time is not None:
            stamps = [stamp_ns(observation.header.stamp), local.timestamp_sample*1000,
                      mode.timestamp*1000, attitude_time]
            # Commander publishes unchanged control mode every ~504 ms.
            limits = (500_000_000, 500_000_000, 600_000_000, 500_000_000)
            if any(now-t > limit for t, limit in zip(stamps, limits)):
                reason = 'stale input: ' + ', '.join(name for name, t, limit in zip(
                    ('observation', 'velocity', 'control mode', 'attitude'), stamps, limits) if now-t > limit)
                self.invalidate(reason)
            else:
                matched = next(((obs, self.attitudes.at(stamp_ns(obs.header.stamp)))
                                for obs in reversed(self.pending)
                                if 0 <= now-stamp_ns(obs.header.stamp) <= 500_000_000
                                and self.attitudes.at(stamp_ns(obs.header.stamp)) is not None), None)
                q = matched[1] if matched else None
                if q is None:
                    reason = 'waiting for attitude bracket (maximum 100 ms; no extrapolation)'
                    # A new sample may wait for the right bracket; use the prior
                    # observation only until its bounded freshness deadline.
                elif self.locked:
                    reason = 'fault latched: manually leave Offboard before re-entry'
                else:
                    obs = matched[0]
                    sight = vector(stamp_ns(obs.header.stamp), los_ned(obs.q_alpha, obs.q_beta, q))
                    status.observation_age = (now-stamp_ns(obs.header.stamp))/1e9
                    if self.since is None:
                        self.since = now
                    heartbeat = OffboardControlMode()
                    heartbeat.timestamp = now // 1000
                    heartbeat.velocity = True
                    status.heartbeat_published = True
                    status.ready = now-self.since > 1_000_000_000
                    reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
                    if status.offboard_active and status.ready:
                        if self.heading is None:
                            self.heading = yaw(next(q for t, q in reversed(self.attitudes.samples) if t <= now))
                        setpoint = TrajectorySetpoint()
                        setpoint.timestamp = now // 1000
                        setpoint.position = setpoint.acceleration = setpoint.jerk = [math.nan]*3
                        setpoint.velocity = [self.speed*v for v in (sight.vector.x, sight.vector.y, sight.vector.z)]
                        setpoint.yaw, setpoint.yawspeed = self.heading, 0.
                        self.active = status.setpoint_published = True
                        reason = 'velocity Offboard active'
        if heartbeat is None:
            # Bracket misses also interrupt the continuous priming interval.
            self.since = None
            if self.active:
                self.invalidate(reason)
        status.reason = reason
        return status, heartbeat, setpoint, sight


class VelocityGuidance(Node):
    def __init__(self, speed):
        super().__init__('velocity_guidance', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.guidance = Guidance(speed)
        self.outputs = [self.create_publisher(kind, topic, 10) for kind, topic in (
            (GuidanceStatus, '/sim/guidance/status'),
            (OffboardControlMode, '/fmu/in/offboard_control_mode'),
            (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
            (Vector3Stamped, '/sim/guidance/los_ned'))]
        self.velocity_output = self.create_publisher(Vector3Stamped, '/sim/guidance/velocity_setpoint', 10)
        for kind, topic, callback in (
            (BearingObservation, '/seeker/observation', self.guidance.observe),
            (VehicleAttitude, '/fmu/out/vehicle_attitude', self.guidance.attitude),
            (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.guidance.position),
            (VehicleControlMode, '/fmu/out/vehicle_control_mode', self.guidance.control_mode)):
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        self.last_reason = None
        self.create_timer(.02, self.cycle)

    def cycle(self):
        now = self.get_clock().now().nanoseconds
        messages = self.guidance.tick(now)
        # Heartbeat precedes trajectory publication, per PX4 ROS 2 interface.
        for output, msg in zip(self.outputs, messages):
            if msg is not None:
                output.publish(msg)
        # Publish the computed demand for PJ even before manual Offboard entry.
        # The PX4 trajectory remains gated separately by mode and arming.
        if messages[3] is not None:
            sight = messages[3].vector
            self.velocity_output.publish(vector(now, [self.guidance.speed*v for v in (sight.x, sight.y, sight.z)]))
        if messages[0].reason != self.last_reason:
            self.get_logger().info(messages[0].reason)
            self.last_reason = messages[0].reason


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=1.)
    args = parser.parse_args()
    rclpy.init()
    node = VelocityGuidance(args.speed)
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
