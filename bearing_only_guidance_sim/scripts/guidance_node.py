#!/usr/bin/env python3
"""PN attitude guidance with manual Offboard entry."""
from collections import deque
from dataclasses import dataclass
import argparse
import math
import json
import time
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import String
from bearing_only_guidance_msgs.msg import GuidanceStatus, TruthSnapshot, LosRateNed, LosEstimate
from px4_msgs.msg import VehicleLocalPosition, VehicleControlMode, VehicleStatus
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleAttitude, VehicleAttitudeSetpoint
from target_config import load_target_config
from pn_math import geometry, acceleration as pn_acceleration
from camera_up import CameraModel, load_camera_config, default_camera
from guidance_core import GUIDANCE_PERIOD_S, load_limits
from guidance_math import yaw, rotate, camera_axes
from attitude_conversion import convert_acceleration, normalized_quaternion, apply_attitude_guidance


def finite_vector(values, length=3):
    """Return a tuple of finite floats, or None for bad shape/non-finite input."""
    try:
        result = tuple(map(float, values))
    except (TypeError, ValueError):
        return None
    if len(result) != length or not all(math.isfinite(v) for v in result):
        return None
    return result


def stamp_ns(stamp):
    """ROS Header 的秒/纳秒时间戳转换为整数纳秒。"""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vector(stamp, values):
    """构造 local_ned 下的带采样时间向量，供视线及速度监视话题使用。"""
    msg = Vector3Stamped()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    msg.header.frame_id = 'local_ned'
    msg.vector.x, msg.vector.y, msg.vector.z = map(float, values)
    return msg



@dataclass
class GuidanceInput:
    stamp: int
    geo: tuple
    heading: float
    own_velocity: tuple
    attitude: tuple
    distance: float
    run_id: str
    epoch: int


class Guidance:
    """跟踪控制计算与接管条件检查；tick() 计算消息，实际发布由 ROS 节点完成。"""
    def __init__(self, tracked_target="target_point", camera=None, limits=None):
        if tracked_target not in ('target_point', 'target_drone'):
            raise ValueError('tracked_target must be target_point or target_drone')
        self.camera = camera or default_camera()
        self.limits = limits or load_limits()
        self.attitude_history = deque(maxlen=100)
        self.last_attitude_command = None
        self.pending_attitude = None
        self.pending_acceleration_reference = None
        self.uses_truth = self.limits['methods']['pn']['truth']
        self.align_yaw_to_target = self.limits['align_yaw_to_target']
        self.attitude_mode = self.limits['attitude_guidance']['mode']
        self.blend_weight = self.limits['attitude_guidance']['blend_weight']
        self.optical_axis_frd = camera_axes(self.camera.tilt)[0]
        self.constraint_diagnostic = None
        self.tracked_target = tracked_target
        self.truth_history = deque(maxlen=100)
        self.truth_segment = self.truth_time = None
        self.nominal_heading = None
        self.diagnostic = self.acceleration_preview = None
        self.preview_attitude = None
        # 所有内部时间统一为仿真纳秒；PX4 消息的微秒时间在输入时转换。
        self.local = self.mode = None
        # 保存短历史，避免 DDS 数据先于 /clock 到达时错误使用“未来”样本。
        self.local_history = deque(maxlen=100)
        self.mode_history = deque(maxlen=10)
        self.last_now = None
        self.since = None
        # locked：接管中故障后的锁定；active：本计算器是否已实际生成接管指令。
        # heading：最近有效的目标航向，接管时用当前航向初始化；since：连续有效心跳准备期的起点。
        self.locked = False
        self.active = False
        self.heading = None
        self.fixed_heading = None
        self.fault = 'waiting for inputs'
        self.hold = None
        self.last_setpoint = None
        self.last_acceleration_time = self.last_publish_time = None
        self.state = 'preview'
        self.estimates = deque(maxlen=100)
        self.estimate_segment = None
        self.input_wait = None
        self.local_reset = None
        self.command_output = None
        self.previous_engaged = False
        self.nav_state_user_intention = None
        self.truth_gap_since = None

    def invalidate(self, reason):
        """清空输入与准备状态；Offboard 中故障需人工切出后才允许重新接管。"""
        self.locked |= self.active or bool(self.uses_truth and self.mode
            and self.mode.flag_control_offboard_enabled and self.mode.flag_armed)
        self.truth_history.clear()
        self.estimates.clear()
        self.clear_execution()
        self.truth_time = None
        self.local_history.clear()
        self.mode_history.clear()
        self.local = self.mode = None
        self.since = self.heading = self.nominal_heading = None
        self.fixed_heading = None
        self.active = False
        self.fault = reason
        self.truth_gap_since = None

    def estimate(self, msg):
        segment = (msg.run_id, msg.epoch)
        if self.estimate_segment is not None and segment != self.estimate_segment:
            self.invalidate('LOS observation segment changed')
        self.estimate_segment = segment
        self.estimates.append(msg)

    def truth(self, msg):
        """真值方法输入适配：缓存同一步 Gazebo 几何与速度。"""
        if not self.uses_truth:
            return
        # 会话或 epoch 改变后不可混用旧缓存；PN 接管中失效会锁定人工重入。
        segment = (msg.run_id, msg.epoch)
        stamp = stamp_ns(msg.header.stamp)
        if self.truth_segment is not None and segment != self.truth_segment:
            self.invalidate('truth segment changed')
            self.truth_history.clear()
        elif self.truth_time is not None and stamp < self.truth_time:
            self.invalidate('truth time moved backward')
            self.truth_history.clear()
        self.truth_segment, self.truth_time = segment, stamp
        target = getattr(msg, self.tracked_target)
        if not (msg.custom_drone_valid and getattr(msg, self.tracked_target + '_valid')):
            self.invalidate('invalid truth snapshot')
            return
        # r、v 均采用“目标减机体”，直接读取同一快照的世界 NED 数据。
        # 不经过 C 系测角，也不通过角度差分估计 LOS 角速率。
        r = tuple(getattr(target.pose.position, a)-getattr(msg.custom_drone.pose.position, a) for a in 'xyz')
        v = tuple(getattr(target.twist.linear, a)-getattr(msg.custom_drone.twist.linear, a) for a in 'xyz')
        try:
            geo = geometry(r, v)
        except ValueError as exc:
            # R≤1 μm 不更新几何；旧样本的时间戳不变，输入按 100 ms 判过期。
            if str(exc) != 'zero distance':
                self.invalidate(str(exc))
            return
        # 保存采样时刻的机体航向：首次接管时若 LOS 竖直，用它初始化航向。
        q = msg.custom_drone.pose.orientation
        try:
            heading = yaw((q.w, q.x, q.y, q.z))
        except ValueError:
            self.invalidate('invalid truth attitude')
            return
        self.truth_history.append(GuidanceInput(
            stamp, geo, heading, tuple(getattr(msg.custom_drone.twist.linear, a) for a in 'xyz'),
            (q.w, q.x, q.y, q.z), math.hypot(*r), msg.run_id, msg.epoch))

    def clear_execution(self):
        """Clear published attitude history and hold snapshot."""
        self.last_attitude_command = None
        self.pending_attitude = None
        self.pending_acceleration_reference = None
        self.last_acceleration_time = self.last_publish_time = None
        self.hold = None
        self.last_setpoint = None

    def position(self, msg):
        """Cache current estimated velocity and the local hold position."""
        valid = msg.xy_valid and msg.z_valid and all(math.isfinite(v) for v in (msg.x, msg.y, msg.z, msg.heading))
        if (not self.uses_truth):
            valid = valid and msg.v_xy_valid and msg.v_z_valid and all(math.isfinite(v) for v in (msg.vx, msg.vy, msg.vz))
        reset = (msg.xy_reset_counter, msg.z_reset_counter, msg.vxy_reset_counter, msg.vz_reset_counter, msg.heading_reset_counter)
        if self.local_reset is not None and reset != self.local_reset:
            self.invalidate('local estimator reset')
        self.local_reset = reset
        if not valid:
            self.invalidate('invalid local estimate')
            return
        if self.local and msg.timestamp_sample < self.local.timestamp_sample:
            self.invalidate('velocity time moved backward')
        self.local = msg
        self.local_history.append(msg)

    def attitude(self, msg):
        self.attitude_history.append(msg)

    def control_mode(self, msg):
        """缓存 PX4 模式和 armed 状态，作为是否允许发送轨迹指令的依据。"""
        if self.mode and msg.timestamp < self.mode.timestamp:
            self.invalidate('control mode time moved backward')
        self.mode = msg
        self.mode_history.append(msg)

    def vehicle_status(self, msg):
        self.nav_state_user_intention = msg.nav_state_user_intention

    def tick(self, now):
        """计算一次跟踪控制，now 为当前仿真时间（ns）。

        返回 (状态, Offboard 心跳, PX4 轨迹指令, NED 视线)。
        除状态外，其余可以为 None，表示本周期不发布对应消息。
        手动阶段发布心跳和预览；armed + Offboard 中发送姿态或固定位置保持。
        """
        compute_start = time.perf_counter()
        if self.last_now is not None and now < self.last_now:
            self.invalidate('simulation time moved backward')
        elif self.last_now is not None and now-self.last_now > 500_000_000:
            self.invalidate('control cycle gap exceeded 0.5 s')
        self.last_now = now
        # 同一个物理步中 /clock 与 DDS 到达顺序不固定。
        # 只使用时间戳 <= now 的样本，未来样本留待后续周期处理。
        local = next((m for m in reversed(self.local_history) if m.timestamp_sample*1000 <= now), None)
        mode = next((m for m in reversed(self.mode_history) if m.timestamp*1000 <= now), None)
        engaged = bool(mode and mode.flag_control_offboard_enabled and mode.flag_armed)
        if self.previous_engaged and not engaged:
            self.since = None
        self.previous_engaged = engaged
        if (mode and not mode.flag_control_offboard_enabled
                and self.nav_state_user_intention != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
            self.locked = False
        if mode and not (mode.flag_control_offboard_enabled and mode.flag_armed):
            self.active = False
            self.heading = None
            self.fixed_heading = None
            self.clear_execution()
        status = GuidanceStatus()
        self.publish_status = status
        status.header.stamp.sec, status.header.stamp.nanosec = divmod(now, 1_000_000_000)
        status.header.frame_id = 'local_ned'
        status.observation_age = math.nan
        status.offboard_active = bool(mode and mode.flag_control_offboard_enabled and mode.flag_armed)
        if status.offboard_active and not self.align_yaw_to_target and self.fixed_heading is None:
            if (local is not None and 0 <= now-local.timestamp_sample*1000 <= 100_000_000
                    and local.xy_valid and local.z_valid and math.isfinite(local.heading)):
                self.fixed_heading = local.heading
        # DDS 可能比 /clock 先到：只选采样时间≤now 的最新几何；输入年龄≤100 ms。
        truth = next((state for state in reversed(self.truth_history)
                      if 0 <= now-state.stamp <= 100_000_000), None)
        self.diagnostic = self.acceleration_preview = None
        self.preview_attitude = None
        self.constraint_diagnostic = None
        self.command_output = None
        # Truth-only diagnostic, stamped at the snapshot time.
        if truth:
            self.diagnostic = LosRateNed()
            self.diagnostic.header.stamp.sec, self.diagnostic.header.stamp.nanosec = divmod(truth.stamp, 10**9)
            self.diagnostic.header.frame_id = 'gazebo_world_ned'
            (self.diagnostic.azimuth, self.diagnostic.elevation,
             self.diagnostic.azimuth_rate, self.diagnostic.elevation_rate,
             self.diagnostic.angle_rates_valid) = truth.geo[3]
        heartbeat = setpoint = sight = None
        reason = self.fault
        self.input_wait = None
        if self.uses_truth:
            if truth is not None:
                self.truth_gap_since = None
            elif self.active:
                if self.truth_gap_since is None:
                    self.truth_gap_since = (self.truth_history[-1].stamp
                        if self.truth_history else now)
                if now-self.truth_gap_since <= 500_000_000:
                    self.input_wait = 'waiting for fresh truth snapshot'
        if (not self.uses_truth):
            truth = self.los_input(now, local)
        heartbeat, setpoint, sight, reason = self.attitude_tick(now, truth, mode, local, status)
        if heartbeat is None:
            status.heartbeat_published = False
            status.ready = False
            # 任何未生成心跳的周期都会打断准备期；接管中失效还会锁定重入。
            self.since = None
            if self.active:
                self.invalidate(reason)
        status.reason = reason
        status.state = self.state
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['state'] = status.state
            self.constraint_diagnostic['command_source'] = ('open_loop_preview'
                if self.command_output is not None else 'unavailable')
            self.constraint_diagnostic['execution_reason'] = reason
            self.constraint_diagnostic['cycle_compute_ms'] = (time.perf_counter()-compute_start)*1000
        return status, heartbeat, setpoint, sight


    def los_input(self, now, local):
        m = next((m for m in reversed(self.estimates) if stamp_ns(m.publish_stamp) <= now), None)
        if m is None:
            if self.active:
                self.invalidate('missing LOS estimator')
            return None
        if now-stamp_ns(m.publish_stamp) > 100_000_000:
            self.invalidate('LOS estimator publication timeout')
            return None
        if m.status == LosEstimate.RESET:
            self.invalidate('LOS estimator: '+m.reason)
            return None
        if m.status in (LosEstimate.INPUT_TIMEOUT, LosEstimate.INVALID_INPUT):
            self.input_wait = m.reason
            return None
        if local is None or now-local.timestamp_sample*1000 > 100_000_000:
            if self.active or self.since is not None:
                self.invalidate('missing or stale current local estimate')
            return None
        if m.status in (LosEstimate.TARGET_LOST, LosEstimate.WAITING_ATTITUDE) or not m.los_valid:
            self.input_wait = m.reason
            return None
        if not 0 <= now-stamp_ns(m.header.stamp) <= 100_000_000:
            self.invalidate('stale LOS observation')
            return None
        if not m.rate_valid:
            self.input_wait = m.reason
            return None
        if (not m.velocity_valid or not 0 <= stamp_ns(m.header.stamp)-stamp_ns(m.velocity_stamp) <= 100_000_000):
            self.invalidate('missing observation-time velocity')
            return None
        values = (*m.los_ned, local.vx, local.vy, local.vz)
        values += (*m.los_rate_ned, *m.velocity_at_observation)
        if not all(math.isfinite(v) for v in values) or abs(math.hypot(*m.los_ned)-1) > 1e-6:
            self.invalidate('invalid LOS estimate fields')
            return None
        closing = sum(v*u for v, u in zip(m.velocity_at_observation, m.los_ned)) if m.velocity_valid else 0.
        geo = (tuple(m.los_ned), tuple(m.los_rate_ned), closing,
               (m.azimuth, m.elevation, m.azimuth_rate, m.elevation_rate, m.rate_valid))
        return GuidanceInput(stamp_ns(m.header.stamp), geo, local.heading,
                          (local.vx, local.vy, local.vz), (), None, m.run_id, m.epoch)

    def actual_attitude(self, now):
        msg = next((m for m in reversed(self.attitude_history)
                    if 0 <= now-m.timestamp_sample*1000 <= 100_000_000), None)
        if msg is None:
            raise ValueError('missing or stale actual attitude for initialization or fallback')
        return tuple(normalized_quaternion(msg.q))

    def attitude_tick(self, now, inputs, mode, local, status):
        """One PN calculation and attitude conversion, shared by preview and output."""
        sight = None
        reference = None
        heading = None
        result = None
        if inputs:
            sight = vector(inputs.stamp, inputs.geo[0])
            sight.header.frame_id = 'gazebo_world_ned' if self.uses_truth else 'local_ned'
            pn = self.limits['methods']['pn']
            try:
                raw, unsaturated, allocation = pn_acceleration(inputs.geo, inputs.own_velocity,
                    {k:v for k,v in pn.items() if k != 'truth'}, self.limits['accel_max'])
                reference = finite_vector(raw)
                if reference is None or math.hypot(*reference) > self.limits['accel_max']+1e-6:
                    raise ValueError('invalid PN acceleration reference')
            except (ValueError, OverflowError) as exc:
                self.invalidate('PN acceleration: '+str(exc))
                self.state = 'fault'
                return None, None, sight, self.fault
            north, east = inputs.geo[0][:2]
            if self.align_yaw_to_target:
                heading = self.nominal_heading if self.nominal_heading is not None else inputs.heading
                if math.hypot(north, east) > 1e-6:
                    heading = math.atan2(east, north)
            else:
                heading = self.fixed_heading if self.fixed_heading is not None else inputs.heading
            self.nominal_heading = heading
            self.preview_attitude = inputs.attitude
            self.acceleration_preview = vector(now, reference)
            self.constraint_diagnostic = dict(interface='attitude', method='pn',
                source='synchronous_gazebo_truth' if self.uses_truth else 'los_estimate',
                closing_speed_source='synchronous_truth' if self.uses_truth else 'v_own_dot_u',
                run_id=inputs.run_id, epoch=inputs.epoch, stamp_ns=inputs.stamp,
                source_stamp_ns=inputs.stamp, control_stamp_ns=now,
                range_m=inputs.distance, speed_m_s=math.hypot(*inputs.own_velocity),
                method_parameters=dict(pn), pn_law='priority_allocation',
                nominal=list(reference), unsaturated=list(unsaturated),
                guidance_reference=list(reference), nominal_yaw=heading,
                pn_allocation=allocation, allocation_limited=allocation['allocation_limited'],
                saturation_ratio=allocation['saturation_ratio'],
                acceleration_semantics='PN reference, not achieved acceleration',
                attitude_mode=self.attitude_mode, blend_weight=self.blend_weight,
                blend_weight_effective={'pn':0., 'center':1., 'blend':self.blend_weight}[self.attitude_mode],
                thrust_policy='max' if self.attitude_mode == 'center' else 'pn', executed=None)
        status.observation_age = (now-inputs.stamp)/1e9 if inputs else math.nan
        reason = None
        if status.offboard_active and not self.align_yaw_to_target and self.fixed_heading is None:
            reason = 'missing or stale local heading for yaw hold'
        elif (not inputs and self.input_wait is None) or not mode or now-mode.timestamp*1000 > 1_200_000_000:
            self.last_input_failure = dict(sim_ns=now,
                truth_age_ms=(now-self.truth_history[-1].stamp)/1e6 if self.truth_history else None,
                control_mode_age_ms=(now-mode.timestamp*1000)/1e6 if mode else None)
            reason = (self.fault if self.locked or (not self.uses_truth and not inputs and self.input_wait is None)
                      else 'missing or stale truth/control mode')
        elif self.last_publish_time is not None and now-self.last_publish_time > 100_000_000:
            reason = 'control publication gap exceeded 100 ms'
        if reason:
            established = self.active or self.since is not None or self.locked
            if self.active or self.since is not None:
                self.invalidate(reason)
            self.state = 'fault' if established else 'preview'
            return None, None, sight, reason
        if self.locked:
            self.state = 'fault'
            return None, None, sight, 'fault latched: manually leave Offboard before re-entry'
        if self.since is None:
            self.since = now
        status.ready = now-self.since > 1_000_000_000
        hb = OffboardControlMode()
        hb.timestamp = now//1000
        hb.attitude = True
        status.heartbeat_published = True
        self.state = 'preview'
        reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
        sp = None
        if (status.offboard_active and not self.uses_truth
                and self.input_wait is not None and self.last_setpoint is not None):
            from copy import deepcopy
            sp = deepcopy(self.last_setpoint)
            sp.timestamp = now//1000
            self.state = 'holding_last_command'
            return hb, sp, sight, 'target unavailable: repeating last published attitude and thrust'
        if status.offboard_active and self.input_wait is not None:
            self.last_attitude_command = self.pending_attitude = self.pending_acceleration_reference = None
            self.last_acceleration_time = None
            if (local is None or not 0 <= now-local.timestamp_sample*1000 <= 100_000_000
                    or not local.xy_valid or not local.z_valid
                    or not all(math.isfinite(v) for v in (local.x, local.y, local.z, local.heading))):
                self.invalidate('missing or stale local position for hold')
                self.state = 'fault'
                return None, None, sight, self.fault
            if self.hold is None:
                self.hold = ((local.x, local.y, local.z), local.heading)
            hb.attitude = False
            hb.position = True
            self.state, reason = 'holding', self.input_wait
            if self.last_publish_time != now:
                sp = TrajectorySetpoint()
                sp.timestamp = now//1000
                sp.position = list(self.hold[0])
                sp.velocity = sp.acceleration = sp.jerk = [math.nan]*3
                sp.yaw = self.fixed_heading if not self.align_yaw_to_target else self.hold[1]
                sp.yawspeed = math.nan
        elif inputs is not None and self.input_wait is None:
            try:
                previous = self.last_attitude_command
                if status.offboard_active and previous is None:
                    previous = self.actual_attitude(now)
                command = convert_acceleration(reference, heading, self.limits, previous,
                    lambda: self.actual_attitude(now))
                result = apply_attitude_guidance(command, self.optical_axis_frd, inputs.geo[0],
                    mode=self.attitude_mode, weight=self.blend_weight, limits=self.limits, previous=previous)
            except (ValueError, OverflowError) as exc:
                if status.offboard_active:
                    self.invalidate(str(exc))
                    self.state = 'fault'
                    return None, None, sight, str(exc)
                self.constraint_diagnostic['preview_error'] = str(exc)
            if result is not None:
                self.constraint_diagnostic.update(desired_tilt_rad=result.tilt, desired_thrust=result.thrust,
                    q_pn=list(result.pn_quaternion),
                    q_center=list(result.center_quaternion) if result.center_quaternion is not None else None,
                    optical_error_rad=result.optical_error_rad,
                    centering_correction_rad=result.centering_correction_rad,
                    limited=result.limited, degenerate=result.degenerate)
                if status.offboard_active:
                    self.hold = None
                    self.state, reason = 'tracking', 'attitude Offboard active (pn)'
                    if self.last_publish_time != now:
                        sp = VehicleAttitudeSetpoint()
                        sp.timestamp = now//1000
                        sp.q_d = list(result.quaternion)
                        sp.thrust_body = [0., 0., -result.thrust]
                        sp.yaw_sp_move_rate = 0.
                        self.pending_attitude = result
                        self.pending_acceleration_reference = reference
                else:
                    self.command_output = vector(now, reference)
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic.update(state=self.state, execution_reason=reason)
        return hb, sp, sight, reason

    def published(self, setpoint):
        """Acknowledge a successfully published position hold."""
        self.publish_status.setpoint_published = True
        self.last_publish_time = setpoint.timestamp*1000
        self.active = True
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['executed'] = dict(interface='holding',
                position=list(map(float, setpoint.position)), yaw=float(setpoint.yaw))

    def published_attitude(self, setpoint):
        """Commit only after ROS publish succeeds; this is not PX4 acceptance."""
        from copy import deepcopy
        self.last_setpoint = deepcopy(setpoint)
        if self.state == 'holding_last_command':
            self.publish_status.setpoint_published = True
            self.last_publish_time = setpoint.timestamp*1000
            return
        self.publish_status.setpoint_published = True
        self.last_publish_time = self.last_acceleration_time = setpoint.timestamp*1000
        self.active = True
        self.last_attitude_command = tuple(map(float, setpoint.q_d))
        # Reference used by this conversion, not acceleration achieved after thrust limiting.
        self.command_output = vector(setpoint.timestamp*1000, self.pending_acceleration_reference)
        if self.constraint_diagnostic is not None:
            result = self.pending_attitude
            self.constraint_diagnostic['executed'] = dict(interface='attitude_tracking',
                quaternion=list(self.last_attitude_command), thrust=-float(setpoint.thrust_body[2]),
                limited=result.limited, degenerate=result.degenerate)
            self.constraint_diagnostic['command_source'] = 'attitude_execution'
        self.pending_attitude = None
        self.pending_acceleration_reference = None

class GuidanceNode(Node):
    """ROS 2 节点定义，节点名为 guidance_node。

    输入：LOS 方法使用估计器结果；真值方法使用同步快照；均检查 PX4 控制模式。
    输出：/fmu/in 下的心跳与轨迹，以及 /sim/guidance 下的监视数据。
    使用 /clock 驱动的仿真时间，以 0.02 s 周期（仿真 50 Hz）计算。
    """
    def __init__(self, tracked_target="target_point", **pn):
        super().__init__('guidance_node',
                         parameter_overrides=[
                             rclpy.parameter.Parameter('use_sim_time', value=True)
                             ]
        )
        self.guidance = Guidance(tracked_target=tracked_target, **pn)
        self.attitude_publisher = self.create_publisher(VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint_v1', 10)
        self.get_logger().info(f'guidance target={tracked_target} method=pn')
        # 发布器顺序必须与 Guidance.tick() 返回元组一致。
        self.outputs = [self.create_publisher(kind, topic, 10) for kind, topic in (
            (GuidanceStatus, '/sim/guidance/status'),
            (OffboardControlMode, '/fmu/in/offboard_control_mode'),
            (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
            (Vector3Stamped, '/sim/guidance/los_ned'))]
        self.preview_attitudes = deque(maxlen=100)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 self.on_attitude, qos_profile_sensor_data)
        self.command_publisher = self.create_publisher(Vector3Stamped, '/sim/guidance/acceleration_command_ned', 10)
        self.command_body_publisher = self.create_publisher(Vector3Stamped, '/sim/guidance/acceleration_command_frd', 10)
        self.acceleration_body_output = self.create_publisher(
            Vector3Stamped, '/sim/guidance/acceleration_setpoint_frd', 10)
        self.acceleration_output = self.create_publisher(Vector3Stamped, '/sim/guidance/acceleration_setpoint', 10)
        self.constraint_output = self.create_publisher(String, '/sim/guidance/constraints', 10)
        self.rate_output = self.create_publisher(LosRateNed, '/sim/guidance/los_rate_ned', 10)
        if self.guidance.uses_truth:
            self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.guidance.truth, 10)
        else:
            self.create_subscription(LosEstimate, '/sim/guidance/los_estimate', self.guidance.estimate, 10)
        for kind, topic, callback in (
            (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.guidance.position),
            (VehicleControlMode, '/fmu/out/vehicle_control_mode', self.guidance.control_mode),
            (VehicleStatus, '/fmu/out/vehicle_status_v4', self.guidance.vehicle_status)):
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        self.last_reason = None
        self.create_timer(GUIDANCE_PERIOD_S, self.cycle)

    def on_attitude(self, msg):
        self.preview_attitudes.append(msg)
        self.guidance.attitude(msg)

    def cycle(self):
        """每个定时周期读取仿真时间、计算消息并发布；相同状态原因只记录一次。"""
        now = self.get_clock().now().nanoseconds
        messages = list(self.guidance.tick(now))
        # Heartbeat, selected control interface, then status and monitor data.
        messages[0].heartbeat_published = False
        messages[0].setpoint_published = False
        for index in (1, 2, 0, 3):
            msg = messages[index]
            if msg is None:
                continue
            output = (self.attitude_publisher if index == 2 and isinstance(msg, VehicleAttitudeSetpoint)
                      else self.outputs[index])
            try:
                output.publish(msg)
            except Exception:
                if index in (1, 2):
                    self.guidance.pending_attitude = None
                    self.guidance.pending_acceleration_reference = None
                raise
            if index == 1:
                messages[0].heartbeat_published = True
            elif index == 2:
                messages[0].setpoint_published = True
                if isinstance(msg, VehicleAttitudeSetpoint):
                    self.guidance.published_attitude(msg)
                else:
                    self.guidance.published(msg)
        command = self.guidance.command_output
        if command is not None:
            self.command_publisher.publish(command)
            attitude = next((a for a in reversed(self.preview_attitudes)
                             if 0 <= now-a.timestamp_sample*1000 <= 100_000_000), None)
            q = (self.guidance.preview_attitude if self.guidance.uses_truth
                 else tuple(attitude.q) if attitude is not None else ())
            if q:
                try:
                    body = rotate((q[0], -q[1], -q[2], -q[3]),
                        (command.vector.x, command.vector.y, command.vector.z))
                    msg = vector(now, body)
                    msg.header.frame_id = 'base_link_frd'
                    self.command_body_publisher.publish(msg)
                except ValueError:
                    pass
        # 输入有效时，手动阶段也发布 PN 加速度参考预览供 PlotJuggler 绘图。
        # 预览不是发给 PX4 的控制消息；实际控制仅在 armed Offboard 时发布。
        if self.guidance.constraint_diagnostic is not None:
            msg = String()
            try:
                msg.data = json.dumps(self.guidance.constraint_diagnostic, allow_nan=False)
                self.constraint_output.publish(msg)
            except (ValueError, TypeError, OverflowError) as exc:
                self.get_logger().warning(f'skipping constraint diagnostic: {exc}')
        if self.guidance.diagnostic is not None:
            self.rate_output.publish(self.guidance.diagnostic)
        if self.guidance.acceleration_preview is not None:
            preview = self.guidance.acceleration_preview
            self.acceleration_output.publish(preview)
            q = self.guidance.preview_attitude
            if (not self.guidance.uses_truth):
                # A clock rewind must not make future/stale attitudes eligible.
                attitude = next((a for a in reversed(self.preview_attitudes)
                                 if 0 <= now-a.timestamp_sample*1000 <= 100_000_000), None)
                q = tuple(attitude.q) if attitude is not None else ()
            if q:
                try:
                    body = rotate((q[0], -q[1], -q[2], -q[3]),
                                  (preview.vector.x, preview.vector.y, preview.vector.z))
                    sample = vector(now, body)
                    sample.header.frame_id = 'base_link_frd'
                    self.acceleration_body_output.publish(sample)
                except ValueError:
                    pass
        if messages[0].reason != self.last_reason:
            detail = (f' {json.dumps(self.guidance.last_input_failure)}'
                if messages[0].reason == 'missing or stale truth/control mode'
                   and hasattr(self.guidance, 'last_input_failure') else '')
            self.get_logger().info(messages[0].reason+detail)
            self.last_reason = messages[0].reason


def main():
    """程序入口：读取唯一 YAML 配置，创建节点并运行，退出时释放 ROS 资源。

    sitl.launch.py 在 enable_guidance:=true 时启动本脚本，
    仅使用 PN；姿态模式由 YAML 选择，不支持运行时切换。
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-config', required=True)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--guidance-config', required=True)
    args = parser.parse_args()
    limits = load_limits(args.guidance_config)
    config = load_target_config(args.target_config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    camera = CameraModel(load_camera_config(args.camera_config), view='seeker')
    node = GuidanceNode(camera=camera, limits=limits,
                        tracked_target=config['tracked_target'])
    node.get_logger().info('resolved tracking config: ' + json.dumps(limits, sort_keys=True))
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
