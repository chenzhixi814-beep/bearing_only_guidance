#!/usr/bin/env python3
"""Five acceleration guidance methods with manual Offboard entry."""
from collections import deque
from dataclasses import dataclass
import argparse
import math
import json
import time
import signal
import struct
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import String, Bool
from bearing_only_guidance_msgs.msg import GuidanceStatus, TruthSnapshot, LosRateNed, LosEstimate
from px4_msgs.msg import VehicleLocalPosition, VehicleControlMode, VehicleStatus
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleAttitude, SensorCombined, VehicleAttitudeSetpoint
from target_config import load_target_config
from pn_math import geometry, acceleration as pn_acceleration
from camera_up import CameraModel, load_camera_config, default_camera
from static_constraints import GUIDANCE_PERIOD_S, Selection, StaticSelector, load_limits, nominal, acceleration_attitude, attitude_quaternion
from guidance_math import yaw, rotate
from attitude_conversion import convert_acceleration, normalized_quaternion
from acceleration_tracking import AccelerationTracking, envelope_reasons, limit_command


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
    target_velocity: tuple
    attitude: tuple
    distance: float
    run_id: str
    epoch: int


class Guidance:
    """制导计算与接管条件检查；tick() 计算消息，实际发布由 ROS 节点完成。"""
    def __init__(self, speed=None, method="pn", tracked_target="target_point",
                 camera=None, limits=None):
        if method in ('pursuit_los', 'pursuit_truth'):
            raise ValueError('pursuit_los/pursuit_truth removed; use pursuit and methods.pursuit.truth')
        if method == 'velocity_los':
            raise ValueError('velocity_los 已移除，pursuit 使用加速度接口及对应 PX4 标定路径。')
        if method not in ('pursuit', 'pn', 'parallel_truth'):
            raise ValueError('unknown guidance method')
        if tracked_target not in ('target_point', 'target_drone'):
            raise ValueError('tracked_target must be target_point or target_drone')
        self.camera = camera or default_camera()
        self.limits = limits or load_limits()
        self.command_mode = self.limits.get('command_mode', 'acceleration')
        self.attitude_history = deque(maxlen=100)
        self.last_attitude_command = None
        self.pending_attitude = None
        self.pending_acceleration_reference = None
        values = self.limits['methods'][method]
        self.uses_truth = values['truth'] if method in ('pn', 'pursuit') else method.endswith('_truth')
        self.pn_law = 'priority_allocation' if method == 'pn' else None
        speed = values.get('speed', values.get('closing_speed', 1.)) if speed is None else speed
        self.enable_fov_constraints = self.limits['enable_fov_constraints']
        self.align_yaw_to_target = self.limits.get('align_yaw_to_target', True)
        self.selector = StaticSelector(self.camera, self.limits,
                                       'static_filter' if self.enable_fov_constraints else 'off',
                                       position_input=self.uses_truth)
        self.constraint_diagnostic = None
        self.tracked_target = tracked_target
        self.method = method
        self.truth_history = deque(maxlen=100)
        self.truth_segment = self.truth_time = None
        self.nominal_heading = None
        self.diagnostic = self.acceleration_preview = None
        self.preview_attitude = None
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('guidance speed must be finite and positive')
        self.speed = speed
        self.velocity_gain = self.limits['methods'].get(method, {}).get('velocity_gain', 1.)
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
        self.seen_visible = False
        self.last_acceleration_time = self.last_publish_time = None
        self.state = 'preview'
        self.estimates = deque(maxlen=100)
        self.estimate_segment = None
        self.input_wait = None
        self.local_reset = None
        self.tracking = AccelerationTracking(self.limits['acceleration_tracking'])
        self.tracking_enabled = self.tracking.config['enabled']
        self.feedback_output = self.command_output = None
        self.previous_engaged = False
        self.nav_state_user_intention = None
        self.truth_gap_since = None

    def invalidate(self, reason):
        """清空输入与准备状态；Offboard 中故障需人工切出后才允许重新接管。"""
        self.locked |= self.active or bool(self.uses_truth and self.mode
            and self.mode.flag_control_offboard_enabled and self.mode.flag_armed)
        self.truth_history.clear()
        self.estimates.clear()
        self.tracking.reset(reason)
        self.clear_execution()
        self.seen_visible = False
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
        # r、v 均采用“目标减无人机”，直接读取同一快照的世界 NED 数据。
        # 不经过 C 系测角，也不通过角度差分估计 LOS 角速率。
        r = tuple(getattr(target.pose.position, a)-getattr(msg.custom_drone.pose.position, a) for a in 'xyz')
        v = tuple(getattr(target.twist.linear, a)-getattr(msg.custom_drone.twist.linear, a) for a in 'xyz')
        try:
            geo = geometry(r, v)
        except ValueError as exc:
            # R≤1 μm 不更新几何；旧样本的时间戳不变，加速度方法按 100 ms 判过期。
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
            tuple(getattr(target.twist.linear, a) for a in 'xyz'),
            (q.w, q.x, q.y, q.z), math.hypot(*r), msg.run_id, msg.epoch))

    def clear_execution(self):
        """Only published accelerations may constrain the next acceleration."""
        self.selector.reset()
        self.last_attitude_command = None
        self.pending_attitude = None
        self.pending_acceleration_reference = None
        self.last_acceleration_time = self.last_publish_time = None
        self.hold = None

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
        if self.tracking_enabled:
            try:
                self.tracking.attitude(msg)
            except ValueError as exc:
                self.invalidate(str(exc))
                self.tracking.error = str(exc)
                self.tracking.attitude_reset = msg.quat_reset_counter

    def sensor(self, msg):
        if self.tracking_enabled:
            try:
                self.tracking.sensor(msg)
                self.tracking.error = None
            except ValueError as exc:
                self.invalidate(str(exc))
                self.tracking.error = str(exc)
                self.tracking.calibration = msg.accel_calibration_count

    def control_mode(self, msg):
        """缓存 PX4 模式和 armed 状态，作为是否允许发送轨迹指令的依据。"""
        if self.mode and msg.timestamp < self.mode.timestamp:
            self.invalidate('control mode time moved backward')
        self.mode = msg
        self.mode_history.append(msg)

    def vehicle_status(self, msg):
        self.nav_state_user_intention = msg.nav_state_user_intention

    def tick(self, now):
        """计算一次制导，now 为当前仿真时间（ns）。

        返回 (状态, Offboard 心跳, PX4 轨迹指令, NED 视线)。
        除状态外，其余可以为 None，表示本周期不发布对应消息。
        手动阶段发布心跳和预览；armed + Offboard 中选择加速度或固定位置保持。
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
            self.tracking.clear_control('left armed Offboard')
            self.since = None
        elif not engaged:
            self.tracking.clear_control('open-loop preview')
        self.previous_engaged = engaged
        if (mode and not mode.flag_control_offboard_enabled
                and self.nav_state_user_intention != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
            self.locked = False
        if mode and not (mode.flag_control_offboard_enabled and mode.flag_armed):
            self.active = False
            self.heading = None
            self.fixed_heading = None
            self.clear_execution()
            self.seen_visible = False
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
        # DDS 可能比 /clock 先到：只选采样时间≤now 的最新几何；加速度方法年龄≤100 ms。
        truth = next((state for state in reversed(self.truth_history)
                      if 0 <= now-state.stamp <= 100_000_000), None)
        self.diagnostic = self.acceleration_preview = None
        self.preview_attitude = None
        self.constraint_diagnostic = None
        self.feedback_output = self.command_output = None
        feedback_reason = self.tracking.update(now) if self.tracking_enabled else None
        if self.tracking_enabled and feedback_reason is None:
            self.feedback_output = vector(self.tracking.feedback_stamp, self.tracking.feedback)
        self.feedback_reason = feedback_reason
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
        heartbeat, setpoint, sight, reason = self.acceleration_tick(now, truth, mode, local, status)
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
            tracking_diagnostic = (self.tracking.diagnostic or {}) if self.tracking_enabled else {}
            tracking_diagnostic.update(enabled=self.tracking_enabled,
                feedback_reason=self.feedback_reason,
                feedback_stamp_ns=self.tracking.feedback_stamp,
                feedback_age_s=None if self.tracking.feedback_stamp is None else (now-self.tracking.feedback_stamp)/1e9)
            self.constraint_diagnostic['acceleration_tracking'] = tracking_diagnostic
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
        if m.status in (LosEstimate.RESET, LosEstimate.INPUT_TIMEOUT, LosEstimate.INVALID_INPUT):
            self.invalidate('LOS estimator: '+m.reason)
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
        if self.method == 'pn' and not m.rate_valid:
            self.input_wait = m.reason
            return None
        if self.method == 'pn' and (not m.velocity_valid or not 0 <= stamp_ns(m.header.stamp)-stamp_ns(m.velocity_stamp) <= 100_000_000):
            self.invalidate('missing observation-time velocity')
            return None
        values = (*m.los_ned, local.vx, local.vy, local.vz)
        if self.method == 'pn':
            values += (*m.los_rate_ned, *m.velocity_at_observation)
        if not all(math.isfinite(v) for v in values) or abs(math.hypot(*m.los_ned)-1) > 1e-6:
            self.invalidate('invalid LOS estimate fields')
            return None
        closing = sum(v*u for v, u in zip(m.velocity_at_observation, m.los_ned)) if m.velocity_valid else 0.
        geo = (tuple(m.los_ned), tuple(m.los_rate_ned), closing,
               (m.azimuth, m.elevation, m.azimuth_rate, m.elevation_rate, m.rate_valid))
        return GuidanceInput(stamp_ns(m.header.stamp), geo, local.heading,
                          (local.vx, local.vy, local.vz), (0., 0., 0.), (), None, m.run_id, m.epoch)

    def project_input(self, relative, attitude, distance=None):
        project = self.camera.project if (not self.uses_truth) else self.camera.project_position
        if not (not self.uses_truth):
            if distance is None or not math.isfinite(distance) or distance <= 0:
                raise ValueError('truth projection requires a metric distance')
            relative = tuple(v*distance for v in relative)
        return project(relative, attitude)

    def actual_attitude(self, now):
        msg = next((m for m in reversed(self.attitude_history)
                    if 0 <= now-m.timestamp_sample*1000 <= 100_000_000), None)
        if msg is None:
            raise ValueError('missing or stale actual attitude for initialization or fallback')
        return tuple(normalized_quaternion(msg.q))

    def mapped_attitude(self, acceleration, heading):
        if self.command_mode == 'acceleration':
            return acceleration_attitude(acceleration, heading, self.limits)
        result = convert_acceleration(acceleration, heading, self.limits,
            self.last_attitude_command, lambda: self.actual_attitude(self.last_now))
        return result.matrix, result.tilt, result.thrust

    def nominal_projection(self, raw, heading, sight, distance=None):
        """Unsaturated nominal attitude remains diagnostic even without a candidate."""
        try:
            matrix, _, _ = self.mapped_attitude(raw, heading)
            return self.project_input(sight, attitude_quaternion(matrix), distance)
        except ValueError:
            return None

    def acceleration_tick(self, now, inputs, mode, local, status):
        """Shared execution for adapted inputs or estimated LOS inputs."""
        sight = selection = None
        actual = None
        tracking_proposal = None
        tracking_before_hold = None
        dt = GUIDANCE_PERIOD_S if self.last_acceleration_time is None else (now-self.last_acceleration_time)/1e9
        if inputs:
            sight = vector(inputs.stamp, inputs.geo[0])
            sight.header.frame_id = 'local_ned' if (not self.uses_truth) else 'gazebo_world_ned'
            pn_diagnostic = None
            if self.method == 'pn':
                # 原始需求和名义指令由同一次计算给出；失败按输入故障处理。
                pn = self.limits['methods'][self.method]
                try:
                    raw, unsaturated, pn_diagnostic = pn_acceleration(
                        inputs.geo, inputs.own_velocity, {k:v for k,v in pn.items() if k != 'truth'},
                        self.limits['accel_max'])
                except ValueError as exc:
                    self.invalidate('PN acceleration: '+str(exc))
                    return None, None, None, self.fault
            else:
                raw = nominal(self.method, inputs.geo, inputs.own_velocity, inputs.target_velocity,
                              self.speed, self.velocity_gain, self.limits['accel_max'])
                unsaturated = nominal(self.method, inputs.geo, inputs.own_velocity, inputs.target_velocity,
                                      self.speed, self.velocity_gain, math.inf)
            magnitude = math.hypot(*unsaturated)
            north, east = inputs.geo[0][:2]
            if self.align_yaw_to_target:
                heading = self.nominal_heading if self.nominal_heading is not None else inputs.heading
                if math.hypot(north, east) > 1e-6:
                    heading = math.atan2(east, north)
            else:
                heading = self.fixed_heading if self.fixed_heading is not None else (
                    local.heading if local is not None and math.isfinite(local.heading) else inputs.heading)
            self.nominal_heading = heading
            nominal_mapping_valid = True
            nominal_mapping_reason = None
            try:
                self.mapped_attitude(raw, heading)
            except (ValueError, FloatingPointError, OverflowError, TypeError) as exc:
                nominal_mapping_valid = False
                nominal_mapping_reason = str(exc)
            actual = ({'visible': self.input_wait is None} if (not self.uses_truth) else self.project_input(inputs.geo[0], inputs.attitude, inputs.distance))
            deadline = time.perf_counter()+self.limits['solver_budget_ratio']*GUIDANCE_PERIOD_S
            include_fov = self.enable_fov_constraints
            constraint_sight = (tuple(v*inputs.distance for v in inputs.geo[0])
                     if self.selector.position_input else inputs.geo[0])

            def selector_inputs_valid():
                sight_values = finite_vector(constraint_sight)
                sight_norm = math.hypot(*sight_values) if sight_values is not None else math.nan
                if sight_values is None:
                    return False
                if self.selector.position_input:
                    if sight_norm < 1e-12:
                        return False
                elif abs(sight_norm-1.) > 1e-6:
                    return False
                return (finite_vector((*raw, heading), 4) is not None
                        and finite_vector(inputs.own_velocity) is not None
                        and math.isfinite(dt) and dt > 0)

            fov_retry_used = False
            execution_seed_feasible = None
            execution_seed_checks = None
            execution_seed_reason = None
            if include_fov:
                selection = self.selector.select((*raw, heading), constraint_sight,
                    inputs.own_velocity, deadline=deadline)
                first_nominal_checks = selection.nominal_checks
                first_nominal_feasible = selection.nominal_feasible
                if (selection.command is None and not nominal_mapping_valid
                        and self.input_wait is None
                        and actual is not None and actual.get('visible', False)
                        and selector_inputs_valid()):
                    try:
                        seed = limit_command(raw, heading, self.limits,
                                             self.limits['accel_max'])
                    except (ValueError, OverflowError) as exc:
                        execution_seed_feasible = False
                        execution_seed_reason = 'seed recovery failed: '+str(exc)
                    else:
                        try:
                            retry = self.selector.select((*seed, heading), constraint_sight,
                                inputs.own_velocity, deadline=deadline)
                        except (ValueError, OverflowError) as exc:
                            execution_seed_feasible = False
                            execution_seed_reason = 'seed retry failed: '+str(exc)
                        else:
                            fov_retry_used = True
                            selection = retry
                            execution_seed_checks = retry.nominal_checks
                            execution_seed_feasible = retry.nominal_feasible
                            execution_seed_reason = retry.reason
            else:
                selection = Selection((*raw, heading), 'constraints bypassed', None, False, 0., {})
                first_nominal_checks = None
                first_nominal_feasible = None
            guidance_reference = selection.command
            nominal_checks = first_nominal_checks
            nominal_feasible = first_nominal_feasible
            fov_candidate = selection.candidate
            solver_converged = selection.solver_converged
            if (self.tracking_enabled and status.offboard_active and not self.locked
                    and self.input_wait is None and selection.command is not None
                    and self.feedback_reason is None):
                try:
                    reference = selection.command[:3]
                    self.tracking.reference(now, reference)
                    command = self.tracking.propose(now, reference, selection.command[3],
                        self.limits, bool(status.offboard_active))
                except (ValueError, OverflowError, struct.error) as exc:
                    selection = Selection(None, 'tracking proposal failed: '+str(exc),
                        False, False, selection.elapsed_ms, {})
                else:
                    final = (*command, selection.command[3])
                    tracking_proposal = dict(command=list(final),
                        guidance_reference=list(selection.command), dt_s=dt)
                    from copy import deepcopy
                    tracking_before_hold = deepcopy(self.tracking.diagnostic)
                    if include_fov:
                        ok, checks = self.selector.verify(final, constraint_sight)
                        selection = Selection(final if ok else None,
                            'tracking final verified' if ok else 'tracking final FOV validation failed',
                            ok, True, selection.elapsed_ms, checks)
                    else:
                        selection = Selection(final, 'tracking command limited', None, True,
                            selection.elapsed_ms, {})
            execution = None
            if selection.command is not None and self.command_mode == 'acceleration':
                candidate = tuple(map(float, selection.command))
                input_reasons = envelope_reasons(candidate[:3], candidate[3],
                                                 self.limits, self.limits['accel_max'])
                execution = dict(checked=True, input_feasible=not input_reasons,
                                 output_feasible=None, projected=False,
                                 float32_adjusted=False, scale=1.0,
                                 limit_reasons=list(input_reasons), fallback='none')
                try:
                    final = limit_command(candidate[:3], candidate[3], self.limits,
                                          self.limits['accel_max'])
                except (ValueError, OverflowError, struct.error) as exc:
                    selection.command = None
                    selection.reason = 'final execution envelope recovery failed: '+str(exc)
                    selection.feasible = False
                    execution.update(output_feasible=False, fallback='hold')
                else:
                    final = tuple(map(float, final))
                    try:
                        wire = struct.unpack('4f', struct.pack('4f', *final, candidate[3]))
                    except (OverflowError, struct.error):
                        wire = None
                    output_reasons = (['invalid'] if wire is None else
                                      envelope_reasons(wire[:3], wire[3], self.limits,
                                                       self.limits['accel_max']))
                    fov_ok, fov_checks = True, selection.checks
                    if include_fov and wire is not None:
                        fov_ok, fov_checks = self.selector.verify(
                            wire, constraint_sight, check_accel_budget=False)
                    output_feasible = wire is not None and not output_reasons and fov_ok
                    input_norm = math.hypot(*candidate[:3])
                    output_norm = math.hypot(*final)
                    scale = 1.0 if input_norm == 0 else output_norm/input_norm
                    try:
                        input_wire = struct.unpack('4f', struct.pack('4f', *candidate))
                    except (OverflowError, struct.error):
                        input_wire = None
                    float32_only = (input_wire is not None and not input_reasons
                                    and all(abs(a-b) <= 1e-6
                                            for a, b in zip(final, input_wire[:3])))
                    projected = bool(input_reasons) or not float32_only
                    float32_adjusted = (not projected and wire is not None and any(
                        a != b for a, b in zip(wire[:3], candidate[:3])))
                    reasons = list(input_reasons or output_reasons)
                    if float32_adjusted:
                        reasons.append('float32')
                    execution.update(output_feasible=output_feasible,
                                     projected=projected,
                                     float32_adjusted=float32_adjusted,
                                     scale=scale, limit_reasons=reasons,
                                     fallback=('radial' if projected and output_feasible
                                               else 'none' if output_feasible else 'hold'))
                    if output_feasible:
                        selection.command = wire
                        if include_fov:
                            selection.feasible = True
                            selection.checks = fov_checks
                        else:
                            selection.reason = 'constraints bypassed'
                        if projected:
                            selection.reason = ((selection.reason or 'execution')
                                                + '; execution envelope recovery')
                    else:
                        selection.command = None
                        selection.feasible = False
                        selection.reason = ('final execution projection failed FOV'
                                            if include_fov and not fov_ok else
                                            'final execution wire validation failed')
            if include_fov and time.perf_counter() >= deadline:
                selection = Selection(None, 'solver deadline', False, False,
                    selection.elapsed_ms, selection.checks)
            selection.nominal_feasible = nominal_feasible
            selection.candidate = fov_candidate
            self.preview_attitude = inputs.attitude
            self.acceleration_preview = vector(now, raw)
            desired = candidate_projection = None
            desired_tilt = desired_thrust = None
            if selection.command is not None:
                try:
                    matrix, desired_tilt, desired_thrust = self.mapped_attitude(selection.command[:3], selection.command[3])
                    desired = self.project_input(inputs.geo[0], attitude_quaternion(matrix), inputs.distance)
                except ValueError:
                    pass
                self.acceleration_preview = vector(now, guidance_reference[:3])
            if selection.candidate is not None:
                matrix, _, _ = self.mapped_attitude(selection.candidate[:3], selection.candidate[3])
                candidate_projection = self.project_input(inputs.geo[0], attitude_quaternion(matrix), inputs.distance)
            self.constraint_diagnostic = dict(
                command_mode=self.command_mode,
                tracking_proposal=tracking_proposal, tracking_before_hold=tracking_before_hold,
                source='los_estimate' if (not self.uses_truth) else 'synchronous_gazebo_truth',
                closing_speed_source='v_own_dot_u' if (not self.uses_truth) else 'synchronous_truth', run_id=inputs.run_id, epoch=inputs.epoch,
                method=self.method, method_parameters=dict(self.limits['methods'][self.method]),
                pn_law=self.pn_law,
                common_parameters={k: v for k, v in self.limits.items() if k not in ('methods', 'default_method')}, mode=self.selector.mode, stamp_ns=inputs.stamp,
                fov_applied=include_fov, solver_converged=solver_converged,
                nominal_fov_residuals=nominal_checks,
                nominal_mapping_valid=nominal_mapping_valid,
                nominal_mapping_reason=nominal_mapping_reason,
                fov_retry_used=fov_retry_used,
                execution_seed_feasible=execution_seed_feasible,
                execution_seed_checks=execution_seed_checks,
                execution_seed_reason=execution_seed_reason,
                acceleration_deviation=(math.dist(raw, selection.command[:3]) if selection.command else None),
                final_validation=selection.feasible, actual_visible=actual['visible'],
                enable_fov_constraints=self.enable_fov_constraints, constraints_checked=self.enable_fov_constraints,
                execution_constraints_checked=bool(execution is not None and execution['checked']),
                execution_validation=(execution['output_feasible']
                                      if execution is not None and execution['checked'] else None),
                execution=execution,
                source_stamp_ns=inputs.stamp, control_stamp_ns=now, command_dt_s=dt,
                range_m=inputs.distance, speed_m_s=math.hypot(*inputs.own_velocity),
                unsaturated=list(unsaturated),
                saturation_ratio=pn_diagnostic.get('saturation_ratio') if pn_diagnostic is not None else (1. if magnitude == 0 else min(1., self.limits['accel_max']/magnitude)),
                pn_allocation=pn_diagnostic,
                allocation_limited=pn_diagnostic['allocation_limited'] if pn_diagnostic is not None else magnitude > self.limits['accel_max'],
                nominal=list(raw), guidance_reference=guidance_reference,
                nominal_yaw=heading, selected=selection.command,
                preview_source='nominal' if selection.command is None else 'selected',
                candidate=selection.candidate, executed=None, reason=selection.reason,
                feasible=selection.feasible, nominal_feasible=selection.nominal_feasible,
                selected_feasible=selection.feasible if self.selector.mode=='static_filter' else selection.nominal_feasible,
                corrected=selection.corrected, elapsed_ms=selection.elapsed_ms, residuals=selection.checks,
                desired_tilt_rad=desired_tilt, desired_thrust=desired_thrust,
                nominal_at_accel_limit=math.hypot(*raw)>=(pn_diagnostic.get('accel_max', self.limits['accel_max']) if pn_diagnostic is not None else self.limits['accel_max'])-1e-6,
                attitude_model=('full-sphere specific force; no attitude transition model' if self.command_mode == 'attitude'
                                else 'unsaturated PX4 mapping; requires matching parameters; no attitude transition model'),
                actual=actual, desired=desired, candidate_projection=candidate_projection,
                nominal_desired=self.nominal_projection(raw, heading, inputs.geo[0], inputs.distance),
                actual_loss=not actual['visible'],
                solver_failure=self.selector.mode!='off' and not selection.feasible)
        status.observation_age = (now-inputs.stamp)/1e9 if inputs else math.nan
        reason = self.feedback_reason
        if status.offboard_active and not self.align_yaw_to_target and self.fixed_heading is None:
            reason = 'missing or stale local heading for yaw hold'
        elif (not inputs and self.input_wait is None) or not mode or now-mode.timestamp*1000 > 1_200_000_000:
            self.last_input_failure = dict(
                sim_ns=now,
                truth_age_ms=(now-self.truth_history[-1].stamp)/1e6 if self.truth_history else None,
                control_mode_age_ms=(now-mode.timestamp*1000)/1e6 if mode else None,
                feedback_age_ms=(now-self.tracking.feedback_stamp)/1e6
                    if self.tracking.feedback_stamp is not None else None)
            reason = (self.fault if self.locked or
                ((not self.uses_truth) and not inputs and self.input_wait is None)
                else 'missing or stale truth/control mode')
        elif self.last_publish_time is not None and now-self.last_publish_time > 100_000_000:
            reason = 'trajectory publication gap exceeded 100 ms'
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
        hb.acceleration = self.command_mode == 'acceleration'
        hb.attitude = self.command_mode == 'attitude'
        status.heartbeat_published = True
        self.state = 'preview'
        reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
        sp = None
        # PX4 already reports armed+Offboard: never restart a readiness/visibility timer.
        if status.offboard_active:
            holding_reason = None
            if self.input_wait is not None:
                holding_reason = self.input_wait
            elif not self.uses_truth and not actual['visible']:
                holding_reason = 'actual target lost' if self.seen_visible else 'waiting for first visibility'
            elif selection is None or selection.command is None:
                holding_reason = 'static filter has no candidate: '+(selection.reason if selection else 'waiting for input')
            if actual and actual['visible']:
                self.seen_visible = True
            if holding_reason:
                self.selector.reset()
                self.last_attitude_command = None
                self.pending_attitude = None
                self.pending_acceleration_reference = None
                self.last_acceleration_time = None
                if (local is None or now-local.timestamp_sample*1000 > 100_000_000
                        or not local.xy_valid or not local.z_valid
                        or not all(math.isfinite(v) for v in (local.x, local.y, local.z, local.heading))):
                    reason = 'missing or stale local position for hold'
                    self.invalidate(reason)
                    self.state = 'fault'
                    return None, None, sight, reason
                if self.hold is None:
                    self.hold = ((local.x, local.y, local.z), local.heading)
                hb.acceleration = False
                hb.attitude = False
                hb.position = True
                self.tracking.clear_control('holding: '+holding_reason)
                self.state, reason = 'holding', holding_reason
                if self.constraint_diagnostic is not None:
                    self.constraint_diagnostic['execution_constraints_checked'] = False
                    self.constraint_diagnostic['execution_validation'] = None
                    if isinstance(self.constraint_diagnostic.get('execution'), dict):
                        self.constraint_diagnostic['execution']['checked'] = False
            else:
                self.hold = None
                self.state, reason = 'tracking', self.command_mode+' Offboard active ('+self.method+')'
            # A repeated physical timestamp must not advance the publication history.
            if self.last_publish_time != now:
                if self.state == 'tracking' and self.command_mode == 'attitude':
                    try:
                        reference = finite_vector(selection.command[:3])
                        if reference is None or math.hypot(*reference) > self.limits['accel_max']+1e-6 or not math.isfinite(selection.command[3]):
                            raise ValueError('invalid attitude guidance reference')
                        previous = self.last_attitude_command
                        if previous is None:
                            previous = self.actual_attitude(now)
                        result = convert_acceleration(reference, selection.command[3], self.limits,
                            previous, lambda: self.actual_attitude(now))
                    except (ValueError, OverflowError) as exc:
                        self.invalidate(str(exc))
                        self.state = 'fault'
                        return None, None, sight, str(exc)
                    sp = VehicleAttitudeSetpoint()
                    sp.timestamp = now//1000
                    sp.q_d = list(result.quaternion)
                    sp.thrust_body = [0., 0., -result.thrust]
                    sp.yaw_sp_move_rate = 0.
                    self.pending_attitude = result
                    self.pending_acceleration_reference = reference
                else:
                    sp = TrajectorySetpoint()
                    sp.timestamp = now//1000
                    sp.position = sp.velocity = sp.acceleration = sp.jerk = [math.nan]*3
                    if self.state == 'holding':
                        sp.position = list(self.hold[0])
                        sp.yaw = self.fixed_heading if not self.align_yaw_to_target else self.hold[1]
                    else:
                        sp.acceleration = list(selection.command[:3])
                        sp.yaw = self.heading = selection.command[3]
                    sp.yawspeed = math.nan
        elif selection is not None and selection.command is not None:
            self.command_output = vector(now, selection.command[:3])
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['acceleration_tracking'] = self.tracking.diagnostic if self.tracking_enabled else {'enabled': False}
            self.constraint_diagnostic.update(state=self.state, execution_reason=reason, executed=None)
        return hb, sp, sight, reason

    def published(self, setpoint):
        """Acknowledge successful trajectory publication, never a preview."""
        self.publish_status.setpoint_published = True
        now = setpoint.timestamp * 1000
        self.last_publish_time = now
        self.active = True
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['executed'] = dict(interface=self.state,
                # ROS float32 arrays expose numpy.float32 elements; JSON needs native floats.
                position=list(map(float, setpoint.position)) if self.state == 'holding' else None,
                acceleration=list(map(float, setpoint.acceleration)) if self.state == 'tracking' else None,
                yaw=float(setpoint.yaw))
        if self.state == 'tracking':
            if self.tracking_enabled:
                self.tracking.commit(setpoint.acceleration)
            self.command_output = vector(now, setpoint.acceleration)
            if self.constraint_diagnostic is not None:
                self.constraint_diagnostic['command_source'] = (
                    'closed_loop_execution' if self.tracking_enabled else 'open_loop_execution')
            self.selector.record_execution((*map(float, setpoint.acceleration), float(setpoint.yaw)))
            self.last_acceleration_time = now

    def published_attitude(self, setpoint):
        """Commit only after ROS publish succeeds; this is not PX4 acceptance."""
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

    def mapping_wait_published(self, setpoint):
        """Acknowledge neutral handover telemetry without committing PI."""
        self.publish_status.setpoint_published = True
        now = setpoint.timestamp * 1000
        self.last_publish_time = now
        self.last_acceleration_time = now
        self.tracking.pending = None
        previous = self.selector.previous
        heading = float(setpoint.yaw)
        if not math.isfinite(heading):
            heading = (float(previous[3]) if previous is not None
                       and math.isfinite(float(previous[3]))
                       else self.heading if self.heading is not None and math.isfinite(self.heading)
                       else 0.)
        self.selector.record_execution((0., 0., 0., heading))
        self.command_output = vector(now, (0., 0., 0.))
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['executed'] = dict(
                interface='mapping_wait', position=None,
                acceleration=[0., 0., 0.], yaw=heading,
                neutral_handover=True)
            self.constraint_diagnostic['command_source'] = 'mapping_wait_neutral'
            self.constraint_diagnostic['state'] = 'mapping_wait'
            self.constraint_diagnostic['execution_reason'] = 'mapping_wait neutral handover'
            self.constraint_diagnostic['execution_constraints_checked'] = False
            self.constraint_diagnostic['execution_validation'] = None
            if isinstance(self.constraint_diagnostic.get('execution'), dict):
                self.constraint_diagnostic['execution']['checked'] = False


class GuidanceNode(Node):
    """ROS 2 节点定义，节点名为 guidance_node。

    输入：LOS 方法使用估计器结果；真值方法使用同步快照；均检查 PX4 控制模式。
    输出：/fmu/in 下的心跳与轨迹，以及 /sim/guidance 下的监视数据。
    使用 /clock 驱动的仿真时间，以 0.02 s 周期（仿真 50 Hz）计算。
    """
    def __init__(self, speed, method="pn", tracked_target="target_point", require_mapping_ready=False, **pn):
        super().__init__('guidance_node',
                         parameter_overrides=[
                             rclpy.parameter.Parameter('use_sim_time', value=True)
                             ]
        )
        self.require_mapping_ready = require_mapping_ready
        self.mapping_ready = False
        self.mapping_received = 0.
        def mapping_status(msg):
            self.mapping_ready = msg.data
            self.mapping_received = self.get_clock().now().nanoseconds
        if require_mapping_ready:
            self.create_subscription(Bool, '/sim/px4/offboard_mapping_ready', mapping_status, 10)
        self.guidance = Guidance(speed, method, tracked_target=tracked_target, **pn)
        if require_mapping_ready and self.guidance.command_mode == 'attitude':
            raise ValueError('attitude command_mode cannot require mapping ready')
        self.attitude_publisher = self.create_publisher(VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint_v1', 10)
        self.get_logger().info(f'guidance target={tracked_target} method={method}')
        # 发布器顺序必须与 Guidance.tick() 返回元组一致。
        self.outputs = [self.create_publisher(kind, topic, 10) for kind, topic in (
            (GuidanceStatus, '/sim/guidance/status'),
            (OffboardControlMode, '/fmu/in/offboard_control_mode'),
            (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
            (Vector3Stamped, '/sim/guidance/los_ned'))]
        self.preview_attitudes = deque(maxlen=100)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.guidance.sensor, qos_profile_sensor_data)
        self.feedback_publisher = self.create_publisher(Vector3Stamped, '/sim/guidance/acceleration_feedback_ned', 10)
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
        mapping_blocked = getattr(self, 'require_mapping_ready', False) and (
            not self.mapping_ready or not 0 <= now-self.mapping_received <= 500_000_000)
        mapping_neutral = False
        if mapping_blocked:
            status = messages[0]
            status.setpoint_published = False
            self.guidance.tracking.pending = None
            # Never hide a real fault behind mapping_wait. Only substitute the
            # neutral setpoint when the normal tick produced both a heartbeat
            # and a setpoint and guidance is not locked/faulted.
            neutral = (messages[1] is not None and messages[2] is not None
                       and not self.guidance.locked and status.state != 'fault')
            if neutral:
                heartbeat = messages[1]
                heartbeat.timestamp = now//1000
                heartbeat.position = False
                heartbeat.velocity = False
                heartbeat.acceleration = True
                heartbeat.attitude = False
                heartbeat.body_rate = False
                heartbeat.thrust_and_torque = False
                heartbeat.direct_actuator = False
                # A neutral zero-acceleration command during handover. It is
                # not braking and not a position hold; initial velocity remains.
                hold = TrajectorySetpoint()
                hold.timestamp = now//1000
                hold.position = hold.velocity = [math.nan]*3
                hold.acceleration = [0.]*3
                hold.jerk = [math.nan]*3
                hold.yaw = yaw(self.preview_attitudes[-1].q) if self.preview_attitudes else math.nan
                hold.yawspeed = math.nan
                messages[2] = hold
                status.ready = False
                status.state = 'mapping_wait'
                status.reason = 'waiting for verified coupled mapping after landing/return or startup'
                status.setpoint_published = True
                mapping_neutral = True
            elif status.offboard_active:
                status.ready = False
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
                    self.guidance.tracking.pending = None
                    self.guidance.pending_attitude = None
                    self.guidance.pending_acceleration_reference = None
                    if self.guidance.tracking.diagnostic is not None:
                        self.guidance.tracking.diagnostic['commit_reason'] = 'publication failed'
                raise
            if index == 1:
                messages[0].heartbeat_published = True
            elif index == 2:
                messages[0].setpoint_published = True
                if isinstance(msg, VehicleAttitudeSetpoint):
                    self.guidance.published_attitude(msg)
                elif mapping_neutral:
                    self.guidance.mapping_wait_published(msg)
                elif not mapping_blocked:
                    self.guidance.published(msg)
        feedback = self.guidance.feedback_output
        if feedback is not None:
            self.feedback_publisher.publish(feedback)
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
        # 输入有效时，手动阶段也发布期望速度预览供 PlotJuggler 绘图。
        # 预览不是发给 PX4 的控制消息；实际轨迹仍受对应执行门控限制。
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
    launch 固定选择 method 与对应参数，不支持运行时切换。
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-config', required=True)
    parser.add_argument('--speed', type=float)
    def method_name(value):
        if value == 'velocity_los':
            raise argparse.ArgumentTypeError('velocity_los 已移除，pursuit 使用加速度接口及对应 PX4 标定路径。')
        return value
    parser.add_argument('--method', type=method_name, choices=['pursuit', 'pn', 'parallel_truth'], default=None)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--guidance-config', required=True)
    parser.add_argument('--require-mapping-ready', action='store_true')
    parser.add_argument('--constraint-mode', default=None)
    parser.add_argument('--pn-gain', type=float)
    parser.add_argument('--pn-forward-accel', type=float)
    parser.add_argument('--pn-accel-max', type=float)
    args = parser.parse_args()
    fields = {'speed': 'methods.<method>.speed / closing_speed', 'constraint_mode': 'enable_fov_constraints',
              'pn_gain': 'methods.pn.gain', 'pn_forward_accel': 'accel_max',
              'pn_accel_max': 'accel_max'}
    for name, field in fields.items():
        if getattr(args, name) is not None:
            parser.error(f'--{name.replace("_", "-")} is retired; set {field} in guidance YAML')
    limits = load_limits(args.guidance_config)
    if limits['command_mode'] == 'attitude' and args.require_mapping_ready:
        parser.error('attitude command_mode cannot require mapping ready')
    method = args.method or limits['default_method']
    values = limits['methods'][method]
    speed = values.get('speed', values.get('closing_speed', 1.))
    config = load_target_config(args.target_config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    camera = CameraModel(load_camera_config(args.camera_config), view='seeker')
    node = GuidanceNode(speed, method,
                            camera=camera, limits=limits,
                            tracked_target=config['tracked_target'],
                            require_mapping_ready=args.require_mapping_ready)
    node.get_logger().info('resolved guidance config: ' + json.dumps(limits, sort_keys=True))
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
