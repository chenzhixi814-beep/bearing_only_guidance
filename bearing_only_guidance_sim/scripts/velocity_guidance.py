#!/usr/bin/env python3
"""Manual-entry velocity LOS or three synchronous truth acceleration guidance laws.

No arming, takeoff or mode-switch commands are sent. Guidance computes outputs;
VelocityGuidance owns ROS transport. The default velocity mode uses seeker angles
and estimated attitude; acceleration laws use snapshot geometry and PX4 control mode.
"""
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
from bearing_only_guidance_msgs.msg import BearingObservation, GuidanceStatus, TruthSnapshot, LosRateNed
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleControlMode
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
from target_config import load_target_config
from pn_math import geometry, acceleration_legacy, validate_parameters, validate_legacy_parameters
from camera_up import CameraModel, load_camera_config, default_camera
from static_constraints import Selection, StaticSelector, load_limits, nominal, acceleration_attitude, attitude_quaternion
from guidance_math import AttitudeBuffer, los_ned, yaw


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


@dataclass(frozen=True)
class TruthState:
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
    def __init__(self, speed=None, method="velocity_los", tracked_target="target_point",
                 camera=None, limits=None):
        if method not in ('velocity_los', 'pn_truth', 'pursuit_truth', 'parallel_truth'):
            raise ValueError('unknown guidance method')
        if tracked_target not in ('target_point', 'target_drone'):
            raise ValueError('tracked_target must be target_point or target_drone')
        self.camera = camera or default_camera()
        self.limits = limits or load_limits()
        values = self.limits['methods'][method]
        speed = values.get('speed', values.get('closing_speed', 1.)) if speed is None else speed
        validate_parameters(self.limits['methods']['pn_truth'], self.limits['accel_max'])
        validate_legacy_parameters(self.limits['methods']['pn_truth'], self.limits['accel_max'])
        self.enable_fov_constraints = self.limits['enable_fov_constraints'] and method != 'velocity_los'
        self.selector = StaticSelector(self.camera, self.limits,
                                       'static_filter' if self.enable_fov_constraints else 'off')
        self.constraint_diagnostic = None
        self.tracked_target = tracked_target
        self.method = method
        self.truth_history = deque(maxlen=100)
        self.truth_segment = self.truth_time = None
        self.truth_heading = 0.
        self.nominal_heading = None
        self.diagnostic = self.acceleration_preview = None
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError('guidance speed must be finite and positive')
        self.tilt = self.camera.tilt
        self.speed = speed
        self.velocity_gain = self.limits['methods'].get(method, {}).get('velocity_gain', 1.)
        # 所有内部时间统一为仿真纳秒；PX4 消息的微秒时间在输入时转换。
        self.attitudes = AttitudeBuffer()
        self.observation = self.local = self.mode = None
        self.pending = deque(maxlen=100)
        # 保存短历史，避免 DDS 数据先于 /clock 到达时错误使用“未来”样本。
        self.local_history = deque(maxlen=100)
        self.mode_history = deque(maxlen=10)
        self.segment = None
        self.last_now = None
        self.since = None
        # locked：接管中故障后的锁定；active：本计算器是否已实际生成接管指令。
        # heading：最近有效的目标航向，接管时用当前航向初始化；since：连续有效心跳准备期的起点。
        self.locked = False
        self.active = False
        self.heading = None
        self.fault = 'waiting for inputs'
        self.hold = None
        self.seen_visible = False
        self.last_acceleration_time = self.last_publish_time = None
        self.state = 'preview'

    def invalidate(self, reason):
        """清空输入与准备状态；Offboard 中故障需人工切出后才允许重新接管。"""
        self.locked |= self.active or bool(self.mode and self.mode.flag_control_offboard_enabled)
        self.attitudes.samples.clear()
        self.pending.clear()
        self.truth_history.clear()
        self.clear_execution()
        self.seen_visible = False
        self.truth_time = None
        self.local_history.clear()
        self.mode_history.clear()
        self.observation = self.local = self.mode = None
        self.since = self.heading = self.nominal_heading = None
        self.active = False
        self.fault = reason

    def attitude(self, msg):
        """接收 PX4 的 FRD -> NED 估计姿态，并检测估计器重置/时间回退。"""
        try:
            if self.attitudes.samples and msg.quat_reset_counter != self.reset_counter:
                raise ValueError('attitude estimator reset')
            self.attitudes.add(msg.timestamp_sample * 1000, msg.q)
            self.reset_counter = msg.quat_reset_counter
        except ValueError as exc:
            self.invalidate(str(exc))

    def observe(self, msg):
        """接收测角；run_id/epoch 改变代表观测时间段改变，旧缓存不可混用。"""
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

    def truth(self, msg):
        """缓存同一步 Gazebo 真值；PN 用于控制，速度模式仅用于真值诊断。"""
        # 会话或 epoch 改变后不可混用旧缓存；PN 接管中失效会锁定人工重入。
        segment = (msg.run_id, msg.epoch)
        stamp = stamp_ns(msg.header.stamp)
        if self.truth_segment is not None and segment != self.truth_segment:
            if self.method != 'velocity_los':
                self.invalidate('truth segment changed')
            self.truth_history.clear()
        elif self.truth_time is not None and stamp < self.truth_time:
            if self.method != 'velocity_los':
                self.invalidate('truth time moved backward')
            self.truth_history.clear()
        self.truth_segment, self.truth_time = segment, stamp
        target = getattr(msg, self.tracked_target)
        if not (msg.x500_valid and getattr(msg, self.tracked_target + '_valid')):
            if self.method != 'velocity_los':
                self.invalidate('invalid truth snapshot')
            return
        # r、v 均采用“目标减无人机”，直接读取同一快照的世界 NED 数据。
        # 不经过 C 系测角，也不通过角度差分估计 LOS 角速率。
        r = tuple(getattr(target.pose.position, a)-getattr(msg.x500.pose.position, a) for a in 'xyz')
        v = tuple(getattr(target.twist.linear, a)-getattr(msg.x500.twist.linear, a) for a in 'xyz')
        try:
            geo = geometry(r, v)
        except ValueError as exc:
            # R≤1 μm 不更新几何；旧样本的时间戳不变，加速度方法按 100 ms 判过期。
            if str(exc) != 'zero distance' and self.method != 'velocity_los':
                self.invalidate(str(exc))
            return
        # 保存采样时刻的机体航向：首次接管时若 LOS 竖直，用它初始化航向。
        q = msg.x500.pose.orientation
        try:
            heading = yaw((q.w, q.x, q.y, q.z))
        except ValueError:
            if self.method != 'velocity_los':
                self.invalidate('invalid truth attitude')
                return
            heading = self.truth_heading
        self.truth_heading = heading
        self.truth_history.append(TruthState(
            stamp, geo, heading, tuple(getattr(msg.x500.twist.linear, a) for a in 'xyz'),
            tuple(getattr(target.twist.linear, a) for a in 'xyz'),
            (q.w, q.x, q.y, q.z), math.hypot(*r), msg.run_id, msg.epoch))

    def clear_execution(self):
        """Only published accelerations may constrain the next acceleration."""
        self.selector.reset()
        self.last_acceleration_time = self.last_publish_time = None
        self.hold = None

    def position(self, msg):
        """Velocity mode validates velocity; truth modes cache local hold position."""
        if self.method == 'velocity_los':
            valid = msg.v_xy_valid and msg.v_z_valid and all(math.isfinite(v) for v in (msg.vx, msg.vy, msg.vz))
        else:
            valid = msg.xy_valid and msg.z_valid and all(math.isfinite(v) for v in (msg.x, msg.y, msg.z, msg.heading))
        if not valid:
            self.invalidate('invalid local estimate')
            return
        if self.local and msg.timestamp_sample < self.local.timestamp_sample:
            self.invalidate('velocity time moved backward')
        self.local = msg
        self.local_history.append(msg)

    def control_mode(self, msg):
        """缓存 PX4 模式和 armed 状态，作为是否允许发送轨迹指令的依据。"""
        if self.mode and msg.timestamp < self.mode.timestamp:
            self.invalidate('control mode time moved backward')
        self.mode = msg
        self.mode_history.append(msg)

    def tick(self, now):
        """计算一次制导，now 为当前仿真时间（ns）。

        返回 (状态, Offboard 心跳, PX4 轨迹指令, NED 视线)。
        除状态外，其余可以为 None，表示本周期不发布对应消息。
        手动阶段允许发布心跳和视线；速度轨迹还需 ready；真值加速度在 armed + Offboard 中按可见性选择执行接口。
        """
        compute_start = time.perf_counter()
        if self.last_now is not None and now < self.last_now:
            self.invalidate('simulation time moved backward')
        elif self.last_now is not None and now-self.last_now > 500_000_000:
            self.invalidate('control cycle gap exceeded 0.5 s')
        self.last_now = now
        # 同一个物理步中 /clock 与 DDS 到达顺序不固定。
        # 只使用时间戳 <= now 的样本，未来样本留待后续周期处理。
        observation = next((m for m in reversed(self.pending) if stamp_ns(m.header.stamp) <= now), None)
        local = next((m for m in reversed(self.local_history) if m.timestamp_sample*1000 <= now), None)
        mode = next((m for m in reversed(self.mode_history) if m.timestamp*1000 <= now), None)
        attitude_time = next((t for t, _ in reversed(self.attitudes.samples) if t <= now), None)
        if mode and not mode.flag_control_offboard_enabled:
            self.locked = False
        if mode and not (mode.flag_control_offboard_enabled and mode.flag_armed):
            self.active = False
            self.heading = None
            self.clear_execution()
            self.seen_visible = False
        status = GuidanceStatus()
        status.header.stamp.sec, status.header.stamp.nanosec = divmod(now, 1_000_000_000)
        status.header.frame_id = 'local_ned'
        status.observation_age = math.nan if observation is None else (now-stamp_ns(observation.header.stamp))/1e9
        status.offboard_active = bool(mode and mode.flag_control_offboard_enabled and mode.flag_armed)
        # DDS 可能比 /clock 先到：只选采样时间≤now 的最新几何；加速度方法年龄≤100 ms。
        truth = next((state for state in reversed(self.truth_history)
                      if 0 <= now-state.stamp <= (500_000_000 if self.method == 'velocity_los' else 100_000_000)), None)
        self.diagnostic = self.acceleration_preview = None
        self.constraint_diagnostic = None
        # 两种模式都可发布此参考；时间戳为真值采样时刻，不是当前计算时刻。
        if truth:
            self.diagnostic = LosRateNed()
            self.diagnostic.header.stamp.sec, self.diagnostic.header.stamp.nanosec = divmod(truth.stamp, 10**9)
            self.diagnostic.header.frame_id = 'gazebo_world_ned'
            (self.diagnostic.azimuth, self.diagnostic.elevation,
             self.diagnostic.azimuth_rate, self.diagnostic.elevation_rate,
             self.diagnostic.angle_rates_valid) = truth.geo[3]
        heartbeat = setpoint = sight = None
        reason = self.fault
        if self.method != 'velocity_los':
            heartbeat, setpoint, sight, reason = self.truth_tick(now, truth, mode, local, status)
        elif observation and local and mode and attitude_time is not None:
            stamps = [stamp_ns(observation.header.stamp), local.timestamp_sample*1000,
                      mode.timestamp*1000, attitude_time]
            # 观测、速度和姿态的年龄上限为 0.5 s；模式消息放宽到 0.6 s，
            # 因为本机 PX4 Commander 稳态约每 504 ms 发布一次模式状态。
            limits = (500_000_000, 500_000_000, 600_000_000, 500_000_000)
            if any(now-t > limit for t, limit in zip(stamps, limits)):
                reason = 'stale input: ' + ', '.join(name for name, t, limit in zip(
                    ('observation', 'velocity', 'control mode', 'attitude'), stamps, limits) if now-t > limit)
                self.invalidate(reason)
            else:
                # 从新到旧寻找仍新鲜、且能匹配采样时刻姿态的观测。
                # 姿态插值要求两侧样本间隔 <= 100 ms，不做外推。
                matched = next(((obs, self.attitudes.at(stamp_ns(obs.header.stamp)))
                                for obs in reversed(self.pending)
                                if 0 <= now-stamp_ns(obs.header.stamp) <= 500_000_000
                                and self.attitudes.at(stamp_ns(obs.header.stamp)) is not None), None)
                q = matched[1] if matched else None
                if q is None:
                    reason = 'waiting for attitude bracket (maximum 100 ms; no extrapolation)'
                    # 新观测可能尚缺右侧姿态；上面的搜索允许选用仍新鲜的旧观测。
                elif self.locked:
                    reason = 'fault latched: manually leave Offboard before re-entry'
                else:
                    obs = matched[0]
                    # 核心几何计算：C 系测角 -> B 系方向 -> NED 单位视线。
                    sight = vector(stamp_ns(obs.header.stamp), los_ned(obs.q_alpha, obs.q_beta, q, self.tilt))
                    status.observation_age = (now-stamp_ns(obs.header.stamp))/1e9
                    if self.since is None:
                        self.since = now
                    heartbeat = OffboardControlMode()
                    # PX4 接口时间单位为微秒；仅打开 velocity 控制标志。
                    heartbeat.timestamp = now // 1000
                    heartbeat.velocity = True
                    status.heartbeat_published = True
                    status.ready = now-self.since > 1_000_000_000
                    # 连续有效心跳超过 1 秒才 ready；ready 本身不触发模式切换。
                    reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
                    if status.offboard_active and status.ready:
                        # 仅在 PX4 同时报告 Offboard 和 armed 后生成轨迹指令。
                        if self.heading is None:
                            self.heading = yaw(next(q for t, q in reversed(self.attitudes.samples) if t <= now))
                        setpoint = TrajectorySetpoint()
                        setpoint.timestamp = now // 1000
                        # NaN 表示不控制位置、加速度和 jerk，避免引入额外控制目标。
                        setpoint.position = setpoint.acceleration = setpoint.jerk = [math.nan]*3
                        # 恒速视线制导：v_NED = speed * LOS_NED，单位 m/s。
                        # 当前没有到达减速/停止逻辑；速度闭环由 PX4 执行。
                        setpoint.velocity = [self.speed*v for v in (sight.vector.x, sight.vector.y, sight.vector.z)]
                        # 机头朝向目标的水平投影；视线接近竖直时保持上一航向。
                        north, east = sight.vector.x, sight.vector.y
                        if math.hypot(north, east) > 1e-3:
                            self.heading = math.atan2(east, north)
                        setpoint.yaw, setpoint.yawspeed = self.heading, 0.
                        self.active = status.setpoint_published = True
                        reason = 'velocity Offboard active'
        if heartbeat is None:
            status.heartbeat_published = False
            status.ready = False
            # 任何未生成心跳的周期都会打断准备期；接管中失效还会锁定重入。
            self.since = None
            if self.active:
                self.invalidate(reason)
        status.reason = reason
        status.state = self.state if self.method != 'velocity_los' else (
            'fault' if self.locked or heartbeat is None else 'tracking' if setpoint else 'preview')
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['state'] = status.state
            self.constraint_diagnostic['execution_reason'] = reason
            self.constraint_diagnostic['cycle_compute_ms'] = (time.perf_counter()-compute_start)*1000
        return status, heartbeat, setpoint, sight


    def nominal_projection(self, raw, heading, sight):
        """Unsaturated nominal attitude remains diagnostic even without a candidate."""
        try:
            matrix, _, _ = acceleration_attitude(raw, heading, self.limits)
            return self.camera.project(sight, attitude_quaternion(matrix))
        except ValueError:
            return None

    def truth_tick(self, now, truth, mode, local, status):
        """Compute truth guidance first, then choose preview/tracking/fixed hold."""
        sight = selection = None
        actual = None
        dt = .02 if self.last_acceleration_time is None else (now-self.last_acceleration_time)/1e9
        if truth:
            sight = vector(truth.stamp, truth.geo[0])
            sight.header.frame_id = 'gazebo_world_ned'
            pn_diagnostic = None
            if self.method == 'pn_truth':
                # 旧版固定前向对照；原始需求和名义指令由同一次计算给出。
                pn = self.limits['methods']['pn_truth']
                raw, unsaturated, pn_diagnostic = acceleration_legacy(
                    truth.geo, pn['gain'], pn['legacy_forward_accel'], pn['legacy_accel_max'])
            else:
                raw = nominal(self.method, truth.geo, truth.own_velocity, truth.target_velocity,
                              self.speed, self.velocity_gain, self.limits['accel_max'])
                unsaturated = nominal(self.method, truth.geo, truth.own_velocity, truth.target_velocity,
                                      self.speed, self.velocity_gain, math.inf)
            magnitude = math.hypot(*unsaturated)
            north, east = truth.geo[0][:2]
            heading = self.nominal_heading if self.nominal_heading is not None else truth.heading
            if math.hypot(north, east) > 1e-6:
                heading = math.atan2(east, north)
            self.nominal_heading = heading
            actual = self.camera.project(truth.geo[0], truth.attitude)
            # Loss clears the execution reference before selection; resumption is direct.
            if self.enable_fov_constraints and not actual['visible']:
                self.selector.reset()
                self.last_acceleration_time = None
                dt = .02
            if self.enable_fov_constraints:
                selection = self.selector.select((*raw, heading), truth.geo[0], truth.own_velocity, dt if dt > 0 else .02)
            else:
                selection = Selection((*raw, heading), 'constraints bypassed', None, False, 0., {})
            self.acceleration_preview = vector(now, raw)
            desired = candidate_projection = None
            desired_tilt = desired_thrust = None
            if selection.command is not None:
                try:
                    matrix, desired_tilt, desired_thrust = acceleration_attitude(selection.command[:3], selection.command[3], self.limits)
                    desired = self.camera.project(truth.geo[0], attitude_quaternion(matrix))
                except ValueError:
                    pass
                self.acceleration_preview = vector(now, selection.command[:3])
            if selection.candidate is not None:
                matrix, _, _ = acceleration_attitude(selection.candidate[:3], selection.candidate[3], self.limits)
                candidate_projection = self.camera.project(truth.geo[0], attitude_quaternion(matrix))
            self.constraint_diagnostic = dict(
                source='synchronous_gazebo_truth', run_id=truth.run_id, epoch=truth.epoch,
                method=self.method, mode=self.selector.mode, stamp_ns=truth.stamp,
                enable_fov_constraints=self.enable_fov_constraints, constraints_checked=self.enable_fov_constraints,
                source_stamp_ns=truth.stamp, control_stamp_ns=now, command_dt_s=dt,
                range_m=truth.distance, speed_m_s=math.hypot(*truth.own_velocity),
                unsaturated=list(unsaturated),
                saturation_ratio=pn_diagnostic['saturation_ratio'] if pn_diagnostic is not None else (1. if magnitude == 0 else min(1., self.limits['accel_max']/magnitude)),
                pn_allocation=pn_diagnostic,
                allocation_limited=pn_diagnostic['allocation_limited'] if pn_diagnostic is not None else magnitude > self.limits['accel_max'],
                nominal=list(raw), nominal_yaw=heading, selected=selection.command,
                preview_source='nominal' if selection.command is None else 'selected',
                candidate=selection.candidate, executed=None, reason=selection.reason,
                feasible=selection.feasible, nominal_feasible=selection.nominal_feasible,
                selected_feasible=selection.feasible if self.selector.mode=='static_filter' else selection.nominal_feasible,
                corrected=selection.corrected, elapsed_ms=selection.elapsed_ms, residuals=selection.checks,
                desired_tilt_rad=desired_tilt, desired_thrust=desired_thrust,
                nominal_at_accel_limit=math.hypot(*raw)>=(pn_diagnostic['accel_max'] if pn_diagnostic is not None else self.limits['accel_max'])-1e-6,
                attitude_model='unsaturated PX4 mapping; requires matching parameters; no attitude transition model',
                actual=actual, desired=desired, candidate_projection=candidate_projection,
                nominal_desired=self.nominal_projection(raw, heading, truth.geo[0]),
                actual_loss=not actual['visible'],
                solver_failure=self.selector.mode!='off' and not selection.feasible)
        status.observation_age = (now-truth.stamp)/1e9 if truth else math.nan
        reason = None
        if not truth or not mode or now-mode.timestamp*1000 > 600_000_000:
            reason = 'missing or stale truth/control mode'
        elif self.last_publish_time is not None and now-self.last_publish_time > 100_000_000:
            reason = 'trajectory publication gap exceeded 100 ms'
        if reason:
            if self.active or self.since is not None:
                self.invalidate(reason)
            self.state = 'fault'
            return None, None, sight, reason
        if self.locked:
            self.state = 'fault'
            return None, None, sight, 'fault latched: manually leave Offboard before re-entry'
        if self.since is None:
            self.since = now
        status.ready = now-self.since > 1_000_000_000
        hb = OffboardControlMode()
        hb.timestamp = now//1000
        hb.acceleration = True
        status.heartbeat_published = True
        self.state = 'preview'
        reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
        sp = None
        # PX4 already reports armed+Offboard: never restart a readiness/visibility timer.
        if status.offboard_active:
            holding_reason = None
            if self.enable_fov_constraints and not actual['visible']:
                holding_reason = 'actual target lost' if self.seen_visible else 'waiting for first visibility'
            elif selection.command is None:
                holding_reason = 'static filter has no candidate: '+selection.reason
            if actual['visible']:
                self.seen_visible = True
            if holding_reason:
                self.selector.reset()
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
                hb.position = True
                self.state, reason = 'holding', holding_reason
            else:
                self.hold = None
                self.state, reason = 'tracking', 'acceleration Offboard active ('+self.method+')'
            # A repeated physical timestamp must not advance the publication history.
            if self.last_publish_time != now:
                sp = TrajectorySetpoint()
                sp.timestamp = now//1000
                sp.position = sp.velocity = sp.acceleration = sp.jerk = [math.nan]*3
                if self.state == 'holding':
                    sp.position, sp.yaw = list(self.hold[0]), self.hold[1]
                else:
                    sp.acceleration = list(selection.command[:3])
                    sp.yaw = self.heading = selection.command[3]
                sp.yawspeed = math.nan
                # Publication is acknowledged by the ROS transport after publish() returns.
                self.active = status.setpoint_published = True
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic.update(state=self.state, execution_reason=reason, executed=None)
        return hb, sp, sight, reason

    def published(self, setpoint):
        """Acknowledge successful trajectory publication, never a preview."""
        now = setpoint.timestamp * 1000
        self.last_publish_time = now
        if self.constraint_diagnostic is not None:
            self.constraint_diagnostic['executed'] = dict(interface=self.state,
                # ROS float32 arrays expose numpy.float32 elements; JSON needs native floats.
                position=list(map(float, setpoint.position)) if self.state == 'holding' else None,
                acceleration=list(map(float, setpoint.acceleration)) if self.state == 'tracking' else None,
                yaw=float(setpoint.yaw))
        if self.state == 'tracking':
            self.selector.record_execution((*map(float, setpoint.acceleration), float(setpoint.yaw)))
            self.last_acceleration_time = now



class VelocityGuidance(Node):
    """ROS 2 节点定义，节点名为 velocity_guidance。

    输入：速度模式使用测角与估计；PN 使用真值快照；均检查 PX4 控制模式。
    输出：/fmu/in 下的心跳与轨迹，以及 /sim/guidance 下的监视数据。
    使用 /clock 驱动的仿真时间，以 0.02 s 周期（仿真 50 Hz）计算。
    """
    def __init__(self, speed, method="velocity_los", tracked_target="target_point", **pn):
        super().__init__('velocity_guidance',
                         parameter_overrides=[
                             rclpy.parameter.Parameter('use_sim_time', value=True)
                             ]
        )
        self.guidance = Guidance(speed, method, tracked_target=tracked_target, **pn)
        self.get_logger().info(f'guidance target={tracked_target} method={method}')
        # 发布器顺序必须与 Guidance.tick() 返回元组一致。
        self.outputs = [self.create_publisher(kind, topic, 10) for kind, topic in (
            (GuidanceStatus, '/sim/guidance/status'),
            (OffboardControlMode, '/fmu/in/offboard_control_mode'),
            (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
            (Vector3Stamped, '/sim/guidance/los_ned'))]
        self.velocity_output = (self.create_publisher(Vector3Stamped, '/sim/guidance/velocity_setpoint', 10)
                                if method == 'velocity_los' else None)
        self.acceleration_output = self.create_publisher(Vector3Stamped, '/sim/guidance/acceleration_setpoint', 10)
        self.constraint_output = self.create_publisher(String, '/sim/guidance/constraints', 10)
        self.rate_output = self.create_publisher(LosRateNed, '/sim/guidance/los_rate_ned', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.guidance.truth, 10)
        # 将四路输入分别交给 Guidance 缓存和校验。
        # sensor_data QoS 使用 best effort，兼容 PX4 的传感器数据发布配置。
        for kind, topic, callback in (
            (BearingObservation, '/seeker/observation', self.guidance.observe),
            (VehicleAttitude, '/fmu/out/vehicle_attitude', self.guidance.attitude),
            (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.guidance.position),
            (VehicleControlMode, '/fmu/out/vehicle_control_mode', self.guidance.control_mode)):
            if method == "velocity_los" or kind in (VehicleControlMode, VehicleLocalPosition):
                self.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        self.last_reason = None
        self.create_timer(.02, self.cycle)

    def cycle(self):
        """每个定时周期读取仿真时间、计算消息并发布；相同状态原因只记录一次。"""
        now = self.get_clock().now().nanoseconds
        messages = self.guidance.tick(now)
        # 按 outputs 顺序先发布 Offboard 心跳，再发布轨迹指令。
        for output, msg in zip(self.outputs, messages):
            if msg is not None:
                output.publish(msg)
                if output is self.outputs[2] and self.guidance.method != 'velocity_los':
                    self.guidance.published(msg)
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
            self.acceleration_output.publish(self.guidance.acceleration_preview)
        if messages[3] is not None and self.guidance.method == "velocity_los":
            sight = messages[3].vector
            self.velocity_output.publish(vector(now, [self.guidance.speed*v for v in (sight.x, sight.y, sight.z)]))
        if messages[0].reason != self.last_reason:
            self.get_logger().info(messages[0].reason)
            self.last_reason = messages[0].reason


def main():
    """程序入口：读取唯一 YAML 配置，创建节点并运行，退出时释放 ROS 资源。

    sitl.launch.py 在 enable_guidance:=true 时启动本脚本，
    launch 固定选择 method 与对应参数，不支持运行时切换。
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-config', required=True)
    parser.add_argument('--speed', type=float)
    parser.add_argument('--method', choices=['velocity_los', 'pn_truth', 'pursuit_truth', 'parallel_truth'], default=None)
    parser.add_argument('--camera-config', required=True)
    parser.add_argument('--guidance-config', required=True)
    parser.add_argument('--constraint-mode', default=None)
    parser.add_argument('--pn-gain', type=float)
    parser.add_argument('--pn-forward-accel', type=float)
    parser.add_argument('--pn-accel-max', type=float)
    args = parser.parse_args()
    fields = {'speed': 'methods.<method>.speed / closing_speed', 'constraint_mode': 'enable_fov_constraints',
              'pn_gain': 'methods.pn_truth.gain', 'pn_forward_accel': 'methods.pn_truth.legacy_forward_accel',
              'pn_accel_max': 'methods.pn_truth.legacy_accel_max'}
    for name, field in fields.items():
        if getattr(args, name) is not None:
            parser.error(f'--{name.replace("_", "-")} is retired; set {field} in guidance YAML')
    limits = load_limits(args.guidance_config)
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
    camera = CameraModel(load_camera_config(args.camera_config))
    node = VelocityGuidance(speed, method,
                            camera=camera, limits=limits,
                            tracked_target=config['tracked_target'])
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
