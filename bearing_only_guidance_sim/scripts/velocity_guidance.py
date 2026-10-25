#!/usr/bin/env python3
"""Manual-entry velocity LOS or synchronous truth PN guidance.

No arming, takeoff or mode-switch commands are sent. Guidance computes outputs;
VelocityGuidance owns ROS transport. The default velocity mode uses seeker angles
and estimated attitude; pn_truth uses snapshot geometry and PX4 control mode.
"""
from collections import deque
import argparse
import math
import signal
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3Stamped
from bearing_only_guidance_msgs.msg import BearingObservation, GuidanceStatus, TruthSnapshot, LosRateNed
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleControlMode
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
from target_config import load_target_config
from pn_math import geometry, acceleration
from guidance_math import AttitudeBuffer, los_ned, yaw, camera_axes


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


class Guidance:
    """制导计算与接管条件检查；tick() 计算消息，实际发布由 ROS 节点完成。"""
    def __init__(self, speed=1., tilt=0., method="velocity_los", pn_gain=3.,
                 pn_forward_accel=2., pn_accel_max=5., tracked_target="target_point"):
        if method not in ('velocity_los', 'pn_truth'):
            raise ValueError('unknown guidance method')
        if not all(math.isfinite(v) and v > 0 for v in (pn_gain, pn_forward_accel, pn_accel_max)):
            raise ValueError('PN parameters must be finite and positive')
        if tracked_target not in ('target_point', 'target_drone'):
            raise ValueError('tracked_target must be target_point or target_drone')
        self.tracked_target = tracked_target
        self.method = method
        self.pn_parameters = (pn_gain, pn_forward_accel, pn_accel_max)
        self.truth_history = deque(maxlen=100)
        self.truth_segment = self.truth_time = None
        self.truth_heading = 0.
        self.diagnostic = self.acceleration_preview = None
        if method == 'velocity_los' and (not math.isfinite(speed) or speed <= 0):
            raise ValueError('guidance speed must be finite and positive')
        camera_axes(tilt)
        self.tilt = tilt
        self.speed = speed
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

    def invalidate(self, reason):
        """清空输入与准备状态；Offboard 中故障需人工切出后才允许重新接管。"""
        self.locked |= self.active or bool(self.mode and self.mode.flag_control_offboard_enabled)
        self.attitudes.samples.clear()
        self.pending.clear()
        self.truth_history.clear()
        self.truth_time = None
        self.local_history.clear()
        self.mode_history.clear()
        self.observation = self.local = self.mode = None
        self.since = self.heading = None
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
            if self.method == 'pn_truth':
                self.invalidate('truth segment changed')
            self.truth_history.clear()
        elif self.truth_time is not None and stamp < self.truth_time:
            if self.method == 'pn_truth':
                self.invalidate('truth time moved backward')
            self.truth_history.clear()
        self.truth_segment, self.truth_time = segment, stamp
        target = getattr(msg, self.tracked_target)
        if not (msg.x500_valid and getattr(msg, self.tracked_target + '_valid')):
            if self.method == 'pn_truth':
                self.invalidate('invalid truth snapshot')
            return
        # r、v 均采用“目标减无人机”，直接读取同一快照的世界 NED 数据。
        # 不经过 C 系测角，也不通过角度差分估计 LOS 角速率。
        r = tuple(getattr(target.pose.position, a)-getattr(msg.x500.pose.position, a) for a in 'xyz')
        v = tuple(getattr(target.twist.linear, a)-getattr(msg.x500.twist.linear, a) for a in 'xyz')
        try:
            geo = geometry(r, v)
        except ValueError as exc:
            # R≤1 μm 不更新几何；旧样本的时间戳不变，tick 仍按 0.5 s 判过期。
            if str(exc) != 'zero distance' and self.method == 'pn_truth':
                self.invalidate(str(exc))
            return
        # 保存采样时刻的机体航向：首次接管时若 LOS 竖直，用它初始化航向。
        q = msg.x500.pose.orientation
        try:
            heading = yaw((q.w, q.x, q.y, q.z))
        except ValueError:
            heading = self.truth_heading
        self.truth_heading = heading
        self.truth_history.append((stamp, geo, heading))

    def position(self, msg):
        """检查速度估计有效性和新鲜度；不使用位置或速度数值计算视线方向。"""
        if not (msg.v_xy_valid and msg.v_z_valid and all(math.isfinite(v) for v in (msg.vx, msg.vy, msg.vz))):
            self.invalidate('invalid velocity estimate')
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
        手动阶段允许发布心跳和视线；轨迹指令还需 armed + Offboard + ready。
        """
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
        status = GuidanceStatus()
        status.header.stamp.sec, status.header.stamp.nanosec = divmod(now, 1_000_000_000)
        status.header.frame_id = 'local_ned'
        status.observation_age = math.nan if observation is None else (now-stamp_ns(observation.header.stamp))/1e9
        status.offboard_active = bool(mode and mode.flag_control_offboard_enabled and mode.flag_armed)
        # DDS 可能比 /clock 先到：只选采样时间≤now 且年龄≤0.5 s 的最新几何。
        truth = next(((t, g) for t, g, _ in reversed(self.truth_history)
                      if 0 <= now-t <= 500_000_000), None)
        self.diagnostic = self.acceleration_preview = None
        # 两种模式都可发布此参考；时间戳为真值采样时刻，不是当前计算时刻。
        if truth:
            self.diagnostic = LosRateNed()
            self.diagnostic.header.stamp.sec, self.diagnostic.header.stamp.nanosec = divmod(truth[0], 10**9)
            self.diagnostic.header.frame_id = 'gazebo_world_ned'
            (self.diagnostic.azimuth, self.diagnostic.elevation,
             self.diagnostic.azimuth_rate, self.diagnostic.elevation_rate,
             self.diagnostic.angle_rates_valid) = truth[1][3]
        heartbeat = setpoint = sight = None
        reason = self.fault
        if self.method == 'pn_truth':
            # PN 不依赖 seeker/估计姿态；仍需要新鲜 PX4 模式来判断人工接管状态。
            status.observation_age = (now-truth[0])/1e9 if truth else math.nan
            if not truth or not mode or now-mode.timestamp*1000 > 600_000_000:
                reason = 'missing or stale truth/control mode'
                if self.active or self.since is not None:
                    self.invalidate(reason)
            elif self.locked:
                reason = 'fault latched: manually leave Offboard before re-entry'
            else:
                sight = vector(truth[0], truth[1][0])
                sight.header.frame_id = 'gazebo_world_ned'
                # 真值几何 → PN 横向项 + 沿 LOS 加速 → 合成模长限幅。
                command = acceleration(truth[1], *self.pn_parameters)
                # 手动阶段也发布预览；只有下面的门控通过后才把它发给 PX4。
                self.acceleration_preview = vector(now, command)
                if self.since is None:
                    self.since = now
                # 心跳只启用加速度控制；准备超过 1 s 不会自动解锁或切换模式。
                heartbeat = OffboardControlMode()
                heartbeat.timestamp = now//1000
                heartbeat.acceleration = True
                status.heartbeat_published = True
                status.ready = now-self.since > 1_000_000_000
                reason = 'ready: switch to Offboard using the mode switch' if status.ready else 'priming heartbeat (>1 s)'
                # 轨迹发布必须同时满足 armed、Offboard 和连续心跳准备完成。
                if status.offboard_active and status.ready:
                    if self.heading is None:
                        self.heading = next(h for t, _, h in reversed(self.truth_history) if t == truth[0])
                    # 机头朝向目标的水平投影：yaw=atan2(东,北)，不是速度方向。
                    # 单位 LOS 的水平模长≤1e-6 时保持上一航向，避免竖直奇异性。
                    north, east = truth[1][0][:2]
                    if math.hypot(north, east) > 1e-6:
                        self.heading = math.atan2(east, north)
                    setpoint = TrajectorySetpoint()
                    setpoint.timestamp = now//1000
                    # NaN 表示不控制这些量；acceleration 是 NED m/s²，无额外重力项。
                    setpoint.position = setpoint.velocity = setpoint.jerk = [math.nan]*3
                    setpoint.acceleration = list(command)
                    # yaw 给出目标航向；yawspeed=0 表示不额外叠加偏航角速度前馈。
                    setpoint.yaw, setpoint.yawspeed = self.heading, 0.
                    self.active = status.setpoint_published = True
                    reason = 'acceleration Offboard active (pn_truth)'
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
            # 任何未生成心跳的周期都会打断准备期；接管中失效还会锁定重入。
            self.since = None
            if self.active:
                self.invalidate(reason)
        status.reason = reason
        return status, heartbeat, setpoint, sight


class VelocityGuidance(Node):
    """ROS 2 节点定义，节点名为 velocity_guidance。

    输入：速度模式使用测角与估计；PN 使用真值快照；均检查 PX4 控制模式。
    输出：/fmu/in 下的心跳与轨迹，以及 /sim/guidance 下的监视数据。
    使用 /clock 驱动的仿真时间，以 0.02 s 周期（仿真 50 Hz）计算。
    """
    def __init__(self, speed, tilt=0., method="velocity_los", tracked_target="target_point", **pn):
        super().__init__('velocity_guidance',
                         parameter_overrides=[
                             rclpy.parameter.Parameter('use_sim_time', value=True)
                             ]
        )
        self.guidance = Guidance(speed, tilt, method, tracked_target=tracked_target, **pn)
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
        self.rate_output = self.create_publisher(LosRateNed, '/sim/guidance/los_rate_ned', 10)
        self.create_subscription(TruthSnapshot, '/sim/truth/snapshot', self.guidance.truth, 10)
        # 将四路输入分别交给 Guidance 缓存和校验。
        # sensor_data QoS 使用 best effort，兼容 PX4 的传感器数据发布配置。
        for kind, topic, callback in (
            (BearingObservation, '/seeker/observation', self.guidance.observe),
            (VehicleAttitude, '/fmu/out/vehicle_attitude', self.guidance.attitude),
            (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.guidance.position),
            (VehicleControlMode, '/fmu/out/vehicle_control_mode', self.guidance.control_mode)):
            if method == "velocity_los" or kind is VehicleControlMode:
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
        # 输入有效时，手动阶段也发布期望速度预览供 PlotJuggler 绘图。
        # 预览不是发给 PX4 的控制消息；实际轨迹仍受 armed/Offboard/ready 条件限制。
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
    """程序入口：读取 --speed（m/s），创建节点并运行，退出时释放 ROS 资源。

    sitl.launch.py 在 enable_guidance:=true 时启动本脚本，
    launch 固定选择 method 与对应参数，不支持运行时切换。
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target-config', required=True)
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--tilt-rad', type=float, default=0.)
    parser.add_argument('--method', choices=['velocity_los', 'pn_truth'], default='velocity_los')
    parser.add_argument('--pn-gain', type=float, default=3.)
    parser.add_argument('--pn-forward-accel', type=float, default=2.)
    parser.add_argument('--pn-accel-max', type=float, default=5.)
    args = parser.parse_args()
    config = load_target_config(args.target_config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = False
    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = VelocityGuidance(args.speed, args.tilt_rad, args.method,
                            tracked_target=config['tracked_target'], pn_gain=args.pn_gain,
                            pn_forward_accel=args.pn_forward_accel, pn_accel_max=args.pn_accel_max)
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
