# ROS2 跟踪控制与板端跟踪控制：最终差异核对

核对对象为 ROS2 `core_nodes estimator/guidance` 与新增的板端 `control`。旧 `run`、`preview` 是诊断入口，不是这里的板端飞行运行分支。

## 相同部分

两端链接同一份 `bearing_only_guidance_core`，调用同一 `LosEstimator::odometry/observe/tick` 和 `Guidance::odometry/estimate/tick/published`。LOS 滤波、PN、加速度分配、姿态生成、推力映射、目标丢失宽限和位置保持逻辑没有板端副本。

两端通过同一个 runtime::config 解析核心参数；新的 `allow_unobserved_hold` 也是共享开关，缺省 false，板端不强制覆盖。只有显式配置 true 才允许没有视觉目标的位置预发送。旧分项核心接口和回放格式暂作为兼容入口保留，但两个新里程计接入路径不再要求分轴计数或 PX4 位置/速度有效位。

统一状态是同一采样时刻的 wxyz 四元数、位置、速度、采样时间与 epoch。均只接收 NED 位姿/NED 速度；航向从四元数生成。位置与速度数值检查独立，全局连续性变化统一清缓存；quality 不作为门槛。

## 外围差异及影响

仿真以 YAML 为输入，启动时生成 `core.resolved.json`。板端台架配置与仿真 JSON 快照共用 `schema_version`、`camera_tilt_rad`、`guidance` 和 LOS 分支的 `los_estimator` 字段结构。板端 `control_dry_run.json` 的仿真相关参数已按同一组名义值复制；`control_hold_bench.json` 仅保留 `allow_unobserved_hold=true` 的台架开关差异，其余相同。两边仍是各自保存的快照，不共享文件。独立的 [常规视觉配置](../config/vision_hezi_v1.json) 和 [近似时间配置](../config/vision_hezi_v1_approximate.json) 由板端 UDP 诊断读取。配置对齐记录见[2026-11-19 配置对齐](testing/config_alignment_2026-11-19.md)。

|环节|ROS2 仿真|RK3588 control|影响|
|---|---|---|---|
|里程计传输|DDS VehicleOdometry|MAVLink ODOMETRY|字段映射相同；到达频率、延迟和丢包可能不同|
|时间|仿真时钟，timestamp_sample × 1000|TIMESYNC 映射至 CLOCK_MONOTONIC|不能直接跨两端传原始时间戳；板端额外检查同步质量|
|调度|估计器、跟踪控制器各自50 Hz ROS定时器，经DDS传估计结果|一个串口所有者按绝对截止时间50 Hz，估计器先于跟踪控制器|相位和估计结果传递延迟不同；不保证两端墙钟时刻逐帧一致|
|消息频率|本机PX4 DDS话题上限100 Hz|保持既有默认请求20 Hz，可显式请求100 Hz|核心50 Hz不等于状态100 Hz；应比较实际采样及接收频率|
|观测|现有模拟测角设备消息|可选本地UDP v1→observe，协议行为待实测|已实现视觉输入链路，未验收实机追踪|
|真值模式|支持真值与LOS两种路径|control明确拒绝truth=true|真实运行只使用LOS；比较时须选相同LOS配置|
|飞行模式|VehicleControlMode 的 armed/offboard|已识别PX4心跳的 base_mode/custom_mode|板端模式更新通常更慢，旧心跳不按周期刷新|
|用户模式意图|VehicleStatus.nav_state_user_intention|本地发送启用意图，与实际Offboard分开|MAVLink心跳不提供用户意图；不伪造飞控字段|
|故障恢复|共享核心按实际退出及用户意图解锁故障|除共享核心外，板端还要求SIGUSR1显式重新准备及新鲜非Offboard心跳|防止PX4自动回退被误当成人工恢复；板端外围更严格|
|发送许可|ROS层按核心heartbeat/send发布|还必须显式--enable-control-tx与--sample-verified|板端许可默认关闭，逐周期记录是否具备发送条件|
|姿态输出|VehicleAttitudeSetpoint：q_d，thrust_body.z=-thrust|SET_ATTITUDE_TARGET：q，thrust为正标量，mask=7|协议表达不同，物理语义相同；厂家接收效果未实测|
|位置输出|TrajectorySetpoint：位置/yaw，未用前馈NaN|SET_POSITION_TARGET_LOCAL_NED：位置/yaw，mask=2552|忽略字段的表达不同，均不施加速度/加速度目标|
|Offboard保活|单独OffboardControlMode|持续发送82/84设定值；有效姿态预览可用于预热，不反馈为追踪执行|MAVLink HEARTBEAT是身份维护，不能替代设定值流|
|发布反馈|ROS publish调用后反馈published|执行类整帧非阻塞写出完成后反馈published；预热帧不反馈|均是本地提交，不是飞控执行确认；板端多一层排队/截止检查|
|日志|ROS话题与会话记录|有界异步control.jsonl与配置快照|板端允许丢诊断但计数；日志不用于反馈输入有效性|

板端还会对同步、串口、调度、未发送帧和写盘错误采取停发措施。这些属于真实链路适配，不是另一套跟踪控制算法。两端状态机核心相同，并不表示不同输入时序、配置和传输条件下的飞行轨迹必然一致。

## 等价性证据与限制

`rk3588_onboard/test/test_control.cpp` 将同一组带时间的里程计、实际模式和角度观测同时输入 BoardControl 与直接构造的共享核心，逐周期比较是否发送，以及解码后的姿态四元数、归一化推力、位置、航向和掩码。浮点转换容差为1e-6，覆盖无目标位置保持到有效观测姿态跟踪控制；测试已通过。

这证明所测输入序列下板端封装与共享核心计算一致；不是完整的 ROS executor、DDS、PX4 接收端及动力学对照飞行测试。ROS2 侧另有构建和包回归，用户也报告上一阶段手动仿真初步正常。真实视觉、RK3588 运行、真实飞控接收和飞行效果仍未验收。

操作与配置见[control运行说明](control_runtime.md)，本轮测试证据见[2026-11-20 测试报告](testing/board_test_run_2026-11-20.md)。
