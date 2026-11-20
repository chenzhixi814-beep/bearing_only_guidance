# RK3588 板载运行逻辑树核对与风险评审

- 日期：2026-11-19
- 范围：`rk3588_onboard` 源码、`bearing_only_guidance_core` 共享核心、仿真 `core_nodes` 适配层，以及仓库内保留的历史会话日志。
- 边界：本轮只做只读核对、历史日志复算和合成反例；**没有修改任何程序，没有连接板卡，没有进行新的实机或 SITL 试验**。文中出现的“已确认”只表示与当前源码或已保存日志一致，不表示已经完成飞行验收。

---

## 0. 结论摘要

1. 原 review 第一部分给出的逻辑树方向正确，但需要补充三处关键事实：
   - 仿真侧除了里程计，还依赖 `VehicleControlMode`（实际 armed/offboard）和 `VehicleStatus`（用户 Offboard 意图），二者不能互相替代。
   - 板端 `control` 不是简单“收包—算—发”，它还承担 TIMESYNC 请求/应答、ODOMETRY 消息间隔的查询/临时修改/退出恢复，以及有界异步日志。
   - 板端在同一个 50 Hz 循环里先 `estimator.tick`、再 `guidance.estimate`、最后 `guidance.tick`；但 `guidance.estimate` 只在收到第一条视觉观测后才开始调用，这与仿真“估计器始终发布”并不完全相同。
2. review 列出的三条风险**全部属实**，并且可以用现有日志或合成输入复现：
   - 60 秒禁发会话中 2,246/2,297 条周期记录显示“可以切换 Offboard”，但编码/写出均为 0。
   - `report_control.py` 的四个反例均可复现：禁发下出现 `control_sent`、空向量、退出码 1、`null` 行。
   - `observation_match` 只表示 UDP 收包当下能找到里程计括号，不表示估计器后续产出了有效目标估计；历史会话保存的视觉帧全部是 `flags=0x0E` 的无目标帧。
3. 与仿真逐层对照后，板端还有一组**比日志措辞更靠近飞行安全**的问题，原 review 未覆盖：
   - 时间链或模式链的**单次异常/单次丢帧**就会触发 `fault`，在已发送状态下直接锁存并停发；900 秒历史日志中确实出现过 5 秒和 11 秒的同步失效段。
   - 板端 `control_dry_run.json` / `control_hold_bench.json` 是仿真测试夹具，不是实机标定；相机安装角、悬停推力、PN 增益、加速度上限都与仿真名义配置不同，其中 `tilt_max_deg`/`speed_max` 在 C++ 核心中**并不执行限幅**。
   - 板端只消费 ODOMETRY 的数值，不消费 PX4 的 `xy_valid`/`v_xy_valid`/`heading_good_for_control`；历史 QGC 明确显示这些为 false。
   - 板端视觉适配只信厂家目标有效位，没有独立的视场/角度合理性门控；仿真 `sim_seeker` 有有限视场投影检查。
4. 当前证据能支持的范围是：**通信、时间映射、禁发诊断、串口/编码台架**；不能支持“实机有效目标制导”或“飞行闭环”。在上飞前，至少需要先解决时间链/模式链锁存策略和实机配置标定两件事。

**术语速查**：LOS = 视线（line of sight）；PN = 比例导引；ODOMETRY = MAVLink 331 里程计；TIMESYNC = MAVLink 111 时间同步；TX = 设定值发送；priming = 接管前的姿态/位置预热流；hold = 位置保持；latch = 故障锁存（需人工重新准备）；FOV = 视场。

**本次核对方法**：

1. 逐文件阅读板端、共享核心和仿真适配层源码，按实际调用顺序重建逻辑树；行号均对应当前工作树。
2. 对 `state-match-20261117` 的 60 s/300 s 会话和 `manual-01` 的 900 s 会话做 JSONL 统计：事件类型计数、`control_cycle` 原因分布、`observation_match` 成功/失败、视觉 flags、TIMESYNC 有效性时间段、同步复位事件。
3. 在 `/tmp` 构造最小 `control.jsonl`/`control.resolved.json`，复现 `report_control.py` 的四个反例；未修改仓库内任何程序或配置。
4. 未重新运行构建、CTest、SITL 或实机会话；因此本文的结论是“与当前代码和历史证据一致”，不是“已重新验证”。

---

## 1. 逻辑树：从仿真核心到板端

### 1.1 仿真 SITL 的 LOS 分支

```text
Gazebo 物理
  └─ truth_system.cpp (PostUpdate, 20 ms 仿真截止时间)
       ├─ /clock
       └─ /sim/truth/snapshot  (TruthSnapshot, gazebo_world_ned)
            └─ sim_seeker.py
                 └─ /seeker/observation (BearingObservation, body_guidance_c)
                      q_alpha / q_beta [rad], valid, status, reason

PX4 SITL
  ├─ /fmu/out/vehicle_odometry (VehicleOdometry)
  │    timestamp_sample [us] -> ns；pose/velocity frame 必须为 NED
  ├─ /fmu/out/vehicle_control_mode (VehicleControlMode)
  │    flag_armed / flag_control_offboard_enabled
  └─ /fmu/out/vehicle_status_v4 (VehicleStatus)
       nav_state_user_intention == OFFBOARD

EstimatorNode (20 ms 仿真定时器，单线程 executor)
  ├─ observe(BearingObservation) + odometry
  ├─ LosEstimator::tick(now)
  └─ /sim/guidance/los_estimate (LosEstimate, local_ned)
       stamp / receive_stamp / publish_stamp / velocity_stamp
       los / rate / velocity / valid 位 / status / reason

GuidanceNode (20 ms 仿真定时器，单线程 executor)
  ├─ odometry + VehicleControlMode + VehicleStatus
  ├─ 二选一：LosEstimate（truth=false）或 TruthSnapshot（truth=true）
  ├─ Guidance::estimate/truth -> Guidance::tick(now)
  ├─ if o.heartbeat: /fmu/in/offboard_control_mode
  ├─ if o.send && attitude: /fmu/in/vehicle_attitude_setpoint_v1   (tracking)
  ├─ if o.send && position: /fmu/in/trajectory_setpoint            (holding)
  └─ /sim/guidance/{status, los_ned, los_rate_ned,
                    acceleration_setpoint*, acceleration_command*,
                    constraints}
```

核对要点：

| 项 | 仿真事实 | 备注 |
|---|---|---|
| 估计器输入 | `BearingObservation` 的 `header.stamp`、`q_alpha`、`q_beta`、`valid`、`status`、`run_id`、`epoch` | `sim_seeker.py` 只在有限视场内给出 `valid=true` |
| 估计器输出 | `LosEstimate` 全字段转发，不在 ROS 层重算 | `core_nodes.cpp:57-83` 只做消息转换 |
| 制导模式输入 | 实际 armed/offboard 来自 `VehicleControlMode`；用户意图来自 `VehicleStatus` | 缺任一都会改变故障解锁/接管判断 |
| 控制输出 | 姿态接口用 `VehicleAttitudeSetpoint`；位置保持用 `TrajectorySetpoint` | `thrust_body.z = -thrust`，`yaw_sp_move_rate=0` |
| 时间 | `use_sim_time=True`；PX4 `timestamp_sample * 1000` | 两个 20 ms 定时器都跟仿真时钟 |
| 真值分支 | 只用于隔离对照，不作为 bearing-only（纯方位）的控制输入 | `sim_seeker` 才模拟传感器 |

`sim_seeker` 的有限视场逻辑值得单独强调：它先做相机投影，`visible=false` 时把状态标成 `TARGET_LOST` 并给出 `BEHIND_CAMERA`/`OUTSIDE_IMAGE`，而不是继续输出全空间角度。也就是说，仿真里“目标不可见”是**传感器侧**产生的无效观测，估计器和制导器只负责消费。

### 1.2 板端 `onboard_runtime` 的入口

同一个 `onboard_runtime_aarch64` 提供 9 个入口，不是 9 个程序：

| 入口 | 用途 | 打开串口 | 打开视觉 UDP | 是否可发控制设定值 |
|---|---|---:|---:|---:|
| `mavlink` | 飞控通信检查、消息间隔查询/设置/恢复 | 是 | 否 | 否 |
| `run` | ODOMETRY、TIMESYNC、时间匹配诊断 | 是 | 否 | 否 |
| `vision` | 独立检查 hezi UDP 数据 | 否 | 是 | 否 |
| `control` | 共享估计器 + 制导核心 + 可选视觉 + 可选发送 | 是 | 可选 | 默认否，需 `--enable-control-tx` |
| `replay` | 离线事件回放，运行核心并输出编码诊断 | 否 | 否 | 否（只编码，不写出） |
| `inspect` | 检查原始 MAVLink 文件 | 否 | 否 | 否 |
| `preview` | 跟随增长的原始 MAVLink 文件 | 否 | 否 | 否 |
| `time-inspect` | 离线检查同步/里程计时间记录 | 否 | 否 | 否 |
| `time-preview` | 跟随时间记录文件 | 否 | 否 | 否 |

`run` 只运行 `TimeMatcher`，不会把另一个 `vision` 进程的数据接进算法；`control` 才是完整的在线制导入口。

### 1.3 `control` 的实际数据流

```text
onboard_runtime_aarch64 control resolved.json /dev/ttyS9 seconds baud NEW_SESSION [options]

串口唯一所有者（telemetry_main）
├─ 前 10 s 被动观察；识别 PX4 HEARTBEAT，建立 sys/comp=1 身份
├─ 查询/临时设置 ODOMETRY 间隔（默认 50 ms，可 --odometry-hz=100）
├─ 约 1 Hz 主动 TIMESYNC 请求；同时回复 PX4 的 TIMESYNC 请求
├─ HEARTBEAT -> armed/offboard/hb_
├─ TIMESYNC -> samples/offset/drift/epoch
├─ ODOMETRY(331)
│    ├─ 解码、来源/帧号/坐标系检查
│    ├─ 重复/倒退/reset_counter -> epoch
│    ├─ --sample-verified 语义门槛
│    ├─ TIMESYNC 映射 time_usec -> 板端单调 ns
│    ├─ future/expired/100 ms 检查
│    └─ onboard_sink -> BoardControl::sample()
└─ 退出：恢复消息间隔并 GET 读回；control_stop 记录结果

BoardControl::sample()
├─ 记录 odometry 诊断
├─ sync 无效 -> fault("sync invalid")
├─ epoch 变化 -> fault("odometry continuity changed")
├─ !mapped -> 按 reason 分类 fault（nonadvancing_sample 除外）
└─ state_ / match_states_ / guidance_.odometry() / estimator_.odometry()

可选 VisionUdp（127.0.0.1:12345）
├─ 32 字节 hezi v1：帧头/校验/版本/模式/帧号/capture/result/flags
├─ 帧号递增、采集时间递增、重复/乱序/重启检查
├─ 100 ms 采集年龄、approximate 时间开关、mapping_verified
└─ VisionAdapter -> Observation
     ├─ observation_match（收包当下 StateBuffer 括号诊断）
     └─ BoardControl::observe() -> LosEstimator::observe()

BoardControl::cycle()（20 ms 绝对截止时间，约 50 Hz）
├─ 调度间隔 >100 ms -> fault("control scheduling gap")
├─ 日志写失败 -> fault
├─ 心跳 >1.2 s -> fault("heartbeat stale")
├─ sync 无效 -> fault("sync invalid")
├─ state_ 缺失/未来/超过 100 ms -> fault("odometry stale")
├─ Guidance::mode(hb, armed, offboard)
├─ Guidance::intention(now, enabled_ || offboard_)
├─ Estimate = estimator_.tick(now)
├─ if (has_observation_) Guidance::estimate(estimate)
├─ ControlOutput = guidance_.tick(now)
├─ 记录 control_cycle
├─ output.state=="fault" -> fault()
└─ latest_ = output（send 或可预热 preview）

串口空闲时 take()
├─ 门控：enabled_ && !latched_ && latest_ && sys==system_
├─ 100 ms 有效期检查
├─ 编码 SET_ATTITUDE_TARGET(82) 或 SET_POSITION_TARGET_LOCAL_NED(84)
├─ 记录 control_encoded
└─ 交给串口写出；整帧写完后 sent()

sent()
├─ generation/latch 检查
├─ 写出时已过期 -> fault("sent control expired")
├─ 若 output.send -> Guidance::published()
├─ sent_any_ = true（预热写出也算）
└─ 记录 control_sent、priming_only、ready_for_manual_offboard

ControlLog（有界异步队列）
├─ 只允许写线程碰磁盘；生产者 try-lock，忙则丢弃并计数
├─ 队列 256 条；满则丢弃并计数
└─ control_stop 记录 dropped / contention / queue_full
```

核对要点：

- `control` 模式不写 `rx.bin`、`messages.csv`、`events.log`、`timing.jsonl`；这些在 `onboard_control` 存在时统一指向 `/dev/null`。程序自身写出的正式证据是 `control.resolved.json` 和 `control.jsonl`（`telemetry_internal.h:51-55`）；外部 `.exit`/console 需由操作者另行保存，报告工具依赖 `.exit` 才能给出完整结论。
- `control` 的 `Guidance::intention` 不是 PX4 的用户意图字段，而是“本板允许发送或 PX4 已处于 Offboard”的本地近似（`control_runtime.hpp:230-231`）。这与仿真直接读 `nav_state_user_intention` 不同，文档里不能把两者当成同一个量。
- `BoardControl::observe()` 只检查运行标识和时间契约；角度有限性由视觉适配器和核心 `tick` 继续检查（`control_runtime.hpp:209-214`）。
- `guidance_.estimate()` 在板端只在 `has_observation_` 为真后调用；仿真 `EstimatorNode` 从启动起每个周期都发布估计状态。这会造成“无视觉时”两端状态文字的差异，见 §2.1。

### 1.4 共享核心的状态机

`LosEstimator` 的关键行为：

| 阶段 | 代码行为 | 影响 |
|---|---|---|
| `observe()` | 按 `run_id+epoch` 分段；同段同时间戳去重；时间倒退/换段触发 `reset` | 视觉/里程计连续性变化不会静默拼接 |
| `tick(now)` | 处理 `pending_` 中采样时间 ≤ now 的观测；要求存在 `o.stamp ≤ right_sample ≤ now` 的姿态括号 | 不外推姿态，不向未来借数据 |
| 有效观测 | `update()` 用观测时刻姿态重建 NED 视线；α-β 滤波估计角速率 | 第二帧用差分初始化，之后预测+残差校正 |
| 无效观测 | `!valid` 且 status/reason 属于失视 -> `TARGET_LOST`；其他 -> `INVALID_INPUT` | 失视与坏数据分开 |
| 速度匹配 | 先查最近 ≤ 观测时刻且 ≤100 ms 的速度；若有 `states_` 则用统一状态括号覆盖 | 观测时刻速度缺失会使 `velocity_valid=false` |
| 超时 | 观测、姿态、速度任一超过 100 ms -> `INPUT_TIMEOUT` | 下游会失效/锁存 |

`Guidance` 的关键门控：

| 门控 | 条件 | 结果 |
|---|---|---|
| `engaged` | PX4 报告 armed 且 offboard | 才允许 tracking |
| `ready` | 从首次“无故障 tick”起 >1 s | **只表示预热时间，不表示目标有效** |
| 100 ms | 观测/局部状态/发布间隔 | 超时失效 |
| 1.2 s | 飞控模式时间戳 | 模式过期失效 |
| `loss_timeout` | 最后有效 LOS 距今 ≤ 配置值（板端 3 s，仿真 1 s） | 宽限内重复最后姿态/推力 |
| `allow_unobserved_hold` | 显式 true | 无目标时可位置预热/保持 |
| `locked_` | 已接管后发生 `invalidate` | 只能人工离开 Offboard 后重入 |

`ControlOutput.state` 是诊断字段；真正决定发布的是 `heartbeat`、`interface`、`send`。板端还在这三者之外加了 `enabled_`、`latched_`、`latest_`、`valid_packet` 四层门控。

### 1.5 时间域

| 信号 | 原始时间 | 板端/仿真使用的时间 | 换算 |
|---|---|---|---|
| Gazebo 快照 | 仿真 header stamp | 仿真 ns | 直接使用 |
| PX4 `VehicleOdometry.timestamp_sample` | µs | 仿真 ns | ×1000 |
| PX4 ODOMETRY `time_usec` | PX4 µs | 板端单调 ns | `us×1000 − offset(now)`，offset 由 TIMESYNC 估计 |
| TIMESYNC | PX4 ns / 板端 ns | 板端偏移与漂移 | 假设去/回程对称，offset = tc1 − (ts1 + RTT/2) |
| hezi `capture_ns` / `result_ns` | 同机 CLOCK_MONOTONIC ns | 板端单调 ns | 协议约定同机同轴，板端不额外映射 |
| 板端接收时刻 | `onboard_now_ns()` | CLOCK_MONOTONIC ns | 用于 age、deadline、日志 |
| 仿真 ROS 时间 | `/clock` | 仿真 ns | `use_sim_time=True` |

年龄阈值：观测/姿态/速度/本地状态/控制发布统一 `bog::age = 100 ms`（`math.hpp:64-65`）。板端额外使用：同步 3 s、心跳 1.2 s、串口发送截止 100 ms、视觉采集年龄 100 ms。

### 1.6 坐标系与角度

| 量 | 定义 | 备注 |
|---|---|---|
| N | PX4 局部 NED（北、东、地） | ODOMETRY 要求 pose/velocity frame 均为 LOCAL_NED |
| B | PX4 机体 FRD（前、右、下） | 姿态四元数为 FRD→NED，wxyz |
| C | 制导相机系，`+X_C` 为光轴 | `camera_axes(tilt)` 的行是 C 轴在 B 中的分量 |
| 安装角 | 0° 正上视，+90° 正前视 | 仿真 `camera_up.yaml` 为 10°；板端测试配置为 0° |
| `q_alpha` | `atan2(y_C, hypot(x_C,z_C))` | 相机第二轴方向 |
| `q_beta` | `atan2(-z_C, x_C)` | 相机 XZ 平面内的方向 |
| hezi X/Y | X 水平向右、Y 垂直向上，单位度 | 板端映射 `alpha=+Y`、`beta=-X`，再转 rad |
| 接近速度 | LOS 模式用 `本机速度 · LOS` | 不是目标距离/相对速度；运动目标下是近似 |

必须注意两个易混点：

1. `bearing()` 的返回顺序是 `(beta, alpha)`，而 `los_ned()` 的入参顺序是 `(alpha, beta)`（`math.cpp:48-60`，`guidance_math.py:56-89`）。消息字段名是 `q_alpha/q_beta`，不要按函数返回顺序直接填。
2. `camera_tilt` 同时影响视觉角度重建和姿态对准。板端配置写 0°、仿真写 10° 时，两端的 LOS 不是同一个方向；这不是“同一个核心”就能抵消的差异。

### 1.7 关键常量与默认值

| 项 | 值 | 来源 | 说明 |
|---|---:|---|---|
| 控制周期 | 20 ms / 50 Hz | `BoardControl::period` | 绝对截止时间推进，错过的周期不补发 |
| 核心年龄阈值 | 100 ms | `bog::age` | 观测、姿态、速度、本地状态、发布 |
| 心跳新鲜度 | 1.2 s | `BoardControl::cycle` | PX4 MAVLink 心跳历史约 1 Hz |
| 同步有效 | ≥5 个接受样本且最后响应 <3 s | `timesync.h:25-27` | 复位后需重新积累 5 个样本 |
| TIMESYNC RTT 上限 | 20 ms | `timesync.h:37` | 超过即 reset |
| 同步残差上限 | 5 ms | `timesync.h:49` | 超过即 reset |
| TIMESYNC 请求 | 约 1 Hz | `telemetry_internal.h:211` | 前 10 s 被动观察 |
| ODOMETRY 默认请求 | 20 Hz（50 ms） | `telemetry_internal.h:33` | `--odometry-hz=100` 改为 10 ms |
| 视觉帧率 | 约 50 Hz | hezi v002 实测 | 32 字节 v1 |
| 视觉采集年龄 | ≤100 ms | `vision.hpp:110` | 超过即 `capture_expired` |
| 近似采集时间 | 60 ms（暂行） | v002 `result−capture` | 板端需显式 `allow_approximate_time` |
| 核心 ready | >1 s | `guidance.cpp:287` | 仅预热时间 |
| 目标丢失宽限 | 板端 3 s / 仿真 1 s | 各自 JSON/YAML | 宽限内重复最后姿态/推力 |
| 日志队列 | 256 条 | `control_runtime.hpp:55` | try-lock，忙则丢弃并计数 |
| 报告稳态窗口 | 启动后 20 s | `report_control.py:31` | 排除初始化 |

---

## 2. Review 三条风险的核实与影响

先给出结论表，后文给出代码路径、历史数据和触发条件。

| Review 项 | 真实性 | 主要触发条件 | 实际部署影响 | 本次证据 |
|---|---|---|---|---|
| R1 ready 提示 | 属实 | 目标无效帧持续到达且超过 1 s；操作员按提示切 Offboard | 人因误判；若已解锁，无设定值流 -> PX4 Offboard 丢失保护；任务中止 | 60 s 2,246/2,297；300 s 14,141/14,245；编码/写出 0 |
| R2 报告误判 | 属实 | 禁发下出现写出、空向量、非零退出、`null`/坏行 | 台架验收假通过；崩溃/异常退出被掩盖 | 四个合成反例 |
| R3 匹配语义 | 属实 | 启动括号、目标无效、估计器后续处理 | 把收包匹配误读为有效估计；把启动失败误读为同步故障 | 1,991/1,991 仅收包匹配；2,884 帧全 0x0E；108 丢 |

### 2.1 高：禁发会话出现“可以切换 Offboard”的提示

**原文**：60 秒禁发日志中 2,246 条周期记录提示可切换 Offboard，但设定值编码和完整写出均为 0；板端周期日志直接使用共享核心的 `reason`，没有反映板端实际发送权限。

**核实结果：属实。**

代码路径：

- `Guidance::tick` 在正常路径中先计算 `out.ready = now - since_ > 1 s`，然后无条件写 `out.reason = "ready: switch to Offboard using the mode switch"`（`guidance.cpp:284-291`）。这段发生在“目标丢失/等待”分支之前，`wait`、`input`、`los_valid` 都不参与 `ready` 判定。
- `BoardControl::diagnostic` 直接把 `o.reason` 写进 `control_cycle`，同时另外记录 `send_requested=o.send` 和 `tx_enabled=enabled_`（`control_runtime.hpp:100-106`）。
- `BoardControl::take` 的第一行就是 `if (!enabled_ || latched_ || !latest_ || ...) return 0;`（`control_runtime.hpp:243-245`），所以禁发时根本不会进入编码路径。

历史日志复算：

| 会话 | 周期记录 | `reason` 为 ready | 编码 | 写出 | `send_requested` | `tx_enabled` |
|---|---:|---:|---:|---:|---:|---:|
| `state-match-log-batch-20261117-01`（60 s） | 2,297 | 2,246 | 0 | 0 | 全 false | 全 false |
| `state-match-20261117-01`（300 s） | 14,245 | 14,141 | 0 | 0 | 全 false | 全 false |

为什么会出现 ready：该会话的视觉帧全部是 `flags=0x0E`（bit1 采集时间有效、bit2 近似、bit3 完成时间有效、bit0 目标无效），但适配器仍为每帧构造了 `Observation` 并调用 `observe()`，所以 `has_observation_=true`；估计器返回 `TARGET_LOST`，`Guidance::tick` 把 `wait` 设为失视原因，然后继续走到 `out.ready` 的正常路径。换言之，**“有观测但目标无效”也会显示 ready**；不是“完全没有视觉”才会显示。

触发条件：

- 视觉帧持续到达，但目标无效（待机、失视、厂家目标位为 0）。
- 估计器处于 `TARGET_LOST` 或 `WAITING_ATTITUDE` 等 `wait` 状态。
- 距首次无故障 tick 超过 1 s。
- 板端 `enabled_` 为 false，或 `latest_` 为空、`latched_` 为 true。

实际部署影响：

1. **地面误判**：操作员看到“ready: switch to Offboard”，可能在没有有效目标、甚至禁发的情况下手动切 Offboard。若飞机未解锁，PX4 通常会拒绝模式切换；若已解锁，PX4 进入 Offboard 后收不到设定值流，会按 `COM_OF_LOSS_T`（历史会话记录 1.0 s）和 `COM_OBL_RC_ACT`（记录值 0）触发 Offboard 丢失保护。结果是任务中断，而不是继续追踪。
2. **与发送权限脱节**：`ready` 是共享核心的“预热完成”，不是板端的“允许发送”。板端的真实发送权限由 `enabled_ && !latched_ && latest_` 决定；日志把两者混在同一行，容易让操作员把核心文字当成板端许可。
3. **不是板端独有**：仿真 `GuidanceNode` 也发布 `s.ready = o.ready`；仿真估计器从启动起每 20 ms 发布 `WAITING_ATTITUDE`，所以仿真在没有目标时也可能在 1 s 后显示 ready。板端的 `has_observation_` 在默认 `allow_unobserved_hold=false` 时把“完全无视觉”的情况推迟到第一条观测；但 `allow_unobserved_hold=true` 时，板端没有估计也会进入 `wait` 并显示 ready，且目标无效帧到达后同样会显示。这是共享核心的语义问题，不只是板端日志问题。

结论：review 的严重度判断合理。它不是“会直接发错指令”，而是**人因风险**：提示文字诱导操作员执行一个没有设定值流支撑的模式切换。修复方向应是“板端显示原因”和“核心 ready 语义”分开，而不是只改一句文案。

建议的日志/文档约定（本轮不实施）：

- `control_cycle` 增加独立的 `tx_enabled`、`send_requested`、`core_ready`、`command_present`（或等价字段），并保留共享核心原文为 `core_reason`。
- 板端显示原因至少区分：`tx disabled`、`no valid target`、`waiting for estimator`、`priming`、`ready to send`。
- 操作手册明确：只有 `tx_enabled=true` 且 `send_requested=true` 且存在连续 `control_encoded`/`control_sent`，才讨论“可以切 Offboard”；`ready` 单独出现不构成许可。

### 2.2 高：离线报告可把异常样本判通过

**原文**：内存复现了四个反例——禁发会话出现 `control_sent` 仍给出匹配通过、速度数组为空也能通过插值核对、外部退出码 1 被归为证据不足、日志含 `null` 行直接报错。

**核实结果：四个反例全部属实。** 本次用 `/tmp` 下的合成会话复现，未改仓库文件。

| 反例 | 合成输入 | 报告实际结论 | 期望结论 |
|---|---|---|---|
| A：禁发 + `control_sent` | `enable_control_tx=false`，1 条 `control_sent`，1 条成功匹配 | `时间匹配检查通过；PX4采用待单独核实` | `未通过`（禁发下不应有写出） |
| B：空向量 | `position=[]`、`velocity=[]`，匹配成功 | `时间匹配检查通过；PX4采用待单独核实` | `证据不足` 或 `未通过`（向量维度缺失） |
| C：退出码 1 | `control_stop.result=0`，`.exit=1` | `证据不足` | `未通过`（明确异常退出） |
| D：`null` 行 | `control.jsonl` 含一行 `null` | Python `TypeError`，报告生成失败 | `证据不足`，并指出坏行行号 |

根因（`tools/report_control.py`）：

- 第 22 行只把 `enable_control_tx` 打印出来，**从未参与判定**；第 77 行的 `verdict` 只看 `control_stop`、`.exit`、插值 `errors`、`dropped`、`missing`、`matched`，不看 `control_sent`/`control_encoded`。因此禁发下出现写出不会被判失败。若同时存在一条成功匹配，就会落到“时间匹配检查通过”；若没有任何匹配，则落到“需复核”，仍然不是“未通过”。
- 第 47-48 行 `expected = [a+f*(b-a) for a,b in zip(left[field], right[field])]`；空数组产生空 `expected`，`all(...)` 对空序列为真，`zip(expected, r[field])` 也为空，`good` 保持真。`checked` 仍然加一，于是“空向量”被算作一次通过的重算。
- 第 74 行 `complete = ... exit == '0'`；退出码 1 使 `complete=false`，第 77 行先落到 `'证据不足'`。明确异常退出被当成“缺证据”，而不是失败。
- 第 14 行 `rows = [json.loads(line) for line in source_file]`；`null` 解析为 `None`，第 17 行 `row['type']` 抛 `TypeError`。空行、截断行、缺字段（如缺 `q`、缺 `matched`）也会以异常结束，而不是输出“证据不足 + 原因”。

其他相关弱点：

- `control_sent` 与 `control_encoded` 不做一致性检查；A 反例中“编码 0、写出 1”这种自相矛盾也不报错。
- `control_cycle` 里的 `tx_enabled`/`send_requested` 完全不参与判定；禁发会话即使出现 `send_requested=true`（例如 `allow_unobserved_hold=true` 的位置预热），报告也不会提示“核心请求发送但板端禁发”这一状态。
- `control_stop.result != 0` 与 `.exit` 冲突时没有交叉核对；`control_stop` 缺少 `log_dropped` 时按 0 处理。
- `dropped` 只把结论降为“需复核”，不区分“丢弃的是视觉诊断”还是“丢弃的是 `control_sent`”。因此缺记录既不能证明“没发”，也不能证明“发了但没记”。

实际部署影响：

- 报告目前是**台架验收证据**，不是飞行效果证据。它若把禁发会话判通过，可能让“发送权限配置错误”或“日志自相矛盾”的会话进入下一阶段。
- 退出码 1 被标成“证据不足”会掩盖进程崩溃/异常退出；对验收来说，明确非零退出应该是失败，而不是“再补点证据”。
- 空向量通过会让“解析器/日志格式变化”逃过检查；例如将来字段改名或序列化失败，报告仍可能显示“重算一致”。
- `null`/坏行直接崩溃，意味着日志损坏时无法得到结构化结论，也无法保留“哪一行坏了”的线索。

结论：review 的严重度“高”成立，尤其是当报告被当作禁发验收的单一依据时。修复方向（review 已给出）是合理的：禁发下出现编码/写出、明确非零退出、插值不一致判未通过；缺退出记录、坏行、缺字段判证据不足并给出原因；数值复算前检查维度和有限性。补充建议：把 `tx_enabled`/`send_requested` 纳入判定；对 `control_sent` 与 `control_encoded` 做一致性检查；坏行报告行号并继续处理其余行。

### 2.3 中：`observation_match` 的含义比报告措辞窄

**原文**：`observation_match` 记录的是 UDP 收包当下能否找到里程计样本；估计器后续才处理这条观测，可以继续等待后侧样本，也可以把它作为失视事件处理。历史会话启动 20 秒后匹配 1,991/1,991；保存的 2,884 条视觉帧全部是 `flags=0x0E` 的无目标帧，108 条诊断因锁竞争漏写。

**核实结果：属实，而且“窄”体现在三个层面。**

代码路径：

- `BoardControl::attach_vision` 在 UDP 回调里调用 `match_states_.at(r.observation->stamp, r.observation->receive_stamp)`（`control_runtime.hpp:141-155`）。这里的第二个参数是**收包时刻**，不是估计器处理时刻。
- `StateBuffer::at(stamp, now)` 要求存在 `right.stamp <= now` 的右括号，且左右间隔 ≤100 ms、同 epoch（`math.hpp:41-62`）。所以收包当下没有右样本时，事件记 `matched=false, reason=no_valid_bracket`。
- `LosEstimator::observe` 只是把观测放进 `pending_`；真正处理在后续 `tick(now)`，此时 `now` 可能是 20 ms 之后，`states_.at(o.stamp, now)` 可以使用收包后才到达的里程计样本（`estimator.cpp:169-224`）。
- 即使估计器成功重建 LOS，`Guidance` 还要求 `velocity_valid`、`velocity_stamp <= m->stamp`、`m->stamp - velocity_stamp <= 100 ms`（`guidance.cpp:217-219`）；`observation_match` 不记录这些。

历史数据：

| 会话 | `observation_match` | 成功 | 启动 20 s 后 | 视觉帧（日志中） | flags | 漏写 |
|---|---:|---:|---:|---:|---|---:|
| 60 s `state-match-log-batch-20261117-01` | 2,987 | 2,286 | 1,991/1,991 | 2,884 | 全部 0x0E | 108（contention） |
| 300 s `state-match-20261117-01` | 14,938 | 14,185 | 13,939/13,942（summary） | 14,113 | 全部 0x0E | 837（contention） |

`flags=0x0E` 的含义是：采集时间有效（bit1）、近似（bit2）、算法完成时间有效（bit3）、**目标无效（bit0=0）**。因此这些会话证明的是：

- 视觉 UDP 能持续收到约 50 Hz 的 32 字节帧；
- 收包当下的时间括号大多能建立；
- 插值重算与原始 ODOMETRY 一致；
- **没有证明**目标有效、估计器输出 `OK`、`velocity_valid`、制导产生姿态指令，更没有证明 PX4 采用。

反过来，启动阶段的 `no_valid_bracket` 也不等于估计器最终失败：它可能只是收包时右样本还没到，估计器在后续 tick 里匹配成功。报告如果只读 `observation_match`，会把“收包时未匹配”误读成“估计失败”，或把“收包时匹配”误读成“估计有效”。

实际部署影响：

- 操作员/验收人员可能把 `1,991/1,991` 读成“视觉已就绪”，但该会话的每一帧都是无目标帧；这是最危险的误读。
- 60 s 会话启动阶段的 701 次 `no_valid_bracket` 可能被误读为同步故障；实际是时间括号/初始化问题，估计器可能随后成功。
- 报告没有列出估计器状态分布（`OK/TARGET_LOST/WAITING_*`）、观测时间、`velocity_valid`，所以无法回答“有效目标估计走到哪一步”。

结论：review 的“中”合理；如果报告被用作视觉验收，应该升为“高”。建议保留 `observation_match`，但增加 `phase=udp_receive`、`target_valid`、`estimator_status`、`observation_stamp`、`estimate_publish_stamp`、`velocity_valid`，并在报告中同时列出“收包匹配”和“周期估计状态”，不要把两者合并成一个“匹配通过”。

### 2.4 不应被误解为“问题”的设计

以下部分是现有实现中合理、且不应在修正提示/报告时被误删的：

- **禁发时 0 编码/写出是代码结构保证**：`take()` 在 `!enabled_` 时直接返回，不会进入编码；这比“靠日志计数推断没发”更强。
- **发送门控是分层的**：`enabled_`（命令行）、`latched_`（故障）、`latest_`（本周期输出）、`valid_packet`（在途帧）、`sent`（整帧写完）分别把关；这不是重复检查，而是不同故障域的隔离。
- **整帧写出后才 `published`**：部分写出的帧不会被当作执行反馈；100 ms 截止和 generation 检查避免旧帧继续生效。
- **故障锁存 + SIGUSR1 + 新鲜非 Offboard 心跳**：比“心跳回到非 Offboard 就自动恢复”更安全，能区分人工切换和飞控自动回退。
- **有界异步日志 + 丢弃计数**：控制线程不等磁盘，方向正确；问题只是证据完整性，不是控制实时性。
- **共享核心是真共享**：板端没有复制 LOS/PN/状态机；`test_control.cpp` 对同一输入序列做了逐周期对照。两端差异主要在外围，不是算法副本。
- **不发送解锁/模式切换命令**：板端只发设定值和身份/同步消息，符合“人工接管”的安全边界。

这些设计应在后续修改中保留；本文的风险项针对的是**语义、标定和单点故障策略**，不是要把保守门控拆掉。

---

## 3. 与仿真逻辑对照后的独立发现

### 3.1 两端差异总表

| 环节 | 仿真 | 板端 `control` | 影响 |
|---|---|---|---|
| 估计/制导调度 | 两个 20 ms ROS 定时器，经 DDS 传 `LosEstimate` | 单线程 20 ms 绝对截止，同一循环内先估计后制导 | 板端估计到制导的延迟更小、顺序确定；仿真受 executor/DDS 影响 |
| 观测输入 | `sim_seeker` 有限视场投影，`valid` 由投影决定 | 厂家 `flags.bit0` 决定，板端无独立视场检查 | 板端可能接受厂家误检/视场外目标 |
| 里程计 | `VehicleOdometry`，`timestamp_sample*1000`，最高约 100 Hz | MAVLink `ODOMETRY(331)`，TIMESYNC 映射，默认 20 Hz 可请求 100 Hz | 频率、延迟、丢帧语义不同 |
| 模式 | `VehicleControlMode`（实际）+ `VehicleStatus`（用户意图） | 1 Hz MAVLink `HEARTBEAT` 的 `base_mode/custom_mode` | 板端模式更新慢，且没有真实用户意图字段 |
| 时间 | 仿真时钟，两端同一 `/clock` | 板端 `CLOCK_MONOTONIC` + TIMESYNC | 不能直接跨端传原始时间戳 |
| 配置 | `guidance.yaml`/`camera_up.yaml`：tilt 10°、gain 6、closing 100、timeout 1 s | `control_dry_run.json`：tilt 0°、gain 3、closing 30、timeout 3 s | **不是同一组参数**，不能把两端结果直接配对 |
| 输出 | `VehicleAttitudeSetpoint` / `TrajectorySetpoint` | MAVLink 82 / 84 | 物理语义相同，协议表达不同 |
| 保活 | 每周期 `OffboardControlMode` + 设定值 | 持续 82/84；无 OffboardControlMode | MAVLink Offboard 用设定值流保活 |
| 真值 | 可选 `truth=true` | 明确拒绝 `truth=true` | 板端只能走 LOS |
| 故障恢复 | 共享核心按实际退出/用户意图解锁 | 额外要求 SIGUSR1 + 新鲜非 Offboard 心跳 | 板端更严格 |
| 日志 | ROS 话题/会话记录 | 有界异步 `control.jsonl`，允许丢弃并计数 | 板端证据可能不完整 |

### 3.2 F1（高）：时间链/模式链的单次异常会直接锁存停发

这是原 review 未覆盖、但对实机影响最大的问题。

代码事实：

- `onboard_sync_valid` 要求至少 5 个接受样本，且最后响应距今 <3 s（`timesync.h:25-27`）。
- `onboard_sync_reply` 在 RTT >20 ms、预测残差 >5 ms、远端时间倒退、距上次响应 ≥3 s 时调用 `onboard_sync_reset`，把 `samples` 清零并 `epoch++`（`timesync.h:30-65`）。
- `BoardControl::sample` 对每条 ODOMETRY 先检查 `onboard_sync_valid`；无效就 `fault("sync invalid")`（`control_runtime.hpp:197-199`）。
- `BoardControl::cycle` 每个周期再检查一次 sync；无效同样 `fault("sync invalid")`（`control_runtime.hpp:225`）。
- `onboard_sync_reset` 同时 `epoch++`；同步恢复后的第一条 ODOMETRY 会因 epoch 变化再触发 `fault("odometry continuity changed")`（`control_runtime.hpp:198`），即使 sync 已重新有效。
- `fault` 在 `sent_any_` 或 `armed_ && offboard_` 为真时置 `latched_=true`（`control_runtime.hpp:161-170`）。`sent_any_` 在任意完整写出后为真，包括 `priming_only` 的预热写出（`control_runtime.hpp:262-273`）。

历史证据（`artifacts/verification/manual-01`，900 s `run` 会话）：

- 89,379 条 ODOMETRY 中 86,495 条 `sync_valid=true`，2,884 条 false；以首条 ODOMETRY 为 0 点，启动后有两段明显失效：
  - 394.45–399.44 s（约 5.0 s）
  - 773.91–784.89 s（约 11.0 s）
- `events.log` 显示 TIMESYNC 复位事件：例如单调时间 562.113 s 的响应 RTT=16.57 ms，offset 相对上次变化约 −5.05 ms，随后 `sync` 被 reset（epoch 14→15，samples 1）；该门槛是“预测残差 5 ms”，不是 RTT 20 ms。随后需要 5 个样本才恢复，期间同步一直无效。941.5–947.5 s 还出现连续多次复位（RTT 约 13–16 ms），与更长的 11 s 失效段时间吻合。
- 同一份 900 s 会话的 TIMESYNC 响应全部被“接受”（889/889），RTT 最大值 16.57 ms，未超过 20 ms；失效来自 5 ms 残差门槛，而不是“响应没收到”。

实际影响：

- 在 `control` 中，同步失效的每一帧 ODOMETRY 都会调用 `fault`；第一次就会锁存（如果已经发过任何设定值）。板端随即停发，PX4 按 Offboard 丢失保护动作。
- 这不是“发错指令”，而是**受控中止**；但在飞行中意味着任务失败，且恢复需要人工离开 Offboard + `SIGUSR1` + 重新预热，不能自动恢复。
- 60 秒 100% 覆盖不能外推到 15 分钟；900 秒日志已经出现 5 s/11 s 的失效段。review 的 R3 提到“B02 同时展示同步有效率”，这是必要的。

建议（文档/策略层面，本轮不改程序）：

- 明确区分“时钟质量下降”与“控制必须锁存”：短暂失效是否应该先停发、保持最后指令、还是立即锁存，需要单独的安全论证。
- 在飞行前用长时间日志统计同步复位频率、RTT 分布和失效段长度，而不是只看 60 秒。
- 若保留“sync 无效即故障”，应把 5 样本/3 s/5 ms 门槛和恢复时间写进操作手册，并规定飞行中失效的处置。

### 3.3 F2（高/中）：单条异常 ODOMETRY 也会触发故障

代码事实（`odometry.h:26-60`，`control_runtime.hpp:200-203`）：

- `onboard_odometry_update_checked` 会对以下情况返回非 `ready`：`sample_semantics_unverified`、`unsupported_frame`、`invalid_quaternion`、`invalid_velocity`（仅诊断模式）、`sync_invalid`、`future_sample`、`nonadvancing_sample`、`sample_expired`。
- `BoardControl::sample` 对 `!mapped` 且 `reason != "nonadvancing_sample"` 的情况调用 `fault(reason)`；只有 `nonadvancing_sample` 被容忍。
- 也就是说，`future_sample`、`sample_expired`、`unsupported_frame`、`invalid_quaternion` 这些**单帧**异常，都会清空 `state_`/`match_states_` 并使核心失效；如果已经发送过，直接锁存。

历史证据：

- `state-match-20261117-01`（300 s）出现 1 条 `future_sample`；同一会话另有约第 275 秒后的 3 次 `no_valid_bracket`。两者在时间上并不相邻，不能断言 3 次无括号是这条 future sample 直接造成，但都说明单帧时间异常会改变后续匹配状态。
- 另一份 B02 900 s 报告记录 19 条 `future_sample`（`docs/testing/README.md` 的稳定性报告摘要）；manual-01 的 900 s 日志中没有 future sample，但有 23 次 `reset_counter` 变化。
- `future_sample` 的机制是 TIMESYNC 映射后的采样时刻略晚于板端接收时刻；RTT/2 对称假设的误差、串口调度抖动都可能造成。

实际影响：

- 100 Hz ODOMETRY 下相邻样本只有 10 ms；核心本来可以容忍 100 ms 的里程计缺口。用“单帧异常=故障锁存”处理，会把一个本可跳过的样本升级为任务中止。
- `sample_expired` 也可能由一次调度停顿（例如日志/磁盘/CPU 抖动）造成；同样会锁存。
- 反过来，`unsupported_frame`/`invalid_quaternion` 可能表示真实的坐标/数据问题，直接锁存是保守的；需要区分“可跳过的单帧”与“连续性/语义破坏”。

建议：为每类 reason 定义“跳过该帧并记录”还是“故障锁存”的策略；至少把 `future_sample`、`sample_expired` 与 `unsupported_frame`、`invalid_quaternion` 分开论证。本轮只记录，不改代码。

### 3.4 F3（高/中）：PX4 本地位置/速度有效性没有被消费

代码事实：

- `onboard_odometry_update_checked` 只检查坐标系、四元数模长、数值有限性、时间；`require_velocity` 在 `control` 中为 false（`telemetry_internal.h:147`，`odometry.h:61-66`）。
- `BoardControl::sample` 把 `v.x/y/z`、`v.vx/vy/vz` 直接构造成 `OdometryState`；`Guidance::odometry` 只用 `allFinite()` 判断位置/速度可用（`guidance.cpp:59-77`）。
- 板端没有读取 PX4 的 `xy_valid`、`v_xy_valid`、`z_valid`、`heading_good_for_control` 等有效性位；MAVLink ODOMETRY 本身也不携带这些位。

历史证据（`artifacts/verification/state-match-20261117/summary.md`）：

- 用户 QGC 输出：`xy_valid=false`、`v_xy_valid=false`、`heading_good_for_control=false`，`z_valid=true`，未解锁，`pre_flight_checks_pass=false`。
- 同一会话的 ODOMETRY 仍有有限的 x/y/z、vx/vy/vz 数值；板端 `ready` 判定只看时间和数值，不看 PX4 的有效性。

实际影响：

- 对 PN tracking：`Guidance` 要求 `local->velocity.allFinite()`；如果 PX4 速度无效但数值有限，核心无法区分，可能用不可信速度计算接近速度/前向加速度。
- 对位置保持：`control_hold_bench.json` 打开 `allow_unobserved_hold=true`；只要位置数值有限，板端就可能锁存当前位置并发送位置设定值。PX4 可能因 `xy_valid=false` 拒绝/忽略，或在模式切换后表现不符合预期。
- review 的 R3 已经指出“有效目标估计仍缺实机证据”；这里补充的是“即使没有目标，位置保持也缺 PX4 有效性证据”。

建议：在实机位置保持/Offboard 前，必须找到可核实的 PX4 有效性来源（例如 `ESTIMATOR_STATUS`、`SYS_STATUS` 健康位或 QGC 同口径检查），并把“数值有限”与“PX4 认为可用于控制”分开写入验收条件。不要把 `control_hold_bench.json` 当成飞行配置。

### 3.5 F4（中高）：视觉没有独立的视场/角度合理性门控

仿真做法（`sim_seeker.py:16-42`）：

- 用相机模型把目标投影到图像；
- `visible=false` 时输出 `TARGET_LOST` + `OUTSIDE_IMAGE`/`BEHIND_CAMERA`；
- `margin_ok=false` 仍标 `VALID` 但 reason 为 `MARGIN_VIOLATION`，由上层决定是否使用。

板端做法（`vision.hpp:94-123`）：

- 只检查 32 字节协议、校验、版本、模式、帧号、采集/完成时间、`flags.bit0`（目标有效）、`mapping_verified`、角度单位/轴向映射；
- 不检查 `alpha/beta` 是否落在任何物理视场内，也不检查角度幅值上限；
- `VisionFrame::decode` 把 int16 X/Y 除以 100 再转 deg/rad；int16 满量程约 ±327.67°，转成 rad 后仍是有限值，核心 `los_ned` 会照常计算。

实际影响：

- 厂家误检/视场外目标只要把 `flags.bit0` 置 1，板端就会把它当成有效观测；核心没有独立信息判断“这个角度不可能”。
- 如果视觉映射（X/Y 轴、符号、安装角）有误，板端也不会发现；它只会在飞行中表现为持续偏差。
- 仿真有有限视场和投影检查，板端没有；这是两端“同一个核心”不能弥补的传感器层差异。

建议：至少增加可配置的角度/视场合理性检查（例如最大 |alpha|、|beta|，或按厂家 FOV 参数），并把“厂家目标位”与“板端合理性检查”分别记录。真实目标验收前，不要用待机数据推断有效目标行为。

### 3.6 F5（中）：视觉模式/帧号重启后可能永久拒收

代码事实（`vision.hpp:94-123`）：

- 首次接受一帧后 `mode_` 固定；之后 `f.mode != *mode_` 一律 `video_mode_changed`，不会自动切到新模式，也不会自动递增 epoch。
- `frame_id` 的 `uint32` 差值 ≥ 0x80000000 判 `out_of_order_or_restart`；`capture_ns <= last_->capture_ns` 判 `nonadvancing_capture`。
- 只有 `VisionUdp::reset()`（板端重新准备时调用）或进程重启才会清空 `last_/mode_/epoch_`。

触发条件：

- hezi 开始/停止录像导致视频模式变化；
- hezi 进程重启，`frame_id` 从 0 重新开始；
- 相机切换分辨率/模式；
- 视觉配置 `video_mode` 与实际不一致。

实际影响：

- 上述任一情况发生后，板端会持续拒收所有后续帧；估计器在 100 ms 后进入 `INPUT_TIMEOUT`，`Guidance` 失效/锁存；需要人工重新准备或重启进程。
- 代码的保守拒绝本身是合理的（不混用旧相机历史），但缺少“新段自动隔离并恢复”的路径；核心已经支持 `run_id+epoch` 分段，适配器却没有利用它。

建议：文档明确“模式/帧号重启 = 视觉中断，需要人工恢复”；后续可考虑在新模式/新帧号段到达时递增 epoch 并重建观测，而不是永久拒收。本轮不改代码。

### 3.7 F6（高，配置层）：板端配置是仿真测试夹具，不是实机标定

对照：

| 参数 | 仿真 `guidance.yaml`/`camera_up.yaml`/`custom_drone.yaml` | 板端 `control_dry_run.json` | 影响 |
|---|---:|---:|---|
| `camera_tilt` | 10° | 0° | LOS 重建/姿态对准偏差约 10° |
| PN `gain` | 6.0 | 3.0 | 横向加速度减半 |
| `closing_speed` | 100 m/s | 30 m/s | 前向期望不同 |
| `closing_speed_gain` | 3.0 | 1.0 | 速度误差响应不同 |
| `forward_accel_min` | 5.0 | 2.0 | 启动预留不同 |
| `target_loss_hold_timeout_s` | 1.0 | 3.0 | 失视后重复旧指令的时间更长 |
| `hover_thrust` | 1/6 ≈ 0.1667（`thrust_to_weight=6`） | 0.1667 | 实机悬停推力未知；需与 PX4 `MPC_THR_HOVER` 配对 |
| `accel_max` | 60 m/s² | 60 m/s² | 约 6 g 的净加速度预算 |
| `tilt_max_deg` | 82° | 82° | **C++ 核心不执行倾角限幅** |
| `speed_max` | 60 m/s | 60 m/s | **C++ 核心不执行速度限幅** |

关键事实：

- `runtime::config` 对 `speed_max`/`tilt_max_deg` 只做合法性检查，注释明确“算法并不据此执行速度或倾角限幅”（`json_runtime.hpp:85-88`）。
- `convert_acceleration` 只裁剪推力，不限制倾角；`apply_attitude_guidance` 也只处理姿态对准和推力上限（`math.cpp:236-305`、`335-402`）。
- 仿真 launch 会把 `hover_thrust` 同步写到 PX4 的 `MPC_THR_HOVER`（`sitl.launch.py:305`），板端没有这一步；实机 PX4 的 `MPC_THR_HOVER` 与核心配置如果不一致，归一化推力会按错误比例解释。

实际影响：

- 直接把 `control_dry_run.json`/`control_hold_bench.json` 用于实机，等于用仿真小飞机的 1/6 悬停推力和 6 g 加速度预算去控制未知机体；轻则推力不足/过冲，重则失控。
- `tilt_max_deg=82` 会给操作员“有倾角保护”的错觉；实际上核心可以指令接近 90° 的姿态（只受推力裁剪和加速度预算间接约束）。
- 相机安装角 0° vs 10° 的差异会直接进入 LOS 重建；即使用同一个核心，两端的“视线”也不是同一条。

建议：上飞前必须用实测质量、推力/重量比、悬停推力、相机安装角生成专用 `resolved.json`，并与 PX4 的 `MPC_THR_HOVER`、`MPC_TILTMAX_AIR` 等参数配对；不要把仓库里的 dry/bench JSON 当作实机标定。文档应明确 `tilt_max_deg`/`speed_max` 当前只是兼容字段。

### 3.8 F7（中）：默认 20 Hz ODOMETRY 与 100 ms 匹配窗口偏紧

代码事实：

- `telemetry_main` 的 `odometry_interval_us` 默认 50000（20 Hz）；`--odometry-hz=100` 改为 10000（10 ms）（`telemetry_internal.h:33,41`）。
- 视觉约 50 Hz；核心 `age=100 ms`。
- 估计器要求观测时刻有姿态/速度括号；20 Hz 下相邻样本 50 ms，观测若刚落在样本之后，右括号要等 50 ms；丢一帧就是 100 ms，刚好卡在 `age` 边界。
- `Guidance` 还要求 `m->stamp - m->velocity_stamp <= 100 ms`；20 Hz 下速度样本与观测时刻的偏差更大。

实际影响：

- 默认 20 Hz 时，一帧 ODOMETRY 丢失就可能让某条观测超时/速度无效；表现为 `observation_match` 失败、估计器 `INPUT_TIMEOUT`、`Guidance` 失效/保持。
- 历史 300 s/60 s 会话都显式用了 `--odometry-hz=100`；如果正式飞行忘了这个选项，行为会明显变差。
- 这不是“核心算法错”，而是运行配置与 100 ms 契约的匹配问题。

建议：把 100 Hz ODOMETRY 写进飞行前检查单；报告同时给出实际 ODOMETRY 接收频率、样本年龄和 `ready` 比例，而不是只看命令里的目标值。

### 3.9 F8（中）：日志漏写使“计数”只能作为下界

代码事实：

- `ControlLog::put` 使用 `try_to_lock`；拿不到锁就 `dropped_contention++`；队列满就 `dropped_queue_full++`（`control_runtime.hpp:51-57`）。
- `control_encoded`、`control_sent`、`control_cycle`、`control_fault` 都走同一个队列；没有优先级，也没有“控制关键记录不丢”的保证。
- `control_stop` 只给总丢弃数和两个分类，不告诉哪些类型被丢。

历史数据：

- 60 s：108 条 contention，queue_full 0；
- 300 s：837 条 contention，queue_full 0；
- B02 900 s：视觉诊断丢弃 115/75 条（不同会话）。

实际影响：

- 对禁发会话，“0 条 `control_encoded`/`control_sent`”是**代码结构保证**（`take()` 在 `!enabled_` 时直接返回），不是仅凭日志推断；这一点比 report 的措辞更可靠。
- 对启用会话，缺少 `control_sent` 可能是“没发”，也可能是“发了但日志被丢”；不能只用计数证明“未发送”。
- `control_fault` 也可能被丢；故障原因可能只剩周期日志里的 `state/reason`。
- 报告把 `dropped` 只降为“需复核”，不区分丢弃类型；这对验收是合理的保守，但不能支撑“逐帧完整”的结论。

建议：在 `control_stop` 之外，周期记录里带一个单调递增的 `encoded_count`/`sent_count`（或等价摘要），这样即使个别行丢失，也能用末值判断总量；报告应把 `log_dropped` 与计数一起解释。本轮不改代码。

### 3.10 F9（中）：`ready_for_manual_offboard` 与 priming 的语义容易被误读

代码事实（`control_runtime.hpp:262-273`）：

- `sent()` 对任何完整写出的控制帧都设置 `sent_any_=true`，包括 `o.send=false` 的 `priming_only` 帧；
- `first_sent_`/`last_sent_` 也按所有写出更新；
- `ready_for_manual_offboard` 的条件是“连续写出超过 1 s”，不要求 `output.send`、不要求目标有效、不要求核心 `ready`。

实际影响：

- 在启用发送、目标有效但尚未 engaged 的台架上，预热姿态流会让 `ready_for_manual_offboard=true`；这表示“链路连续写出”，不表示“核心已给出可执行的追踪指令”。
- 如果目标随后丢失，预热流可能停止；操作员若只看这个字段切 Offboard，仍可能遇到无设定值流。
- 它与 R1 的 `ready` 文案是两个不同的“ready”，但都容易被读成“可以切”。

建议：文档把 `priming_only`、`send_requested`、`core_ready`、`ready_for_manual_offboard` 四个概念分开解释；不要把任何一个单独当作飞行许可。

### 3.11 F10（中）：共享核心的 `ready` 语义在仿真同样存在

- `Guidance::tick` 的 `out.ready` 在 `wait` 分支之前计算；仿真 `GuidanceNode` 把 `s.ready=o.ready` 发布到 `/sim/guidance/status`。
- 仿真 `EstimatorNode` 从启动起每 20 ms 发布 `WAITING_ATTITUDE`；`Guidance` 把它当作 `wait`，于是**没有任何目标观测**时也可能在 1 s 后显示 ready。
- 板端在默认 `allow_unobserved_hold=false` 时，因为 `has_observation_` 门控，完全无视觉时不会走这条路径；但 `allow_unobserved_hold=true` 时没有估计也会进入 `wait`，目标无效帧到达后也同样会走。

结论：这是共享核心的状态语义问题，不是板端日志独有的 bug。只改板端文案可以降低板端误读，但仿真状态和任何复用 `Guidance::tick` 的消费者仍会看到同样的 `ready`。如果未来要统一语义，应在核心层把 `ready` 拆成“心跳预热完成”和“存在可执行目标”两个量，或在文档中明确 `ready` 只表示前者。

### 3.12 其他较小的问题

| 项 | 事实 | 影响/建议 |
|---|---|---|
| `intention` 近似 | 板端 `Guidance::intention(now, enabled_ 或 offboard_)`，不是 PX4 用户意图 | 核心故障锁存的自动解除条件与仿真不同；文档不要混用“用户意图”一词 |
| `mode()` 时间戳 | 板端用 HEARTBEAT 接收时间，且每周期重复 push 同一时间戳 | 目前不触发时间倒退；但 `modes_` 会被同一 stamp 填满 10 条，语义上不如“仅在心跳到达时 push”清晰 |
| 心跳 1 Hz / 1.2 s 门槛 | 历史 `flight_mode` 记录约 1 Hz；丢 1 帧就是 2 s 间隔 | 见 F11；与 F1 同类的单点故障，上飞前需评估是否放宽或改用更高频模式源 |
| 视觉 60 ms 近似时间 | v002 `result−capture` 固定 60 ms，flag bit2 标记近似 | 真实曝光时刻未验收；旋转时姿态匹配误差会进入 LOS；不要把它当曝光精度 |
| 杠杆臂 | 仿真相机有 `position_flu_m`/投影；板端只有角度 | 纯方位方向本身不受平移影响，但旋转+杠杆臂会带来小的 LOS 率差异；当前量级小，记录即可 |
| 视觉 `frame_id` 未传入核心 | `core_adapter.hpp` 注释明确当前不传 | 核心用 `run_id+epoch` 分段；诊断时不能靠核心字段还原帧号 |
| `quality` 未用作门槛 | ODOMETRY `quality=0` 仍被接受 | 与 PX4 有效性位缺失同类；不要把 quality 当有效性 |
| MAVLink `time_boot_ms` | 板端用 CLOCK_MONOTONIC ms 填入 82/84 的时间字段，不是 PX4 boot time | PX4 是否用该字段做时效检查未核实；台架需看 PX4 是否接受/采用，不能只看本地写出成功 |

---

## 4. 风险矩阵与部署门槛

| ID | 风险 | 严重度 | 触发条件 | 实际后果 | 证据 | 是否阻断上飞 |
|---|---|---|---|---|---|---|
| R1 | 禁发/失视时显示“可切 Offboard” | 高（人因） | 目标无效帧持续到达，>1 s | 操作员误切模式；无设定值流 -> PX4 Offboard 丢失保护 | 60 s 2,246/2,297；300 s 14,141/14,245；0 编码/写出 | 是（需改提示/手册） |
| R2 | 报告误判 | 高（验收） | 禁发出现写出、空向量、退出 1、坏行 | 台架验收假通过/崩溃 | 四个合成反例 | 是（验收门槛） |
| R3 | `observation_match` 语义窄 | 中（证据） | 启动括号、目标无效、估计器后续处理 | 把“收包匹配”误读为“有效估计” | 1,991/1,991；2,884 帧全 0x0E；108 丢 | 是（报告口径） |
| F1 | 同步复位/失效即锁存 | 高（飞行） | RTT/残差超门槛、3 s 无响应、5 样本未积累 | 停发、Offboard 丢失保护、任务中止 | 900 s 5 s/11 s 失效段；RTT 16.57 ms 复位 | 是（策略/验证） |
| F2 | 单帧异常 ODOMETRY 即锁存 | 高/中 | `future_sample`、`sample_expired`、`unsupported_frame`、`invalid_quaternion` | 同上 | 300 s 1 次 future；另一 B02 19 次 future | 是（策略/验证） |
| F3 | PX4 有效性位未消费 | 高（位置保持） | `xy_valid=false` 但数值有限 | 位置保持/预发送使用不可信位置 | QGC 三项 false；ODOMETRY 数值有限 | 是（位置保持） |
| F4 | 视觉无视场/角度门控 | 中高 | 厂家误检、视场外目标、映射错误 | 追踪虚假视线 | 仿真有投影检查；板端只信 bit0 | 是（有效目标验收） |
| F5 | 视觉模式/帧号重启永久拒收 | 中 | 录像模式变化、hezi 重启、帧号回绕 | 视觉中断、估计超时、故障 | `vision.hpp:104-115`；仅 rearm reset | 是（可用性） |
| F6 | 配置未标定/限幅未执行 | 高（配置） | 直接用 dry/bench JSON；tilt/speed 误信 | 推力/姿态/加速度不匹配；无倾角保护 | 两端口径差异；`json_runtime.hpp:85-88` | 是（必须专用配置） |
| F7 | 20 Hz ODOMETRY 偏紧 | 中 | 默认 20 Hz，丢 1 帧 | 观测超时/速度无效/故障 | 默认 50 ms；历史测试用 100 Hz | 是（飞行检查单） |
| F8 | 日志漏写 | 中（证据） | 高负载、锁竞争 | 计数只是下界；故障/发送证据可缺 | 108/837 contention | 否（但影响验收） |
| F9 | `ready_for_manual_offboard` 语义 | 中（人因） | 预热写出 >1 s | 误读为可执行追踪 | `sent()` 对所有写出生效 | 是（手册） |
| F10 | 共享核心 `ready` 语义 | 中（人因） | 无目标/失视时 >1 s | 两端都可能误报可切模式 | `guidance.cpp:284-291`；sim status | 是（手册/核心语义） |
| F11 | 心跳 1 Hz / 1.2 s | 中高 | 丢 1 帧心跳（2 s 间隔） | 模式过期、锁存停发 | `flight_mode` 约 1 Hz；启动 heartbeat stale | 是（策略/验证） |

### 4.1 上飞前必须满足的条件（按优先级）

review 提出的顺序（先修板端提示/报告判定，再标清数据走到哪一步，最后回归并更新手册）适合作为**离线与台架阶段**的完善路径；它主要解决“证据怎么读”的问题，不覆盖时间链/模式链锁存、实机配置标定、PX4 有效性等飞行层门槛，因此不能单独作为上飞计划。

1. **时间链/模式链策略**：明确 sync 失效、`future_sample`、单帧过期、心跳丢失时是“停发保持”“跳过并继续”还是“锁存中止”；用 900 s 以上日志统计触发频率；确保不会因为一次约 16 ms RTT 伴随 5 ms 残差的抖动就中止任务。
2. **专用实机配置**：实测相机安装角、质量/推力/重量比、悬停推力、PX4 `MPC_THR_HOVER`；生成独立 `resolved.json`；确认 `accel_max`/`closing_speed` 与机体能力匹配；不要使用 `control_dry_run.json`/`control_hold_bench.json`。
3. **PX4 有效性**：位置保持前确认 PX4 的 `xy_valid`/`v_xy_valid`/heading 可用；找到板端可读的有效性来源，或明确禁止在无该证据时使用位置保持。
4. **视觉门控**：增加/确认角度与视场合理性检查；用真实有效目标验证 `flags.bit0`、角度符号、安装角、60 ms 时间；确认模式/帧号重启的恢复流程。
5. **ODOMETRY 100 Hz**：飞行检查单强制 `--odometry-hz=100`；报告实际接收频率和样本年龄。
6. **验收报告**：先修 `report_control.py` 的判定（本轮不改代码，但验收前必须）；用 §2.2 的四个反例做负向测试。
7. **证据完整性**：接受日志漏写；用 `control_stop` 计数、周期计数和外部 `.exit` 交叉核对，不宣称逐帧完整。

### 4.2 建议的验收用例（在 review 第 3 部分基础上补充）

| 用例 | 输入/操作 | 期望 |
|---|---|---|
| 禁发 + 目标无效 | `--vision-config`，不带 `--enable-control-tx` | `tx_enabled=false`；`send_requested=false`；0 编码/写出；周期原因明确显示“发送禁用/无有效目标”，不出现可切 Offboard 的诱导文字 |
| 禁发 + 核心请求发送 | `allow_unobserved_hold=true`，禁发 | 周期记录可见 `send_requested=true` 但 `tx_enabled=false`；报告不得判通过 |
| 晚到右样本 | 构造观测在收包时无右括号、后续 ODOMETRY 到达 | `observation_match` 记 `no_valid_bracket`；估计器后续能 `OK`；报告分别列出 |
| 目标失视帧 | `flags.bit0=0`，其余有效 | 估计器 `TARGET_LOST`；宽限内重复旧指令；超时后位置保持/故障；不伪造角度 |
| 跨 epoch/同步复位 | 构造 TIMESYNC reset、reset_counter 变化 | 观测/状态缓存清空；不跨段插值；故障/恢复行为符合策略 |
| 单帧异常 | `future_sample`、`sample_expired`、坏四元数 | 明确记录“跳过”或“锁存”；不出现未记录的静默恢复 |
| 视觉模式变化/帧号重启 | 切换 `video_mode`、重置 frame_id | 按文档进入中断/重新准备；不混用旧段 |
| 禁发出现 `control_sent` | 合成日志 | 报告判 `未通过`，不是“通过/需复核” |
| 空向量/缺字段/坏行 | 合成日志 | 报告判 `证据不足` 并给原因/行号，不崩溃 |
| 退出码非零 | `.exit=1` | 报告判 `未通过` |
| 配置配对 | 仿真/板端各一份 resolved 配置 | 报告/记录并排显示 tilt、gain、closing、hover、timeout、accel_max；不一致必须显式提示 |

### 4.3 文档更新清单（后续实施时）

- `docs/control_runtime.md`：补充 `ready` 的真实语义、`tx_enabled`/`send_requested`/`core_ready` 的区别、时间链/心跳失效的处置。
- `docs/testing/state_match_and_offboard.md`：明确 `observation_match` 是收包阶段诊断；报告必须同时看估计器状态和 `target_valid`。
- `docs/testing/log_reference.md`：增加 `control_cycle` 字段解释（`reason` 是核心原因，不是板端发送许可）、`control_sent`/`priming_only`、`log_dropped` 的局限。
- `docs/integration_status.md` / `README.md`：把“有效目标/实机控制未验收”的边界写得更具体：当前证据只到时间匹配和禁发台架。
- `docs/ros2_board_comparison.md`：补上 `ready` 语义、1 Hz 心跳、20/100 Hz ODOMETRY、配置口径差异。

---

## 5. 证据索引

### 5.1 源码

| 主题 | 文件 |
|---|---|
| 仿真估计/制导节点 | `bearing_only_guidance_sim/src/core_nodes.cpp:99-191`、`:194-492` |
| 仿真理想导引头 | `bearing_only_guidance_sim/scripts/sim_seeker.py:16-56` |
| 共享估计器 | `bearing_only_guidance_core/src/estimator.cpp:69-262` |
| 共享制导状态机 | `bearing_only_guidance_core/src/guidance.cpp:146-381` |
| 统一状态括号 | `bearing_only_guidance_core/include/bearing_only_guidance_core/math.hpp:31-65` |
| 核心配置解析 | `bearing_only_guidance_core/include/bearing_only_guidance_core/runtime/json_runtime.hpp:53-91` |
| 板端控制封装 | `rk3588_onboard/include/rk3588_onboard/control_runtime.hpp:78-275` |
| 板端入口 | `rk3588_onboard/src/runtime.cpp:58-90` |
| 串口/同步/里程计主循环 | `rk3588_onboard/src/telemetry_internal.h:29-248` |
| TIMESYNC | `rk3588_onboard/include/rk3588_onboard/timesync.h:21-86` |
| ODOMETRY 解码/映射 | `rk3588_onboard/include/rk3588_onboard/odometry.h:26-85` |
| 视觉协议/适配 | `rk3588_onboard/include/rk3588_onboard/vision.hpp:22-123`、`vision_udp.hpp:12-68` |
| MAVLink 编码 | `rk3588_onboard/include/rk3588_onboard/mavlink.hpp:172-234` |
| 报告工具 | `rk3588_onboard/tools/report_control.py:11-79` |

### 5.2 历史日志/证据

| 证据 | 路径 | 关键结论 |
|---|---|---|
| 60 s 禁发 + 视觉 | `rk3588_onboard/artifacts/verification/state-match-20261117/state-match-log-batch-20261117-01/` | 2,246/2,297 ready；0 编码/写出；1,991/1,991 收包匹配；2,884 帧全 0x0E；108 丢 |
| 300 s 禁发 + 视觉 | 同目录 `state-match-20261117-01/` | 14,141/14,245 ready；14,185/14,938 收包匹配；14,113 帧全 0x0E；837 丢；1 future_sample |
| 900 s run + 视觉 | `rk3588_onboard/artifacts/verification/manual-01/` | 同步失效 5 s/11 s；RTT 16.57 ms 触发 reset；B02 报告未通过 |
| 早期 300 s 禁发 | `rk3588_onboard/vendor/logs-01/` | 14,286 周期全 tx_enabled=false；无 control_sent；稳定阶段 sync 100% |
| 状态匹配总结 | `rk3588_onboard/artifacts/verification/state-match-20261117/summary.md` | QGC `xy_valid=false`、`v_xy_valid=false`、heading false；未做位置保持/PX4 采用 |
| 报告反例 | 本次 `/tmp/rep_check` 合成会话（未入仓库） | 四个反例复现；详见 §2.2 |

### 5.3 相关文档

- `rk3588_onboard/docs/control_runtime.md`
- `rk3588_onboard/docs/ros2_board_comparison.md`
- `rk3588_onboard/docs/testing/state_match_and_offboard.md`
- `rk3588_onboard/docs/testing/log_reference.md`
- `rk3588_onboard/docs/integration_status.md`
- `rk3588_onboard/docs/test_summary_2026-11-16.md`
- `rk3588_onboard/docs/project_memory.md`
- `bearing_only_guidance_sim/config/guidance.yaml`
- `bearing_only_guidance_sim/config/camera_up.yaml`
- `bearing_only_guidance_sim/config/custom_drone.yaml`
- `rk3588_onboard/config/control_dry_run.json`
- `rk3588_onboard/config/control_hold_bench.json`
- `rk3588_onboard/config/vision_hezi_v1.json`
- `rk3588_onboard/config/vision_hezi_v1_approximate.json`（旧评审名 `vision_hezi_approximate.json`）

---

## 6. 边界与复核声明

1. 本文没有修改任何 `.c/.cpp/.hpp/.py` 或配置；只新增本 Markdown 文档。
2. 本文没有连接 RK3588、飞控、hezi 或运行新的 SITL 会话；历史日志是既有快照，不能代表当前板卡/固件状态。
3. 历史日志中的“匹配成功”“退出 0”“报告生成成功”都不等于飞行验收；本文把它们按证据等级分别标注。
4. 文中行号对应当前工作树；如果后续源码变动，应以新源码和新增的日期化验证报告为准。
5. 本文提出的“建议”是验收/文档层面的方向，不是已实施方案；任何代码改动应另开变更并按仓库测试流程验证。
6. 2026-11-19 后续配置对齐另见 [config_alignment_2026-11-19.md](testing/config_alignment_2026-11-19.md)；本文配置对照与历史日志仍按评审时快照理解，不能把归档会话与对齐后的新配置直接配对。
