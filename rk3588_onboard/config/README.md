# 板端配置文件速查

## 1. 有几份文件，什么时候读取？

本目录有 **2 份 JSON**：一份控制配置、一份视觉配置。板端程序在启动时读取选定的文件，修改后在下次启动生效。

两份配置使用标准 JSON。板载视觉解析器和 SITL 都会拒绝未知字段，因此字段注释和接入实机的核对项集中在本页。仓库里的 `flight-control.json` 是仿真和未解锁台架基线。部署目录下的实机配置应按设备单独保存，并记录适用的机体、载荷和传感器版本。

```text
直接运行板端程序
│
├─ control  控制台架
│  ├─ 控制配置 → flight-control.json
│  └─ 接入视觉时，另选一份视觉配置
│
└─ vision   单独检查视觉数据，可指定一份视觉配置

视觉配置（两个入口共用 --vision-config）
└─ 角度与 UDP 映射 → flight-vision.json
```

运行 `control 串口 时长 波特率 [新目录]` 时，默认加载板端 `/root/rk3588_onboard/configs/flight-control.json` 和 `/root/rk3588_onboard/configs/flight-vision.json`。用 `--config 文件` 或 `--vision-config 文件` 覆盖路径。独立 `vision` 也默认加载同一板端视觉配置。仅检查飞控或验证无视觉位置预热时，用 `--no-vision` 跳过视觉配置和 UDP。省略目录时输出终端摘要，指定新目录时留存配置快照和逐帧审计。`--enable-control-tx` 显式允许发送。SITL 显式传入自己的两份配置。开机服务使用 `continuous` 时长和经验证的实机配置。 [部署说明](../deploy/README.md)

**板载 SITL** 默认读取本目录的 `flight-control.json` 和 `flight-vision.json`。可用 `onboard_control_config` 和 `onboard_vision_config` 覆盖。模拟测角设备和相机的倾角使用控制配置中的 `camera_tilt_deg`。修改 JSON 后重启仿真，在新会话的 `onboard/control-01/control.resolved.json` 核对生效值。[launch 入口](../../bearing_only_guidance_sim/launch/sitl.launch.py)

## 2. 每份文件有哪些参数，各管什么？

### 控制配置

[flight-control.json](flight-control.json) 使用统一 LOS 控制规则。

| 参数 | 单位或类型 | 作用 |
|---|---|---|
| `schema_version` | 整数 | 仅接受 `1`。 |
| `offboard_command_timeout_ms` | ms | 默认 150。限制视觉失视后沿用上条姿态推力的时长。无法发送有效姿态或位置指令达到此时限时请求 Position。 |
| `offboard_matched_frames` | 帧 | 首次接管和恢复所需的连续独立匹配帧数，默认 3。 |
| `ground_standby_thrust` | 归一化推力 | `flight-control.json` 配为 0.03，取值从 0 到小于配置的悬停推力。启动控制会话时读取，省略时沿用位置保持。 |
| `camera_tilt_deg` | ° | 相机光轴相对机体上方朝前的安装角，供观测变换和姿态计算使用。程序内部换算为弧度。 |
| `los_estimator.alpha` | 无量纲 | 用观测修正视线角估计的权重。 |
| `los_estimator.beta` | 无量纲 | 用观测修正视线角速度估计的权重。 |
| `los_estimator.center_los_cutoff_hz` | Hz | 视觉 `center` 的 NED 视线方向低通截止频率，默认 5，须为正有限数。修改后重启，查看 `control.resolved.json`。 |
| `guidance.accel_max` | m/s² | 限制局部北东地（NED）坐标系中的加速度指令模长。 |
| `guidance.hover_thrust` | 归一化推力 | 提供悬停推力参考，用于将计算结果换算为推力指令。 |
| `guidance.thrust_min` | 归一化推力 | 推力指令的下限。 |
| `guidance.thrust_max` | 归一化推力 | 推力指令的上限。 |
| `guidance.align_yaw_to_target` | 布尔 | `true` 跟随目标水平方位，`false` 保持进入 Offboard 后锁存的航向参考。参考坐标系为局部 NED。 |
| `guidance.attitude_guidance.mode` | 字符串 | `"pn"` 使用基础 PN 姿态与推力。`"center"` 从实测姿态出发对准低通后的视线方向，推力取 `thrust_max`。`"blend"` 以 PN 姿态为基础做光轴对准插值，推力沿用 PN 值。 |
| `guidance.attitude_guidance.blend_weight` | 无量纲 | 接受 `[0, 1]`。在 `"blend"` 模式下，`0` 为 PN 姿态，`1` 为完全对准视线的姿态。 |
| `guidance.methods.pn.truth` | 布尔 | `false` 使用 LOS 观测，板端 `control` 和 onboard SITL 都要求此值。`true` 仅用于支持仿真真值的入口，例如 ROS 仿真后端。 |
| `guidance.methods.pn.gain` | 无量纲 | 比例导引（PN）系数。 |

RK3588 与 `guidance_backend:=onboard` 的 SITL 都从 PX4 的 MAVLink `EXTENDED_SYS_STATE` 获取落地状态。收到新鲜的 `ON_GROUND` 且尚无可执行跟踪指令时，地面预热和待命用当前 FRD → NED 姿态与待机推力。两个阶段分别报告 `ground_standby_preview` 和 `ground_standby`。落地证据从本地接收时刻起最多有效 1.5 s，日志中的 `landed_state` 和 `landed_received_ns` 可用于核对。空中失视继续使用既有宽限和位置保持。

上述推力和加速度限制作用于**指令量**。判断机体实际运动需看测量记录。[配置解析器](../../bearing_only_guidance_core/include/bearing_only_guidance_core/runtime/json_runtime.hpp) · [核心配置类型](../../bearing_only_guidance_core/include/bearing_only_guidance_core/guidance.hpp)

#### 接入实机时核对控制参数

| 字段 | 核对依据 |
|---|---|
| `camera_tilt_deg` | 核对安装后的光轴角度，参考机体向上方向，向机头为正。向前偏 `10°` 就填写 `10.0`。更换支架或调整安装后重新测量。 |
| `guidance.hover_thrust`、`thrust_min`、`thrust_max` | 使用该机体和实际载荷的悬停与推进系统验证记录，核对归一化推力口径及上下限，满足 `0 < thrust_min < hover_thrust < thrust_max ≤ 1`。仓库的悬停推力 `1/6` 源自仿真推重比。PX4 的 `MPC_THR_HOVER` 可用于交叉核对。 [PX4 参数参考](https://docs.px4.io/v1.16/zh/advanced_config/parameter_reference) |
| `guidance.accel_max`、`guidance.methods.pn.*`、`align_yaw_to_target`、`attitude_guidance.*` | 当前 `accel_max=60 m/s²` 是仿真台架基线。前向使用横向分配后的全部剩余额度。实机配置应有该机体的控制限幅和失视行为验证记录。`truth` 在板端要求为 `false`。 |
| `los_estimator.alpha`、`los_estimator.beta` | 核对系数对应的观测更新率和噪声条件。现有仿真基线以约 `50 Hz` 的观测更新为背景。更换传感器、固件或采样配置时，用实际观测记录复核。 |
| `schema_version` | 文件格式版本，当前为 `1`。 |

### 视觉配置 · 6 个显式参数

[flight-vision.json](flight-vision.json) 的字段均在 JSON 顶层。厂家图像坐标 X 向右、Y 向上；此处的 `alpha`、`beta` 表示角度通道。

| 参数 | 单位或类型 | 作用 |
|---|---|---|
| `mapping_verified` | 布尔 | `true` 表示已核实单位和轴向，可生成角度观测。板端的 `false` 用于收包诊断，缺省也是 `false`。onboard SITL 要求显式填写 `true`。 |
| `units` | 字符串 | `"deg"` 表示输入为度，接收端转换为弧度；`"rad"` 表示输入已为弧度。两者都先把报文中的 X、Y 整数除以 `100`。取值应与发送端的角度单位一致。 |
| `expected_rate_hz` | Hz | 期望视觉输出频率，默认 50。用于对照实际接纳观测频率。 |
| `alpha_source` | 字符串 | `"x"` 或 `"y"`，指定 `alpha` 的输入轴。两个角度通道须选择不同的轴。 |
| `alpha_sign` | 整数 | `1` 保留所选轴的符号，`-1` 反转。缺省为 `1`。 |
| `beta_source` | 字符串 | `"x"` 或 `"y"`，指定 `beta` 的输入轴。两个角度通道须选择不同的轴。 |
| `beta_sign` | 整数 | `1` 保留所选轴的符号，`-1` 反转。缺省为 `1`。 |

| 可选参数 | 可填值和作用 |
|---|---|
| `video_mode` | `0`（`0x00`）、`32`（`0x20`）、`128`（`0x80`）、`160`（`0xA0`）或 `-1`。在 JSON 中填十进制整数。板端用前四个值匹配报文模式，`-1` 或省略时采用本会话首个可接入模式。onboard SITL 发送端在省略或填 `-1` 时发送模式 `0`。 |
| `bind_address` | 只接受 `"127.0.0.1"`，省略也使用该地址。 |
| `port` | 整数 `1`–`65535`，缺省 `12345`。 |

`vision` 和 `control` 逐帧使用通过校验的 `capture_time_ns`，包括标记为近似的采集时间。v1 每帧只提供一个采集时间。bit1 表示其有效性，bit2 标注其是否近似。 [视觉协议与日志](../docs/operations.md#vision-v1)

#### 接入实机时核对视觉参数

| 字段 | 核对依据 |
|---|---|
| `units`、`alpha_source`、`alpha_sign`、`beta_source`、`beta_sign` | 以实际视觉设备及其固件所输出的 UDP 报文为准。当前配置对应已知的 X 向右、Y 向上、输入单位为度，映射为 `alpha=+Y`、`beta=−X`。更换设备、固件或图像旋转设置后，用固定设备和静态标定物逐轴核对符号与角度幅值。 |
| `mapping_verified` | 用于记录上述单位和轴向是否已核实。收到待机包只能确认报文链路，静态标定结果用于确认角度映射。 |
| `port`（可选） | 缺省 `12345`。按板端视觉发送程序的目的端口核对，接收地址为 `127.0.0.1`。 |

拆桨、保持飞控未解锁时，可用独立 `vision` 检查视觉输入，用未授予发送许可的 `control` 检查飞控与视觉的数据链路。核对终端的 `CONFIG` 路径和会话快照，再记录实际观测的单位、符号、采集时间、接收频率及有效标志。这一步的验收范围是未解锁台架的数据流。

## 旧字段与报告阈值

| 旧字段 | 加载时的兼容规则 | 使用范围 |
|---|---|---|
| `guidance.allow_unobserved_hold` | 可省略，接受 `true` 或 `false`。 | 板端 `control` 加载时提示并忽略该字段。 |
| `allow_approximate_time` | 视觉配置可省略，板端和 SITL 都接受 `true` 或 `false`。 | 两个值的采集时间处理规则相同，新会话的视觉快照省略该字段。 |
| `guidance.speed_max` | 可省略；显式给出时须为正的有限数，单位 m/s | 板端核心仅校验旧输入，不据此限制速度。 |
| `guidance.tilt_max_deg` | 可省略；显式给出时须为有限数且大于 0、小于 89，单位 ° | 旧 SITL 会话可按存档阈值统计达到或超过阈值的指令数（含 0.01° 容差）。新会话报告最大指令倾角 `max_command_tilt_deg`。 |

报告从指令四元数计算相对竖直方向的倾角。一次命中可以包含超过阈值的指令。检查飞控是否采用指令需看 PX4 记录，判断实际倾角需看机体姿态记录。[统计代码](../../bearing_only_guidance_sim/scripts/analyze_performance_trial.py)

新版程序可以读取两种形态的配置。升级前同时保存旧二进制和与它配套的完整配置；回退时一并恢复。旧程序要求这两个键，加载精简配置会失败。

## 从已有会话核对

独立运行 `vision` 时看会话目录的 `vision.resolved.json`；直接运行 `control` 时看 `control.resolved.json`；板载 SITL 的控制快照在 `onboard/control-01/control.resolved.json`。

在含有 `control.resolved.json` 的会话目录执行以下只读查询。第一条展示实际控制文件路径、保持开关、启动许可与视觉配置；第二条显示快照是否保留旧键。

```sh
jq '{input: .board_runtime.argv[1], ignored_legacy_hold_option: .board_runtime.ignored_legacy_hold_option,
     tx_permission: .board_runtime.enable_control_tx, sample_time_source: .board_runtime.sample_time_source,
     vision: .board_runtime.vision}' control.resolved.json
jq '.guidance | {has_speed: has("speed_max"), has_tilt: has("tilt_max_deg")}' control.resolved.json
```

`--enable-control-tx` 记录操作者给予的发送许可，`ODOMETRY.time_usec` 按 PX4 采样时间解析。部署时核对的 PX4 版本可用环境变量 `PX4_FIRMWARE_REVISION` 写入会话快照。逐周期阻断原因看 `control.jsonl` 的 `control_cycle.tx_block_reason`，本地写出看 `control_write.result`。判定飞控采用还需同次会话的 PX4 侧证据。[板端操作与日志说明](../docs/operations.md)
