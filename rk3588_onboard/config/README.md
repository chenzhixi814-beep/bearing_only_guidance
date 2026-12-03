# 板端配置文件速查

## 1. 有几份文件，什么时候读取？

本目录有 **2 份 JSON**：一份控制配置、一份视觉配置。板端程序在启动时读取选定的文件，修改后在下次启动生效。

```text
直接运行板端程序
│
├─ control  控制台架
│  ├─ 控制配置 → control.json
│  └─ 接入视觉时，另选一份视觉配置
│
└─ vision   单独检查视觉数据，可指定一份视觉配置

视觉配置（两个入口共用 --vision-config）
└─ 角度与 UDP 映射 → vision_hezi_v1.json
```

运行 `control 串口 时长 波特率 [新目录]` 时，默认加载板端 `/root/rk3588_onboard/configs/control.json` 和 `/root/rk3588_onboard/configs/vision_hezi_v1.json`。用 `--config 文件` 或 `--vision-config 文件` 覆盖路径。独立 `vision` 也默认加载同一板端视觉配置。仅检查飞控或验证无视觉位置预热时，用 `--no-vision` 跳过视觉配置和 UDP。省略目录时输出终端摘要，指定新目录时留存配置快照和逐帧审计。`--enable-control-tx` 显式允许发送。SITL 显式传入自己的两份配置。开机服务使用 `continuous` 时长和经验证的实机配置。 [部署说明](../deploy/README.md)

**板载 SITL 的读取路径**与直接运行不同。launch 从仿真参数生成 `core.resolved.json` 作为控制输入；视觉配置由 `onboard_vision_config` 指定，默认选用本目录的 `vision_hezi_v1.json`，解析后写入 `vision.resolved.json` 并传给程序。查一次仿真实际用了什么，优先看该会话里的快照。[launch 入口](../../bearing_only_guidance_sim/launch/sitl.launch.py)

## 2. 每份文件有哪些参数，各管什么？

### 控制配置

[control.json](control.json) 使用统一 LOS 控制规则。无可用视觉时，用有效局部位置预热，接管后才锁存保持点。旧配置中的 `allow_unobserved_hold` 布尔值会在加载时被忽略并提示。

| 参数 | 单位或类型 | 作用 |
|---|---|---|
| `schema_version` | 整数 | 声明控制文件格式版本，供加载时校验。 |
| `camera_tilt_rad` | rad | 描述相机光轴相对机体上方朝前的安装角，供观测变换和姿态计算使用。 |
| `los_estimator.alpha` | 无量纲 | 用观测修正视线角估计的权重。 |
| `los_estimator.beta` | 无量纲 | 用观测修正视线角速度估计的权重。 |
| `guidance.target_loss_hold_timeout_s` | s | 从最后有效观测的样本时刻起，限制接管后暂时失去观测时可重复上一条已发布指令的时长。 |
| `guidance.accel_max` | m/s² | 限制局部北东地（NED）坐标系中的加速度指令模长。 |
| `guidance.hover_thrust` | 归一化推力 | 提供悬停推力参考，用于将计算结果换算为推力指令。 |
| `guidance.thrust_min` | 归一化推力 | 推力指令的下限。 |
| `guidance.thrust_max` | 归一化推力 | 推力指令的上限。 |
| `guidance.align_yaw_to_target` | 布尔 | 选择偏航参考是否对准目标方位，参考坐标系为局部 NED。 |
| `guidance.attitude_guidance.mode` | 模式名 | 选择核心使用的姿态计算策略。 |
| `guidance.attitude_guidance.blend_weight` | 无量纲 | 混合姿态模式使用的插值权重。 |
| `guidance.methods.pn.truth` | 布尔 | 选择是否使用仿真真值输入。板端 `control` 启动时要求为 `false`。 |
| `guidance.methods.pn.gain` | 无量纲 | 比例导引（PN）系数。 |
| `guidance.methods.pn.closing_speed` | m/s | 期望接近速度。 |
| `guidance.methods.pn.closing_speed_gain` | 1/s | 接近速度误差的增益。 |
| `guidance.methods.pn.forward_accel_min` | m/s² | 启动阶段预留的前向加速度。 |
| `guidance.methods.pn.startup_speed` | m/s | 判断启动阶段使用的速度阈值。 |

上述推力和加速度限制作用于**指令量**。判断机体实际运动需看测量记录。[配置解析器](../../bearing_only_guidance_core/include/bearing_only_guidance_core/runtime/json_runtime.hpp) · [核心配置类型](../../bearing_only_guidance_core/include/bearing_only_guidance_core/guidance.hpp)

### 视觉配置 · 6 个显式参数

[vision_hezi_v1.json](vision_hezi_v1.json) 的字段均在 JSON 顶层。厂家图像坐标 X 向右、Y 向上；此处的 `alpha`、`beta` 表示角度通道。

| 参数 | 单位或类型 | 作用 |
|---|---|---|
| `mapping_verified` | 布尔 | 声明输入轴和单位已经核实，视觉适配器据此检查并使用映射。 |
| `units` | 角度单位 | 指定厂家输入角的单位，适配器统一转换为 rad。 |
| `alpha_source` | 图像轴 | 选择哪个输入轴提供 alpha 通道。 |
| `alpha_sign` | 正负号 | 指定 alpha 通道沿所选输入轴的正负方向。 |
| `beta_source` | 图像轴 | 选择哪个输入轴提供 beta 通道。 |
| `beta_sign` | 正负号 | 指定 beta 通道沿所选输入轴的正负方向。 |

`vision` 和 `control` 逐帧使用通过校验的 `capture_time_ns`，包括标记为近似的采集时间。v1 每帧只提供一个采集时间。bit1 表示其有效性，bit2 标注其是否近似。旧配置里的 `allow_approximate_time` 仍可读取，布尔值对处理规则无影响，新会话快照省略该字段。[视觉协议与日志](../docs/operations.md#vision-v1)

## 旧字段与报告阈值

| 旧字段 | 加载时的兼容规则 | 使用范围 |
|---|---|---|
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
