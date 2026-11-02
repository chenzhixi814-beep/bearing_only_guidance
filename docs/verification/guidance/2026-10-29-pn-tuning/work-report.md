> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

> 历史报告：下文旧门限和开放问题已被 [现行调参协议](../../../design/pn_tuning_protocol.md) 取代，不作为执行依据。历史结果保留供追溯。

# PN 可选择律与调参 campaign 工作汇报（供 astra review）

日期：2026-10-29
仓库：`/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance`
当前分支：`main`
本地提交：`d9ce913`、`794e247`（均未推送 GitHub）
状态：**代码与离线工具已提交；未执行任何调参飞行；移动目标闭环尚未验证。**

---

## 0. 摘要

本轮完成了两件事：

1. 把此前只存在于 `pn_math.acceleration()` 的“接近速度误差 + 侧向优先分配”接入在线路径，增加按方法 `law` 选择；默认仍是 `legacy_fixed_forward`，并把 `accel_max` 从 20 提到 30（用户决定）。
2. 为下一步调参建立可复现的 campaign 工具链：移动目标试验、目标释放门、固定接管门控、机体物理边界、70/30 损失、按 manifest 的判决器与测试。

关键结论（离线，非飞行）：

- 在用户参数（`accel_max=30`、`gain=6`、`closing_speed=30`、`closing_speed_gain=1`、`forward_accel_max=15`）下，记录轨迹回放显示 allocated 律把平均前向需求从 **19.76** 降到 **11.60 m/s²**，但平均侧向只从 **2.04** 变到 **2.10 m/s²**。**前向需求是主要矛盾，侧向优先在当前静态目标工况是次要杠杆。**
- 理想质点 200 m 点目标筛选：legacy **4.42 s** vs allocated **7.72 s（1.75×）**；记录轨迹约 85 m 的估算约 **1.35–1.40×**。这是 `closing_speed=30 + forward_accel_max=15` 的固有折中。
- 执行环离线斜坡：PI 相对 P/off 把跟踪滞后降低约 **24–33%**，代价是 **3.5–20.7%** 饱和。
- 全量测试：pytest **546 passed / 64 skipped**；colcon **638 tests, 0 errors, 0 failures, 64 skipped**。

**最重要的开放问题**：调参协议里预注册的“接近时间不劣化 >1 s”和“理想直线终点时间 >1.25× baseline 即拒绝”两条门限，按当前 200 m 几何会**先验地拒绝用户选定的 allocated 候选**（理想差 +3.3 s / 1.75×）。这两条门限与 70/30 加权损失的关系、以及是否改用记录距离（~85 m）或相对门限，需要 astra 评审后再开飞。详见第 8 节。

---

## 1. 仓库状态与提交

```text
794e247 tools: add moving-target tuning campaign instrumentation
d9ce913 guidance: add selectable PN law and offline tuning tools
ca1e75e chore: ignore the local 2026-10-29 verification artifacts
```

- `d9ce913`：23 个文件，+1103 / -106。可选择 PN 律、`accel_max=30`、`ki=0`、离线回放/执行环工具、测试与设计文档。
- `794e247`：20 个文件，+1645 / -101。移动目标试验、目标释放门、接管门控、机体边界、campaign 分析器、前视验证相机、协议与 manifest、测试。
- 当前工作区只剩一个**非本轮代码**的改动：`plotjuggler/IMU_Data_camera_up.pj4.xml`（会话期间由外部 PlotJuggler 保存，未提交）。
- 本地未跟踪、已 gitignore 的数据：`docs/verification/artifacts/2026-10-29-offboard-feedback/`（约 409 MB，原始 trial/ULog/JSONL）。
- 两个提交均未推送。

Review 入口：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
git show --stat d9ce913
git show d9ce913
git show --stat 794e247
git show 794e247
git diff ca1e75e..794e247
```

---

## 2. 代码改动清单

### 2.1 数学层：`scripts/pn_math.py`

新增：

- `LAW_LEGACY='legacy_fixed_forward'`、`LAW_ALLOCATED='priority_allocation'`、`PN_LAWS`、`validate_law()`。
- `pn_acceleration(law, geo, own_velocity, config, maximum)` 统一分派：
  - legacy → `acceleration_legacy()`；
  - allocated → `acceleration()`，并剔除 `law` 字段。
- `validate_parameters()` 允许可选 `law`，仍严格拒绝未知字段。

`acceleration()` 加固：

- 校验 LOS 单位向量（`|u|-1 ≤ 1e-6`）。
- 把 `u_dot` 投影到垂直于 `u` 的平面，记录 `rate_radial`；
  `|rate_radial| > 1e-3·max(1,|u_dot|)` 视为输入故障。
- 诊断新增 `formula`、`gain`、`accel_max`、`saturation_ratio=None`、`rate_radial`。
- 命令/诊断数值统一转为 Python `float`/`bool`，避免 numpy 输入导致 JSON 序列化失败。

`acceleration_legacy()`：

- 仅把 docstring 改为“默认律”；公式、整体缩放顺序不变。
- 诊断数值同样转为 Python 标量。

行为变化：

- 默认律仍是 legacy，旧 YAML 无 `law` 时行为不变。
- `accel_max=30` 改变 legacy 的整体缩放阈值；历史 20 m/s² 数据不能直接比较。

### 2.2 配置与节点

`scripts/static_constraints.py`：

- `load_limits()` 读取每个 PN 方法的可选 `law`，缺省 legacy。
- `pn_truth`：保留原有两套校验，只允许新增 `law`。
- `pn_los`：允许字段集为 `{gain, legacy_forward_accel, closing_speed, closing_speed_gain, forward_accel_min, forward_accel_max, startup_speed, law}`；
  - legacy 下要求 `gain + legacy_forward_accel`；分配字段可缺席；
  - allocated 下要求完整分配字段；
  - 分配字段一旦出现必须成组；满足 `0≤min≤max≤accel_max`。
- `nominal()` 从 `pn_config.get('law')` 读取律并调用 `pn_acceleration()`。

`scripts/guidance_node.py`：

- `Guidance.__init__` 记录 `self.pn_law`（非 PN 方法为 `None`）并校验。
- `acceleration_tick()` 改用 `pn_acceleration()`；`ValueError` 走既有 `invalidate()` 故障/锁定路径，返回无心跳。
- 诊断：
  - `saturation_ratio`、`accel_max` 改为 `.get()`，兼容 allocated 的 `null`；
  - 新增顶层 `pn_law`；
  - 其他状态机、holding/fault、心跳与发布顺序未改。

`scripts/acceleration_tracking.py`：

- `validate_config()` 允许 `ki=0`（其余参数仍严格正）。
- `propose()`：`ki=0` 时积分与反算均保持零；`ki>0` 才执行反算。
- `commit()`：`ki=0` 时不做 `(actual-command)` 积分修正。
- 语义：`ki=0` 是真正的 P 控制器，而不是“积分增益为零但反算仍写积分”。

`config/guidance.yaml`：

```yaml
methods:
  pn_los:
    law: legacy_fixed_forward
    gain: 6.0
    legacy_forward_accel: 20.0
    closing_speed: 30.0
    closing_speed_gain: 1.0
    forward_accel_min: 2.0
    forward_accel_max: 15.0
    startup_speed: 2.0
  pn_truth:
    law: legacy_fixed_forward
    gain: 6.0
    legacy_forward_accel: 20.0
    closing_speed: 30.0
    closing_speed_gain: 1.0
    forward_accel_max: 15.0
    forward_accel_min: 2.0
    startup_speed: 2.0
accel_max: 30.0
acceleration_tracking:
  enabled: true
  kp: 0.15
  ki: 0.5
  feedback_cutoff_hz: 2.0
  correction_max: 20.0
  integral_max: 20.0
  command_accel_max: 30.0
```

注意：

- `command_accel_max == accel_max == 30`，PI 在导引预算之上没有正余量；`integral_max == correction_max == 20`，积分上限实际不绑定。
- `test/fixtures/algorithm/guidance.yaml` 同步增加 `law` 与分配字段，保留 fixture 的 `accel_max=60`。

### 2.3 离线工具

新增 `scripts/replay_pn_laws.py`：

- 读取 trial 的 `guidance.yaml`、`truth.jsonl`、`constraints.jsonl`。
- 在 tracking 窗口内逐样本用同一 `geometry()` 重算两条律。
- 输出：样本数、指令差 RMSE/均值/p95、改变比例、两律前向/侧向均值、零/满额比例、`allocation_limited`、legacy 缩放、过靶前后前向、`legacy_reproduction_max_abs_error`。
- CLI：trial 目录、`--window`、`--law-a/--law-b`、可重复 `--set path=v1,v2`（支持顶层与 `methods.<m>` 字段）、`--jsonl`。
- 用途：记录轨迹上的开环反事实；**不是闭环结果**。

扩展 `scripts/audit_acceleration_drag.py`：

- `simulate(..., initial_velocity, schedule, mode='off'|'p'|'pi')`。
- 保留原 quadratic-drag 默认行为与测试。
- `summarize_profile()`：阶跃 10–90% 上升、超调、2% 调节、末 1 s 稳态误差、峰值误差、饱和比例、饱和恢复；斜坡 RMSE、跟踪滞后。
- `characterize()` 与 CLI：`--profile constant|step|ramp`、`--reference`、`--step-*`/`--ramp-*`、`--initial-speed`、`--modes`、`--seconds`、`--rows-output`。

扩展 `scripts/analyze_static_guidance.py`：

- 新增 `--guidance-config`。
- PN 分支改用 `pn_acceleration()`，输出 `pn_law`。
- `acceleration_attitude()` 抛 `ValueError` 时记录 `stop='non-upright'`，不崩溃。
- 用途仍只是理想质点筛选，不是 PX4 飞行。

### 2.4 试验/仿真工具（campaign）

`src/truth_system.cpp`：

- 新增 `release_gate` / `released`。
- 订阅 `/sim/target/release`（`std_msgs/Bool`），使用 `SingleThreadedExecutor::spin_some()`（避免 `rclcpp::spin_some` 弃用警告）。
- 释放前：目标保持 phase-0 位姿、零速度，`start_ns` 不设置。
- 释放后：首个 `PreUpdate` 设置 `start_ns`，目标从 phase 0 开始运动。
- `Reset()` 清 `released`。
- 只在 `target_drone` 且 `release_gate=true` 时生效；默认 false，旧行为不变。

`scripts/load_world_system.py`：

- `plugin_xml(config, release_gate=False)` 写入 `<release_gate>true|false</release_gate>`。
- CLI `--release-gate`。

`launch/sitl.launch.py`：

- 新增 `target_release_gate`（默认 false）、`camera_config`（默认 `config/camera_up.yaml`）。
- `load_world_system.py` 在 true 时加 `--release-gate`。
- `camera_config` 替换原来的硬编码 `camera_up.yaml`，并传给 seeker/guidance 等节点。

`test/manual_los_flight.py`：

- 新增参数：
  - `--target target_point|target_drone`、`--target-point X Y Z`；
  - `--target-path straight|sine`、`--target-speed 10|20`、`--target-start-distance`、`--target-amplitude`、`--target-wavelength`、`--target-route-offset`；
  - `--release-gate`；
  - `--takeoff-altitude-m`、`--takeover-hold-seconds`、`--takeover-timeout`、`--takeover-max-position-error`、`--takeover-max-speed`、`--takeover-max-heading-deg`、`--takeover-heading-deg`、`--command-heading`、`--takeover-max-target-phase-m`；
  - `--camera-config`、`--scenario-id`、`--trial-id`、`--config-tag`、`--campaign-manifest`、`--parameter-delta`。
- 目标选择：truth 回调从 `msg.target_point` 改为 `getattr(msg, args.target)`，validity 同理。
- 归档新增：
  - 绝对目标/本机位置、目标速度、目标姿态（`truth.jsonl` 扩展）；
  - `target.jsonl`、`status.jsonl`；
  - `takeover.json`（自身/目标接管状态、相位、release/takeover 时间、valid/invalid_reason）；
  - `trial.json`（campaign SHA、requested/resolved config SHA、commit、scenario、trial、parameter_delta、environment SHA）。
- 起飞后等待自身位置/高度/速度/航向稳定（容差可配），再等待目标 phase（有 release gate 时在 Offboard/tracking 后释放并记录；无 release gate 时等待目标到达 phase-0）。
- 接管失败/哈希不一致/未形成 tracking 时非零退出。
- 保留 `--loss-recovery`，但只允许 `target_point`。

`config/camera_forward_validation.yaml`（新）：

- `tilt_deg=90`（前视），`frame_id=camera_forward_optical`，seeker 30°×20°、video 90°×90°、margin 0.05 与默认一致。
- 仅用于 constraint-on 安全验证；默认相机仍是 `camera_up.yaml`。

新增 `scripts/vehicle_bounds.py`：

- 读 `custom_drone.yaml` + `vehicle_performance.resolved.json`（+ 可选 guidance）。
- 输出：`T_max/m`、水平/向上/向下边界、`accel_max` 对应倾角/推力、`c/m`、10/20/30 m/s 阻力、终端速度、`fmax` 可持续平飞速度、转子臂/力矩/角加速度、惯量对角。
- 预检警告：`accel_max`/`command_accel_max` 超水平或向上边界、`command_accel_max < accel_max`、`integral_max ≥ correction_max`。

新增 `scripts/analyze_tuning_campaign.py`：

- 读取 campaign manifest 与 trial 目录。
- 校验：closed_loop、faults、launch return code、takeover valid、resolved config 匹配、campaign/tool 哈希、truth 配对 ≥95% 且 ≥50 样本、crossing 存在、单变量 diff。
- 损失：`0.7*(miss_interpolated/d_ref)+0.3*(approach_time/t_ref)`；尺度从 manifest 或 baseline trials 中位数（下限 0.02 m / 1 s）冻结。
- 输出：逐 trial 分数、per-scenario/config 中位数/均值/极值、bootstrap 均值差的 95% CI、判决、invalid 列表、Markdown 摘要。
- 判决：improvement / per-scenario tolerance / raw miss/time tolerance / saturation tolerance / no-crossing 不增加 / CI 不含 0。

### 2.5 测试

新增：

- `test/test_pn_allocation.py`（13 项）：分派、侧向优先、起步预留、`Vc≤0`、侧向吃满、非正交投影/拒绝、非单位 LOS、诊断 JSON、`nominal` 双方法、节点 `pn_law`、schema 默认/非法 law、回放复现记录 nominal。
- `test/test_vehicle_bounds.py`（2 项）：物理边界与警告。
- `test/test_tuning_campaign.py`（7 项）：manifest、单变量 diff、70/30 损失、采样回退、invalid/hash/no-crossing、baseline 尺度、CI 判决、工具哈希。

修改：

- `test_acceleration_tracking.py`：新增 `ki=0` 校验、纯 P 饱和下积分恒零、初始速度/分段参考、阶跃/斜坡指标、分析器 takeover/miss/truth-pairing 字段；原 quadratic-drag 测试保留。
- `test_los_guidance.py`：`pn_los` schema 改为“分配字段成组、legacy 可缺席、allocated 必填”；新增非法 law/部分字段拒绝。
- `test_sitl_acceptance.py`：PN 诊断断言按 `pn_allocation.formula` 分支；legacy 断言保留。
- `test_camera_up.py`：前视验证相机 tilt/视场测试。
- `test_world_system_loader.py`：release-gate XML true/false 测试。

### 2.6 文档

- `docs/design/pn_allocation.md`：从“暂时停用”改为按方法可选；补 pn_los 代理语义、正交投影/粗差、诊断字段。
- `docs/design/guidance_methods_comparison.md`：PN 律选择与两种公式。
- `docs/design/acceleration_tracking.md`：`ki=0` 真 P、反算门控。
- `docs/design/static_fov_guidance.md`、`docs/design/pn_fov_implementation_summary.md`：PN 公式可选。
- `docs/operations/plotjuggler_field_dictionary.md`：allocated 下 `saturation_ratio=null`、`pn_allocation` 字段。
- `docs/verification/configuration-testing/2026-10-28-test-inventory.md`：新测试与计数。
- `docs/operations/configuration_testing.md`：调参 campaign 原则、manifest、release gate、损失、前视相机。
- `bearing_only_guidance_sim/README.md`：当前参数（gain 6 / forward 20 / A 30）、law 选择、campaign 工具与命令。
- `docs/verification/guidance/2026-10-29-pn-law-offline.md`（新）：本轮离线回放/执行环/理想质点结果。
- `docs/design/pn_tuning_protocol.md`（新）：冻结的场景、接管、损失、参数网格、判决、飞行次数、命令。
- `docs/verification/2026-10-29-pn-tuning/campaign.json`（新）：冻结 manifest（含参数网格、场景、接管容差、损失、判决门限、空 `tool_hashes`）。
- `docs/verification/guidance/2026-10-29-pn-tuning/README.md`（新）：状态说明（工具就绪、未飞行）。

---

## 3. 关键行为/语义变化

### 3.1 默认行为

- 默认律仍是 `legacy_fixed_forward`；旧 YAML 无 `law` 时按 legacy 加载。
- `accel_max` 由 20 改为 30：**legacy 的缩放阈值改变**，历史 2026-10-29 的 20 m/s² 飞行结果不能与 legacy@30 混用。
- `pn_los` 配置新增完整分配字段；旧 pn_los 配置（只有 gain + legacy_forward_accel）仍可加载。
- `ki=0` 现在是真正的 P；默认仍是 `ki=0.5`。
- `command_accel_max=30` 等于 `accel_max`：PI 不能把发送指令抬到导引预算之上。
- `integral_max=correction_max=20`：`vehicle_bounds.py` 会给出“相等/过高”警告。

### 3.2 诊断

- 顶层 `pn_law` 为 `legacy_fixed_forward` / `priority_allocation`；非 PN 方法为 `null`。
- `pn_allocation.formula` 区分两律。
- allocated 的 `saturation_ratio=null`，`allocation_limited` 表示侧向/前向需求被额度削减。
- `rate_radial` 记录投影前 `u_dot` 沿 `u` 的残差。
- 跟踪诊断保留 `limit_reasons`、`integration_reason`、`commit_reason`、`reset_reason`、`actual_command`。

### 3.3 试验/接管

- 目标释放门：`target_release_gate:=true` 时，目标在 `/sim/target/release` 前保持 phase-0；释放后首个 `PreUpdate` 设运动起点。
- `manual_los_flight.py` 在目标仍被保持时进入 Offboard/tracking，记录 takeover，然后发布 release；`takeover_ns` 取首个 tracking+setpoint_published 的 status 时间。
- 无释放门时等待目标到达 phase-0（容差可放宽），记录实际相位；超差/超时 invalid。
- 接管自身状态：默认 NED (0,0,−10)、±0.5 m/轴、速度 ≤0.5 m/s、航向 ±5°；目标相位 ≤1 m、速度 ±2%、高度 ±0.1 m。
- `--command-heading` 可选发送 `MAV_CMD_CONDITION_YAW`（179）固定航向；未在真实 SITL 验证。

---

## 4. 离线验证结果

### 4.1 记录轨迹双律回放

工具：`scripts/replay_pn_laws.py`。
数据：`docs/verification/artifacts/2026-10-29-offboard-feedback/{tracking-20,tracking-20-repeat,forward-10}`（本地、未提交）。
参数：A=30、gain=6、cs=30、cs_gain=1、fmax=15、fmin=2、startup=2。
回放复现：`legacy_reproduction_max_abs_error=0.0`。

| 轨迹 | 样本 | 前向均值 legacy/allocated | 侧向均值 | 指令模长 | 指令差 RMSE | 分配受限 |
|---|---:|---:|---:|---:|---:|---:|
| tracking-20 | 617 | 19.76 / 11.60 | 2.04 / 2.10 | 20.49 / 12.87 | 9.67 | 3.1% / 1.9% |
| tracking-20-repeat | 615 | 19.73 / 11.57 | 2.11 / 2.17 | 20.51 / 12.88 | 9.68 | 3.3% / 2.1% |
| forward-10 | 617 | 10.00 / 12.60 | 0.36 / 0.36 | 10.02 / 12.62 | 4.71 | 0 / 0 |

补充：

- 100% 样本两律指令不同。
- allocated 前向为 0 占 11.7–12.0%，为 15 上限占 61.8–62.2%。
- legacy 明显缩放（<0.99）仅 3.1–3.3%。
- `Vc>=30` 约 10.5%；`Vc<=0` 约 39.5–40.2%。
- 过靶后 `Vc<=-10` 约 28%，allocated 前向重新升到 15 上限。

结论：**当前静态目标轨迹上，侧向优先只带来约 3% 的侧向额度提升；前向需求下降才是主要变化。**

### 4.2 执行环离线表征

工具：`scripts/audit_acceleration_drag.py --profile ramp`。
模型：平动 + 二次阻力，无姿态/电机/分配动态。
参数：`c/m=0.0187975`，`command_accel_max=30`，kp=.15、ki=.5、cutoff=2 Hz。

斜坡 0→10 m/s²（2–6 s）：

| 初始速度 | off | P（ki=0） | PI | PI 饱和 |
|---:|---:|---:|---:|---:|
| 0 m/s | 0.836 s | 0.757 s | 0.576 s | 3.5% |
| 10 m/s | 1.435 s | 1.359 s | 1.020 s | 12.0% |
| 20 m/s | 1.703 s | 1.656 s | 1.266 s | 20.7% |

阶跃测试：在无界平方阻力下多数样本无法达到 90% 或 2% 稳态，`rise/settling` 返回 `None`；这是“恒定参考在阻力增长下不可持续”的表现，不应直接当作 PI 失效。

### 4.3 理想质点筛选

工具：`scripts/analyze_static_guidance.py --guidance-config`。
场景：200 m 点目标、瞬间姿态、无阻力，终止于剩余 10 m。

| 律 | 结束时间 | 终止原因 | 最近距离 |
|---|---:|---|---:|
| legacy_fixed_forward | 4.42 s | 10 m | 8.60 m |
| priority_allocation | 7.72 s | 10 m | 9.69 m |

- 200 m 比值约 **1.75×**。
- 记录轨迹初始距离约 85 m 的同一理想模型估算约 **1.35–1.40×**；记录 legacy 实际接近约 3.29 s，allocated 预计约 4.5–5 s。
- `accel_max=30` 下理想筛选可出现非朝上请求；`analyze_static_guidance.py` 已记录 `stop='non-upright'`，真实节点关闭 FOV 筛选时仍会发布该指令。

### 4.4 机体物理边界

工具：`scripts/vehicle_bounds.py`，输入当前 `custom_drone.yaml` + `vehicle_performance.resolved.json`。

| 量 | 值 |
|---|---:|
| 质量 | 1.2309012 kg |
| T_max | 72.426 N |
| T_max/m | 58.84 m/s² |
| 水平推力边界 | 58.02 m/s² @80.41° |
| 向上净加速 | 49.03 m/s² |
| 向下（thrust_min） | 8.04 m/s² |
| c/m | 0.0187975 m⁻¹ |
| 10/20/30 m/s 阻力 | 1.88 / 7.52 / 16.92 m/s² |
| 零推力终端速度 | 22.84 m/s |
| fmax 可持续平飞速度 | 8→20.6、10→23.1、12→25.3、15→28.25、20→32.6 m/s |
| 静态力矩 roll/pitch/yaw | 3.00 / 3.01 / 0.579 N·m |
| 角加速度（忽略电机/rate loop） | 301 / 300 / 101 rad/s² |
| `accel_max=30` 纯水平 | 71.9°、推力 0.536 |
| `accel_max=30` 纯向上 | 推力 0.677 |

警告：`integral_max == correction_max`；未发现 `accel_max`/`command_accel_max` 超水平或向上边界。

---

## 5. 测试与构建

```text
pytest (all test files): 546 passed, 64 skipped
colcon test:             638 tests, 0 errors, 0 failures, 64 skipped
colcon build:            bearing_only_guidance_msgs / px4_msgs / bearing_only_guidance_sim 通过
```

新增注册：

- `test_vehicle_bounds`
- `test_tuning_campaign`
- `test_pn_allocation`

说明：colcon 的 638 包含 gtest/pytest 与跳过项；pytest 的 546 是直接运行 `test/` 目录的结果。两者不可直接相加比较。

---

## 6. 未执行 / 未验证

1. **没有执行任何调参飞行。** `docs/verification/guidance/2026-10-29-pn-tuning/README.md` 已标记“工具就绪，未飞行”。
2. **移动目标闭环从未跑过。** 历史闭环 trial 全部是静态点 (60,0,60)，且 `accel_max=20`；本 campaign 用 (200,0,50) 和 legacy@30，旧数据不混用。
3. **目标释放门未在真实 Gazebo 会话验证。** 只做了 C++ 构建、XML 参数测试和 Python 发布逻辑；`SingleThreadedExecutor::spin_some` 在 PreUpdate 中的实时行为需要一次无制导/短会话确认。
4. **`--command-heading` 的 MAV_CMD_CONDITION_YAW 未在 SITL 验证。** 若 PX4 在位置模式不接受，接管航向门会超时；可改为记录实际航向或先手动对齐。
5. **接管门控/释放时序未验证。** 当前流程是“目标仍被保持 → 进入 Offboard/tracking → 记录 takeover → 发布 release”。第一个 tracking 命令与 release 之间可能有 1–2 个控制周期；`takeover_ns` 取第一个 tracking status，release 时间单独记录。这个定义需要 astra 确认。
6. **前视验证相机未飞行。** `camera_forward_validation.yaml` 只做了配置加载/视场一致性测试；constraint-on 验证几何（50 m AGL、目标 z=50）未跑。
7. **质量/质心/惯量是 CAD/理论值。** `vehicle_performance.resolved.json` 的 status 是 `theoretical_initial_configuration_not_flight_validated`；本轮按要求“结合当前参数”，但没有重新测量/标定。
8. **M03/M04 健康门槛未重跑。** 2026-10-27 性能文档记录 M03（3 s 悬停漂移）当时未通过；2026-10-29 的 trial 能起飞/接管，但没有单独重跑 M03/M04。调参前必须先过这两项。
9. **损失尺度未冻结。** `campaign.json` 的 `d_ref/t_ref` 仍为 null，待律 A/B 的 3 次直线 baseline 后计算。
10. **工具哈希未填。** `campaign.json` 的 `tool_hashes` 为空；应在最终冻结提交后填入。
11. **未推送 GitHub。** 两个提交只在本地。
12. **`plotjuggler/IMU_Data_camera_up.pj4.xml` 是外部改动**（会话期间由 PlotJuggler 保存），未提交，也不属于本轮代码。

---

## 7. 下一步调参计划（详细）

完整协议见 `docs/design/pn_tuning_protocol.md`；冻结 manifest 见 `docs/verification/2026-10-29-pn-tuning/campaign.json`。

### 7.1 场景矩阵

| ID | 目标 | 运动 | 速度 | 起始位姿 ENU | 用途 |
|---|---|---|---:|---|---|
| P0 | `target_point` | 静止 | 0 | (200,0,50) | 健康检查/接管调试，不计分 |
| S10 | `target_drone` | straight | 10 | (200,0,50) | 调参集 + 律 A/B |
| S20 | `target_drone` | straight | 20 | (200,0,50) | 调参集 + 律 A/B |
| N10 | `target_drone` | sine | 10 | (200,0,50) | 验证集，不调参 |
| N20 | `target_drone` | sine | 20 | (200,0,50) | 验证集，不调参 |

固定：`amplitude=50 m`、`wavelength=200 m`、`route_offset=0`、`start_distance=200 m`；
直线/正弦 phase 0 从 (200,0,50) 向 −x；飞行 20 s，P0 12 s；核心调参 `enable_fov_constraints=false`。

### 7.2 接管与目标相位

| 量 | 名义 | 容差 |
|---|---:|---:|
| 自身位置 NED | (0,0,−10) m | ±0.5 m/轴 |
| 自身速度 | 0 | ≤0.5 m/s |
| 自身航向 | 0 rad | ±5° |
| 目标相位（沿航迹） | 0 | ≤1.0 m |
| 目标速度 | 10/20 m/s | ±2% |
| 目标高度 | 50 m ENU | ±0.1 m |
| 真值 segment | 不变 | 无 run_id/epoch 变化 |

目标释放门是主方案；无释放门时等待 phase-0（可放宽到 3 m）并记录实际相位。

### 7.3 参数清单（13 个数值 + 2 个结构）

| 顺序 | 参数 | 当前 | 网格 | 适用 |
|---:|---|---:|---|---|
| 2.0 | `law` | legacy | legacy / allocated | A/B |
| 3.1 | `gain` | 6 | 3, 4.5, 6, 8, 10 | 两律 |
| 3.2 | `closing_speed` | 30 | 15, 20, 25, 30, 40 | allocated |
| 3.3 | `closing_speed_gain` | 1 | 0.5, 0.75, 1, 1.5, 2 | allocated |
| 3.4 | `forward_accel_max` | 15 | 8, 10, 12, 15, 20 | allocated |
| 3.5 | `forward_accel_min` | 2 | 0, 1, 2, 4 | allocated |
| 3.6 | `startup_speed` | 2 | 1, 2, 4, 6 | allocated |
| 3.7 | `legacy_forward_accel` | 20 | 8, 12, 16, 20, 24 | legacy |
| — | `accel_max` | 30 | **固定** | 两律 |
| 4.1 | `command_accel_max` | 30 | 30, 35, 40 | 反馈 |
| 4.2 | `ki` / P-PI | 0.5 | 0, 0.25, 0.5, 1.0 | 反馈 |
| 4.3 | `feedback_cutoff_hz` | 2 | 1, 2, 3, 5 | 反馈 |
| 4.4 | `kp` | 0.15 | 0.15, 0.25, 0.4, 0.6, 0.8（≤kp_max） | 反馈 |
| 4.5 | `correction_max` | 20 | 10, 15, 20 | 反馈 |
| 4.6 | `integral_max` | 20 | 5, 10, 20（≤correction_max） | 反馈 |

固定不调：`jerk_max=50`、`yaw_rate_max=1.5`（只 constraint-on 生效）、`tilt_max=82`、`thrust_min/max=.03/1`、`speed_max=60`、`hover=1/6`、`acceleration_decoupled=false`、mass/COM/inertia、场景与损失尺度。

### 7.4 损失与判决

```text
takeover_ns = 首个 executed.interface=="tracking" 的 control_stamp_ns
d_miss      = FirstApproach.interpolated_minimum.range_m   # 弦插值
t_app       = (crossing_ns - takeover_ns)/1e9
d_ref       = max(median(baseline d_miss), 0.02 m)
t_ref       = max(median(baseline t_app), 1.0 s)
J           = 0.70*(d_miss/d_ref) + 0.30*(t_app/t_ref)
```

- baseline = 律 A/B 胜者的 3 次直线重复；尺度冻结后 Phase 3/4 不重算；正弦验证复用直线尺度。
- 无 crossing → invalid；候选 no-crossing 多于 incumbent → 拒绝。
- 律 A/B 门限（当前 manifest 版本）：`J_alloc ≤ 0.95 J_legacy`、每场景 ≤1.05×、CI 不含 0、no-crossing 不增加、**平均脱靶不劣化 >1 m、平均接近时间不劣化 >1 s**、限幅不增 >10 pp、无 fault/clean shutdown。
- 单参数：`J ≤ 0.95 J_incumbent` 或 CI 不含 0；S20 不劣化 >5%；饱和不增 >10 pp。
- 反馈：`command_accel_max` 只在 J 不劣化 >2% 且限幅降 ≥5 pp 或 RMSE 改善 ≥5% 时采纳；P 仅在 J 与 PI 差 ≤1% 且限幅低 ≥10 pp 时采纳。
- Holdout：每个正弦场景 `J_tuned ≤ 1.05 J_baseline`，平均 ≤1.03；绝对脱靶 ≤5 m、接近 ≤12 s；无 fault/hold。

### 7.5 阶段与飞行次数

| 阶段 | 次数 | 内容 |
|---|---:|---|
| Phase 1 | 3 | 姿态响应（2 pitch + 1 yaw），M03/M04 健康门槛 |
| Phase 2 | 14 | P0 2 + S10/S20 × 2 律 × 3 次交错 |
| Phase 3 | 8–12 | legacy：gain + legacy_forward；allocated：gain + cs + cs_gain + fmax + fmin + startup |
| Phase 4 | 6–8 | command_accel_max、P/PI、cutoff、kp、correction/integral |
| Phase 5 | 9 | sine holdout（baseline 2 + tuned 4）+ constraint-on 3 |
| **合计** | **40–46（+4–6 应急）** | |

### 7.6 工具命令（示例）

```bash
# Phase 1 姿态响应（无制导）
python3 bearing_only_guidance_sim/scripts/measure_performance_response.py \
  --root /home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/phase1_vehicle \
  --performance-config bearing_only_guidance_sim/config/custom_drone.yaml --axis pitch

# Phase 2 S10 legacy r01（隔离 SITL；确认无其他 PX4 会话）
python3 bearing_only_guidance_sim/test/manual_los_flight.py pn_truth \
  /home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/phase2_law_ab/S10_legacy_r01 \
  --target target_drone --target-path straight --target-speed 10 \
  --target-start-distance 200 --target-amplitude 50 --target-wavelength 200 \
  --target-route-offset 0 --release-gate --command-heading \
  --takeoff-altitude-m 10 --takeover-hold-seconds 1 \
  --takeover-max-position-error 0.5 --takeover-max-speed 0.5 \
  --takeover-max-heading-deg 5 --takeover-max-target-phase-m 1.0 \
  --flight-seconds 20 --tracking on --guidance-config <legacy30.yaml> \
  --scenario-id S10 --trial-id S10_legacy_r01 --config-tag legacy30 \
  --campaign-manifest docs/verification/2026-10-29-pn-tuning/campaign.json

# 汇总
python3 bearing_only_guidance_sim/scripts/analyze_tuning_campaign.py \
  --campaign docs/verification/2026-10-29-pn-tuning/campaign.json \
  --root /home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29 \
  --output docs/verification/2026-10-29-pn-tuning/campaign-summary.json \
  --markdown docs/verification/2026-10-29-pn-tuning/campaign-summary.md
```

---

## 8. 需要 astra 评审/决定的关键问题

以下问题会直接改变实验设计或判决，建议在开飞前定。

### 8.1 门限可能先验拒绝用户选定的 allocated 候选（最重要）

- 200 m 理想筛选：legacy 4.42 s vs allocated 7.72 s，差 **+3.3 s**；记录 85 m 估算差约 +1.2–1.7 s。
- 当前律 A/B 门限包含“平均接近时间不劣化 >1 s”，**按 200 m 几何会直接拒绝 allocated**。
- Phase 3 预筛还有“理想直线终点时间 >1.25× baseline 即拒绝”；当前 allocated 在 200 m 是 **1.75×**，也会被自己的预筛拒绝。
- 这两条与 70/30 加权损失的思路不一致：用户明确接受“用更慢接近换补偿余量”，但绝对 +1 s / 1.25× 门限不允许这个折中。
- 可选方案：
  1. 只用 70/30 加权 J + 相对接近时间门限（如 ≤1.5× baseline），去掉绝对 +1 s；
  2. 把预筛几何改为记录距离 ~85 m（1.35–1.4×），而不是 200 m；
  3. 重新考虑 `closing_speed`/`forward_accel_max`，先让 allocated 在 200 m ≤1.5×，再开飞；
  4. 接受律 A/B 会拒绝 allocated，用 legacy 继续调参，把 allocated 留作后续。
- **这是开飞前必须定的。**

### 8.2 `accel_max=30` 与历史基线

- `accel_max` 从 20 提到 30 改变了 legacy 的缩放阈值；历史 2026-10-29 的飞行/调参结果（gain 3、cutoff 5 Hz、forward 10、PI on/off）全部在 20 m/s² 下，不能直接外推。
- 是否应在首个 campaign 保持 20、把 30 作为后续单独变量？还是接受 legacy@30 作为新基线？
- 当前 `command_accel_max=30` 与 A 相等，PI 无正余量；是否先提到 35/40 再调 PI？

### 8.3 损失函数与分辨率

- 70/30 权重是用户定的；归一化用 baseline 中位数（下限 0.02 m / 1 s）。规划代理曾建议固定 0.05 m / 5 s 物理尺度；两者对“脱靶 1 cm vs 5 cm”的排序可能不同。是否接受 baseline 中位数？
- 20 ms 真值采样在 20 m/s 闭合时弦分辨率约 0.4 m；70% 权重压在脱靶量上，单次 trial 无法分辨 <0.4 m 的差异。是否需要提高真值/记录频率、或用多次重复的中位数？当前方案用 3 次重复中位数，但仍需 astra 确认分辨率是否足够。

### 8.4 目标运动与工况

- 当前矩阵：straight/sine × 10/20，start 200、offset 0、amplitude 50、wavelength 200。
- 现有测试矩阵还有 offset 400、start 5500 的组合；是否需要在调参集中加入横穿/偏置工况，避免只对一种几何过拟合？
- 正弦 N10/N20 作为 holdout 是否足够？是否需要再加一个未参与调参的 offset 400 工况？
- P0 从历史 (60,0,60) 改到 (200,0,50)；历史数据不混用。astra 是否同意？

### 8.5 接管/释放门

- 是否接受在 `truth_system.cpp` 增加 `/sim/target/release` 订阅与 `SingleThreadedExecutor::spin_some`？这比“等待目标相位再接管”更精确，但增加了 C++ 复杂度，且尚未在真实 Gazebo 会话验证。
- `takeover_ns` 定义为“首个 tracking command”，目标在此时仍被保持；release 在其后 1–2 个控制周期。是否应把 `takeover_ns` 改为 `release_time_ns`，以避免把 release 延迟算进接近时间？
- 自身航向用 `MAV_CMD_CONDITION_YAW`（179）固定，未验证；若 PX4 位置模式不接受，是否改为“记录实际航向并作为协变量”，或先手动对齐？

### 8.6 机体参数与健康门槛

- 当前 mass/COM/inertia 是 CAD/理论值，vehicle report status 为 `theoretical_initial_configuration_not_flight_validated`。是否应先测量/标定，或接受当前值作为调参输入？
- 2026-10-27 性能文档记录 M03（3 s 悬停漂移）**当时未通过**；2026-10-29 的 trial 能起飞/接管，但未单独重跑 M03/M04。调参前是否必须先过 M03/M04？当前计划把它们列为 Phase 0 健康门槛。
- `kp_max = min(1.0, 0.1/(tau+delay))` 是从脚本的 `K(τ+delay)≤0.2` 留 50% 余量推出的；astra 是否认可这个外环增益上限？

### 8.7 pn_los 与相机

- 当前相机朝上（tilt 0，seeker 30°×20°）；(200,0,50) 几何下 pn_los 看不到目标，FOV-on 会立即 hold。
- 本轮调参是否只做 `pn_truth`，把 `pn_los` 留到前视相机/新几何之后？
- constraint-on 验证用 `camera_forward_validation.yaml`（tilt 90）和 50 m AGL 几何；这是“安全筛选验证”，不是 operational seeker 验收。astra 是否同意这个边界？

### 8.8 统计与门限

- 2–3 次重复的 bootstrap CI 仍宽；当前律 A/B 用 3 次，单参数用 2 次筛选 + 3 次确认。astra 是否认为 3 次足够？
- 5% 改善 + CI 不含 0 + 每场景 ≤1.05 的门限是否过严/过松？历史 gain=3 只改善 1.3%，若真实现象是 1–3%，当前门限会判“无改善”；这是保守还是过度？
- OFAT 忽略交互（gain×closing_speed、kp×command_accel_max）；是否需要用 2D 扫描替代部分单变量？

### 8.9 工程/提交

- 两个提交尚未推送；是否需要在开飞前推送并打 tag？
- `plotjuggler/IMU_Data_camera_up.pj4.xml` 是外部修改，是否要纳入提交？
- `campaign.json` 的 `tool_hashes` 需要在冻结提交后填写；`d_ref/t_ref` 需要在 baseline 后填写。当前 `allowed_campaign_shas` 机制允许 baseline manifest 与冻结 manifest 不同；astra 是否接受这种两阶段冻结？

---

## 9. 复现与审查入口

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose

cd src/bearing_only_guidance
python3 -m pytest -q bearing_only_guidance_sim/test
```

离线复算：

```bash
# 双律回放（本地原始 trial 未提交）
python3 bearing_only_guidance_sim/scripts/replay_pn_laws.py \
  docs/verification/artifacts/2026-10-29-offboard-feedback/tracking-20 \
  --window tracking --set accel_max=30 \
  --set methods.pn_truth.closing_speed=30 \
  --set methods.pn_truth.forward_accel_max=15 \
  --output /tmp/pn-replay/replay.json

# 执行环斜坡
python3 bearing_only_guidance_sim/scripts/audit_acceleration_drag.py \
  --resolved bearing_only_guidance_sim/config/guidance.yaml \
  --vehicle-report docs/verification/artifacts/2026-10-29-offboard-feedback/vehicle_performance.resolved.json \
  --profile ramp --reference 0 --ramp-to 10 --ramp-start 2 --ramp-seconds 4 \
  --initial-speed 0 --initial-speed 10 --initial-speed 20 --modes off,p,pi \
  --output /tmp/accel-characterization/ramp

# 机体边界
python3 bearing_only_guidance_sim/scripts/vehicle_bounds.py \
  --vehicle-report docs/verification/artifacts/2026-10-29-offboard-feedback/vehicle_performance.resolved.json \
  --guidance-config bearing_only_guidance_sim/config/guidance.yaml \
  --output /tmp/vehicle_bounds.json
```

---

## 10. 附录：本轮文件清单

### 新增

```text
bearing_only_guidance_sim/scripts/replay_pn_laws.py
bearing_only_guidance_sim/scripts/vehicle_bounds.py
bearing_only_guidance_sim/scripts/analyze_tuning_campaign.py
bearing_only_guidance_sim/test/test_pn_allocation.py
bearing_only_guidance_sim/test/test_vehicle_bounds.py
bearing_only_guidance_sim/test/test_tuning_campaign.py
bearing_only_guidance_sim/config/camera_forward_validation.yaml
docs/verification/2026-10-29-pn-law-offline.md
docs/design/pn_tuning_protocol.md
docs/verification/2026-10-29-pn-tuning/campaign.json
docs/verification/2026-10-29-pn-tuning/README.md
```

### 修改（代码/配置）

```text
bearing_only_guidance_sim/CMakeLists.txt
bearing_only_guidance_sim/README.md
bearing_only_guidance_sim/config/guidance.yaml
bearing_only_guidance_sim/scripts/acceleration_tracking.py
bearing_only_guidance_sim/scripts/analyze_acceleration_tracking.py
bearing_only_guidance_sim/scripts/analyze_static_guidance.py
bearing_only_guidance_sim/scripts/audit_acceleration_drag.py
bearing_only_guidance_sim/scripts/guidance_node.py
bearing_only_guidance_sim/scripts/load_world_system.py
bearing_only_guidance_sim/scripts/pn_math.py
bearing_only_guidance_sim/scripts/static_constraints.py
bearing_only_guidance_sim/src/truth_system.cpp
bearing_only_guidance_sim/launch/sitl.launch.py
bearing_only_guidance_sim/test/manual_los_flight.py
bearing_only_guidance_sim/test/fixtures/algorithm/guidance.yaml
bearing_only_guidance_sim/test/test_acceleration_tracking.py
bearing_only_guidance_sim/test/test_camera_up.py
bearing_only_guidance_sim/test/test_los_guidance.py
bearing_only_guidance_sim/test/test_sitl_acceptance.py
bearing_only_guidance_sim/test/test_world_system_loader.py
```

### 修改（文档）

```text
docs/design/acceleration_tracking.md
docs/design/guidance_methods_comparison.md
docs/design/pn_allocation.md
docs/design/pn_fov_implementation_summary.md
docs/design/static_fov_guidance.md
docs/operations/configuration_testing.md
docs/operations/plotjuggler_field_dictionary.md
docs/operations/test_inventory.md
```

### 未提交/本地

```text
plotjuggler/IMU_Data_camera_up.pj4.xml   # 外部 PlotJuggler 保存，不属本轮
docs/verification/artifacts/2026-10-29-offboard-feedback/  # gitignored, ~409 MB
```
