# 2026-11-04 空中接管修复：执行门与 PX4 倾角初始化（实现与离线验证）

本报告记录 [Acro→Offboard：反复减速与首次抬头排查](../2026-11-04-offboard-handover/README.md) 之后的实现与离线验证。**尚未执行新的 SITL 飞行，也未进行真实飞行验收**；本报告不声称修复效果已经飞行验收。历史 2026-11-04 会话只用于确认已知现象，不作为受控对照。

## 实现内容

### 1. PX4 空中接管倾角初始化

独立补丁：`environment/patches/px4-airborne-handover.patch`（SHA256 `8eb6c2ee7c26421bfb92433f96a2fa88fa6099032bb83c9ca1201086ce9cc978`）。

- PX4 HEAD：`605e82136daa6d30acc89af8f6f36e29c93037f3`。
- 新增 `src/modules/mc_pos_control/TiltLimitHandover.hpp`：无 PX4 依赖的纯判定函数。
- `MulticopterPositionControl.cpp` 在 land detector 更新后、位置控制使能边沿快照 pending；只在明确的 `!flag_multicopter_position_control_enabled` 分支累计/复位离地证据；`enabled && setpoint 不新鲜` 不再清 pending。
- 离地证据规则：至少两条时间递增的离地消息、`latest - airborne_since ≥100 ms`、`0 < latest ≤ now`、`now-latest ≤2.5 s`、无任一接地标志；长消息间隙（>2.5 s）或时间戳回退作废旧证据；新离地消息只能作为新起点。
- pending 在每周期检查中取消接地/过期/长间隙/回退证据，消费时再核对一次；取消后本次位置控制使能期间不再恢复强制。
- 仅 `armed && flying && !landed && !ground_contact && !maybe_landed && offboard && setpoint_fresh` 时把动态倾角限制强制为当前 `MPC_TILTMAX_AIR`；地面接管/地面起飞保留原 LND→AIR 坡道。
- host 测试：`src/modules/mc_pos_control/test/TiltLimitHandoverTest.cpp`，覆盖空中接管、地面接管、首周期无新 setpoint、已使能但 setpoint 不可用、等待期间接地后恢复离地、等待期间过期、单条消息不足、长间隙、时间回退、重复接管。

### 2. 制导最终执行门

- 新增 `acceleration_tracking.envelope_reasons()` / `envelope_feasible()`：复用 `acceleration_attitude` 校核未饱和耦合/解耦映射、倾角、`thrust_min/max` 和公共 `accel_max`。
- `guidance_node.Guidance.acceleration_tick()` 在 tracking/preview 候选后始终调用现有 `limit_command()`：可行时只做 float32 归一；不可行时沿 hover→request 射线径向缩放。**不重新分配侧向/前向，也不加入阻力补偿。**
- 发布前按 4×float32 wire 值复核完整物理包络；FOV 开启时再 `selector.verify(..., check_accel_budget=False)`，失败进入既有 holding。
- `projected` 只在物理包络投影时置 true；普通 float32 舍入只记 `float32_adjusted`；零向量 `scale=1`。
- FOV 路径：先按原名义调用 selector；仅当原始名义映射无效、实际目标可见、其他输入有效时，用 `limit_command(raw)` 生成种子重试一次。两次调用共享同一绝对 deadline；重试优化目标是投影种子；`nominal_feasible/nominal_checks` 始终描述原始名义，种子检查单列 `execution_seed_*`。
- PI 的 `propose/commit` 限幅与抗饱和逻辑未改；`published()` 仍用实际发布值 `commit(actual)`。
- holding 发布位置指令（acceleration 为 NaN），mapping_wait 发布中性零加速度，fault 不发布；三者不走加速度执行门，`execution_constraints_checked=false`、`execution_validation=null`。

### 3. 诊断

`/sim/guidance/constraints`（`std_msgs/String` JSON）新增：

- `execution.{input_feasible,output_feasible,projected,float32_adjusted,scale,limit_reasons,fallback}`
- `nominal_mapping_valid/nominal_mapping_reason`
- `fov_retry_used`、`execution_seed_{feasible,checks,reason}`
- `execution_constraints_checked`、`execution_validation`

`nominal` 仍是原始 PN/名义分配；`guidance_reference` 仍是筛选后、PI 前的制导参考（PJ 蓝线）；`selected` 是最终 float32 候选；`executed` 是发布确认值。执行门不改变蓝线含义。

## 离线证据

### 构建与测试

- ROS 构建：`colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3`；3 个包成功。
- `colcon test --packages-select bearing_only_guidance_sim`：951 tests，0 errors，68 skipped；汇总为 2 failures，但唯一失败测试是 `test_sim_truth.py::test_layout_target_bindings_do_not_depend_on_target_model_name`（CTest 与 pytest 各计一次）。该失败由工作区既有 PlotJuggler 布局中的额外 `/sim/estimate/custom_drone_0/velocity` 输入触发，本次未修改 PlotJuggler 文件，属于既有工作区状态，不是执行门回归。
- 执行门相关聚焦测试：`test_execution_gate.py` 9 passed；`test_execution_mapping.py`、`test_static_constraints.py`、`test_acceleration_tracking.py`、`test_los_guidance.py`、`test_pn_guidance.py`、`test_pn_configuration.py`、`test_guidance_targets.py` 合计 323 passed（离线运行时）。
- `test_environment_manifest.py` 9 passed，覆盖三补丁清单与 `--check-patches` 新补丁路径。

### PX4 构建与补丁检查

- `cmake --build build/px4_sitl_default --target px4 -j$(nproc)`：成功，重新编译 `MulticopterPositionControl.cpp` 并链接 `bin/px4`。
- `bin/px4`：2026-11-04 20:10:10 +0900，58,470,880 bytes，SHA256 `e3d43d539318e05818099c059147fe564de9316b708f536fb998d5ea4e58ef83`。
- host 测试：`g++ -std=c++17 -Wall -Wextra -I src/modules/mc_pos_control src/modules/mc_pos_control/test/TiltLimitHandoverTest.cpp -o /tmp/tilt_limit_handover_test && /tmp/tilt_limit_handover_test` → `tilt limit handover tests passed`。
- 补丁检查：`environment_manifest.py ... --check-patches environment/patches` 退出 0；`px4.patch`、`gz-models.patch`、`px4-airborne-handover.patch` 均为 `already_applied`。

### 首帧原始指令回归

当前配置：`accel_max=60`、`tilt_max_deg=82`、`thrust_min=0.03`、`thrust_max=1`、`hover_thrust=1/6`、PI/FOV 关闭。首帧原始指令 `(4.1306,-55.9609,+21.2442)`：

- `envelope_reasons`：`mapping_invalid`（`a_D>g`，非正立映射）。
- `limit_command`：`(1.3906,-18.8391,+7.1518)`，`scale≈0.3366`，倾角 82°，推力≈0.3242，模长≈20.20。
- 水平分量约 18.9 m/s²；55 m/s 时阻力约 56.9 m/s²。该首帧投影不再触及最小推力，但明显减速仍可能存在，必须由实际推力和阻力解释。
- 回归测试保留此数值：`test/test_execution_gate.py::test_first_frame_projection_regression`。

## 尚未执行

以下需要用户手动 Acro→Offboard 飞行，当前**未执行**：

- 首次空中接管后 `takeoff_status.tilt_limit` 是否为 82°、不再出现 12°→82° 的 6.1 s 爬坡。
- 地面接管/地面起飞坡道、等待期间接地后恢复离地、低空 `ground_contact` 交接的 SITL 序列。
- 同工况 A/B/C（可选 D）对照：入口位置每轴 ±10 m；入口速度 NED 向量每轴 ±2 m/s 且方向角 ≤5°；姿态 ±5°；固定目标运动相位，入口目标位置每轴 ±5 m、速度每轴 ±2 m/s。每轮 `record_data:=true`，记录 truth/seeker/constraints/外部指令/PX4 执行状态。
- 指标：前 8 秒最低速度及发生时刻、`takeoff_status.tilt_limit`、`vehicle_attitude_setpoint` 俯仰、推力饱和占比、首次失视时间、侧向误差、首次接近最短距离。
- 历史 2026-11-04 会话没有完整 ROS/MCAP 记录，不能作为受控 A 组；修复改善必须由新采同工况样本支持。

## 残余与证据边界

- 最终门建模未饱和耦合映射、倾角、推力上下限和 `accel_max`；不包含 PX4 `_velocityControl()` 的竖直优先水平余量（`MPC_THR_XY_MARG` 默认 0.3）、姿态跟踪、电机/角速率饱和。
- 径向缩放保留名义侧向/前向比例，但会同时削弱侧向加速度；不重新分配，也不保证最终执行量仍“侧向最大化”。
- 执行门只消除超出本轮正立映射包络的指令；合法下降需求仍可能触及 `thrust_min`，目标几何也可能要求抬头；不得把“仍有减速/抬头”当作门失效。
- FOV 开启时，投影后重新复核视场可能把原候选判为不可行，holding 率可能上升；最终门不保证 FOV。
- PI 开启时，现有 PI 修正会改变合成方向；本轮只保证 PN 名义分配仍侧向优先、PI 输出经统一径向包线、发布值用于抗饱和。
- 本轮未增加阻力前馈/补偿，未调整 PN 增益、`closing_speed`、`forward_accel_min`、`startup_speed`、机体质量/阻力/推力上限或 `accel_max=60`；未新增控制参数、话题或消息。
- 构建和离线测试通过不等于飞行闭环有效；真实飞行验收仍未进行。

## Review 后续修复（本轮）

先备份后修改：`/tmp/bog_review_fix_20261104/` 保存目标文件副本、外部 PX4 `mc_pos_control/`、`px4-before.diff` 与仓库 `repo-before.diff`。这些是复现/恢复产物；源码、独立补丁和本报告需要保留。没有提交或推送，没有调整 PN 分配、阻力补偿、飞行参数或原始数据。

### 接管判定

先前 `_setpoint.timestamp` 可被 `generateFailsafeSetpoint()` 更新，因此不能证明订阅收到了本次使能后的真实轨迹。现在仅在 `_trajectory_setpoint_sub.update()` 成功时更新 `_received_trajectory_timestamp`，并清除 `_setpoint_is_internal`；内部 failsafe、停用清空和地面替代指令均标记 internal。消费 pending 需满足收到的时间戳非零、`received >= _time_position_control_enabled`、当前指令非内部替代。内部标记跨周期保留，真实轨迹到达才解除。原 failsafe 生成条件和执行路径不变，等待时每周期仍核对离地证据并可取消 pending。

| 对象 | 类别 / 单位 / 参考 | 来源与生效 |
|---|---|---|
| received / enabled | 控制判定，HRT 微秒，同一 PX4 时钟 | 订阅消息 / control-mode 使能边沿；重建 PX4 后新会话生效 |
| speed/estimate/m_s | 显示，m/s，NED 三轴速度模长 | 现有布局 velocity transform；仅修改测试 |
| FOV deadline | 控制计算预算，墙钟秒，绝对截止时刻 | 现有 solver_budget_ratio × GUIDANCE_PERIOD_S；两次调用共享，无参数变更 |

### 回归和证据

- PX4 host 测试通过，新增适配门回归：连续内部 failsafe 周期不消费 pending；旧真实轨迹不合格；较新内部指令不合格；真实新轨迹到达才初始化；等待过期仍取消。已有接地取消回归保留。
- Layout 允许 velocity 输入，并核对 speed transform 三轴输入、source/extra_sources、输出与模长表达式；禁止目标曲线依赖具体模型名的断言保留。
- FOV 新增 6 个分支：有效输入且原始映射无效时成功重试、重试失败、deadline 已耗尽、非法几何、不可见、原始映射有效。断言最多两次 select、共享绝对 deadline、种子取径向执行投影、原始 nominal/nominal_feasible/nominal_checks 不被覆盖、失败进入 holding（位置指令、加速度 NaN、execution 未检查）。
- 完整离线：`python3 -m pytest -q bearing_only_guidance_sim/test` → **832 passed, 68 skipped**；仅第三方 protobuf 弃用警告。使用项目已有 ROS 系统工具链，未安装 Python 依赖或迁移环境。
- PX4 `cmake --build build/px4_sitl_default --target px4 -j4` 成功；新二进制 SHA256：`086a8c66b38bfca89455f6e9ad1306d8686b582a4b20688c838f6385a1970f61`。上文旧二进制记录仅对应前次构建。
- ROS build：3 packages 成功。新会话 source 安装环境后，安装版 environment_manifest 的三个补丁均 `already_applied`，build_record_error 为 null；脚本、launch、config 共 **56 文件源码/安装版逐字节一致**，安装的独立 PX4 补丁亦一致。
- 日志集中在 `/tmp/bog_review_fix_20261104/`：`offline.log`、`px4-build.log`、`ros-build.log`、`colcon-test.log`、`colcon-results.log`、`installed-environment.json`。`focused-initial.log` / `focused.log` 是修正测试替身前的失败记录，最终结果以上述完整测试及 `retry.log` 为准。

验证到数学、消息与控制适配判定、离线集成和编译/安装层；本轮未启动未解锁 SITL，也未执行 SITL 飞行闭环或真实飞行。新会话须使用重建后的 PX4，按“尚未执行”中的 Acro→Offboard 条件检查首次 tilt_limit 和等待接地/过期序列；构建通过不替代飞行效果验收。

最终 colcon：**957 tests，0 errors，0 failures，68 skipped**。最终缩进核对后重新构建 PX4/ROS 并复查安装补丁，上述哈希对应最后构建。
