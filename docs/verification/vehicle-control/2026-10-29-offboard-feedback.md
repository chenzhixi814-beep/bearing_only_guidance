> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# Offboard 反馈门控与加速度衰减复查（2026-10-29）

实现入口：[guidance_node.py](../../../bearing_only_guidance_sim/scripts/guidance_node.py)、[acceleration_tracking.py](../../../bearing_only_guidance_sim/scripts/acceleration_tracking.py)。参数、公式和状态机见 [设计文档](../../history/2026-11-08-retired-acceleration_tracking.md)。原始日志、配置与复算脚本集中于 本轮产物（`artifacts/2026-10-29-offboard-feedback/`；原始产物已清理，仅保留报告）（仅本地归档，未纳入版本库）。验证时未提交、未推送，未修改 PX4、PN 公式或阻力模型，也未增加阻力前馈。

## 如何使用和判断生效

在工作区根目录按项目原命令构建、source 安装环境并启动新会话。已有进程不热更新。

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

PJ 始终使用 `IMU_Data.pj4.xml` 或 `IMU_Data_camera_up.pj4.xml`。有效输入且未接管时，六张图的绿色 command 与蓝色导引参考重合；此时 JSON `command_source=open_loop_preview`、`executed=null`，PX4 轨迹仍不发布。armed + Offboard、tracking 且轨迹成功发布后，绿色为同一条实际指令，来源为 `closed_loop_execution`；禁用 PI 时为 `open_loop_execution`。holding/fault 不发布 command 新样本，来源为 `unavailable`，不要把 PJ 留下的旧点当作新执行记录。

原先的两份 startup 布局及操作说明已删除。FRD 的蓝线与绿线统一使用同一姿态旋转，避免相同 NED 向量因为真值/估计姿态差异而不重合；FRD 本身仍会随机体转动，判断衰减优先使用同时间 NED 分量与向量模长。

## 修复与审计结论

| 类别 | 证据与结论 |
|---|---|
| 实现错误 | 原 `integrate=False` 只关闭积分，比例项仍参与未接管预览。现未接管完全旁路 PI，清零控制状态。退出接管原先清空 IMU/低通，现只清控制与执行历史，观测健康检查连续。发布异常立即丢弃待提交状态。 |
| 反馈/显示 | 重力处理为 `R_NB f_B + [0,0,g]`；参考点是 base_link 惯性质心，同点校验通过。FRD 显示口径已统一。样本配对显示动态低通滞后明显，未发现重力重复添加或严重符号错误。 |
| 补偿响应 | 误差符号、参考零阶保持、按新采样积分、首次接管零 dt、重复样本不重复提交、成功发布后积分提交均通过验证。恒定扰动能消除，不意味着随速度平方增长的阻力也能实时补足。 |
| 能力限制 | 模长、倾角及非朝上姿态请求会触发外层约束。当前 30 m/s² 指令上限不等于电机推力上限。历史及本轮 ULog 的分配采样未报告推力/力矩无法实现；不能用外层可行性代替真实姿态瞬态验收。 |

新诊断独立记录 `limit_reasons`、`integration_reason`、`commit_reason`、`reset_reason`、`guidance_reference`、`reference_at_sample`、`current_reference` 和成功提交的 `actual_command`。反算继续使用最终发送指令减去未限幅 PI 请求，并在提交时纳入实际 float32 表示；控制增益和上限没有为修复逻辑而改变。

## 参数与会话身份

开始工作时没有运行中的 PX4/Gazebo；domain 0 中的 Python 进程是 ROS CLI daemon，没有停止它。最近历史会话路径为 `~/.ros/log/2026-10-29-01-43-48-988544-lazzy-3308762`，其配置、启动参数和退出状态已保存，不能称为仍在运行的会话。

| 配置 | PN gain | legacy_forward_accel / accel_max | 跟踪参数 |
|---|---:|---:|---|
| 最近历史会话 / 本轮基线 | 6 | 20 / 20 m/s² | kp=0.15，ki=0.5 s⁻¹，低通 2 Hz，发送上限 30 m/s² |
| 2026-10-28 旧基线 | 1 | 5 / 5 m/s² | 跟踪参数相同 |

`latest-session-guidance.resolved.yaml` 与 `baseline-5-guidance.yaml` 分开存档。旧 5 m/s² 的误差改善结论不用于本轮 20 m/s²。

新会话安装配置及源码哈希见 `installed-identity.json`，解析配置和同点校验见 `resolved-validation.json`。PX4 读回及 ULog 一致：`MPC_ACC_DECOUPLE=0`、`MPC_THR_HOVER≈1/6`、`MPC_THR_MIN=0.03`、`MPC_THR_MAX=1`、`MPC_TILTMAX_AIR=82°`、`THR_MDL_FAC=1`。已检查 `command_accel_max >= accel_max`。这证明映射配置一致，不证明内层瞬态无误差。

## 数学、时间同步和状态保护

专项测试覆盖重力/自由落体/旋转、SLERP、禁止未来姿态与外推、采样年龄、负相对时间、重复/乱序/clipping、复位、首次接管、退出与再次接管、大误差预览、Offboard 未 armed、保持、反馈超时、发布失败、退出饱和、分别识别积分/补偿/模长/倾角/推力限制，以及分析器按反馈采样时刻配对和使用筛选后参考。数学测试不是飞行效果验收。

未解锁隔离会话：domain 183、独立 Gazebo partition、禁用 GUI/QGC/Bridge；最终关闭无关相机组件。1001 组 NED、1001 组 FRD 同时间配对，蓝绿差值为 0；command 1001 条，PX4 轨迹 0 条，armed/Offboard 均 false，ready 出现，干净退出。计数不是采样率：IMU 仿真采样、DDS 接收、50 Hz 控制和 PJ 刷新必须分别对待。

第一次未解锁会话的相机 Bridge 在退出时段错误，保留于 `unarmed-camera-shutdown/`；不算干净退出。随后最终会话干净退出。复测脚本首次因把 `ros/latest` 符号链接重复计为第二个会话而触发断言；已改为路径去重，原错误控制台保留，最终独立核验在 `unarmed-validation.json`。

## 恒定参考与平方阻力

复算入口为 [audit_acceleration_drag.py](../../../bearing_only_guidance_sim/scripts/audit_acceleration_drag.py)。输入使用最近会话的整机标定质量 1.2309012 kg、阻力系数 0.02313784476670373 N/(m/s)² 和真实控制器配置。仅模拟平动：`a = command - (c/m)|v|v`；没有姿态、电机动态或拖曳前馈，不能称为 PX4/Gazebo 飞行。

参考固定 NED `[20,0,0]` m/s²，20 ms 步长，12 s 仿真时间。记录速度、参考、滤波反馈、实际加速度、PI、积分、各项约束与维持参考所需的 `reference + drag` 指令。

- 所需指令仍可行、实际输出尚未限幅时，峰值误差已约 6.98 m/s²，证明补偿响应不足可以先出现。
- 1.32 s 起，维持 20 m/s² 所需指令已超过能力；2.54 s 时 PI 输出才首次触及发送模长上限。**没有限幅标志不代表当前参考在当前速度下仍可实现。**
- 指令上限为 30 m/s²，纯水平保持 20 m/s² 的可行速度边界约为 `sqrt((30-20)/(c/m))=23.1 m/s`。
- 最终速度约 39.95 m/s，阻力加速度接近 30 m/s²，净加速度趋零；积分约 16.80 m/s²，不是被清零。发送模长限幅占 78.83%。

模型日志与汇总为 `quadratic-drag.jsonl`、`quadratic-drag-summary.json`；阶段样本为 `quadratic-drag-phases.json`。该结果解释了可能同时存在的补偿滞后和能力限制，不能将其数值直接套到三维 PN 过靶轨迹。

## 20 m/s² 隔离飞行对照

资源空闲后，在独立 domain/partition 会话中运行已有飞行验证工具；只对本次创建的 SITL 解锁、起飞、进入 Offboard、请求降落，再 SIGINT 关闭本次 launch。未操作用户历史会话。相同默认机体、固定点 ENU `(60,0,60)` m、真值 PN、FOV 约束关闭、12 s tracking 仿真窗口；只改变 enabled，两个会话均无 tracking fault 且干净退出。初始接管位置/姿态与 DDS 到达顺序略有差别，单次对照不是统计结论。

| 指标 | 关闭 PI | 开启 PI（基线） |
|---|---:|---:|
| N/E/D RMSE，m/s² | 4.498 / 8.573 / 4.421 | 4.061 / 9.219 / 5.505 |
| 平均补偿模长，m/s² | ≈0 | 6.171 |
| 外层限幅比例 | 0%（旁路不施加跟踪限幅） | 39.97% |
| 首次接近采样最短距离，m | 0.1248 | 0.0876 |
| 首次接近弦插值距离，m | 0.00116 | 0.01428 |
| 全窗口失视比例 | 100% | 95.63% |

弦插值是采样间线性估计，不是毫米级真实碰撞精度。上表窗口包含过靶和转向，末 2 秒不是稳态窗口。全量分轴趋势、末窗口偏差、限幅原因及首次接近结果见 `comparison-20.json`；分析器另外报告截至首次接近的窗口，用于调参比较。视觉失视很高，不能宣称视觉拦截验收。

基线 tracking 外层请求超限原因：发送模长 6.15%、倾角 18.61%、非朝上映射无效 15.21%，原因可重叠；最终倾角贴边约 33.82%。ULog 采样实际最大倾角约 81.84°、推力请求模长最大 0.624、单电机控制最大 0.682，62 条分配采样未报告推力或力矩无法实现。低频日志可能漏掉短瞬态；推力/电机字段是请求或分配值，不是测得的旋翼推力。

历史 ULog 指令也达到 30 m/s²，实际倾角峰值约 83.82°（超过 82°请求限制），说明瞬态姿态不能仅凭静态映射保证。历史统计跨多个接管区间，不将起止时间差当作连续飞行时长。

## 反馈配对与滤波

`audit_feedback.py` 从本轮 ULog 的 IMU 比力和 SLERP 姿态重建未滤波 NED 运动加速度，再按原采样时间配对 Gazebo 真值；控制器实际使用的滤波反馈来自 JSON，重复反馈时间戳去重。离线重建不模拟 DDS 到达顺序。

| 基线 2 Hz，N/E/D | 未滤波重建 − 真值 | 控制滤波反馈 − 真值 |
|---|---:|---:|
| RMSE，m/s² | 0.267 / 0.365 / 0.331 | 1.521 / 2.577 / 2.071 |
| 均值偏差，m/s² | 0.042 / 0.110 / 0.015 | 0.030 / 0.229 / -0.031 |
| 样本 / 最大配对差 | 3086 / 8 ms | 618 / 4 ms |

未滤波差仍包含姿态估计误差、IMU 积分/噪声和时间配对误差；滤波项额外包含低通滞后，不能把后者全称为传感器偏置。2 Hz 一阶低通时间常数约 79.6 ms。NED 配对与重力单元测试共同支持反馈口径基本正确，但不是全工况传感器标定。

## 用户授权后的单变量调参

用户后续允许尝试制导和滤波参数，因此在上述基线完成后增加以下试验；不是把多项变化同时应用到默认配置。唯一配置入口仍是各次传入的 `guidance.yaml`，安装后的 launch 将其解析归档。配置差异断言见 `tuning-single-variable-check.json`，全部结果见 `tuning-results.json`。

| 涉及参数 | 类别 / 单位 / 坐标参考 | 本轮试验 |
|---|---|---|
| acceleration_tracking.feedback_cutoff_hz | 观测，Hz；NED 运动加速度，base_link 惯性质心 | 基线 2 → 5；只影响反馈低通 |
| acceleration_tracking.ki | 控制，s⁻¹；同一 NED 参考点 | 在 5 Hz 组上 0.5 → 1.0 |
| methods.pn_truth.gain | 控制，无量纲；NED PN 侧向分量 | 从原基线 6 → 3 |
| methods.pn_truth.legacy_forward_accel | 控制，m/s²；沿 NED LOS 的固定前向加速度 | 从原基线 20 → 10，公共 accel_max 仍为 20 |

当前 `pn_truth` 使用同步真值，不使用 LOS 估计器的 alpha/beta 滤波；改变这些滤波参数不会影响本轮闭环，因此保持。旧 closing_speed 分配字段也不在当前 legacy PN 路径内。所有上限、kp、阻力和机体参数不变。

主要评价窗口固定为接管至首次接近，避免过靶转向淹没首次接近效果；并保留完整 12 s 的误差、峰峰值、趋势与限幅统计。向量 RMSE 为 `sqrt(mean(||a_ref-a_actual||²))`，不是逐轴 RMSE 的平均。

| 单变量试验 | 首次接近前向量 RMSE，m/s² | 该窗口限幅 | 接近用时，仿真 s | 结论 |
|---|---:|---:|---:|---|
| 原基线 20，两次 | 10.734 / 10.728 | 23.03% / 23.49% | 3.292 / 3.316 | 复测稳定，保留为原问题基线 |
| 低通 5 Hz | 10.673 | 24.55% | 3.324 | 反馈滞后下降，实际跟踪改善不足 1% |
| 5 Hz + ki=1 | 10.777 | 39.88% | 3.252 | 积分增益加倍提高限幅比例，没有改善误差，不采用 |
| PN gain=3，低通仍 2 Hz | 10.592 | 23.95% | 3.328 | 约 1.3% 改善，不足以据此替换默认值 |
| 前向 10，两次 | 4.600 / 4.761 | 0% / 0% | 4.564 / 4.556 | 可作为较低需求的跟踪试验配置，接近更慢 |

5 Hz 反馈相对真值的 N/E/D RMSE 为 0.762/1.341/1.140 m/s²，约为 2 Hz 的一半；对应时间常数 31.8 ms。这是测量动态滞后的改善，不等于运动跟踪改善；5 Hz 组 61 条分配日志中有 1 条推力未完全实现，因此也没有据此上调默认截止频率。增大积分无法解决所需指令超过能力的问题。

前向 10 的两次 N/E/D 首次窗口 RMSE 为 0.508/3.747/2.620 和 1.067/3.735/2.754 m/s²；完整窗口仍有约 5.34%/6.15% 限幅，均在首次接近之后。其参考需求比 20 低，不能把绝对误差下降全部归功于控制器改善。两次首次窗口失视均为 100%，弦插值距离约 0.00024/0.00050 m，仅是离散插值估计；依然不是视觉拦截精度证明。

**本轮默认 YAML 保留原基线。** 推荐后续学习/跟踪试验先用已复测的 forward-10-guidance.yaml（`artifacts/2026-10-29-offboard-feedback/forward-10-guidance.yaml`；原始产物已清理，仅保留报告），用更慢接近换取补偿余量；不把仅两次、单目标真值工况的结果推广为通用默认。该候选只降低固定前向加速度，保持 2 Hz 和原 PI 增益。

启动候选的新会话（正常人工操作，无自动解锁）：

```bash
source /opt/ros/lyrical/setup.bash
source /home/lazzzy/Projects/ros2_ws/install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_config:=/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/docs/verification/artifacts/2026-10-29-offboard-feedback/forward-10-guidance.yaml
```

复现隔离飞行时使用 `test/manual_los_flight.py` 新增的 `--guidance-config <候选.yaml>`，与原 `--tracking on/off` 独立；工具会复制完整配置进入本次目录。此工具会自动解锁和切模式，只用于没有其他 PX4 会话时创建的隔离试验，不用于用户运行中的会话。先用试验配置，不覆盖基线源 YAML。

## 交付与保留

- 构建通过；最终专项 47 项通过。最终 colcon 汇总 674 tests、0 errors、0 failures、64 skipped，见 `colcon-test-result.log`；原可选集成用例仍跳过，本轮另执行了未解锁及八个隔离飞行会话。
- 安装 SHA256 已复核，所有候选新会话的解析配置与传入快照一致，八次飞行均无 tracking fault、干净退出。逐组 ULog 分配采样均未报告力矩无法实现；关闭 PI 组约 6.45%、5 Hz 组约 1.64% 的分配样本报告推力未完全实现，其余组为 0，见 `tuning-telemetry.json`。最后的异常处理细化只避免“轨迹已成功发送后，监视发布失败”被误记为轨迹失败；由新增回归覆盖，正常飞行控制路径不变。
- 需保留的源文件：控制器/节点/分析器/平方阻力审计脚本、测试、两份完整 PJ 布局和设计/操作文档。
- 结果与复现资料：配置快照、`*-summary.json`、`tuning-results.json`、`comparison-20.json`、配对结果、安装哈希和测试日志；原始 JSONL、ULog、生成 SDF、PX4 rootfs 均在产物目录，仅用于复算，不是项目源代码。目录较大，本轮没有自动清理任何用户数据。
- 验证边界：已到数学、时间配对、状态保护、安装身份、未解锁消息及隔离真值飞行对照层；没有完成视觉闭环、统计稳定性、全工况飞行验收，也没有证明任何候选能持续实现超过发送能力的参考。
