> 历史实现：2026-11-08 起停止作为当前运行说明。当前实现见[姿态三模式](../design/command_modes.md)。

# 加速度跟踪控制器

`guidance_node` 内的低带宽 PI 用 PX4 IMU 反馈修正导引参考，通过原有 PX4 加速度接口输出。不增加节点，不修改 PX4，无阻力前馈。入口为 [acceleration_tracking.py](../../bearing_only_guidance_sim/scripts/acceleration_tracking.py)，生命周期与发布入口为 [guidance_node.py](../../bearing_only_guidance_sim/scripts/guidance_node.py)。

## 参数与坐标

唯一用户配置为 `guidance.yaml` 的 `acceleration_tracking`，启动时归档到 `guidance.resolved.yaml`。默认启用；`enabled: false` 恢复原开环路径。更改后构建并启动新会话，已有进程不会热更新。

| 参数 | 分类 | 单位与意义 |
|---|---|---|
| enabled | 控制 | 布尔；是否闭合加速度跟踪环 |
| kp | 控制 | 无量纲；三轴统一比例增益 |
| ki | 控制 | s⁻¹；三轴统一积分增益 |
| feedback_cutoff_hz | 观测 | Hz；一阶反馈低通截止频率 |
| correction_max | 控制 | m/s²；PI 总补偿模长上限 |
| integral_max | 控制 | m/s²；积分补偿模长上限 |

默认数值仅在 YAML 维护。`accel_max` 继续限制导引参考，机体倾角、推力和悬停标定继续来自原有机体配置及 SDF 标定。PI 后同样使用公共 `accel_max`；增益为保守试验初值，未完成实际带宽标定。

内部参考、反馈、误差及积分均采用 NED（北、东、下），加速度单位 m/s²，时间为仿真 ns。参考点沿用当前项目的 `base_link` 惯性质心，**不是多连杆整机总质心**。`truth_system.cpp` 对该点输出运动加速度；自定义机体生成器也将 IMU 放在该点。启动时检查最终 SDF 的 IMU 与惯性质心同点、安装旋转为零，拒绝未知参考系、非同点或多个 IMU；无任意杆臂补偿。检查结果归档为 `acceleration_tracking_origin.json`。运行节点直接启动的调用方须自行保证同点条件；标准 launch 已执行此校验。

## 反馈与时间同步

订阅 `/fmu/out/sensor_combined`、`vehicle_attitude` 和原有局部状态，控制反馈不读取 Gazebo 真值。

加速度采样时刻为 `(timestamp + accelerometer_timestamp_relative) × 1000`。相对时间无效值、clipping、非有限数、校准计数变化和时间回退均触发失效。重复时间戳不再处理。姿态复用 `AttitudeBuffer`，以 `timestamp_sample` 建立缓存；只用当前仿真时间之前的姿态，精确命中或 SLERP 插值，禁止外推，括区最长 100 ms。

对 FRD 比力 `f_B`，采用姿态 `R_NB`：

```text
a_N = R_NB(t_sample) f_B + [0, 0, g]
alpha = 1 - exp(-2 pi cutoff_hz dt_sample)
feedback += alpha (a_N - feedback)
```

因此静止时比力为 `[0,0,-g]`，恢复运动加速度为零；自由落体比力为零，恢复为 `[0,0,g]`。重力只加一次。低通首样本直接初始化，后续只由新采样推进。反馈年龄不得超过 100 ms。

## PI、限幅及提交

保存最近控制时刻的导引参考（采用静态筛选后、PI 前的参考），对测量采样时刻使用最近不晚于该时刻且年龄不超过 100 ms 的参考，采用零阶保持。没有匹配参考时不构造新误差积分；当前指令前馈仍为当前参考。

```text
error = reference_at_sample - filtered_feedback
I_trial = norm_limit(I + ki error dt_sample, integral_max)
PI = kp error + I_trial
unlimited = current_reference + PI
command = envelope(current_reference + norm_limit(PI, correction_max))
I_next = norm_limit(I_trial + (command - unlimited) dt_sample, integral_max)
```

反算增益固定为 1 s⁻¹，采样积分步长最多 100 ms。首次接管 `I=0`，首个提交样本建立积分时间基准。比例项也不会因重复采样改变误差；当前参考仍可随控制周期改变。

`ki=0` 表示真正的 P 控制器：不累加积分，反算和提交时的 `(实际-指令)` 修正都被跳过；`kp`、`feedback_cutoff_hz`、`correction_max`、`integral_max` 仍须为正。该模式用于离线/飞行对照区分 P 与 PI，不改变默认 `ki=0.5`。

`envelope` 先施加发送指令模长上限，再沿悬停到请求的加速度射线收缩，通过现有 `acceleration_attitude()` 的 PX4 映射二分恢复满足倾角、最小与最大归一化推力的加速度，并独立复核。该保守径向投影不追求距离请求最近的边界解，也不声称等同于 PX4 内部所有饱和分配。对实际 ROS float32 表示再次复核，必要时沿射线留微小余量；限幅状态忽略 1e-5 m/s² 以下的舍入差。

启用视场约束时，以发送指令的独立模长上限重新检查补偿后的最终指令，包括视场、速度、倾角、推力、jerk、yaw rate；沿用上一条实际发布指令作为变化率参考。最终复核失败进入既有位置保持，不再次求解以绕过约束。

`propose()` 仅形成待提交状态；`published()` 只在轨迹 `publish()` 成功返回后提交积分，并按实际 float32 指令修正反算值，记录执行历史。预览、重复采样、位置保持和发布异常均不积累积分。接管中的发送监视向量只在实际发布后生成；未接管时完全旁路 P/I，发布筛选后的开环参考。

进入 holding 清除积分、参考历史和待提交状态，保留仍有效的观测缓存以维持位置保持的健康检查。退出 armed+Offboard 仅清除控制状态和执行历史，保留 IMU 同步与低通；时间回退、姿态/局部估计重置、观测会话重置及其他故障清除全部跟踪缓存。任何反馈失效在接管前阻止 ready、停止心跳；接管中进入既有 fault 锁定，停止心跳与轨迹，须人工切出 Offboard 后重入。不会静默转开环。

## 监视与验证边界

原 `acceleration_setpoint` / `_frd` 保留 PI 前的导引期望含义，Gazebo 实际运动加速度话题不变。反馈向量使用 IMU 原测量时间，发送向量使用控制时间；FRD command 与蓝色参考使用同一姿态旋转（truth 方法用同步真值姿态，LOS 方法用有效 PX4 姿态），缺少有效姿态则不发布该向量。LOS 方法与 Gazebo 真值姿态旋转的 FRD 数据可能存在估计差异；NED 同轴且按采样时间配对是优先比较口径。

两份 PJ 布局的 `acceleration_comparison` 页保留六张轴向图，蓝色期望、绿色发送、红色真值；新增 `acceleration_feedback` 页对比 NED 滤波反馈与真值。JSON 包含反馈年龄、参考匹配、误差、PI、积分、限幅、反算和提交状态。

数学与保护测试运行 `test_acceleration_tracking.py`。简化对象的恒定扰动与饱和退出验证不能替代 PX4/Gazebo 飞行验收。反馈采样率、DDS 接收率、50 Hz 仿真控制率和 PJ 界面刷新率是不同概念；以样本时间戳计算误差与积分。

真实会话由用户人工解锁及切模式。比较旁路与启用时使用同一算法、目标工况及参数快照，只改变 enabled；通过既有 `record_guidance_comparison.py` 归档参数、JSON 和首次接近/失视。固定评价包括仿真时间上的分轴 RMSE、稳态偏差、峰峰振荡、补偿与饱和比例、首次接近最短距离与失视。不可实现的受限工况单列，不能要求饱和指令被准确实现。

### command 来源与诊断

未接管时 `command_source=open_loop_preview`，有效输入下绿色与蓝色重合。接管后只有成功发布才置 `closed_loop_execution`（关闭跟踪时为 `open_loop_execution`）；保持、故障、尚未成功发布时为 `unavailable`，不发布 command 新样本。`executed` 保留实际轨迹记录，不用预览填充。两份完整 PJ 布局用于所有阶段。

`guidance_reference` 是筛选后、PI 前的参考，也是 PJ 蓝线（制导期望）；`selected` 是最终 float32 候选，`executed` 是发布确认。最终执行门只对候选做径向包线恢复，不改变蓝线含义；`execution.projected` 不把普通 float32 舍入算作物理投影。`reference_at_sample` 是闭环误差实际使用的历史参考，`current_reference` 是本周期前馈。`limit_reasons` 分别记录积分模长、总补偿模长、发送模长、倾角、最小/最大推力或映射失效；这些是各级请求超限原因，并不等于 PX4 执行器饱和。`integration_reason`、`commit_reason`、`reset_reason` 解释积分时间与生命周期。`actual_command` 记录成功提交的 float32 指令。

平方阻力增长审计见 [本轮验证](../design/../verification/vehicle-control/2026-10-29-offboard-feedback.md)。简化模型中的恒定加速度要求速度持续增长，阻力随速度平方增加，不能用恒定扰动收敛测试证明这种工况无稳态误差。不得把 5 m/s² 基线结果用于当前 20 m/s² 工况。

`command_accel_max` 已删除；旧配置需移除该字段并使用公共 `accel_max`。计算与发送检查见 [公共预算说明](2026-11-08-retired-unified_acceleration_budget.md)。
