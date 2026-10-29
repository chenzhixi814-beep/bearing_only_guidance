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
| command_accel_max | 控制 | m/s²；补偿后发送加速度模长上限 |

默认数值仅在 YAML 维护。`accel_max` 继续限制导引参考，机体倾角、推力和悬停标定继续来自原有机体配置及 SDF 标定。启用时要求 `command_accel_max >= accel_max`；增益为保守试验初值，未完成实际带宽标定。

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

`envelope` 先施加发送指令模长上限，再沿悬停到请求的加速度射线收缩，通过现有 `acceleration_attitude()` 的 PX4 映射二分恢复满足倾角、最小与最大归一化推力的加速度，并独立复核。该保守径向投影不追求距离请求最近的边界解，也不声称等同于 PX4 内部所有饱和分配。对实际 ROS float32 表示再次复核，必要时沿射线留微小余量；限幅状态忽略 1e-5 m/s² 以下的舍入差。

启用视场约束时，以发送指令的独立模长上限重新检查补偿后的最终指令，包括视场、速度、倾角、推力、jerk、yaw rate；沿用上一条实际发布指令作为变化率参考。最终复核失败进入既有位置保持，不再次求解以绕过约束。

`propose()` 仅形成待提交状态；`published()` 只在轨迹 `publish()` 成功返回后提交积分，并按实际 float32 指令修正反算值，记录执行历史。预览、重复采样、位置保持和发布异常均不积累积分。发送监视向量也只在实际发布后生成。

进入 holding 清除积分、参考历史和待提交状态，保留仍有效的观测缓存以维持位置保持的健康检查。退出 armed+Offboard、时间回退、姿态/局部估计重置、观测会话重置及其他故障清除全部跟踪缓存。任何反馈失效在接管前阻止 ready、停止心跳；接管中进入既有 fault 锁定，停止心跳与轨迹，须人工切出 Offboard 后重入。不会静默转开环。

## 监视与验证边界

原 `acceleration_setpoint` / `_frd` 保留 PI 前的导引期望含义，Gazebo 实际运动加速度话题不变。反馈向量使用 IMU 原测量时间，发送向量使用控制时间；FRD 发送监视使用当前可用 PX4 姿态旋转，缺少有效姿态则不发布该向量。它与 Gazebo 真值姿态旋转的 FRD 数据可能存在估计差异。

两份 PJ 布局的 `acceleration_comparison` 页保留六张轴向图，蓝色期望、绿色发送、红色真值；新增 `acceleration_feedback` 页对比 NED 滤波反馈与真值。JSON 包含反馈年龄、参考匹配、误差、PI、积分、限幅、反算和提交状态。

数学与保护测试运行 `test_acceleration_tracking.py`。简化对象的恒定扰动与饱和退出验证不能替代 PX4/Gazebo 飞行验收。反馈采样率、DDS 接收率、50 Hz 仿真控制率和 PJ 界面刷新率是不同概念；以样本时间戳计算误差与积分。

真实会话由用户人工解锁及切模式。比较旁路与启用时使用同一算法、目标工况及参数快照，只改变 enabled；通过既有 `record_guidance_comparison.py` 归档参数、JSON 和首次接近/失视。固定评价包括仿真时间上的分轴 RMSE、稳态偏差、峰峰振荡、补偿与饱和比例、首次接近最短距离与失视。不可实现的受限工况单列，不能要求饱和指令被准确实现。

### 未接管时的 PJ 加载

发送指令话题在未接管时没有样本，当前 PJ 的交互布局加载会提示缺少六条曲线。使用同目录的 `IMU_Data_startup.pj4.xml` / `IMU_Data_camera_up_startup.pj4.xml` 可先显示期望、真值及反馈；它们保留六张轴向图，省略发送曲线。收到真实发送指令后再加载原完整布局。详见 [布局加载说明](../../plotjuggler/README.md)。此显示兼容措施不改变发送话题的有效性语义。
