> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 当前自动制导速度与加速度限制审计

结论：当前 PN 自动制导约 28–30 m/s 的速度平台，主要符合“前向加速度需求最多
15 m/s² + 二次阻力 + 加速度 PI 关闭”的平衡，而非 PX4 的 30 m/s 硬速度上限。
本轮只读检查源码、安装配置、已结束会话参数与 ULog，未修改控制配置、启动仿真或飞行。

## 范围及参数

核对时源文件与最近会话 `2026-11-01-01-23-26-301939-lazzy-2407669` 一致：
PN truth=true，closing_speed=50，forward_accel_max=15，accel_max=30，
FOV=false，PI=false，acceleration_decoupled=false。
PX4 本地 checkout HEAD `605e82136d`；本机有既有未提交修改，本轮不改动。
没有发现运行中的 PX4 或 guidance 进程，因此读取完成会话的实值，不声称当前在线读回。

| 参数 | 分类、单位与含义 | 唯一配置源及当前效果 |
|---|---|---|
| `methods.pn.closing_speed=50` | 控制目标；LOS 相对径向接近速度，m/s | guidance.yaml；不是绝对速度上限，也不保证达到 |
| `methods.pn.forward_accel_max=15` | 控制；沿 LOS 前向需求上限，m/s²，NED 向量分配 | guidance.yaml；当前近直线加速瓶颈 |
| `accel_max=30` | 控制；名义三轴加速度模长额度，m/s² | guidance.yaml；PN 侧向优先分配，前向仅用余量 |
| `acceleration_tracking.command_accel_max=30` | 控制；PI 执行加速度模长限制，m/s² | guidance.yaml；PI 当前关闭，不生效 |
| `speed_max=60` | 控制参数；PX4 水平速度设定值上限，m/s | custom_drone.yaml；当前加速度接口不提供实际速度硬包络 |
| `speed_max_up/down=40` | 控制参数；上升／下降速度设定值上限，m/s | custom_drone.yaml；同样不裁剪纯加速度轨迹的实际速度 |
| `tilt_max_deg=82`、`thrust_max=1`、`thrust_min=.03` | 控制；倾角 deg、归一化推力 | custom_drone.yaml；PX4 执行仍生效；PI 开启时也由 PI 自身检查 |
| `drag_coefficient=.02313784476670373` | 仿真动力学；N/(m/s)²，世界速度，质心施力 | custom_drone.yaml；各向同性二次阻力，不是显示参数 |
| `mass_kg=1.2309012` | 仿真动力学；kg，整机质量 | custom_drone.yaml 的 airframe，启动模型标定再次确认 |
| `level_speed_m_s=55.5556` | 理论参考，m/s | custom_drone.yaml；不是速度控制器设定，也不会自动重算阻力 |

这些值启动时加载；本轮未调参。源码配置修改需重建并在新会话 source；
外部配置需重启。判断实际生效应看会话 resolved、PX4 读回及实际 setpoint，不能只看源 YAML。

## 我方制导链的限制

入口 `scripts/pn_math.py:acceleration()`：

`a_forward_demand = min(15, max(startup_reserve, 3*max(50-Vc, 0)))`。

侧向为 `N*max(Vc,0)*u_dot`，优先分配总额度 30；前向再取球形剩余额度。
所以合加速度可接近 30，但沿 LOS 的前向部分最多 15，转弯时还可能更低。
`closing_speed` 是相对目标的径向速度，不能与三维自身速度模长混用。

pursuit 的 speed=20 是速度误差律目标，parallel_truth 的 closing_speed=10 与目标速度
共同形成期望速度；二者同样经名义 accel_max 限幅，均不是当前默认 PN 的速度上限。

FOV 筛选当前关闭。即使开启，它也不检查速度或能力上限，且可把加速度修正到名义额度外。
PI 关闭时不会执行 PI 的 30 上限或倾角／推力预限幅。
PI 开启时会执行补偿、积分上限、command_accel_max 及自身倾角／推力限幅，最终仍需 FOV 复核。

## PX4 是否另有限制

有，但要区分速度／轨迹生成参数与实际执行限幅。
本地 `PositionControl.cpp:127–155` 显示：位置和速度为 NaN 时，位置／速度控制项
不加到加速度指令上；速度设定值限幅不会主动生成制动来限制实际速度。
本项目 `guidance_node.py` 正是 position/velocity=NaN，只发布 acceleration/yaw。
这也符合 [PX4 官方 Offboard 接口说明](https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/flight_modes/offboard.md)。

- `MPC_XY_VEL_MAX=60`，`MPC_Z_VEL_MAX_UP/DN=40` 为会话读回实值。
  不是 30；也不是当前纯加速度 Offboard 的实际速度保护器。
- ULog 的 `MPC_ACC_HOR_MAX=5`、`MPC_ACC_UP_MAX=4`、`MPC_ACC_DOWN_MAX=3`
  仍为这些数值，但它们用于对应内部轨迹生成／飞行任务；本地 PositionControl 加速度
  入口不按它们裁剪外部加速度。不能把这些数字当当前 Offboard 最大加速度。
- `_accelerationControl()` 用加速度映射姿态／推力，并按 `_lim_tilt` 限制倾角。
- `_velocityControl()` 在映射后限制垂直／水平推力分配，使总推力不超过 `MPC_THR_MAX`，
  并保留最小推力等处理。因此能力饱和仍会改变执行结果。
- 更内层还有姿态／角速率控制、力矩／电机分配和电机最大转速，限制姿态响应与实际推力。

本地证据入口：`/home/lazzzy/Projects/PX4-Autopilot/src/modules/mc_pos_control/PositionControl/PositionControl.cpp`，
`MulticopterPositionControl.cpp` 的 `setTiltLimit/setThrustLimits/setVelocityLimits`；
轨迹平滑加速度参数在 `GotoControl/GotoControl.cpp` 等内部任务使用。

## 为何在约 30 m/s 平台

PX4 这条加速度接口进行饱和前的姿态／推力映射，本身不为未知外力提供完整净加速度闭环。
位置／速度设定值为 NaN，PX4 速度 PID 不会代替外层 PI 补偿空气阻力。
所以当前指令 15 m/s² 并不表示飞机净增速始终为 15 m/s²。

仿真插件 `src/quadratic_drag.cpp` 在质心施加：

`F_drag = -c * |v| * v`。

在近水平、前向指令约等于速度方向、推力跟踪理想的简化工况：

`dv/dt ≈ a_command - (c/m)*v²`。

恒定前向指令 15 对应：

`v_balance = sqrt(m*15/c) = 28.2485 m/s`。

在 30 m/s 时，仅阻力就对应 **16.9177 m/s²** 减速度，已超过前向指令额度 15。
由于 LOS 侧向项、爬升／下降、重力投影和跟踪瞬态，实际不要求恰好停在 28.2485。

| 速度 | 当前二次阻力对应减速度 |
|---|---:|
| 20 m/s | 7.519 m/s² |
| 30 m/s | 16.918 m/s² |
| 40 m/s | 30.076 m/s² |
| 50 m/s | 46.994 m/s² |

因此只把 closing_speed 从 45 提到 50，或只提高 accel_max 而仍保留 forward_accel_max=15，
都不能解除这个近直线平台。即使前向上限提高到 30，当前模型的简化平衡也只有约 39.95 m/s。
若目标是水平 50 m/s，稳态抗阻本身约需 46.99 m/s² 的等效水平推力加速度，
还没有给净增速、转弯和姿态误差留余量。这不等于建议直接把参数改成 47。

推重比 6、满推力且能维持水平高度的理论水平推力加速度约为
`g*sqrt(6²-1)=58.02 m/s²`；82° 倾角对应 `g*tan(82°)=69.78 m/s²`，
因此此简化水平满能力工况先受推力限制。结合当前阻力可推得理论参考平飞速度55.56 m/s，
不是当前 PN 指令保证能达到的速度，更不是飞行闭环验收。

## 日志证据及口径

复现脚本及 JSON：产物目录（`artifacts/2026-11-01-speed-limits/`；原始产物已清理，仅保留报告）。
读取三个已完成会话 ULog，按 `vehicle_status` armed=2、nav_state=14（Offboard），
加速度三轴有限分段；速度取 PX4 `vehicle_local_position`，是估计速度，非独立 Gazebo 真值。
ULog trajectory_setpoint 约 5 Hz 记录，不是 ROS 50 Hz 发布频率；关联窗口限制为 250 ms，
status 关联不超过 1.2 s，不向长时间无指令区间外推。

最近会话 `01-23-26`：

- 仿真 PX4 时间 164.596–171.844 s：约 2.49 → 29.11 m/s；末3秒中位 28.56 m/s。
- 194.644–241.916 s：接管时估计速度 **54.68 m/s**，末尾回落到 **28.24 m/s**，
  末3秒中位 **28.37 m/s**。54.68 是接管初值，不是本段制导从低速加速的成绩。
- 末3秒指令模长约 **15.15 m/s²**，速度设定值全为 NaN；期望推力约 **0.296**，
  期望倾角约 **60.1°**。这些是设定值，未据此证明实际姿态完全跟踪。
- 起飞后参数读回与 ULog 均确认水平速度参数60、倾角82、推力上限1。
  该速度平台没有体现推力／倾角设定值碰上限，主要符合指令额度与阻力平衡解释。

其他会话也有约29 m/s的段落，以及50余m/s接管初值，不能把所有阶段的全局最大值
当作制导稳定速度，也不能据此声称物理速度绝不超过30。

本轮保留原会话与控制参数；新增配置快照、只读分析脚本和结果 JSON 供复现。
没有新增依赖；使用现有已安装 ULog 读取工具。未进行新的闭环飞行验证。

## 后续用户调参核对：01:35 会话

用户随后把 closing_speed 50→60、forward_accel_max 15→50、accel_max 30→50、
PI command_accel_max 30→50。PI 与 FOV 仍关闭；机体／阻力参数与初次快照一致。
这些值已在 `2026-11-01-01-35-11-249552-lazzy-2432295/guidance.resolved.yaml`
确认，属于已生效会话配置，非仅源文件编辑。本轮没有替用户改控制参数。

近直线、静止目标、无侧向需求、理想姿态跟踪下：

`a_forward=min(50,3*(60-v))`，平衡方程 `min(50,3*(60-v))=(c/m)*v²`。

解为约 **46.47 m/s**，相应前向指令约40.59 m/s²。
不能用恒定50加速度的51.57 m/s平衡值直接当该速度误差律的平台，
更不能把60目标值当实际保证速度。移动目标、侧向分配和竖直运动都会改变此估算。
PI command_accel_max 的提高目前不生效，因为PI仍关闭。

只读 ULog 分析：新会话摘要（`artifacts/2026-11-01-speed-limits/ulog-retuned-summary.json`；原始产物已清理，仅保留报告），
设定值饱和统计（`artifacts/2026-11-01-speed-limits/retuned-saturation.json`；原始产物已清理，仅保留报告）。
本段 Offboard 101.164–162.060 s，接管初值约54.73 m/s，不能把它算作制导加速成绩。
剔除接管前5秒后，估计速度P95约49.37 m/s、最大50.10 m/s；不是稳态速度或拦截精度验收。

该段加速度指令模长中位为50 m/s²，期望倾角中位80.64°，约44.5%的记录样本
达到81.9°及以上（配置上限82°）；期望推力最大约0.902，未碰1.0上限。
因此旧的前向15瓶颈已解除，但大幅机动现在经常触及PX4倾角限制，不能再假设加速度指令完整实现。
这是期望姿态／推力统计，不是实际姿态饱和或失稳证明。

这组修改同时改变前向额度、总额度与目标接近速度，可以解释更强加速感受，
但不是单变量对比，不能据此确认最短接近距离或整体制导效果改善。
后续对比仍需相同起点／目标工况，区分接管初速、首次接近距离及姿态／推力饱和。
