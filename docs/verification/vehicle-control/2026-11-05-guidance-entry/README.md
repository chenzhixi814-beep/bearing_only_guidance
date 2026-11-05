# 2026-11-05 制导切入减速诊断

会话：`data/sessions/2026-11-05-09-20-06-892803-lazzy-2520886`。仅离线读取 ULog 和会话快照；未修改控制代码、配置或原日志，未启动仿真，未提交。

## 结论与证据

本次主要是制导切入后推力指令大幅下降，高速阻力超过推进能力。不是速度显示假象：模拟器真值和 EKF 速度曲线基本重合。

以 PX4 `vehicle_status` 从 Acro（10）进入 Offboard（14）的 HRT 120.616 s 为零点，下列均为仿真时间，不是墙钟时间。

|切入后时间|真值合速度 m/s|归一化推力指令|说明|
|---|---:|---:|---|
|0|55.30|1.000|模式切换边沿，尚有上一控制模式的样本|
|0.024 s|约 55|0.307|首个记录到的新低推力样本|
|0.1 s|53.26|0.310|模型阻力减速度 53.33 m/s²；推力与重力沿速度投影约 18.64 m/s²|
|0.5 s|43.65|0.328|仍在减速|
|1 s|38.22|0.339|仍在减速|
|3.536 s|34.04|约 0.35|前 8 s 最低合速度|

首条切入后记录到的 `trajectory_setpoint` 位于 120.620 s，NED 加速度为 **(2.444, −17.730, +7.291) m/s²**，模长约 19.33 m/s²。正的第三分量表示向下。它沿速度方向的投影约 +18 m/s²，仍不足以抵消高速阻力。因此没有主动负向制动指令，仍会减速。

本次动态倾角限制在 120.620 s 短暂为 12.09°，120.628 s 已到 82°；同一首周期内部 local-position setpoint 也有一次与输入不同的过渡输出。不能声称切换完全没有瞬态，但后续数秒持续减速不能归因于先前那种持续数秒的倾角坡道。实际倾角约从 87°回到 82°，推力约 0.31–0.35。

## 为什么前向不继续用完额度

当前代码有两层限制：

1. `pn_math.acceleration()` 在半径 `accel_max=60` 的球内先分配侧向，再把余量 `sqrt(60²−|a_lateral|²)` 给 LOS 前向。还需满足接近速度误差需求；需求不够时不会强制用满。这里的侧向是垂直 LOS，可能有竖直分量；前向沿 LOS，不等同于主机速度方向。
2. `guidance_node.py` 最终执行门调用 `acceleration_tracking.limit_command()`。当合成指令超过倾角、推力或正常朝上映射的范围时，沿零加速度到原指令的射线整体缩小：`a_out = scale * a_in`。它同时缩小前向和侧向，不在物理可行域内重新分配剩余推力。

因此“球内余量已给前向”不保证最终还保留该前向量。尤其合成指令包含较大向下分量时，耦合映射要求 `body_z ∝ (−aN,−aE,g−aD)`；向下分量会压低维持该方向所需的竖直推力。保持三分量比例并压到 82°边界，可能把水平加速度也压得很低。

首条已记录指令满足 `atan2(hypot(aN,aE),g−aD)≈82°`，对应耦合推力约 0.307，与 PX4 实际姿态/推力目标一致。这支持最终指令已贴住倾角边界的解释。**没有 ROS constraints 录包，不能从 ULog 唯一确定原始 PN 的侧向、前向分配、实际缩放因子和触发原因；不能把推测的原始向量当作记录值。**

另一个独立问题是阻力：当前 PI 加速度跟踪关闭，执行映射不加阻力前馈。以当前模型 `F_drag=−c|v|v`，`c=0.02313784477 kg/m`、`m=1.2309012 kg`，55.3 m/s 时 `c|v|²/m≈57.5 m/s²`。输入的正向加速度不会自动补偿这部分阻力。仅把 `closing_speed` 再调大，不能保证消除上述执行门缩放和阻力误差。

若后续修正，先记录完整 constraints，将 PN 名义分配、执行门前后量及推力对齐；再明确是否保持 LOS 侧向优先、如何在实际推力/倾角可行域内分配前向，以及将阻力补偿放入同一个物理约束。直接在限幅后硬加前向会再次破坏可执行性。

## 参数语义与来源（本轮均未修改）

|量|类别、单位|坐标/参考|会话证据来源|
|---|---|---|---|
|合速度|观测/显示，m/s|NED 三维速度模长|ULog groundtruth 与 local_position|
|closing_speed=100|控制，m/s|沿主机指向目标 LOS 的相对接近速度|guidance.resolved.yaml|
|gain=6；closing_speed_gain=3|控制，无量纲；1/s|LOS 侧向项；接近误差项|guidance.resolved.yaml|
|accel_max=60|控制，m/s²|NED 合加速度球；不等同于净推进能力|guidance.resolved.yaml|
|tilt_max_deg=82|控制，度|机体下轴相对 NED 下轴|会话配置、PX4 MPC_TILTMAX_AIR、takeoff_status|
|hover_thrust=1/6|控制，归一化|总推力映射|会话配置与 ULog MPC_THR_HOVER|
|acceleration_decoupled=false|控制，无单位|耦合加速度到姿态/推力映射|guidance.resolved.yaml；进入 Offboard 后的输出相符|
|PI=false；FOV=false|控制/观测约束开关|本次无 PI 补偿，无视场筛选|guidance.resolved.yaml|
|c、质量|仿真物理，kg/m、kg|世界系各向同性阻力、机体总质量|vehicle_performance.resolved.json|

ULog 初始 `MPC_ACC_DECOUPLE=1` 是启动初值，不能用来断言 Offboard 中仍解耦；本会话 mapping 日志及实际姿态/推力需一并判断。未用当前默认配置替代会话配置。

## 产物与限制

- [entry.png](entry.png)：速度、输入、倾角、推力和速度方向力学对比。
- [entry.csv](entry.csv)、[summary.json](summary.json)：离线派生数据；[analyze.py](analyze.py)：复现脚本。
- 运行：`uv run --no-project --python 3.12 --with pyulog --with numpy --with matplotlib python docs/verification/vehicle-control/2026-11-05-guidance-entry/analyze.py`。依赖由 uv 隔离管理，无系统 Python 安装。

图中推力/重力投影按记录的推力指令及实际姿态计算，是模型估算，不是直接测得的电机力；未建模电机滞后和分配误差。速度导数来自真值速度的 80 ms 中心差分。ULog 无 dropout，但 setpoint 被降采样；图上的保持曲线不代表 ROS 发布、接收频率，也不代表界面刷新率。切入前姿态目标为非当前 Acro 控制的历史值，不用于解释 Acro 姿态。

未记录目标快照/视场消息，不能可靠给出首次接近最短距离或是否失视；这不是完整拦截效果验收。原始会话应保留；本目录均为建议保留的可复现分析产物，不是运行仿真所必需。
