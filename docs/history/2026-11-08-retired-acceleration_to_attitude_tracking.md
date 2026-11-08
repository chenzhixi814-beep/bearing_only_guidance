> 历史实现：2026-11-08 起停止作为当前运行说明。当前实现见[姿态三模式](../design/command_modes.md)。

# 加速度指令到 PX4 姿态及实际运动加速度

核对日期：2026-10-28。PX4 本地源码 HEAD：`605e82136daa6d30acc89af8f6f36e29c93037f3`。本文核对当前工作目录源码、安装配置和已有会话快照；没有修改控制参数、启动新仿真或进行飞行闭环验收。本地源码 HEAD 不能单独证明正在运行的二进制与源码完全一致。

> 2026-11-04 更新：当前 `guidance.yaml` 已改为 `accel_max=60`、PN `gain=6`、`closing_speed=100`、`forward_accel_min=5`；下文表格中的 5/gain=1 是 2026-10-28 会话的冻结值，不是当前配置。最终执行门（`limit_command` 径向包线恢复）和残余 `_velocityControl`/姿态跟踪见 [统一预算说明](2026-11-08-retired-unified_acceleration_budget.md) 与 [PN 分配](../design/pn_allocation.md)。

## 1. 当前配置与证据边界

已有会话：`/home/lazzzy/.ros/log/2026-10-28-22-15-21-736817-lazzy-3031147/`。其 `guidance.resolved.yaml`、`vehicle_performance.resolved.json`、`px4_parameters.after_joystick.json` 是以下数值的证据；最后一项是监视器采样快照，不代表此后参数永远没有改变。安装目录的 guidance.yaml 与源码当前逐字节一致。README 中部分 60 m/s²、前向 40 m/s² 描述已经滞后，应以本次核对配置为准。

| 量 | 类别、单位与坐标/参考点 | 当前值、唯一来源与生效 |
|---|---|---|
| 加速度指令 | 控制；m/s²；局部 NED，质点平动目标，不附加重力 | guidance.yaml 算法生成，公共模长上限 5；源码配置修改后构建、重启，检查 resolved YAML |
| PN 固定前向项 | 控制；m/s²；沿目标 LOS，不是固定机头方向 | guidance.yaml：真值/LOS 均 5，gain=1 |
| 加速度映射解耦 | 控制；无量纲 | guidance.yaml：false；launch 对应 MPC_ACC_DECOUPLE=0 |
| 悬停推力 h | 控制标定；归一化，无量纲 | 最终 SDF 总质量、电机常数、最大转速标定；h=1/6，监视器实际读数 0.1667（输出精度有限） |
| 倾角/推力界限 | 控制；deg / 无量纲；body-z 相对 NED-down | custom_drone.yaml：82°，0.03…1；启动映射到 PX4 参数 |
| 质量、阻力 | 物理模型；kg、N/(m/s)²；阻力施加于 base_link 质心 | custom_drone.yaml：1.2309012、0.02313784476670373；启动生成模型 |
| NED/FRD 实际加速度 | 观测；m/s²；base_link 惯性质心的运动加速度 | Gazebo 同一步物理采样，经杆臂修正和坐标旋转；不是 IMU 比力 |
| acceleration_setpoint 预览 | 显示；m/s²；NED 或用当时姿态旋转到 FRD | 节点可在未执行时发布；不能据此认定 PX4 收到并执行 |

默认 `pn`（`methods.pn.truth: true`）、`enable_fov_constraints=false`。性能配置中的速度上限不等于加速度接口下的自动实际速度限制。`jerk_max`、视场和速度包络也不能仅因存在配置字段就认定当前已筛选：关闭约束时不走静态筛选路径。

## 2. 实际控制链

`guidance_node.py` → `/fmu/in/trajectory_setpoint` → PX4 `mc_pos_control` / `PositionControl` → `vehicle_attitude_setpoint` → `mc_att_control` → 角速度设定值 → `mc_rate_control` → 力矩/推力 → control allocation → 电机 → Gazebo 动力学。

跟踪时心跳仅 acceleration=true；TrajectorySetpoint 的 position、velocity、jerk 均 NaN，acceleration 三轴有效，yaw 为 LOS 水平参考航向，yawspeed=NaN。制导使用仿真时间 50 Hz；这不意味着 DDS 接收、PX4 控制循环、Gazebo 物理循环或 PlotJuggler 刷新也都为 50 Hz。

`OffboardControlMode` 指定所需控制层级；具体设定值的 NaN 才使位置/速度参考不参与计算。当前三个速度参考均为 NaN，`PositionControl::_velocityControl()` 虽然仍被调用，其速度误差项为 NaN，`addIfNotNanVector3f()` 不将其叠加到有效加速度指令。已有速度积分项也随该 NaN 速度项被整体跳过。因此这里没有用实际加速度误差驱动的 PID，也没有通过速度积分自动补偿阻力。姿态、角速度闭环仍存在。

切换 holding 时节点改发位置心跳和位置设定值，控制链会重新包含位置/速度反馈；不能把这段与 acceleration tracking 混算。未解锁、非 Offboard、故障门控或只有预览时，也不能把预览当成执行输入。

## 3. 从运动方程推导加速度到推力

采用 NED，e_D=(0,0,1)，g=9.80665。R 为 FRD→NED 旋转，b₃=R e_D 为机体下轴，T≥0 为总推力幅值。旋翼推力沿机体上方，即 −b₃。忽略阻力时：

    a = g e_D − (T/m)b₃

给定运动加速度 a_c=(a_N,a_E,a_D)，需要：

    s = g e_D − a_c
    b₃* = s / ||s||
    T*/m = ||s||
    u* = (h/g)||s||

这里 h 是“悬停需要的归一化推力”，所以假定线性标定后 T/m=(g/h)u。重力由映射内部处理；不能在制导的运动加速度字段再额外加 g。a_c=0 要求悬停推力 h，而不是零油门。

当前 PX4 `_accelerationControl()` 在 MPC_ACC_DECOUPLE=0 时，先取：

    b₃,raw = normalize(−a_N,−a_E,g−a_D)

随后倾角限幅，再计算 NED 推力向量：

    t_D = (h/g)a_D − h
    c = min(t_D / b₃,D, −u_min)
    t = c b₃

正常朝上且未限幅时，c=−u*，与上述运动方程严格一致。`_velocityControl()` 随后还会限制总推力，保留水平 margin 并优先分配竖直分量；因此最终 t 可能改变长度和方向。不能只看最初的倾角限幅就预测最终姿态。

若改为 MPC_ACC_DECOUPLE=1，生成姿态时竖直项固定为 g：

    b₃ = normalize(−a_N,−a_E,g)
    a_xy,ideal = (1−a_D/g) a_xy,command

最后一式要求无饱和、推力标定准确、机体朝上且 a_D<g。说明该选项在同时存在竖直指令时并不精确跟踪原水平加速度：向上加速（a_D<0）会放大水平量，向下加速会减小它。当前 false 没有此项误差。

## 4. 从推力向量得到完整姿态

PX4 `ControlMath::thrustToAttitude()` 对最终限幅后的 t 执行：

    b₃ = −t/||t||
    y_C = (−sin ψ, cos ψ, 0)
    b₁ = normalize(y_C × b₃)
    b₂ = b₃ × b₁
    R_d = [b₁ b₂ b₃]
    q_d = quaternion(R_d)
    thrust_body = (0,0,−||t||)

这里列出正常朝上分支；源码另外处理倒飞、近水平及零向量特例。ψ 是姿态构造的航向参考，大倾角下不宜把参考 ψ 与最终欧拉 yaw 无条件等同。姿态控制器通过四元数误差产生角速度指令，并限制角速度；角速度 PID 再产生力矩。yaw 理想上不改变要求的推力轴，但快速转向会消耗力矩及电机余量，并影响瞬态。

例：a_c=(5,0,0)，ψ=0。倾角 atan(5/g)=27.015°，q 对应朝北加速的前倾姿态（常用欧拉定义下 pitch 约 −27.015°），u≈0.18708。推力产生向北 5、向上 g 的加速度，后者抵消重力，实际竖直加速度为零。没有理由把 5 m/s² 简单换成固定角度比例；倾角随 a_D 改变。

## 5. 为什么实际加速度不一致：统一误差方程

设最终 PX4 期望推力幅值、方向为 u_d、b₃,d，实际为 u_a、b₃,a。令 k=g/h 为控制器的标定，k_a 为实际稳态单位归一化推力的加速度增益，外力为 F_ext。可分解：

    a_actual − a_c
      = [g e_D − k u_d b₃,d − a_c]            映射/限幅误差
        + k u_d(b₃,d − b₃,a)                  姿态跟踪误差
        + (k u_d − k_a u_a)b₃,a               幅值、模型和执行器误差
        + F_ext/m                             阻力、接触等外力

电机非线性、动态等可通过实际总推力折算为 k_a u_a。这是诊断分层，不是宣称 k_a 永远为常数。

### 5.1 当前最直接的持续偏差：二次阻力

项目 `quadratic_drag.cpp` 明确施加：

    F_drag = −c ||v||v

使用的是静止空气等效模型和质心世界速度；本插件没有风场输入。当前 `vehicle_performance.py` 把原电机 rotorDragCoefficient 和 rollingMomentCoefficient 清零，另添加这一阻力，避免把两种模型重复计算。

即使姿态和总推力都完美实现指令，仍有：

    a_actual = a_c − (c/m)||v||v
    c/m ≈ 0.0187975 m⁻¹

| 沿北速度 | 阻力加速度向北分量 | a_c=(5,0,0) 时实际向北加速度 |
|---|---|---|
| 0 m/s | 0 | 5 m/s² |
| 10 m/s | −1.880 m/s² | 3.120 m/s² |
| 20 m/s | −7.519 m/s² | −2.519 m/s² |
| 30 m/s | −16.918 m/s² | −11.918 m/s² |

所以“指令向前加速但实际减速”完全可能是正确动力学响应。持续沿速度方向发 5，在其他理想条件下终端速度 sqrt(5m/c)=16.309 m/s，约58.7 km/h。推重比 6 或性能理论参考速度 200 km/h 不意味着只发 5 就能达到该速度。

匀速转弯时，向心加速度垂直速度，但阻力沿速度反向；即使法向分量跟踪良好，沿速度分量仍会减速。若需要维持速度并跟踪指定运动加速度，应额外提供反阻力分量并检查合成能力，而不是只提高姿态增益。

### 5.2 瞬态与带宽

加速度方向阶跃要求瞬时改变推力轴，机体有转动惯量，不能立即到位。PX4 姿态角速度有限，角速度控制力矩有限；Gazebo 原 X500 电机模型还有上升/下降时间常数 0.0125/0.025 s。指令 50 Hz 不是整机带宽 50 Hz。跟踪延迟、过冲、交叉轴加速度都可能发生。

小姿态误差 δθ 导致横向加速度误差约 (T/m)δθ；悬停附近误差5°约0.86 m/s²，高推力时更大。测量及通信时间不同步会把这些真实瞬态进一步表现为曲线差异。当前静态筛选关闭，不可假定配置中的 jerk_max 已平滑每次指令变化。

### 5.3 倾角、推力及电机分配饱和

正常朝上、a_D<g 时，无饱和的必要条件包括：

    atan2(||a_xy||, g−a_D) ≤ θ_max
    u_min ≤ (h/g)sqrt(||a_xy||²+(g−a_D)²) ≤ u_max

它们尚不能保证每个电机在所需力矩下都不饱和。机体高速转动、快速 yaw 或大姿态修正会占用电机差动余量；总推力界内也可能分配不出所需力矩。

当前 ||a_c||≤5 的整个球中，最大期望倾角 asin(5/g)≈30.65°；总推力范围约0.0817…0.2516，远离82°及0.03…1。因此在正常空中 tracking、参数一致条件下，当前5的命令本身通常不会触发这些静态界限。若仍有明显差异，应优先排查阻力、实际执行状态和动态，而不是先认定82°不够。起飞、接地、保护覆盖和电机力矩饱和仍属独立问题。

接近自由落体（a_D≈g）时方向会退化，最小推力禁止真正零推力；a_D>g 的持续向下超重力加速一般不能由正常朝上的正推力四旋翼实现。当前5的模长上限排除了这类指令。

### 5.4 标定和参数不一致

h、质量、最大转速、电机常数、THR_MDL_FAC、SIM_GZ_EC_MIN/MAX 任一不匹配，归一化推力就不再代表假设的真实推力。水平零加速度命令也可能上升或下降。项目启动按最终 SDF 标定h、设置线性化与电机范围，并在 rcS 后停止 hover thrust estimator；这减少静态映射误差，不补偿阻力或电机瞬态。应查会话 actual 文件与 hte 状态，不能仅查源码 YAML。

### 5.5 状态、模式和特殊覆盖

节点仅在 armed+Offboard 的允许状态发实际设定值。失效、holding、Offboard 退出、failsafe 或 PX4 起飞/着地状态可能改变执行链。本地 `MulticopterPositionControl.cpp` 在未起飞或飞行接地时会以向下100 m/s²的内部设定值替换输入，以抑制推力，并重置积分；起飞阶段还采用不同倾角限制。地面支撑力也会使实际加速度无法按自由飞行方程计算。

### 5.6 比较量不一致

IMU 输出近似比力 f_FRD=Rᵀ(a_NED−g e_D)。悬停时运动加速度为0，IMU z 约−g；自由落体运动加速度向下g，比力近0。把它们直接比较会产生约g的“误差”。

NED 与 FRD 的对应关系是 a_FRD=Rᵀa_NED，运动加速度旋转不需要再减g。必须用同一时刻的实际R同时旋转指令和实际量。也不能把期望姿态下的分量与实际姿态下的分量直接相减。

IMU点、link原点、base_link惯性质心和整机质心也应区分。刚体不同点相差 α×r+ω×(ω×r)；快速转动下可很明显。项目当前真值加速度参考 base_link 惯性质心，并非自动等同整个含旋翼系统的聚合质心；稳定或低角速运动下前述总质量计算可作很好的平动近似，精细瞬态分析需统一参考点。

## 6. 如何用日志定位，而不是盲目调参

1. 先检查 `/sim/guidance/status` 和 constraints 诊断的 `state`、`executed`，确认 tracking、实际发布及 armed/Offboard。预览不能替代 `/fmu/in/trajectory_setpoint` 或 PX4 ULog 的接收证据。
2. 在同一仿真时间轴比较真正发布的 NED 指令与 `/sim/truth/custom_drone_0/acceleration_ned`，同时记录速度；不要用 IMU代替。先看原始同刻误差，再估计延迟，避免只移动曲线掩盖真实延迟。
3. 通过 PX4 ULog 的 trajectory_setpoint、vehicle_local_position_setpoint（acceleration/thrust）、vehicle_attitude_setpoint（q_d/thrust_body）、vehicle_attitude、vehicle_rates_setpoint、vehicle_angular_velocity、控制分配状态和 actuator_motors 分层检查。是否经 DDS 导出取决于当前配置，不能假定都有 `/fmu/out` 话题。
4. 对持续稳态偏差，计算残差 `a_actual−a_c+(c/m)||v||v`。若明显缩小，说明阻力解释了主要部分；剩余再比较实际推力轴和期望推力轴，随后查幅值、饱和、时间和参考点。
5. 若要飞行验证，保留相同算法、目标、初始状态、参数快照，以低速小阶跃开始，一次只变一组明确耦合参数。报告仿真时间延迟、稳态三轴误差、饱和比例；制导评价另记录首次接近最短距离、失视、倾角/推力饱和。墙钟时间单独记录。

本文未新做上述飞行实验，不把静态推导或配置快照当成某次飞行误差的归因证据。

## 7. 代码入口

- 项目：`bearing_only_guidance_sim/scripts/guidance_node.py`（执行门控与消息）、`scripts/static_constraints.py::acceleration_attitude`（饱和前预测，不是实际姿态控制器）、`scripts/acceleration_tracking.py::limit_command/envelope_reasons`（始终生效的最终执行门：径向包线恢复，不二次分配）、`launch/sitl.launch.py`（PX4参数/模型标定）、`scripts/thrust_calibration.py`、`scripts/vehicle_performance.py`、`src/quadratic_drag.cpp`、`src/truth_system.cpp`、`scripts/sim_truth.py`。
- PX4：`src/modules/mc_pos_control/PositionControl/PositionControl.cpp` 的 `_velocityControl`、`_accelerationControl`、`getAttitudeSetpoint`；同目录 `ControlMath.cpp`；`src/modules/mc_pos_control/MulticopterPositionControl.cpp`；`src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp`。
- [PX4 官方 Offboard 文档](https://docs.px4.io/main/en/flight_modes/offboard.html)：ROS 2 心跳优先级、NaN设定值及加速度接口；本项目细节以本地源码为准，不能把其他版本或 MAVLink 路径说明直接套用。
