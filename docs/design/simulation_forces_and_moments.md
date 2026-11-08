# 当前仿真推力、力矩计算链路

2026-11-06只读核对。参数仍为此前生成模型：k_f=1.810652587947e-5 N/(rad/s)²，k_m=0.016m，ωmax=1000rad/s；本轮未修改。电机插件核对[Gazebo gz-sim10上游源码](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim10/src/systems/multicopter_motor_model/MulticopterMotorModel.cc)，并非本机插件二进制逐指令验证。

## 语义

| 量 | 类别 | 单位、参考 | 来源 |
|---|---|---|---|
| 控制器推力/力矩请求 | 控制 | 归一化，FRD | PX4控制器与分配器，不能直接当N/N·m |
| 电机u_i | 控制 | 非可逆电机归一化推力需求 | actuator_motors |
| ωcmd | 控制/观测 | rad/s | Gazebo command/motor_speed，仍是命令 |
| ωjoint | 物理状态 | rad/s，旋翼关节 | Gazebo物理引擎 |
| F_i、Q_i | 实际外力模型 | N、N·m，旋翼轴；Q与旋向相反 | 电机SDF系数与状态 |
| r_i | 几何 | m，FRD相对整机质心 | custom_airframe.py派生 |

物理参数源为custom_drone.yaml及继承的电机SDF，启动器生成会话模型。更改后构建/重启，以会话生成SDF、resolved JSON、PX4读回为准。

## 从命令到物理量

当前THR_MDL_FAC=1、ESC范围0～1000，理想无其他限幅时PX4 FunctionMotors将非负推力需求u开方，再映射输出范围，因此ωcmd≈1000√u。PX4 GZMixingInterfaceESC将输出发布为Gazebo Actuators.velocity。不是u直接乘1000；上锁、失效、限幅等状态另外处理。

插件用一阶滤波更新转速参考：ωf_next=αωf+(1−α)ωcmd，α=exp(−Δt/τ)，升速τ=0.0125s，降速τ=0.025s。关节速度命令=s_i ωf_next/10，s_i为ccw:+1、cw:−1。计算本步推力使用读取到的关节速度：ωreal=10ωjoint；正常按指定方向转动时F_i=k_f ωreal²，沿旋翼link +Z（FLU向上）。代码完整符号为s_i sign(ωreal) k_f ωreal²。转速缩放10不意味着推力减少100倍。

插件将推力旋转到世界系施加于旋翼link，关节约束将作用传给机身；同时施加绕旋翼轴反向的Q_i=k_mF_i气动反扭矩到父link。无需项目额外显式施加一遍r×F。

## 整机等效公式

正常正推力、各桨轴平行时，在FRD表示：f_i=(0,0,−F_i)，τ=Σ[r_i×f_i+(0,0,s_i k_m F_i)]。

电机0/1为ccw，2/3为cw；位置见三轴参数报告。因此τx=−Σy_i F_i，τy=Σx_i F_i，τz=0.016(F0+F1−F2−F3)。四电机推力和T=ΣF_i，机体推力向量=(0,0,−T)，世界系需要乘当前机体到世界旋转矩阵。这是推进外力的等效汇总，不是整个多刚体系统的所有瞬态内力/关节反作用建模。

每电机500rad/s时F=4.52663N、Q=0.0724261N·m。四机相等时T=18.1065N，yaw相消；微小水平质心偏置使完全等推不严格等于roll/pitch零力矩，配平由控制器补偿。

总质量1.2309012kg，重力约12.0710N；理想水平悬停单桨3.01775N、408.25rad/s。满速单桨18.1065N，总72.4261N。上述均非当前瞬时测量。

## 其他力与运动

当前转子rotorDragCoefficient/rollingMomentCoefficient均为0。项目QuadraticDrag在base_link质心施加Fdrag=−0.02313784477 |v|v，v取该点世界速度，不显式施加附加扭矩；该点与整机质心略有偏差，相对整机质心可能有小的力矩。重力、地面接触力/摩擦及关节约束由物理引擎计算。

自由飞行整机质心平动可写m a_world=R_body_to_world(0,0,−T)+m g_world+Fdrag；接触时需加接触外力。刚体近似姿态动力学I ωdot=τ−ω×Iω，实际仿真还求解旋翼关节多体动力学。Izz决定力矩造成多大角加速度，并不用于生成桨反扭矩。

代码入口：[机体/分配生成](../../bearing_only_guidance_sim/scripts/custom_airframe.py)、[推力系数派生](../../bearing_only_guidance_sim/scripts/vehicle_performance.py)、[平动阻力](../../bearing_only_guidance_sim/src/quadratic_drag.cpp)。本机PX4入口：src/lib/mixer_module/functions/FunctionMotors.hpp、src/modules/simulation/gz_bridge/GZMixingInterfaceESC.cpp。

当前ROS电机监视话题记录命令转速，不能作为瞬时实际转速代入后宣称获得真实施加力矩。准确重建需同一步关节速度、旋翼/机身姿态和质心位置；完整净外力矩还需考虑接触、阻力作用点及多体项。本轮完成代码与数学核对，未新启动或执行飞行闭环验证。
