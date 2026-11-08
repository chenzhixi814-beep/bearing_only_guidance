# 本机 PX4 自动调参：收敛条件与 PID 设计

依据本机外部PX4源码，而非仅依据QGC进度条。此文解释算法，不修改任何参数；固定实现常量是当前代码事实，不是建议修改值。

## 数据与模型

流程：注入角速度激励 → 记录该轴归一化力矩指令与实际机体角速度 → 滤波、降采样 → 递推最小二乘辨识 → 按模型计算PID → 全轴候选检查 → 按MC_AT_APPLY决定应用方式。

辨识输入不是直接把“目标角速度”当成物理力矩。实际使用的是`vehicle_torque_setpoint.xyz[axis]`，内部先乘`1/(现有RATE_P×RATE_K)`进行尺度归一；输出是`vehicle_angular_velocity.xyz[axis]`，rad/s。滤波后的u/y用于估计，日志输出系数的输入侧再作尺度换算。机体系为FRD。

实现为`ArxRls<2,2,1>`，五个模型系数为a1、a2、b0、b1、b2，包含一个模型采样周期的输入延迟。可写作：

```text
y[k] = -a1*y[k-1] - a2*y[k-2]
       + b0*u[k-1] + b1*u[k-2] + b2*u[k-3] + residual
```

这是各轴独立的低阶局部模型，不会直接读取CAD惯量来求解完整非线性多旋翼模型。RLS根据新输入输出更新系数估计和协方差矩阵P；`coeff_var`就是P的五个对角元素。这里是估计器内部的不确定度指标，不是百分比、角速度误差或严格标定的物理置信区间。激励不足、回归变量相关性强、模型不匹配等，都可能影响它的变化。

## 辨识阶段的精确退出条件

每轴运行超过5秒，且五个`coeff_var`**全部严格小于50**，才进入该轴PAUSE。任一辨识阶段超过20秒则超时失败。这里的秒是仿真HRT时间。模式变化或roll/pitch手柄绝对值超过0.05也会中断。

本版本没有用“跟踪误差小于某个deg/s”“超调小于某个百分比”或“fitness小于某门限”作为该阶段的通过条件。fitness和innov会被计算并记录，但不进入这个收敛if条件。因此“模型辨识通过”与“实际PID响应满意”不是同一件事。

本次yaw在约20.072秒后失败，方差约`[592.09,593.40,10.16,41.42,22.06]`，前两项未达门限。roll/pitch的对应指标达标。这只能解释本次直接退出原因，不唯一确定yaw未收敛的物理根因。

## PID怎样产生

不是逐组写入P/I/D、飞一遍，再按飞行评分搜索最优参数。在线辨识期间会反复根据当前模型计算候选，但在整套流程应用前不会逐轮将这些候选作为新的控制参数试飞。

`pid_design::computePidGmvc`采用广义最小方差控制（GMVC）设计，输入为：

- 识别出的离散传递函数分子/分母；
- 模型采样周期dt；
- 期望闭环上升时间sigma；
- 阻尼指标delta；
- 降调系数lambda（与RLS遗忘因子不是同一个量）。

| 设计量 | 本机实现 | 含义 / 单位 / 生效 |
|---|---|---|
| Roll/Pitch sigma | MC_AT_RISE_TIME，本次日志0.14 | 控制设计目标，s；进入候选PID计算，不改变原始采样时间 |
| Yaw sigma | 代码固定0.2 | 控制设计目标，s；本版本不由MC_AT_RISE_TIME调整 |
| delta | 固定0 | 无量纲；设计参考响应的阻尼形状，代码注释称临界阻尼，不保证真实机体绝对无超调 |
| lambda | 固定0.7 | 无量纲；控制器降调设计项，不是新的QGC可调参数 |
| ki修正 | GMVC算出后除以5 | 实现中的经验修正；源码明确不是原公式的一部分 |

输出为标准形式`kc、ki、kd`，保存到PX4的parallel形式为`RATE_K=1`、`RATE_P=kc`、`RATE_I=kc×ki`、`RATE_D=kc×kd`。不能将原始ki/kd直接抄入参数页。

姿态外环P用经验规则计算：

```text
attitude_P = clamp(1 / (radians(60°)*kc), 2, 6.5)
```

本次roll/pitch的kc约0.071，因此未限幅值约13.5，最终都取上限6.5。这个姿态P不是通过独立的姿态阶跃优化得到的。纯ACRO主要绕过姿态环，Altitude/Stabilized等模式则会用到它。

## 之后还有哪些检查

全部辨识结束后，`areGainsGood()`逐轴检查标准形式候选：`0<kc<0.5`、`0<ki<10`、`0<=kd<0.1`、`0<attitude_P<12`。这些是数值范围检查，并非显式的全包线鲁棒稳定性证明。

MC_AT_APPLY=0：不应用；=1：等待上锁再保存；=2：立即应用并做约4秒闭环测试，在其中1～4秒控制输出范数过大时失败并恢复原参数。本次为1，且在yaw辨识阶段就失败，未进入这些后续阶段。

## 为什么可能不如手调

辨识只覆盖当前飞行点和所加激励；固定低阶、逐轴线性模型不能完整覆盖所有延迟、耦合、饱和或工作点变化。RLS不确定度达标也不等于模型对所有动作都预测准确。PID设计使用固定目标与经验修正，并不直接优化用户关心的松杆回摆、画面稳定性或多油门表现。最后的自动通过检查也没有逐项测量这些指标。

因此候选是否采用，仍应在相同工况下比较[角速率调参指标](../design/body_rate_tuning_protocol.md)。保留已经实测稳定的参数是合理的，不能只看自动结果的标签。

## 代码入口

- `/home/lazzzy/Projects/PX4-Autopilot/src/modules/mc_autotune_attitude_control/mc_autotune_attitude_control.cpp`：激励、尺度处理、状态机、设计目标、候选验证与保存。
- `/home/lazzzy/Projects/PX4-Autopilot/src/lib/system_identification/arx_rls.hpp`：ARX-RLS、P对角元素、预测残差。
- `/home/lazzzy/Projects/PX4-Autopilot/src/lib/system_identification/system_identification.cpp`：输入输出滤波、fitness。
- `/home/lazzzy/Projects/PX4-Autopilot/src/lib/pid_design/pid_design.hpp`：GMVC候选计算、ki经验修正。

官方操作与限制：[Multicopter Auto-Tuning](https://docs.px4.io/v1.17/en/config/autotune_mc)。具体常量以本机源码为准，换版本后需要重新核对。
