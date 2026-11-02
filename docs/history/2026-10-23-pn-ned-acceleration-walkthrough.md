> 历史文档：用于追溯旧实现，当前运行与配置请从[总入口](../README.md)查阅。

# 真值 PN：NED 三轴加速度计算详解

本文归档 2026-10-23 的固定前向项与整体缩放实现；当前公式见 [PN 侧向优先分配](../design/pn_allocation.md)。以下历史公式和默认值仅用于解释旧记录，不代表当前实现。

本文，整理位置、速度如何转换为北、东、下三个加速度分量。所有公式使用纯文本代码块，不依赖 LaTeX 或数学公式渲染插件。

代码入口：

- [pn_math.py](../../bearing_only_guidance_sim/scripts/pn_math.py)：`geometry()` 计算几何，`acceleration()` 生成并限幅加速度。
- velocity_guidance.py（历史引用 `../../bearing_only_guidance_sim/scripts/velocity_guidance.py`：当前仓库不存在）：`truth()` 读取快照，`tick()` 的 PN 分支进行接管检查和指令发布。

## 1. 坐标、符号与默认参数

NED 是固定导航坐标系，不随机头旋转。

| 下标 | 方向 | 正值含义 | 负值含义 |
|---|---|---|---|
| N | North | 向北 | 向南 |
| E | East | 向东 | 向西 |
| D | Down | 向下 | 向上 |

因此，`a_D > 0` 表示要求向下加速；即使无人机仍在上升，这个加速度也可能是在减缓上升，而非已经向下运动。速度方向与加速度方向要分开看。

| 本文符号 | 代码名称 | 含义 | 单位 |
|---|---|---|---|
| r | `r` | 目标减无人机的相对位置 | m |
| v | `v` | 目标减无人机的相对速度 | m/s |
| R | `distance` | 目标距离 | m |
| u | `u` | 无人机指向目标的单位视线（LOS） | 无量纲 |
| s | `radial` | 距离变化率，远离为正 | m/s |
| Vc | `closing` | 接近速度，接近为正 | m/s |
| u_dot | `rate` | 单位 LOS 在 NED 中的变化率 | 1/s |
| K | `gain` / `pn_gain` | PN 导航系数，默认 3.0 | 无量纲 |
| a_f | `forward` / `pn_forward_accel` | 沿 LOS 加速度，默认 2.0 | m/s² |
| a_max | `maximum` / `pn_accel_max` | 合成加速度模长上限，默认 5.0 | m/s² |

下面的 `sqrt(...)` 表示平方根，`x²` 表示 x 的平方，`dot` 后缀表示对时间求导。

## 2. 相对位置与相对速度

使用 `/sim/truth/snapshot` 中同一采样时刻、同一世界 NED 坐标系的数据：

```text
r = p_target - p_uav
v = v_target - v_uav

r_N = p_target_N - p_uav_N
r_E = p_target_E - p_uav_E
r_D = p_target_D - p_uav_D

v_N = v_target_N - v_uav_N
v_E = v_target_E - v_uav_E
v_D = v_target_D - v_uav_D
```

当前 PN 只支持静止 `target_point`，所以目标速度为零：

```text
v = -v_uav
```

例如无人机向东飞，目标静止，那么 `v_E < 0`：从无人机看，目标相对于自己向西移动。

PN 不通过 C 系测角计算这些量，也不从离散角度作差获得角速率。

## 3. 距离和单位视线

```text
R = sqrt(r_N² + r_E² + r_D²)

u = r / R

u_N = r_N / R
u_E = r_E / R
u_D = r_D / R

u_N² + u_E² + u_D² = 1
```

`u` 只表达目标方向，没有距离大小。目标在下方时 `u_D > 0`，在上方时 `u_D < 0`。

代码中 `R <= 1e-6 m` 的样本不计算新几何。调用方可以暂用最近有效几何，但仍按旧样本的原始时间戳检查 0.5 秒新鲜度，不会把旧样本刷新为当前时间。这不是到达停止逻辑。

## 4. 径向速度和接近速度

把相对速度投影到 LOS 上：

```text
s = u · v
  = u_N*v_N + u_E*v_E + u_D*v_D

s = dR/dt
Vc = -s
```

| 状态 | s | Vc |
|---|---:|---:|
| 距离减小，正在接近 | 负 | 正 |
| 距离增大，正在远离 | 正 | 负 |
| 瞬时距离不变 | 0 | 0 |

后面的 PN 使用 `max(Vc, 0)`，因此只有接近时才启用横向 PN 项。

## 5. 单位 LOS 的变化率

相对速度可以分成沿 LOS 和垂直 LOS 两部分：

```text
沿 LOS 的相对速度：  v_parallel = u*s
垂直 LOS 的相对速度：v_perp     = v - u*s
```

沿 LOS 的运动只改变距离，垂直 LOS 的运动才改变目标方向。将垂直部分除以距离，得到单位 LOS 变化率：

```text
u_dot = (v - u*s) / R

u_dot_N = (v_N - u_N*s) / R
u_dot_E = (v_E - u_E*s) / R
u_dot_D = (v_D - u_D*s) / R
```

这也可以通过对 `u=r/R` 求导得到：

```text
u_dot = v/R - r*(dR/dt)/R²
      = v/R - u*s/R
      = (v - u*s)/R
```

由于 `u` 的模长始终为 1，它的变化率与自身垂直：

```text
u · u_dot = 0
```

注意：`u_dot_N/E/D` 是单位向量三个分量的变化率，不是滚转、俯仰、偏航角速率，也不是三个轴的机体角速度。

## 6. 叠加 PN 横向修正与沿 LOS 加速

当前采用的具体控制律是：

```text
a_PN      = K * max(Vc, 0) * u_dot
沿 LOS 项 = a_f * u

a_raw = a_PN + a_f*u
```

这里“横向”指垂直于 LOS，不等于 NED 水平面。LOS 倾斜时，PN 横向修正也会有 D 轴分量。

展开后，北向原始加速度为：

```text
a_N_raw = K * max(Vc, 0) * (v_N - u_N*s) / R
          + a_f*u_N
```

东向原始加速度为：

```text
a_E_raw = K * max(Vc, 0) * (v_E - u_E*s) / R
          + a_f*u_E
```

下向原始加速度为：

```text
a_D_raw = K * max(Vc, 0) * (v_D - u_D*s) / R
          + a_f*u_D
```

每个分量第一项都是 PN 修正，第二项都是沿 LOS 加速。量纲检查：

```text
PN 项：     无量纲 * (m/s) * (1/s) = m/s²
沿 LOS 项： (m/s²) * 无量纲       = m/s²
```

合成加速度不一定直接指向目标。比如目标在下方，但无人机已经下降过快，PN 的 D 轴修正可能为负，抵消部分向下加速，甚至要求向上加速。

## 7. 整体模长限幅

计算原始合成向量的模长：

```text
A = sqrt(a_N_raw² + a_E_raw² + a_D_raw²)

scale = min(1, a_max/A)
```

用同一个比例缩放全部三个分量：

```text
a_N = scale * a_N_raw
a_E = scale * a_E_raw
a_D = scale * a_D_raw
```

结果满足：

```text
sqrt(a_N² + a_E² + a_D²) <= a_max
```

这是整体限幅，保留合成向量方向。不是把每个轴分别裁剪到 ±5；逐轴裁剪无法保证总模长不超过 5。

有效参数下 `a_f > 0`，沿 LOS 项与 PN 项垂直，所以理论上 `a_raw` 不会是零向量。

## 8. 完整数值例子

目标在无人机正北方 10 m，同高度。无人机北向速度 2 m/s、东向速度 1 m/s，目标静止：

```text
r          = (10, 0, 0) m
v_uav      = ( 2, 1, 0) m/s
v_target   = ( 0, 0, 0) m/s
v          = (-2,-1, 0) m/s

K = 3
a_f = 2 m/s²
a_max = 5 m/s²
```

第一步，计算距离和方向：

```text
R = 10 m
u = (1, 0, 0)
```

第二步，计算接近速度：

```text
s  = 1*(-2) + 0*(-1) + 0*0 = -2 m/s
Vc = 2 m/s
```

第三步，计算 LOS 变化率：

```text
u_dot = [(-2,-1,0) - (1,0,0)*(-2)] / 10
      = (0,-0.1,0) 1/s
```

第四步，计算两个加速度项：

```text
a_PN = 3 * 2 * (0,-0.1,0)
     = (0,-0.6,0) m/s²

a_f*u = 2 * (1,0,0)
      = (2,0,0) m/s²

a_raw = (2,-0.6,0) m/s²
```

第五步，检查限幅：

```text
A = sqrt(2² + (-0.6)² + 0²)
  ≈ 2.088 m/s²

A < 5，因此 scale = 1
最终 a = (2,-0.6,0) m/s²
```

物理含义：北向加速 2 m/s²，继续接近目标；西向加速 0.6 m/s²，修正已有的东向速度；当前垂直加速度指令为零。

如果保持相同几何，把 `K` 改成 30：

```text
a_raw = (2,-6,0) m/s²
A     = sqrt(40) ≈ 6.325 m/s²
scale = 5/sqrt(40) ≈ 0.7906

a ≈ (1.581,-4.743,0) m/s²
```

这说明限幅会同时缩小沿 LOS 项和 PN 项，不优先保留其中一个。

## 9. 几种容易误读的情况

### 静止起步

```text
v = (0,0,0)
Vc = 0
u_dot = (0,0,0)
a_raw = a_f*u
```

PN 横向项为零，但沿 LOS 加速仍使无人机开始运动。

### 纯径向运动

```text
v = u*s
u_dot = (0,0,0)
a_raw = a_f*u
```

没有 LOS 转动，所以没有横向 PN 修正。当前实现没有到达前减速安排，纯径向接近时仍会继续加速。

### 正在远离目标

```text
Vc <= 0
max(Vc,0) = 0
a_raw = a_f*u
```

关闭横向项后，加速度朝向目标。无人机已有速度不会立刻改变方向，可能先远离一段距离，再减速、转向。

### 目标接近正上方或正下方

向量 `u_dot` 仍正常计算。水平距离与总距离之比不大于 `1e-6` 时，方位角/高低角速率诊断置 NaN，并令 `angle_rates_valid=false`；这不阻断向量 PN 控制。

### 穿过目标

穿越后相对位置方向改变，新 LOS 指回目标；若此时距离增大，则横向项关闭、保留沿新 LOS 加速。没有到达停止、碰撞或视场逻辑，因此不能把这种持续制导理解为到点悬停。

## 10. 与角速率诊断的关系

为方便 PJ 观察，还计算下面的角度和角速率：

```text
rho = sqrt(r_N² + r_E²)

azimuth   = atan2(r_E, r_N)
elevation = atan2(-r_D, rho)

azimuth_rate = (r_N*v_E - r_E*v_N) / rho²
rho_dot      = (r_N*v_N + r_E*v_E) / rho
elevation_rate = (-rho*v_D + r_D*rho_dot) / R²
```

方位角从北向东为正，高低角向上为正。角度单位 rad，角速率单位 rad/s。上述角速率只在非竖直区域有效；实际加速度控制直接使用 `u_dot`，不依赖这些诊断字段。

## 11. 如何发送给 PX4，以及机头如何转向

只有人工解锁、切入 Offboard，且连续有效心跳超过 1 秒后，才发布实际轨迹指令：

```text
OffboardControlMode:
    acceleration = true
    其他控制标志 = false

TrajectorySetpoint:
    position     = (NaN, NaN, NaN)
    velocity     = (NaN, NaN, NaN)
    acceleration = (a_N, a_E, a_D)
    jerk         = (NaN, NaN, NaN)
```

这里是期望净加速度，不是加速度计的比力。代码不额外添加重力项；`a_D=0` 表示要求净垂直加速度为零，不能因此改填 `-9.81`。PX4 根据加速度要求和内部控制模型生成姿态、推力，实际响应会受推力、倾角和模型动力学限制。

航向与加速度一起发送：

```text
yaw = atan2(u_E, u_N)
yawspeed = 0
```

机头朝向目标的水平投影；接近竖直 LOS 时保持上一航向。这里控制的是水平航向，俯仰和横滚由 PX4 根据加速度要求生成。`yawspeed=0` 表示没有额外偏航角速度前馈，不表示冻结 yaw 目标。

## 12. 在 PJ 中检查

使用 [IMU_Data_camera_up.pj4.xml](../../plotjuggler/IMU_Data_camera_up.pj4.xml) 的 `guidance_pn` 页面，并配合 `guidance_status` 页面：

| 话题 | 内容 | 时间戳 |
|---|---|---|
| `/sim/guidance/los_rate_ned` | 真值角度与角速率参考 | 真值采样时间 |
| `/sim/guidance/los_ned` | PN 使用的真值单位 LOS | 真值采样时间 |
| `/sim/guidance/acceleration_setpoint` | 限幅后的三轴加速度预览 | 当前计算时间 |
| `/sim/guidance/status` | ready、接管状态与实际轨迹发布标志 | 当前计算时间 |

加速度预览在人工控制阶段也可能发布，因此看到预览曲线不等于 PX4 正在执行该指令。应同时检查 `offboard_active` 和 `setpoint_published`。加速度指令也不能直接当作实际加速度曲线。

复算时需要按时间戳匹配同一真值样本；DDS 到达顺序可能使计算使用比当前周期稍早、但仍在 0.5 秒新鲜度以内的样本。
