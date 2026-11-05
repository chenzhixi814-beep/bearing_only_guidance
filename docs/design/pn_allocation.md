# PN 侧向优先与前向余量分配

> 当前 PN 的唯一在线公式。配置入口为 `methods.pn`；`truth: true` 使用同步真值，`false` 使用 LOS 估计。legacy 固定前向律和双律选择入口已删除；历史飞行证据不代表本配置已验证。

从同一同步真值快照沿用 NED 几何：r=目标位置−主机位置，v=目标速度−主机速度，u=r/|r|，Vc=−u·v，u_dot=(v−u(u·v))/|r|。前向始终指向目标的 LOS，不随主机机头或速度方向定义。`truth: false` 的 Vc 是观测时刻本机速度点乘 LOS（u·v_own）的代理：静态目标时等于真值，目标径向运动不可忽略时不等于真实接近速度，不能据此宣称测得了距离变化。

令 A=accel_max，N=gain、V_des=closing_speed、k=closing_speed_gain。每次快照无状态计算：

    lateral_raw = N * max(Vc, 0) * u_dot
    error = V_des - Vc
    startup = |v_own| < startup_speed and error > 0
    reserve = forward_accel_min if startup else 0
    forward_desired = min(A, max(reserve, k*max(error, 0)))
    lateral_limit = sqrt(max(0, A² - reserve²))
    lateral = lateral_raw * min(1, lateral_limit/|lateral_raw|)  # 零向量保持零
    forward_available = sqrt(max(0, A² - |lateral|²))
    forward = min(forward_desired, forward_available)
    nominal = lateral + forward*u
    unsaturated = lateral_raw + forward_desired*u

侧向与 LOS 正交，所以名义合模长不超过 A（允许浮点容差）；没有第二次整体缩放。低速且接近速度不足时为起步预留额度；主机速度恰好等于阈值时不预留。达到/超过期望接近速度后前向需求为零，不产生负向制动。远离目标时侧向需求为零。没有阶段状态、计时等待、起步斜坡或终端停车控制。

分配前将 u_dot 投影到垂直于 u 的平面，并在诊断记录 `rate_radial`；`|rate_radial| > 1e-3·max(1,|u_dot|)` 视为输入故障，由节点按既有失效路径处理。估计器由同一组角度/角速率构造 u 与 u_dot，解析上正交；投影用于消除浮点残差。

参数数值只在 `config/guidance.yaml` 维护。增益、期望速度、误差增益和低速阈值须有限且为正；额度须满足 0≤forward_accel_min≤accel_max。`forward_accel_max` 已删除，前向需求使用公共 A；旧字段报错提示迁移。速度门槛不随预留值自动变化。旧 CLI/launch 数值覆盖仍拒绝。

名义分配仅使用软件球形合加速度额度，不建模重力、推力、倾角导致的动态能力边界。起步最低量仅对 nominal 成立。最终执行门（始终，tracking/preview）对候选调用 `limit_command()`：可行时只做 float32 归一，不可行时沿 hover→request 射线径向缩放，保留名义侧向/前向比例，不重新分配侧向/前向；投影会同时削弱侧向加速度，不保证最终执行量仍“侧向最大化”。FOV 筛选、PI 和 PX4 `_velocityControl()` 仍可能修改或限制指令。关闭 FOV 时仍检查公共预算与执行包络；PI 开启时保留其既有包线。closing_speed 控制相对径向速度，不是主机绝对速度限制；speed_max 作用不变。

诊断保持 unsaturated、nominal、selected、executed 四阶段；unsaturated 已包含前向需求上限，不表示未受任何配置约束的需求。PN 从同一次纯函数结果生成这两个阶段，saturation_ratio=null，allocation_limited 表示原始侧向或前向需求是否被额度削减。最终执行门另记 `execution`（input_feasible/output_feasible/projected/float32_adjusted/scale/limit_reasons/fallback）；`selected` 是最终 float32 候选，`executed` 是发布确认。pn_allocation 包括：

| 字段 | 含义 |
| --- | --- |
| formula / gain / accel_max / saturation_ratio | 公式名、PN 增益、球形额度；分配律的 saturation_ratio 为 null |
| rate_radial | u_dot 沿 u 的残差，投影前记录，1/s |
| closing_speed / desired_closing_speed / closing_speed_error | 实际/期望/误差，m/s |
| own_speed / startup_reserve_enabled | 主机速度模长及起步条件 |
| lateral_raw / lateral_allocated / lateral_limit | 原始/已分配侧向向量及额度，m/s² |
| forward_desired / forward_reserve / forward_available / forward_allocated | 前向需求/预留/可用/已分配额度，m/s² |
| allocation_limited | 侧向或前向需求被额度削减 |

其他方法 saturation_ratio 保留整体比例缩放语义。在线诊断 executed 仅表示 ROS 发布确认，不能证明 PX4 空中采用指令或实际运动响应。离线 analyze_static_guidance 使用当前唯一分配公式。旧双律回放工具已删除。

完整计算顺序、发送精度及部署验证见 [公共预算说明](unified_acceleration_budget.md)。
