# PN 侧向优先与前向余量分配

> `methods.<method>.law` 选择公式：`legacy_fixed_forward`（默认）或 `priority_allocation`。本页描述后者；它已接入 `pn_truth` 与 `pn_los`，但默认配置仍使用旧律。本轮只完成离线筛选，飞行证据待补；固定点近圆绕行历史见[旧采样](../verification/artifacts/2026-10-26-pn-fixedpoint-new-live/README.md)。

从同一同步真值快照沿用 NED 几何：r=目标位置−主机位置，v=目标速度−主机速度，u=r/|r|，Vc=−u·v，u_dot=(v−u(u·v))/|r|。前向始终指向目标的 LOS，不随主机机头或速度方向定义。`pn_los` 的 Vc 是观测时刻本机速度点乘 LOS（u·v_own）的代理：静态目标时等于真值，目标径向运动不可忽略时不等于真实接近速度，不能据此宣称测得了距离变化。

令 A=accel_max，N=gain、V_des=closing_speed、k=closing_speed_gain。每次快照无状态计算：

    lateral_raw = N * max(Vc, 0) * u_dot
    error = V_des - Vc
    startup = |v_own| < startup_speed and error > 0
    reserve = forward_accel_min if startup else 0
    forward_desired = min(forward_accel_max, max(reserve, k*max(error, 0)))
    lateral_limit = sqrt(max(0, A² - reserve²))
    lateral = lateral_raw * min(1, lateral_limit/|lateral_raw|)  # 零向量保持零
    forward_available = sqrt(max(0, A² - |lateral|²))
    forward = min(forward_desired, forward_available)
    nominal = lateral + forward*u
    unsaturated = lateral_raw + forward_desired*u

侧向与 LOS 正交，所以名义合模长不超过 A（允许浮点容差）；没有第二次整体缩放。低速且接近速度不足时为起步预留额度；主机速度恰好等于阈值时不预留。达到/超过期望接近速度后前向需求为零，不产生负向制动。远离目标时侧向需求为零。没有阶段状态、计时等待、起步斜坡或终端停车控制。

分配前将 u_dot 投影到垂直于 u 的平面，并在诊断记录 `rate_radial`；`|rate_radial| > 1e-3·max(1,|u_dot|)` 视为输入故障，由节点按既有失效路径处理。估计器由同一组角度/角速率构造 u 与 u_dot，解析上正交；投影用于消除浮点残差。

本轮参数：gain=6、closing_speed=30 m/s、closing_speed_gain=1/s、forward_accel_max=15 m/s²、forward_accel_min=2 m/s²、startup_speed=2 m/s，公共 accel_max=30 m/s²。默认仍为 legacy_fixed_forward；这些分配参数在默认律下不生效。增益、期望速度、误差增益和低速阈值须有限且为正；额度须满足 0≤forward_accel_min≤forward_accel_max≤accel_max。旧 YAML forward_accel 明确报错，需设置新五个字段；旧 CLI/launch 数值覆盖仍拒绝。构造器不再提供固定前向覆盖或 PN 参数元组。

名义分配仅使用软件球形合加速度额度，不建模重力、推力、倾角导致的动态能力边界。起步最低量仅对 nominal 成立，后续开启的视场筛选和 PX4 饱和仍可修改指令或进入保持。关闭筛选时完全旁路，纯追踪、平行接近、推力标定与人工 Offboard 门控维持原有语义。closing_speed 控制相对径向速度，不是主机绝对速度限制；speed_max 作用不变。

诊断保持 unsaturated、nominal、selected、executed 四阶段；unsaturated 已包含前向需求上限，不表示未受任何配置约束的需求。PN 从同一次纯函数结果生成这两个阶段，saturation_ratio=null，allocation_limited 表示原始侧向或前向需求是否被额度削减。pn_allocation 包括：

| 字段 | 含义 |
| --- | --- |
| formula / gain / accel_max / saturation_ratio | 公式名、PN 增益、球形额度；分配律的 saturation_ratio 为 null |
| rate_radial | u_dot 沿 u 的残差，投影前记录，1/s |
| closing_speed / desired_closing_speed / closing_speed_error | 实际/期望/误差，m/s |
| own_speed / startup_reserve_enabled | 主机速度模长及起步条件 |
| lateral_raw / lateral_allocated / lateral_limit | 原始/已分配侧向向量及额度，m/s² |
| forward_desired / forward_reserve / forward_available / forward_allocated | 前向需求/预留/可用/已分配额度，m/s² |
| allocation_limited | 侧向或前向需求被额度削减 |

其他方法 saturation_ratio 保留整体比例缩放语义。在线诊断 executed 仅表示 ROS 发布确认，不能证明 PX4 空中采用指令或实际运动响应。离线 analyze_static_guidance 与 replay_pn_laws 使用所选律；replay_execution_chain 继续仅解释固定前向项旧公式的历史 ULog。
