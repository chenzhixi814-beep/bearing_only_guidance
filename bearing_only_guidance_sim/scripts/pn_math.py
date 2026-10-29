"""同步真值的视线几何与真比例导引（PN）。

向量分量顺序均为 NED（北、东、下），长度 m、速度 m/s、加速度 m/s²。
角度使用 rad，角速率使用 rad/s；计算与 ROS 消息、PX4 发布逻辑相互独立。
"""
import math

# Per-method selector in methods.<method>.law. The legacy law stays the default
# so archived trial configs keep their original behavior.
LAW_LEGACY = 'legacy_fixed_forward'
LAW_ALLOCATED = 'priority_allocation'
PN_LAWS = (LAW_LEGACY, LAW_ALLOCATED)


def validate_law(law):
    """Validate the per-method PN law selector."""
    if law not in PN_LAWS:
        raise ValueError('PN law must be one of: ' + ', '.join(PN_LAWS))
    return law


def geometry(r, v):
    """从目标相对无人机的位置和速度，计算视线（LOS）方向及其变化。

    输入：
        r：三个有限数构成的序列 (r_N, r_E, r_D)，单位 m。
            r = 目标位置 − 无人机位置，指向目标；例如 (100, 0, -20)
            表示目标在无人机以北 100 m、上方 20 m。
        v：三个有限数构成的序列 (v_N, v_E, v_D)，单位 m/s。
            v = 目标速度 − 无人机速度，是相对速度，不是无人机自身速度。
            例如目标静止、无人机以 10 m/s 向北飞时，v = (-10, 0, 0)。
        两个输入均采用同一 NED 世界坐标系（北、东、下）；生成它们的目标和
        无人机位置、速度必须对应同一采样时刻。目标距离必须大于 1e-6 m。

    输出：四元素元组 (u, rate, closing, angles)，可直接作为 acceleration 的 geo。
        u：(u_N, u_E, u_D)，从无人机指向目标的单位视线向量，无量纲。
            u = r / |r|，模长为 1；只表示方向，不含距离。
        rate：(du_N/dt, du_E/dt, du_D/dt)，单位 1/s。
            它是 u 在 NED 中的时间导数，与 u 垂直；表示视线方向的变化，
            三个分量不是滚转、俯仰、偏航角速率，也不是下面的两个角速率。
        closing：接近速度 Vc = -u·v = -d|r|/dt，单位 m/s。
            正值表示距离缩小，负值表示距离增大，0 表示距离瞬时不变；
            它是相对速度的径向投影，不是相对速度向量的模长。
        angles：五元素诊断元组 (azimuth, elevation, az_rate, el_rate, valid)。
            azimuth：方位角，rad，北为 0、东为 +π/2，范围 [-π, π]。
            elevation：高低角，rad，水平为 0、向上为正，范围 [-π/2, π/2]。
            az_rate、el_rate：方位角、高低角的时间导数，单位 rad/s。
            valid：布尔值；水平距离/总距离 > 1e-6 时为 True。
                近竖直时为 False，两个角速率返回 NaN；方位角不宜使用，
                但 u、rate、closing 仍可用于向量 PN 计算。

    异常：输入含 NaN/无穷大，或距离 <= 1e-6 m 时抛 ValueError。
        本函数不检查时间同步或坐标系是否正确，这些由调用方保证。
    """
    if not all(math.isfinite(x) for x in (*r, *v)):
        raise ValueError('non-finite truth geometry')
    # R≤1 μm 时 LOS 无定义，由调用方决定是否短暂沿用旧样本。
    distance = math.hypot(*r)
    if distance <= 1e-6:
        raise ValueError('zero distance')
    u = tuple(x/distance for x in r)
    # radial=u·v=dR/dt；减去径向速度后，剩余分量才会改变 LOS 方向。
    radial = sum(a*b for a, b in zip(u, v))
    # u_dot=(v−u(u·v))/R，与 u 垂直；竖直 LOS 下同样可计算。
    rate = tuple((b-a*radial)/distance for a, b in zip(u, v))
    n, e, d = r
    vn, ve, vd = v
    rho = math.hypot(n, e)
    # 近竖直时方位角不稳定，角速率仅作诊断并标无效，不阻断向量 PN。
    valid = rho/distance > 1e-6
    # 方位角：北为 0、向东为正；高低角：向上为正，故使用 −r_D。
    azimuth = math.atan2(e, n)
    elevation = math.atan2(-d, rho)
    # 直接对 atan2 求导，不对离散角度作差，避免方位角跨 ±π 时跳变。
    az_rate = (n*ve-e*vn)/rho**2 if valid else math.nan
    rho_rate = (n*vn+e*ve)/rho if valid else math.nan
    el_rate = (-rho*vd+d*rho_rate)/distance**2 if valid else math.nan
    return u, rate, -radial, (azimuth, elevation, az_rate, el_rate, valid)


def validate_parameters(config, maximum):
    """校验 PN 参数：正增益/速度，0 <= 前向预留 <= 需求上限 <= 合额度。"""
    if 'legacy_accel_max' in config:
        raise ValueError('legacy_accel_max was removed; use shared accel_max')
    if 'forward_accel' in config:
        raise ValueError('methods.pn_truth.forward_accel is retired; replace with '
                         'closing_speed, closing_speed_gain, forward_accel_max, '
                         'forward_accel_min and startup_speed')
    positive = ('gain', 'closing_speed', 'closing_speed_gain', 'startup_speed')
    bounds = ('forward_accel_min', 'forward_accel_max')
    required = set(positive + bounds)
    allowed = required | {'legacy_forward_accel', 'law'}
    if not required <= set(config) or set(config) - allowed:
        raise ValueError('unknown or missing fields in methods.pn_truth')
    if 'law' in config:
        validate_law(config['law'])
    for name in positive + bounds:
        value = config[name]
        if type(value) not in (int, float) or not math.isfinite(value) or (
                value <= 0 if name in positive else value < 0):
            raise ValueError(f'methods.pn_truth.{name} has invalid finite bound')
    if not math.isfinite(maximum) or maximum <= 0 or not (
            config['forward_accel_min'] <= config['forward_accel_max'] <= maximum):
        raise ValueError('PN requires 0 <= forward_accel_min <= forward_accel_max <= accel_max')


def validate_legacy_parameters(config, maximum):
    """旧公式的显式试验参数；PN 使用公共加速度上限。"""
    if 'legacy_accel_max' in config:
        raise ValueError('legacy_accel_max was removed; use shared accel_max')
    for name in ('gain', 'legacy_forward_accel'):
        value = config.get(name)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'methods.pn_truth.{name} must be finite and positive')
    if not math.isfinite(maximum) or maximum <= 0:
        raise ValueError('PN requires finite positive accel_max')


def acceleration_legacy(geo, gain, forward, maximum):
    """默认律：23e6e4e 旧版 PN，固定前向项，合成后整体缩放。

    geo 来自 geometry()，NED 分量与同步要求和新版相同。
    gain 为无量纲 PN 增益；forward 为沿 LOS 的固定加速度，m/s²；
    maximum 为本次旧版 PN 试验的合模长上限，m/s²。
    旧版默认分别为 3、2、5。Vc<=0 时 PN 项为零，但固定前向项始终存在。
    只恢复旧计算公式，不恢复旧 PX4 参数、推力映射或整个历史执行链路。

    返回 (command, unsaturated, diagnostic)，供现有执行/诊断链路使用。
    command 与历史公式一致；unsaturated 是缩放前两项之和。
    saturation_ratio 同时缩放侧向与前向，没有起步预留或接近速度反馈。
    """
    if not all(type(x) in (int, float) and math.isfinite(x) and x > 0
               for x in (gain, forward, maximum)):
        raise ValueError('legacy PN parameters must be finite and positive')
    u, rate, closing, _ = geo
    if (len(u) != 3 or len(rate) != 3
            or not all(math.isfinite(x) for x in (*u, *rate, closing))):
        raise ValueError('invalid legacy PN geometry')
    lateral = tuple(float(gain * max(closing, 0.) * du) for du in rate)
    # 保留历史计算的运算次序，便于逐点与旧版本比对。
    raw = tuple(float(gain*max(closing, 0.)*du+forward*x) for x, du in zip(u, rate))
    if not all(math.isfinite(x) for x in raw):
        raise ValueError('non-finite legacy PN acceleration')
    norm = math.hypot(*raw)
    scale = min(1., maximum/norm) if norm else 1.
    command = tuple(float(x*scale) for x in raw)
    diagnostic = dict(formula='legacy_fixed_forward', gain=float(gain),
                      closing_speed=float(closing), forward_desired=float(forward),
                      forward_allocated=float(forward*scale),
                      lateral_raw=lateral,
                      lateral_allocated=tuple(float(x*scale) for x in lateral),
                      accel_max=float(maximum), saturation_ratio=float(scale),
                      allocation_limited=bool(scale < 1.))
    return command, raw, diagnostic


def pn_acceleration(law, geo, own_velocity, config, maximum):
    """Dispatch the selected PN law for pn_truth and pn_los alike.

    Returns (command, unsaturated, diagnostic). The legacy law ignores
    own_velocity; the allocated law needs the same-snapshot host velocity.
    """
    validate_law(law)
    if law == LAW_LEGACY:
        return acceleration_legacy(geo, config['gain'],
                                   config['legacy_forward_accel'], maximum)
    # acceleration() validates its own exact field set; law is a selector, not
    # an allocation parameter.
    return acceleration(geo, own_velocity,
                        {key: value for key, value in config.items() if key != 'law'},
                        maximum)


def acceleration(geo, own_velocity, config, maximum):
    """按“侧向优先、前向使用余量”生成一次名义 NED 加速度。

    由 methods.<method>.law='priority_allocation' 选择；默认仍是
    acceleration_legacy()。

    输入：
        geo：geometry(r, v) 返回的 (u, rate, closing, angles)。
            u 是主机指向目标的 NED 单位 LOS，无量纲；
            rate 是 u_dot，单位 1/s，理论上与 u 垂直；
            closing 是接近速度 Vc=-u·(v_target-v_own)，单位 m/s。
            Vc>0 表示距离缩小，Vc<0 表示远离。angles 不参与分配，
            因此竖直 LOS 的无效角速率 NaN 不会妨碍向量 PN。
        own_velocity：同一快照的主机 NED 速度三元组，单位 m/s。
            此处需要主机绝对速度模长判断低速，不能用相对速度代替。
        config：guidance.yaml 中 methods.pn_truth 的完整参数字典：
            gain：PN 导航系数 N，无量纲，有限正数。
            closing_speed：期望接近速度，m/s，有限正数。
            closing_speed_gain：接近速度误差增益 k，1/s，有限正数。
            forward_accel_max：前向需求上限，m/s²。
            forward_accel_min：起步条件成立时的最低前向预留，m/s²。
            startup_speed：判定主机低速的速度模长阈值，m/s，有限正数。
        maximum：公共 accel_max，即合加速度球形额度 A，m/s²，
            有限正数。要求 0<=forward_accel_min<=forward_accel_max<=A。

    返回：
        (command, unsaturated, diagnostic)：
        command：已分配的名义加速度 (a_N, a_E, a_D)，m/s²。
            不叠加重力；不是 PX4 最终执行量，后续视场筛选仍可修改它。
        unsaturated：原始侧向需求 + 前向需求*u，m/s²。
            “未分配”仅指尚未按 A 分配；前向需求已受 forward_accel_max
            约束，不能理解为没有经过任何上限的原始速度误差输出。
        diagnostic：可还原本次分配的字典。速度/误差单位为 m/s；
            lateral_* 向量和额度、forward_* 标量单位均为 m/s²。
            startup_reserve_enabled 记录低速且接近速度不足的条件，
            即使配置的最低预留为零，该条件也可能为 True。
            allocation_limited 表示侧向或前向需求被额度削减，采用严格
            浮点比较；它不表示后续筛选或 PX4 饱和，也不是整体缩放比例。

    分配步骤：
        1. 侧向需求为 N*max(Vc,0)*u_dot；Vc<=0 时关闭该侧向项。
        2. 误差 e=期望 Vc-实际 Vc。仅 |v_own|<startup_speed 且 e>0 时
           预留 f_min；速度恰好等于阈值时不预留。每次直接判断当前快照，
           没有起步阶段状态、等待时间或斜坡。
        3. 前向需求 min(f_max,max(f_min,k*max(e,0)))，始终非负；
           达到或超过期望接近速度时，预留与前向需求均为零。
        4. 侧向模长最多 sqrt(A²-f_min²)，仅缩放侧向，保留其方向。
        5. 前向分配 min(前向需求,sqrt(A²-|侧向分配|²))，再沿 u 合成。

    因侧向与 u 正交，合模长平方等于 |侧向|²+前向²，从而不超过 A²
    （允许浮点误差）。起步条件成立时，预留使可用前向额度至少为 f_min；
    合成后不再整体缩放，以免削弱已优先分配的侧向项与起步预留。
    该保证只针对名义指令，后续筛选、PX4 倾角/推力饱和可能破坏它。
    接近速度控制不是主机绝对速度限制，也不提供主动负向制动或末段停车。

    前提与异常：
        两机位置和速度须来自同一时刻、同一 NED 坐标系；geo 应由 geometry
        生成。本函数检查分配输入的有限性，但不重新归一化 u 或投影 rate，
        不校验时间同步或坐标系。参数/向量无效、计算结果非有限或合模长超过
        容差时抛 ValueError。合模长容差为 1e-9*max(1,A)，单位 m/s²。
    """
    validate_parameters(config, maximum)
    u, rate, closing, _ = geo
    # 不检查 angles：近竖直 LOS 时其角速率允许 NaN，向量几何仍然有效。
    if (any(len(v) != 3 for v in (u, rate, own_velocity))
            or not all(math.isfinite(x) for x in (*u, *rate, closing, *own_velocity))):
        raise ValueError('non-finite or invalid PN allocation vectors')
    if abs(math.hypot(*u)-1.) > 1e-6:
        raise ValueError('PN LOS must be a unit vector')
    # 估计器的方向与角速率在解析上正交；投影消除浮点残差，粗差按输入故障拒绝。
    rate_radial = sum(a*b for a, b in zip(u, rate))
    rate_norm = math.hypot(*rate)
    if abs(rate_radial) > 1e-3*max(1., rate_norm):
        raise ValueError('PN rate is not orthogonal to the LOS')
    if rate_radial:
        rate = tuple(x-rate_radial*y for x, y in zip(rate, u))

    # e>0 表示接近不足；own_speed 是主机三维速度模长，不是 Vc 或相对速率。
    own_speed = math.hypot(*own_velocity)
    error = config['closing_speed'] - closing
    startup = own_speed < config['startup_speed'] and error > 0
    reserve = config['forward_accel_min'] if startup else 0.

    # k 的单位为 1/s，乘速度误差后得到 m/s²。起步时需求不低于预留；
    # max(error,0) 防止主动负向制动，外层 min 则限制前向需求的最大值。
    desired = min(config['forward_accel_max'],
                  max(reserve, config['closing_speed_gain'] * max(error, 0.)))

    # 侧向是“垂直 LOS”，不等于仅水平转向；可能包含 NED 的竖直分量。
    lateral_raw = tuple(config['gain'] * max(closing, 0.) * du for du in rate)

    # 先给起步前向留出 reserve²，再将其余平方额度交给侧向。
    # 只有 reserve 生效时才主动给前向留额度；其余情况下侧向可以用满 A。
    lateral_limit = math.sqrt(max(0., maximum**2 - reserve**2))
    raw_norm = math.hypot(*lateral_raw)
    # 零侧向需求不做除法，保持零；有需求时只缩模长，不改变侧向方向。
    scale = min(1., lateral_limit/raw_norm) if raw_norm else 1.
    lateral = tuple(x*scale for x in lateral_raw)

    # 球形额度的剩余量用勾股关系计算，不能直接用 A-|lateral|。
    # max(0,...) 防止浮点舍入使根号内出现很小的负数。
    available = math.sqrt(max(0., maximum**2 - math.hypot(*lateral)**2))
    forward = min(desired, available)
    command = tuple(float(a + forward*x) for a, x in zip(lateral, u))
    # 保存分配前的可比较需求；不使用无限 A 重算，以免改变预留与分配语义。
    unsaturated = tuple(float(a + desired*x) for a, x in zip(lateral_raw, u))

    # NaN 与上限比较会返回 False，必须先独立检查有限性，不能只检查超限。
    if not all(math.isfinite(x) for x in (
            own_speed, error, *lateral_raw, *lateral, available, *command, *unsaturated)):
        raise ValueError('non-finite PN allocation result')
    # 这里只验证额度不变量，不对合成结果进行第二次整体缩放。
    if math.hypot(*command) > maximum + 1e-9*max(1., maximum):
        raise ValueError('PN allocation exceeds accel_max tolerance')

    # 保留原始需求与各级额度，使在线/离线诊断能够逐步还原本次分配。
    diagnostic = dict(
        formula='priority_allocation', gain=float(config['gain']),
        accel_max=float(maximum), saturation_ratio=None, rate_radial=float(rate_radial),
        closing_speed=float(closing), desired_closing_speed=config['closing_speed'],
        closing_speed_error=float(error), own_speed=float(own_speed),
        startup_reserve_enabled=bool(startup),
        lateral_raw=tuple(map(float, lateral_raw)),
        lateral_allocated=tuple(map(float, lateral)),
        lateral_limit=float(lateral_limit),
        forward_desired=float(desired), forward_reserve=float(reserve),
        forward_available=float(available), forward_allocated=float(forward),
        allocation_limited=bool(raw_norm > lateral_limit or desired > available))
    return command, unsaturated, diagnostic
