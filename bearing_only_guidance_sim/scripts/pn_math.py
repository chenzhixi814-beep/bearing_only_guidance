"""同步真值的视线几何与真比例导引（PN）。

向量分量顺序均为 NED（北、东、下），长度 m、速度 m/s、加速度 m/s²。
角度使用 rad，角速率使用 rad/s；计算与 ROS 消息、PX4 发布逻辑相互独立。
"""
import math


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


def acceleration(geo, gain, forward, maximum):
    """合成 PN 修正与沿视线加速，返回按总模长限幅的 NED 加速度指令。

    输入：
        geo：geometry(r, v) 返回的四元素元组 (u, rate, closing, angles)。
            u：指向目标的三维 NED 单位向量，无量纲。
            rate：u 的三维 NED 时间导数，单位 1/s，与 u 垂直。
            closing：接近速度 Vc，单位 m/s，接近为正、远离为负。
            angles：角度诊断元组；本函数不使用，但 geo 中须保留这一项。
        gain：PN 增益，无量纲，对应 pn_gain，项目默认 3.0。
            未限幅时，gain 越大，同样视线变化产生的横向修正越大。
            这里的“横向”指垂直视线，可能包含 NED 的竖直分量。
        forward：沿当前视线指向目标的加速度大小，单位 m/s²，
            对应 pn_forward_accel，项目默认 2.0。方向由 u 决定，
            不一定沿机头或当前速度方向；它是加速度，不是目标速度。
        maximum：合成加速度向量的模长上限，单位 m/s²，
            对应 pn_accel_max，项目默认 5.0；不是每个坐标轴各自的上限。
        调用方须保证 gain、forward、maximum 为有限正数，并提供有效 geo；
        项目在 Guidance 初始化时校验这三个标量，本函数不重复校验。

    输出：三元素元组 (a_N, a_E, a_D)，单位 m/s²，模长不超过 maximum
        （允许浮点误差）；正方向分别为北、东、下，a_D < 0 表示向上加速。
        不叠加重力，也不保证速度恒定或速度方向始终与视线一致。

    合成规则：
        raw = gain * max(closing, 0) * rate + forward * u。
        第一项垂直视线，第二项沿视线；Vc <= 0 时仅保留第二项，
        因而相对静止时仍有朝目标的起步加速度，远离时也继续朝目标加速。
        超过 maximum 时，两项合成后一起缩小；限幅后的沿视线分量
        可能小于 forward，并不为纵向加速度单独保留额度。

    注意：若脱离项目约束使 raw 恰为零，下方除法会抛 ZeroDivisionError；
        有效几何中 u 与 rate 垂直，且 forward > 0，故 raw 不会为零。
    """
    u, rate, closing, _ = geo
    raw = tuple(gain*max(closing, 0.)*du+forward*x for x, du in zip(u, rate))
    # hypot(*raw) = sqrt(a_N² + a_E² + a_D²)，是限幅前的总加速度大小。
    # scale 无量纲：未超限时为 1；超限时为 maximum/|raw|，取值在 (0, 1)。
    # 三轴乘同一比例，保留合成方向。例如 raw=(6,8,0)、maximum=5，
    # 则 |raw|=10、scale=0.5，输出 (3,4,0)，总模长为 5 m/s²。
    scale = min(1., maximum/math.hypot(*raw))
    return tuple(x*scale for x in raw)
