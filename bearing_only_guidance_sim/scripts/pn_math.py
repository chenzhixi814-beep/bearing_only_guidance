"""同步真值的视线几何与真比例导引（PN）。

向量分量顺序均为 NED（北、东、下），长度 m、速度 m/s、加速度 m/s²。
角度使用 rad，角速率使用 rad/s；计算与 ROS 消息、PX4 发布逻辑相互独立。
"""
import math


def geometry(r, v):
    """由相对位置 r=p_target−p_uav、相对速度 v=v_target−v_uav 计算几何。

    返回 (u, u_dot, Vc, angles)：
      u：无人机指向目标的单位 LOS；u_dot：该单位向量在 NED 中的导数（1/s）。
      Vc：接近速度（m/s），接近为正、远离为负。
      angles：(方位角, 高低角, 方位角速率, 高低角速率, 角速率有效标志)。
    两位置与两速度必须来自同一坐标系、同一采样时刻。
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
    """返回限幅后的 NED 加速度；gain 无量纲，forward/maximum 单位 m/s²。

    a_PN=gain*max(Vc,0)*u_dot 为垂直 LOS 的横向修正；forward*u 沿 LOS 加速。
    Vc≤0 时关闭横向项，仍保留纵向项，支持静止起步及穿越后的继续制导。
    不叠加重力，也不保证速度恒定或速度方向始终与 LOS 一致。
    """
    u, rate, closing, _ = geo
    raw = tuple(gain*max(closing, 0.)*du+forward*x for x, du in zip(u, rate))
    # 按合成向量模长等比例缩放，保留方向；不是逐轴裁剪。
    scale = min(1., maximum/math.hypot(*raw))
    return tuple(x*scale for x in raw)
