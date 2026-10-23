"""理想测角、视线方向还原，以及观测采样时刻的姿态插值。

约定：角度均为 rad；四元数采用 Hamilton 乘法和 (w, x, y, z) 顺序。
N 为局部 NED 系（北、东、下），B 为机体 FRD 系（前、右、下）。
姿态 q 表示 B -> N 的旋转；C 系与 B 系的分量关系为：
    C 随安装倾角旋转，+X_C 对齐光轴；默认倾角为零。
本模块只计算几何方向，不计算目标距离或速度大小。调用方使用
    velocity_NED = guidance_speed * los_ned(...)
生成恒定速率的速度指令。
"""
import math
from collections import deque


def unit(values):
    """归一化向量或四元数，返回 tuple；拒绝非有限值和近零模长。"""
    if not all(math.isfinite(v) for v in values):
        raise ValueError('non-finite geometry')
    # hypot 同时适用于三维向量和四维四元数，比直接平方求和更抗溢出。
    norm = math.hypot(*values)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('zero geometry')
    return tuple(float(v) / norm for v in values)


def rotate(q, v):
    """用 q 将向量 v 从旋转前的坐标系转换到旋转后的坐标系。

    在本模块中，传入姿态 q 表示 B -> N；传入其共轭则表示 N -> B。
    只归一化四元数，保留输入向量的模长。
    """
    w, x, y, z = unit(q)
    # Hamilton 旋转 q * (0, v) * q 的共轭，展开为叉积形式：
    # t = 2 * q_xyz × v；v_rotated = v + w*t + q_xyz × t。
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def camera_axes(tilt=0.):
    """C 三轴在 FRD 中的分量；tilt 为有限 rad，正角向机头。"""
    if not math.isfinite(tilt):
        raise ValueError('camera tilt must be finite')
    s, c = math.sin(tilt), math.cos(tilt)
    return ((s, 0., -c), (-c, 0., -s), (0., 1., 0.))


def camera_optical_quaternion(tilt=0.):
    """光学 O -> FLU base_link 的 Hamilton 四元数 (w,x,y,z)。"""
    camera_axes(tilt)  # validate
    # Ry(tilt) Rz(-pi/2): O axes are +Z_C, -Y_C, X_C.
    h = math.sqrt(.5)
    c, s = math.cos(tilt/2), math.sin(tilt/2)
    return (h*c, -h*s, h*s, -h*c)


def bearing(relative_ned, q, tilt=0.):
    """由 NED 相对位置及机体姿态生成理想测角，返回 (beta, alpha)。

    relative_ned 为“目标位置 - 载机位置”，两位置须使用同一 NED 参考系。
    此处只保留方向；理想观测模型使用真值姿态 q 生成角度。
    注意返回顺序是 beta、alpha，而 los_ned 的入参顺序是 alpha、beta。
    """
    w, x, y, z = unit(q)
    # 单位四元数的逆等于共轭 (w, -x, -y, -z)：将 N 系视线转入 B 系。
    bx, by, bz = rotate((w, -x, -y, -z), unit(relative_ned))
    # B -> C 安装旋转，再按项目测角定义计算两个角。
    cx, cy, cz = (sum(a*b for a, b in zip(axis, (bx, by, bz)))
                  for axis in camera_axes(tilt))
    # beta 是 XZ 平面内的方向角；alpha 描述偏离 XZ 平面的角度。
    # atan2 保留象限信息；此处是理想全空间测角，没有视场裁剪。
    return math.atan2(-cz, cx), math.atan2(cy, math.hypot(cx, cz))


def los_ned(alpha, beta, q, tilt=0.):
    """由 C 系测角还原 NED 视线单位向量，输出顺序为 (北, 东, 下)。

    alpha、beta 对应观测消息的 q_alpha、q_beta，单位 rad。
    速度制导调用方传入观测采样时刻的 PX4 估计姿态 q，而非接收时刻姿态，
    避免机体转动时把不同时刻的数据混用于坐标转换。
    """
    if not all(math.isfinite(v) for v in (alpha, beta)):
        raise ValueError('non-finite angles')
    # 测角公式的逆变换：在 C 系构造单位视线，不需要目标距离。
    cx, cy, cz = math.cos(alpha)*math.cos(beta), math.sin(alpha), -math.cos(alpha)*math.sin(beta)
    # C -> B 使用安装旋转的逆，然后由姿态 q 旋转到 NED。
    # 最后再次归一化，消除浮点误差，使调用方乘速度后得到指定速率。
    axes = camera_axes(tilt)
    body = tuple(sum(axis[i]*v for axis, v in zip(axes, (cx, cy, cz))) for i in range(3))
    return unit(rotate(q, body))


def yaw(q):
    """从 B -> N 姿态提取 NED 航向角，单位 rad，范围约为 [-pi, pi]。

    北向为 0，东向为 +pi/2。制导调用方在每次接管时锁存此航向。
    """
    w, x, y, z = unit(q)
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class AttitudeBuffer:
    """保存最近 2 秒的姿态，查询指定采样时刻的姿态；时间单位均为 ns。

    仅在相邻姿态间插值，允许的两端样本间隔不超过 100 ms。
    不做外推；没有足够样本时返回 None，由调用方等待或处理输入失效。
    """
    def __init__(self):
        self.samples = deque()

    def add(self, stamp, q):
        """加入姿态样本；同一时间戳用新值替换，时间回退则报错。"""
        q = unit(q)
        if self.samples and stamp < self.samples[-1][0]:
            raise ValueError('attitude time moved backward')
        if self.samples and stamp == self.samples[-1][0]:
            self.samples.pop()
        self.samples.append((stamp, q))
        # 以最新样本时间为基准淘汰旧样本，限制缓存的时间跨度。
        while self.samples and stamp - self.samples[0][0] > 2_000_000_000:
            self.samples.popleft()

    def at(self, stamp):
        """取指定时刻的姿态；命中原始样本直接返回，否则做最短弧 SLERP。"""
        previous = None
        for time, q in self.samples:
            if time == stamp:
                return q
            if time > stamp:
                # previous 和当前样本分别是查询时刻的左、右括点。
                # 没有左括点或整个括区超过 100 ms，都不提供插值结果。
                if previous is None or time - previous[0] > 100_000_000:
                    return None
                before, p = previous
                # 插值比例：左端为 0，右端为 1；此分支中严格位于两端之间。
                f = (stamp-before)/(time-before)
                dot = sum(a*b for a, b in zip(p, q))
                # q 与 -q 表示同一姿态。点积为负时翻转符号，选择最短旋转弧。
                if dot < 0:
                    q, dot = tuple(-a for a in q), -dot
                # 防止浮点误差使点积略大于 1，导致 acos 超出定义域。
                dot = min(1., dot)
                if dot > .9995:
                    # 两姿态非常接近时，用归一化线性插值避免除以极小 sin(angle)。
                    return unit(tuple(a+f*(b-a) for a, b in zip(p, q)))
                angle = math.acos(dot)
                # 标准球面线性插值；angle 是四维单位四元数之间的夹角，
                # 对应物理旋转角的一半。权重使结果沿单位四元数球面的短弧变化。
                return tuple((math.sin((1-f)*angle)*a+math.sin(f*angle)*b)/math.sin(angle)
                             for a, b in zip(p, q))
            previous = (time, q)
        # 缓存为空或查询时刻晚于最新样本，均不外推。
        return None
