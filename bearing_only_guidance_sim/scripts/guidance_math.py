"""仿真测角与相机坐标变换。

约定：角度均为 rad；四元数采用 Hamilton 乘法和 (w, x, y, z) 顺序。
N 为局部 NED 系（北、东、下），B 为机体 FRD 系（前、右、下）。
姿态 q 表示 B -> N 的旋转；C 系与 B 系的分量关系为：
    C 随安装倾角旋转，+X_C 对齐光轴；默认倾角为零。
本模块供仿真测角、模型和图像工具使用。
"""
import math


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
