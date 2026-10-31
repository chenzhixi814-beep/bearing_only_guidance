"""三类名义加速度制导与当前时刻的指令约束筛选。

阅读顺序：nominal() 生成名义加速度；acceleration_attitude() 计算期望姿态；
StaticSelector.constraints()/verify() 检查约束；select() 决定选用哪条指令。
本模块只做数学计算，不发布 ROS 消息、不发送 PX4 指令，也不自行停止心跳。
调用方 guidance_node.py 负责 Offboard 门控及失败后的处理。

统一约定：
    N：世界 NED（北、东、下）；B：机体 FRD（前、右、下）。
    位置/速度/加速度采用同一 NED 系，单位分别为 m、m/s、m/s²。
    command = (a_N, a_E, a_D, heading)，前三项为加速度，最后一项为 rad。
    a_D < 0 表示向上加速；加速度指令不额外叠加重力。
    sight 默认是光心 NED 单位视线；position_input=True 时为质心到目标的 NED 位置（m）。

PX4 映射参考 PositionControl::_accelerationControl() 和
ControlMath::bodyzToAttitude()。这里只计算饱和前的姿态/推力，并通过约束
排除超限候选；使用时需保证 PX4 的映射参数与 limits 一致。

“即时”仅检查当前目标方向在候选期望姿态下是否满足约束，没有预测窗口，
也没有姿态过渡模型。可行不代表执行过程持续可见，更不保证完成拦截。
当前速度和 v+a*dt 均检查三维包络；已越限时不提供恢复策略。
"""
from dataclasses import dataclass
import math
from pathlib import Path
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
import yaml
from guidance_math import camera_axes

# 名义制导周期，仿真秒；定时器和墙钟求解预算共用。
GUIDANCE_PERIOD_S = 0.02

# 标准重力加速度，m/s²；与所对照 PX4 映射中的重力常数一致。
G = 9.80665


def load_limits(path=None, vehicle=None):
    """读取并校验制导能力限制，返回参数字典。

    参数：
        path：YAML 文件路径，str 或 pathlib.Path；None 时读取本包的
            config/guidance.yaml。配置在调用时读取，不自动监控文件变化。

    vehicle：已加载机体配置；None 时缺少机体字段则读取默认 custom_drone.yaml；
        False 表示原 X500。完整 resolved 文件直接使用其中的标定值。
    返回：dict，合并机体字段后的完整配置。当前算法使用以下参数：
        velocity_gain：速度误差转加速度的比例增益，1/s。
        accel_max：合加速度模长上限，m/s²，不是逐轴上限。
        speed_max：当前及 v+a*dt 的三维速度模长上限，m/s。
        tilt_max_deg：期望机体下轴与 NED 下轴的最大夹角，deg。
        hover_thrust：悬停时的归一化总推力，无量纲。
        thrust_min/thrust_max：归一化总推力下限/上限，无量纲。
        acceleration_decoupled：bool；True 时生成姿态的 body-z 不包含
            a_D，False 时包含；对应 PX4 的水平/竖直加速度解耦选项。
        jerk_max：相邻指令加速度变化率的模长上限，m/s³。
        yaw_rate_max：相邻航向指令最短角差的变化率上限，rad/s。
        align_yaw_to_target：是否将航向目标对准 LOS 水平投影；False 时由
            制导节点锁存接管时的 PX4 局部 NED 航向。
        solver_budget_ratio：名义制导周期的预算比例，(0, 1]；预算按墙钟计时。
        solver_maxiter：SLSQP 最大迭代次数，正整数。

    异常：参数缺失、类型错误、非有限值或不满足限制时抛 ValueError；
        文件读取错误和 YAML 解析错误向调用方传播。校验要求
        0 < tilt_max_deg < 89，以及
        0 < thrust_min < hover_thrust < thrust_max <= 1。
    """
    path = path or Path(__file__).resolve().parents[1]/'config/guidance.yaml'
    config = yaml.safe_load(Path(path).read_text())
    positive = ( 'accel_max', 'speed_max', 'tilt_max_deg', 'hover_thrust',
                'thrust_min', 'thrust_max', 'jerk_max', 'yaw_rate_max', 'solver_budget_ratio')
    if not isinstance(config, dict):
        raise ValueError('guidance configuration must be a mapping')
    if 'solver_budget_ms' in config:
        raise ValueError('solver_budget_ms was removed; use solver_budget_ratio (fraction of guidance period)')
    # Resolved session files already contain calibrated vehicle values. Source
    # guidance files obtain them from the vehicle; never duplicate them in YAML.
    vehicle_keys = ('speed_max', 'tilt_max_deg', 'thrust_min', 'thrust_max', 'hover_thrust')
    if vehicle is not None or any(key not in config for key in vehicle_keys):
        if vehicle is None:
            from vehicle_performance import load_performance
            vehicle = load_performance(Path(__file__).resolve().parents[1]/'config/custom_drone.yaml')
        if vehicle is False:
            # Explicit original-X500 mode; hover is calibrated from its SDF at launch.
            values = dict(speed_max=40., tilt_max_deg=82., thrust_min=.03, thrust_max=1., hover_thrust=1/6)
        else:
            values = {key: vehicle[key] for key in vehicle_keys if key != 'hover_thrust'}
            values['hover_thrust'] = 1/vehicle['thrust_to_weight']
        config.update(values)
    for name in positive:
        if type(config.get(name)) not in (int, float) or not math.isfinite(config[name]) or config[name] <= 0:
            raise ValueError(f'{name} must be finite and positive')
    if not 0 < config['tilt_max_deg'] < 89 or not 0 < config['thrust_min'] < config['hover_thrust'] < config['thrust_max'] <= 1:
        raise ValueError('invalid tilt/thrust bounds')
    if config['solver_budget_ratio'] > 1:
        raise ValueError('solver_budget_ratio must be in (0, 1]')
    config.setdefault('align_yaw_to_target', True)  # Old experiment YAMLs keep their original behavior.
    for name in ('acceleration_decoupled', 'enable_fov_constraints', 'align_yaw_to_target'):
        if type(config.get(name)) is not bool:
            raise ValueError(f'{name} must be boolean')
    if type(config.get('solver_maxiter')) is not int or config['solver_maxiter'] <= 0:
        raise ValueError('solver_maxiter must be a positive integer')
    allowed = {*positive, 'solver_maxiter', 'acceleration_decoupled', 'methods', 'default_method', 'thrust_calibration', 'enable_fov_constraints', 'align_yaw_to_target', 'acceleration_tracking'}
    if set(config) - allowed:
        raise ValueError(f'unknown guidance fields: {sorted(set(config)-allowed)}')
    from acceleration_tracking import validate_config
    validate_config(config.get('acceleration_tracking'))
    if config['acceleration_tracking']['enabled'] and config['acceleration_tracking']['command_accel_max'] < config['accel_max']:
        raise ValueError('command_accel_max must cover accel_max')
    methods = config.get('methods', {})
    if not isinstance(methods, dict):
        raise ValueError('methods must be a mapping')
    if 'velocity_los' in methods:
        raise ValueError('velocity_los 已移除，pursuit_los 使用加速度接口及对应 PX4 标定路径；请更新 methods 配置。')
    if set(methods) != {'pursuit_los', 'pn_los', 'pn_truth', 'pursuit_truth', 'parallel_truth'}:
        raise ValueError('methods must define all five guidance methods')
    if config.get('default_method') not in methods:
        raise ValueError('invalid default_method')
    for method, fields in methods.items():
        if not isinstance(fields, dict):
            raise ValueError(f'methods.{method} must be a mapping')
        if method == 'pn_truth':
            from pn_math import (LAW_LEGACY, validate_law, validate_parameters,
                                 validate_legacy_parameters)
            validate_law(fields.get('law', LAW_LEGACY))
            validate_parameters(fields, config['accel_max'])
            validate_legacy_parameters(fields, config['accel_max'])
            continue
        if method == 'pn_los':
            from pn_math import (LAW_ALLOCATED, LAW_LEGACY, validate_law,
                                 validate_parameters, validate_legacy_parameters)
            law = validate_law(fields.get('law', LAW_LEGACY))
            allowed = {'gain', 'legacy_forward_accel', 'closing_speed',
                       'closing_speed_gain', 'forward_accel_min',
                       'forward_accel_max', 'startup_speed', 'law'}
            if set(fields) - allowed:
                raise ValueError('unknown fields in methods.pn_los')
            if not {'gain', 'legacy_forward_accel'} <= set(fields):
                raise ValueError('methods.pn_los requires gain and legacy_forward_accel')
            validate_legacy_parameters(fields, config['accel_max'])
            allocation = {'closing_speed', 'closing_speed_gain', 'forward_accel_min',
                          'forward_accel_max', 'startup_speed'}
            present = allocation & set(fields)
            if present != allocation:
                # Allocation fields are optional under the legacy law but must be
                # complete when present, so one file remains valid under both laws.
                if present or law == LAW_ALLOCATED:
                    raise ValueError('methods.pn_los allocation fields must be complete')
            else:
                validate_parameters(fields, config['accel_max'])
            continue
        required = {
                    'pursuit_truth': ('speed', 'velocity_gain'),
                    'parallel_truth': ('closing_speed', 'velocity_gain'),
                    'pursuit_los': ('speed', 'velocity_gain')}[method]
        if set(fields) != set(required):
            raise ValueError(f'unknown or missing fields in methods.{method}')
        for key in required:
            value = fields.get(key)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'methods.{method}.{key} must be finite and positive')
    return config


def wrap(angle):
    """将有限角度 angle（rad）折回 [-π, π]，返回浮点角度（rad）。

    用于计算航向的最短有符号角差，避免跨越 ±π 时误判为大幅转动。
    例如 wrap(179° - (-179°)) 约为 -2°；调用时必须先换算为 rad。
    不单独检查有限性，调用方应提供有效角度。
    """
    return math.atan2(math.sin(angle), math.cos(angle))


def nominal(method, geo, own_velocity, target_velocity, speed, gain, maximum, pn_config=None):
    """生成 NED 名义加速度；PN 由 methods.<method>.law 选择公式。

    maximum 为公共 accel_max；pn_config 为对应方法的字典。
    几何和两机速度须来自同一快照。PN 诊断调用方直接使用
    pn_acceleration() 的一次计算结果，不使用无限额度重算 PN。
    """
    from pn_math import LAW_LEGACY, pn_acceleration
    if method in ('pn_truth', 'pn_los'):
        return pn_acceleration(pn_config.get('law', LAW_LEGACY), geo, own_velocity,
                               pn_config, maximum)[0]
    desired = np.asarray(geo[0])*speed
    if method == 'parallel_truth':
        desired = desired+target_velocity
    elif method not in ('pursuit_truth', 'pursuit_los'):
        raise ValueError('unknown acceleration guidance method')
    raw = gain*(desired-own_velocity)
    return tuple(raw*min(1., maximum/max(float(np.linalg.norm(raw)), 1e-12)))


def acceleration_attitude(accel, heading, limits):
    """按 PX4 饱和前的映射，将加速度/航向转换为期望姿态和推力。

    参数：
        accel：NED 加速度 (a_N, a_E, a_D)，m/s²，长度为 3；不含额外
            重力项。正的 a_D 是向下加速。
        heading：期望航向参考，rad，北为 0、东为 +π/2。
        limits：参数字典；本函数使用 acceleration_decoupled 和
            hover_thrust。倾角和推力上下限由 constraints() 另外检查。

    返回：(matrix, tilt, thrust)。
        matrix：形状 (3, 3) 的 numpy.ndarray，表示 FRD -> NED；三列
            依次为机体前、右、下轴在 NED 中的分量。因此 NED 方向转换
            到机体系要使用 matrix.T，而不是 matrix。
        tilt：期望机体下轴与 NED 下轴的夹角，rad；尚未施加倾角限幅。
        thrust：归一化总推力标量，无量纲；不是牛顿，也不是三轴推力
            向量，尚未施加最小/最大推力限幅。

    映射：耦合时 body-z ∝ (-a_N,-a_E,G-a_D)，解耦时最后一项为 G；
        thrust = (G-a_D)*hover_thrust/G/body_z_D。
        heading 用来构造水平参考，再和 body-z 一起确定完整姿态。

    异常：方向退化、相关输入非有限或 body_z_D <= 1e-6 时抛 ValueError。
        仅支持正常朝上的机体，不构造倒飞/水平 body-z 的姿态。
        调用方仍须保证 accel 形状正确；返回并不表示满足所有能力限制。
    """
    a = np.asarray(accel, dtype=float)
    z = np.array([-a[0], -a[1], G if limits['acceleration_decoupled'] else G-a[2]])
    norm = float(np.linalg.norm(z))
    if norm < 1e-9 or not np.isfinite(z).all() or not math.isfinite(heading):
        raise ValueError('undefined acceleration attitude')
    # z 是机体下轴在 NED 中的单位方向；悬停时应为 (0,0,1)。
    z /= norm
    tilt = math.acos(float(np.clip(z[2], -1, 1)))
    if z[2] <= 1e-6:
        raise ValueError('non-upright acceleration attitude')
    # 这里只算原始推力。筛选通过的候选应处于 PX4 的饱和范围之内，
    # 否则 PX4 再次限幅可能改变这里用于视场判断的姿态/推力关系。
    thrust = (G-a[2])*limits['hover_thrust']/G/z[2]
    # 取水平航向参考右侧的正交方向作为参考 y 方向，再按 PX4 的叉积顺序
    # 构造正交右手系；z[2]>0 保证这里不会出现水平 body-z 奇异性。
    x = np.cross((-math.sin(heading), math.cos(heading), 0), z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack((x, y, z)), tilt, float(thrust)


def attitude_quaternion(matrix):
    """将 FRD -> NED 旋转矩阵转换为 Hamilton 四元数。

    参数：matrix 为形状 (3, 3) 的有效正交旋转矩阵，通常来自
        acceleration_attitude()；调用方负责保证矩阵有效。
    返回：Python float 元组 (w, x, y, z)，仍表示 FRD -> NED。
        SciPy 默认输出 (x,y,z,w)，这里显式重排以匹配 guidance_math。
    """
    x, y, z, w = Rotation.from_matrix(matrix).as_quat()
    return (float(w), float(x), float(y), float(z))


@dataclass
class Selection:
    """一次选择的结果容器；本身不执行计算或发布。

    所有指令均为 (a_N,a_E,a_D,heading)，单位 (m/s²,m/s²,m/s²,rad)。
    """
    command: object  # 最终选用的指令 tuple；没有可选指令/输入无效时为 None。
    reason: str  # nominal/off/filtered/revalidated previous，或求解/输入失败原因。
    feasible: object  # off 为 None（未检查）；filter 为是否有通过复核的候选。
    corrected: bool  # 候选是否偏离名义指令。
    elapsed_ms: float  # select() 墙钟耗时，ms；包含检查、求解及后备复核等。
    checks: dict  # 已保留的约束余量；有可行候选时为该候选，否则可能仍是名义余量。
    candidate: object = None  # filter 的可行候选 tuple；off 或失败为 None。
    nominal_feasible: object = None  # 优化前名义指令的检查结果，输入无效时为 False。


class StaticSelector:
    """持有相机、能力限制及上一条选用指令的即时选择器。

    previous 仅由调用方 record_execution() 记录实际执行指令；
    它不是实际测得的加速度。首次调用/reset() 后没有变化约束。
    本类不处理目标首次进入视场的事件，也不预测后续飞行状态。
    """
    def __init__(self, camera, limits, mode='off', *, position_input=False):
        """初始化选择器，无返回值。

        参数：
            camera：camera_up.CameraModel 实例，包含安装角 tilt（rad）、
                width/height、fx/fy（px）、mx/my（每侧裕量，px）。
            limits：load_limits() 返回的已校验参数；构造时浅复制字典。
            mode：'off' 直接返回名义指令，不检查约束；
                'static_filter' 选用经过筛选的可行指令。
        异常：未知 mode 抛 ValueError；不在此重复校验整个 limits。
        """
        if mode not in ('off', 'static_filter'):
            raise ValueError('unknown constraint mode')
        self.camera, self.limits, self.mode = camera, dict(limits), mode
        self.previous = None
        # 每一行是相机 C 轴在 FRD 中的分量，左乘机体系向量得到 C 坐标。
        self.position_input = position_input
        self.axes = np.asarray(camera_axes(camera.tilt))

    def reset(self):
        """清除 previous，无返回值；保留相机、限制及模式。

        下一次选择不检查相对上一指令的加速度差/航向差。
        会话重置和故障清理由调用方决定何时调用本函数。
        """
        self.previous = None

    def record_execution(self, command):
        """Called by the publisher (or offline plant) only after execution."""
        self.previous = np.asarray(command, dtype=float).copy()

    def constraints(self, command, sight, velocity, dt):
        """计算约束余量，约定每项 >= 0 表示满足该项约束。

        参数：
            command：长度 4 的候选 (a_N,a_E,a_D,heading)，SI 单位及 rad。
            sight：长度 3 的光心 NED 单位 LOS；position_input=True 时为质心相对位置（m）。
            velocity：长度 3 的当前本机 NED 速度，m/s；不是目标相对速度。
            dt：相邻指令的时间间隔，s；用于加速度差和航向差上限。
                调用方应提供正的有限数，实时节点使用实际发布间隔，首条使用 0.02 s 检查速度包络。

        返回：dict[str, 数值]，各余量的单位不完全相同：
            depth：单位 LOS 在相机光轴方向的分量减 1e-6，无量纲，
                用于排除相机后方和几乎零正深度；不是目标距离（m）。
            left/right/top/bottom：带裕量矩形视场的齐次不等式余量，
                无量纲；不是像素余量。像素余量由 CameraModel.project 计算。
            acceleration：accel_max - |a|，m/s²。
            tilt：tilt_max（换算为 rad）- 期望倾角，rad。
            thrust_min/thrust_max：距归一化推力下/上界的余量，无量纲。
            speed：speed_max - |velocity|，m/s。当前已超速时这项为负，
                与候选无关，因此当前实现会拒绝全部候选，不提供超速恢复。
            speed_next：speed_max - |velocity+a*dt|，m/s。
            speed_tangent：仅当速度距上限不超过 1e-6 m/s 或已越限时
                增加，值为 -velocity·a，m²/s³；>=0 表示不继续增加速度
                模长的平方。不是下一时刻速度检查。
            jerk：仅有 previous 时增加，jerk_max*dt - |a-a_previous|，
                单位 m/s²；检查加速度差，不是直接返回 jerk 值。
            yaw_rate：仅有 previous 时增加，yaw_rate_max*dt 减去航向
                最短角差的绝对值，单位 rad；不是直接返回航向角速度。

        前提：方向输入已归一化；位置输入保留距离。velocity 形状正确，limits 已校验。
            本函数不修改 previous，也不检查实际姿态过渡。
        异常：候选形状/有限性不合格或姿态映射退化时抛 ValueError；
            其他错误形状也可能由 NumPy 抛出异常。
        """
        c, cfg = np.asarray(command, dtype=float), self.limits
        if c.shape != (4,) or not np.isfinite(c).all() or not np.isfinite(velocity).all():
            raise ValueError('non-finite command/state')
        r, tilt, thrust = acceleration_attitude(c[:3], c[3], cfg)
        # NED -> 期望 FRD -> 相机 C。C=(光轴深度, 图像向上, 图像向右)。
        body = r.T @ np.asarray(sight)
        if self.position_input:
            body = body - np.asarray(self.camera.lever_frd)
        norm = np.linalg.norm(body)
        if norm < 1e-12:
            raise ValueError('target at optical origin')
        depth, up, right = self.axes @ (body / norm)
        hx = (self.camera.width/2-self.camera.mx)/self.camera.fx
        hy = (self.camera.height/2-self.camera.my)/self.camera.fy
        speed = float(np.linalg.norm(velocity))
        # 正深度下，-hx*depth <= right <= hx*depth（竖直方向同理）。
        # 不除以 depth，可避免优化迭代靠近零深度时发生投影除零。
        result = dict(depth=depth-1e-6, left=hx*depth+right, right=hx*depth-right,
                      top=hy*depth-up, bottom=hy*depth+up,
                      acceleration=cfg['accel_max']-float(np.linalg.norm(c[:3])),
                      tilt=math.radians(cfg['tilt_max_deg'])-tilt,
                      thrust_min=thrust-cfg['thrust_min'], thrust_max=cfg['thrust_max']-thrust,
                      speed=cfg['speed_max']-speed,
                      speed_next=cfg['speed_max']-float(np.linalg.norm(np.asarray(velocity)+c[:3]*dt)))
        if speed >= cfg['speed_max']-1e-6:
            result['speed_tangent'] = -float(np.dot(velocity, c[:3]))
        if self.previous is not None:
            result['jerk'] = cfg['jerk_max']*dt-float(np.linalg.norm(c[:3]-self.previous[:3]))
            result['yaw_rate'] = cfg['yaw_rate_max']*dt-abs(wrap(c[3]-self.previous[3]))
        return result

    def verify(self, command, sight, velocity, dt):
        """独立复核候选指令，参数与 constraints() 完全一致。

        返回：(ok, checks)。ok 为 bool，要求全部余量有限且 >= -1e-7；
            1e-7 是对各项数值余量统一使用的浮点容差，不是统一物理单位。
            checks 为 constraints() 的余量字典。
            捕获 ValueError/FloatingPointError/OverflowError 时返回
            (False, {'invalid': -1.})；不把这些几何/数值错误继续抛给求解器。
        本函数不修改 previous；未捕获的编程或输入类型错误仍会传播。
        """
        try:
            checks = self.constraints(command, sight, velocity, dt)
            return all(math.isfinite(v) and v >= -1e-7 for v in checks.values()), checks
        except (ValueError, FloatingPointError, OverflowError):
            return False, {'invalid': -1.}

    def select(self, nominal_command, sight, velocity, dt=GUIDANCE_PERIOD_S, fixed_heading=False):
        """检查名义指令，必要时求解，并返回 Selection 结果。

        参数：
            nominal_command：长度 4 的名义指令 (a_N,a_E,a_D,heading)，
                加速度为 NED m/s²、航向为 rad。航向已由调用方给出。
            sight：默认光心 NED 单位 LOS；position_input=True 时为质心相对位置（m）。
                单位方向长度 3、有限，模长误差须
                <= 1e-6；它与 velocity 应来自同一同步状态。
            velocity：当前本机 NED 速度，m/s，长度 3、有限。
            dt：指令时间间隔，s，默认 .02（50 Hz），须有限且 > 0。
            fixed_heading：True 时仅优化三轴加速度，航向保持 nominal_command[3]。

        返回：Selection；各字段见该数据类的注释。
            off：直接返回名义指令，candidate=None，可行性为 None（未检查）。
            static_filter：command 为可行名义指令、优化指令或复核通过
                的 previous；都没有时 command=None。
            两种模式对无效形状/非有限数/非单位 LOS/无效 dt 都返回
                command=None，而不是继续选用输入。

        步骤：先检查名义指令；可行就直接采用。不可行时，filter
            用四维 SLSQP 优化加速度和航向，独立复核结果；未取得可接受
            候选时，再用当前状态复核 previous。复用上一指令仍需满足
            全部约束，包括视场，不能仅凭“上周期可行”直接沿用。

        状态与失败：
            select 不修改 previous；发布方或离线模型调用 record_execution。
            求解器抛出的 Exception 被记录为失败原因，然后尝试后备复核；
            求解未成功不证明整个约束问题不存在可行解。
            输入转 NumPy 数组发生在失败包装之外，不可转换的输入类型
            仍可能直接抛异常；正常调用应传入数值序列。

        时间：使用墙钟计时。预算从进入 select() 开始计算，求解回调中
            协作检查；超过预算的求解结果不接受，也不接受超时后备复核结果。
            elapsed_ms 仍可能超过预算，不提供硬实时强制中断。
        """
        start = time.perf_counter()
        budget = self.limits['solver_budget_ratio'] * GUIDANCE_PERIOD_S
        command = np.asarray(nominal_command, dtype=float)
        sight = np.asarray(sight, dtype=float)
        velocity = np.asarray(velocity, dtype=float)
        if (command.shape != (4,) or not np.isfinite(command).all()
                or sight.shape != (3,) or velocity.shape != (3,) or not np.isfinite(velocity).all()
                or not math.isfinite(dt) or dt <= 0 or not np.isfinite(sight).all()
                or (not self.position_input and abs(np.linalg.norm(sight)-1) > 1e-6)):
            return Selection(None, 'invalid state/dt', False, False, (time.perf_counter()-start)*1000, {})
        if self.mode == 'off':
            return Selection(tuple(command), 'constraints bypassed', None, False,
                             (time.perf_counter()-start)*1000, {})
        valid, checks = self.verify(command, sight, velocity, dt)
        reason = 'nominal'
        if checks.get('speed', 0) < -1e-7:
            return Selection(None,
                             'constraint infeasible: current speed exceeds speed_max', False, False,
                             (time.perf_counter()-start)*1000, checks, nominal_feasible=False)
        candidate = command if valid else None
        if not valid:
            reason = 'no feasible candidate'
            def full_command(x):
                return np.r_[x, command[3]] if fixed_heading else x
            def residual(x):
                """SLSQP 不等式回调：x 为四维指令，返回有序余量数组，要求 >=0。"""
                if time.perf_counter()-start >= budget:
                    raise TimeoutError('solver deadline')
                try:
                    return np.array(list(self.constraints(full_command(x), sight, velocity, dt).values()))
                except ValueError:
                    # 单轴边界避免正常迭代靠近不支持的姿态；退化候选仍按失败处理。
                    raise
            def objective(x):
                """返回标量代价：名义偏差 + 0.1 倍上一指令偏差；没有居中项。"""
                # 加速度平方差与航向角平方差直接加权相加，没有做无量纲化；
                # 这里的权重是当前实现的数值选择，不代表能量等物理量。
                x = full_command(x)
                delta = x-command
                value = float(delta[:3]@delta[:3])+wrap(delta[3])**2
                if self.previous is not None:
                    change = x-self.previous
                    value += .1*(float(change[:3]@change[:3])+wrap(change[3])**2)
                return value
            try:
                # SLSQP 的逐轴搜索边界不替代 constraints 中的合模长上限。
                # G-.01 使耦合映射的 a_D 保持在 g 以下，避开非正 body_z_D。
                amax = self.limits['accel_max']
                down_max = min(amax, G-.01)
                seed = self.previous.copy() if self.previous is not None else command.copy()
                seed[:3] = np.clip(seed[:3], -amax, amax)
                seed[2] = min(seed[2], down_max)
                # yaw 在名义航向左右各 π 内搜索；代价/变化约束使用最短角差。
                # ftol 是优化收敛容差，不是 verify() 的约束余量容差。
                bounds = [(-amax, amax), (-amax, amax), (-amax, down_max)]
                if not fixed_heading:
                    bounds.append((command[3]-math.pi, command[3]+math.pi))
                result = minimize(objective, seed[:3] if fixed_heading else seed, method='SLSQP',
                                  bounds=bounds,
                                  constraints=[dict(type='ineq', fun=residual)],
                                  options=dict(maxiter=self.limits['solver_maxiter'], ftol=1e-9))
                # 求解器 success 不是可用性证明：重新计算约束，并检查是否按时返回。
                result_command = full_command(result.x)
                ok, independent = self.verify(result_command, sight, velocity, dt)
                if result.success and ok and time.perf_counter()-start < budget:
                    candidate, checks, reason = result_command, independent, 'filtered'
                elif time.perf_counter()-start >= budget:
                    reason = 'solver deadline'
            except Exception as exc:
                reason = 'solver failure: '+type(exc).__name__
            if candidate is None and self.previous is not None and time.perf_counter()-start < budget:
                # previous 的加速度/航向虽未变化，当前 LOS 和速度已可能变化，
                # 所以必须重算全部余量；本轮没有额外的飞行降级指令。
                previous = self.previous.copy()
                if fixed_heading:
                    previous[3] = command[3]
                ok, independent = self.verify(previous, sight, velocity, dt)
                if ok and time.perf_counter()-start < budget:
                    candidate, checks, reason = previous, independent, 'revalidated previous'
        if time.perf_counter()-start >= budget:
            candidate, reason = None, 'solver deadline'
        feasible = candidate is not None
        if candidate is not None:
            candidate = np.asarray(candidate).copy()
            candidate[3] = wrap(candidate[3])
        chosen = candidate
        corrected = feasible and (not np.allclose(candidate[:3], command[:3], atol=1e-7, rtol=0)
                                  or abs(wrap(candidate[3]-command[3])) > 1e-7)
        return Selection(None if chosen is None else tuple(chosen), reason, feasible, corrected,
                         (time.perf_counter()-start)*1000, checks,
                         None if candidate is None else tuple(candidate), valid)
