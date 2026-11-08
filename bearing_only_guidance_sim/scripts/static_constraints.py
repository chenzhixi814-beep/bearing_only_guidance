"""Nominal NED guidance and static FOV and acceleration-budget selection.

Commands are (a_N, a_E, a_D, heading), m/s² and rad. Heading is fixed
by the caller. Geometry is optical-origin unit LOS, or COM-relative NED
position when position_input=True. Camera lever arms are FRD meters.
No capability, speed, jerk, yaw-rate or attitude-transition constraints
enter the FOV problem. PX4 and PI may still apply their own limits.
See docs/design/static_fov_guidance.md for equations and validation scope.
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

# Absolute residual tolerance (m/s² for the acceleration margin).
COMMAND_TOLERANCE = 1e-7


def acceleration_within_budget(acceleration, maximum):
    a = np.asarray(acceleration, dtype=float)
    return bool(a.shape == (3,) and np.isfinite(a).all()
                and float(np.linalg.norm(a)) <= maximum + COMMAND_TOLERANCE)


# 标准重力加速度，m/s²；与 PX4 映射一致。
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
        speed_max：原机体速度配置，m/s；不参与 FOV 筛选。
        tilt_max_deg：期望机体下轴与 NED 下轴的最大夹角，deg。
        hover_thrust：悬停时的归一化总推力，无量纲。
        thrust_min/thrust_max：归一化总推力下限/上限，无量纲。
        acceleration_decoupled：bool；True 时生成姿态的 body-z 不包含
            a_D，False 时包含；对应 PX4 的水平/竖直加速度解耦选项。
        jerk_max：兼容配置，m/s³；本阶段指令路径不使用。
        yaw_rate_max：兼容配置，rad/s；本阶段指令路径不使用。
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
    config.setdefault('command_mode', 'acceleration')
    if config['command_mode'] not in ('acceleration', 'attitude'):
        raise ValueError('command_mode must be acceleration or attitude')
    allowed = {'command_mode', *positive, 'solver_maxiter', 'acceleration_decoupled', 'methods', 'default_method', 'thrust_calibration', 'enable_fov_constraints', 'align_yaw_to_target', 'acceleration_tracking'}
    if set(config) - allowed:
        raise ValueError(f'unknown guidance fields: {sorted(set(config)-allowed)}')
    from acceleration_tracking import validate_config
    validate_config(config.get('acceleration_tracking'))
    if config['command_mode'] == 'attitude' and (config['enable_fov_constraints'] or config['acceleration_tracking']['enabled']):
        raise ValueError('attitude command_mode requires FOV and acceleration PI disabled')
    methods = config.get('methods', {})
    if not isinstance(methods, dict):
        raise ValueError('methods must be a mapping')
    if 'velocity_los' in methods:
        raise ValueError('velocity_los 已移除，pursuit 使用加速度接口及对应 PX4 标定路径；请更新 methods 配置。')
    if set(methods) != {'pursuit', 'pn', 'parallel_truth'}:
        raise ValueError('methods must define pursuit, pn, parallel_truth; pursuit_los/pursuit_truth removed')
    if config.get('default_method') not in methods:
        raise ValueError('invalid default_method')
    for method, fields in methods.items():
        if not isinstance(fields, dict):
            raise ValueError(f'methods.{method} must be a mapping')
        if method == 'pn':
            from pn_math import validate_parameters
            if type(fields.get('truth')) is not bool:
                raise ValueError('methods.pn.truth must be boolean')
            validate_parameters({k:v for k,v in fields.items() if k != 'truth'}, config['accel_max'])
            continue
        if method == 'pursuit' and type(fields.get('truth')) is not bool:
            raise ValueError('methods.pursuit.truth must be boolean')
        required = {'pursuit': ('speed', 'velocity_gain'),
                    'parallel_truth': ('closing_speed', 'velocity_gain')}[method]
        if set(fields) != set(required) | ({'truth'} if method == 'pursuit' else set()):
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
    """生成 NED 名义加速度；PN 使用唯一侧向优先分配公式。

    maximum 为公共 accel_max；pn_config 为对应方法的字典。
    几何和两机速度须来自同一快照。PN 诊断调用方直接使用
    pn_math.acceleration() 的一次计算结果，不使用无限额度重算 PN。
    """
    from pn_math import acceleration
    if method == 'pn':
        return acceleration(geo, own_velocity, {k:v for k,v in pn_config.items() if k != 'truth'}, maximum)[0]
    desired = np.asarray(geo[0])*speed
    if method == 'parallel_truth':
        desired = desired+target_velocity
    elif method != 'pursuit':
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
            hover_thrust。FOV 筛选不检查倾角和推力上下限。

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
    # 原始推力只作诊断；PX4 饱和可能使实际姿态偏离 FOV 模型。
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
    reason: str  # nominal / filtered / feasible but unconverged / failure reason.
    feasible: object  # off 为 None（未检查）；filter 为是否有通过复核的候选。
    corrected: bool  # 候选是否偏离名义指令。
    elapsed_ms: float  # select() 墙钟耗时，ms；包含检查和求解。
    checks: dict  # 已保留的约束余量；有可行候选时为该候选，否则可能仍是名义余量。
    candidate: object = None  # filter 的可行候选 tuple；off 或失败为 None。
    nominal_feasible: object = None  # 优化前名义指令的检查结果。
    solver_converged: object = None
    nominal_checks: object = None


class StaticSelector:
    """Static FOV and acceleration-budget selector; heading is an immutable input.

    Execution history is transport telemetry only and never enters selection.
    Residuals are pinhole inequalities and an m/s² norm margin, tolerance 1e-7.
    No flight capability or attitude transition feasibility is asserted.
    """
    def __init__(self, camera, limits, mode='off', *, position_input=False):
        """初始化静态筛选器；返回 None。

        输入：
            camera：相机模型对象；tilt 为安装角（rad）；width/height 为
                图像宽高、mx/my 为边界收缩量、fx/fy 为焦距（均为 px）；
                lever_frd 为质心到光学原点的机体 FRD 杆臂（m）。
                保存该对象引用，安装角对应的相机轴仅在此处计算一次。
            limits：已校验的配置 dict；浅拷贝保存。使用 accel_max
                （m/s²）、acceleration_decoupled（bool）、hover_thrust
                （归一化标量）、solver_budget_ratio（周期预算比例）和
                solver_maxiter（最大迭代次数）。
            mode：'off' 旁路约束，或 'static_filter' 检查并修正加速度。
            position_input：bool，仅关键字参数；决定后续 sight 的语义。
                False：光学原点指向目标的 NED 单位视线，无量纲。
                True：质心指向目标的 NED 相对位置（m），计算时扣除杆臂。

        状态：初始化相机轴矩阵 axes，并将执行记录 previous 置为 None。
        异常：未知 mode 或非有限相机安装角抛 ValueError；不在此完整
            校验相机和配置，调用方负责提供有效模型及 load_limits() 结果。
        """
        if mode not in ('off', 'static_filter'):
            raise ValueError('unknown constraint mode')
        self.camera, self.limits, self.mode = camera, dict(limits), mode
        self.position_input = position_input
        self.axes = np.asarray(camera_axes(camera.tilt))
        self.previous = None

    def reset(self):
        """清空执行记录 previous；无显式输入，返回 None。

        不改变相机、配置或模式；执行记录本身不参与筛选计算。
        """
        self.previous = None

    def record_execution(self, command):
        """记录已发布指令；返回 None，不执行发布。

        输入 command：可转换为浮点数组的 (a_N, a_E, a_D, heading)，
            单位 (m/s², m/s², m/s², rad)，加速度为 NED，航向北零东正。
        状态：将独立的 numpy.ndarray 副本保存为 previous；本方法不
            校验形状、有限性或可行性，转换失败的异常直接向调用方传播。
            该记录仅供遥测，不作为优化初值、惩罚项或失败回退指令。
        """
        self.previous = np.asarray(command, dtype=float).copy()

    def constraints(self, command, sight, velocity=None, dt=GUIDANCE_PERIOD_S):
        """计算一个指令的静态约束余量，返回 dict[str, float]。

        输入：
            command：形状 (4,) 的有限浮点序列 (a_N,a_E,a_D,heading)，
                单位 (m/s²,m/s²,m/s²,rad)；NED 加速度不额外叠加重力，
                航向北为 0、东为 +π/2。
            sight：形状 (3,) 的有限 NED 向量；position_input=False 时
                为光学原点视线，模长须在 1±1e-6；True 时为质心相对
                位置（m），转换到候选机体系后扣除相机杆臂。
            velocity：兼容参数，约定为 NED 速度（m/s）；不读取或校验。
            dt：兼容参数，约定为时间步长（s）；不读取或校验。

        输出各项非负表示满足相应不等式：
            accel_budget：accel_max - |a|，单位 m/s²。
            depth：归一化视线的相机前向分量减 1e-6，无量纲。
            left/right/top/bottom：收缩后针孔视场四边的余量，无量纲，
                不是像素距离或角度；基于候选加速度映射出的期望姿态。
        不修改对象状态，也不预测下一时刻的位置或姿态过渡。
        异常：指令/几何无效、目标与光学原点重合或姿态映射退化时抛
            ValueError；类型转换、配置字段等其他错误可能直接传播。
        """
        c = np.asarray(command, dtype=float)
        sight = np.asarray(sight, dtype=float)
        if (c.shape != (4,) or sight.shape != (3,)
                or not np.isfinite(c).all() or not np.isfinite(sight).all()
                or (not self.position_input and abs(np.linalg.norm(sight)-1) > 1e-6)):
            raise ValueError('invalid command/geometry')
        r, _, _ = acceleration_attitude(c[:3], c[3], self.limits)
        body = r.T @ sight
        if self.position_input:
            body = body - np.asarray(self.camera.lever_frd)
        norm = np.linalg.norm(body)
        if not math.isfinite(norm) or norm < 1e-12:
            raise ValueError('target at optical origin')
        depth, up, right = self.axes @ (body / norm)
        hx = (self.camera.width/2-self.camera.mx)/self.camera.fx
        hy = (self.camera.height/2-self.camera.my)/self.camera.fy
        return dict(accel_budget=self.limits['accel_max']-float(np.linalg.norm(c[:3])), depth=depth-1e-6, left=hx*depth+right,
                    right=hx*depth-right, top=hy*depth-up, bottom=hy*depth+up)

    def verify(self, command, sight, velocity=None, dt=GUIDANCE_PERIOD_S,
               *, check_accel_budget=True):
        """复核指令，返回 (ok, checks)，不修改对象状态。

        输入 command/sight：类型、形状、单位和参考点同 constraints()。
            velocity/dt：保留的兼容参数，不读取、校验或转交。
            check_accel_budget：bool，仅关键字参数；False 时从余量中
                删除 accel_budget，仅复核静态视场及映射有效性。
        输出：
            ok：bool；保留的所有余量均有限且 >= -COMMAND_TOLERANCE
                时为 True，不代表满足推力、倾角或动态飞行能力限制。
            checks：constraints() 的余量字典；捕获 ValueError、
                FloatingPointError 或 OverflowError 时为 {'invalid': -1.}，
                此时 ok=False。其他异常（如 TypeError/KeyError）仍传播。
        """
        try:
            checks = self.constraints(command, sight)
            if not check_accel_budget:
                checks.pop('accel_budget')
            return all(math.isfinite(v) and v >= -COMMAND_TOLERANCE for v in checks.values()), checks
        except (ValueError, FloatingPointError, OverflowError):
            return False, {'invalid': -1.}

    def select(self, nominal_command, sight, velocity=None, dt=GUIDANCE_PERIOD_S,
               deadline=None):
        """选择名义指令或最接近它的静态可行指令，返回 Selection。

        输入：
            nominal_command：形状 (4,) 的有限序列 (a_N,a_E,a_D,heading)，
                单位 (m/s²,m/s²,m/s²,rad)，坐标及航向约定同 constraints()。
                优化仅改变前三项，始终固定输入航向。
            sight：形状 (3,) 的 NED 视线/相对位置，语义同 constraints()。
            velocity：None 或形状 (3,) 的有限 NED 速度（m/s）；只校验，
                不参与静态筛选、预测、优化初值或目标函数。
            dt：有限正时间步长（s），只校验；不改变求解预算。
            deadline：None 或 time.perf_counter() 同一时基的绝对墙钟
                截止时刻（s），不是持续时间或仿真时间。实际截止取它与
                start + solver_budget_ratio * GUIDANCE_PERIOD_S 的较早值。

        输出 Selection 字段：
            command：选用的四元素 tuple；输入/映射无效、超时或没有
                找到可行候选时为 None。off 模式仍先验证输入及映射，
                验证通过后直接返回名义指令，不要求约束余量通过。
            candidate：static_filter 成功时与 command 相同；失败时为
                None。当前 off 实现也填入名义指令，不能据此判断可行性。
            reason：旁路、名义可行、修正成功、未收敛但可行或失败原因。
            feasible：static_filter 下是否找到通过复核的指令；off 为 None。
            corrected：是否存在候选且加速度相对名义值的差异超过 1e-7。
            elapsed_ms：本次检查和求解的墙钟耗时，ms。
            checks：当前保留的余量；可能属于名义指令或最后复核候选，
                失败时不能将其理解为已发布指令的余量。
            nominal_feasible：名义指令检查是否通过；off 为 None，输入
                无效为 False。进入优化后的返回路径当前使用默认 False。
            nominal_checks：名义指令余量；输入/映射无效时为空字典。
            solver_converged：SLSQP 返回的 success（bool）；未获得
                求解结果时为 None。可行候选不要求求解器报告收敛。

        求解最小化 0.5*|a-a_nominal|²，仅声称局部结果；超时检查是协作式
        墙钟检查，不是硬中断。失败不证明可行域为空，也不回退到 previous。
        不修改执行记录、不发布指令；常见输入及数值错误转为失败结果，
        不保证捕获所有类型/配置错误。仅检查静态 FOV 和加速度模长预算。
        """
        start = time.perf_counter()
        end = start + self.limits['solver_budget_ratio']*GUIDANCE_PERIOD_S
        if deadline is not None:
            end = min(end, deadline)
        checks, nominal_checks = {}, {}
        converged = None
        def finish(candidate, reason, nominal_ok=False):
            """输入四元素候选或 None、原因字符串、名义可行标志；返回
            Selection，并读取当前余量、收敛标志和起始时间生成诊断字段。
            """
            result = Selection(None if candidate is None else tuple(candidate), reason,
                candidate is not None, candidate is not None and
                not np.allclose(candidate[:3], command[:3], atol=1e-7, rtol=0),
                (time.perf_counter()-start)*1000, checks,
                None if candidate is None else tuple(candidate), nominal_ok)
            result.solver_converged = converged
            result.nominal_checks = nominal_checks
            return result
        try:
            command = np.asarray(nominal_command, dtype=float)
            if (velocity is not None and (np.asarray(velocity).shape != (3,)
                    or not np.isfinite(velocity).all())) or not math.isfinite(dt) or dt <= 0:
                raise ValueError('invalid state/dt')
            # Validate the mapping before classifying FOV failure.
            nominal_checks = self.constraints(command, sight)
            checks = nominal_checks
        except (ValueError, TypeError, FloatingPointError, OverflowError):
            command = np.zeros(4)
            return finish(None, 'invalid input or mapping domain')
        if self.mode == 'off':
            result = finish(command, 'constraints bypassed')
            result.feasible = result.nominal_feasible = None
            return result
        valid = all(math.isfinite(v) and v >= -COMMAND_TOLERANCE for v in checks.values())
        if time.perf_counter() >= end:
            return finish(None, 'solver deadline', valid)
        if valid:
            return finish(command, 'nominal', True)
        def full(x):
            """输入形状 (3,) 的 NED 加速度（m/s²），返回形状 (4,) 数组，
            末项追加本次名义指令的固定航向（rad）。
            """
            return np.r_[x, command[3]]
        def budget():
            """无输入；截止前返回 None，达到墙钟截止时刻抛 TimeoutError。"""
            if time.perf_counter() >= end:
                raise TimeoutError('solver deadline')
        def residual(x):
            """输入三轴加速度（m/s²），返回形状 (6,) 的约束余量数组，
            顺序为 accel_budget/depth/left/right/top/bottom；先检查预算。
            """
            budget()
            return np.array(list(self.constraints(full(x), sight).values()))
        def objective(x):
            """输入三轴加速度（m/s²），返回相对名义加速度的半平方距离
            float，单位 m²/s⁴；先检查墙钟预算，超时异常向求解流程传播。
            """
            budget()
            delta = x-command[:3]
            return .5*float(delta@delta)
        try:
            result = minimize(objective, command[:3].copy(), method='SLSQP',
                constraints=[dict(type='ineq', fun=residual)],
                options=dict(maxiter=self.limits['solver_maxiter'], ftol=1e-9))
            converged = bool(result.success)
            candidate = full(result.x)
            ok, checks = self.verify(candidate, sight)
            if time.perf_counter() >= end:
                return finish(None, 'solver deadline')
            if 'invalid' in checks:
                return finish(None, 'invalid mapping domain')
            if ok:
                return finish(candidate, 'filtered' if converged else 'feasible but unconverged')
            return finish(None, 'no feasible candidate found')
        except TimeoutError:
            return finish(None, 'solver deadline')
        except (ValueError, FloatingPointError, OverflowError):
            return finish(None, 'invalid input or mapping domain')
        except Exception as exc:
            return finish(None, 'no feasible candidate found: '+type(exc).__name__)
