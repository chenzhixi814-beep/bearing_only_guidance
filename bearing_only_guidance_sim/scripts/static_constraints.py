"""Nominal NED guidance and static FOV-only acceleration selection.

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
    """Static FOV-only acceleration selector; heading is an immutable input.

    Execution history is transport telemetry only and never enters selection.
    Residuals are normalized pinhole inequalities, with tolerance 1e-7.
    No flight capability or attitude transition feasibility is asserted.
    """
    def __init__(self, camera, limits, mode='off', *, position_input=False):
        if mode not in ('off', 'static_filter'):
            raise ValueError('unknown constraint mode')
        self.camera, self.limits, self.mode = camera, dict(limits), mode
        self.position_input = position_input
        self.axes = np.asarray(camera_axes(camera.tilt))
        self.previous = None

    def reset(self):
        self.previous = None

    def record_execution(self, command):
        """Record published telemetry, never a seed, penalty or fallback."""
        self.previous = np.asarray(command, dtype=float).copy()

    def constraints(self, command, sight, velocity=None, dt=GUIDANCE_PERIOD_S):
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
        return dict(depth=depth-1e-6, left=hx*depth+right,
                    right=hx*depth-right, top=hy*depth-up, bottom=hy*depth+up)

    def verify(self, command, sight, velocity=None, dt=GUIDANCE_PERIOD_S):
        try:
            checks = self.constraints(command, sight)
            return all(math.isfinite(v) and v >= -1e-7 for v in checks.values()), checks
        except (ValueError, FloatingPointError, OverflowError):
            return False, {'invalid': -1.}

    def select(self, nominal_command, sight, velocity=None, dt=GUIDANCE_PERIOD_S,
               deadline=None):
        """Minimize 0.5*|a-a_nominal|² over three accelerations only.

        Mapping singularities are domain errors, not proof of an empty FOV
        feasible set. A timely independently feasible SLSQP candidate is usable
        even without convergence; only a local optimum is ever claimed.
        Budget checks are cooperative wall-clock checks, not a hard interrupt.
        velocity and dt remain compatibility inputs and have no effect on
        the FOV problem after input validation; heading is always fixed.
        """
        start = time.perf_counter()
        end = start + self.limits['solver_budget_ratio']*GUIDANCE_PERIOD_S
        if deadline is not None:
            end = min(end, deadline)
        checks, nominal_checks = {}, {}
        converged = None
        def finish(candidate, reason, nominal_ok=False):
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
        valid = all(math.isfinite(v) and v >= -1e-7 for v in checks.values())
        if time.perf_counter() >= end:
            return finish(None, 'solver deadline', valid)
        if valid:
            return finish(command, 'nominal', True)
        def full(x):
            return np.r_[x, command[3]]
        def budget():
            if time.perf_counter() >= end:
                raise TimeoutError('solver deadline')
        def residual(x):
            budget()
            return np.array(list(self.constraints(full(x), sight).values()))
        def objective(x):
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
