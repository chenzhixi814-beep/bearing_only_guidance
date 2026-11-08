"""Full-sphere specific-force conversion, FRD to NED (Hamilton wxyz)."""
from dataclasses import dataclass
import math
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from thrust_calibration import G


@dataclass
class AttitudeCommand:
    matrix: object
    quaternion: tuple
    tilt: float
    thrust: float
    limited: bool
    degenerate: bool
    pn_quaternion: tuple | None = None
    center_quaternion: tuple | None = None
    optical_error_rad: float | None = None
    centering_correction_rad: float | None = None


def normalized_quaternion(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError('invalid attitude quaternion')
    norm = math.hypot(*q)
    if norm == 0 or not math.isfinite(norm):
        raise ValueError('invalid attitude quaternion')
    return q / norm


def quaternion_matrix(value):
    w, x, y, z = normalized_quaternion(value)
    return Rotation.from_quat([x, y, z, w]).as_matrix()


def convert_acceleration(acceleration, heading, limits, previous=None, actual=None):
    """Actual is a lazy quaternion supplier, checked only when fallback needs it."""
    a = np.asarray(acceleration, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all() or not math.isfinite(heading):
        raise ValueError('non-finite acceleration or heading')
    hover, lower, upper = (float(limits[k]) for k in ('hover_thrust', 'thrust_min', 'thrust_max'))
    if not all(math.isfinite(v) for v in (hover, lower, upper)) or not 0 < lower < hover < upper <= 1:
        raise ValueError('invalid thrust calibration')
    prior = normalized_quaternion(previous) if previous is not None else None
    def current():
        if actual is None:
            raise ValueError('actual attitude required for initialization or fallback')
        return normalized_quaternion(actual() if callable(actual) else actual)
    force = a - [0., 0., G]
    norm = math.hypot(*force)
    if not math.isfinite(norm):
        raise ValueError('non-finite specific-force magnitude')
    unbounded = hover * norm / G
    thrust = float(np.clip(unbounded, lower, upper))
    degenerate = norm < .1
    if degenerate:
        q = prior if prior is not None else current()
        matrix = quaternion_matrix(q)
    else:
        down = -force / norm
        x = np.cross([-math.sin(heading), math.cos(heading), 0.], down)
        if np.linalg.norm(x) < 1e-6:
            candidates = []
            if prior is not None:
                candidates.append(quaternion_matrix(prior)[:, 0])
            # Do not request actual data unless the previous X projection fails.
            for candidate in candidates:
                x = candidate - np.dot(candidate, down)*down
                if np.linalg.norm(x) >= 1e-6:
                    break
            if np.linalg.norm(x) < 1e-6:
                candidate = quaternion_matrix(current())[:, 0]
                x = candidate - np.dot(candidate, down)*down
            if np.linalg.norm(x) < 1e-6:
                candidate = np.eye(3)[np.argmin(np.abs(down))]
                x = candidate - np.dot(candidate, down)*down
        x /= np.linalg.norm(x)
        matrix = np.column_stack((x, np.cross(down, x), down))
        xyzw = Rotation.from_matrix(matrix).as_quat()
        q = normalized_quaternion([xyzw[3], *xyzw[:3]])
    if prior is not None and np.dot(q, prior) < 0:
        q = -q
    return AttitudeCommand(matrix, tuple(map(float, q)), math.acos(float(np.clip(matrix[2, 2], -1, 1))),
                           thrust, thrust != unbounded, degenerate)


def apply_attitude_guidance(command, optical_axis_frd, los_ned, *,
                            mode, weight, limits, previous=None):
    """Soft pointing correction; does not guarantee dynamic FOV containment."""
    from guidance_math import unit
    if mode not in ('pn', 'center', 'blend'):
        raise ValueError('invalid attitude guidance mode')
    if type(weight) not in (int, float) or not math.isfinite(weight) or not 0 <= weight <= 1:
        raise ValueError('invalid blend weight')
    axis, los = np.asarray(optical_axis_frd), np.asarray(los_ned)
    if axis.shape != (3,) or los.shape != (3,):
        raise ValueError('expected three-dimensional directions')
    axis, los = np.asarray(unit(axis)), np.asarray(unit(los))
    pn = quaternion_matrix(command.quaternion)
    pointing = pn @ axis
    dot = float(np.clip(np.dot(pointing, los), -1., 1.))
    cross = np.cross(pointing, los)
    length = np.linalg.norm(cross)
    angle = math.atan2(float(length), dot)
    center = None
    matrix = pn
    if mode != 'pn':
        if length > 1e-12:
            rotation_axis = cross / length
        elif dot < 0:
            candidates = []
            if previous is not None:
                prior = quaternion_matrix(previous)
                candidates.extend((prior[:, 0], prior[:, 1]))
            candidates.append(np.eye(3)[np.argmin(np.abs(pointing))])
            for candidate in candidates:
                projected = candidate - np.dot(candidate, pointing) * pointing
                if np.linalg.norm(projected) > 1e-12:
                    rotation_axis = projected / np.linalg.norm(projected)
                    break
        else:
            rotation_axis = np.array([1., 0., 0.])
        center = Rotation.from_rotvec(rotation_axis * angle).as_matrix() @ pn
        effective = 1. if mode == 'center' else weight
        if effective == 1:
            matrix = center
        elif effective != 0:
            matrix = Slerp([0., 1.], Rotation.from_matrix(np.stack((pn, center))))([effective]).as_matrix()[0]
    xyzw = Rotation.from_matrix(matrix).as_quat()
    q = normalized_quaternion([xyzw[3], *xyzw[:3]])
    if previous is not None and np.dot(q, normalized_quaternion(previous)) < 0:
        q = -q
    if mode == 'pn' or (mode == 'blend' and weight == 0):
        q = normalized_quaternion(command.quaternion)
        if previous is not None and np.dot(q, normalized_quaternion(previous)) < 0:
            q = -q
    result = AttitudeCommand(matrix, tuple(map(float, q)),
        math.acos(float(np.clip(matrix[2, 2], -1., 1.))),
        limits['thrust_max'] if mode == 'center' else command.thrust,
        False if mode == 'center' else command.limited, command.degenerate)
    result.pn_quaternion = command.quaternion
    if center is not None:
        cq = Rotation.from_matrix(center).as_quat()
        result.center_quaternion = tuple([float(cq[3]), *map(float, cq[:3])])
    result.optical_error_rad = math.acos(float(np.clip(np.dot(matrix @ axis, los), -1., 1.)))
    result.centering_correction_rad = angle
    return result
