"""Full-sphere specific-force conversion, FRD to NED (Hamilton wxyz)."""
from dataclasses import dataclass
import math
import numpy as np
from scipy.spatial.transform import Rotation
from thrust_calibration import G


@dataclass
class AttitudeCommand:
    matrix: object
    quaternion: tuple
    tilt: float
    thrust: float
    limited: bool
    degenerate: bool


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
