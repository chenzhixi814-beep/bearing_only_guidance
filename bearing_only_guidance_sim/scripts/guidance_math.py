"""Ideal bearing geometry; Hamilton quaternions in wxyz order, angles in rad."""
import math
from collections import deque


def unit(values):
    if not all(math.isfinite(v) for v in values):
        raise ValueError('non-finite geometry')
    norm = math.hypot(*values)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('zero geometry')
    return tuple(float(v) / norm for v in values)


def rotate(q, v):
    w, x, y, z = unit(q)
    # q (0,v) q*, using the cross-product form.
    a, b, c = v
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return (a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx)


def bearing(relative_ned, q):
    w, x, y, z = unit(q)
    bx, by, bz = rotate((w, -x, -y, -z), unit(relative_ned))
    cx, cy, cz = -bz, -bx, by
    return math.atan2(-cz, cx), math.atan2(cy, math.hypot(cx, cz))


def los_ned(alpha, beta, q):
    if not all(math.isfinite(v) for v in (alpha, beta)):
        raise ValueError('non-finite angles')
    cx, cy, cz = math.cos(alpha)*math.cos(beta), math.sin(alpha), -math.cos(alpha)*math.sin(beta)
    return unit(rotate(q, (-cy, cz, -cx)))


def yaw(q):
    w, x, y, z = unit(q)
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class AttitudeBuffer:
    def __init__(self):
        self.samples = deque()

    def add(self, stamp, q):
        q = unit(q)
        if self.samples and stamp < self.samples[-1][0]:
            raise ValueError('attitude time moved backward')
        if self.samples and stamp == self.samples[-1][0]:
            self.samples.pop()
        self.samples.append((stamp, q))
        while self.samples and stamp - self.samples[0][0] > 2_000_000_000:
            self.samples.popleft()

    def at(self, stamp):
        previous = None
        for time, q in self.samples:
            if time == stamp:
                return q
            if time > stamp:
                if previous is None or time - previous[0] > 100_000_000:
                    return None
                before, p = previous
                f = (stamp-before)/(time-before)
                dot = sum(a*b for a, b in zip(p, q))
                if dot < 0:
                    q, dot = tuple(-a for a in q), -dot
                dot = min(1., dot)
                if dot > .9995:
                    return unit(tuple(a+f*(b-a) for a, b in zip(p, q)))
                angle = math.acos(dot)
                return tuple((math.sin((1-f)*angle)*a+math.sin(f*angle)*b)/math.sin(angle)
                             for a, b in zip(p, q))
            previous = (time, q)
        return None
