"""ROS-independent sample-time LOS estimator. All times are simulation nanoseconds."""
from collections import deque
from dataclasses import dataclass, replace
import math
from guidance_math import AttitudeBuffer, los_ned

AGE = 100_000_000
OK, TARGET_LOST, WAITING_ATTITUDE, WAITING_RATE, INPUT_TIMEOUT, RESET, INVALID_INPUT = range(7)
NAN3 = (math.nan,)*3


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def direction(a, e, da, de):
    c, s, ca, sa = math.cos(e), math.sin(e), math.cos(a), math.sin(a)
    return ((c*ca, c*sa, -s),
            (-c*sa*da-s*ca*de, c*ca*da-s*sa*de, -c*de))


@dataclass
class Estimate:
    stamp: int = 0
    publish_stamp: int = 0
    run_id: str = ''
    epoch: int = 0
    los_ned: tuple = NAN3
    los_rate_ned: tuple = NAN3
    azimuth: float = math.nan
    elevation: float = math.nan
    azimuth_rate: float = math.nan
    elevation_rate: float = math.nan
    velocity_at_observation: tuple = NAN3
    velocity_stamp: int = 0
    los_valid: bool = False
    rate_valid: bool = False
    velocity_valid: bool = False
    status: int = WAITING_ATTITUDE
    reason: str = 'waiting for inputs'


class LosEstimator:
    def __init__(self, tilt=0., alpha=.85, beta=.182144335206):
        if not all(type(v) in (int, float) and math.isfinite(v) and 0 < v <= 1 for v in (alpha, beta)):
            raise ValueError('alpha and beta must be finite in (0, 1]')
        self.tilt, self.alpha, self.beta = tilt, alpha, beta
        self.attitudes = AttitudeBuffer()
        self.velocities = deque(maxlen=200)
        self.pending = deque(maxlen=200)
        self.segment = self.observation_time = self.now = None
        self.attitude_reset = self.position_reset = None
        self.result = None
        self.filter = None
        self.event = None
        self.last_due = self.first_due = None
        self.seen = deque(maxlen=200)

    def reset(self, reason):
        self.attitudes.samples.clear()
        self.velocities.clear()
        self.pending.clear()
        self.filter = self.result = None
        self.observation_time = self.last_due = self.first_due = None
        self.seen.clear()
        self.event = (RESET, reason)

    def attitude(self, stamp, q, reset_counter=0):
        if self.attitude_reset is not None and reset_counter != self.attitude_reset:
            self.reset('attitude estimator reset')
        self.attitude_reset = reset_counter
        try:
            self.attitudes.add(stamp, q)
        except ValueError as exc:
            self.reset(str(exc))

    def velocity(self, stamp, values, valid=True, reset_counter=()):
        if self.position_reset is not None and reset_counter != self.position_reset:
            self.reset('local estimator reset')
        self.position_reset = reset_counter
        if self.velocities and stamp < self.velocities[-1][0]:
            self.reset('velocity time moved backward')
        self.velocities.append((stamp, tuple(values), valid and all(math.isfinite(x) for x in values)))

    def observe(self, stamp, alpha, beta, valid, run_id='', epoch=0, status=None, reason=''):
        segment = (run_id, epoch)
        if segment == self.segment and stamp in self.seen:
            return
        if ((self.segment is not None and segment != self.segment)
                or (self.observation_time is not None and stamp < self.observation_time)):
            self.pending.clear()
            self.seen.clear()
            self.filter = self.result = self.observation_time = self.last_due = self.first_due = None
            if not self.event or self.event[0] != RESET:
                self.event = (WAITING_ATTITUDE, 'observation continuity changed')
        self.segment = segment
        if stamp == self.observation_time:
            return
        self.observation_time = stamp
        self.seen.append(stamp)
        self.pending.append((stamp, alpha, beta, valid, run_id, epoch, status, reason))

    def update(self, obs, q):
        stamp, alpha, beta, _, run, epoch = obs[:6]
        u = los_ned(alpha, beta, q, self.tilt)
        a, e = math.atan2(u[1], u[0]), math.atan2(-u[2], math.hypot(*u[:2]))
        r = Estimate(stamp=stamp, run_id=run, epoch=epoch, los_ned=u,
                     azimuth=a, elevation=e, los_valid=True,
                     status=WAITING_RATE, reason='initializing angular rate')
        v = next((v for v in reversed(self.velocities) if 0 <= stamp-v[0] <= AGE), None)
        if v and v[2]:
            r.velocity_stamp, r.velocity_at_observation, r.velocity_valid = v[0], v[1], True
        if math.hypot(*u[:2]) <= 1e-3:
            self.filter = None
            r.reason = 'near vertical LOS; angular rate unavailable'
            return r
        if self.filter is None or not 0 < stamp-self.filter[0] <= AGE:
            self.filter = (stamp, a, e, None, None)
            return r
        t, pa, pe, da, de = self.filter
        dt = (stamp-t)/1e9
        if da is None:
            da, de = wrap(a-pa)/dt, (e-pe)/dt
        else:
            pa, pe = wrap(pa+da*dt), pe+de*dt
            ra, re = wrap(a-pa), e-pe
            a, e = wrap(pa+self.alpha*ra), pe+self.alpha*re
            da, de = da+self.beta*ra/dt, de+self.beta*re/dt
        self.filter = (stamp, a, e, da, de)
        r.los_ned, r.los_rate_ned = direction(a, e, da, de)
        r.azimuth, r.elevation, r.azimuth_rate, r.elevation_rate = a, e, da, de
        r.rate_valid, r.status, r.reason = True, OK, 'ok'
        return r

    def tick(self, now):
        if self.now is not None and now < self.now:
            self.reset('simulation time moved backward')
        self.now = now
        if self.event:
            status, reason = self.event
            self.event = None
            return self.state(now, status, reason)
        waiting = expired = False
        while self.pending and self.pending[0][0] <= now:
            obs = self.pending[0]
            stamp, a, b, valid, run, epoch, status, reason = obs
            self.last_due = stamp
            if self.first_due is None:
                self.first_due = stamp
            if now-stamp > AGE:
                expired = True
                self.pending.popleft()
                continue
            if not valid or not all(math.isfinite(x) for x in (a, b)):
                self.pending.popleft()
                self.filter = None
                self.result = Estimate(stamp=stamp, run_id=run, epoch=epoch,
                    status=TARGET_LOST if not valid and (status == 3 or reason in ('OUTSIDE_IMAGE', 'BEHIND_CAMERA') or status is None) else INVALID_INPUT,
                    reason=reason or ('target lost' if not valid else 'non-finite observation'))
                continue
            q = (self.attitudes.at(stamp) if any(stamp <= t <= now for t, _ in self.attitudes.samples) else None)
            if q is None:
                waiting = True
                break
            self.pending.popleft()
            self.result = self.update(obs, q)
        # Transport liveness is independent of the last observation timestamp.
        at = next((t for t, _ in reversed(self.attitudes.samples) if t <= now), None)
        vt = next((v[0] for v in reversed(self.velocities) if v[0] <= now), None)
        missing_timed_out = self.first_due is not None and now-self.first_due > AGE and (at is None or vt is None)
        if missing_timed_out or any(t is not None and now-t > AGE for t in (self.last_due, at, vt)):
            self.filter = self.result = None
            return self.state(now, INPUT_TIMEOUT, 'input older than 100 ms')
        if self.result and now-self.result.stamp <= AGE:
            return replace(self.result, publish_stamp=now)
        if expired:
            self.filter = None
            return self.state(now, INPUT_TIMEOUT, 'observation could not be matched within 100 ms')
        startup = self.last_due is None
        return self.state(now, WAITING_ATTITUDE if waiting or at is None or startup else INPUT_TIMEOUT,
                          'waiting for inputs or attitude bracket' if waiting or at is None or startup else 'no fresh matched observation')

    def state(self, now, status, reason):
        run, epoch = self.segment or ('', 0)
        return Estimate(stamp=self.last_due or 0, publish_stamp=now, run_id=run, epoch=epoch, status=status, reason=reason)


def load_config(path):
    from pathlib import Path
    import yaml
    config = yaml.safe_load(Path(path).read_text())
    if not isinstance(config, dict) or set(config) != {'alpha', 'beta'}:
        raise ValueError('LOS estimator config must contain only alpha and beta')
    LosEstimator(**config)
    return config
