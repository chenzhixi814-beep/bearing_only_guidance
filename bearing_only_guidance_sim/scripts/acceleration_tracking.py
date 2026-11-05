"""Sample-time IMU feedback and transactional PI; all times are simulation ns."""
from collections import deque
import math
import numpy as np
from guidance_math import AttitudeBuffer, rotate
from static_constraints import G, COMMAND_TOLERANCE, acceleration_attitude, acceleration_within_budget

MAX_AGE = 100_000_000


def validate_config(config):
    if isinstance(config, dict) and 'command_accel_max' in config:
        raise ValueError('command_accel_max was removed; use public accel_max')
    fields = {'enabled', 'kp', 'ki', 'feedback_cutoff_hz', 'correction_max',
              'integral_max'}
    if not isinstance(config, dict) or set(config) != fields or type(config['enabled']) is not bool:
        raise ValueError('invalid acceleration_tracking fields')
    for key in fields-{'enabled'}:
        value = config[key]
        invalid = type(value) not in (int, float) or not math.isfinite(value)
        # ki=0 is a true P controller: no integration and no back calculation.
        invalid = invalid or (value < 0 if key == 'ki' else value <= 0)
        if invalid:
            raise ValueError('acceleration_tracking.'+key+' must be finite and '+
                             ('non-negative' if key == 'ki' else 'positive'))


def bounded(value, maximum):
    a = np.asarray(value, dtype=float)
    return a * min(1., maximum/max(float(np.linalg.norm(a)), 1e-12))


def limit_command(command, heading, limits, maximum):
    """Recover a feasible acceleration along the hover-to-request ray.

    Reuse the PX4 forward mapping and bisect its tilt/thrust envelope. This
    conservative radial projection does not optimize distance to the boundary.
    Hover is feasible by the validated vehicle calibration. No drag feedforward.
    """
    a = bounded(command, maximum)
    def feasible(x):
        try:
            _, tilt, thrust = acceleration_attitude(x, heading, limits)
            return (tilt <= math.radians(limits['tilt_max_deg']) and
                    limits['thrust_min'] <= thrust <= limits['thrust_max'] and
                    acceleration_within_budget(x, maximum))
        except ValueError:
            return False
    if not feasible(a):
        low, high = 0., 1.
        for _ in range(48):
            mid = (low+high)/2
            if feasible(a*mid):
                low = mid
            else:
                high = mid
        a = a*low
    if not feasible(a):
        raise ValueError('acceleration command envelope recovery failed')
    # Verify the actual ROS float32 representation, not only the double preview.
    result = a.astype(np.float32).astype(float)
    if not feasible(result):
        result = (a*(1.-2e-7)).astype(np.float32).astype(float)
    if not feasible(result):
        raise ValueError('float32 acceleration envelope recovery failed')
    return result


def envelope_reasons(command, heading, limits, maximum):
    """Return physical-envelope violation names; [] means inside the envelope.

    Mirrors limit_command()'s mapping/tilt/thrust checks and the public
    accel_max budget. The budget is checked against the original command;
    mapping checks use the bounded command. This is a diagnostic helper for
    the final execution gate; it does not project or publish anything.
    """
    try:
        a = np.asarray(command, dtype=float)
    except (TypeError, ValueError):
        return ['invalid']
    if (a.shape != (3,) or not np.isfinite(a).all()
            or not math.isfinite(heading)):
        return ['invalid']
    reasons = []
    if float(np.linalg.norm(a)) > maximum + COMMAND_TOLERANCE:
        reasons.append('command_norm')
    try:
        _, tilt, thrust = acceleration_attitude(bounded(a, maximum), heading, limits)
    except (ValueError, FloatingPointError, OverflowError):
        reasons.append('mapping_invalid')
        return reasons
    if tilt > math.radians(limits['tilt_max_deg']):
        reasons.append('tilt')
    if thrust < limits['thrust_min']:
        reasons.append('thrust_min')
    if thrust > limits['thrust_max']:
        reasons.append('thrust_max')
    return reasons


def envelope_feasible(command, heading, limits, maximum):
    """True when command is inside the modeled unsaturated PX4 envelope."""
    return not envelope_reasons(command, heading, limits, maximum)


class AccelerationTracking:
    def __init__(self, config):
        validate_config(config)
        self.config = dict(config)
        self.attitude_reset = self.calibration = None
        self.reset()

    def reset(self, reason='initialization or observation reset'):
        self.attitudes = AttitudeBuffer()
        self.samples = deque(maxlen=500)
        self.references = deque(maxlen=200)
        self.integral = np.zeros(3)
        self.feedback = self.feedback_stamp = self.consumed = None
        self.last_sensor = None
        self.pending = None
        self.error = None
        self.diagnostic = dict(reset_reason=reason, committed=False, commit_reason='reset')

    def clear_control(self, reason='control reset'):
        self.integral = np.zeros(3)
        self.references.clear()
        self.consumed = self.pending = None
        self.diagnostic = dict(reset_reason=reason, integral=self.integral.tolist(),
                               committed=False, commit_reason='control cleared')

    def attitude(self, msg):
        if self.attitude_reset is not None and msg.quat_reset_counter != self.attitude_reset:
            raise ValueError('attitude estimator reset')
        self.attitude_reset = msg.quat_reset_counter
        self.attitudes.add(msg.timestamp_sample*1000, msg.q)

    def sensor(self, msg):
        relative = msg.accelerometer_timestamp_relative
        if (relative == 2147483647 or msg.accelerometer_clipping or
                not all(math.isfinite(v) for v in msg.accelerometer_m_s2)):
            raise ValueError('invalid or clipped accelerometer')
        if self.calibration is not None and msg.accel_calibration_count != self.calibration:
            raise ValueError('accelerometer calibration reset')
        self.calibration = msg.accel_calibration_count
        stamp = (msg.timestamp+relative)*1000
        if stamp < 0 or (self.last_sensor is not None and stamp < self.last_sensor):
            raise ValueError('accelerometer time moved backward')
        if stamp == self.last_sensor:
            return
        self.last_sensor = stamp
        self.samples.append((stamp, tuple(msg.accelerometer_m_s2)))

    def update(self, now):
        """Process new bracketed samples once; never use a future attitude."""
        if self.error:
            return self.error
        while self.samples and self.samples[0][0] <= now:
            stamp, specific = self.samples[0]
            if now-stamp > MAX_AGE:
                self.samples.popleft()
                continue
            if not any(stamp <= t <= now for t, _ in self.attitudes.samples):
                break
            q = self.attitudes.at(stamp)
            if q is None:
                break
            self.samples.popleft()
            acceleration = np.asarray(rotate(q, specific))+np.array([0., 0., G])
            if self.feedback_stamp is None:
                self.feedback = acceleration
            else:
                dt = (stamp-self.feedback_stamp)/1e9
                alpha = -math.expm1(-2*math.pi*self.config['feedback_cutoff_hz']*dt)
                self.feedback += alpha*(acceleration-self.feedback)
            self.feedback_stamp = stamp
        if self.feedback_stamp is None or not 0 <= now-self.feedback_stamp <= MAX_AGE:
            return 'missing or stale acceleration feedback'
        return None

    def reference(self, now, value):
        if self.references and self.references[-1][0] == now:
            return
        self.references.append((now, np.asarray(value, dtype=float)))

    def propose(self, now, reference, heading, limits, integrate):
        """Preview without mutation; commit only after successful publication."""
        self.pending = None
        sampled_reference = next((r for t, r in reversed(self.references)
                                  if 0 <= self.feedback_stamp-t <= MAX_AGE), None)
        error = np.zeros(3) if sampled_reference is None else sampled_reference-self.feedback
        new = self.consumed != self.feedback_stamp
        dt = (0. if self.consumed is None else (self.feedback_stamp-self.consumed)/1e9)
        # A new takeover starts with zero I. No stale interval is integrated.
        dt = min(.1, max(0., dt)) if integrate and new and sampled_reference is not None else 0.
        ki = self.config['ki']
        integral_raw = self.integral+ki*error*dt if ki > 0 else np.zeros(3)
        trial = bounded(integral_raw, self.config['integral_max'])
        pi = self.config['kp']*error+trial
        correction = bounded(pi, self.config['correction_max'])
        raw = np.asarray(reference)+pi
        command = limit_command(np.asarray(reference)+correction, heading, limits, limits['accel_max'])
        requested = np.asarray(reference)+correction
        norm_limited = bounded(requested, limits['accel_max'])
        reasons = []
        if np.linalg.norm(integral_raw) > self.config['integral_max']+1e-5:
            reasons.append('integral_norm')
        if np.linalg.norm(pi) > self.config['correction_max']+1e-5:
            reasons.append('correction_norm')
        if np.linalg.norm(requested) > limits['accel_max']+1e-5:
            reasons.append('command_norm')
        try:
            _, tilt, thrust = acceleration_attitude(norm_limited, heading, limits)
            if tilt > math.radians(limits['tilt_max_deg']): reasons.append('tilt')
            if thrust < limits['thrust_min']: reasons.append('thrust_min')
            if thrust > limits['thrust_max']: reasons.append('thrust_max')
        except ValueError:
            reasons.append('mapping_invalid')
        antiwindup = command-raw
        if ki > 0:
            trial = bounded(trial+antiwindup*dt, self.config['integral_max'])  # back calculation: 1/s
        if integrate and new:
            self.pending = (self.feedback_stamp, trial, command.copy(), dt)
        self.diagnostic = dict(feedback_stamp_ns=self.feedback_stamp,
            feedback_age_s=(now-self.feedback_stamp)/1e9, feedback_ned=self.feedback.tolist(),
            reference_at_sample=None if sampled_reference is None else sampled_reference.tolist(),
            current_reference=list(reference), limit_reasons=reasons,
            error=error.tolist(), pi=pi.tolist(), correction=correction.tolist(),
            integral=self.integral.tolist(), proposed_integral=trial.tolist(),
            limited=bool(np.linalg.norm(command-raw)>1e-5), antiwindup=antiwindup.tolist(),
            new_feedback=new, integration_dt_s=dt, committed=False,
            commit_reason='awaiting publication' if self.pending is not None else 'duplicate feedback or disabled',
            integration_reason=('no matched reference' if sampled_reference is None else
                'first sample' if self.consumed is None else 'new sample' if new else 'duplicate sample'))
        return tuple(map(float, command))

    def commit(self, actual=None):
        if self.pending is not None:
            self.consumed, trial, command, dt = self.pending
            if self.config['ki'] > 0 and actual is not None:
                trial = bounded(trial+(np.asarray(actual)-command)*dt, self.config['integral_max'])
            self.integral = trial
            if self.diagnostic is not None:
                self.diagnostic['integral'] = self.integral.tolist()
                self.diagnostic['committed'] = True
                self.diagnostic['commit_reason'] = 'trajectory published'
                self.diagnostic['actual_command'] = list(map(float, command if actual is None else actual))
        self.pending = None


def verify_sensor_origin(base_path):
    """Reject unsupported lever arms/frames against the truth base_link COM."""
    import xml.etree.ElementTree as ET
    tree = ET.parse(base_path)
    link = tree.getroot().find("model/link[@name='base_link']")
    if link is None:
        raise ValueError('tracking requires base_link')
    def pose(element):
        if element is not None and element.get('relative_to', '') not in ('', 'base_link'):
            raise ValueError('tracking requires link-relative sensor/inertial poses')
        values = np.asarray(list(map(float, element.text.split())) if element is not None else [0.]*6)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError('invalid tracking sensor/inertial pose')
        return values
    com = pose(link.find('inertial/pose'))[:3]
    sensors = link.findall("sensor[@type='imu']")
    if len(sensors) != 1:
        raise ValueError('tracking requires one base_link IMU')
    imu = pose(sensors[0].find('pose'))
    if not np.allclose(imu[:3], com, atol=1e-8, rtol=0) or not np.allclose(imu[3:], 0., atol=1e-8, rtol=0):
        raise ValueError('tracking requires IMU at base_link COM without installation rotation; lever-arm compensation unavailable')
    return dict(reference='base_link inertial COM', position_flu_m=com.tolist(),
                imu_name=sensors[0].get('name'), lever_arm_compensation=False)
