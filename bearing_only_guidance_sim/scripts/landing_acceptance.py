"""Landing gates from simulator truth and PX4 ground contact, in simulation time."""
import json
import math


CONTACT_HOLD_NS = 500_000_000
OBSERVATION_NS = 10_000_000_000
MAX_TRUTH_GAP_NS = 100_000_000
# PX4 land detection publishes about 1 Hz.  A single dropped sample is ~2 s;
# leave 0.5 s for jitter.  This is an engineering default pending flight data.
MAX_LAND_GAP_NS = 2_500_000_000
# Truth sample time and ROS receipt time should differ only by transport latency.
MAX_SAMPLE_TO_RECEIPT_NS = 500_000_000


def _failure(reason, detail=None, **extra):
    result = dict(acceptance_passed=False, reason=reason)
    if detail is not None:
        result['detail'] = detail
    result.update(extra)
    return result


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _stamp_ns(message):
    header = message.get('header')
    stamp = header.get('stamp') if isinstance(header, dict) else None
    if not isinstance(stamp, dict):
        return None
    sec, nanosec = stamp.get('sec'), stamp.get('nanosec')
    if not isinstance(sec, int) or isinstance(sec, bool) or sec < 0:
        return None
    if not isinstance(nanosec, int) or isinstance(nanosec, bool) or not 0 <= nanosec < 1_000_000_000:
        return None
    return sec * 1_000_000_000 + nanosec


def _truth_state(message):
    """Return (position, velocity, normalized quaternion) or an error detail."""
    if message.get('custom_drone_valid') is not True:
        return None, 'invalid_truth'
    state = message.get('custom_drone')
    if not isinstance(state, dict):
        return None, 'invalid_truth'
    try:
        pose = state['pose']
        twist = state['twist']
        position = [pose['position'][axis] for axis in ('x', 'y', 'z')]
        velocity = [twist['linear'][axis] for axis in ('x', 'y', 'z')]
        quaternion = [pose['orientation'][axis] for axis in ('x', 'y', 'z', 'w')]
    except (KeyError, TypeError):
        return None, 'invalid_truth'
    if not all(_number(value) for value in position + velocity + quaternion):
        return None, 'invalid_truth'
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1e-6 or abs(norm - 1.0) > 1e-3:
        return None, 'invalid_attitude'
    quaternion = [value / norm for value in quaternion]
    return (position, velocity, quaternion), None


def _contact_time(records, land_ns, max_land_gap_ns, contact_hold_ns):
    previous = None
    start = None
    last_true = None
    for row in records:
        if row.get('kind') != 'land':
            continue
        receipt = row.get('receipt_sim_ns')
        if not _number(receipt):
            return None, 'invalid land receipt'
        if receipt < land_ns:
            continue
        message = row.get('message')
        if not isinstance(message, dict) or not isinstance(message.get('ground_contact'), bool):
            return None, 'invalid land record'
        if previous is not None and receipt < previous:
            return None, 'non-monotonic land receipts'
        previous = receipt
        if message['ground_contact']:
            if start is None or receipt - last_true > max_land_gap_ns:
                start = receipt
            last_true = receipt
            if receipt - start >= contact_hold_ns:
                return start, None
        else:
            start = None
            last_true = None
    return None, None


def evaluate_landing(path, disarm_ns, land_ns, *, max_gap_ns=MAX_TRUTH_GAP_NS):
    if disarm_ns is None or land_ns is None:
        return _failure('missing sustained contact or disarm', 'missing_disarm_or_land')
    if not _number(disarm_ns) or not _number(land_ns):
        return _failure('missing sustained contact or disarm', 'invalid_disarm_or_land')

    records = []
    for line_no, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
            if not isinstance(row, dict):
                raise ValueError('record is not an object')
            records.append(row)
        except (json.JSONDecodeError, ValueError):
            return _failure('invalid states.jsonl', f'invalid_json_line_{line_no}')

    contact_ns, error = _contact_time(records, land_ns, MAX_LAND_GAP_NS, CONTACT_HOLD_NS)
    if error is not None:
        return _failure('invalid land record', error.replace(' ', '_'))
    if contact_ns is None:
        return _failure('missing sustained contact or disarm', 'missing_sustained_contact')

    window_end_ns = max(contact_ns, disarm_ns) + OBSERVATION_NS
    coverage = []
    for row in records:
        if row.get('kind') != 'truth':
            continue
        receipt = row.get('receipt_sim_ns')
        if not _number(receipt):
            return _failure('invalid landing truth', 'invalid_truth_receipt',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        if contact_ns <= receipt <= window_end_ns + max_gap_ns:
            coverage.append(row)
    if not coverage:
        return _failure('insufficient post-contact/disarm observation', 'no_truth',
                        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)

    previous_receipt = None
    previous_stamp = None
    identity = None
    truth = []
    for row in coverage:
        receipt = row['receipt_sim_ns']
        message = row.get('message')
        if not isinstance(message, dict):
            return _failure('invalid landing truth', 'invalid_truth_record',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        stamp = _stamp_ns(message)
        if stamp is None:
            return _failure('invalid landing truth', 'missing_truth_metadata',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        run_id, epoch = message.get('run_id'), message.get('epoch')
        if (not isinstance(run_id, str) or not run_id
                or not isinstance(epoch, int) or isinstance(epoch, bool) or epoch < 0):
            return _failure('invalid landing truth', 'invalid_truth_identity',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        if identity is None:
            identity = (run_id, epoch)
        elif identity != (run_id, epoch):
            return _failure('invalid landing truth', 'run_identity_changed',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        if abs(receipt - stamp) > MAX_SAMPLE_TO_RECEIPT_NS:
            return _failure('invalid landing truth', 'stale_sample',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        if previous_receipt is not None and receipt < previous_receipt:
            return _failure('invalid landing truth', 'non_monotonic_receipt',
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        if previous_stamp is not None:
            if stamp <= previous_stamp:
                return _failure('invalid landing truth', 'non_monotonic_stamp',
                                contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
            if stamp - previous_stamp > max_gap_ns:
                return _failure('invalid landing truth', 'sampling_gap',
                                contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        previous_receipt, previous_stamp = receipt, stamp
        state, error = _truth_state(message)
        if error is not None:
            return _failure('invalid landing truth', error,
                            contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
        truth.append((receipt, state))

    if coverage[0]['receipt_sim_ns'] > contact_ns + max_gap_ns:
        return _failure('insufficient post-contact/disarm observation', 'late_first_truth',
                        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)
    if coverage[-1]['receipt_sim_ns'] < window_end_ns:
        return _failure('insufficient post-contact/disarm observation', 'window_end_not_covered',
                        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)

    metrics = [(receipt, state) for receipt, state in truth if receipt <= window_end_ns]
    if not metrics:
        return _failure('insufficient post-contact/disarm observation', 'short_observation',
                        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)

    origin = metrics[0][1][0]
    tilt, drift, speed = [], [], []
    for _receipt, (position, velocity, quaternion) in metrics:
        x, y = quaternion[0], quaternion[1]
        tilt.append(math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))))
        drift.append(math.hypot(position[0] - origin[0], position[1] - origin[1]))
        speed.append(math.hypot(velocity[0], velocity[1]))
    if not tilt or not drift or not speed:
        return _failure('insufficient post-contact/disarm observation', 'empty_metrics',
                        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns)

    return dict(
        acceptance_passed=bool(max(tilt) <= 10 and max(drift) <= .2 and max(speed) <= .2),
        contact_sim_ns=contact_ns, window_end_sim_ns=window_end_ns,
        max_tilt_deg=max(tilt), max_horizontal_drift_m=max(drift),
        max_horizontal_speed_m_s=max(speed))
