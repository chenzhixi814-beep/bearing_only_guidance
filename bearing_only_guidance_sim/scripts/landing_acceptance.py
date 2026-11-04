"""Landing gates from simulator truth and PX4 ground contact, in simulation time."""
import json
import math


def evaluate_landing(path, disarm_ns, land_ns):
    records = [json.loads(line) for line in path.read_text().splitlines()]
    # Require half a second of uninterrupted PX4 contact before fixing the origin.
    start = None
    contact_ns = None
    for row in records:
        if row['kind'] != 'land' or row['receipt_sim_ns'] < land_ns:
            continue
        if row['message']['ground_contact']:
            start = row['receipt_sim_ns'] if start is None else start
            if row['receipt_sim_ns']-start >= 500_000_000:
                contact_ns = start
                break
        else:
            start = None
    if contact_ns is None or disarm_ns is None:
        return dict(acceptance_passed=False, reason='missing sustained contact or disarm')
    truth = [r for r in records if r['kind'] == 'truth' and r['receipt_sim_ns'] >= contact_ns]
    if not truth or truth[-1]['receipt_sim_ns'] < max(contact_ns, disarm_ns)+10_000_000_000:
        return dict(acceptance_passed=False, reason='insufficient post-contact/disarm observation')
    origin = truth[0]['message']['custom_drone']['pose']['position']
    tilt, drift, speed = [], [], []
    for row in truth:
        state = row['message']['custom_drone']
        q = state['pose']['orientation']
        pos, vel = state['pose']['position'], state['twist']['linear']
        values = [*q.values(), *pos.values(), *vel.values()]
        if not row['message'].get('custom_drone_valid', True) or not all(math.isfinite(v) for v in values):
            return dict(acceptance_passed=False, reason='invalid landing truth')
        tilt.append(math.degrees(math.acos(max(-1., min(1., 1-2*(q['x']**2+q['y']**2))))))
        if row['receipt_sim_ns'] <= contact_ns+10_000_000_000:
            pos, vel = state['pose']['position'], state['twist']['linear']
            drift.append(math.hypot(pos['x']-origin['x'], pos['y']-origin['y']))
            speed.append(math.hypot(vel['x'], vel['y']))
    values = dict(contact_sim_ns=contact_ns, max_tilt_deg=max(tilt),
                  max_horizontal_drift_m=max(drift), max_horizontal_speed_m_s=max(speed))
    return dict(values, acceptance_passed=bool(max(tilt) <= 10 and max(drift) <= .2 and max(speed) <= .2))
