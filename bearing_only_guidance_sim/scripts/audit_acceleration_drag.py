#!/usr/bin/env python3
"""Deterministic translation-only quadratic-drag audit, not a PX4 flight model."""
import argparse
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from acceleration_tracking import AccelerationTracking, limit_command
from static_constraints import G, load_limits

MODES = ('off', 'p', 'pi')
DT = .02
# Existing quadratic-drag defaults; kept so historical reproduction is exact.
DRAG_REFERENCE = 20.
DRAG_SECONDS = 12.


def _vector(value):
    a = np.asarray(value, dtype=float)
    if a.ndim == 0:
        a = np.array([float(a), 0., 0.])
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError('reference must be a finite scalar or 3-vector')
    return a


def _schedule_reference(schedule, initial):
    """Return t -> reference; sequences are piecewise-constant segments."""
    if schedule is None:
        return lambda _t: initial
    if callable(schedule):
        return lambda t: _vector(schedule(t))
    segments = [(_vector(value), float(stamp)) for stamp, value in schedule]
    segments.sort(key=lambda item: item[1])
    def at(t):
        selected = initial
        for value, stamp in segments:
            if t+1e-9 >= stamp:
                selected = value
            else:
                break
        return selected
    return at


def simulate(limits, drag_per_mass, seconds=12., reference=20.,
             initial_velocity=(0., 0., 0.), schedule=None, mode='pi'):
    """Run the real controller against a translation-only drag plant.

    mode='off' bypasses PI, 'p' sets ki=0, 'pi' uses the supplied tracking
    config. No attitude, motor, torque or allocation dynamics are modeled.
    """
    if mode not in MODES:
        raise ValueError('mode must be off, p or pi')
    if not math.isfinite(drag_per_mass) or drag_per_mass < 0:
        raise ValueError('drag_per_mass must be finite and non-negative')
    limits = copy.deepcopy(limits)
    limits['acceleration_tracking']['enabled'] = mode != 'off'
    if mode == 'p':
        limits['acceleration_tracking']['ki'] = 0.
    controller = AccelerationTracking(limits['acceleration_tracking'])
    reference = _vector(reference)
    velocity = _vector(initial_velocity)
    initial = velocity.copy()
    actual = -drag_per_mass*np.linalg.norm(velocity)*velocity
    ref_at = _schedule_reference(schedule, reference)
    rows = []
    for i in range(round(seconds/DT)):
        stamp = 10**9+i*20_000_000
        ref = ref_at(i*DT)
        if mode == 'off':
            command = ref.copy()
            diagnostic = dict(integral=[0., 0., 0.], proposed_integral=[0., 0., 0.],
                              limit_reasons=[], committed=True,
                              commit_reason='off bypass',
                              actual_command=list(map(float, command)))
        else:
            controller.attitude(SimpleNamespace(timestamp_sample=stamp//1000,
                q=(1., 0., 0., 0.), quat_reset_counter=0))
            controller.sensor(SimpleNamespace(timestamp=stamp//1000,
                accelerometer_timestamp_relative=0, accelerometer_clipping=0,
                accel_calibration_count=0, accelerometer_m_s2=actual-np.array([0., 0., G])))
            assert controller.update(stamp) is None
            controller.reference(stamp, ref)
            command = np.array(controller.propose(stamp, ref, 0., limits, True))
            controller.commit(command)
            diagnostic = dict(controller.diagnostic)
        drag = drag_per_mass*np.linalg.norm(velocity)*velocity
        required = ref+drag
        feasible = np.linalg.norm(required-limit_command(required, 0., limits,
            controller.config['command_accel_max'])) < 1e-5
        actual = command-drag
        rows.append(dict(simulation_s=i*DT, velocity_ned=velocity.tolist(),
            reference_ned=ref.tolist(), actual_ned=actual.tolist(), command_ned=command.tolist(),
            drag_ned=drag.tolist(), required_command_ned=required.tolist(),
            required_feasible=bool(feasible), mode=mode,
            initial_velocity_ned=initial.tolist(), **diagnostic))
        velocity += actual*DT
    return rows


def summarize(rows):
    actual = np.array([r['actual_ned'] for r in rows])
    reference = np.array([r['reference_ned'] for r in rows])
    error = reference-actual
    times = np.array([r['simulation_s'] for r in rows])
    free = [r for r in rows if not r['limit_reasons']]
    achievable = [r for r in free if r['required_feasible']]
    peak = lambda values: max(values, default=None)
    return dict(simulation_seconds=float(times[-1]),
        rmse_ned=np.sqrt((error**2).mean(axis=0)).tolist(),
        error_trend_ned_m_s3=np.polyfit(times, error, 1)[0].tolist(),
        final_actual_ned=actual[-1].tolist(), final_velocity_ned=rows[-1]['velocity_ned'],
        final_integral=rows[-1]['integral'],
        unsaturated_peak_error=peak([float(np.linalg.norm(np.array(r['reference_ned'])-r['actual_ned']))
                                     for r in free]),
        achievable_unsaturated_peak_error=peak([float(np.linalg.norm(np.array(r['reference_ned'])-r['actual_ned']))
                                                for r in achievable]),
        first_required_infeasible_s=next((r['simulation_s'] for r in rows if not r['required_feasible']),None),
        first_command_limited_s=next((r['simulation_s'] for r in rows if r['limit_reasons']),None),
        limit_fractions={k:sum(k in r['limit_reasons'] for r in rows)/len(rows)
            for k in sorted({k for r in rows for k in r['limit_reasons']})})


def _saturation(rows):
    limited = np.array([bool(r['limit_reasons']) for r in rows])
    fraction = float(limited.mean())
    recovery = None
    if limited.any():
        tail = int(.5/DT)
        last = int(np.flatnonzero(limited)[-1])
        for start in range(last, len(limited)-tail):
            if not limited[start:start+tail].any():
                recovery = float(rows[start]['simulation_s']-rows[last]['simulation_s'])
                break
    return fraction, recovery


def summarize_profile(rows, profile):
    """Step/ramp metrics on top of the existing full-window summary."""
    profile = profile or {'kind': 'constant'}
    report = dict(kind=profile.get('kind', 'constant'), mode=rows[0]['mode'],
                  summary=summarize(rows))
    times = np.array([r['simulation_s'] for r in rows])
    reference = np.array([r['reference_ned'] for r in rows])
    actual = np.array([r['actual_ned'] for r in rows])
    error = reference-actual
    fraction, recovery = _saturation(rows)
    report.update(saturation_fraction=fraction, saturation_recovery_s=recovery,
                  peak_error_norm=float(np.max(np.linalg.norm(error, axis=1))))
    window = max(1, int(1./DT))
    report['steady_error_norm'] = float(np.linalg.norm(np.mean(error[-window:], axis=0)))
    kind = profile.get('kind', 'constant')
    if kind == 'step':
        at = float(profile['at'])
        before = reference[times < at-1e-9]
        after = reference[times >= at-1e-9]
        if not len(before) or not len(after):
            raise ValueError('step profile needs samples before and after the step')
        start, final = before[-1], after[-1]
        delta = final-start
        span = float(np.linalg.norm(delta))
        direction = delta/span if span > 1e-9 else np.array([1., 0., 0.])
        target = span
        progress = ((actual-start) @ direction)[times >= at-1e-9]
        seg_t = times[times >= at-1e-9]-at
        if target <= 1e-9:
            raise ValueError('step profile needs a non-zero reference change')
        normalized = progress/target
        t10 = next((t for t, v in zip(seg_t, normalized) if v >= .1), None)
        t90 = next((t for t, v in zip(seg_t, normalized) if v >= .9), None)
        settle = next((seg_t[i] for i in range(len(normalized))
                       if all(abs(v-1.) <= .02 for v in normalized[i:])), None)
        report.update(step_start=start.tolist(), step_final=final.tolist(),
            rise_time_s=None if t10 is None or t90 is None else float(t90-t10),
            overshoot_fraction=float(max(0., float(np.max(normalized))-1.)),
            settling_time_s=None if settle is None else float(settle))
    elif kind == 'ramp':
        start = float(profile['start'])
        seconds = float(profile['seconds'])
        delta = reference[-1]-reference[0]
        span = float(np.linalg.norm(delta))
        direction = delta/span if span > 1e-9 else np.array([1., 0., 0.])
        mask = (times >= start) & (times <= start+seconds)
        ramp_error = error[mask]
        if not len(ramp_error):
            raise ValueError('ramp profile does not overlap the simulation')
        late = mask & (times >= start+seconds/2)
        rate = float(profile.get('rate') or span/seconds)
        report.update(ramp_rate_m_s2_s=rate,
            ramp_rmse_norm=float(np.sqrt(np.mean(np.sum(ramp_error**2, axis=1)))),
            tracking_lag_s=(float(np.mean((error[late] @ direction))/rate)
                            if rate and late.any() else None))
    return report


def characterize(limits, drag_per_mass, cases):
    results = []
    for case in cases:
        rows = simulate(limits, drag_per_mass, seconds=case.get('seconds', DRAG_SECONDS),
                        reference=case.get('reference', DRAG_REFERENCE),
                        initial_velocity=case.get('initial_velocity', (0., 0., 0.)),
                        schedule=case.get('schedule'), mode=case['mode'])
        for row in rows:
            row['case_id'] = case.get('id')
        results.append(dict(id=case.get('id'), mode=case['mode'],
            initial_velocity_ned=list(case.get('initial_velocity', (0., 0., 0.))),
            profile=case.get('profile'),
            summary=summarize_profile(rows, case.get('profile'))))
    return results


def _case_schedule(profile, initial, final, args):
    if profile == 'step':
        return [(0., initial), (args.step_at, final)], dict(
            kind='step', at=args.step_at)
    def at(t):
        if t <= args.ramp_start:
            return initial
        if t >= args.ramp_start+args.ramp_seconds:
            return final
        return initial+(final-initial)*((t-args.ramp_start)/args.ramp_seconds)
    return at, dict(kind='ramp', start=args.ramp_start, seconds=args.ramp_seconds)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resolved', type=Path, required=True)
    parser.add_argument('--vehicle-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--profile', choices=['constant', 'step', 'ramp'])
    parser.add_argument('--reference', type=float, default=DRAG_REFERENCE)
    parser.add_argument('--step-to', type=float)
    parser.add_argument('--step-at', type=float, default=3.)
    parser.add_argument('--ramp-to', type=float)
    parser.add_argument('--ramp-start', type=float, default=2.)
    parser.add_argument('--ramp-seconds', type=float, default=4.)
    parser.add_argument('--initial-speed', type=float, action='append')
    parser.add_argument('--modes', default='pi')
    parser.add_argument('--seconds', type=float, default=DRAG_SECONDS)
    parser.add_argument('--rows-output', type=Path)
    args = parser.parse_args()
    limits = load_limits(args.resolved)
    vehicle = json.loads(args.vehicle_report.read_text())
    mass = vehicle['calibration']['mass_kg']
    coefficient = vehicle['config']['drag_coefficient']
    drag_per_mass = coefficient/mass
    args.output.mkdir(parents=True, exist_ok=True)
    if args.profile is None:
        rows = simulate(limits, drag_per_mass)
        (args.output/'quadratic-drag.jsonl').write_text(
            ''.join(json.dumps(r)+'\n' for r in rows))
        report = dict(model='instantaneous thrust acceleration minus isotropic quadratic drag; '
                            'no attitude/actuator dynamics',
            mass_kg=mass, drag_coefficient=coefficient, reference_ned=[DRAG_REFERENCE, 0., 0.],
            limits=limits, summary=summarize(rows))
        (args.output/'quadratic-drag-summary.json').write_text(
            json.dumps(report, indent=2)+'\n')
        print(json.dumps(report['summary'], indent=2))
        return
    initial = _vector(args.reference)
    modes = [mode.strip() for mode in args.modes.split(',') if mode.strip()]
    if any(mode not in MODES for mode in modes):
        parser.error('--modes must be a comma-separated subset of off,p,pi')
    speeds = args.initial_speed or [0.]
    cases = []
    if args.profile == 'constant':
        for mode in modes:
            for speed in speeds:
                cases.append(dict(id=f'constant-{mode}-{speed:g}', mode=mode,
                    seconds=args.seconds, reference=initial.tolist(),
                    initial_velocity=[speed, 0., 0.], schedule=None,
                    profile=dict(kind='constant')))
    else:
        final_value = args.step_to if args.profile == 'step' else args.ramp_to
        if final_value is None:
            parser.error('--'+args.profile+'-to is required with --profile '+args.profile)
        final = _vector(final_value)
        schedule, profile = _case_schedule(args.profile, initial, final, args)
        for mode in modes:
            for speed in speeds:
                cases.append(dict(id=f'{args.profile}-{mode}-{speed:g}',
                    mode=mode, seconds=args.seconds, reference=initial.tolist(),
                    initial_velocity=[speed, 0., 0.], schedule=schedule,
                    profile=profile))
    results = characterize(limits, drag_per_mass, cases)
    report = dict(model='translation-only quadratic-drag plant; no attitude/actuator dynamics',
                  mass_kg=mass, drag_coefficient=coefficient,
                  profile=args.profile, cases=results)
    (args.output/'acceleration-characterization.json').write_text(
        json.dumps(report, indent=2, allow_nan=False)+'\n')
    if args.rows_output is not None:
        args.rows_output.mkdir(parents=True, exist_ok=True)
        for case in cases:
            rows = simulate(limits, drag_per_mass, seconds=case['seconds'],
                            reference=case['reference'],
                            initial_velocity=case['initial_velocity'],
                            schedule=case['schedule'], mode=case['mode'])
            path = args.rows_output/(case['id']+'.jsonl')
            path.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    print(json.dumps([{k: v for k, v in case.items() if k != 'summary'} |
                      {'summary': case['summary']['kind']} for case in results], indent=2,
                     allow_nan=False))


if __name__ == '__main__':
    main()
