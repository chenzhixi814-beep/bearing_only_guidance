#!/usr/bin/env python3
"""Deterministic translation-only quadratic-drag audit, not a PX4 flight model."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from acceleration_tracking import AccelerationTracking, limit_command
from static_constraints import G, load_limits


def simulate(limits, drag_per_mass, seconds=12., reference=20.):
    controller = AccelerationTracking(limits['acceleration_tracking'])
    velocity = np.zeros(3)
    actual = np.zeros(3)
    ref = np.array([reference, 0., 0.])
    rows = []
    dt = .02
    for i in range(round(seconds/dt)):
        stamp = 10**9+i*20_000_000
        controller.attitude(SimpleNamespace(timestamp_sample=stamp//1000,
            q=(1., 0., 0., 0.), quat_reset_counter=0))
        controller.sensor(SimpleNamespace(timestamp=stamp//1000,
            accelerometer_timestamp_relative=0, accelerometer_clipping=0,
            accel_calibration_count=0, accelerometer_m_s2=actual-np.array([0., 0., G])))
        assert controller.update(stamp) is None
        controller.reference(stamp, ref)
        command = np.array(controller.propose(stamp, ref, 0., limits, True))
        controller.commit(command)
        drag = drag_per_mass*np.linalg.norm(velocity)*velocity
        required = ref+drag
        feasible = np.linalg.norm(required-limit_command(required, 0., limits,
            controller.config['command_accel_max'])) < 1e-5
        actual = command-drag
        rows.append(dict(simulation_s=i*dt, velocity_ned=velocity.tolist(),
            reference_ned=ref.tolist(), actual_ned=actual.tolist(), command_ned=command.tolist(),
            drag_ned=drag.tolist(), required_command_ned=required.tolist(),
            required_feasible=bool(feasible), **controller.diagnostic))
        velocity += actual*dt
    return rows


def summarize(rows):
    actual = np.array([r['actual_ned'] for r in rows])
    reference = np.array([r['reference_ned'] for r in rows])
    error = reference-actual
    times = np.array([r['simulation_s'] for r in rows])
    free = [r for r in rows if not r['limit_reasons']]
    achievable = [r for r in free if r['required_feasible']]
    return dict(simulation_seconds=times[-1], rmse_ned=np.sqrt((error**2).mean(axis=0)).tolist(),
        error_trend_ned_m_s3=np.polyfit(times, error, 1)[0].tolist(),
        final_actual_ned=actual[-1].tolist(), final_velocity_ned=rows[-1]['velocity_ned'],
        final_integral=rows[-1]['integral'],
        unsaturated_peak_error=max(np.linalg.norm(np.array(r['reference_ned'])-r['actual_ned']) for r in free),
        achievable_unsaturated_peak_error=max(np.linalg.norm(np.array(r['reference_ned'])-r['actual_ned']) for r in achievable),
        first_required_infeasible_s=next((r['simulation_s'] for r in rows if not r['required_feasible']),None),
        first_command_limited_s=next((r['simulation_s'] for r in rows if r['limit_reasons']),None),
        limit_fractions={k:sum(k in r['limit_reasons'] for r in rows)/len(rows)
            for k in sorted({k for r in rows for k in r['limit_reasons']})})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--resolved', type=Path, required=True)
    parser.add_argument('--vehicle-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    limits = load_limits(args.resolved)
    vehicle = json.loads(args.vehicle_report.read_text())
    mass = vehicle['calibration']['mass_kg']
    coefficient = vehicle['config']['drag_coefficient']
    rows = simulate(limits, coefficient/mass)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'quadratic-drag.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    report = dict(model='instantaneous thrust acceleration minus isotropic quadratic drag; no attitude/actuator dynamics',
        mass_kg=mass, drag_coefficient=coefficient, reference_ned=[20.,0.,0.],
        limits=limits, summary=summarize(rows))
    (args.output/'quadratic-drag-summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report['summary'], indent=2))


if __name__ == '__main__':
    main()
