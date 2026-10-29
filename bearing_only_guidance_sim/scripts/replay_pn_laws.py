#!/usr/bin/env python3
"""Replay both PN laws on recorded truth; open-loop counterfactual, not a flight."""
import argparse
import copy
import itertools
import json
import math
from pathlib import Path
import tempfile

import numpy as np
import yaml

from pn_math import (LAW_ALLOCATED, LAW_LEGACY, PN_LAWS, geometry,
                     pn_acceleration)
from static_constraints import load_limits

MAX_COMBINATIONS = 100


def parse_scalar(value):
    lowered = value.strip().lower()
    if lowered in ('true', 'false'):
        return lowered == 'true'
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value


def set_path(root, path, value):
    parts = path.split('.')
    node = root
    for part in parts[:-1]:
        node = node.setdefault(part, {})
    node[parts[-1]] = value


def combinations(raw, sets):
    axes = []
    for item in sets:
        path, separator, values = item.partition('=')
        if not separator or not path or not values:
            raise ValueError('--set expects path=v1,v2,...')
        axes.append((path, [parse_scalar(v) for v in values.split(',') if v]))
    if not axes:
        return [('baseline', copy.deepcopy(raw))]
    if math.prod(len(values) for _, values in axes) > MAX_COMBINATIONS:
        raise ValueError(f'--set expands beyond {MAX_COMBINATIONS} combinations')
    out = []
    for combo in itertools.product(*[values for _, values in axes]):
        config = copy.deepcopy(raw)
        for (path, _), value in zip(axes, combo):
            set_path(config, path, value)
        out.append((';'.join(f'{path}={value}' for (path, _), value in zip(axes, combo)),
                    config))
    return out


def validated_config(raw, method):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'guidance.yaml'
        path.write_text(yaml.safe_dump(raw))
        limits = load_limits(path)
    return limits['methods'][method], limits['accel_max']


def load_trial(directory, window):
    directory = Path(directory)
    raw = yaml.safe_load((directory/'guidance.yaml').read_text())
    rows = [json.loads(line) for line in
            (directory/'constraints.jsonl').read_text().splitlines()]
    truth = [json.loads(line) for line in (directory/'truth.jsonl').read_text().splitlines()]
    truth.sort(key=lambda row: row['stamp_ns'])
    method = next((row['method'] for row in rows if row.get('method')),
                  raw.get('default_method', 'pn_truth'))
    if window == 'tracking':
        track = [row['control_stamp_ns'] for row in rows
                 if (row.get('executed') or {}).get('interface') == 'tracking']
        if track:
            low, high = min(track), max(track)
            truth = [row for row in truth if low <= row['stamp_ns'] <= high]
    return dict(directory=directory, raw=raw, rows=rows, truth=truth, method=method)


def replay(trial, method_config, maximum, law_a, law_b):
    samples = []
    errors = 0
    for row in trial['truth']:
        try:
            geo = geometry(row['relative_position'], row['relative_velocity'])
            own = tuple(row['velocity_ned'])
            a = pn_acceleration(law_a, geo, own, method_config, maximum)
            b = pn_acceleration(law_b, geo, own, method_config, maximum)
        except (KeyError, ValueError):
            errors += 1
            continue
        samples.append(dict(stamp_ns=row['stamp_ns'],
                            range_m=float(np.linalg.norm(row['relative_position'])),
                            closing_speed=geo[2], command_a=a[0], command_b=b[0],
                            diagnostic_a=a[2], diagnostic_b=b[2]))
    return samples, errors


def reproduction(trial, method_config, maximum):
    """Wiring check: replay legacy on the recording's own config."""
    by_source = {row['source_stamp_ns']: row['nominal'] for row in trial['rows']
                 if row.get('source_stamp_ns') is not None and row.get('nominal') is not None}
    worst = 0.
    count = 0
    for row in trial['truth']:
        nominal = by_source.get(row['stamp_ns'])
        if nominal is None or row.get('velocity_ned') is None:
            continue
        geo = geometry(row['relative_position'], row['relative_velocity'])
        command = pn_acceleration(LAW_LEGACY, geo, tuple(row['velocity_ned']),
                                  method_config, maximum)[0]
        worst = max(worst, max(abs(a-b) for a, b in zip(command, nominal[:3])))
        count += 1
    return dict(samples=count, max_abs_error=worst if count else None)


def _forward(diagnostic):
    return np.array([d['forward_allocated'] for d in diagnostic])


def _lateral(diagnostic):
    return np.array([math.hypot(*d['lateral_allocated']) for d in diagnostic])


def _limited(diagnostic):
    return np.array([bool(d['allocation_limited']) for d in diagnostic])


def summarize_samples(samples, law_a, law_b, method_config, maximum, errors):
    if not samples:
        return dict(samples=0, errors=errors,
                    note='no replayed samples; check truth geometry and window')
    command_a = np.array([s['command_a'] for s in samples])
    command_b = np.array([s['command_b'] for s in samples])
    delta = np.linalg.norm(command_a-command_b, axis=1)
    diag_a = [s['diagnostic_a'] for s in samples]
    diag_b = [s['diagnostic_b'] for s in samples]
    vc = np.array([s['closing_speed'] for s in samples])
    ranges = np.array([s['range_m'] for s in samples])
    times = np.array([s['stamp_ns'] for s in samples])
    lowest = int(np.argmin(ranges))
    forward_a, forward_b = _forward(diag_a), _forward(diag_b)
    lateral_a, lateral_b = _lateral(diag_a), _lateral(diag_b)
    limited_a, limited_b = _limited(diag_a), _limited(diag_b)
    legacy_diag = diag_a if law_a == LAW_LEGACY else diag_b if law_b == LAW_LEGACY else None
    scale = np.array([d.get('saturation_ratio') for d in legacy_diag], dtype=float) \
        if legacy_diag is not None else np.array([])
    scaled = scale < .99 if len(scale) else np.array([], dtype=bool)
    def mean(values, mask):
        return float(np.mean(values[mask])) if mask.any() else None
    forward_cap = {'legacy': method_config.get('legacy_forward_accel'),
                   'allocated': method_config.get('forward_accel_max')}
    return dict(
        samples=len(samples), errors=errors, duration_s=float((times[-1]-times[0])/1e9),
        minimum_range_m=float(ranges[lowest]),
        minimum_range_s=float((times[lowest]-times[0])/1e9),
        command_delta_rmse=float(np.sqrt(np.mean(delta**2))),
        command_delta_mean=float(np.mean(delta)),
        command_delta_p95=float(np.percentile(delta, 95)),
        fraction_changed=float(np.mean(delta > 1e-6)),
        command_norm_mean={'a': float(np.mean(np.linalg.norm(command_a, axis=1))),
                           'b': float(np.mean(np.linalg.norm(command_b, axis=1)))},
        budget_utilization_mean={'a': float(np.mean(np.linalg.norm(command_a, axis=1))/maximum),
                                 'b': float(np.mean(np.linalg.norm(command_b, axis=1))/maximum)},
        forward_allocated_mean={'a': float(np.mean(forward_a)),
                                'b': float(np.mean(forward_b))},
        forward_zero_fraction={'a': float(np.mean(forward_a <= 1e-9)),
                               'b': float(np.mean(forward_b <= 1e-9))},
        forward_max_fraction={'a': None if forward_cap.get(
                                  'legacy' if law_a == LAW_LEGACY else 'allocated') is None
                              else float(np.mean(np.abs(forward_a-(forward_cap[
                                  'legacy' if law_a == LAW_LEGACY else 'allocated'])) <= 1e-9)),
                              'b': None if forward_cap.get(
                                  'legacy' if law_b == LAW_LEGACY else 'allocated') is None
                              else float(np.mean(np.abs(forward_b-(forward_cap[
                                  'legacy' if law_b == LAW_LEGACY else 'allocated'])) <= 1e-9))},
        lateral_allocated_mean={'a': float(np.mean(lateral_a)),
                                'b': float(np.mean(lateral_b))},
        lateral_retention_in_scaled={'a': mean(lateral_a, scaled),
                                     'b': mean(lateral_b, scaled)},
        allocation_limited_fraction={'a': float(np.mean(limited_a)),
                                     'b': float(np.mean(limited_b))},
        legacy_scale_mean=None if not len(scale) else float(np.mean(scale)),
        legacy_scaled_fraction=None if not len(scale) else float(np.mean(scaled)),
        startup_reserve_fraction=None if legacy_diag is not None and
            law_a != LAW_ALLOCATED and law_b != LAW_ALLOCATED else float(np.mean(
                [bool(d.get('startup_reserve_enabled')) for d in
                 (diag_a if law_a == LAW_ALLOCATED else diag_b)])),
        vc_nonpositive_fraction=float(np.mean(vc <= 0.)),
        vc_ge_desired_fraction=float(np.mean(vc >= method_config.get('closing_speed', math.inf))),
        forward_before_minimum_range={'a': float(np.mean(forward_a[:lowest+1])),
                                      'b': float(np.mean(forward_b[:lowest+1]))},
        forward_after_minimum_range={'a': float(np.mean(forward_a[lowest:])),
                                     'b': float(np.mean(forward_b[lowest:]))},
        laws=dict(a=law_a, b=law_b), maximum=maximum,
        note='open-loop commands on recorded states; not a closed-loop result')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--window', choices=['tracking', 'all'], default='tracking')
    parser.add_argument('--law-a', choices=PN_LAWS, default=LAW_LEGACY)
    parser.add_argument('--law-b', choices=PN_LAWS, default=LAW_ALLOCATED)
    parser.add_argument('--set', action='append', default=[], dest='sets')
    parser.add_argument('--jsonl', type=Path)
    args = parser.parse_args()
    reports = []
    for directory in args.trials:
        trial = load_trial(directory, args.window)
        original, original_max = validated_config(trial['raw'], trial['method'])
        check = reproduction(trial, original, original_max)
        for label, raw in combinations(trial['raw'], args.sets):
            method_config, maximum = validated_config(raw, trial['method'])
            samples, errors = replay(trial, method_config, maximum,
                                     args.law_a, args.law_b)
            reports.append(dict(directory=str(directory), method=trial['method'],
                                label=label, reproduction=check,
                                metrics=summarize_samples(samples, args.law_a, args.law_b,
                                                          method_config, maximum, errors)))
            if args.jsonl is not None:
                args.jsonl.mkdir(parents=True, exist_ok=True)
                name = directory.name+'-'+label.replace(';', '_').replace('=', '_')
                (args.jsonl/(name+'.jsonl')).write_text(
                    ''.join(json.dumps(sample)+'\n' for sample in samples))
    report = dict(model='recorded-truth replay of two PN laws; open-loop only',
                  laws=dict(a=args.law_a, b=args.law_b), window=args.window,
                  reports=reports)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps([{k: report['reports'][i][k] for k in ('directory', 'label')} |
                      {'samples': report['reports'][i]['metrics']['samples']}
                      for i in range(len(reports))], indent=2))


if __name__ == '__main__':
    main()
