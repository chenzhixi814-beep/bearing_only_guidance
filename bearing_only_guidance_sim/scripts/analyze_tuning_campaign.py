#!/usr/bin/env python3
"""Score a frozen tuning campaign and apply its pre-registered decision gates.

Open-loop/closed-loop boundaries: each trial is summarized by
analyze_acceleration_tracking.analyze(); the campaign loss is
0.7 * miss/d_ref + 0.3 * approach_time/t_ref with scales frozen in the
manifest (or computed once from baseline trials).
"""
import argparse
import hashlib
import json
import math
import random
import statistics
from pathlib import Path

import yaml

from analyze_acceleration_tracking import analyze

SCENARIO_FIELDS = {'target', 'motion', 'speed'}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_tool_hashes(manifest, base):
    mismatches = []
    if not manifest.get('tool_hashes'):
        return ['missing tool_hashes']
    for path, expected in manifest.get('tool_hashes', {}).items():
        candidate = Path(path)
        if not candidate.is_absolute():
            candidate = Path(base)/candidate
        if not candidate.exists() or sha256(candidate) != expected:
            mismatches.append(path)
    return mismatches


def load_manifest(path):
    manifest = json.loads(Path(path).read_text())
    for key in ('campaign', 'loss', 'scenarios', 'decisions'):
        if key not in manifest:
            raise ValueError('manifest missing '+key)
    loss = manifest['loss']
    for key in ('miss_weight', 'time_weight'):
        if key not in loss:
            raise ValueError('manifest loss missing '+key)
    if abs(loss['miss_weight']+loss['time_weight']-1.) > 1e-9:
        raise ValueError('loss weights must sum to 1')
    for scenario, values in manifest['scenarios'].items():
        if not SCENARIO_FIELDS <= set(values):
            raise ValueError('scenario '+scenario+' missing fields')
    return manifest


def config_diff(a, b, prefix=''):
    paths = []
    if isinstance(a, dict) and isinstance(b, dict):
        for key in sorted(set(a) | set(b)):
            path = prefix+'.'+key if prefix else key
            if key not in a or key not in b:
                paths.append(path)
            else:
                paths.extend(config_diff(a[key], b[key], path))
    elif isinstance(a, list) and isinstance(b, list):
        if a != b:
            paths.append(prefix)
    elif a != b:
        paths.append(prefix)
    return paths


def safe_analyze(directory):
    try:
        return analyze(directory)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        return dict(error=str(exc))


def verify_campaign(manifest, base):
    errors = verify_tool_hashes(manifest, base)
    baseline = manifest.get('baseline', {})
    path = Path(base)/baseline.get('config', '')
    if not path.is_file() or not baseline.get('sha256') or sha256(path) != baseline['sha256']:
        errors.append('missing or changed baseline snapshot')
    return errors


def load_trial(directory):
    directory = Path(directory)
    result = json.loads((directory/'result.json').read_text())
    takeover_path = directory/'takeover.json'
    trial_path = directory/'trial.json'
    config_path = directory/'guidance.yaml'
    return dict(
        directory=str(directory), result=result,
        takeover=json.loads(takeover_path.read_text()) if takeover_path.exists() else {},
        trial=json.loads(trial_path.read_text()) if trial_path.exists() else {},
        config=yaml.safe_load(config_path.read_text()) if config_path.exists() else {},
        report=safe_analyze(directory))


def validate(trial, manifest, manifest_sha, baseline_config):
    reasons = []
    result, takeover, report = trial['result'], trial['takeover'], trial['report']
    if 'error' in report:
        reasons.append('analysis: '+str(report['error']))
    if not result.get('closed_loop'):
        reasons.append('not closed_loop')
    failure_kind = result.get('failure_kind')
    if result.get('faults') or result.get('holding_samples', 0):
        reasons.append('faults or holding')
        failure_kind = 'performance'
    if failure_kind:
        reasons.append('trial failure: '+failure_kind)
    if result.get('launch_returncode') not in (0, None):
        reasons.append('launch_returncode')
    if not takeover.get('valid'):
        reasons.append('takeover invalid')
    if result.get('resolved_matches_requested') is not True:
        reasons.append('resolved config mismatch')
    expected = manifest.get('campaign_sha')
    actual = result.get('campaign_sha') or trial['trial'].get('campaign_sha')
    allowed = set(manifest.get('allowed_campaign_shas', []))
    if manifest_sha:
        allowed.add(manifest_sha)
    if expected:
        allowed.add(expected)
    if actual is None or actual not in allowed:
        reasons.append('campaign hash mismatch')
    if report.get('truth_pair_fraction', 1.) < .95 or report.get('sample_pairs', 0) < 50:
        reasons.append('truth pairing <95% or <50 samples')
    crossing = report.get('first_approach_seconds') is not None
    if not crossing:
        reasons.append('no_crossing')
        if result.get('closed_loop'):
            failure_kind = 'performance'
    comparison = next((c for c in manifest.get('comparisons', [])
                       if c.get('id') == trial['trial'].get('comparison_id')), None)
    reference = baseline_config
    if comparison and comparison.get('incumbent_config'):
        reference = comparison['incumbent_config']
    diff = config_diff(reference, trial['config']) if reference else []
    if comparison:
        expected = comparison.get('allowed_changes', []) if trial['trial'].get('side') == 'candidate' else []
        if sorted(diff) != sorted(expected):
            reasons.append('unexpected config changes: '+','.join(diff))
    if manifest.get('decisions', {}).get('require_single_variable') and len(diff) > 1:
        reasons.append('config diff is not one field: '+','.join(diff))
    scenario = manifest['scenarios'].get(result.get('scenario_id'))
    metadata = trial['trial']
    if manifest.get('formal'):
        checks = metadata.get('configuration_checks', {})
        if not checks or not all(checks.values()):
            reasons.append('resolved scene/camera evidence missing')
        snapshots = metadata.get('snapshot_hashes', {})
        for name in ('guidance.yaml', 'targets.yaml', 'camera.yaml', 'vehicle.yaml'):
            path = Path(trial['directory'])/name
            if not path.is_file() or sha256(path) != snapshots.get(name):
                reasons.append('snapshot hash mismatch: '+name)
        if not scenario:
            reasons.append('unknown scenario')
        else:
            if metadata.get('method') != manifest.get('method', 'pn_truth'):
                reasons.append('method mismatch')
            if metadata.get('flight_seconds') != scenario['seconds']:
                reasons.append('duration mismatch')
            target_config = metadata.get('target_config', {})
            if target_config.get('tracked_target') != scenario['target']:
                reasons.append('target mismatch')
            target = target_config.get('targets', {}).get(scenario['target'], {})
            if scenario['target'] == 'target_drone':
                motion = target.get('motion', {})
                if not metadata.get('release_gate'):
                    reasons.append('release gate required')
                if motion.get('mode') != scenario['motion'] or motion.get('speed') != scenario['speed']:
                    reasons.append('motion mismatch')
                if motion.get('scenario') != scenario.get('geometry'):
                    reasons.append('geometry mismatch')
        if not metadata.get('comparison_id') or type(metadata.get('repeat')) is not int:
            reasons.append('missing comparison/repeat identity')
    if crossing and report.get('miss_interpolated_m') is None:
        reasons.append('missing interpolated miss')
    return dict(valid=not reasons, reasons=reasons, crossing=crossing,
                failure_kind=failure_kind or ('infrastructure' if reasons else None),
                diff=diff, single_variable=len(diff) == 1)


def baseline_scales(trials, validated, manifest):
    """Use manifest scales when present; otherwise compute once from baseline."""
    loss = manifest['loss']
    scales = {}
    for scenario in manifest['scenarios']:
        if manifest['scenarios'][scenario].get('role') == 'commissioning':
            continue
        source = manifest['scenarios'][scenario].get('scale_from', scenario)
        d_ref = loss.get('d_ref', {}).get(source)
        t_ref = loss.get('t_ref', {}).get(source)
        if d_ref is not None and t_ref is not None:
            scales[scenario] = dict(d_ref=float(d_ref), t_ref=float(t_ref), source='manifest')
            continue
        tag = manifest.get('baseline', {}).get('config_tag')
        misses, times = [], []
        for trial in trials:
            if not validated[trial['directory']]['valid']:
                continue
            if trial['result'].get('scenario_id') != scenario:
                continue
            if trial['result'].get('config_tag') != tag:
                continue
            report = trial['report']
            misses.append(report['miss_interpolated_m'])
            times.append(report['first_approach_seconds'])
        if not misses or not times:
            continue
        scales[scenario] = dict(d_ref=max(statistics.median(misses), .02),
                                t_ref=max(statistics.median(times), 1.),
                                source='baseline_median')
    return scales


def score(trial, scenario, scales, manifest):
    report = trial['report']
    miss = report.get('miss_interpolated_m')
    estimator = 'interpolated'
    seconds = report.get('first_approach_seconds')
    if (miss is None or seconds is None or not math.isfinite(miss)
            or not math.isfinite(seconds) or miss < 0 or seconds <= 0):
        return None
    scale = scales[scenario]
    loss = manifest['loss']
    miss_norm = miss/scale['d_ref']
    time_norm = report['first_approach_seconds']/scale['t_ref']
    return dict(scenario=scenario, config_tag=trial['result'].get('config_tag'),
        trial_id=trial['result'].get('trial_id'), directory=trial['directory'],
        comparison_id=trial['trial'].get('comparison_id'), repeat=trial['trial'].get('repeat'),
        side=trial['trial'].get('side'),
        miss_m=float(miss), miss_estimator=estimator,
        approach_seconds=float(report['first_approach_seconds']),
        d_ref=scale['d_ref'], t_ref=scale['t_ref'], scales_source=scale['source'],
        loss=loss['miss_weight']*miss_norm+loss['time_weight']*time_norm,
        miss_term=loss['miss_weight']*miss_norm, time_term=loss['time_weight']*time_norm,
        limited_fraction=float(report.get('first_approach_window', {}).get('limited_fraction', report.get('limited_fraction', 0.))),
        vector_rmse=float(report.get('first_approach_window', {}).get('vector_rmse', 0.)),
        loss_fraction=float(report.get('actual_loss_fraction', 0.)))


def aggregate(scored):
    groups = {}
    for item in scored:
        groups.setdefault((item['scenario'], item['config_tag']), []).append(item)
    rows = []
    for (scenario, tag), items in sorted(groups.items()):
        values = [item['loss'] for item in items]
        rows.append(dict(scenario=scenario, config_tag=tag, count=len(items),
            loss_median=statistics.median(values), loss_mean=statistics.mean(values),
            loss_min=min(values), loss_max=max(values),
            loss_std=statistics.stdev(values) if len(values) > 1 else 0.,
            miss_mean=statistics.mean(item['miss_m'] for item in items),
            approach_mean=statistics.mean(item['approach_seconds'] for item in items),
            limited_mean=statistics.mean(item['limited_fraction'] for item in items),
            vector_rmse_mean=statistics.mean(item['vector_rmse'] for item in items),
            loss_fraction_mean=statistics.mean(item['loss_fraction'] for item in items)))
    return rows


def bootstrap_median_ci(values, seed, samples):
    if len(values) < 2:
        return (values[0], values[0]) if values else (None, None)
    rng = random.Random(seed)
    medians = []
    for _ in range(samples):
        draw = [rng.choice(values) for _ in values]
        medians.append(statistics.median(draw))
    medians.sort()
    return medians[int(.025*len(medians))], medians[int(.975*len(medians))-1]


def _by_config(scored, scenario, tag):
    return [item for item in scored if item['scenario'] == scenario and item['config_tag'] == tag]


def decide(incumbent, candidate, manifest, scored, aggregation=None, invalid=(), comparison_id=None):
    """Independent confirmation only: stratified, matched-repeat ratio bootstrap."""
    rules = manifest['decisions']
    scenarios = [key for key, value in manifest['scenarios'].items()
                 if value.get('role', 'tuning') == 'tuning']
    required = int(rules.get('confirmation_repeats', 5))
    result = dict(incumbent=incumbent, candidate=candidate, comparison_id=comparison_id,
                  scenarios={}, reasons=[], accept=False, mean_ratio=None, improvement_ci=None)
    relevant = [r for r in scored if r['config_tag'] in (incumbent, candidate)
                and (comparison_id is None or r.get('comparison_id') == comparison_id)]
    failures = [r for r in invalid if r.get('config_tag') in (incumbent, candidate)
                and (comparison_id is None or r.get('comparison_id') == comparison_id)
                and r.get('failure_kind') in ('performance', 'cleanup')]
    if failures:
        result['reasons'].append('performance or cleanup failure in comparison')
    if any(r.get('config_tag') in (incumbent, candidate)
           and (comparison_id is None or r.get('comparison_id') == comparison_id)
           and r.get('failure_kind') == 'observation_timeout' for r in invalid):
        result['reasons'].append('landing observation unresolved; no physical failure inferred')
    pairs = {}
    for scenario in scenarios:
        sides = []
        for tag in (incumbent, candidate):
            items = [r for r in relevant if r['scenario'] == scenario and r['config_tag'] == tag]
            ids = [r.get('repeat') for r in items]
            if len(ids) != required or set(ids) != set(range(1, required+1)):
                result['reasons'].append('incomplete or duplicate repeats: '+scenario+'/'+tag)
            sides.append({r.get('repeat'): r for r in items})
        if any(set(side) != set(range(1, required+1)) for side in sides):
            continue
        pairs[scenario] = [(sides[0][i], sides[1][i]) for i in range(1, required+1)]
    if result['reasons'] or len(pairs) != len(scenarios) or not scenarios:
        return result

    def ratio(items):
        denominator = statistics.median(a['loss'] for a, _ in items)
        return statistics.median(b['loss'] for _, b in items)/denominator if denominator > 0 else math.inf

    ratios = []
    for scenario, items in pairs.items():
        value = ratio(items)
        saturation_delta = statistics.mean(b['limited_fraction']-a['limited_fraction'] for a, b in items)
        ok = value <= rules.get('scenario_tolerance', 1.05) and saturation_delta <= rules.get('saturation_tolerance_pp', 10)/100
        result['scenarios'][scenario] = dict(ratio=value, saturation_delta=saturation_delta, ok=ok)
        ratios.append(value)
        if not ok:
            result['reasons'].append('regression in '+scenario)
    result['mean_ratio'] = statistics.mean(ratios)
    rng = random.Random(rules.get('bootstrap_seed', 1234))
    draws = sorted(statistics.mean(ratio([rng.choice(items) for _ in items])
                                   for items in pairs.values())
                   for _ in range(int(rules.get('bootstrap_samples', 2000))))
    result['improvement_ci'] = [draws[int(.025*len(draws))], draws[int(.975*len(draws))-1]]
    result['accept'] = (not result['reasons'] and result['mean_ratio'] <= rules.get('improvement', .95)
                        and result['improvement_ci'][1] < 1)
    if not result['accept']:
        result['reasons'].append('ratio or confidence gate failed')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', required=True, type=Path)
    parser.add_argument('--root', required=True, type=Path,
                        help='directory containing <trial>/result.json')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--markdown', type=Path)
    args = parser.parse_args()
    manifest = load_manifest(args.campaign)
    mismatches = verify_campaign(manifest, args.campaign.parent)
    if mismatches:
        raise SystemExit('tool hash mismatch: '+', '.join(mismatches))
    manifest_sha = sha256(args.campaign)
    baseline_config = None
    baseline_path = manifest.get('baseline', {}).get('config')
    if baseline_path:
        path = Path(baseline_path)
        if not path.is_absolute():
            path = args.campaign.parent/path
        baseline_config = yaml.safe_load(path.read_text())
    directories = sorted({p.parent for p in args.root.rglob('result.json')})
    if not directories:
        raise SystemExit('no result.json under '+str(args.root))
    trials = [load_trial(directory) for directory in directories]
    validated = {trial['directory']: validate(trial, manifest, manifest_sha, baseline_config)
                 for trial in trials}
    scales = baseline_scales(trials, validated, manifest)
    scored, invalid = [], []
    for trial in trials:
        verdict = validated[trial['directory']]
        if not verdict['valid']:
            invalid.append(dict(directory=trial['directory'],
                                scenario=trial['result'].get('scenario_id'),
                                config_tag=trial['result'].get('config_tag'),
                                reasons=verdict['reasons'], failure_kind=verdict['failure_kind'],
                                comparison_id=trial['trial'].get('comparison_id')))
            continue
        scenario = trial['result'].get('scenario_id')
        if scenario not in manifest['scenarios']:
            invalid.append(dict(directory=trial['directory'], scenario=scenario,
                                config_tag=trial['result'].get('config_tag'),
                                reasons=['scenario not in manifest']))
            continue
        if scenario not in scales:
            invalid.append(dict(directory=trial['directory'], scenario=scenario,
                                config_tag=trial['result'].get('config_tag'),
                                reasons=['no frozen scales for scenario']))
            continue
        item = score(trial, scenario, scales, manifest)
        if item is None:
            invalid.append(dict(directory=trial['directory'], scenario=scenario,
                                config_tag=trial['result'].get('config_tag'),
                                reasons=['missing miss/time']))
        else:
            item['single_variable'] = verdict['single_variable']
            item['config_diff'] = verdict['diff']
            scored.append(item)
    aggregation = aggregate(scored)
    decisions = [decide(comparison['incumbent'], comparison['candidate'], manifest, scored,
                        aggregation, invalid, comparison.get('id'))
                 for comparison in manifest.get('comparisons', [])]
    report = dict(campaign=manifest['campaign'], manifest_sha=manifest_sha,
                  scales=scales, scored=scored, invalid=invalid, aggregation=aggregation,
                  decisions=decisions,
                  note='campaign summary; invalid trials are excluded from the loss')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    lines = ['# '+manifest['campaign'], '',
             'Manifest SHA-256: `'+manifest_sha+'`', '',
             '| scenario | config | n | J median | miss mean (m) | approach mean (s) | limited mean |',
             '|---|---|---:|---:|---:|---:|---:|']
    for row in aggregation:
        lines.append('| {} | {} | {} | {:.4f} | {:.4f} | {:.3f} | {:.3f} |'.format(
            row['scenario'], row['config_tag'], row['count'], row['loss_median'],
            row['miss_mean'], row['approach_mean'], row['limited_mean']))
    lines += ['', '## Decisions', '']
    for decision in decisions:
        lines.append('- {} -> {}: accept={} mean_ratio={} CI={} reasons={}'.format(
            decision['incumbent'], decision['candidate'], decision['accept'],
            decision['mean_ratio'], decision.get('improvement_ci'), decision['reasons']))
    if invalid:
        lines += ['', '## Invalid trials', '']
        for item in invalid:
            lines.append('- {}: {}'.format(item['directory'], item['reasons']))
    if args.markdown:
        args.markdown.parent.mkdir(parents=True, exist_ok=True)
        args.markdown.write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(campaign=manifest['campaign'], scored=len(scored),
                          invalid=len(invalid), decisions=decisions), indent=2))


if __name__ == '__main__':
    main()
