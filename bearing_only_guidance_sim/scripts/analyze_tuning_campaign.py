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
        report=analyze(directory))


def validate(trial, manifest, manifest_sha, baseline_config):
    reasons = []
    result, takeover, report = trial['result'], trial['takeover'], trial['report']
    if 'error' in report:
        reasons.append('analysis: '+str(report['error']))
    if not result.get('closed_loop'):
        reasons.append('not closed_loop')
    if result.get('faults'):
        reasons.append('faults')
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
    if actual is not None and actual not in allowed:
        reasons.append('campaign hash mismatch')
    if report.get('truth_pair_fraction', 1.) < .95 or report.get('sample_pairs', 0) < 50:
        reasons.append('truth pairing <95% or <50 samples')
    crossing = report.get('first_approach_seconds') is not None
    if not crossing:
        reasons.append('no_crossing')
    diff = config_diff(baseline_config, trial['config']) if baseline_config else []
    if manifest.get('decisions', {}).get('require_single_variable') and len(diff) != 1:
        reasons.append('config diff is not one field: '+','.join(diff))
    return dict(valid=not reasons, reasons=reasons, crossing=crossing,
                diff=diff, single_variable=len(diff) == 1)


def baseline_scales(trials, validated, manifest):
    """Use manifest scales when present; otherwise compute once from baseline."""
    loss = manifest['loss']
    scales = {}
    for scenario in manifest['scenarios']:
        d_ref = loss.get('d_ref', {}).get(scenario)
        t_ref = loss.get('t_ref', {}).get(scenario)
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
    if miss is None:
        miss = report.get('miss_sampled_m')
        estimator = 'sampled'
    if miss is None or report.get('first_approach_seconds') is None:
        return None
    scale = scales[scenario]
    loss = manifest['loss']
    miss_norm = miss/scale['d_ref']
    time_norm = report['first_approach_seconds']/scale['t_ref']
    return dict(scenario=scenario, config_tag=trial['result'].get('config_tag'),
        trial_id=trial['result'].get('trial_id'), directory=trial['directory'],
        miss_m=float(miss), miss_estimator=estimator,
        approach_seconds=float(report['first_approach_seconds']),
        d_ref=scale['d_ref'], t_ref=scale['t_ref'], scales_source=scale['source'],
        loss=loss['miss_weight']*miss_norm+loss['time_weight']*time_norm,
        miss_term=loss['miss_weight']*miss_norm, time_term=loss['time_weight']*time_norm,
        limited_fraction=float(report.get('limited_fraction', 0.)),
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


def decide(incumbent, candidate, manifest, scored, aggregation, invalid=()):
    rules = manifest.get('decisions', {})
    improvement = float(rules.get('improvement', .95))
    tolerance = float(rules.get('scenario_tolerance', 1.05))
    miss_tol = float(rules.get('miss_tolerance_m', 1.))
    time_tol = float(rules.get('time_tolerance_s', 1.))
    sat_tol = float(rules.get('saturation_tolerance_pp', 10.))/100.
    result = dict(incumbent=incumbent, candidate=candidate, scenarios={}, reasons=[])
    no_crossing = {tag: sum(1 for item in invalid if item.get('config_tag') == tag and
                            'no_crossing' in item.get('reasons', []))
                   for tag in (incumbent, candidate)}
    result['no_crossing'] = no_crossing
    if no_crossing[candidate] > no_crossing[incumbent]:
        result['reasons'].append('more no-crossing trials')
    ratios = []
    for scenario in manifest['scenarios']:
        inc = [item for item in aggregation if item['scenario'] == scenario and
               item['config_tag'] == incumbent]
        cand = [item for item in aggregation if item['scenario'] == scenario and
                item['config_tag'] == candidate]
        if not inc or not cand:
            result['reasons'].append('missing scenario '+scenario)
            continue
        inc, cand = inc[0], cand[0]
        ratio = cand['loss_median']/inc['loss_median'] if inc['loss_median'] else math.inf
        ratios.append(ratio)
        ok = (ratio <= tolerance and
              cand['miss_mean'] <= inc['miss_mean']+miss_tol and
              cand['approach_mean'] <= inc['approach_mean']+time_tol and
              cand['limited_mean'] <= inc['limited_mean']+sat_tol)
        result['scenarios'][scenario] = dict(incumbent=inc, candidate=cand, ratio=ratio, ok=ok)
        if not ok:
            result['reasons'].append('regression in '+scenario)
    if ratios:
        result['mean_ratio'] = statistics.mean(ratios)
        result['improved'] = result['mean_ratio'] <= improvement
    else:
        result['mean_ratio'] = None
        result['improved'] = False
    inc_items = [item for item in scored if item['config_tag'] == incumbent]
    cand_items = [item for item in scored if item['config_tag'] == candidate]
    inc_values = [item['loss'] for item in inc_items]
    cand_values = [item['loss'] for item in cand_items]
    if inc_values and cand_values:
        rng = random.Random(rules.get('bootstrap_seed', 1234))
        diffs = []
        for _ in range(int(rules.get('bootstrap_samples', 2000))):
            inc_draw = [rng.choice(inc_values) for _ in inc_values]
            cand_draw = [rng.choice(cand_values) for _ in cand_values]
            diffs.append(statistics.median(inc_draw)-statistics.median(cand_draw))
        diffs.sort()
        result['improvement_ci'] = [diffs[int(.025*len(diffs))],
                                    diffs[int(.975*len(diffs))-1]]
        ci_excludes_zero = result['improvement_ci'][0] > 0
    else:
        result['improvement_ci'] = None
        ci_excludes_zero = False
    result['accept'] = bool(result.get('improved') and ci_excludes_zero and
                            not result['reasons'])
    if not result['accept']:
        result['reasons'].append('composite improvement or CI gate failed')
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
    mismatches = verify_tool_hashes(manifest, args.campaign.parent)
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
                                reasons=verdict['reasons']))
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
                        aggregation, invalid)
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
