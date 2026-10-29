"""Campaign loss, validity, one-variable diff and decision gates."""
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from analyze_tuning_campaign import (aggregate, baseline_scales, config_diff, decide,
                                     load_manifest, score, sha256, validate,
                                     verify_tool_hashes)


def manifest(**updates):
    base = dict(campaign='test', campaign_sha='sha',
                loss=dict(miss_weight=.7, time_weight=.3, d_ref={'S10': 2.},
                          t_ref={'S10': 4.}, miss_metric='interpolated',
                          no_crossing='invalid'),
                scenarios={'S10': dict(target='target_drone', motion='straight', speed=10.),
                           'S20': dict(target='target_drone', motion='straight', speed=20.)},
                decisions=dict(improvement=.95, scenario_tolerance=1.05,
                               miss_tolerance_m=1., time_tolerance_s=1.,
                               saturation_tolerance_pp=10., bootstrap_samples=200,
                               bootstrap_seed=1),
                baseline=dict(config_tag='base'))
    base.update(updates)
    return base


def trial(report_updates=None, **updates):
    report = dict(truth_pair_fraction=1., sample_pairs=100, first_approach_seconds=2.,
                  miss_interpolated_m=1., miss_sampled_m=1., limited_fraction=.1,
                  first_approach_window=dict(vector_rmse=.5), actual_loss_fraction=0.)
    report.update(report_updates or {})
    result = dict(closed_loop=True, faults=[], launch_returncode=0,
                  resolved_matches_requested=True, campaign_sha='sha',
                  scenario_id='S10', config_tag='cand', trial_id='t1')
    result.update(updates)
    return dict(directory='t', result=result, takeover=dict(valid=True),
                trial={}, config={'a': 1}, report=report)


def test_load_manifest_validates_weights(tmp_path):
    path = tmp_path/'campaign.json'
    path.write_text(json.dumps(manifest()))
    assert load_manifest(path)['campaign'] == 'test'
    bad = manifest()
    bad['loss']['time_weight'] = .4
    path.write_text(json.dumps(bad))
    with pytest.raises(ValueError, match='sum to 1'):
        load_manifest(path)


def test_config_diff_reports_one_leaf():
    assert config_diff({'a': {'b': 1, 'c': 2}}, {'a': {'b': 1, 'c': 3}}) == ['a.c']
    assert config_diff({'a': 1}, {'a': 1}) == []


def test_score_uses_frozen_scales_and_sampled_fallback():
    scales = {'S10': dict(d_ref=2., t_ref=4., source='manifest')}
    scored = score(trial(), 'S10', scales, manifest())
    assert scored['loss'] == pytest.approx(.5)
    assert scored['miss_term'] == pytest.approx(.35)
    assert scored['time_term'] == pytest.approx(.15)
    assert scored['miss_estimator'] == 'interpolated'
    sampled = score(trial(dict(miss_interpolated_m=None, miss_sampled_m=.5)),
                    'S10', scales, manifest())
    assert sampled['miss_estimator'] == 'sampled'
    assert sampled['loss'] == pytest.approx(.7*.25+.3*.5)
    assert score(trial(dict(miss_interpolated_m=None, miss_sampled_m=None)),
                 'S10', scales, manifest()) is None


def test_validate_rejects_hash_mismatch_and_no_crossing():
    manifest_data = manifest()
    bad = trial(dict(first_approach_seconds=None, miss_interpolated_m=None,
                     miss_sampled_m=1.), campaign_sha='other')
    verdict = validate(bad, manifest_data, 'sha', {'a': 1})
    assert not verdict['valid']
    assert 'campaign hash mismatch' in verdict['reasons']
    assert 'no_crossing' in verdict['reasons']
    good_trial = trial()
    good_trial['config'] = {'a': 2}
    good = validate(good_trial, manifest_data, 'sha', {'a': 1})
    assert good['valid'] and good['crossing'] and good['single_variable']
    assert good['diff'] == ['a']


def test_baseline_scales_use_medians_and_floors():
    trials = [
        dict(directory='a', result=dict(scenario_id='S10', config_tag='base'),
             report=dict(miss_interpolated_m=.01, first_approach_seconds=2.)),
        dict(directory='b', result=dict(scenario_id='S10', config_tag='base'),
             report=dict(miss_interpolated_m=.03, first_approach_seconds=4.)),
    ]
    data = manifest()
    data['scenarios'] = {'S10': data['scenarios']['S10']}
    data['loss']['d_ref'] = {}
    data['loss']['t_ref'] = {}
    scales = baseline_scales(trials, {'a': dict(valid=True), 'b': dict(valid=True)}, data)
    assert scales['S10']['d_ref'] == pytest.approx(.02)   # floor
    assert scales['S10']['t_ref'] == pytest.approx(3.)
    assert scales['S10']['source'] == 'baseline_median'


def _item(scenario, tag, loss):
    return dict(scenario=scenario, config_tag=tag, loss=loss, miss_m=1.,
                approach_seconds=2., limited_fraction=.1, vector_rmse=.5,
                loss_fraction=0., miss_estimator='interpolated')


def test_decide_requires_improvement_ci_and_no_regression():
    items = [_item('S10', 'base', 1.), _item('S10', 'cand', .8),
             _item('S20', 'base', 1.), _item('S20', 'cand', .9)]
    aggregation = aggregate(items)
    decision = decide('base', 'cand', manifest(), items, aggregation)
    assert decision['accept']
    worse = [_item('S10', 'base', 1.), _item('S10', 'cand', 1.1),
             _item('S20', 'base', 1.), _item('S20', 'cand', 1.)]
    decision = decide('base', 'cand', manifest(), worse, aggregate(worse))
    assert not decision['accept']
    more_missing = [dict(directory='x', config_tag='cand', reasons=['no_crossing'])]
    decision = decide('base', 'cand', manifest(), items, aggregation, more_missing)
    assert not decision['accept']
    assert 'more no-crossing trials' in decision['reasons']


def test_verify_tool_hashes(tmp_path):
    tool = tmp_path/'tool.py'
    tool.write_text('x')
    data = {'tool_hashes': {'tool.py': sha256(tool)}}
    assert verify_tool_hashes(data, tmp_path) == []
    data['tool_hashes']['tool.py'] = '0'*64
    assert verify_tool_hashes(data, tmp_path) == ['tool.py']
