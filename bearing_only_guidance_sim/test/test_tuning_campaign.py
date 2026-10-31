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


def test_score_requires_interpolation():
    scales = {'S10': dict(d_ref=2., t_ref=4., source='manifest')}
    scored = score(trial(), 'S10', scales, manifest())
    assert scored['loss'] == pytest.approx(.5)
    assert scored['miss_term'] == pytest.approx(.35)
    assert scored['time_term'] == pytest.approx(.15)
    assert scored['miss_estimator'] == 'interpolated'
    sampled = score(trial(dict(miss_interpolated_m=None, miss_sampled_m=.5)),
                    'S10', scales, manifest())
    assert sampled is None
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


def confirmation_items():
    return [dict(_item(s, tag, loss), repeat=r, comparison_id='law')
            for s in ('S10', 'S20') for r in range(1, 6)
            for tag, loss in (('base', 1.), ('cand', .8))]


def test_decide_paired_ratio_and_failures():
    items = confirmation_items()
    data = manifest()
    data['scenarios']['P0'] = dict(role='commissioning')
    data['scenarios']['N10'] = dict(role='validation')
    decision = decide('base', 'cand', data, items, comparison_id='law')
    assert decision['accept']
    assert decision['mean_ratio'] == pytest.approx(.8)
    assert decision['improvement_ci'] == pytest.approx([.8, .8])
    for bad in (items[:-1], items+[items[0]]):
        assert not decide('base', 'cand', data, bad, comparison_id='law')['accept']
    failures = [dict(config_tag='cand', comparison_id='law', failure_kind='performance')]
    assert not decide('base', 'cand', data, items, invalid=failures, comparison_id='law')['accept']
    unresolved = [dict(config_tag='cand', comparison_id='law', failure_kind='observation_timeout')]
    verdict = decide('base', 'cand', data, items, invalid=unresolved, comparison_id='law')
    assert not verdict['accept']
    assert any('unresolved' in reason for reason in verdict['reasons'])
    assert not any('performance or cleanup failure' in reason for reason in verdict['reasons'])


def test_missing_campaign_sha_rejected():
    assert not validate(trial(campaign_sha=None), manifest(), 'sha', {})['valid']


def test_nonfinite_score_rejected():
    assert score(trial(dict(miss_interpolated_m=float('nan'))), 'S10', {}, manifest()) is None


def test_verify_tool_hashes(tmp_path):
    tool = tmp_path/'tool.py'
    tool.write_text('x')
    data = {'tool_hashes': {'tool.py': sha256(tool)}}
    assert verify_tool_hashes(data, tmp_path) == []
    data['tool_hashes']['tool.py'] = '0'*64
    assert verify_tool_hashes(data, tmp_path) == ['tool.py']


def test_empty_tool_hashes_rejected(tmp_path):
    assert verify_tool_hashes({}, tmp_path) == ['missing tool_hashes']


def test_cleanup_failure_cannot_be_valid():
    verdict = validate(trial(failure_kind='cleanup'), manifest(), 'sha', {})
    assert not verdict['valid']
    assert verdict['failure_kind'] == 'cleanup'


def test_missing_interpolation_is_invalid_not_performance():
    verdict = validate(trial(dict(miss_interpolated_m=None)), manifest(), 'sha', {})
    assert not verdict['valid']
    assert verdict['failure_kind'] == 'infrastructure'


def test_holdout_reuses_corresponding_speed_scale():
    data = manifest()
    data['scenarios']['N10'] = dict(role='validation', scale_from='S10')
    scales = baseline_scales([], {}, data)
    assert scales['N10'] == scales['S10']
