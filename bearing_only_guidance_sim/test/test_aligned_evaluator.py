"""Aligned-evaluator transform and exact-time matching tests (standard library only)."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

SCRIPTS = Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0, str(SCRIPTS))
from aligned_evaluator import TruthMatchError, match_truth, validate_transform


IDENTITY = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def test_valid_transform_is_accepted():
    validate_transform(IDENTITY, [0, 0, 0])


@pytest.mark.parametrize('matrix,translation', [
    ([[1, 0, 0], [0, float('nan'), 0], [0, 0, 1]], [0, 0, 0]),
    ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, float('nan'), 0]),
    ([[1, 0, 0], [0, float('inf'), 0], [0, 0, 1]], [0, 0, 0]),
    ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, float('inf')]),
    ([['1', 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0]),
    ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], ['0', 0, 0]),
    ([[1, 0, 0], [0, 1, 0], [0, None, 1]], [0, 0, 0]),
    ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [True, 0, 0]),
])
def test_invalid_transform_is_rejected(matrix, translation):
    with pytest.raises(ValueError):
        validate_transform(matrix, translation)


def test_non_orthonormal_transform_is_rejected():
    with pytest.raises(ValueError, match='orthonormal'):
        validate_transform([[1, 0, 0], [0, 1, 0], [0, 0, 2]], [0, 0, 0])


def test_exact_hits_first_interior_and_last_are_accepted():
    samples = ['first', 'middle', 'last']
    times = [0, 10, 20]
    assert match_truth(samples, times, 0, 30) == ('first', 'first', 0.0)
    assert match_truth(samples, times, 10, 30) == ('middle', 'middle', 0.0)
    assert match_truth(samples, times, 20, 30) == ('last', 'last', 0.0)


def test_exact_interior_hit_ignores_previous_gap():
    samples = ['first', 'middle', 'last']
    times = [0, 100, 200]
    assert match_truth(samples, times, 100, 30) == ('middle', 'middle', 0.0)


def test_interpolation_uses_bracketing_samples():
    left, right, fraction = match_truth(['a', 'b'], [0, 20], 5, 30)
    assert (left, right, fraction) == ('a', 'b', .25)


def test_extrapolation_and_gap_are_rejected():
    with pytest.raises(TruthMatchError, match='extrapolation'):
        match_truth(['a', 'b'], [0, 20], -1, 30)
    with pytest.raises(TruthMatchError, match='extrapolation'):
        match_truth(['a', 'b'], [0, 20], 21, 30)
    with pytest.raises(TruthMatchError, match='exceeds max gap'):
        match_truth(['a', 'b'], [0, 100], 50, 30)


def test_empty_truth_is_rejected_without_index_error():
    with pytest.raises(TruthMatchError, match='extrapolation'):
        match_truth([], [], 0, 30)


def test_duplicate_exact_timestamp_uses_stably_sorted_first():
    samples = ['first', 'duplicate-one', 'duplicate-two', 'last']
    times = [0, 10, 10, 20]
    assert match_truth(samples, times, 10, 30) == ('duplicate-one', 'duplicate-one', 0.0)


def test_cli_accepts_exact_first_and_last_truth_samples(tmp_path):
    mapping = {
        'spatial': {'R_NG': IDENTITY, 'translation_N_m': [0, 0, 0]},
        'time_segments': [{
            'id': 'seg', 'run_id': 'run-a', 'epoch': 0,
            'sim_start_ns': 0, 'sim_end_ns': 2_000_000_000,
            'px4_us_per_sim_ns': .001, 'intercept_us': 0,
            'reset_counters': {'xy': 0, 'z': 0, 'vxy': 0, 'vz': 0, 'heading': 0, 'quat': 0},
        }],
    }
    truth = {'kind': 'truth', 'run_id': 'run-a', 'epoch': 0,
             'custom_drone': {'position_N_m': [0, 0, 0], 'velocity_N_mps': [0, 0, 0],
                              'orientation_xyzw': [0, 0, 0, 1]}}
    estimate = {'kind': 'estimate', 'run_id': 'run-a', 'epoch': 0, 'segment_id': 'seg',
                'reset_counters': {'xy': 0, 'z': 0, 'vxy': 0, 'vz': 0, 'heading': 0, 'quat': 0},
                'position_N_m': [0, 0, 0], 'velocity_N_mps': [0, 0, 0],
                'attitude_xyzw': [0, 0, 0, 1]}
    records = [
        dict(truth, stamp_ns=0),
        dict(truth, stamp_ns=2_000_000_000),
        dict(estimate, timestamp_sample_us=0),
        dict(estimate, timestamp_sample_us=2_000_000),
    ]
    mapping_path = tmp_path/'mapping.json'
    records_path = tmp_path/'records.jsonl'
    mapping_path.write_text(json.dumps(mapping))
    records_path.write_text(''.join(json.dumps(row)+'\n' for row in records))
    result = subprocess.run([sys.executable, str(SCRIPTS/'aligned_evaluator.py'),
                             str(mapping_path), str(records_path)],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    rows = [json.loads(line) for line in result.stdout.splitlines()]
    assert len(rows) == 2
    assert all(row['valid'] for row in rows)
    assert [row['matched_sim_time_ns'] for row in rows] == [0, 2_000_000_000]
