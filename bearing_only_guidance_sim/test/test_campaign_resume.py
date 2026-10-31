"""Resuming a queue must reject modified evidence and reused identities."""
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from run_tuning_campaign import verify_resumed_trial
from analyze_tuning_campaign import sha256


def test_resume_requires_identity_and_unchanged_snapshots(tmp_path):
    row = dict(comparison_id='gain', scenario='S10', repeat=1, side='candidate', config_tag='g6')
    names = ('guidance.yaml', 'targets.yaml', 'camera.yaml', 'vehicle.yaml')
    for name in names:
        (tmp_path/name).write_text('x: 1\n')
    row['config_sha256'] = sha256(tmp_path/'guidance.yaml')
    metadata = dict(comparison_id='gain', scenario_id='S10', repeat=1, side='candidate',
                    attempt=1, config_tag='g6', campaign_sha='frozen',
                    snapshot_hashes={name: sha256(tmp_path/name) for name in names})
    (tmp_path/'trial.json').write_text(json.dumps(metadata))
    verify_resumed_trial(tmp_path, row, 1, 'frozen')
    with pytest.raises(ValueError, match='identity'):
        verify_resumed_trial(tmp_path, row, 2, 'frozen')
    (tmp_path/'camera.yaml').write_text('x: 2\n')
    with pytest.raises(ValueError, match='snapshot'):
        verify_resumed_trial(tmp_path, row, 1, 'frozen')


def test_four_arbitrary_health_files_are_not_pitch_evidence(tmp_path):
    from run_tuning_campaign import verify_health_evidence
    evidence = []
    for i, kind in enumerate(('release', 'pitch', 'pitch', 'pitch')):
        path = tmp_path/str(i)
        path.write_text(json.dumps(dict(acceptance_passed=True)))
        evidence.append(dict(path=str(i), sha256=sha256(path), kind=kind))
    with pytest.raises(ValueError, match='pitch'):
        verify_health_evidence(evidence, tmp_path)
