"""Trial helpers preserve explicit target geometry."""
from pathlib import Path
import sys
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from manual_los_flight import target_config, subset

def test_default_trial_preserves_hover_geometry():
    assert target_config()['motion']['hover']['position'] == dict(x=60, y=0, z=60)


def test_trial_uses_validated_yaml(tmp_path):
    config = {'motion': {'mode': 'straight', 'straight': {
        'start': dict(x=200, y=400, z=50), 'heading_deg': 270,
        'distance_m': 400, 'speed_mps': 20}}}
    path = tmp_path / 'target.yaml'
    path.write_text(yaml.safe_dump(config))
    assert target_config(path) == config


def test_resolved_subset_rejects_changed_value():
    assert subset({'a': False}, {'a': False, 'extra': 1})
    assert not subset({'a': False}, {'a': True})
