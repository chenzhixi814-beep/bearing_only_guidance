"""Trial helpers preserve explicit target geometry."""
from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
from manual_los_flight import target_config, subset

BASE = Path(__file__).resolve().parents[1]


def test_point_argument_is_actual_cli_field():
    config = target_config(BASE, SimpleNamespace(target='target_point', target_point=(200, 0, 50)))
    assert config['targets']['target_point']['position'] == dict(x=200, y=0, z=50)


def test_drone_offset_and_geometry_preserved():
    config = target_config(BASE, SimpleNamespace(target='target_drone', target_path='straight',
        target_speed=20, target_start_distance=200, target_route_offset=400,
        target_amplitude=50, target_wavelength=200))
    assert config['targets']['target_drone']['position'] == dict(x=200, y=400, z=50)
    assert config['targets']['target_drone']['motion']['scenario']['route_offset'] == 400


def test_resolved_subset_rejects_changed_value():
    assert subset({'a': False}, {'a': False, 'extra': 1})
    assert not subset({'a': False}, {'a': True})
