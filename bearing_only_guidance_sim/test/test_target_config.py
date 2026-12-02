"""YAML validation and canonical session configuration."""
from pathlib import Path
import sys

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from target_config import load_target_config, validate_target_config


@pytest.mark.parametrize('mode', ['hover', 'straight', 'sine'])
def test_independent_preset_round_trip(tmp_path, mode):
    config = load_target_config(PACKAGE / 'config/targets.yaml')
    config['motion'] = {'mode': mode, mode: config['motion'][mode]}
    path = tmp_path / 'targets.yaml'
    path.write_text(yaml.safe_dump(config))
    assert load_target_config(path) == config


@pytest.mark.parametrize('preset,field,value', [
    ('straight', 'heading_deg', -1), ('sine', 'axis_heading_deg', 361),
    ('straight', 'speed_mps', 0), ('straight', 'distance_m', -1),
    ('sine', 'axis_distance_m', 0), ('sine', 'amplitude_m', -1),
    ('sine', 'wavelength_m', float('inf')), ('sine', 'speed_mps', True),
    ('hover', 'position', {'x': 1, 'y': 2, 'z': float('nan')}),
])
def test_bad_value(preset, field, value):
    config = load_target_config(PACKAGE / 'config/targets.yaml')
    config['motion'][preset][field] = value
    with pytest.raises(ValueError, match=fr'motion\.{preset}\.{field}'):
        validate_target_config(config)


def test_heading_normalization():
    config = load_target_config(PACKAGE / 'config/targets.yaml')
    config['motion']['straight']['heading_deg'] = 360
    assert validate_target_config(config)['motion']['straight']['heading_deg'] == 0


def test_legacy_config_has_migration_message():
    with pytest.raises(ValueError, match='legacy.*motion.hover.position'):
        validate_target_config({'targets': {}})


def test_missing_active_mode():
    with pytest.raises(ValueError, match='motion.hover is required'):
        validate_target_config({'motion': {'mode': 'hover'}})
