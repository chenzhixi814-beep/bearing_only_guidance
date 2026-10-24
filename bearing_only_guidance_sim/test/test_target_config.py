"""Validate target YAML before any simulator process is started."""

import copy
import sys
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from target_config import load_target_config  # noqa: E402


def test_defaults():
    config = load_target_config(PACKAGE / 'config/targets.yaml')
    assert config['tracked_target'] == 'target_drone'
    assert config['targets']['target_point']['position'] == {'x': 0, 'y': 0, 'z': 20}
    drone = config['targets']['target_drone']
    assert drone['position'] == {'x': 200, 'y': 0, 'z': 50}
    assert drone['motion'] == {
        'mode': 'straight', 'speed': 10,
        'scenario': {'start_distance': 200, 'route_offset': 0, 'amplitude': 50, 'wavelength': 200},
        'line': {'direction': {'x': 1, 'y': 0}, 'length': 40},
        'circle': {'radius': 2},
    }


@pytest.mark.parametrize('mode', ('hover', 'line', 'circle'))
def test_external_file_and_modes(tmp_path, mode):
    config = yaml.safe_load((PACKAGE / 'config/targets.yaml').read_text())
    config['tracked_target'] = 'target_drone'
    config['targets']['target_point']['position']['x'] = -25
    config['targets']['target_drone']['position']['y'] = 42
    config['targets']['target_drone']['motion']['mode'] = mode
    config['targets']['target_drone']['motion']['speed'] = 3.5
    path = tmp_path / 'targets.yaml'
    path.write_text(yaml.safe_dump(config))
    parsed = load_target_config(path)
    assert parsed['tracked_target'] == 'target_drone'
    assert parsed['targets']['target_point']['position']['x'] == -25
    assert parsed['targets']['target_drone']['position']['y'] == 42
    assert parsed['targets']['target_drone']['motion']['mode'] == mode
    assert parsed['targets']['target_drone']['motion']['speed'] == 3.5


@pytest.mark.parametrize(('change', 'error'), [
    (lambda c: c.pop('tracked_target'), 'missing tracked_target'),
    (lambda c: c.update(tracked_target='other'), 'tracked_target must'),
    (lambda c: c['targets']['target_point']['position'].pop('z'), 'missing z'),
    (lambda c: c['targets']['target_point']['position'].update(x=float('nan')), 'position.x'),
    (lambda c: c['targets']['target_drone']['motion'].update(mode='orbit'), 'motion.mode'),
    (lambda c: c['targets']['target_drone']['motion'].update(speed=0), 'motion.speed'),
    (lambda c: c['targets']['target_drone']['motion']['line'].update(length=-1), 'line.length'),
    (lambda c: c['targets']['target_drone']['motion']['line']['direction'].update(x=0),
     'direction must have finite, nonzero length'),
    (lambda c: c['targets']['target_drone']['motion']['line']['direction'].update(
        x=1.7e308, y=1.7e308), 'direction must have finite, nonzero length'),
    (lambda c: c['targets']['target_drone']['motion']['circle'].update(radius=0),
     'circle.radius'),
])
def test_invalid_config(tmp_path, change, error):
    config = copy.deepcopy(yaml.safe_load((PACKAGE / 'config/targets.yaml').read_text()))
    change(config)
    path = tmp_path / 'invalid.yaml'
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match=error):
        load_target_config(path)


def test_missing_or_malformed_file(tmp_path):
    with pytest.raises(ValueError, match='target_config'):
        load_target_config(tmp_path / 'missing.yaml')
    path = tmp_path / 'bad.yaml'
    path.write_text('targets: [unterminated')
    with pytest.raises(ValueError, match='target_config'):
        load_target_config(path)


@pytest.mark.parametrize('mode', ['hover', 'line', 'circle'])
@pytest.mark.parametrize('target', ['target_point', 'target_drone'])
def test_legacy_fixture(tmp_path, mode, target, capsys):
    from target_config import resolve_target_config
    data = yaml.safe_load((PACKAGE / 'test/fixtures/legacy_targets.yaml').read_text())
    data['targets']['target_drone']['motion']['mode'] = mode
    path = tmp_path / 'legacy.yaml'
    path.write_text(yaml.safe_dump(data))
    config = resolve_target_config(load_target_config(path), target=target, route_offset='400')
    assert config['targets']['target_drone']['position'] == dict(x=80, y=100, z=300)
    assert 'Ignoring' in capsys.readouterr().out
    config = resolve_target_config(load_target_config(path), target='target_drone', path='sine', speed='20', route_offset='400')
    assert config['targets']['target_drone']['position'] == dict(x=5500, y=400, z=300)
    assert config['targets']['target_drone']['motion']['speed'] == 20


@pytest.mark.parametrize('key,value', [('wavelength', 0), ('wavelength', float('inf')),
                                      ('amplitude', -1), ('route_offset', float('nan'))])
def test_invalid_scenario(tmp_path, key, value):
    data = yaml.safe_load((PACKAGE / 'config/targets.yaml').read_text())
    data['targets']['target_drone']['motion']['scenario'][key] = value
    path = tmp_path / 'invalid_scenario.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match=key):
        load_target_config(path)
