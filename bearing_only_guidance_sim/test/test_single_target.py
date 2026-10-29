"""Selection resolution and the eight fixed-origin scenario combinations."""
import math
from pathlib import Path
import sys
import pytest
from algorithm_inputs import CONFIG as ALGORITHM_CONFIG
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_config import load_target_config, resolve_target_config
from target_drone_trajectory import trajectory, target_velocity

CONFIG = ALGORITHM_CONFIG / 'targets.yaml'


@pytest.mark.parametrize('speed', [10, 20])
@pytest.mark.parametrize('mode', ['straight', 'sine'])
@pytest.mark.parametrize('offset', [0, 400])
def test_scenario(speed, mode, offset):
    base = load_target_config(CONFIG)
    base['targets']['target_drone']['motion']['scenario']['start_distance'] = 5500
    config = resolve_target_config(base, 'target_drone', str(speed), mode, str(offset))
    drone = config['targets']['target_drone']
    start = tuple(drone['position'][a] for a in 'xyz')
    assert start == (5500, offset, 50)
    initial = trajectory(mode, 0, start, (0, 0), speed)
    assert (initial.x, initial.y, initial.z) == start
    for t in (0, .01, 12.5, 100, 275, 550, 1000):
        pose = trajectory(mode, t, start, (0, 0), speed)
        v = target_velocity(mode, pose, speed, (0, 0))
        assert math.hypot(*v) == pytest.approx(speed, rel=.001)
        dt = .0001
        later = trajectory(mode, t+dt, start, (0, 0), speed)
        assert math.hypot(later.x-pose.x, later.y-pose.y)/dt == pytest.approx(speed, rel=.001)
        assert pose.z == 50
        if mode == 'straight':
            phase = (speed*t) % 22000
            assert pose.x == pytest.approx(5500 - min(phase, 22000-phase))
            assert pose.y == offset
        else:
            assert pose.y-offset == pytest.approx(50*math.sin(2*math.pi*(5500-pose.x)/1000))
    assert -5500 <= trajectory(mode, 1000, start, (0, 0), speed).x <= 5500


def test_point_ignores_overrides(capsys):
    config = resolve_target_config(load_target_config(CONFIG), 'target_point', 'bad', 'bad', 'bad')
    assert config['tracked_target'] == 'target_point'
    assert config['targets']['target_point']['position'] == {'x': 0, 'y': 0, 'z': 50}
    assert 'Ignoring' in capsys.readouterr().out


@pytest.mark.parametrize('values', [('other', '', '', ''), ('', 'nan', '', ''), ('', '11', '', ''),
                                    ('', '', 'circle', ''), ('', '', '', '401')])
def test_invalid_overrides(values):
    with pytest.raises(ValueError):
        resolve_target_config(load_target_config(CONFIG), *values)
