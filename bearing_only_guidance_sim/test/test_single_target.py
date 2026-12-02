"""Selection resolution and the eight fixed-origin scenario combinations."""
import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from target_config import load_target_config
from target_drone_trajectory import trajectory, target_velocity, trajectory_settings

CONFIG = Path(__file__).resolve().parents[1] / 'config/targets.yaml'


@pytest.mark.parametrize('speed', [10, 20])
@pytest.mark.parametrize('mode', ['straight', 'sine'])
@pytest.mark.parametrize('offset', [0, 400])
def test_scenario(speed, mode, offset):
    config = load_target_config(CONFIG)
    motion = config['motion']
    motion['mode'] = mode
    preset = motion[mode]
    preset.update(start=dict(x=5500, y=offset, z=50), speed_mps=speed)
    if mode == 'sine':
        preset.update(axis_distance_m=11000, wavelength_m=1000)
    else:
        preset.update(distance_m=11000)
    settings = trajectory_settings(config)
    start = settings['start']
    assert start == (5500, offset, 50)
    initial = trajectory(elapsed=0, **settings)
    assert (initial.x, initial.y, initial.z) == start
    for t in (0, .01, 12.5, 100, 275, 550, 1000):
        pose = trajectory(elapsed=t, **settings)
        v = target_velocity(mode, pose, speed)
        assert math.hypot(*v) == pytest.approx(speed, rel=.001)
        dt = .0001
        later = trajectory(elapsed=t+dt, **settings)
        assert math.hypot(later.x-pose.x, later.y-pose.y)/dt == pytest.approx(speed, rel=.001)
        assert pose.z == 50
        if mode == 'straight':
            phase = (speed*t) % 22000
            assert pose.x == pytest.approx(5500 - min(phase, 22000-phase))
            assert pose.y == pytest.approx(offset, abs=1e-9)
        else:
            assert pose.y-offset == pytest.approx(50*math.sin(2*math.pi*(5500-pose.x)/1000))
    assert -5500 <= trajectory(elapsed=1000, **settings).x <= 5500
