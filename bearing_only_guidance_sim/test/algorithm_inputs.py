"""Explicit, test-owned inputs. Never patch production loaders or global defaults."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_up import CameraModel, load_camera_config
from guidance_core import load_limits as read_limits
from vehicle_performance import load_performance
from guidance_node import Guidance

CONFIG = Path(__file__).resolve().parent / 'fixtures/algorithm'


def fixed_camera():
    return CameraModel(load_camera_config(CONFIG / 'camera_up.yaml'))


def fixed_limits(path=None, vehicle=None):
    # Explicit paths exercise schema validation; omitted paths use the test baseline.
    if path is not None:
        return read_limits(path, vehicle=vehicle)
    if vehicle is None:
        vehicle = load_performance(CONFIG / 'custom_drone.yaml')
    return read_limits(CONFIG / 'guidance.yaml', vehicle=vehicle)


def make_guidance(*, truth=None, **kwargs):
    import copy
    kwargs.setdefault('limits', fixed_limits())
    kwargs.setdefault('camera', fixed_camera())
    if truth is not None:
        kwargs['limits'] = copy.deepcopy(kwargs['limits'])
        kwargs['limits']['methods']['pn']['truth'] = truth
    return Guidance(**kwargs)


def wide_camera():
    import math
    config = fixed_camera().config
    config.update(tilt_deg=45., width=640, height=480)
    config['video_fov'] = config['seeker_fov'] = dict(horizontal_fov_deg=90.,
        vertical_fov_deg=math.degrees(2*math.atan(.75)))
    return CameraModel(config)
