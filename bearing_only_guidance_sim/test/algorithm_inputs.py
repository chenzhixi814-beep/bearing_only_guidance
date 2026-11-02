"""Explicit, test-owned inputs. Never patch production loaders or global defaults."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_up import CameraModel, load_camera_config
from static_constraints import load_limits as read_limits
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


def make_guidance(*args, **kwargs):
    kwargs.setdefault('limits', fixed_limits())
    kwargs.setdefault('camera', fixed_camera())
    # Test scenarios retain descriptive truth/LOS names, but production has one method per algorithm.
    import copy
    method = kwargs.get('method')
    if method in ('pn_truth', 'pn_los', 'pursuit_truth', 'pursuit_los'):
        base = 'pn' if method.startswith('pn') else 'pursuit'
        kwargs['method'] = base
        kwargs['limits'] = copy.deepcopy(kwargs['limits'])
        kwargs['limits']['methods'][base]['truth'] = method.endswith('_truth')
    return Guidance(*args, **kwargs)
