"""User tuning must propagate; algorithm expectations belong to fixed fixtures."""
import hashlib
import json
import math
from pathlib import Path
import sys

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
from camera_up import CameraModel, load_camera_config
from static_constraints import load_limits
from vehicle_performance import load_performance
from guidance_node import Guidance
from los_estimator_core import LosEstimator, load_config
from target_config import load_target_config
from archive_performance_trial import snapshot_parameters


def test_current_user_configuration_propagates(tmp_path):
    """Check against the current YAML, never a historical gain, angle or speed."""
    raw = yaml.safe_load((PACKAGE/'config/guidance.yaml').read_text())
    vehicle = load_performance(PACKAGE/'config/custom_drone.yaml')
    limits = load_limits(PACKAGE/'config/guidance.yaml', vehicle=vehicle)
    camera_config = load_camera_config(PACKAGE/'config/camera_up.yaml')
    camera = CameraModel(camera_config)
    for name, value in raw.items():
        assert limits[name] == value
    for key in ('speed_max', 'tilt_max_deg', 'thrust_min', 'thrust_max'):
        assert limits[key] == vehicle[key]
    assert limits['hover_thrust'] == pytest.approx(1/vehicle['thrust_to_weight'])
    for method, values in raw['methods'].items():
        node = Guidance(method=method, camera=camera, limits=limits)
        assert node.limits['methods'][method.split('_')[0] if method in ('pn_truth', 'pn_los', 'pursuit_truth', 'pursuit_los') else method] == values
        assert node.speed == values.get('speed', values.get('closing_speed', 1.))
        assert node.velocity_gain == values.get('velocity_gain', 1.)
        assert node.camera.config == camera_config
        assert node.enable_fov_constraints == raw['enable_fov_constraints']
    for view in ('seeker', 'video'):
        model = CameraModel(camera_config, view=view)
        assert model.tilt == pytest.approx(math.radians(camera_config['tilt_deg']))
        assert model.fx == pytest.approx(model.width/(2*math.tan(math.radians(camera_config[view+'_fov']['horizontal_fov_deg'])/2)))
        assert model.vertical_fov == pytest.approx(math.radians(camera_config[view+'_fov']['vertical_fov_deg']))
    filter_config = load_config(PACKAGE/'config/los_estimator.yaml')
    estimator = LosEstimator(**filter_config)
    assert (estimator.alpha, estimator.beta) == (filter_config['alpha'], filter_config['beta'])
    targets = load_target_config(PACKAGE/'config/targets.yaml')
    assert targets['tracked_target'] == yaml.safe_load((PACKAGE/'config/targets.yaml').read_text())['tracked_target']
    resolved = tmp_path/'guidance.resolved.yaml'
    resolved.write_text(yaml.safe_dump(limits))
    assert load_limits(resolved) == limits


@pytest.mark.parametrize('gain,angle', [(1.7, -20.), (4.2, 75.)])
def test_alternative_tuning_is_consumed(tmp_path, gain, angle):
    raw = yaml.safe_load((PACKAGE/'config/guidance.yaml').read_text())
    raw['methods']['pn']['gain'] = gain
    raw['enable_fov_constraints'] = True
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(raw))
    limits = load_limits(path)
    camera_config = load_camera_config(PACKAGE/'config/camera_up.yaml')
    camera_config['tilt_deg'] = angle
    node = Guidance(method='pn', limits=limits, camera=CameraModel(camera_config))
    assert node.limits['methods']['pn']['gain'] == gain
    assert node.camera.tilt == pytest.approx(math.radians(angle))
    assert node.enable_fov_constraints


@pytest.mark.parametrize('value', [0, 1, 'false', None])
def test_yaw_alignment_switch_requires_boolean(tmp_path, value):
    raw = yaml.safe_load((PACKAGE/'config/guidance.yaml').read_text())
    raw['align_yaw_to_target'] = value
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError, match='align_yaw_to_target must be boolean'):
        load_limits(path)


def test_legacy_guidance_config_defaults_to_target_yaw(tmp_path):
    raw = yaml.safe_load((PACKAGE/'config/guidance.yaml').read_text())
    del raw['align_yaw_to_target']
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(raw))
    assert load_limits(path)['align_yaw_to_target'] is True


def test_trial_snapshot_preserves_actual_session_parameters(tmp_path):
    session = tmp_path/'session'; session.mkdir()
    documents = {
        'launch.resolved.json': json.dumps(dict(enable_los_estimator='true', vehicle_performance_config='custom.yaml')),
        'guidance.resolved.yaml': 'methods: {pn_truth: {gain: 4.2}}\n',
        'camera.resolved.yaml': 'tilt_deg: 75\n',
        'targets.resolved.yaml': 'tracked_target: target_drone\n',
        'los_estimator.resolved.yaml': 'alpha: 0.7\nbeta: 0.1\n',
        'vehicle_performance.resolved.json': '{"speed_max": 32}',
    }
    for name, value in documents.items(): (session/name).write_text(value)
    snapshot = tmp_path/'parameters'
    report = snapshot_parameters(session, snapshot)
    assert report['complete'] and not report['missing']
    for item in report['files']:
        copied = snapshot/item['path']
        assert copied.read_text() == documents[item['path']]
        assert hashlib.sha256(copied.read_bytes()).hexdigest() == item['sha256']
    (session/'guidance.resolved.yaml').write_text('changed after capture')
    assert (snapshot/'guidance.resolved.yaml').read_text() == documents['guidance.resolved.yaml']
    (session/'los_estimator.resolved.yaml').unlink()
    incomplete = snapshot_parameters(session, tmp_path/'incomplete')
    assert not incomplete['complete'] and 'los_estimator.resolved.yaml' in incomplete['missing']
