"""Configuration migration, fixed PN interface and attitude mode boundaries."""
import copy
import math
import pytest
import yaml
from algorithm_inputs import fixed_limits
from guidance_core import load_limits


def read(tmp_path, config):
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(config))
    return load_limits(path)


def test_default_attitude_mode(tmp_path):
    config = fixed_limits()
    del config['attitude_guidance']
    assert read(tmp_path, config)['attitude_guidance'] == dict(mode='pn', blend_weight=.5)


@pytest.mark.parametrize('key', ['command_mode','enable_fov_constraints','acceleration_decoupled',
    'jerk_max','yaw_rate_max','solver_budget_ratio','solver_budget_ms','solver_maxiter',
    'acceleration_tracking','default_method'])
def test_retired_fields(tmp_path, key):
    config = fixed_limits(); config[key] = False
    with pytest.raises(ValueError, match=key): read(tmp_path, config)


@pytest.mark.parametrize('mode', ['pn','center','blend'])
@pytest.mark.parametrize('weight', [0., .5, 1.])
def test_valid_modes(tmp_path, mode, weight):
    config = fixed_limits(); config['attitude_guidance'] = dict(mode=mode, blend_weight=weight)
    assert read(tmp_path, config)['attitude_guidance'] == config['attitude_guidance']


@pytest.mark.parametrize('value', [True, -1., 1.1, math.nan, math.inf, '0.5', None])
def test_bad_weight(tmp_path, value):
    config=fixed_limits();config['attitude_guidance']['blend_weight']=value
    with pytest.raises(ValueError,match='blend_weight'):read(tmp_path,config)


@pytest.mark.parametrize('block', [dict(mode='bad'),dict(unknown=1),None,[]])
def test_bad_mode_block(tmp_path,block):
    config=fixed_limits();config['attitude_guidance']=block
    with pytest.raises(ValueError,match='attitude_guidance'):read(tmp_path,config)


@pytest.mark.parametrize('method', ['pursuit','parallel_truth','pn_los','pn_truth','velocity_los'])
def test_retired_methods(tmp_path,method):
    config=fixed_limits();config['methods'][method]={}
    with pytest.raises(ValueError,match=method):read(tmp_path,config)
