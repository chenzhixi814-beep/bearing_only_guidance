"""One PN parameter set, strict source selection, no retired algorithm input."""
import copy
import yaml
import pytest
from algorithm_inputs import fixed_limits, fixed_camera
from guidance_node import Guidance
from static_constraints import load_limits


@pytest.mark.parametrize('truth',[True,False])
def test_shared_pn_selects_geometry_source(truth):
    limits=fixed_limits()
    limits['methods']['pn']['truth']=truth
    g=Guidance(method='pn',limits=limits,camera=fixed_camera())
    assert g.method=='pn'
    assert g.uses_truth is truth
    assert g.selector.position_input is truth
    assert g.pn_law=='priority_allocation'
    assert 'pn_los' not in limits['methods'] and 'pn_truth' not in limits['methods']


@pytest.mark.parametrize('value',[0,1,'false',None])
def test_truth_requires_yaml_boolean(tmp_path,value):
    c=fixed_limits();c['methods']['pn']['truth']=value
    p=tmp_path/'config.yaml';p.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError,match='truth must be boolean'):load_limits(p)


@pytest.mark.parametrize('key,value',[('law','legacy_fixed_forward'),('legacy_forward_accel',20.)])
def test_retired_pn_fields_rejected(tmp_path,key,value):
    c=fixed_limits();c['methods']['pn'][key]=value
    p=tmp_path/'config.yaml';p.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError,match='methods.pn'):load_limits(p)


@pytest.mark.parametrize('name',['pn_truth','pn_los'])
def test_old_method_names_rejected(name):
    with pytest.raises(ValueError,match='unknown guidance method'):
        Guidance(method=name,limits=fixed_limits(),camera=fixed_camera())


@pytest.mark.parametrize('field', ['forward_accel_max', 'command_accel_max'])
def test_removed_caps_explain_migration(tmp_path, field):
    c=fixed_limits()
    section=c['methods']['pn'] if field=='forward_accel_max' else c['acceleration_tracking']
    section[field]=c['accel_max']
    p=tmp_path/'config.yaml';p.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError, match=field+' was removed; use public accel_max'):
        load_limits(p)
