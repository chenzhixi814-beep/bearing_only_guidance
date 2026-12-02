"""One PN parameter set, strict source selection, no retired algorithm input."""
import yaml
import pytest
from algorithm_inputs import fixed_limits
from guidance_core import load_limits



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



@pytest.mark.parametrize('field', ['forward_accel_max'])
def test_removed_caps_explain_migration(tmp_path, field):
    c=fixed_limits()
    section=c['methods']['pn']
    section[field]=c['accel_max']
    p=tmp_path/'config.yaml';p.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError, match=field+' was removed; use public accel_max'):
        load_limits(p)
