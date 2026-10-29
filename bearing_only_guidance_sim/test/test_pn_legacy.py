"""Active historical PN formula, disabled allocation and explicit legacy configuration."""
import json
import math
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import acceleration_legacy, geometry
from static_constraints import nominal
from algorithm_inputs import fixed_limits as load_limits


@pytest.mark.parametrize('r,v,expected', [
    ((10,0,0),(0,0,0),(2,0,0)),
    ((10,0,0),(3,4,0),(2,0,0)),
    ((10,0,0),(-2,1,0),(2,.6,0)),
    ((10,0,0),(-10,2,0),(2*5/math.sqrt(40),6*5/math.sqrt(40),0)),
    ((0,0,-10),(0,0,0),(0,0,-2)),
])
def test_historical_analytic_outputs(r,v,expected):
    command,raw,d=acceleration_legacy(geometry(r,v),3.,2.,5.)
    assert command==pytest.approx(expected)
    assert command==pytest.approx([x*d['saturation_ratio'] for x in raw])
    assert math.hypot(*command)<=5.+1e-12
    assert d['forward_allocated']==pytest.approx(2*d['saturation_ratio'])


@pytest.mark.parametrize('enabled',[False,True])
def test_active_paths_never_call_new_formula(monkeypatch,enabled):
    import pn_math
    from algorithm_inputs import make_guidance as Guidance
    from test_pn_guidance import feed
    def disabled(*args,**kwargs):
        pytest.fail('disabled new PN formula was invoked')
    monkeypatch.setattr(pn_math,'acceleration',disabled)
    limits=load_limits();limits['enable_fov_constraints']=enabled
    limits['accel_max']=5.
    limits['methods']['pn_truth'].update(legacy_forward_accel=2., forward_accel_max=5.)
    g=Guidance(method='pn_truth',limits=limits)
    feed(g,10**9,True,r=(10.,0.,-10.))
    _,_,sp,_=g.tick(10**9)
    assert sp is not None
    g.published(sp)
    d=g.constraint_diagnostic
    assert d['pn_allocation']['formula']=='legacy_fixed_forward'
    assert d['pn_allocation']['accel_max']==5.
    assert math.hypot(*d['nominal'])==pytest.approx(2.)
    assert json.loads(json.dumps(d,allow_nan=False))['executed'] is not None
    geo=geometry((10,0,0),(-3,2,0))
    assert nominal('pn_truth',geo,(3,-2,0),(0,0,0),1,1,5,limits['methods']['pn_truth'])==pytest.approx(
        acceleration_legacy(geo,3.,2.,5.)[0])


@pytest.mark.parametrize('field,value', [
    ('legacy_forward_accel',0.),('legacy_forward_accel',math.nan),
    ('legacy_forward_accel',True),('legacy_accel_max',-1.),
    ('legacy_accel_max',math.inf),('legacy_accel_max',1e6)])
def test_legacy_yaml_validation(tmp_path,field,value):
    limits=load_limits();limits['methods']['pn_truth'][field]=value
    path=tmp_path/'invalid.yaml';path.write_text(yaml.safe_dump(limits))
    with pytest.raises(ValueError,match='legacy_'):load_limits(path)


PARAMS = dict(gain=3., closing_speed=10., closing_speed_gain=1., forward_accel_max=5., forward_accel_min=2., startup_speed=2.)

@pytest.mark.parametrize('enabled',[False,True])
def test_online_diagnostics_and_first_offboard_cycle(enabled):
    from algorithm_inputs import make_guidance as Guidance
    from test_pn_guidance import feed
    limits=load_limits()
    limits.update(accel_max=5.,enable_fov_constraints=enabled)
    limits['methods']['pn_truth']=dict(PARAMS,legacy_forward_accel=2.)
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    from test_camera_up import with_fov
    camera = CameraModel(with_fov(default_camera().config, tilt_deg=45.,
                                 horizontal_fov_deg=90., vertical_fov_deg=90.))
    g=Guidance(method='pn_truth',limits=limits,camera=camera)
    # Explicit broad-FOV fixture keeps this PN formula test independent of user settings.
    # Static target and host; initial LOS is visible to the upward camera.
    feed(g,10**9,True,r=(10.,0.,-10.))
    status,hb,sp,_=g.tick(10**9)
    d=g.constraint_diagnostic
    assert status.state=='tracking' and hb.acceleration and sp is not None
    assert d['saturation_ratio']==1.
    assert d['pn_allocation']['formula']=='legacy_fixed_forward'
    assert d['pn_allocation']['forward_allocated']==2.
    assert d['executed'] is None
    g.published(sp)
    assert d['executed']['acceleration']==pytest.approx(d['nominal'],abs=1e-6)
    assert d['allocation_limited'] is False
