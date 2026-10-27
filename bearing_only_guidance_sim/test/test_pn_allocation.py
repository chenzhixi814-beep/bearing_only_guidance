"""Independent analytic PN allocation contracts; tuning defaults are not contracts."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pn_math import acceleration, geometry
from static_constraints import load_limits

PARAMS = dict(gain=3., closing_speed=10., closing_speed_gain=1.,
              forward_accel_max=5., forward_accel_min=2., startup_speed=2.)


@pytest.mark.parametrize('closing,rate,own_speed,expected', [
    (0., 0., 0., (5., 0., 0.)),        # stationary startup
    (8., .1, 3., (2., 2.4, 0.)),      # enough budget
    (8., 1., 3., (0., 5., 0.)),       # lateral saturates without reserve
    (8., 1., 0., (2., math.sqrt(21), 0.)),  # lateral saturates with reserve
    (6., .2, 3., (math.sqrt(25-3.6**2), 3.6, 0.)),  # forward uses remainder
    (10., 0., 0., (0., 0., 0.)),       # no forced acceleration at desired speed
    (12., 0., 0., (0., 0., 0.)),       # no negative braking
    (-3., 2., 3., (5., 0., 0.)),       # receding: lateral disabled
])
def test_analytic_allocation(closing, rate, own_speed, expected):
    geo=geometry((10.,0.,0.),(-closing,10*rate,0.))
    command, raw, d=acceleration(geo,(own_speed,0.,0.),PARAMS,5.)
    assert command == pytest.approx(expected, abs=1e-12)
    assert raw == pytest.approx((min(5.,max(d['forward_reserve'],10.-closing)),3*max(closing,0)*rate,0))
    assert math.hypot(*command) <= 5.+1e-12
    assert command == pytest.approx(np.array(d['lateral_allocated'])+d['forward_allocated']*np.array(geo[0]))
    assert d['forward_allocated'] == min(d['forward_desired'],d['forward_available'])
    assert d['forward_available'] == pytest.approx(math.sqrt(max(0.,25.-np.dot(d['lateral_allocated'],d['lateral_allocated']))))
    assert d['allocation_limited'] == (not np.allclose(command,raw))


@pytest.mark.parametrize('speed,reserved', [(1.999,True),(2.,False),(2.001,False)])
@pytest.mark.parametrize('closing', [9.9,10.,10.1])
def test_strict_startup_threshold(speed,reserved,closing):
    _,_,d=acceleration(geometry((10,0,0),(-closing,1,0)),(speed,0,0),PARAMS,5.)
    active=reserved and closing<10
    assert d['startup_reserve_enabled'] is active
    assert d['forward_reserve']==(2 if active else 0)
    if closing>=10: assert d['forward_desired']==0


def test_vertical_and_arbitrary_rotation():
    from scipy.spatial.transform import Rotation
    rot=Rotation.from_euler('xyz',(.4,-.8,1.2)).as_matrix()
    r=np.array([0.,0.,-10.]);v=np.array([20.,1.,3.]);own=np.array([.1,.2,.3])
    command,raw,d=acceleration(geometry(r,v),own,PARAMS,5.)
    rotated,rotated_raw,rd=acceleration(geometry(rot@r,rot@v),rot@own,PARAMS,5.)
    assert rotated==pytest.approx(rot@command,abs=1e-12)
    assert rotated_raw==pytest.approx(rot@raw,abs=1e-12)
    assert rd['forward_allocated']==pytest.approx(d['forward_allocated'])


@pytest.mark.parametrize('minimum,maximum', [(0.,0.),(0.,5.),(5.,5.)])
def test_zero_and_full_reserve_bounds(minimum,maximum):
    cfg=dict(PARAMS,forward_accel_min=minimum,forward_accel_max=maximum)
    a,_,_=acceleration(geometry((10,0,0),(-1,20,0)),(0,0,0),cfg,5.)
    assert math.hypot(*a)<=5.+1e-12
    if minimum==5: assert a==pytest.approx((5,0,0))


@pytest.mark.parametrize('name', ['gain','closing_speed','closing_speed_gain','startup_speed',
                                   'forward_accel_min','forward_accel_max'])
@pytest.mark.parametrize('value', [math.nan,math.inf,-1.,True])
def test_invalid_yaml_parameters(tmp_path,name,value):
    config=load_limits();config['methods']['pn_truth'][name]=value
    path=tmp_path/'bad.yaml';path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError,match='PN|pn_truth'): load_limits(path)


@pytest.mark.parametrize('changes', [
    dict(gain=0.),dict(closing_speed=0.),dict(closing_speed_gain=0.),dict(startup_speed=0.),
    dict(forward_accel_min=6.,forward_accel_max=5.),dict(forward_accel_max=31.),
    dict(forward_accel=2.),
])
def test_invalid_bounds_and_legacy_yaml(tmp_path,changes):
    config=load_limits();config['methods']['pn_truth'].update(changes)
    path=tmp_path/'bad.yaml';path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError,match='replace with.*closing_speed' if 'forward_accel' in changes else 'PN|pn_truth'):
        load_limits(path)


@pytest.mark.parametrize('enabled',[False,True])
def test_online_diagnostics_and_first_offboard_cycle(enabled):
    from velocity_guidance import Guidance
    from test_pn_guidance import feed
    limits=load_limits()
    limits.update(accel_max=5.,enable_fov_constraints=enabled)
    limits['methods']['pn_truth']=dict(PARAMS,legacy_forward_accel=2.,legacy_accel_max=5.)
    g=Guidance(method='pn_truth',limits=limits)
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


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize('field', ['u', 'rate', 'closing', 'own_velocity'])
def test_reject_nonfinite_allocation_inputs(field, value):
    geo = list(geometry((10., 0., 0.), (-8., 1., 0.)))
    own = (0., 0., 0.)
    if field == 'own_velocity':
        own = (value, 0., 0.)
    elif field == 'closing':
        geo[2] = value
    else:
        geo[0 if field == 'u' else 1] = (value, 0., 0.)
    with pytest.raises(ValueError, match='non-finite'):
        acceleration(geo, own, PARAMS, 5.)


@pytest.mark.parametrize('field', ['u', 'rate', 'own_velocity'])
def test_reject_wrong_vector_length(field):
    geo = list(geometry((10., 0., 0.), (-8., 1., 0.)))
    own = (0., 0.) if field == 'own_velocity' else (0., 0., 0.)
    if field != 'own_velocity':
        geo[0 if field == 'u' else 1] = (0., 0.)
    with pytest.raises(ValueError, match='invalid PN allocation vectors'):
        acceleration(geo, own, PARAMS, 5.)


def test_reject_nonfinite_intermediate_result():
    # Finite inputs can still overflow when multiplied; NaN must not pass the norm check.
    geo = ((1., 0., 0.), (0., 1e308, 0.), 8., None)
    with pytest.raises(ValueError, match='non-finite PN allocation result'):
        acceleration(geo, (0., 0., 0.), PARAMS, 5.)
