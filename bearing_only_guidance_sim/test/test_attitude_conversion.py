"""Full-sphere geometry and lazy actual-attitude fallback contract."""
import math
from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from attitude_conversion import convert_acceleration, quaternion_matrix
from thrust_calibration import G

LIMITS = dict(hover_thrust=.3, thrust_min=.03, thrust_max=1.)


@pytest.mark.parametrize('angle', [0, 45, 89, 90, 91, 135, 180])
def test_full_sphere(angle):
    theta = math.radians(angle)
    down = np.array([math.sin(theta), 0., math.cos(theta)])
    a = np.array([0., 0., G])-G*down
    c = convert_acceleration(a, 0., LIMITS)
    assert c.tilt == pytest.approx(theta)
    assert c.matrix[:, 2] == pytest.approx(down)
    assert c.matrix.T@c.matrix == pytest.approx(np.eye(3))
    assert np.linalg.det(c.matrix) == pytest.approx(1.)
    assert quaternion_matrix(c.quaternion) == pytest.approx(c.matrix)
    assert c.thrust == pytest.approx(.3)


@pytest.mark.parametrize('a', [(0,0,0), (3,0,0), (0,0,4), (0,0,20)])
def test_force_and_thrust(a):
    c = convert_acceleration(a, .4, LIMITS)
    s = np.array(a)-[0,0,G]
    assert -c.matrix[:,2]*np.linalg.norm(s) == pytest.approx(s)
    assert c.thrust == pytest.approx(np.clip(.3*np.linalg.norm(s)/G,.03,1))


@pytest.mark.parametrize('norm', [0., .099, .101])
def test_zero_threshold(norm):
    c = convert_acceleration((norm,0,G), 0, LIMITS, actual=(1,0,0,0))
    assert c.degenerate == (norm < .1)
    assert c.thrust == .03
    if c.degenerate:
        assert c.quaternion == (1,0,0,0)


def test_lazy_fallback_and_sign():
    def unavailable():
        raise AssertionError('actual should not be read')
    c = convert_acceleration((0,0,G), 0, LIMITS, previous=(-1,0,0,0), actual=unavailable)
    assert c.quaternion == (-1,0,0,0)
    c = convert_acceleration((0,-G,G), 0, LIMITS, previous=(1,0,0,0), actual=unavailable)
    assert np.linalg.det(c.matrix) == pytest.approx(1)
    c = convert_acceleration((0,-G,G), 0, LIMITS, actual=(math.sqrt(.5),0,0,math.sqrt(.5)))
    assert np.linalg.det(c.matrix) == pytest.approx(1)
    c = convert_acceleration((0,0,0), 0, LIMITS, previous=(-1,0,0,0))
    assert c.quaternion[0] < 0


@pytest.mark.parametrize('a,h,previous,actual', [((math.nan,0,0),0,None,None),
    ((0,0,0),math.inf,None,None), ((0,0,0),0,(0,0,0,0),None),
    ((0,0,G),0,None,(0,0,0,0)), ((0,0,G),0,None,None)])
def test_invalid(a,h,previous,actual):
    with pytest.raises(ValueError):
        convert_acceleration(a,h,LIMITS,previous,actual)


def test_upper_clip():
    assert convert_acceleration((100,0,0),0,LIMITS).limited
    assert convert_acceleration((100,0,0),0,LIMITS).thrust == 1


@pytest.mark.parametrize('tilt', [0, 15, 45])
@pytest.mark.parametrize('weight', [0., .5, 1.])
def test_pointing_modes(tilt, weight):
    from attitude_conversion import apply_attitude_guidance
    from guidance_math import camera_axes
    command = convert_acceleration([2., 1., 0.], .2, LIMITS)
    axis = np.array(camera_axes(math.radians(tilt))[0])
    los = np.array([1., 2., -3.]); los /= np.linalg.norm(los)
    center = apply_attitude_guidance(command, axis, los, mode='center', weight=weight, limits=LIMITS)
    assert center.matrix @ axis == pytest.approx(los, abs=1e-12)
    assert center.thrust == LIMITS['thrust_max']
    blend = apply_attitude_guidance(command, axis, los, mode='blend', weight=weight, limits=LIMITS)
    assert blend.thrust == command.thrust
    assert blend.matrix.T @ blend.matrix == pytest.approx(np.eye(3), abs=1e-12)
    if weight == 0:
        assert blend.quaternion == command.quaternion
    if weight == 1:
        assert blend.matrix == pytest.approx(center.matrix)


def test_antiparallel_pointing():
    from attitude_conversion import apply_attitude_guidance
    command = convert_acceleration([0., 0., 0.], 0., LIMITS)
    result = apply_attitude_guidance(command, [0., 0., -1.], [0., 0., 1.],
        mode='center', weight=.5, limits=LIMITS, previous=command.quaternion)
    assert result.matrix @ [0., 0., -1.] == pytest.approx([0., 0., 1.], abs=1e-12)
    assert result.centering_correction_rad == pytest.approx(math.pi)


@pytest.mark.parametrize('mode',['pn','center','blend'])
@pytest.mark.parametrize('direction',[[0.,0.,0.],[math.nan,0.,1.],[math.inf,1.,0.],[1.,0.]])
def test_pointing_rejects_invalid_directions(mode,direction):
    from attitude_conversion import apply_attitude_guidance
    command=convert_acceleration([0.,0.,0.],0.,LIMITS)
    with pytest.raises(ValueError):
        apply_attitude_guidance(command,[0.,0.,-1.],direction,mode=mode,weight=.5,limits=LIMITS)


@pytest.mark.parametrize('mode',['pn','center','blend'])
def test_pointing_sign_continuity_and_degenerate(mode):
    from attitude_conversion import apply_attitude_guidance
    previous=(0.,1.,0.,0.)
    command=convert_acceleration([0.,0.,G],0.,LIMITS,previous=previous)
    result=apply_attitude_guidance(command,[0.,0.,-1.],[0.,0.,2.],
        mode=mode,weight=.5,limits=LIMITS,previous=previous)
    assert result.degenerate and np.dot(result.quaternion,previous)>=0
    assert np.isfinite(result.matrix).all()
    other=apply_attitude_guidance(command,[0.,0.,-1.],[0.,0.,2.],
        mode=mode,weight=.5,limits=LIMITS,previous=tuple(-v for v in previous))
    assert result.matrix==pytest.approx(other.matrix)
