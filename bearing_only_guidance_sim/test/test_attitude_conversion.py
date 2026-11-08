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
