"""Geometry, sample-time interpolation, and seeker regression."""
import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from guidance_math import AttitudeBuffer, bearing, los_ned, rotate
from sim_seeker import observation
from bearing_only_guidance_msgs.msg import TruthSnapshot, BearingObservation


@pytest.mark.parametrize('direction', [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1),(1,2,-3)])
@pytest.mark.parametrize('q', [(1,0,0,0),(.5,.5,.5,.5),(-.5,-.5,-.5,-.5)])
def test_geometry_roundtrip(direction, q):
    beta, alpha = bearing(direction, q)
    norm = math.hypot(*direction)
    assert los_ned(alpha,beta,q) == pytest.approx([v/norm for v in direction],abs=1e-12)


def test_slerp_sign_and_limits():
    b=AttitudeBuffer()
    b.add(1_000_000_000,(1,0,0,0))
    b.add(1_100_000_000,(-math.sqrt(.5),0,0,-math.sqrt(.5)))
    assert rotate(b.at(1_050_000_000),(1,0,0)) == pytest.approx((math.sqrt(.5),math.sqrt(.5),0))
    assert b.at(999_999_999) is None
    assert b.at(1_100_000_001) is None
    b.add(1_300_000_000,(1,0,0,0))
    assert b.at(1_200_000_000) is None
    with pytest.raises(ValueError): b.add(1,(1,0,0,0))
    b.add(4_000_000_000,(1,0,0,0))
    assert len(b.samples)==1


def test_seeker_invalid_geometry_and_provenance():
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    # This provenance test puts the target on a 45-degree optical axis.
    camera = CameraModel(dict(default_camera().config, tilt_deg=45.))
    s=TruthSnapshot(); s.custom_drone_valid=s.target_point_valid=True; s.run_id='test'; s.epoch=7; s.header.stamp.sec=9
    s.custom_drone.pose.orientation.w=1.
    assert not observation(s,camera=camera).valid
    s.target_point.pose.position.x=3.
    s.target_point.pose.position.z=-3.
    o=observation(s,camera=camera)
    assert o.valid and o.status==BearingObservation.VALID
    assert o.header.stamp==s.header.stamp and (o.run_id,o.epoch)==('test',7)
    assert o.q_alpha==pytest.approx(0, abs=1e-12)
    s.custom_drone.pose.orientation.w=math.nan
    assert not observation(s,camera=camera).valid
    assert math.isnan(observation(s,camera=camera).q_alpha)
