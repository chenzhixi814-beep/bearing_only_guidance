from types import SimpleNamespace
import math
import numpy as np
import pytest
from camera_up import CameraModel, image_valid, info_valid
from guidance_math import camera_axes, los_ned, rotate
from scipy.spatial.transform import Rotation
def attitude_quaternion(matrix):
    q=Rotation.from_matrix(matrix).as_quat()
    return (q[3],*q[:3])
from algorithm_inputs import wide_camera
from test_camera_up import with_fov

@pytest.mark.parametrize('tilt', [-30, 0, 45, 90])
@pytest.mark.parametrize('width,height,fov', [(640,480,math.pi/2), (1280,720,1.2), (320,640,2.)])
def test_camera_parameter_chain(tilt, width, height, fov):
    config = wide_camera().config
    config = with_fov(config, tilt_deg=tilt, width=width, height=height, horizontal_fov_deg=math.degrees(fov), vertical_fov_deg=math.degrees(.8))
    camera = CameraModel(config)
    axes = np.array(camera_axes(camera.tilt))
    assert camera.vertical_fov == pytest.approx(.8)
    def point(x, y):
        c = (1, (height/2-y)/camera.fy, (x-width/2)/camera.fx)
        return axes.T @ c
    for x,y in [(width/2,height/2), (camera.mx,camera.my), (.01,height/2), (width+.01,height/2)]:
        r = point(x,y)
        result = camera.project(r, (1,0,0,0))
        assert result['pixel'] == pytest.approx((x,y), abs=1e-10)
        assert result['visible'] == (x < width)
        beta,alpha = __import__('guidance_math').bearing(r,(1,0,0,0),camera.tilt)
        assert los_ned(alpha,beta,(1,0,0,0),camera.tilt) == pytest.approx(r/np.linalg.norm(r))
    assert not camera.project(-axes[0],(1,0,0,0))['visible']
    assert not camera.project(point(.01,height/2),(1,0,0,0))['margin_ok']
    f,fy,cx,cy = camera.fx,camera.fy,width/2,height/2
    info = SimpleNamespace(width=width,height=height,header=SimpleNamespace(frame_id=config['frame_id']),
                           distortion_model='plumb_bob',d=[0.]*5,k=[f,0,cx,0,fy,cy,0,0,1],
                           r=[1,0,0,0,1,0,0,0,1],p=[f,0,cx,0,0,fy,cy,0,0,0,1,0])
    assert info_valid(info,camera)
    info.k[4] += 1
    assert not info_valid(info,camera)
    image = SimpleNamespace(width=width,height=height,encoding='rgb8',step=width*3,
                            data=bytes(width*height*3),header=info.header)
    assert image_valid(image,camera)
