"""Protect the upstream dynamics and the body-fixed camera axis contract."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
from algorithm_inputs import CONFIG as ALGORITHM_CONFIG
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_up import load_camera_config, prepare_camera, camera_stream_stale
from guidance_math import rotate

PACKAGE = Path(__file__).resolve().parents[1]


def with_fov(config, **updates):
    """Legacy geometry fixtures intentionally use equal video/seeker fields."""
    config = dict(config)
    fov = dict(config['seeker_fov'])
    for key in ('horizontal_fov_deg', 'vertical_fov_deg'):
        if key in updates:
            fov[key] = updates.pop(key)
    config.update(updates, video_fov=dict(fov), seeker_fov=dict(fov))
    return config


def test_overlay_preserves_original_model(tmp_path):
    source = tmp_path / 'px4/Tools/simulation/gz/models/x500_base'
    source.mkdir(parents=True)
    original = '<sdf version="1.9"><model name="x500_base"><link name="base_link"><inertial><mass>2</mass></inertial><sensor name="imu" type="imu"/></link><joint name="rotor" type="revolute"/></model></sdf>'
    (source / 'model.sdf').write_text(original)
    (source / 'meshes').mkdir()
    overlay, bridge_path, config = prepare_camera(tmp_path / 'px4', tmp_path / 'session', with_fov(yaml.safe_load((ALGORITHM_CONFIG / 'camera_up.yaml').read_text()), width=640, height=480, horizontal_fov_deg=90., vertical_fov_deg=math.degrees(2*math.atan(.75))))
    root = ET.parse(overlay / 'x500_base/model.sdf').getroot()
    link = root.find('model/link')
    sensor = link.find("sensor[@name='camera_up']")
    assert list(map(float, sensor.findtext('pose').split()[:3])) == [0., 0., 0.]
    assert float(sensor.findtext('update_rate')) == 50
    assert sensor.findtext('camera/image/format') == 'R8G8B8'
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('camera/image/height') == '480'
    assert float(sensor.findtext('camera/horizontal_fov')) == pytest.approx(math.pi/2)
    assert float(sensor.findtext('camera/clip/near')) == .1
    assert float(sensor.findtext('camera/clip/far')) == 1000
    pitch = float(sensor.findtext('pose').split()[4])
    q = (math.cos(pitch/2), 0, math.sin(pitch/2), 0)
    assert rotate(q, (1, 0, 0)) == pytest.approx((0, 0, 1))
    assert rotate(q, (0, -1, 0)) == pytest.approx((0, -1, 0))
    assert rotate(q, (0, 0, -1)) == pytest.approx((1, 0, 0))
    link.remove(sensor)
    assert link.find("visual[@name='camera_up_housing']") is None
    assert ET.tostring(root) == ET.tostring(ET.fromstring(original))
    assert (source / 'model.sdf').read_text() == original
    assert (overlay / 'x500_base/meshes').resolve() == source / 'meshes'
    bridge = yaml.safe_load(bridge_path.read_text())
    assert {b['ros_topic_name'] for b in bridge} == {'/sim/camera/up/image_raw', '/sim/camera/up/camera_info'}
    assert all(b['direction'] == 'GZ_TO_ROS' and b['qos_profile'] == 'SENSOR_DATA' for b in bridge)


def test_stream_watchdog_pause_and_resume():
    assert not camera_stream_stale(12, 10, False, 0)
    assert camera_stream_stale(12.01, 10, False, 0)
    assert not camera_stream_stale(100, 10, True, 0)
    assert not camera_stream_stale(101.9, 10, False, 102)
    assert camera_stream_stale(102, 10, False, 102)
    assert not camera_stream_stale(102, 101.5, False, 102)


@pytest.mark.parametrize('degrees', [0, 30, 90, -35, 125])
def test_mount_geometry_and_roundtrip(tmp_path, degrees):
    from guidance_math import camera_axes, camera_optical_quaternion, bearing, los_ned, unit
    tilt = math.radians(degrees)
    axes = camera_axes(tilt)
    s, c = math.sin(tilt), math.cos(tilt)
    assert axes[0] == pytest.approx((s, 0, -c))
    assert axes[1] == pytest.approx((-c, 0, -s))
    assert axes[2] == (0, 1, 0)
    # Optical right/down/forward in FRD and then FLU.
    optical = [axes[2], tuple(-v for v in axes[1]), axes[0]]
    q = camera_optical_quaternion(tilt)
    source = tmp_path / 'px4/Tools/simulation/gz/models/x500_base'
    source.mkdir(parents=True)
    (source / 'model.sdf').write_text('<sdf><model><link name="base_link"/></model></sdf>')
    config = yaml.safe_load((ALGORITHM_CONFIG / 'camera_up.yaml').read_text())
    config['tilt_deg'] = degrees
    path = tmp_path / 'camera.yaml'
    path.write_text(yaml.safe_dump(config))
    overlay, _, _ = prepare_camera(tmp_path / 'px4', tmp_path / 'run', path)
    sensor = ET.parse(overlay / 'x500_base/model.sdf').find(".//sensor[@name='camera_up']")
    pitch = float(sensor.findtext('pose').split()[4])
    gz_q = (math.cos(pitch/2), 0, math.sin(pitch/2), 0)
    for optical_axis, expected, gz_axis in zip(
            [(1, 0, 0), (0, 1, 0), (0, 0, 1)], optical,
            [(0, -1, 0), (0, 0, -1), (1, 0, 0)]):
        flu = (expected[0], -expected[1], -expected[2])
        assert rotate(q, optical_axis) == pytest.approx(flu)
        assert rotate(gz_q, gz_axis) == pytest.approx(flu)
    for attitude in [(1, 0, 0, 0), unit((1, .2, -.3, .4)), (0, 1, 0, 0)]:
        for sight in [(1, 2, -3), (-2, 1, 4), (0, 0, -1), (1, 0, 0)]:
            beta, alpha = bearing(sight, attitude, tilt)
            assert los_ned(alpha, beta, attitude, tilt) == pytest.approx(unit(sight), abs=1e-12)
    if degrees == 0:
        assert bearing((1, 2, -3), (1, 0, 0, 0)) == bearing((1, 2, -3), (1, 0, 0, 0), 0)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf'), '30', None, True])
def test_invalid_tilt_config(tmp_path, value):
    from camera_up import load_camera_config
    path = tmp_path / 'camera.yaml'
    path.write_text(yaml.safe_dump({'tilt_deg': value}))
    with pytest.raises(ValueError, match='tilt_deg must be a finite number'):
        load_camera_config(path)
    if isinstance(value, float):
        from guidance_math import bearing, los_ned
        with pytest.raises(ValueError, match='tilt must be finite'):
            bearing((1, 0, 0), (1, 0, 0, 0), value)
        with pytest.raises(ValueError, match='tilt must be finite'):
            los_ned(0, 0, (1, 0, 0, 0), value)


@pytest.mark.parametrize('q', [(1, 0, 0, 0), (.8, .2, -.3, .4), (.5, -.5, .5, .5)])
def test_metric_lever_projection(q):
    import numpy as np
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    config = default_camera().config
    config = with_fov(config, tilt_deg=0., horizontal_fov_deg=90., vertical_fov_deg=math.degrees(2*math.atan(.75)), width=640, height=480, position_flu_m=[.1, -.2, .3],
                  body_com_flu_m=[-.2, .1, -.4])
    camera = CameraModel(config)
    w, x, y, z = np.array(q)/np.linalg.norm(q)
    # Independent rotation matrix, not the production quaternion helper.
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    lever = np.array([.3, .3, -.7])
    optical_body = np.array([.2, .1, -2.])
    relative = rotation @ (lever+optical_body)
    assert camera.relative_from_com(relative, q) == pytest.approx(rotation @ optical_body)
    expected = (camera.width/2+camera.fx*.1/2,
                camera.height/2+camera.fy*.2/2)
    assert camera.project_position(relative, q)['pixel'] == pytest.approx(expected)
    assert camera.project(relative, q)['pixel'] != pytest.approx(expected)
    assert camera.project(rotation @ optical_body, q)['pixel'] == pytest.approx(expected)
    with pytest.raises(ValueError, match='zero geometry'):
        camera.project_position(rotation @ lever, q)
    assert not camera.project_position(rotation @ (lever+[0, 0, 1]), q)['visible']
    edge = np.array([(camera.my-camera.height/2)/camera.fy,
                     (camera.mx-camera.width/2)/camera.fx, -1.])
    assert camera.project_position(rotation @ (lever+edge), q)['margin_ok']
    edge[1] -= .01/camera.fx
    assert not camera.project_position(rotation @ (lever+edge), q)['margin_ok']
    edge = np.array([0., camera.width/2/camera.fx, -1.])
    assert not camera.project_position(rotation @ (lever+edge), q)['visible']
    zero = CameraModel(dict(config, position_flu_m=config['body_com_flu_m']))
    assert zero.project_position(relative, q) == zero.project(relative, q)


def test_final_model_com_resolution(tmp_path):
    from camera_up import resolve_camera_geometry, CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    model = tmp_path/'model.sdf'
    model.write_text('<sdf><model><link name="base_link"><inertial><pose>.1 .2 -.3 0 0 0</pose></inertial></link></model></sdf>')
    config = resolve_camera_geometry(default_camera().config, model)
    assert config['body_com_flu_m'] == [.1, .2, -.3]
    assert CameraModel(config).lever_frd == pytest.approx((-.1, .2, -.3))


@pytest.mark.skipif(__import__('os').environ.get('GUIDANCE_CAMERA_IMAGE_TEST') != '1',
                    reason='opt-in headless Gazebo rendering')
@pytest.mark.parametrize('real_camera', [False, True])
@pytest.mark.parametrize('rpy,offset', [((0, 0, 0), (0, 0)),
                                      ((0, 0, 0), (.4, -.3)),
                                      ((.3, -.4, .7), (.2, .3))])
def test_rendered_marker_matches_optical_projection(tmp_path, monkeypatch, rpy, offset, real_camera):
    """Unoccluded static marker only: this does not test seeker occlusion."""
    import os
    import signal
    import subprocess
    import time
    import uuid
    import numpy as np
    from gz.transport import Node
    from gz.msgs.image_pb2 import Image
    from gz.msgs.camera_info_pb2 import CameraInfo
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    from static_constraints import attitude_quaternion

    monkeypatch.setenv('GZ_PARTITION', 'camera_origin_' + uuid.uuid4().hex)
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rotation = np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                         [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                         [-sp, cp*sr, cp*cr]])
    position = np.array([1., 2., 1.])
    com = np.array([.1, -.2, -.4])
    scale = .3 if real_camera else 1.
    marker = position + rotation @ np.array([offset[0]*scale, offset[1]*scale, 3.])
    ned = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    q = attitude_quaternion(ned @ rotation @ np.diag([1, -1, -1]))
    camera = CameraModel(with_fov(default_camera().config, horizontal_fov_deg=90., vertical_fov_deg=math.degrees(.8), width=640, height=480, body_com_flu_m=com.tolist()))
    if real_camera:
        camera = CameraModel(with_fov(default_camera().config, horizontal_fov_deg=13.2,
                                     vertical_fov_deg=7.4, body_com_flu_m=com.tolist()))
    if not real_camera:
        config = dict(camera.config, seeker_fov=dict(horizontal_fov_deg=13.2, vertical_fov_deg=7.4))
        camera = CameraModel(config, view='video')
    else:
        camera = CameraModel(camera.config, view='video')
    relative = ned @ (marker - (position + rotation @ com))
    expected = camera.project_position(relative, q)['pixel']
    from sim_seeker import observation
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    snapshot = TruthSnapshot()
    snapshot.x500_valid = snapshot.target_point_valid = True
    for axis, value in zip('xyz', ned @ (position + rotation @ com)):
        setattr(snapshot.x500.pose.position, axis, float(value))
    for axis, value in zip('xyz', ned @ marker):
        setattr(snapshot.target_point.pose.position, axis, float(value))
    for axis, value in zip('wxyz', q):
        setattr(snapshot.x500.pose.orientation, axis, float(value))
    seeker = CameraModel(camera.config)
    obs = observation(snapshot, camera=seeker)
    assert obs.valid == seeker.project_position(relative, q)['visible']
    if obs.valid:
        seeker_pixel = (camera.width/2-camera.fx*math.tan(obs.q_beta),
                        camera.height/2-camera.fy*math.tan(obs.q_alpha)/math.cos(obs.q_beta))
        assert seeker_pixel == pytest.approx(expected)
    else:
        assert math.isnan(obs.q_alpha) and math.isnan(obs.q_beta)
    pose = ' '.join(map(str, (*position, *rpy)))
    marker_pose = ' '.join(map(str, (*marker, 0, 0, 0)))
    world = tmp_path/'camera.sdf'
    world.write_text(f"""<sdf version="1.9"><world name="camera_test">
      <physics name="physics" type="ignored"><max_step_size>0.01</max_step_size></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
      <scene><ambient>1 1 1 1</ambient><background>0 0 0 1</background></scene>
      <model name="body"><static>true</static><pose>{pose}</pose><link name="base_link">
        <inertial><pose>{' '.join(map(str, (*com, 0, 0, 0)))}</pose><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
        <sensor name="camera_up" type="camera"><pose>0 0 0 0 {-math.pi/2} 0</pose>
        <always_on>true</always_on><update_rate>10</update_rate><topic>/camera_test/image</topic>
        <camera><horizontal_fov>{math.pi/2}</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image><clip><near>0.1</near><far>100</far></clip></camera>
        </sensor></link></model>
      <model name="marker"><static>true</static><pose>{marker_pose}</pose><link name="link">
        <visual name="marker"><geometry><sphere><radius>{.005 if real_camera else .05}</radius></sphere></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse><emissive>1 0 0 1</emissive></material></visual>
      </link></model></world></sdf>""")
    # Exercise the production SDF generator with fx != fy.
    source = tmp_path/'px4/Tools/simulation/gz/models/x500_base'
    source.mkdir(parents=True)
    (source/'model.sdf').write_text('<sdf><model><link name="base_link"/></model></sdf>')
    overlay, _, _ = prepare_camera(tmp_path/'px4', tmp_path/'session', camera.config)
    generated = ET.parse(overlay/'x500_base/model.sdf').find(".//sensor")
    generated.find('topic').text = '/camera_test/image'
    tree = ET.parse(world)
    link = tree.find(".//model[@name='body']/link")
    link.remove(link.find('sensor'))
    link.append(generated)
    tree.write(world)
    transport = Node()
    samples, infos = [], []
    assert transport.subscribe(CameraInfo, camera.config['gz_info_topic'], infos.append)
    assert transport.subscribe(Image, '/camera_test/image', samples.append)
    with (tmp_path/'gazebo.log').open('w') as log:
        process = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(world)],
                                   stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic()+45
            while (not samples or not infos) and process.poll() is None and time.monotonic() < deadline:
                time.sleep(.1)
            assert samples and infos, (tmp_path/'gazebo.log').read_text()
            k, p = infos[-1].intrinsics.k, infos[-1].projection.p
            assert (k[0], k[4], p[0], p[5]) == pytest.approx(
                (camera.fx, camera.fy, camera.fx, camera.fy))
            msg = samples[-1]
            pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
            yy, xx = np.where((pixels[:, :, 0] > 100) & (pixels[:, :, 1] < 80))
            assert len(xx) > 10
            measured = (xx.mean()+.5, yy.mean()+.5)
            from camera_fov_overlay import rectangle
            x0, y0, x1, y1 = rectangle(camera)
            inside = x0 <= measured[0] < x1 and y0 <= measured[1] < y1
            assert inside == obs.valid
            print(f'pixel centroid={measured}, projection={expected}, error={math.dist(measured, expected):.4f} px')
            assert math.dist(measured, expected) <= 2., (measured, expected)
        finally:
            os.killpg(process.pid, signal.SIGINT) if process.poll() is None else None
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
            transport.unsubscribe('/camera_test/image')
            transport.unsubscribe(camera.config['gz_info_topic'])


def test_seeker_angles_use_optical_origin():
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    from sim_seeker import observation
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    camera = CameraModel(with_fov(default_camera().config, horizontal_fov_deg=90., vertical_fov_deg=math.degrees(2*math.atan(.75)), width=640, height=480, body_com_flu_m=[0., 0., -.4]))
    snapshot = TruthSnapshot()
    snapshot.x500_valid = snapshot.target_point_valid = True
    snapshot.x500.pose.orientation.w = 1.
    snapshot.target_point.pose.position.x = .2
    snapshot.target_point.pose.position.y = .1
    snapshot.target_point.pose.position.z = -1.
    result = observation(snapshot, camera=camera)
    # FRD lever=(0,0,-.4); optical vector=(.2,.1,-.6).
    assert result.valid
    from guidance_math import bearing
    assert (result.q_beta, result.q_alpha) == pytest.approx(bearing((.2, .1, -.6), (1, 0, 0, 0)))
    snapshot.target_point.pose.position.x = snapshot.target_point.pose.position.y = 0.
    snapshot.target_point.pose.position.z = -.4
    invalid = observation(snapshot, camera=camera)
    assert not invalid.valid and math.isnan(invalid.q_alpha) and math.isnan(invalid.q_beta)


def test_truth_and_direction_interfaces(tmp_path):
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    from algorithm_inputs import make_guidance as Guidance
    from algorithm_inputs import fixed_limits as load_limits
    # Valid isolated test fixture; leave the repository's PN parameters untouched.
    config = yaml.safe_load((ALGORITHM_CONFIG/'guidance.yaml').read_text())
    path = tmp_path/'guidance.yaml'
    path.write_text(yaml.safe_dump(config))
    limits = load_limits(path)
    camera = CameraModel(with_fov(default_camera().config, horizontal_fov_deg=90., vertical_fov_deg=math.degrees(2*math.atan(.75)), width=640, height=480, body_com_flu_m=[.2, .1, -.4]))
    relative = (.3, .2, -1.)
    distance = math.hypot(*relative)
    direction = tuple(v/distance for v in relative)
    q = (1, 0, 0, 0)
    truth = Guidance(camera=camera, limits=limits, method='pn_truth')
    los = Guidance(camera=camera, limits=limits, method='pn_los')
    assert truth.project_input(direction, q, distance) == camera.project_position(relative, q)
    assert los.project_input(direction, q, distance) == camera.project(direction, q)
    selector = truth.selector
    assert selector.position_input
    checks = selector.constraints((0, 0, 0, 0), relative, (0, 0, 0), .02)
    optical = camera.relative_from_com(relative, q)
    assert checks['depth'] == pytest.approx(-optical[2]/math.hypot(*optical)-1e-6)


@pytest.mark.parametrize('value', [None, [0, 0], [0, 0, True], [0, math.inf, 0], '0 0 0'])
def test_invalid_mount_position(value):
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    with pytest.raises(ValueError, match='position_flu_m'):
        CameraModel(dict(default_camera().config, position_flu_m=value))


def test_height_field_requires_migration():
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    with pytest.raises(ValueError, match='migrate to position_flu_m'):
        CameraModel(dict(default_camera().config, height_m=0.))


@pytest.mark.parametrize('value', [0, 180, math.nan, math.inf, True, '7.4'])
def test_invalid_vertical_fov(value):
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    with pytest.raises(ValueError, match='vertical_fov'):
        CameraModel(dict(default_camera().config, seeker_fov=dict(horizontal_fov_deg=13.2, vertical_fov_deg=value)))


def test_real_camera_intrinsics():
    from camera_up import CameraModel
    from algorithm_inputs import fixed_camera as default_camera
    camera = CameraModel(with_fov(default_camera().config, width=1920, height=1080,
                              horizontal_fov_deg=13.2, vertical_fov_deg=7.4))
    assert (camera.width, camera.height) == (1920, 1080)
    assert camera.config['seeker_fov']['horizontal_fov_deg'] == pytest.approx(13.2)
    assert math.degrees(camera.vertical_fov) == pytest.approx(7.4)
    assert camera.fx == pytest.approx(1920/(2*math.tan(math.radians(13.2)/2)))
    assert camera.fy == pytest.approx(1080/(2*math.tan(math.radians(7.4)/2)))


def test_forward_validation_camera_is_forward():
    base = load_camera_config(PACKAGE/'config/camera_up.yaml')
    forward = load_camera_config(PACKAGE/'config/camera_forward_validation.yaml')
    assert forward['tilt_deg'] == 90.
    assert forward['frame_id'] == 'camera_forward_optical'
    assert forward['seeker_fov'] == base['seeker_fov']
    assert forward['video_fov'] == base['video_fov']
