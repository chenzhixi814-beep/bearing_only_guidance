"""Reference-box geometry, non-destructive RGB drawing, and ROS transport."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
from algorithm_inputs import CONFIG as ALGORITHM_CONFIG
import yaml

SCRIPTS = Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0, str(SCRIPTS))
from camera_up import CameraModel, load_camera_config
from camera_fov_overlay import MinimumDistance, rectangle, annotate


def camera():
    config = load_camera_config(ALGORITHM_CONFIG/'camera_up.yaml')
    config.update(width=1920, height=1080, video_fov=dict(horizontal_fov_deg=90., vertical_fov_deg=90.),
                  tilt_deg=0., seeker_fov=dict(horizontal_fov_deg=13.2, vertical_fov_deg=7.4))
    return CameraModel(config, view='video')


def test_box_matches_pinhole_and_angle_boundaries():
    c = camera()
    x0, y0, x1, y1 = rectangle(c)
    assert (x0+x1, y0+y1) == pytest.approx((1920, 1080))
    assert x1-x0 == pytest.approx(1920*math.tan(math.radians(6.6)))
    assert y1-y0 == pytest.approx(1080*math.tan(math.radians(3.7)))
    # The same corner rays projected through the displayed camera land on the box.
    for x, y, sx, sy in ((x0, y0, -1, -1), (x1, y1, 1, 1)):
        ray = (sy*math.tan(math.radians(3.7)), sx*math.tan(math.radians(6.6)), -1.)
        assert c.project(ray, (1, 0, 0, 0))['pixel'] == pytest.approx((x, y))


def test_annotate_preserves_source_padding_and_center():
    c = camera()
    step = c.width*3+8
    raw = bytes([80])*(step*c.height)
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height, step=step, data=raw)
    result = annotate(msg, c)
    assert msg.data == raw and result != raw
    rows = np.frombuffer(result, np.uint8).reshape(c.height, step)
    assert np.all(rows[:, c.width*3:] == 80)
    pixels = rows[:, :c.width*3].reshape(c.height, c.width, 3)
    x0, y0, x1, y1 = map(round, rectangle(c))
    assert tuple(pixels[y0, c.width//2]) == (255, 255, 0)
    assert tuple(pixels[c.height//2, x1]) == (255, 255, 0)
    assert tuple(pixels[c.height//4, c.width//4]) == (80, 80, 80)
    msg.encoding = 'bgr8'
    with pytest.raises(ValueError, match='RGB8'):
        annotate(msg, c)


@pytest.mark.parametrize('overlay', [
    None, {}, {'horizontal_fov_deg': 13.2}, {'horizontal_fov_deg': 91., 'vertical_fov_deg': 7.4},
    {'horizontal_fov_deg': 13.2, 'vertical_fov_deg': math.nan},
    {'horizontal_fov_deg': True, 'vertical_fov_deg': 7.4},
])
def test_invalid_reference_configuration(overlay):
    with pytest.raises(ValueError, match='seeker_fov'):
        CameraModel(dict(camera().config, seeker_fov=overlay))


def test_equal_fovs_fit_image_edges():
    c = camera()
    c = CameraModel(dict(c.config, seeker_fov=dict(horizontal_fov_deg=90., vertical_fov_deg=90.)), view='video')
    assert rectangle(c) == pytest.approx((0, 0, c.width, c.height))
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    assert len(annotate(msg, c)) == len(msg.data)


def distance_snapshot(ms, own, goal=(0., 0., 0.), *, valid=True, epoch=0,
                      target='target_point'):
    def entity(position):
        return SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(**dict(zip('xyz', position)))))

    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=ms * 1_000_000)),
        run_id='distance-test', epoch=epoch, custom_drone_valid=True,
        custom_drone=entity(own), **{target: entity(goal), target + '_valid': valid})


def distance_mode(ms, *, offboard=True):
    return SimpleNamespace(timestamp=ms * 1_000, flag_armed=True,
                           flag_control_offboard_enabled=offboard)


@pytest.mark.parametrize('target,goal_start,goal_end,offset', [
    ('target_point', (0., 0., 0.), (0., 0., 0.), 0.),
    ('target_drone', (1., 2., 3.), (1.4, 2., 3.), 0.12),
])
def test_minimum_distance_finds_closest_point_between_samples(target, goal_start, goal_end, offset):
    minimum = MinimumDistance()
    minimum.modes.append(distance_mode(0))
    start = (goal_start[0] - .35, goal_start[1], goal_start[2] + offset)
    end = (goal_end[0] + .35, goal_end[1], goal_end[2] + offset)
    minimum.update(distance_snapshot(20, start, goal_start, target=target), target)
    assert minimum.minimum == pytest.approx(math.hypot(.35, offset))
    minimum.update(distance_snapshot(40, end, goal_end, target=target), target)
    assert minimum.minimum == pytest.approx(offset)
    assert minimum.label() == f'Min center distance: {offset:.2f} m'
    sampled = math.hypot(.35, offset)
    summary = minimum.summary()
    assert f'sampled_min_m={sampled:.4f} min_m={offset:.4f}' in summary
    assert f'correction_m={sampled - offset:.4f} sim_time_ns=30000000' in summary
    assert minimum.closest[2] == pytest.approx((0., 0., -offset))


@pytest.mark.parametrize('interruption', ['invalid', 'nonfinite', 'gap', 'offboard', 'epoch', 'rewind'])
def test_minimum_distance_does_not_interpolate_across_discontinuities(interruption):
    target = 'target_point'
    minimum = MinimumDistance()
    minimum.modes.append(distance_mode(0))
    minimum.update(distance_snapshot(20, (-.35, 0., 0.)), target)
    end_ms = 40
    if interruption == 'invalid':
        minimum.update(distance_snapshot(30, (0., 0., 0.), valid=False), target)
    elif interruption == 'nonfinite':
        minimum.update(distance_snapshot(30, (math.nan, 0., 0.)), target)
    elif interruption == 'gap':
        end_ms = 60
    elif interruption == 'offboard':
        minimum.modes.append(distance_mode(30, offboard=False))
        minimum.update(distance_snapshot(30, (0., 0., 0.)), target)
        assert minimum.label() == 'Last min center distance: 0.35 m'
        minimum.modes.append(distance_mode(40))
    elif interruption == 'rewind':
        end_ms = 10
    minimum.update(distance_snapshot(end_ms, (.45, 0., 0.), epoch=int(interruption == 'epoch')), target)
    if interruption in ('rewind', 'epoch'):
        assert minimum.label() == 'Min center distance: --'
        minimum.modes.append(distance_mode(end_ms))
        minimum.update(distance_snapshot(end_ms + 20, (.45, 0., 0.), epoch=int(interruption == 'epoch')), target)
    expected = .45 if interruption in ('offboard', 'rewind', 'epoch') else .35
    assert minimum.minimum == pytest.approx(expected)
    assert minimum.sampled_minimum == pytest.approx(expected)
    assert minimum.skipped_gaps == int(interruption == 'gap')


def test_ros_overlay_transport_and_clean_shutdown(tmp_path, monkeypatch):
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    monkeypatch.setenv('ROS_DOMAIN_ID', '221')
    monkeypatch.setenv('FASTDDS_DEFAULT_PROFILES_FILE', str(SCRIPTS.parent/'config/camera_fastdds.xml'))
    c = camera()
    path = tmp_path/'camera.yaml'
    path.write_text(yaml.safe_dump(c.config))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('overlay_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    from gz.transport import Node as GzNode
    from gz.msgs.image_pb2 import Image as GzImage, RGB_INT8
    monkeypatch.setenv('GZ_PARTITION', 'overlay_test_' + str(os.getpid()))
    transport = GzNode()
    c.config['gz_image_topic'] = '/overlay_test/image'
    path.write_text(yaml.safe_dump(c.config))
    publisher = transport.advertise(c.config['gz_image_topic'], GzImage)
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    truth_publisher = node.create_publisher(TruthSnapshot, '/sim/truth/snapshot', 10)
    truth = TruthSnapshot()
    truth.header.stamp.sec, truth.header.stamp.nanosec = 12, 345
    truth.run_id = 'overlay-test'
    truth.custom_drone_valid = truth.target_point_valid = True
    truth.custom_drone.pose.orientation.w = 1.
    truth.target_point.pose.position.z = -10.
    received = []
    node.create_subscription(Image, '/sim/camera/up/image_fov', received.append, qos_profile_sensor_data)
    image = Image()
    image.header.frame_id = 'camera_up_optical'
    image.header.stamp.sec, image.header.stamp.nanosec = 12, 345
    image.width, image.height, image.step = c.width, c.height, c.width*3
    image.encoding = 'rgb8'
    image.data = bytes([80])*(image.step*image.height)
    with (tmp_path/'overlay.log').open('w') as log:
        process = subprocess.Popen([sys.executable, str(SCRIPTS/'camera_fov_overlay.py'),
                                    '--camera-config', str(path)], stdout=log, stderr=log)
        try:
            deadline = time.monotonic()+15
            while not received and process.poll() is None and time.monotonic() < deadline:
                source = GzImage()
                source.header.stamp.sec, source.header.stamp.nsec = 12, 345
                source.width, source.height, source.step = image.width, image.height, image.step
                source.pixel_format_type, source.data = RGB_INT8, bytes(image.data)
                truth_publisher.publish(truth)
                publisher.publish(source)
                executor.spin_once(timeout_sec=.1)
            assert received, (tmp_path/'overlay.log').read_text()
            result = received[-1]
            assert result.header == image.header
            assert (result.width, result.height, result.encoding, result.step, result.is_bigendian) == (
                image.width, image.height, image.encoding, image.step, image.is_bigendian)
            from camera_fov_overlay import target_marker
            assert bytes(result.data) == annotate(image, c, target_marker(truth, c, 'target_point'),
                                                  'Min center distance: --')
            assert not any(name == '/sim/camera/up/image_raw' for name, _ in node.get_topic_names_and_types())
            assert bytes(image.data) == bytes([80])*(image.step*image.height)
        finally:
            process.send_signal(signal.SIGINT) if process.poll() is None else None
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
        assert process.returncode == 0, (tmp_path/'overlay.log').read_text()


def test_video_changes_do_not_change_seeker_or_guidance():
    from sim_seeker import observation
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from algorithm_inputs import make_guidance as Guidance
    from algorithm_inputs import fixed_limits as load_limits

    config = camera().config
    wider = dict(config, video_fov=dict(horizontal_fov_deg=120., vertical_fov_deg=100.))
    seeker, other = CameraModel(config), CameraModel(wider)
    sight = (0., math.tan(math.radians(10.)), -1.)
    q = (1., 0., 0., 0.)
    assert CameraModel(config, view='video').project(sight, q)['visible']
    assert not seeker.project(sight, q)['visible']
    assert seeker.project(sight, q) == other.project(sight, q)
    assert rectangle(CameraModel(config, view='video')) != rectangle(CameraModel(wider, view='video'))

    snapshot = TruthSnapshot()
    snapshot.custom_drone_valid = snapshot.target_point_valid = True
    snapshot.custom_drone.pose.orientation.w = 1.
    for axis, value in zip('xyz', sight):
        setattr(snapshot.target_point.pose.position, axis, float(value))
    a, b = observation(snapshot, camera=seeker), observation(snapshot, camera=other)
    assert not a.valid and not b.valid
    assert a.reason == b.reason == 'OUTSIDE_IMAGE'
    assert math.isnan(a.q_beta) and math.isnan(b.q_alpha)

    distance = math.hypot(*sight)
    direction = tuple(v/distance for v in sight)
    assert seeker.project(direction, q) == other.project(direction, q)
    assert seeker.project_position(sight, q) == other.project_position(sight, q)
    assert not seeker.project(direction, q)['visible']



def test_seeker_changes_update_gate_and_box_but_not_video_intrinsics():
    config = camera().config
    wider = dict(config, seeker_fov=dict(horizontal_fov_deg=30., vertical_fov_deg=20.))
    sight, q = (0., math.tan(math.radians(10.)), -1.), (1., 0., 0., 0.)
    assert not CameraModel(config).project(sight, q)['visible']
    assert CameraModel(wider).project(sight, q)['visible']
    original = CameraModel(config, view='video')
    changed = CameraModel(wider, view='video')
    assert (original.fx, original.fy) == (changed.fx, changed.fy)
    assert original.project(sight, q) == changed.project(sight, q)
    assert rectangle(original) != rectangle(changed)


def test_sdf_and_camera_info_use_video_not_seeker(tmp_path):
    import xml.etree.ElementTree as ET
    from camera_up import prepare_camera, info_valid
    config = camera().config
    base = tmp_path/'session/models/custom_drone'
    base.mkdir(parents=True)
    (base/'model.sdf').write_text('<sdf><model><link name="base_link"/></model></sdf>')
    overlay, _, _ = prepare_camera(base/'model.sdf', tmp_path/'session', config)
    sdf = ET.parse(overlay/'custom_drone/model.sdf').find('.//camera')
    assert float(sdf.findtext('horizontal_fov')) == pytest.approx(math.pi/2)
    video, seeker = CameraModel(config, view='video'), CameraModel(config)
    assert float(sdf.findtext('lens/intrinsics/fx')) == pytest.approx(video.fx)
    assert video.fx != pytest.approx(seeker.fx)
    info = SimpleNamespace(width=video.width, height=video.height,
                           header=SimpleNamespace(frame_id=config['frame_id']),
                           distortion_model='plumb_bob', d=[0.]*5,
                           k=[video.fx, 0, 960, 0, video.fy, 540, 0, 0, 1],
                           p=[video.fx, 0, 960, 0, 0, video.fy, 540, 0, 0, 0, 1, 0],
                           r=[1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert info_valid(info, video)
    assert not info_valid(info, seeker)


@pytest.mark.parametrize('old_key', ['horizontal_fov', 'vertical_fov', 'horizontal_fov_deg',
                                     'vertical_fov_deg', 'fov_overlay'])
def test_old_fov_schema_requires_explicit_migration(old_key):
    with pytest.raises(ValueError, match='migrate camera FOV to video_fov and seeker_fov'):
        CameraModel(dict(camera().config, **{old_key: 1.}))


@pytest.mark.parametrize('field', ['video_fov', 'seeker_fov'])
def test_both_fovs_are_required(field):
    config = dict(camera().config)
    del config[field]
    with pytest.raises(ValueError, match=field):
        CameraModel(config)


def test_marker_optical_origin_and_video_gate():
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from camera_fov_overlay import target_marker
    from guidance_math import camera_axes
    for tilt in (0., 30.):
        c = CameraModel(dict(camera().config, tilt_deg=tilt, position_flu_m=[.3, -.2, .4]), view='video')
        snapshot = TruthSnapshot()
        snapshot.custom_drone_valid = snapshot.target_point_valid = True
        snapshot.custom_drone.pose.orientation.w = 1.
        axis = camera_axes(c.tilt)[0]
        for a, value, offset in zip('xyz', axis, c.lever_frd):
            setattr(snapshot.target_point.pose.position, a, value*10+offset)
        pixel, angles = target_marker(snapshot, c, 'target_point')
        assert pixel == pytest.approx((c.width/2, c.height/2))
        assert angles == pytest.approx((0., 0.), abs=1e-10)
    c = camera()
    snapshot.target_point.pose.position.x = 0.
    snapshot.target_point.pose.position.y = .5
    snapshot.target_point.pose.position.z = -1.
    marker = target_marker(snapshot, c, 'target_point')
    assert marker is not None and marker[1][0] < 0
    assert marker[0][0] > rectangle(c)[2]
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    output = np.frombuffer(annotate(msg, c, marker), np.uint8).reshape(c.height, c.width, 3)
    x, y = map(round, marker[0])
    assert tuple(output[y, x]) == (255, 0, 0)
    snapshot.target_point_valid = False
    assert target_marker(snapshot, c, 'target_point') is None


def test_matching_deadlines_reset_and_overload():
    from camera_fov_overlay import Matcher
    def sample(ns, run='a', epoch=0):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=ns)),
                               run_id=run, epoch=epoch)
    m = Matcher()
    image, truth = sample(50_000_000), sample(55_000_000)
    m.add_image(image, 0.)
    m.add_truth(truth)
    assert m.ready(.01) == [(image, truth)]
    m.add_image(sample(100_000_000), 1.)
    assert not m.ready(1.09)
    assert m.ready(1.101)[0][1] is None
    for i in range(3):
        m.add_image(sample(200_000_000+i), 2.)
    assert len(m.images) == 2 and m.images[0][0].header.stamp.nanosec == 200_000_001
    m.add_truth(sample(300_000_000, epoch=1))
    assert not m.images and len(m.truth) == 1
    m.add_image(sample(400_000_000), 3.)
    m.add_image(sample(1), 3.1)
    assert not m.truth and len(m.images) == 1


@pytest.mark.parametrize('changes', [dict(step=1), dict(data=b''), dict(width=1), dict(encoding='bgr8')])
def test_reject_malformed_images(changes):
    c = camera()
    args = dict(encoding='rgb8', width=c.width, height=c.height, step=c.width*3,
                data=bytes(c.width*c.height*3))
    args.update(changes)
    with pytest.raises(ValueError):
        annotate(SimpleNamespace(**args), c)


@pytest.mark.parametrize('relative,edge', [((0., 2., -1.), 'right'),
    ((0., -2., -1.), 'left'), ((-2., 0., -1.), 'top'),
    ((2., 0., -1.), 'bottom'), ((0., 1., 1.), 'right')])
def test_offscreen_angles_at_edge_without_cross(relative, edge, monkeypatch):
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from camera_fov_overlay import target_marker
    import camera_fov_overlay as overlay
    c = camera()
    snapshot = TruthSnapshot()
    snapshot.custom_drone_valid = snapshot.target_point_valid = True
    snapshot.custom_drone.pose.orientation.w = 1.
    for axis, value in zip('xyz', relative):
        setattr(snapshot.target_point.pose.position, axis, value)
    marker = target_marker(snapshot, c, 'target_point')
    assert marker is not None
    calls = []
    original = overlay.cv2.putText
    def capture(image, label, position, font, scale, color, thickness, kind):
        if label.startswith(('Az:', 'El:')):
            calls.append((label, position, scale))
        return original(image, label, position, font, scale, color, thickness, kind)
    monkeypatch.setattr(overlay.cv2, 'putText', capture)
    monkeypatch.setattr(overlay.cv2, 'drawMarker', lambda *args: pytest.fail('offscreen cross'))
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    annotate(msg, c, marker)
    assert len(calls) == 4
    az, el = calls[0], calls[2]
    assert el[1][1] > az[1][1]+20
    for label, (x, y), scale in calls:
        (w, h), baseline = overlay.cv2.getTextSize(label, overlay.cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        assert x >= 3 and y-h >= 3 and x+w < c.width and y+baseline < c.height
        assert scale == 1.
    x, y = az[1]
    assert {'right': x > c.width*.7, 'left': x < c.width*.1,
            'top': y < c.height*.1, 'bottom': y > c.height*.8}[edge]


@pytest.mark.parametrize('side,expected', [('inside',(0,255,0)), ('outside',(255,0,0))])
def test_target_color_uses_exact_seeker_boundary(side, expected, monkeypatch):
    import camera_fov_overlay as overlay
    c = camera()
    sx0, sy0, sx1, sy1 = rectangle(c)
    x = sx1-.001 if side == 'inside' else sx1
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    colors = []
    monkeypatch.setattr(overlay.cv2, 'drawMarker', lambda image, point, color, *a: colors.append(color))
    annotate(msg, c, ((x,c.height/2), (0.,0.)))
    assert colors == [expected]
