"""Reference-box geometry, non-destructive RGB drawing, and ROS transport."""
import csv
import json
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
from camera_up import CameraModel, load_camera_config, seeker_image_topic
from camera_fov_overlay import (
    MinimumDistance, rectangle, annotate, pixel_angles, target_marker, map_pixel, seeker_preview,
    yolo_status_lines,
)
from yolo_preview import align_input_size, load_config as load_yolo_config, select_class


def camera():
    config = load_camera_config(ALGORITHM_CONFIG/'camera_up.yaml')
    config.update(seeker_width=640, seeker_height=360, video_width=1920, video_height=1080,
                  video_fov=dict(horizontal_fov_deg=90., vertical_fov_deg=90.),
                  tilt_deg=0., seeker_fov=dict(horizontal_fov_deg=13.2, vertical_fov_deg=7.4))
    return CameraModel(config, view='video')


def test_yolo_config_replacement_and_class_selection(tmp_path):
    model = tmp_path/'replacement.pt'
    model.touch()
    python = tmp_path/'venv-python'
    python.symlink_to(sys.executable)
    config = tmp_path/'yolo.yaml'
    config.write_text(yaml.safe_dump(dict(model=model.name, python=python.name,
                                          device=0, imgsz=None, confidence=.5,
                                          target_class='reference')))
    resolved_model, resolved_python, settings = load_yolo_config(config)
    assert (resolved_model, resolved_python) == (str(model), str(python))
    assert settings['imgsz'] is None
    names = {0: 'other', 2: 'reference'}
    assert select_class(names, settings['target_class']) == 2
    assert select_class(names, 0) == 0
    assert select_class({2: 'reference'}, None) == 2
    with pytest.raises(ValueError, match='target_class'):
        select_class(names, None)


@pytest.mark.parametrize('size,stride,expected', [
    ([1080, 1920], 32, [1088, 1920]),
    ([640, 640], 32, [640, 640]),
    ([650, 650], 64, [704, 704]),
])
def test_yolo_input_size_aligns_to_stride(size, stride, expected):
    assert align_input_size(size, stride) == expected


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


@pytest.mark.parametrize('north,east', [(0., 0.), (2., 0.), (0., 2.), (-2., -2.), (2., 3.)])
def test_preview_pixel_angles_match_truth(north, east):
    c = camera()
    snapshot = distance_snapshot(0, (0., 0., 0.), (north, east, -10.))
    snapshot.custom_drone.pose.orientation = SimpleNamespace(w=1., x=0., y=0., z=0.)
    pixel, angles = target_marker(snapshot, c, 'target_drone')
    seeker = CameraModel(c.config)
    assert pixel_angles(seeker.fx, seeker.fy, seeker.width/2, seeker.height/2,
                        *map_pixel(pixel, c, seeker)) == pytest.approx(angles, abs=1e-9)
    if pixel[0] > c.width/2:
        assert angles[0] < 0
    if pixel[1] < c.height/2:
        assert angles[1] > 0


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


def test_small_fov_labels_stay_outside_box_and_clear_of_status(monkeypatch):
    import camera_fov_overlay as overlay

    c = camera()
    c = CameraModel(dict(c.config, seeker_fov=dict(horizontal_fov_deg=1.2, vertical_fov_deg=0.8)),
                    view='video')
    x0, y0, x1, y1 = map(round, rectangle(c))
    bounds = {}

    def capture(_image, label, position, font, scale, _color, thickness, _kind):
        if thickness == 2:
            x, y = position
            (w, h), baseline = overlay.cv2.getTextSize(label, font, scale, thickness)
            bounds[label] = (x, y-h, x+w, y+baseline)

    monkeypatch.setattr(overlay.cv2, 'putText', capture)
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height, step=c.width*3,
                          data=bytes(c.width*c.height*3))
    annotate(msg, c, ((c.width/2, c.height/2), (0., 0.)))

    assert bounds['+0.6 deg'][2] < x0
    assert bounds['-0.6 deg'][0] > x1
    assert bounds['+0.4 deg'][3] < y0
    assert bounds['-0.4 deg'][1] > y1
    assert bounds['Az: 0.0 deg'][1] > bounds['-0.4 deg'][3]
    for left, top, right, bottom in bounds.values():
        assert 0 <= left < right < c.width and 0 <= top < bottom < c.height


def distance_snapshot(ms, own, goal=(0., 0., 0.), *, valid=True, epoch=0,
                      target='target_drone'):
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
    ('target_drone', (0., 0., 0.), (0., 0., 0.), 0.),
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
    target = 'target_drone'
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
        assert minimum.label() == 'Min center distance: 0.35 m (last)'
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


@pytest.mark.parametrize('preview', [False, True])
def test_ros_overlay_transport_and_clean_shutdown(tmp_path, monkeypatch, preview):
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
    seeker_publisher = transport.advertise(seeker_image_topic(c.config), GzImage) if preview else None
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    truth_publisher = node.create_publisher(TruthSnapshot, '/sim/truth/snapshot', 10)
    truth = TruthSnapshot()
    truth.header.stamp.sec, truth.header.stamp.nanosec = 12, 345
    truth.run_id = 'overlay-test'
    truth.custom_drone_valid = truth.target_drone_valid = True
    truth.custom_drone.pose.orientation.w = 1.
    truth.target_drone.pose.position.z = -10.
    received = []
    node.create_subscription(Image, '/sim/camera/up/image_fov', received.append, qos_profile_sensor_data)
    seeker_received = []
    node.create_subscription(Image, '/sim/camera/up/image_seeker', seeker_received.append,
                             qos_profile_sensor_data)
    image = Image()
    image.header.frame_id = 'camera_up_optical'
    image.header.stamp.sec, image.header.stamp.nanosec = 12, 345
    image.width, image.height, image.step = c.width, c.height, c.width*3
    image.encoding = 'rgb8'
    image.data = bytes([80])*(image.step*image.height)
    seeker_model = CameraModel(c.config)
    expected_delta = math.degrees(math.atan2(-15/seeker_model.fx, 1.))
    narrow = GzImage()
    narrow.header.stamp.sec, narrow.header.stamp.nsec = 12, 345
    narrow.width, narrow.height, narrow.step = seeker_model.width, seeker_model.height, seeker_model.width*3
    narrow.pixel_format_type, narrow.data = RGB_INT8, bytes([70])*(narrow.step*narrow.height)
    args = []
    if preview:
        interpreter = tmp_path/'fake_interpreter'
        interpreter.write_text(f'#!{sys.executable}\n' + '''
import socket
import struct
import sys

with socket.socket(fileno=int(sys.argv[3])) as sock, sock.makefile('rb') as reader:
    sock.sendall(b'{"ready":{"gpu":"test","class_name":"reference"}}\\n')
    result = b'{"box":[170,100,500,270,0.9]}\\n'
    while header := reader.read(12):
        width, height, stride = struct.unpack('!III', header)
        assert (width, height, stride) == (640, 360, 1920)
        raw = reader.read(height*stride)
        if len(raw) != height*stride:
            break
        assert raw[0] == 70
        sock.sendall(result)
        result = b'{"box":null}\\n'
''')
        interpreter.chmod(0o755)
        model = tmp_path/'model.pt'
        model.write_bytes(b'test')
        args = ['--yolo-python', str(interpreter), '--yolo-model', str(model),
                '--yolo-settings', '{"device":0,"imgsz":640,"conf":0.5,"target_class":null}',
                '--yolo-output', str(tmp_path)]
    with (tmp_path/'overlay.log').open('w') as log:
        process = subprocess.Popen([sys.executable, str(SCRIPTS/'camera_fov_overlay.py'),
                                    '--camera-config', str(path), *args], stdout=log, stderr=log)
        try:
            discovery_deadline = time.monotonic()+5
            while not truth_publisher.get_subscription_count() and time.monotonic() < discovery_deadline:
                executor.spin_once(timeout_sec=.05)
            assert truth_publisher.get_subscription_count(), (tmp_path/'overlay.log').read_text()
            # Send truth before the first camera frame so discovery cannot consume its match window.
            for _ in range(4):
                truth_publisher.publish(truth)
                executor.spin_once(timeout_sec=.05)
            deadline = time.monotonic()+15
            while (not received or (preview and not seeker_received)) and process.poll() is None and time.monotonic() < deadline:
                source = GzImage()
                source.header.stamp.sec, source.header.stamp.nsec = 12, 345
                source.width, source.height, source.step = image.width, image.height, image.step
                source.pixel_format_type, source.data = RGB_INT8, bytes(image.data)
                truth_publisher.publish(truth)
                if seeker_publisher:
                    seeker_publisher.publish(narrow)
                publisher.publish(source)
                executor.spin_once(timeout_sec=.1)
            assert received, (tmp_path/'overlay.log').read_text()
            result = received[-1]
            assert result.header == image.header
            assert (result.width, result.height, result.encoding, result.step, result.is_bigendian) == (
                image.width, image.height, image.encoding, image.step, image.is_bigendian)
            from camera_fov_overlay import target_marker
            if preview:
                assert seeker_received
                seeker_frame = seeker_received[-1]
                assert seeker_frame.header == result.header
                assert (seeker_frame.width, seeker_frame.height, seeker_frame.step,
                        seeker_frame.encoding) == (640, 360, 1920, 'rgb8')
                bottom_corner = 270*seeker_frame.step + 170*3
                assert bytes(seeker_frame.data[bottom_corner:bottom_corner+3]) == bytes((70, 205, 255))
                with (tmp_path/'yolo_angles.csv').open() as csv_file:
                    row = next(csv.DictReader(csv_file))
                assert row['reason'] == 'matched'
                assert row['truth_minus_image_ns'] == '0'
                assert float(row['socket_send_ms']) >= 0.
                assert 0. <= float(row['receive_to_submit_ms']) <= float(row['receive_to_result_ms'])
                assert float(row['yolo_u_px']) == pytest.approx(c.width/2+15*c.fx/seeker_model.fx)
                assert float(row['delta_az_deg']) == pytest.approx(expected_delta)
                wide_x, wide_y = map(round, map_pixel((170, 100), seeker_model, c))
                offset = wide_y*image.step + wide_x*3
                assert bytes(result.data[offset:offset+3]) == bytes((70, 205, 255))
                following_stamp = 20_000_345
                source.header.stamp.nsec = narrow.header.stamp.nsec = following_stamp
                truth.header.stamp.nanosec = following_stamp
                deadline = time.monotonic()+5
                while (seeker_received[-1].header.stamp.nanosec != following_stamp
                       and time.monotonic() < deadline):
                    truth_publisher.publish(truth)
                    seeker_publisher.publish(narrow)
                    publisher.publish(source)
                    executor.spin_once(timeout_sec=.1)
                assert seeker_received[-1].header.stamp.nanosec == following_stamp
                az, el = pixel_angles(seeker_model.fx, seeker_model.fy, 320, 180, 335, 185)
                truth_pixel, truth_angles = target_marker(truth, c, 'target_drone')
                labels = ('YOLO: reference conf 0.90 (last)',
                          f'dAz: {az-truth_angles[0]:+.2f} deg (last)',
                          f'dEl: {el-truth_angles[1]:+.2f} deg (last)')
                expected = seeker_preview(narrow.data, seeker_model, None,
                                          map_pixel(truth_pixel, c, seeker_model), truth_angles,
                                          'Min center distance: --', labels)
                assert bytes(seeker_received[-1].data) == expected
            else:
                assert bytes(result.data) == annotate(image, c, target_marker(truth, c, 'target_drone'),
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
        if preview:
            summary = json.loads((tmp_path/'yolo_summary.json').read_text())
            assert summary['paired_frames'] == 1
            assert summary['az_abs_p95_deg'] == pytest.approx(abs(expected_delta))
            with (tmp_path/'yolo_angles.csv').open() as source:
                _, missed = csv.DictReader(source)
            assert missed['reason'] == 'no_detection' and not missed['confidence']
            assert not missed['delta_az_deg'] and not missed['delta_el_deg']


def test_video_changes_do_not_change_seeker():
    from sim_seeker import observation
    from bearing_only_guidance_msgs.msg import TruthSnapshot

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
    snapshot.custom_drone_valid = snapshot.target_drone_valid = True
    snapshot.custom_drone.pose.orientation.w = 1.
    for axis, value in zip('xyz', sight):
        setattr(snapshot.target_drone.pose.position, axis, float(value))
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
    overlay, _, _ = prepare_camera(base/'model.sdf', tmp_path/'session', config, native_seeker=True)
    root = ET.parse(overlay/'custom_drone/model.sdf')
    sdf = root.find(".//sensor[@name='camera_up']/camera")
    narrow = root.find(".//sensor[@name='camera_seeker']/camera")
    assert float(sdf.findtext('horizontal_fov')) == pytest.approx(math.pi/2)
    video, seeker = CameraModel(config, view='video'), CameraModel(config)
    assert (int(narrow.findtext('image/width')), int(narrow.findtext('image/height'))) == (640,360)
    assert float(narrow.findtext('lens/intrinsics/fx')) == pytest.approx(seeker.fx)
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
        snapshot.custom_drone_valid = snapshot.target_drone_valid = True
        snapshot.custom_drone.pose.orientation.w = 1.
        axis = camera_axes(c.tilt)[0]
        for a, value, offset in zip('xyz', axis, c.lever_frd):
            setattr(snapshot.target_drone.pose.position, a, value*10+offset)
        pixel, angles = target_marker(snapshot, c, 'target_drone')
        assert pixel == pytest.approx((c.width/2, c.height/2))
        assert angles == pytest.approx((0., 0.), abs=1e-10)
    c = camera()
    snapshot.target_drone.pose.position.x = 0.
    snapshot.target_drone.pose.position.y = .5
    snapshot.target_drone.pose.position.z = -1.
    marker = target_marker(snapshot, c, 'target_drone')
    assert marker is not None and marker[1][0] < 0
    assert marker[0][0] > rectangle(c)[2]
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    output = np.frombuffer(annotate(msg, c, marker), np.uint8).reshape(c.height, c.width, 3)
    x, y = map(round, marker[0])
    assert tuple(output[y, x]) == (255, 0, 0)
    snapshot.target_drone_valid = False
    assert target_marker(snapshot, c, 'target_drone') is None



@pytest.mark.parametrize('padding', [0, 2])
def test_seeker_frame_packs_gazebo_rows(padding):
    from camera_fov_overlay import SeekerFrame

    pixels = b'abcdef'
    source = SimpleNamespace(width=1, height=2, step=3+padding,
                            data=pixels[:3]+b'x'*padding+pixels[3:]+b'x'*padding,
                            header=SimpleNamespace(stamp=SimpleNamespace(sec=3, nsec=4)))
    model = SimpleNamespace(width=1, height=2)
    frame = SeekerFrame.from_gazebo(source, model, 123)
    assert frame.rgb == pixels and frame.stamp == 3_000_000_004 and frame.received_ns == 123
    if not padding:
        assert frame.rgb is source.data
    source.data = source.data[:-1]
    with pytest.raises(ValueError, match='stride'):
        SeekerFrame.from_gazebo(source, model, 123)


def test_matching_deadlines_reset_and_overload():
    from camera_fov_overlay import Matcher
    def sample(ns, run='a', epoch=0):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=ns)),
                               run_id=run, epoch=epoch)
    m = Matcher()
    image, truth = sample(50_000_000), sample(55_000_000)
    m.add_image(image, 0.)
    m.add_truth(truth)
    assert m.ready(.01) == [(image, truth, None)]
    m.add_image(sample(100_000_000), 1.)
    assert not m.ready(1.09)
    assert m.ready(1.101)[0][1] is None
    for i in range(m.images.maxlen + 1):
        m.add_image(sample(200_000_000+i), 2.)
    assert len(m.images) == m.images.maxlen and m.images[0][0].header.stamp.nanosec == 200_000_001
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
def test_offscreen_angles_and_red_cross_follow_image_edge(relative, edge, monkeypatch):
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from camera_fov_overlay import target_marker
    import camera_fov_overlay as overlay
    c = camera()
    snapshot = TruthSnapshot()
    snapshot.custom_drone_valid = snapshot.target_drone_valid = True
    snapshot.custom_drone.pose.orientation.w = 1.
    for axis, value in zip('xyz', relative):
        setattr(snapshot.target_drone.pose.position, axis, value)
    marker = target_marker(snapshot, c, 'target_drone')
    assert marker is not None
    calls = []
    original = overlay.cv2.putText
    def capture(image, label, position, font, scale, color, thickness, kind):
        if label.startswith(('Az:', 'El:')):
            calls.append((label, position, scale))
        return original(image, label, position, font, scale, color, thickness, kind)
    monkeypatch.setattr(overlay.cv2, 'putText', capture)
    crosses = []
    monkeypatch.setattr(overlay, 'draw_target_cross', lambda _, point, color: crosses.append((point, color)))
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
    narrow = CameraModel(c.config)
    point, angles = marker
    narrow_point = map_pixel(point, c, narrow) if point is not None else None
    seeker_preview(bytes(narrow.width*narrow.height*3), narrow, None, narrow_point, angles, None, ())
    assert len(crosses) == 2
    for view, ((x, y), color) in zip((c, narrow), crosses):
        assert color == (255, 0, 0)
        assert {'right': x == view.width-8, 'left': x == 8,
                'top': y == 8, 'bottom': y == view.height-8}[edge]


@pytest.mark.parametrize('state,expected', [
    ('unseen', ('YOLO: --', 'dAz: --', 'dEl: --')),
    ('current', ('YOLO: reference conf 0.93', 'dAz: -0.20 deg', 'dEl: +0.60 deg')),
    ('last', ('YOLO: reference conf 0.93 (last)', 'dAz: -0.20 deg (last)', 'dEl: +0.60 deg (last)')),
])
def test_yolo_status_order_color_and_position_across_streams(monkeypatch, state, expected):
    import camera_fov_overlay as overlay
    calls = []

    def capture(_image, label, position, _font, scale, color, thickness, _kind):
        if thickness == 2 and ':' in label:
            calls.append((label, position, scale, color))

    monkeypatch.setattr(overlay.cv2, 'putText', capture)
    camera_model = camera()
    width, height = camera_model.width, camera_model.height
    rgb = bytes(width*height*3)
    message = SimpleNamespace(encoding='rgb8', width=width, height=height, step=width*3, data=rgb)
    angles = (2., -3.)
    distance = 'Min center distance: 5.20 m (last)'
    detected = state == 'current'
    detection = None if state == 'unseen' else 'reference conf 0.93'
    delta = None if state == 'unseen' else (-.2, .6)
    labels = yolo_status_lines(detection, delta, detected=detected, matched=detected)
    assert labels == expected
    box = (900, 480, 980, 550, .93) if detected else None
    center = (width/2, height/2)
    annotate(message, camera_model, (center, angles), distance, box=box, preview_labels=labels)
    wide = calls[:]
    calls.clear()
    seeker_model = CameraModel(dict(camera_model.config, seeker_width=width, seeker_height=height))
    seeker_preview(rgb, seeker_model, box, center, angles, distance, labels)
    for block in (wide, calls):
        assert [label.split(':')[0] for label, *_ in block] == [
            'Az', 'El', 'Min center distance', 'YOLO', 'dAz', 'dEl'
        ]
        assert len({position[0] for _, position, _, _ in block}) == 1
        assert [position[1] for _, position, _, _ in block] == sorted(position[1] for _, position, _, _ in block)
        assert all(scale == 1. for _, _, scale, _ in block)
        assert [row[3] for row in block[3:]] == [(0, 255, 0) if detected else (70, 205, 255)]*3
    assert calls[0][1] == (width//2+15, height//2-10)
    calls.clear()
    seeker_preview(rgb, seeker_model, box, (width*2, height/2), angles, distance, labels)
    assert calls[0][1][0] > width//2+15


@pytest.mark.parametrize('side,expected', [('inside',(0,255,0)), ('outside',(255,0,0))])
def test_target_color_uses_exact_seeker_boundary(side, expected, monkeypatch):
    import camera_fov_overlay as overlay
    c = camera()
    sx0, sy0, sx1, sy1 = rectangle(c)
    x = sx1-.001 if side == 'inside' else sx1
    msg = SimpleNamespace(encoding='rgb8', width=c.width, height=c.height,
                          step=c.width*3, data=bytes(c.width*c.height*3))
    colors = []
    monkeypatch.setattr(overlay, 'draw_target_cross', lambda image, point, color: colors.append(color))
    annotate(msg, c, ((x,c.height/2), (0.,0.)))
    assert colors == [expected]


def test_target_cross_reaches_all_four_image_edges():
    from camera_fov_overlay import draw_target_cross

    pixels = np.full((48, 64, 3), 80, dtype=np.uint8)
    color = (0, 255, 0)
    x, y = 12, 34
    draw_target_cross(pixels, (x, y), color)
    assert np.all(pixels[y, :] == color)
    assert np.all(pixels[:, x] == color)
    assert tuple(pixels[y-1, x-1]) == (80, 80, 80)


def test_preview_worker_restarts_after_transport_timeout(tmp_path):
    import queue
    from yolo_preview import Predictor, PreviewWorker

    states = queue.Queue()
    interpreter = tmp_path/'fake_interpreter'
    interpreter.write_text(f'#!{sys.executable}\n' + """
from pathlib import Path
import socket
import sys
import time

marker = Path(sys.argv[4])
first = not marker.exists()
marker.touch()
with socket.socket(fileno=int(sys.argv[3])) as sock, sock.makefile('rb') as reader:
    sock.sendall(b'{"ready":{"class_name":"reference"}}\\n')
    if len(reader.read(12)) == 12 and len(reader.read(3)) == 3:
        if first:
            time.sleep(10)
        else:
            sock.sendall(b'{"box":[1,2,3,4,0.75]}\\n')
""")
    interpreter.chmod(0o755)
    worker = PreviewWorker(
        lambda stop: Predictor(str(interpreter), str(tmp_path/'started'), 1, 1, {}, stop),
        lambda state, **details: states.put(state),
    )
    try:
        assert states.get(timeout=5) == 'ready'
        worker.submit((1, 10), (b'RGB', 1, 1))
        assert states.get(timeout=5) == 'recovering'
        assert states.get(timeout=5) == 'ready'
        worker.submit((1, 20), (b'RGB', 1, 1))
        deadline = time.monotonic() + 2
        results = []
        while len(results) < 2 and time.monotonic() < deadline:
            results.extend(worker.take_results())
            time.sleep(.005)
        assert [result[0] for result in results] == [(1, 10), (1, 20)]
        assert 'timed out' in results[0][3]
        assert results[1][1] == [1, 2, 3, 4, .75]
        assert worker.counts['communication_errors'] == 1
    finally:
        worker.close()
    assert not worker.thread.is_alive()


def test_preview_worker_reports_restart_exhaustion():
    import queue
    from yolo_preview import PreviewWorker

    states = queue.Queue()

    def unavailable(stop):
        raise RuntimeError('worker startup failed')

    worker = PreviewWorker(unavailable, lambda state, **details: states.put(state))
    try:
        assert [states.get(timeout=5) for _ in range(4)] == [
            'recovering', 'recovering', 'recovering', 'failed',
        ]
    finally:
        worker.close()
