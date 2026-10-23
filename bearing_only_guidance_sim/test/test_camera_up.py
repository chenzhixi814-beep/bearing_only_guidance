"""Protect the upstream dynamics and the body-fixed camera axis contract."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from camera_up import prepare_camera, camera_stream_stale
from guidance_math import rotate

PACKAGE = Path(__file__).resolve().parents[1]


def test_overlay_preserves_original_model(tmp_path):
    source = tmp_path / 'px4/Tools/simulation/gz/models/x500_base'
    source.mkdir(parents=True)
    original = '<sdf version="1.9"><model name="x500_base"><link name="base_link"><inertial><mass>2</mass></inertial><sensor name="imu" type="imu"/></link><joint name="rotor" type="revolute"/></model></sdf>'
    (source / 'model.sdf').write_text(original)
    (source / 'meshes').mkdir()
    overlay, bridge_path, config = prepare_camera(tmp_path / 'px4', tmp_path / 'session', PACKAGE / 'config/camera_up.yaml')
    root = ET.parse(overlay / 'x500_base/model.sdf').getroot()
    link = root.find('model/link')
    sensor = link.find("sensor[@name='camera_up']")
    assert sensor.findtext('pose').split()[:3] == ['0', '0', '0.15']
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
    link.remove(link.find("visual[@name='camera_up_housing']"))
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


def test_camera_layout_preserves_existing_pages():
    layout_dir = PACKAGE.parent / 'plotjuggler'
    old = ET.parse(layout_dir / 'IMU_Data.pj4.xml').getroot()
    new = ET.parse(layout_dir / 'IMU_Data_camera_up.pj4.xml').getroot()
    tab = new.find("tabbed_widget/Tab[@tab_name='camera_up']")
    assert tab is not None
    layer = tab.find('.//scene2d/layer')
    assert layer.get('topic_name') == '/sim/camera/up/image_raw'
    assert int(layer.get('dataset_id')) > 0
    assert layer.get('object_type') == 'kImage'
    assert tab.find('Container/DockSplitter').get('orientation') == '-'
    # PJ saves live axis ranges and viewport state. Verify functional bindings,
    # allowing the user to save a different view without breaking this test.
    for original_tab in old.findall('tabbed_widget/Tab'):
        saved_tab = new.find(f"tabbed_widget/Tab[@tab_name='{original_tab.get('tab_name')}']")
        assert saved_tab is not None
        def bindings(element):
            return sorted((c.get('topic'), c.get('field')) for c in element.findall('.//curve'))
        assert bindings(original_tab) == bindings(saved_tab)
    assert {t.get('id') for t in old.findall('data_processors/transform')} == {
        t.get('id') for t in new.findall('data_processors/transform')}


def test_camera_dds_profile_has_room_for_multiple_rgb_frames():
    namespace = {'dds': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    root = ET.parse(PACKAGE / 'config/camera_fastdds.xml').getroot()
    descriptors = root.findall('dds:transport_descriptors/dds:transport_descriptor', namespace)
    shm = next(d for d in descriptors if d.findtext('dds:type', namespaces=namespace) == 'SHM')
    assert int(shm.findtext('dds:segment_size', namespaces=namespace)) == 64*1024*1024
    assert any(d.findtext('dds:type', namespaces=namespace) == 'UDPv4' for d in descriptors)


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
    config = yaml.safe_load((PACKAGE / 'config/camera_up.yaml').read_text())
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
