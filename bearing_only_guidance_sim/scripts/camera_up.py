"""Generate a session-local X500 overlay, preserving the upstream dynamics."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml


def load_camera_config(config_path):
    config = yaml.safe_load(Path(config_path).read_text())
    try:
        tilt = config['tilt_deg']
        if isinstance(tilt, bool) or not isinstance(tilt, (int, float)) or not math.isfinite(tilt):
            raise ValueError()
    except (KeyError, TypeError, ValueError):
        raise ValueError('camera tilt_deg must be a finite number in degrees') from None
    return config


def prepare_camera(px4_dir, run_dir, config_path):
    config = load_camera_config(config_path) if not isinstance(config_path, dict) else config_path
    source = Path(px4_dir) / 'Tools/simulation/gz/models/x500_base'
    tree = ET.parse(source / 'model.sdf')
    link = tree.getroot().find("model/link[@name='base_link']")
    if link is None or link.find("sensor[@name='camera_up']") is not None:
        raise RuntimeError('Expected upstream base_link without camera_up')
    # Gazebo cameras look along local +X, with image right=-Y and down=-Z.
    # Pitch tilt-90 degrees implements the shared C axes in FLU.
    sensor = ET.SubElement(link, 'sensor', name='camera_up', type='camera')
    def put(parent, tag, value):
        ET.SubElement(parent, tag).text = str(value)
    put(sensor, 'pose', f"0 0 {config['height_m']} 0 {math.radians(config['tilt_deg'])-math.pi/2} 0")
    put(sensor, 'always_on', 'true')
    put(sensor, 'update_rate', config['rate'])
    put(sensor, 'topic', config['gz_image_topic'])
    put(sensor, 'gz_frame_id', config['frame_id'])
    camera = ET.SubElement(sensor, 'camera')
    put(camera, 'horizontal_fov', config['horizontal_fov'])
    put(camera, 'camera_info_topic', config['gz_info_topic'])
    image = ET.SubElement(camera, 'image')
    for key in ('width', 'height'):
        put(image, key, config[key])
    put(image, 'format', 'R8G8B8')
    clip = ET.SubElement(camera, 'clip')
    for key in ('near', 'far'):
        put(clip, key, config[key])
    visual = ET.SubElement(link, 'visual', name='camera_up_housing')
    put(visual, 'pose', f"0 0 {config['height_m'] - .02} 0 0 0")
    geometry = ET.SubElement(visual, 'geometry')
    put(ET.SubElement(geometry, 'box'), 'size', '.035 .035 .025')
    material = ET.SubElement(visual, 'material')
    put(material, 'ambient', '.1 .1 .1 1')
    overlay = Path(run_dir) / 'camera_models'
    model = overlay / 'x500_base'
    model.mkdir(parents=True)
    tree.write(model / 'model.sdf', encoding='unicode', xml_declaration=True)
    # Relative mesh/material URIs continue to resolve inside the overlay model.
    for child in source.iterdir():
        if child.name != 'model.sdf':
            (model / child.name).symlink_to(child, target_is_directory=child.is_dir())
    bridge = []
    for suffix, ros_type, gz_type in [('image_raw', 'Image', 'Image'),
                                      ('camera_info', 'CameraInfo', 'CameraInfo')]:
        bridge.append(dict(ros_topic_name=f'/sim/camera/up/{suffix}',
                           gz_topic_name=config['gz_image_topic' if suffix == 'image_raw' else 'gz_info_topic'],
                           ros_type_name=f'sensor_msgs/msg/{ros_type}',
                           gz_type_name=f'gz.msgs.{gz_type}', direction='GZ_TO_ROS',
                           qos_profile='SENSOR_DATA'))
    bridge_path = Path(run_dir) / 'camera_bridge.yaml'
    bridge_path.write_text(yaml.safe_dump(bridge, sort_keys=False))
    (Path(run_dir) / 'camera.resolved.json').write_text(json.dumps(config, indent=2))
    return overlay, bridge_path, config


def image_valid(msg):
    return (msg.width == 640 and msg.height == 480 and msg.encoding == 'rgb8'
            and msg.step == 1920 and len(msg.data) == 921600
            and msg.header.frame_id == 'camera_up_optical')


def info_valid(msg):
    return (msg.width == 640 and msg.height == 480
            and msg.header.frame_id == 'camera_up_optical'
            and msg.distortion_model == 'plumb_bob' and len(msg.d) == 5
            and all(math.isfinite(x) for x in (*msg.k, *msg.r, *msg.p))
            and all(abs(x) < 1e-9 for x in msg.d)
            and abs(msg.k[0] - 320) < 1e-3 and abs(msg.k[4] - 320) < 1e-3
            and abs(msg.k[2] - 320) < 1e-3 and abs(msg.k[5] - 240) < 1e-3
            and all(abs(a-b) < 1e-3 for a, b in zip(msg.p,
                (320, 0, 320, 0, 0, 320, 240, 0, 0, 0, 1, 0)))
            and all(abs(a-b) < 1e-9 for a, b in zip(msg.r, (1, 0, 0, 0, 1, 0, 0, 0, 1))))


def camera_stream_stale(now, received, paused, resume_grace_until):
    """Wall-clock watchdog; pause suspends it and resume grants a full 2 seconds."""
    return (not paused and now >= resume_grace_until
            and (received is None or now - received > 2))
