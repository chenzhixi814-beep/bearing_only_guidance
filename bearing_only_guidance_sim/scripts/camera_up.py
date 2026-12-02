"""Generate a session-local X500 overlay, preserving the upstream dynamics."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml


def load_camera_config(config_path):
    config = yaml.safe_load(Path(config_path).read_text())
    validate_camera_config(config)
    return config


def validate_camera_config(config):
    if not isinstance(config, dict):
        raise ValueError('camera configuration must be a mapping')
    tilt = config.get('tilt_deg')
    if isinstance(tilt, bool) or not isinstance(tilt, (int, float)) or not math.isfinite(tilt):
        raise ValueError('camera tilt_deg must be a finite number in degrees')
    for view in ('seeker', 'video'):
        for axis in ('width', 'height'):
            key = f'{view}_{axis}'
            value = config.get(key, config.get(axis))
            if type(value) is not int or value <= 0:
                raise ValueError(f'camera {key} must be a positive integer')
    if any(key in config for key in ('horizontal_fov', 'vertical_fov',
                                      'horizontal_fov_deg', 'vertical_fov_deg', 'fov_overlay')):
        raise ValueError('migrate camera FOV to video_fov and seeker_fov, each with horizontal_fov_deg / vertical_fov_deg')
    for view in ('video_fov', 'seeker_fov'):
        fov = config.get(view)
        if not isinstance(fov, dict) or set(fov) != {'horizontal_fov_deg', 'vertical_fov_deg'}:
            raise ValueError(f'{view} requires horizontal_fov_deg and vertical_fov_deg')
        for key, value in fov.items():
            if type(value) not in (int, float) or not 0 < value < 180:
                raise ValueError(f'{view}.{key} must be in (0, 180) degrees')
    for key in ('horizontal_fov_deg', 'vertical_fov_deg'):
        if config['seeker_fov'][key] > config['video_fov'][key]:
            raise ValueError(f'seeker_fov.{key} must fit inside video_fov for the full reference box')
    for key in ('margin_x', 'margin_y'):
        value = config.get(key)
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not 0 <= value < .5:
            raise ValueError(f'camera {key} must be in [0, 0.5)')
    for key in ('rate', 'near', 'far'):
        value = config.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'camera {key} must be finite and positive')
    if config['far'] <= config['near']:
        raise ValueError('camera far must exceed near')
    for key in ('frame_id', 'gz_image_topic', 'gz_info_topic'):
        if not isinstance(config.get(key), str) or not config[key].strip():
            raise ValueError(f'camera {key} must be a nonempty string')
    if 'height_m' in config:
        raise ValueError('height_m was removed; migrate to position_flu_m: [x, y, z] in metres')
    for key in ('position_flu_m', 'body_com_flu_m'):
        value = config.get(key, [0., 0., 0.] if key == 'body_com_flu_m' else None)
        if (not isinstance(value, (list, tuple)) or len(value) != 3
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
            raise ValueError(f'camera {key} must contain three finite numbers')


class CameraModel:
    """Pinhole geometry; angle-sensor view by default, video explicitly for image consumers."""
    def __init__(self, config, *, view='seeker'):
        validate_camera_config(config)
        if view not in ('video', 'seeker'):
            raise ValueError("camera view must be 'video' or 'seeker'")
        self.view = view
        self.config = dict(config)
        fov = config[view + '_fov']
        com = config.get('body_com_flu_m', (0., 0., 0.))
        flu = tuple(p-c for p, c in zip(config['position_flu_m'], com))
        self.lever_frd = (flu[0], -flu[1], -flu[2])
        self.width = config.get(f'{view}_width', config.get('width'))
        self.height = config.get(f'{view}_height', config.get('height'))
        self.tilt = math.radians(config['tilt_deg'])
        if not math.isfinite(self.tilt):
            raise ValueError('camera tilt must be finite')
        self.fx = self.width / (2 * math.tan(math.radians(fov['horizontal_fov_deg'])/2))
        self.vertical_fov = math.radians(fov['vertical_fov_deg'])
        self.fy = self.height / (2 * math.tan(self.vertical_fov/2))
        self.mx, self.my = config['margin_x']*self.width, config['margin_y']*self.height

    def relative_from_com(self, relative, q):
        """Translate a metric COM-to-target vector to the optical origin (world NED)."""
        from guidance_math import rotate
        offset = rotate(q, self.lever_frd)
        return tuple(v-r for v, r in zip(relative, offset))

    def project_position(self, relative, q):
        """Project a metric COM-relative position; candidate attitudes move the origin."""
        return self.project(self.relative_from_com(relative, q), q)

    def coordinates(self, relative, q):
        from guidance_math import rotate, unit, camera_axes
        w, x, y, z = unit(q)
        body = rotate((w, -x, -y, -z), unit(relative))
        return tuple(sum(a*b for a, b in zip(axis, body)) for axis in camera_axes(self.tilt))

    def project(self, relative, q):
        """Project an optical-origin direction; never apply translation to bearings."""
        depth, up, right = self.coordinates(relative, q)
        if depth <= 0:
            return dict(depth=depth, pixel=None, visible=False, margin_ok=False, margin_px=None)
        x, y = self.width/2+self.fx*right/depth, self.height/2-self.fy*up/depth
        # Snap only floating-point roundoff at exact pixel/margin boundaries.
        def snap(value, edges):
            return next((edge for edge in edges if abs(value-edge) < 1e-9), value)
        x, y = snap(x, (0., self.width)), snap(y, (0., self.height))
        margins = tuple(snap(v, (0.,)) for v in
                        (x-self.mx, self.width-self.mx-x, y-self.my, self.height-self.my-y))
        return dict(depth=depth, pixel=(x, y), visible=0 <= x < self.width and 0 <= y < self.height,
                    margin_ok=min(margins) >= 0, margin_px=margins)


def default_camera(*, view='seeker'):
    """Angle-sensor view by default; image consumers must explicitly select video."""
    return CameraModel(load_camera_config(Path(__file__).resolve().parents[1]/'config/camera_up.yaml'), view=view)

def seeker_image_topic(config):
    return config['gz_image_topic']+'/seeker'


def prepare_camera(model_path, run_dir, config_path, *, native_seeker=False):
    Path(run_dir).mkdir(parents=True, exist_ok=True)
    config = load_camera_config(config_path) if not isinstance(config_path, dict) else config_path
    validate_camera_config(config)
    tree = ET.parse(model_path)
    link = tree.getroot().find("model/link[@name='base_link']")
    if link is None:
        raise RuntimeError('Expected base_link')
    for name in ('camera_up', 'camera_seeker'):
        previous = link.find(f"sensor[@name='{name}']")
        if previous is not None:
            link.remove(previous)
    add_camera_sensor(link, config, 'video', 'camera_up', config['gz_image_topic'], config['gz_info_topic'])
    if native_seeker:
        topic = seeker_image_topic(config)
        add_camera_sensor(link, config, 'seeker', 'camera_seeker', topic, topic+'/camera_info')
    overlay = Path(model_path).parent.parent
    tree.write(model_path, encoding='unicode', xml_declaration=True)
    bridge_path = Path(run_dir) / 'camera_bridge.yaml'
    bridge_path.write_text(yaml.safe_dump([dict(
        ros_topic_name='/sim/camera/up/camera_info', gz_topic_name=config['gz_info_topic'],
        ros_type_name='sensor_msgs/msg/CameraInfo', gz_type_name='gz.msgs.CameraInfo',
        direction='GZ_TO_ROS', qos_profile='SENSOR_DATA')], sort_keys=False))
    (Path(run_dir) / 'camera.resolved.json').write_text(json.dumps(config, indent=2))
    return overlay, bridge_path, config


def add_camera_sensor(link, config, view, name, image_topic, info_topic):
    # Gazebo cameras look along local +X, with image right=-Y and down=-Z.
    # Pitch tilt-90 degrees implements the shared C axes in FLU.
    sensor = ET.SubElement(link, 'sensor', name=name, type='camera')
    def put(parent, tag, value):
        ET.SubElement(parent, tag).text = str(value)
    put(sensor, 'pose', f"{' '.join(map(str, config['position_flu_m']))} 0 {math.radians(config['tilt_deg'])-math.pi/2} 0")
    put(sensor, 'always_on', 'true')
    put(sensor, 'update_rate', config['rate'])
    put(sensor, 'topic', image_topic)
    put(sensor, 'gz_frame_id', config['frame_id'])
    camera = ET.SubElement(sensor, 'camera')
    put(camera, 'horizontal_fov', math.radians(config[view+'_fov']['horizontal_fov_deg']))
    put(camera, 'camera_info_topic', info_topic)
    intrinsics = CameraModel(config, view=view)
    lens = ET.SubElement(camera, 'lens')
    put(lens, 'type', 'gnomonical')
    matrix = ET.SubElement(lens, 'intrinsics')
    for key, value in dict(fx=intrinsics.fx, fy=intrinsics.fy,
                           cx=intrinsics.width/2, cy=intrinsics.height/2, s=0.).items():
        put(matrix, key, value)
    projection = ET.SubElement(lens, 'projection')
    for key, value in dict(p_fx=intrinsics.fx, p_fy=intrinsics.fy,
                           p_cx=intrinsics.width/2, p_cy=intrinsics.height/2, tx=0., ty=0.).items():
        put(projection, key, value)
    image = ET.SubElement(camera, 'image')
    for key in ('width', 'height'):
        put(image, key, getattr(intrinsics, key))
    put(image, 'format', 'R8G8B8')
    clip = ET.SubElement(camera, 'clip')
    for key in ('near', 'far'):
        put(clip, key, config[key])


def image_valid(msg, camera=None):
    camera = camera or default_camera(view='video')
    return (msg.width == camera.width and msg.height == camera.height and msg.encoding == 'rgb8'
            and msg.step == camera.width*3 and len(msg.data) == camera.width*camera.height*3
            and msg.header.frame_id == camera.config['frame_id'])


def info_valid(msg, camera=None):
    camera = camera or default_camera(view='video')
    fx, fy, cx, cy = camera.fx, camera.fy, camera.width/2, camera.height/2
    k = (fx, 0, cx, 0, fy, cy, 0, 0, 1)
    p = (fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0)
    return (msg.width == camera.width and msg.height == camera.height
            and msg.header.frame_id == camera.config['frame_id']
            and msg.distortion_model == 'plumb_bob' and len(msg.d) == 5
            and all(math.isfinite(x) for x in (*msg.k, *msg.r, *msg.p, *msg.d))
            and all(abs(x) < 1e-9 for x in msg.d)
            and len(msg.k) == 9 and len(msg.r) == 9 and len(msg.p) == 12
            and all(abs(a-b) < 1e-3 for a, b in zip(msg.k, k))
            and all(abs(a-b) < 1e-3 for a, b in zip(msg.p, p))
            and all(abs(a-b) < 1e-9 for a, b in zip(msg.r, (1, 0, 0, 0, 1, 0, 0, 0, 1))))


def camera_stream_stale(now, received, paused, resume_grace_until):
    """Wall-clock watchdog; pause suspends it and resume grants a full 2 seconds."""
    return (not paused and now >= resume_grace_until
            and (received is None or now - received > 2))


def resolve_camera_geometry(config, base_sdf):
    """Resolve the truth body's COM from the final base_link, in FLU metres."""
    link = ET.parse(base_sdf).find(".//link[@name='base_link']")
    if link is None:
        raise ValueError('final model has no base_link')
    pose = link.find('inertial/pose')
    if pose is not None and pose.get('relative_to', '') not in ('', 'base_link'):
        raise ValueError('body inertial pose must be relative to base_link')
    values = list(map(float, (pose.text if pose is not None else '0 0 0 0 0 0').split()))
    result = dict(config, body_com_flu_m=values[:3])
    validate_camera_config(result)
    return result
