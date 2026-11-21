"""Apply confirmed CAD properties to a session-local self-contained model, in FLU.

Rotor mass/inertia remain inherited approximations. Total mass/COM are exact;
CAD central inertia is used for the body as explicitly authorized by the user.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml


def put(parent, tag, value):
    element = parent.find(tag)
    if element is None:
        element = ET.SubElement(parent, tag)
    element.text = str(value)
    return element


def apply_airframe(model_path, config_path):
    config = yaml.safe_load(Path(config_path).read_text())
    if isinstance(config, dict) and 'airframe' in config:
        config = config['airframe']
    expected = {'mass_kg', 'com_cad_m', 'inertia_cad_kg_m2', 'rotor_plane_cad_z_m',
                'opposite_rotor_distance_m', 'contact_radius_m', 'contact_length_m',
                'rotor_mass_kg', 'rotor_inertia_kg_m2', 'motor_time_constant_up_s',
                'motor_time_constant_down_s', 'max_rot_velocity_rad_s', 'rotor_velocity_slowdown'}
    optional = {'visual_mesh', 'visual_scale', 'visual_pose', 'contact_support_size_m'}
    if not isinstance(config, dict) or not expected <= set(config) or set(config)-expected-optional:
        raise ValueError('invalid custom airframe fields')
    mass = config['mass_kg']
    com = np.asarray(config['com_cad_m'], dtype=float)
    inertia = np.asarray(config['inertia_cad_kg_m2'], dtype=float)
    if (type(mass) not in (int, float) or not math.isfinite(mass) or mass <= 0
            or com.shape != (3,) or inertia.shape != (3, 3)
            or not np.isfinite(com).all() or not np.isfinite(inertia).all()
            or not np.allclose(inertia, inertia.T, rtol=0, atol=1e-12)):
        raise ValueError('invalid mass/COM/inertia')
    moments = np.linalg.eigvalsh(inertia)
    if moments[0] <= 0 or moments[-1] > sum(moments[:2]):
        raise ValueError('nonphysical inertia tensor')
    for key in expected-{'mass_kg', 'com_cad_m', 'inertia_cad_kg_m2', 'rotor_inertia_kg_m2', 'rotor_velocity_slowdown'}:
        if type(config[key]) not in (int, float) or not math.isfinite(config[key]) or config[key] <= 0:
            raise ValueError('invalid airframe dimension: '+key)
    rotor_inertia = np.asarray(config['rotor_inertia_kg_m2'], dtype=float)
    if (rotor_inertia.shape != (3,) or not np.isfinite(rotor_inertia).all()
            or np.min(rotor_inertia) <= 0 or 2*np.max(rotor_inertia) > sum(rotor_inertia)):
        raise ValueError('nonphysical rotor inertia')
    if type(config['rotor_velocity_slowdown']) is not int or config['rotor_velocity_slowdown'] <= 0:
        raise ValueError('rotor_velocity_slowdown must be a positive integer')
    # CAD right/rear/down -> FLU front/left/up; keep the sensor tip as link origin.
    rotation = np.array([[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]])
    com = rotation @ com
    inertia = rotation @ inertia @ rotation.T
    a = config['opposite_rotor_distance_m']/(2*math.sqrt(2))
    z = -config['rotor_plane_cad_z_m']
    # Numbering: FR, RL, FL, RR. Link +Z up: ccw positive / cw negative.
    positions = [np.array(p) for p in ((a,-a,z),(-a,a,z),(a,a,z),(-a,-a,z))]
    directions = ('ccw', 'ccw', 'cw', 'cw')
    tree = ET.parse(model_path)
    base = tree.getroot().find('model')
    rotor_links = [base.find(f"link[@name='rotor_{i}']") for i in range(4)]
    if any(link is None for link in rotor_links):
        raise ValueError('custom airframe requires four rotor links')
    rotor_masses = [config['rotor_mass_kg']]*4
    for link in rotor_links:
        put(link.find('inertial'), 'mass', config['rotor_mass_kg'])
        tensor = link.find('inertial/inertia')
        for tag, value in zip(('ixx','iyy','izz','ixy','ixz','iyz'), (*rotor_inertia,0,0,0)):
            put(tensor, tag, value)
    body_mass = mass-sum(rotor_masses)
    if body_mass <= 0:
        raise ValueError('total mass must exceed inherited rotor masses')
    body_com = (mass*com-sum((m*p for m,p in zip(rotor_masses,positions)), np.zeros(3)))/body_mass
    body = base.find("link[@name='base_link']")
    inertial = body.find('inertial')
    put(inertial, 'mass', body_mass)
    put(inertial, 'pose', ' '.join(map(str, (*body_com, 0., 0., 0.))))
    # Sensor installation data are unavailable: keep the existing colocated
    # non-camera sensor convention at body COM; optical mount stays at its configured pose.
    for sensor in body.findall('sensor'):
        if sensor.get('name') == 'camera_up':
            continue
        pose = list(map(float, sensor.findtext('pose', '0 0 0 0 0 0').split()))
        put(sensor, 'pose', ' '.join(map(str, (*body_com, *pose[3:]))))
    tensor = inertial.find('inertia')
    for key, row, col in (('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)):
        put(tensor, key, inertia[row,col])
    aggregate_inertia = inertia.copy()
    def parallel_axis(m, offset):
        return m*(np.dot(offset,offset)*np.eye(3)-np.outer(offset,offset))
    aggregate_inertia += parallel_axis(body_mass, body_com-com)
    rotor_records = []
    for i, (link, position, rotor_mass) in enumerate(zip(rotor_links,positions,rotor_masses)):
        put(link, 'pose', ' '.join(map(str, (*position, 0., 0., 0.))))
        ri = link.find('inertial')
        put(ri, 'pose', '0 0 0 0 0 0')
        rt = ri.find('inertia')
        rotor_tensor = np.array([[float(rt.findtext(tag,'0')) for tag in row] for row in
                                (('ixx','ixy','ixz'),('ixy','iyy','iyz'),('ixz','iyz','izz'))])
        aggregate_inertia += rotor_tensor+parallel_axis(rotor_mass,position-com)
        # Old X500 prop/leg contacts do not describe the new body or motor plane.
        for collision in link.findall('collision'):
            link.remove(collision)
        rotor_records.append(dict(index=i, position_flu_m=position.tolist(),
            position_frd_from_com_m=((position-com)*[1,-1,-1]).tolist(),
            turning_direction=directions[i], inherited_mass_kg=rotor_mass))
    for collision in body.findall('collision'):
        body.remove(collision)
    collision = ET.SubElement(body, 'collision', name='custom_body_contact_approximation')
    put(collision, 'pose', f"0 0 {-config['contact_length_m']/2} 0 0 0")
    cylinder = ET.SubElement(ET.SubElement(collision, 'geometry'), 'cylinder')
    put(cylinder, 'radius', config['contact_radius_m'])
    put(cylinder, 'length', config['contact_length_m'])
    if 'contact_support_size_m' in config:
        size = config['contact_support_size_m']
        if (not isinstance(size, list) or len(size) != 3 or
                any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in size)):
            raise ValueError('contact_support_size_m must contain three positive lengths')
        support = ET.SubElement(body, 'collision', name='sitl_landing_support')
        put(support, 'pose', f"0 0 {-config['contact_length_m']+size[2]/2} 0 0 0")
        box = ET.SubElement(ET.SubElement(support, 'geometry'), 'box')
        put(box, 'size', ' '.join(map(str, size)))
    visual_record = None
    if 'visual_mesh' in config:
        if not isinstance(config['visual_mesh'], str) or not config['visual_mesh']:
            raise ValueError('visual_mesh must be a path')
        mesh_path = (Path(config_path).resolve().parent/config['visual_mesh']).resolve()
        scale = config.get('visual_scale', 1.)
        pose = config.get('visual_pose', [0.]*6)
        if (not mesh_path.is_file() or type(scale) not in (int,float) or not math.isfinite(scale) or scale <= 0
                or not isinstance(pose,list) or len(pose) != 6
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in pose)):
            raise ValueError('invalid visual mesh, scale or pose')
        for link in [body, *rotor_links]:
            for visual in link.findall('visual'):
                link.remove(visual)
        visual = ET.SubElement(body, 'visual', name='custom_drone_mesh')
        put(visual, 'pose', ' '.join(map(str,pose)))
        mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
        put(mesh, 'uri', mesh_path.as_uri())
        put(mesh, 'scale', ' '.join([str(scale)]*3))
        material = ET.SubElement(visual, 'material')
        put(material, 'ambient', '0.24 0.012 0.018 1')
        put(material, 'diffuse', '0.32 0.018 0.025 1')
        put(material, 'specular', '0.20 0.12 0.12 1')
        # Temporary visual-only two-blade propellers on the existing driven
        # rotor links. No collision, mass or motor model changes.
        for link in rotor_links:
            for name, xyz, size, color in (
                ('temporary_propeller', (0,0,0), (.16,.012,.002), '0.035 0.035 0.04 1'),
                ('temporary_propeller_tip_a', (.0725,0,.0001), (.015,.012,.002), '0.6 0.62 0.65 1'),
                ('temporary_propeller_tip_b', (-.0725,0,.0001), (.015,.012,.002), '0.6 0.62 0.65 1')):
                blade = ET.SubElement(link, 'visual', name=name)
                put(blade, 'pose', ' '.join(map(str,(*xyz,0,0,0))))
                box = ET.SubElement(ET.SubElement(blade,'geometry'),'box')
                put(box, 'size', ' '.join(map(str,size)))
                mat = ET.SubElement(blade, 'material')
                put(mat, 'ambient', color); put(mat, 'diffuse', color)
        visual_record = dict(mesh=str(mesh_path), scale=scale, pose_flu=pose,
                             rotor_visuals='temporary 160 mm two-blade visuals on driven rotor links; original STL blades remain static')
    elif optional & set(config):
        raise ValueError('visual scale/pose require visual_mesh')
    motors = base.findall("plugin[@name='gz::sim::systems::MulticopterMotorModel']")
    if len(motors) != 4:
        raise ValueError('custom airframe requires four motor plugins')
    for motor in motors:
        i = int(motor.findtext('motorNumber'))
        put(motor, 'turningDirection', directions[i])
        for tag, key in (('timeConstantUp', 'motor_time_constant_up_s'),
                         ('timeConstantDown', 'motor_time_constant_down_s'),
                         ('maxRotVelocity', 'max_rot_velocity_rad_s'),
                         ('rotorVelocitySlowdownSim', 'rotor_velocity_slowdown')):
            put(motor, tag, config[key])
    tree.write(model_path, encoding='unicode', xml_declaration=True)
    return dict(source=str(Path(config_path).resolve()), config=config, total_mass_kg=mass,
                body_mass_kg=body_mass, body_com_flu_m=body_com.tolist(),
                total_com_flu_m=com.tolist(), body_central_inertia_flu_kg_m2=inertia.tolist(),
                aggregate_central_inertia_flu_kg_m2=aggregate_inertia.tolist(), rotors=rotor_records,
                visual=visual_record,
                approximation='CAD total central inertia assigned to body; rotor mass/inertia inherited; primitive contact; non-camera sensors colocated at body COM; camera retains configured pose; visual mesh is nonphysical')


def allocation_parameters(airframe, moment_constant):
    result = {'CA_ROTOR_COUNT': 4, 'EKF2_IMU_POS_X': 0., 'EKF2_IMU_POS_Y': 0., 'EKF2_IMU_POS_Z': 0.}
    for rotor in airframe['rotors']:
        i = rotor['index']
        for axis, value in zip('XYZ', rotor['position_frd_from_com_m']):
            result[f'CA_ROTOR{i}_P{axis}'] = value
        for axis, value in zip('XYZ', (0,0,-1)):
            result[f'CA_ROTOR{i}_A{axis}'] = value
        # Common nondimensional effectiveness scale, inherited from PX4 X500.
        # CT=1 with KM=.01 makes PX4's <=.05 weak-axis filter erase yaw.
        # Uniform scaling cancels in normalized allocation; KM stays physical.
        result[f'CA_ROTOR{i}_CT'] = 6.5
        # PX4 moment = position x (CT*axis) - CT*KM*axis.
        result[f'CA_ROTOR{i}_KM'] = moment_constant*(1 if rotor['turning_direction']=='ccw' else -1)
    return result
