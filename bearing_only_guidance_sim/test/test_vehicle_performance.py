import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest
from algorithm_inputs import CONFIG as ALGORITHM_CONFIG
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from vehicle_performance import load_performance, prepare_performance
from first_approach import FirstApproach
from test_execution_mapping import model_fixture


def test_equivalent_model_detaches_upstream(tmp_path):
    base = model_fixture(tmp_path)
    original = base.read_bytes()
    model = base.parent.parent/'x500/model.sdf'
    original_model = model.read_bytes()
    overlay = tmp_path/'overlay'
    overlay.mkdir()
    for name in ('x500', 'x500_base'):
        (overlay/name).symlink_to(base.parent.parent/name)
    config = dict(thrust_to_weight=6., level_speed_m_s=55.5555555556, drag_coefficient=.0388038, speed_max=60., tilt_max_deg=82., failure_angle_deg=85., thrust_min=.03, thrust_max=1.)
    result = prepare_performance(tmp_path, overlay, config, '/tmp/plugin.so')
    assert result['hover_thrust'] == pytest.approx(1/6)
    assert base.read_bytes() == original
    assert model.read_bytes() == original_model
    root = ET.parse(overlay/'x500/model.sdf')
    assert root.find(".//plugin[@name='bearing_only_guidance::QuadraticDrag']/coefficient").text == '0.0388038'
    for v in ((1, 2, 3), (-10, 0, 2), (0, 0, 0)):
        force = [-config['drag_coefficient']*math.hypot(*v)*x for x in v]
        assert sum(a*b for a, b in zip(v, force)) <= 0


def test_first_pass_ignores_later_pursuit():
    trial = FirstApproach()
    assert not trial.update(0, (3, 1, 0), (-2, 0, 0), ('run', 0))
    assert not trial.update(1_000_000_000, (1, 1, 0), (-2, 0, 0), ('run', 0))
    assert not trial.update(2_000_000_000, (-1, 1, 0), (-2, 0, 0), ('run', 0))
    assert trial.result()['interpolated_minimum']['range_m'] == pytest.approx(1.)
    assert trial.update(4_000_000_000, (0, 0, 0), (0, 0, 0), ('run', 0))
    assert trial.result()['sampled_minimum']['range_m'] == pytest.approx(math.sqrt(2))
    with pytest.raises(ValueError):
        trial.update(5_000_000_000, (1, 0, 0), (1, 0, 0), ('run', 1))


def test_camera_overlay_retains_camera_and_inertial(tmp_path):
    import shutil
    base = model_fixture(tmp_path)
    overlay = tmp_path/'camera_models'
    shutil.copytree(base.parent, overlay/'x500_base')
    path = overlay/'x500_base/model.sdf'
    tree = ET.parse(path)
    link = tree.getroot().find("model/link[@name='base_link']")
    ET.SubElement(link, 'sensor', name='camera_up', type='camera')
    tree.write(path)
    before = path.read_bytes()
    config = dict(thrust_to_weight=6., level_speed_m_s=55.5555555556, drag_coefficient=.0388038, speed_max=60., tilt_max_deg=82., failure_angle_deg=85., thrust_min=.03, thrust_max=1.)
    prepare_performance(tmp_path, overlay, config, '/tmp/plugin.so')
    assert path.read_bytes() == before


def test_no_first_approach_when_already_receding():
    trial = FirstApproach()
    for i in range(5):
        assert not trial.update(i*10**9, (i+1, 0, 0), (1, 0, 0), ('run', 0))
    assert trial.result()['crossing_ns'] is None


@pytest.mark.parametrize('moment_constant', [None, .020])
def test_custom_airframe_mass_com_inertia_and_allocation(tmp_path, moment_constant):
    import numpy as np
    base = model_fixture(tmp_path)
    upstream = base.read_bytes()
    model = base.parent.parent/'x500/model.sdf'
    tree = ET.parse(model)
    for motor in tree.getroot().findall('.//plugin'):
        ET.SubElement(motor, 'momentConstant').text = '.016'
    tree.write(model)
    # Inherited rotor inertia approximation, independently aggregated below.
    tree = ET.parse(base)
    ET.SubElement(tree.getroot().find("model/link[@name='base_link']/inertial"), 'inertia')
    ET.SubElement(tree.getroot().find("model/link[@name='base_link']"), 'visual', name='old_body')
    for i in range(4):
        inertial = tree.getroot().find(f"model/link[@name='rotor_{i}']/inertial")
        ET.SubElement(tree.getroot().find(f"model/link[@name='rotor_{i}']"), 'visual', name='old_prop')
        tensor = ET.SubElement(inertial, 'inertia')
        for tag in ('ixx','iyy','izz'):
            ET.SubElement(tensor, tag).text = '0.000001'
    tree.write(base)
    # A camera at the CAD tip must survive the COM relocation of other sensors.
    tree = ET.parse(base)
    camera = ET.SubElement(tree.find(".//link[@name='base_link']"), 'sensor', name='camera_up', type='camera')
    ET.SubElement(camera, 'pose').text = '0 0 0 0 -1.5707963267948966 0'
    tree.write(base)
    upstream = base.read_bytes()
    config = load_performance(ALGORITHM_CONFIG/'custom_drone.yaml')
    if moment_constant is not None:
        config['moment_constant'] = moment_constant
    overlay = tmp_path/'overlay'
    result = prepare_performance(tmp_path, overlay, config, '/tmp/plugin.so')
    assert base.read_bytes() == upstream
    final = ET.parse(overlay/'x500_base/model.sdf').getroot().find('model')
    camera_pose = final.findtext("link[@name='base_link']/sensor[@name='camera_up']/pose")
    assert list(map(float, camera_pose.split())) == [0, 0, 0, 0, -math.pi/2, 0]
    for sensor in final.findall("link[@name='base_link']/sensor"):
        if sensor.get('name') != 'camera_up':
            assert list(map(float, sensor.findtext('pose').split()))[:3] == pytest.approx(
                list(map(float, final.findtext("link[@name='base_link']/inertial/pose").split()))[:3])
    masses, centers = [], []
    for link in final.findall('link'):
        masses.append(float(link.findtext('inertial/mass')))
        position = np.array(list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))[:3])
        offset = np.array(list(map(float,link.findtext('inertial/pose','0 0 0 0 0 0').split()))[:3])
        centers.append(position+offset)
    assert sum(masses) == pytest.approx(1.2309012)
    assert sum((m*p for m,p in zip(masses,centers)),np.zeros(3))/sum(masses) == pytest.approx(
        [-.0002828377,-.000079445145,-.1869439])
    assert result['motor_constant'] == pytest.approx(1.810652587947e-5)
    assert result['hover_thrust'] == pytest.approx(1/6)
    inertia = result['airframe']['body_central_inertia_flu_kg_m2']
    assert inertia[0][0] == pytest.approx(.0090388635)
    assert inertia[0][1] == pytest.approx(-.000020451598)
    assert inertia[0][2] == pytest.approx(.000041079738)
    assert np.linalg.eigvalsh(result['airframe']['aggregate_central_inertia_flu_kg_m2'])[0] > 0
    rotors = result['airframe']['rotors']
    assert np.linalg.norm(np.array(rotors[0]['position_flu_m'])-rotors[1]['position_flu_m']) == pytest.approx(.234)
    for rotor in rotors:
        assert rotor['position_flu_m'][2] == pytest.approx(-.2695)
        i = rotor['index']; params = result['allocation_parameters']
        ct = params[f'CA_ROTOR{i}_CT']
        force = ct*np.array([0.,0.,-1.])
        arm = np.array([params[f'CA_ROTOR{i}_P{axis}'] for axis in 'XYZ'])
        moment = np.cross(arm,force)-params[f'CA_ROTOR{i}_KM']*force
        # FR/RL ccw -> positive body-down reaction; FL/RR opposite.
        assert moment[2]/ct == pytest.approx((moment_constant or .016)*(1 if i < 2 else -1))
        assert abs(moment[2]) > .05
        assert params[f'CA_ROTOR{i}_AZ'] == -1
    assert final.find("link[@name='base_link']/collision").get('name') == 'custom_body_contact_approximation'
    visual = final.find("link[@name='base_link']/visual")
    assert visual.get('name') == 'custom_drone_mesh'
    assert len(final.findall("link[@name='base_link']/visual")) == 1
    for i in range(4):
        link = final.find(f"link[@name='rotor_{i}']")
        assert link.find("visual[@name='temporary_propeller']") is not None
        assert link.find('collision') is None
    assert visual.findtext('geometry/mesh/scale') == '0.001 0.001 0.001'
    from urllib.parse import urlparse, unquote
    assert Path(unquote(urlparse(visual.findtext('geometry/mesh/uri')).path)).is_file()
    from scipy.spatial.transform import Rotation
    pose = list(map(float,visual.findtext('pose').split()))
    rotate = Rotation.from_euler('xyz',pose[3:])
    assert rotate.apply([1,0,0]) == pytest.approx([1,0,0])  # mesh forward
    assert rotate.apply([0,1,0]) == pytest.approx([0,0,1])  # mesh up
    assert rotate.apply([0,0,1]) == pytest.approx([0,-1,0]) # mesh right
    assert rotate.apply([0,.162,0])+pose[:3] == pytest.approx([0,0,0],abs=1e-12)
    # Removing the visual configuration must leave mass, COM, inertia and allocation identical.
    import yaml
    body_config = yaml.safe_load(Path(config['airframe_config']).read_text())['airframe']
    for key in ('visual_mesh','visual_scale','visual_pose'):
        body_config.pop(key)
    alternate = tmp_path/'body_without_visual.yaml'
    alternate.write_text(yaml.safe_dump(body_config))
    plain = prepare_performance(tmp_path, tmp_path/'plain_overlay',
        dict(config,airframe_config=str(alternate)), '/tmp/plugin.so')
    # Manual edits must reach the generated physics and control allocation, not just reports.
    document = yaml.safe_load(Path(config['airframe_config']).read_text())
    document['airframe'].pop('visual_mesh')
    document['airframe'].pop('visual_scale')
    document['airframe'].pop('visual_pose')
    document['airframe']['mass_kg'] = 1.5
    document['airframe']['com_cad_m'] = [.001, .002, .18]
    document['airframe']['inertia_cad_kg_m2'][0][0] = .010
    document['airframe']['opposite_rotor_distance_m'] = .26
    document['thrust_to_weight'] = 5.
    document['drag_coefficient'] = .031
    edited = tmp_path/'edited_vehicle.yaml'
    edited.write_text(yaml.safe_dump(document))
    changed = prepare_performance(tmp_path, tmp_path/'edited_overlay', load_performance(edited), '/tmp/plugin.so')
    assert changed['mass_kg'] == pytest.approx(1.5)
    assert changed['hover_thrust'] == pytest.approx(.2)
    assert changed['airframe']['total_com_flu_m'] == pytest.approx([-.002,-.001,-.18])
    assert changed['airframe']['body_central_inertia_flu_kg_m2'][1][1] == pytest.approx(.010)
    assert changed['allocation_parameters']['CA_ROTOR0_PX'] != result['allocation_parameters']['CA_ROTOR0_PX']
    generated = ET.parse(tmp_path/'edited_overlay/x500/model.sdf')
    assert float(generated.findtext('.//motorConstant')) == pytest.approx(1.5*9.80665*5/4e6)
    assert float(generated.findtext(".//plugin[@name='bearing_only_guidance::QuadraticDrag']/coefficient")) == .031
    for key in ('mass_kg','hover_thrust','motor_constant','allocation_parameters'):
        assert plain[key] == result[key]
    for key in ('total_com_flu_m','body_mass_kg','aggregate_central_inertia_flu_kg_m2'):
        assert plain['airframe'][key] == result['airframe'][key]


def test_custom_allocation_survives_px4_weak_axis_filter():
    import numpy as np
    from custom_airframe import allocation_parameters
    a = .234/(2*math.sqrt(2))
    airframe = dict(rotors=[dict(index=i, position_frd_from_com_m=p, turning_direction=d)
        for i,(p,d) in enumerate(zip(
            ((a,a,.0825561),(-a,-a,.0825561),(a,-a,.0825561),(-a,a,.0825561)),
            ('ccw','ccw','cw','cw')))])
    params = allocation_parameters(airframe, .020)
    matrix = np.zeros((6,4))
    for i in range(4):
        axis = np.array([params[f'CA_ROTOR{i}_A{k}'] for k in 'XYZ'])
        position = np.array([params[f'CA_ROTOR{i}_P{k}'] for k in 'XYZ'])
        ct = params[f'CA_ROTOR{i}_CT']; km = params[f'CA_ROTOR{i}_KM']
        matrix[:3,i] = ct*(np.cross(position,axis)-km*axis)
        matrix[3:,i] = ct*axis
    filtered = matrix.copy()
    filtered[np.all(np.abs(filtered)<=.05,axis=1),:] = 0
    assert np.linalg.matrix_rank(filtered) == 4
    # Reproduce the old defect: unit CT causes the entire yaw row to disappear.
    old = matrix/params['CA_ROTOR0_CT']
    old[np.all(np.abs(old)<=.05,axis=1),:] = 0
    assert np.linalg.matrix_rank(old) == 3
    assert np.all(old[2] == 0)
    # Positive/negative yaw requests produce opposite differential motor groups.
    mix = np.linalg.pinv(filtered)
    yaw = mix[:,2]/np.max(np.abs(mix[:,2]))
    assert yaw == pytest.approx([1,1,-1,-1])


def test_guidance_uses_vehicle_limits_and_preserves_resolved_file(tmp_path):
    import yaml
    from static_constraints import load_limits
    package = Path(__file__).resolve().parents[1]
    source = yaml.safe_load((package/'config/guidance.yaml').read_text())
    owned = ('speed_max', 'tilt_max_deg', 'thrust_min', 'thrust_max', 'hover_thrust')
    assert not set(owned) & set(source)
    vehicle = load_performance(package/'config/custom_drone.yaml')
    vehicle.update(speed_max=65., tilt_max_deg=75., thrust_min=.04, thrust_max=.95, thrust_to_weight=5.)
    limits = load_limits(package/'config/guidance.yaml', vehicle=vehicle)
    for key in owned[:-1]:
        assert limits[key] == vehicle[key]
    assert limits['hover_thrust'] == pytest.approx(.2)
    # A calibrated runtime value must not be replaced by a default profile.
    limits['hover_thrust'] = .201
    resolved = tmp_path/'guidance.resolved.yaml'
    resolved.write_text(yaml.safe_dump(limits))
    assert load_limits(resolved) == limits


def test_support_configuration_only_adds_contact_geometry(tmp_path):
    import yaml
    source = Path(__file__).resolve().parents[1]/'config'
    original = yaml.safe_load((Path(__file__).resolve().parent/'fixtures/vehicle-performance/2026-10-29-custom-drone.yaml').read_text())
    supported = yaml.safe_load((source/'custom_drone.yaml').read_text())
    size = supported['airframe'].pop('contact_support_size_m')
    assert supported.pop('moment_constant') == .020
    assert supported == original
    assert size == [.24, .24, .01]
    supported['airframe']['contact_support_size_m'] = size
    base = model_fixture(tmp_path)
    tree = ET.parse(base)
    for inertial in tree.findall('.//inertial'):
        if inertial.find('inertia') is None:
            tensor = ET.SubElement(inertial, 'inertia')
            for tag in ('ixx', 'iyy', 'izz'):
                ET.SubElement(tensor, tag).text = '0.000001'
    tree.write(base)
    model = base.parent.parent/'x500/model.sdf'
    tree = ET.parse(model)
    for motor in tree.findall('.//plugin'):
        ET.SubElement(motor, 'momentConstant').text = '.016'
    tree.write(model)
    overlay = tmp_path/'support_overlay'
    result = prepare_performance(tmp_path, overlay,
        load_performance(source/'custom_drone.yaml'), '/tmp/plugin.so')
    support = ET.parse(overlay/'x500_base/model.sdf').find(".//collision[@name='sitl_landing_support']")
    assert support is not None
    pose = list(map(float, support.findtext('pose').split()))
    assert pose[2]-size[2]/2 == pytest.approx(-original['airframe']['contact_length_m'])

@pytest.mark.parametrize('value', [.020, 0, -1, True, False, float('nan'), float('inf'), '0.020'])
def test_moment_constant_validation(tmp_path, value):
    import yaml
    document = yaml.safe_load((ALGORITHM_CONFIG/'custom_drone.yaml').read_text())
    document['moment_constant'] = value
    path = tmp_path/'vehicle.yaml'
    path.write_text(yaml.safe_dump(document))
    if type(value) in (int, float) and math.isfinite(value) and value > 0:
        assert load_performance(path)['moment_constant'] == value
    else:
        with pytest.raises(ValueError, match='finite and positive'):
            load_performance(path)


def test_moment_override_and_legacy_physics(tmp_path):
    import json
    base = model_fixture(tmp_path)
    model = base.parent.parent/'x500/model.sdf'
    tree = ET.parse(model)
    for motor in tree.findall('.//plugin'):
        ET.SubElement(motor, 'momentConstant').text = '.016'
    tree.write(model)
    upstream = model.read_bytes()
    config = load_performance(ALGORITHM_CONFIG/'custom_drone.yaml')
    config.pop('airframe_config')
    config['moment_constant'] = .020
    legacy = dict(config)
    legacy.pop('moment_constant')
    (tmp_path/'old').mkdir()
    (tmp_path/'new').mkdir()
    old = prepare_performance(tmp_path, tmp_path/'old/models', legacy, '/tmp/plugin.so')
    new = prepare_performance(tmp_path, tmp_path/'new/models', config, '/tmp/plugin.so')
    assert model.read_bytes() == upstream
    assert old['moment_constant'] == .016
    assert new['moment_constant'] == .020
    for key in ('mass_kg', 'motor_constant', 'max_rot_velocity', 'hover_thrust'):
        assert new[key] == old[key]
    for name in ('x500_base/model.sdf',):
        assert (tmp_path/'old/models'/name).read_bytes() == (tmp_path/'new/models'/name).read_bytes()
    for tag in ('motorConstant', 'maxRotVelocity', 'timeConstantUp', 'timeConstantDown'):
        assert [m.text for m in ET.parse(tmp_path/'old/models/x500/model.sdf').findall('.//'+tag)] == [
            m.text for m in ET.parse(tmp_path/'new/models/x500/model.sdf').findall('.//'+tag)]
    assert [float(m.text) for m in ET.parse(tmp_path/'new/models/x500/model.sdf').findall('.//momentConstant')] == [.020]*4
    report = json.loads((tmp_path/'new/vehicle_performance.resolved.json').read_text())
    assert report['calibration']['moment_constant'] == .020
