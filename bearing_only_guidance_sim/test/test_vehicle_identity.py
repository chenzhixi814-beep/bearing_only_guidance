"""Export the actual upstream geometry with the final camera and performance edits."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from vehicle_identity import export_custom_model, MODEL_NAME, ENTITY_NAME


def test_export_preserves_resources_and_physics(tmp_path):
    source = tmp_path / 'px4/Tools/simulation/gz/models'
    overlay = tmp_path / 'overlay'
    for name in ('x500', 'x500_base'):
        model = source / name
        model.mkdir(parents=True)
        (model / 'model.config').write_text(f'<model><name>{name}</name></model>')
        (model / 'mesh.dae').write_text('resource')
    (source / 'x500/model.sdf').write_text('<sdf><model name="x500"><include merge="true"><uri>model://x500_base</uri></include></model></sdf>')
    (overlay / 'x500_base').mkdir(parents=True)
    (overlay / 'x500_base/model.sdf').write_text('<sdf><model name="x500_base"><link name="base_link"><inertial><mass>1.23</mass></inertial><sensor name="camera_up" type="camera"/></link></model></sdf>')
    (overlay / 'x500_base/mesh.dae').symlink_to(source / 'x500_base/mesh.dae')
    export_custom_model(tmp_path / 'px4', overlay)
    model = ET.parse(overlay / MODEL_NAME / 'model.sdf')
    assert model.find('model').get('name') == MODEL_NAME
    assert model.find('.//uri').text == 'model://custom_drone_base'
    base = ET.parse(overlay / 'custom_drone_base/model.sdf')
    assert base.find('.//mass').text == '1.23'
    assert base.find('.//sensor').get('name') == 'camera_up'
    assert (overlay / 'custom_drone_base/mesh.dae').read_text() == 'resource'
    assert ET.parse(source / 'x500/model.sdf').find('model').get('name') == 'x500'
    assert ENTITY_NAME == MODEL_NAME + '_0'
