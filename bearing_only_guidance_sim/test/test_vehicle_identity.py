"""Project identity and template contract."""
from pathlib import Path
import xml.etree.ElementTree as ET
from vehicle_identity import MODEL_NAME, ENTITY_NAME, AIRFRAME_ID


def test_template_is_self_contained():
    path = Path(__file__).resolve().parents[1]/'models/custom_drone/model.sdf'
    root = ET.parse(path)
    assert root.find('model').get('name') == MODEL_NAME
    assert not root.findall('.//include')
    assert not root.findall('.//model/model')
    assert 'x500' not in path.read_text().lower()
    assert ENTITY_NAME == 'custom_drone_0'
    assert AIRFRAME_ID == 22000
