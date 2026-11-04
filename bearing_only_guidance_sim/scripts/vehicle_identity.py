"""Vehicle identifiers and session-local export of the upstream model templates."""
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

MODEL_NAME = 'custom_drone'
ENTITY_NAME = MODEL_NAME + '_0'
UPSTREAM_ENTITY_NAME = 'x500_0'


def export_custom_model(px4_dir, overlay):
    """Copy the final model and base, preserving all dynamics and camera resources."""
    overlay = Path(overlay)
    source = Path(px4_dir) / 'Tools/simulation/gz/models'
    overlay.mkdir(parents=True, exist_ok=True)
    for template, name in [('x500', MODEL_NAME), ('x500_base', MODEL_NAME + '_base')]:
        original = overlay / template
        if not original.exists():
            original = source / template
        destination = overlay / name
        shutil.copytree(original, destination)
        tree = ET.parse(destination / 'model.sdf')
        tree.getroot().find('model').set('name', name)
        for element in tree.iter():
            if element.text:
                element.text = element.text.replace('model://x500_base', 'model://custom_drone_base').replace('model://x500/', 'model://custom_drone/')
        tree.write(destination / 'model.sdf', encoding='unicode', xml_declaration=True)
        metadata = destination / 'model.config'
        if metadata.exists():
            tree = ET.parse(metadata)
            tree.getroot().find('name').text = name
            tree.write(metadata, encoding='unicode', xml_declaration=True)
    return overlay
