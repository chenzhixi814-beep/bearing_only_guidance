#!/usr/bin/env python3
"""Attach shared simulation infrastructure to the world, never to a model."""
import argparse
import time
from threading import Event
import xml.etree.ElementTree as ET
from gz.transport import Node
from gz.msgs.entity_pb2 import Entity
from gz.msgs.entity_plugin_v_pb2 import EntityPlugin_V
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.world_stats_pb2 import WorldStatistics
from target_config import load_target_config
from vehicle_identity import ENTITY_NAME


def plugin_xml(config, release_gate=False, vehicle_entity=ENTITY_NAME):
    drone = config['targets']['target_drone']
    point = config['targets']['target_point']['position']
    motion = drone['motion']
    values = {'vehicle_entity': vehicle_entity, 'mode': motion['mode'], 'tracked_target': config['tracked_target'],
              'release_gate': 'true' if release_gate else 'false',
              **motion['scenario'],
              **{'start_'+a: drone['position'][a] for a in 'xyz'},
              'center_x': point['x'], 'center_y': point['y'],
              'speed': motion['speed'],
              'line_dir_x': motion['line']['direction']['x'],
              'line_dir_y': motion['line']['direction']['y'],
              'line_length': motion['line']['length'],
              'circle_radius': motion['circle']['radius']}
    root = ET.Element('parameters')
    for key, value in values.items():
        ET.SubElement(root, key).text = str(value)
    return ''.join(ET.tostring(child, encoding='unicode') for child in root)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vehicle-entity', default=ENTITY_NAME)
    parser.add_argument('world')
    parser.add_argument('target_config')
    parser.add_argument('--world-timeout', type=float, default=600)
    parser.add_argument('--release-gate', action='store_true',
                        help='hold target_drone at phase 0 until /sim/target/release')
    args = parser.parse_args()
    config = load_target_config(args.target_config)
    node = Node()
    service = f'/world/{args.world}/entity/system/add'
    # Service advertisement precedes world construction on large scenes.
    # A real statistics update proves the world has completed initialization.
    world_ready = Event()
    def on_stats(msg):
        if msg.iterations > 0:
            world_ready.set()
    if not node.subscribe(WorldStatistics, f'/world/{args.world}/stats', on_stats):
        raise RuntimeError(f'Cannot subscribe to world readiness: {args.world}')
    deadline = time.monotonic() + args.world_timeout
    while not world_ready.is_set() or service not in node.service_list():
        if time.monotonic() >= deadline:
            raise RuntimeError(f'World initialization/statistics or system service timeout: {service}')
        time.sleep(.2)
    msg = EntityPlugin_V()
    msg.entity.name, msg.entity.type = args.world, Entity.WORLD
    plugin = msg.plugins.add()
    plugin.filename, plugin.name = 'guidance_truth_system', 'bearing_only_guidance::TruthSystem'
    plugin.innerxml = plugin_xml(config, args.release_gate, args.vehicle_entity)
    # GUI rendering/model initialization can delay the world-thread response.
    # Do not retry: a timeout may already have installed this unique producer.
    sent, reply = node.request(service, msg, EntityPlugin_V, Boolean, 30000)
    if not sent:
        raise RuntimeError(f'World system request timed out after 30s: {args.world}; not retrying')
    if not reply.data:
        raise RuntimeError(f'World system service rejected attachment: {args.world}')
    print(f'[world system] Requested shared clock/truth system on world {args.world}', flush=True)


if __name__ == '__main__':
    main()
