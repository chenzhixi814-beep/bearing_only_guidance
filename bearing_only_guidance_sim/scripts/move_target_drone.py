#!/usr/bin/env python3
"""Spawn a visual target; world-owned simulation system drives its motion."""

import argparse
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.transport import Node

from target_drone_trajectory import trajectory


def request(node, service, message):
    sent, response = node.request(service, message, type(message), Boolean, 1000)
    return sent and response.data


def model_exists(name, world):
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.scene_pb2 import Scene
    node = Node()
    sent, response = node.request(f'/world/{world}/scene/info', Empty(), Empty, Scene, 5000)
    if not sent:
        raise RuntimeError(f'Cannot check model conflicts in world {world}')
    return any(model.name == name for model in response.model)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('--world-timeout', type=float, default=600)
    parser.add_argument('model_sdf', type=Path)
    parser.add_argument('target_config', type=Path)
    args = parser.parse_args()
    from target_config import load_target_config
    config = load_target_config(args.target_config)
    drone = config['targets']['target_drone']
    motion = drone['motion']
    point = config['targets']['target_point']['position']
    settings = dict(start=tuple(drone['position'][a] for a in 'xyz'),
                    center=tuple(point[a] for a in 'xy'), speed=motion['speed'],
                    line_direction=tuple(motion['line']['direction'][a] for a in 'xy'),
                    line_length=motion['line']['length'], circle_radius=motion['circle']['radius'],
                    amplitude=motion['scenario']['amplitude'], wavelength=motion['scenario']['wavelength'])
    initial = trajectory(motion['mode'], 0.0, **settings)

    node = Node()
    create = f'/world/{args.world}/create'
    pose_service = f'/world/{args.world}/set_pose'
    print(f'[target_drone] Waiting for Gazebo services {create} and {pose_service}', flush=True)
    deadline = time.monotonic() + args.world_timeout
    while not {create, pose_service, f'/world/{args.world}/scene/info'}.issubset(set(node.service_list())):
        if time.monotonic() >= deadline:
            raise RuntimeError(f'World service timeout: {create}')
        time.sleep(0.2)

    try:
        existing = model_exists('target_drone', args.world)
        if existing:
            raise RuntimeError('target_drone already exists; start a clean world')
        else:
            sdf = ET.parse(args.model_sdf)
            factory = EntityFactory()
            factory.sdf = ET.tostring(sdf.getroot(), encoding='unicode')
            factory.name = 'target_drone'
            factory.pose.position.x = initial.x
            factory.pose.position.y = initial.y
            factory.pose.position.z = initial.z
            factory.pose.orientation.w = math.cos(initial.yaw / 2)
            factory.pose.orientation.z = math.sin(initial.yaw / 2)
            success = request(node, create, factory)
            created = success
        if not success:
            print('[target_drone] Could not create or position target_drone',
                  file=sys.stderr, flush=True)
            return 1
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f'[target_drone] Gazebo request failed: {exc}', file=sys.stderr, flush=True)
        return 1
    print(f'[target_drone] {"Spawned" if created else "Reusing"} target_drone '
          f"in {motion['mode']} mode at ENU ({initial.x:g}, {initial.y:g}, {initial.z:g}) m",
          flush=True)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
