#!/usr/bin/env python3
"""Spawn and move a visual target using Gazebo simulation time."""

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
    parser.add_argument('--mode', choices=('hover', 'line', 'circle'), default='hover')
    parser.add_argument('--x', type=float, default=80.0)
    parser.add_argument('--y', type=float, default=100.0)
    parser.add_argument('--z', type=float, default=300.0)
    parser.add_argument('--center-x', type=float, default=100.0)
    parser.add_argument('--center-y', type=float, default=100.0)
    parser.add_argument('--speed', type=float, default=2.0)
    parser.add_argument('--line-dir-x', type=float, default=1.0)
    parser.add_argument('--line-dir-y', type=float, default=0.0)
    parser.add_argument('--line-length', type=float, default=40.0)
    parser.add_argument('--circle-radius', type=float, default=2.0)
    args = parser.parse_args()
    args.model_sdf = args.model_sdf.resolve()
    if not args.model_sdf.is_file():
        parser.error(f'model SDF does not exist: {args.model_sdf}')
    settings = dict(start=(args.x, args.y, args.z),
                    center=(args.center_x, args.center_y), speed=args.speed,
                    line_direction=(args.line_dir_x, args.line_dir_y),
                    line_length=args.line_length, circle_radius=args.circle_radius)
    try:
        if not all(math.isfinite(value) for value in
                   (args.x, args.y, args.z, args.center_x, args.center_y)):
            raise ValueError('coordinates must be finite')
        initial = trajectory(args.mode, 0.0, **settings)
    except ValueError as exc:
        parser.error(str(exc))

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
            model = sdf.getroot().find('model')
            plugin = ET.SubElement(model, 'plugin', {
                'filename': 'guidance_truth_system',
                'name': 'bearing_only_guidance::TruthSystem',
            })
            values = {
                'mode': args.mode,
                'start_x': args.x, 'start_y': args.y, 'start_z': args.z,
                'center_x': args.center_x, 'center_y': args.center_y,
                'speed': args.speed,
                'line_dir_x': args.line_dir_x, 'line_dir_y': args.line_dir_y,
                'line_length': args.line_length,
                'circle_radius': args.circle_radius,
            }
            for key, value in values.items():
                ET.SubElement(plugin, key).text = str(value)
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
          f'in {args.mode} mode at ENU ({initial.x:g}, {initial.y:g}, {initial.z:g}) m',
          flush=True)
    if args.mode == 'line':
        print(f'[target_drone] Continuous line round trip: '
              f'{2 * args.line_length / args.speed:g} simulation seconds', flush=True)
    elif args.mode == 'circle':
        print(f'[target_drone] Continuous circle: '
              f'{2 * math.pi * args.circle_radius / args.speed:g} '
              'simulation seconds per lap', flush=True)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
