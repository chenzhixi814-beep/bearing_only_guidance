#!/usr/bin/env python3
"""Spawn a fixed visual marker once the selected Gazebo world is ready."""

import argparse
import subprocess
import time
from move_target_drone import model_exists


def gz_service(*args):
    return subprocess.run(
        ['gz', 'service', *args],
        capture_output=True,
        text=True,
        timeout=10,
        check=False,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('--world-timeout', type=float, default=600)
    parser.add_argument('model_sdf')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('z', type=float)
    args = parser.parse_args()

    service = f'/world/{args.world}/create'
    print(f'[target] Waiting for Gazebo service {service}', flush=True)
    deadline = time.monotonic() + args.world_timeout
    while True:
        try:
            services = gz_service('-l')
            if services.returncode == 0 and {service, f'/world/{args.world}/scene/info'}.issubset(services.stdout.splitlines()):
                break
        except (OSError, subprocess.TimeoutExpired):
            pass
        if time.monotonic() >= deadline:
            raise RuntimeError(f'World service timeout: {service}')
        time.sleep(0.2)

    if model_exists('target_point', args.world):
        raise RuntimeError('target_point already exists; start a clean world')

    request = (
        f'sdf_filename: "{args.model_sdf}" '
        'name: "target_point" '
        'pose: {position: {'
        f'x: {args.x} y: {args.y} z: {args.z}'
        '}}'
    )
    try:
        result = gz_service(
            '-s', service,
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', request,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f'[target] Spawn request failed: {exc}', flush=True)
        return 1

    if result.returncode != 0 or 'data: true' not in result.stdout:
        detail = result.stderr.strip() or result.stdout.strip() or 'no response'
        print(f'[target] Spawn request failed: {detail}', flush=True)
        return 1

    print(
        f'[target] Spawned target_point at ENU ({args.x:g}, {args.y:g}, {args.z:g}) m',
        flush=True,
    )
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0)
