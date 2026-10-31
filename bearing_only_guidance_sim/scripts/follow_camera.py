#!/usr/bin/env python3
"""Set Gazebo's follow camera after both the GUI and PX4 model are ready."""

import argparse
import subprocess
import time


def gz_topic(*args):
    return subprocess.run(
        ['gz', 'topic', *args],
        capture_output=True,
        text=True,
        timeout=5,
        check=False,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world')
    parser.add_argument('model')
    args = parser.parse_args()

    imu_topic = (
        f'/world/{args.world}/model/{args.model}/link/base_link/'
        'sensor/imu_sensor/imu'
    )
    deadline = time.monotonic() + 90

    while time.monotonic() < deadline:
        try:
            topics = gz_topic('-l')
            tracking = gz_topic('-i', '-t', '/gui/track')
        except (OSError, subprocess.TimeoutExpired):
            time.sleep(1)
            continue

        subscriber_lines = tracking.stdout.partition('Subscribers [Address, Message Type]:')[2]
        gui_ready = 'tcp://' in subscriber_lines
        model_ready = imu_topic in topics.stdout.splitlines()
        if gui_ready and model_ready:
            # Mirror Gazebo's Entity Tree "Follow" action: offset -3,0,2 m in
            # the target frame with the CameraTracking plugin's default gain
            # 0.01 (and explicit gains below, since PX4's own request is
            # disabled). In FOLLOW mode CameraTracking swaps the gains:
            # follow_pgain drives look-at, track_pgain drives position follow.
            command = (
                f"track_mode: FOLLOW, follow_target: {{name: '{args.model}'}}, "
                'follow_offset: {x: -3, y: 0, z: 2}, '
                'follow_pgain: 0.01, track_pgain: 0.01'
            )
            # The GUI may still be initializing when its subscriber appears.
            for attempt in range(3):
                if attempt:
                    time.sleep(1)
                result = gz_topic('-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p', command)
                if result.returncode != 0:
                    print(f'[camera] Follow request failed: {result.stderr.strip()}', flush=True)
                    return 1
            print(f'[camera] Following {args.model}', flush=True)
            return 0

        time.sleep(1)

    print(f'[camera] Timed out waiting for Gazebo GUI and {args.model}', flush=True)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
