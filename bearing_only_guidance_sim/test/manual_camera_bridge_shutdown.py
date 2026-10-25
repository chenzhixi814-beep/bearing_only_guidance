#!/usr/bin/env python3
"""Reproduce dependency teardown under gdb; no Gazebo or flight commands needed.

Source the workspace, then pass a session's camera_bridge.yaml and an output
folder. To compare bridge-first shutdown, run while Gazebo is still alive with
that session's GZ_PARTITION and ROS_DOMAIN_ID. System packages are not changed.
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--signal', choices=['SIGINT', 'SIGTERM'], default='SIGINT')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    executable = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
    with (args.output / 'versions.txt').open('w') as log:
        subprocess.run(['dpkg-query', '-W', 'ros-lyrical-ros-gz-bridge', 'ros-lyrical-rclcpp',
                        'ros-lyrical-rclpy', 'ros-lyrical-tracetools', 'libc6', 'liblttng-ust1t64'],
                       stdout=log, stderr=log, check=True)
    with (args.output / f'gdb-{args.signal}.log').open('w') as log:
        process = subprocess.Popen(['gdb', '-batch', '-ex', 'set pagination off',
            '-ex', f'handle {args.signal} nostop noprint pass', '-ex', 'run',
            '-ex', 'thread apply all bt', '--args', str(executable), '--ros-args',
            '-p', f'config_file:={args.config.resolve()}', '-p', 'use_sim_time:=true'],
            stdout=log, stderr=log, start_new_session=True)
        try:
            time.sleep(3)
            children = Path(f'/proc/{process.pid}/task/{process.pid}/children').read_text().split()
            if len(children) != 1:
                raise RuntimeError(f'Expected one gdb inferior, found {children}')
            os.kill(int(children[0]), getattr(signal, args.signal))
            process.wait(timeout=15)
        finally:
            # gdb can exit while its inferior is still alive; address the group.
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=3)


if __name__ == '__main__':
    main()
