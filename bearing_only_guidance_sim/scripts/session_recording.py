"""Session storage and optional ROS recording without image payloads; no flight control actions."""
import errno
import json
import os
from pathlib import Path


def source_root(package_share):
    """Repository root recorded when this package was built/installed."""
    provenance = json.loads((Path(package_share) / 'build_provenance.json').read_text())
    return Path(provenance['source']['root_at_build'])


def default_data_dir(package_share):
    return str(source_root(package_share) / 'data' / 'sessions')


def relocate_session(log_dir, data_dir):
    """Move this launch's fresh log directory, retaining its open-handler alias.

    Linux open log descriptors survive rename. The symlink also preserves paths
    already captured by launch handlers; all actual data resides at destination.
    """
    source = Path(log_dir).absolute()
    root = Path(data_dir).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    destination = root / source.name
    if source.resolve() == destination:
        return destination
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(destination)
    try:
        os.rename(source, destination)
    except OSError as error:
        if error.errno != errno.EXDEV:
            raise
        raise OSError(
            errno.EXDEV,
            f'Cannot relocate session logs across filesystems: {source} -> {destination}. '
            'Before starting launch, set ROS_LOG_DIR to a directory on the same '
            'filesystem as data_dir. Original logs remain at the source path.',
        ) from error
    source.symlink_to(destination, target_is_directory=True)
    return destination


def recorder_command(run_dir):
    return ['ros2', 'bag', 'record', '--all-topics', '--include-hidden-topics',
            '--exclude-topic-types', 'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
            '--use-sim-time', '--disable-keyboard-controls', '-s', 'mcap',
            '-o', str(Path(run_dir) / 'rosbag')]
