"""Recording must be opt-in, preserve open logs, and exclude image payloads."""
import errno
import json
import os
from pathlib import Path
import sys
import tempfile

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from session_recording import default_data_dir, relocate_session, recorder_command


def test_relocation_preserves_open_handler(tmp_path):
    old = tmp_path/'ros'/'session'
    old.mkdir(parents=True)
    with (old/'launch.log').open('w') as stream:
        stream.write('before\n'); stream.flush()
        new = relocate_session(old, tmp_path/'project'/'data')
        stream.write('after\n'); stream.flush()
    assert old.is_symlink()
    assert (new/'launch.log').read_text() == 'before\nafter\n'
    assert relocate_session(old, tmp_path/'project'/'data') == new


def test_source_default_and_raw_command(tmp_path):
    (tmp_path/'build_provenance.json').write_text(json.dumps({'source': {'root_at_build': '/project'}}))
    assert default_data_dir(tmp_path) == '/project/data/sessions'
    cmd = recorder_command(tmp_path)
    assert '--all-topics' in cmd and '--include-hidden-topics' in cmd
    index = cmd.index('--exclude-topic-types')
    assert cmd[index + 1:index + 3] == [
        'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage']
    assert '--use-sim-time' in cmd and str(tmp_path/'rosbag') in cmd


@pytest.mark.parametrize('existing', ['empty', 'populated', 'dangling_symlink'])
def test_relocation_rejects_existing_destination(tmp_path, existing):
    old = tmp_path/'ros'/'session'
    old.mkdir(parents=True)
    (old/'launch.log').write_text('original')
    root = tmp_path/'data'
    root.mkdir()
    destination = root/old.name
    if existing == 'dangling_symlink':
        destination.symlink_to(root/'missing')
    else:
        destination.mkdir()
        if existing == 'populated':
            (destination/'launch.log').write_text('existing')
    with pytest.raises(FileExistsError):
        relocate_session(old, root)
    assert not old.is_symlink()
    assert (old/'launch.log').read_text() == 'original'
    if existing == 'populated':
        assert (destination/'launch.log').read_text() == 'existing'
    elif existing == 'empty':
        assert list(destination.iterdir()) == []
    else:
        assert destination.is_symlink()


def assert_cross_device_rejected(old, root):
    old.mkdir(parents=True)
    with (old/'launch.log').open('w') as stream:
        stream.write('before\n'); stream.flush()
        with pytest.raises(OSError) as caught:
            relocate_session(old, root)
        assert caught.value.errno == errno.EXDEV
        message = str(caught.value)
        assert str(old) in message and str(root/old.name) in message
        assert 'ROS_LOG_DIR' in message and 'data_dir' in message
        assert 'Before starting launch' in message
        assert old.is_dir() and not old.is_symlink()
        assert not (root/old.name).exists()
        assert not (root/old.name).is_symlink()
        stream.write('after\n'); stream.flush()
    assert (old/'launch.log').read_text() == 'before\nafter\n'


def test_cross_device_error_preserves_open_handler(tmp_path, monkeypatch):
    def fail_rename(source, destination):
        raise OSError(errno.EXDEV, 'Invalid cross-device link')
    monkeypatch.setattr('session_recording.os.rename', fail_rename)
    assert_cross_device_rejected(tmp_path/'ros'/'session', tmp_path/'data')


def test_real_cross_device_relocation(tmp_path):
    shared_memory = Path('/dev/shm')
    if not shared_memory.is_dir() or shared_memory.stat().st_dev == tmp_path.stat().st_dev:
        pytest.skip('No second filesystem available at /dev/shm')
    if not os.access(shared_memory, os.W_OK | os.X_OK):
        pytest.skip('/dev/shm is not writable')
    with tempfile.TemporaryDirectory(prefix='session-relocation-', dir=shared_memory) as directory:
        assert_cross_device_rejected(tmp_path/'ros'/'session', Path(directory))


def test_other_rename_errors_propagate(tmp_path, monkeypatch):
    old = tmp_path/'ros'/'session'
    old.mkdir(parents=True)
    error = PermissionError(errno.EACCES, 'Permission denied')
    def fail_rename(source, destination):
        raise error
    monkeypatch.setattr('session_recording.os.rename', fail_rename)
    with pytest.raises(PermissionError) as caught:
        relocate_session(old, tmp_path/'data')
    assert caught.value is error
    assert old.is_dir() and not old.is_symlink()


def test_launch_recording_opt_in():
    source = (Path(__file__).resolve().parents[1]/'launch/sitl.launch.py').read_text()
    assert "DeclareLaunchArgument('record_data', default_value='false'" in source
