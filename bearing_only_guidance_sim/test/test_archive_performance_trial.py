"""Archive shutdown-gate regression tests; no SITL or ROS process is started."""
import json
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from archive_performance_trial import wait_for_shutdown


def write_status(directory, payload):
    (directory/'session-status.json').write_text(json.dumps(payload))


def test_complete_status_is_accepted(tmp_path):
    write_status(tmp_path, {'status': 'stopped', 'shutdown_complete': True})
    status, complete, unknown = wait_for_shutdown(tmp_path, .5, .01)
    assert complete is True
    assert unknown is False
    assert status['shutdown_complete'] is True


def test_completion_on_final_deadline_read_is_accepted(tmp_path, monkeypatch):
    import archive_performance_trial as archive
    clock = iter([0., 0., 1.])
    statuses = iter([{'shutdown_complete': False}, {'shutdown_complete': True}])
    monkeypatch.setattr(archive.time, 'monotonic', lambda: next(clock))
    monkeypatch.setattr(archive.time, 'sleep', lambda _seconds: None)
    monkeypatch.setattr(archive, 'read_status', lambda _path: next(statuses))
    status, complete, unknown = wait_for_shutdown(tmp_path, 1.)
    assert status['shutdown_complete'] is True
    assert complete is True
    assert unknown is False


def test_failed_session_can_still_be_complete(tmp_path):
    write_status(tmp_path, {'status': 'failed', 'shutdown_complete': True})
    _status, complete, unknown = wait_for_shutdown(tmp_path, .5, .01)
    assert complete is True
    assert unknown is False


def test_request_only_status_times_out_incomplete(tmp_path):
    write_status(tmp_path, {'status': 'stopped', 'shutdown_complete': False})
    status, complete, unknown = wait_for_shutdown(tmp_path, .05, .01)
    assert complete is False
    assert unknown is False
    assert status['shutdown_complete'] is False


def test_missing_file_times_out_unknown(tmp_path):
    status, complete, unknown = wait_for_shutdown(tmp_path, .05, .01)
    assert status is None
    assert complete is False
    assert unknown is True


def test_partial_json_then_complete_status(tmp_path):
    path = tmp_path/'session-status.json'
    path.write_text('{"status":')
    def writer():
        time.sleep(.03)
        path.write_text(json.dumps({'status': 'stopped', 'shutdown_complete': True}))
    thread = threading.Thread(target=writer)
    thread.start()
    _status, complete, unknown = wait_for_shutdown(tmp_path, .5, .01)
    thread.join()
    assert complete is True
    assert unknown is False


def test_legacy_status_without_completion_field_is_immediate_unknown(tmp_path):
    write_status(tmp_path, {'status': 'stopped'})
    started = time.monotonic()
    _status, complete, unknown = wait_for_shutdown(tmp_path, 5., .01)
    assert complete is False
    assert unknown is True
    assert time.monotonic()-started < 1.


def test_only_the_specified_session_file_is_read(tmp_path):
    nested = tmp_path/'other_session'
    nested.mkdir()
    write_status(nested, {'status': 'stopped', 'shutdown_complete': True})
    _status, complete, unknown = wait_for_shutdown(tmp_path, .05, .01)
    assert complete is False
    assert unknown is True
