"""Archive shutdown-gate regression tests; no SITL or ROS process is started."""
import json
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from archive_performance_trial import wait_for_shutdown
import pytest


@pytest.mark.parametrize('legacy', [True, False])
def test_analyzer_reads_truth_snapshot_from_mcap(tmp_path, legacy):
    import rosbag2_py
    from bearing_only_guidance_msgs.msg import TruthSnapshotV1, TruthSnapshot
    from rclpy.serialization import serialize_message
    from analyze_performance_trial import analyze, _LEGACY_TRUTH_HASH, _TRUTH_TOPIC, _TRUTH_TYPE

    sample = TruthSnapshotV1() if legacy else TruthSnapshot(capture_monotonic_ns=12345)
    sample.header.stamp.sec = 3
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(
        0, _TRUTH_TOPIC, _TRUTH_TYPE, 'cdr', [], _LEGACY_TRUTH_HASH if legacy else ''))
    writer.write(_TRUTH_TOPIC, serialize_message(sample), 42)
    writer.close()

    result = analyze(tmp_path, 'target_point')
    assert result['topic_types'][_TRUTH_TOPIC] == _TRUTH_TYPE
    assert result['topic_counts'][_TRUTH_TOPIC] == 1
    assert result['simulation_coverage_ns'][_TRUTH_TOPIC] == [3_000_000_000, 3_000_000_000]
    assert result['invalid_truth_samples'] == 1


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


def test_onboard_report_marks_missing_evidence_and_does_not_modify_session(tmp_path):
    from analyze_performance_trial import analyze_onboard_session

    (tmp_path / 'session-status.json').write_text(json.dumps({
        'cleanup_complete': False, 'shutdown_errors': [{'component': 'camera ros_gz_bridge', 'returncode': -11}]
    }))
    before = list(tmp_path.iterdir())
    report = analyze_onboard_session(tmp_path)
    assert 'missing_px4_ulog' in report['errors']
    assert not report['sitl_evidence_complete']
    assert not report['checks']['px4_adopted_attitude']
    assert not report['checks']['cleanup_complete']
    assert report['shutdown_errors'][0]['returncode'] == -11
    assert list(tmp_path.iterdir()) == before


def test_px4_setpoint_evidence_checks_clock_mode_and_values():
    from types import SimpleNamespace
    from analyze_performance_trial import px4_setpoint_matches

    mode = SimpleNamespace(data={
        'timestamp': [0, 900_000, 1_100_000], 'flag_armed': [0, 1, 1],
        'flag_control_offboard_enabled': [0, 1, 0], 'flag_control_attitude_enabled': [0, 1, 1]
    })
    attitude = SimpleNamespace(name='vehicle_attitude_setpoint', multi_id=0, data={
        'timestamp': [1_000_000], 'q_d[0]': [-1.0], 'q_d[1]': [0.0],
        'q_d[2]': [0.0], 'q_d[3]': [0.0], 'thrust_body[2]': [-0.4]
    })
    log = SimpleNamespace(data_list=[attitude], get_dataset=lambda _: mode)
    sent = dict(tx_id=3, sent_ns=2_000_000_000, interface='attitude')
    encoded = dict(attitude=[1, 0, 0, 0], thrust=0.4)
    cycle = dict(sync_offset_ns=-1_000_000_000)
    assert px4_setpoint_matches(log, [(sent, encoded, cycle)]) == {3: ('attitude', 1_000_000)}
    assert not px4_setpoint_matches(log, [(sent, dict(encoded, thrust=0.5), cycle)])
    assert not px4_setpoint_matches(log, [(sent, encoded, dict(sync_offset_ns=0))])
    mode.data['flag_control_offboard_enabled'][1] = 0
    assert not px4_setpoint_matches(log, [(sent, encoded, cycle)])
