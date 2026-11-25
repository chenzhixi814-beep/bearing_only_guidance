"""Archive shutdown-gate regression tests; no SITL or ROS process is started."""
import json
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from archive_performance_trial import wait_for_shutdown
import pytest


def write_truth_mcap(tmp_path, payload, topic_hash='', schema=''):
    import struct
    import rosbag2_py
    from analyze_performance_trial import _TRUTH_TOPIC, _TRUTH_TYPE

    directory = tmp_path / 'rosbag'
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(0, _TRUTH_TOPIC, _TRUTH_TYPE, 'cdr', [], topic_hash))
    writer.write(_TRUTH_TOPIC, payload, 42)
    writer.close()
    if topic_hash:
        return

    # SequentialWriter embeds the installed schema. Write a minimal MCAP stream
    # so this fixture can carry the old schema or omit the schema altogether.
    def string(value):
        data = value.encode()
        return struct.pack('<I', len(data)) + data

    def record(opcode, payload):
        return struct.pack('<BQ', opcode, len(payload)) + payload

    magic = b'\x89MCAP0\r\n'
    content = record(1, string('ros2') + string('test'))
    if schema:
        content += record(3, struct.pack('<H', 1) + string(_TRUTH_TYPE)
                          + string('ros2msg') + string(schema))
    metadata = string('offered_qos_profiles') + string('[]')
    content += record(4, struct.pack('<HH', 1, int(bool(schema))) + string(_TRUTH_TOPIC)
                      + string('cdr') + struct.pack('<I', len(metadata)) + metadata)
    content += record(5, struct.pack('<HIQQ', 1, 0, 42, 42) + payload)
    content += record(15, struct.pack('<I', 0))
    content += record(2, struct.pack('<QQI', 0, 0, 0))
    next(directory.glob('*.mcap')).write_bytes(magic + content + magic)


def truth_schema(kind):
    return '\n'.join(f'{field_type} {name}' for name, field_type
                     in kind.get_fields_and_field_types().items())


@pytest.mark.parametrize('legacy', [True, False])
@pytest.mark.parametrize('metadata', ['hash', 'none', 'definition'])
def test_analyzer_reads_truth_snapshot_from_mcap(tmp_path, legacy, metadata):
    from bearing_only_guidance_msgs.msg import TruthSnapshotV1, TruthSnapshot
    from rclpy.serialization import serialize_message
    from analyze_performance_trial import analyze, onboard_truth, _LEGACY_TRUTH_HASH, _TRUTH_TOPIC, _TRUTH_TYPE

    sample = TruthSnapshotV1() if legacy else TruthSnapshot(capture_monotonic_ns=12345)
    sample.header.stamp.sec = 3
    sample.custom_drone_valid = sample.target_point_valid = True
    sample.target_point.pose.position.x = 4.0
    current_hash = 'RIHS01_801227f1fbd140b98b963dc12fd9e8c0cca03794a67024025bc16a751ef26af7'
    topic_hash = (_LEGACY_TRUTH_HASH if legacy else current_hash) if metadata == 'hash' else ''
    schema = truth_schema(sample) if metadata == 'definition' else ''
    write_truth_mcap(tmp_path, serialize_message(sample), topic_hash, schema)

    result = analyze(tmp_path, 'target_point')
    assert result['topic_types'][_TRUTH_TOPIC] == _TRUTH_TYPE
    assert result['topic_counts'][_TRUTH_TOPIC] == 1
    assert result['simulation_coverage_ns'][_TRUTH_TOPIC] == [3_000_000_000, 3_000_000_000]
    assert result['invalid_truth_samples'] == 0
    errors = []
    samples, approach, _ = onboard_truth(tmp_path, 'target_point', (12000, 13000), errors)
    assert not errors
    assert samples[0][:3] == (3_000_000_000, 0 if legacy else 12345, [4.0, 0.0, 0.0])
    assert approach['samples'] == (0 if legacy else 1)


def test_analyzer_reports_truncated_current_message(tmp_path):
    from bearing_only_guidance_msgs.msg import TruthSnapshot, TruthSnapshotV1
    from rclpy.serialization import serialize_message
    from analyze_performance_trial import analyze, onboard_truth

    write_truth_mcap(tmp_path, serialize_message(TruthSnapshotV1()), schema=truth_schema(TruthSnapshot))

    with pytest.raises(RuntimeError, match='failed to deserialize'):
        analyze(tmp_path, 'target_point')
    errors = []
    samples, _, _ = onboard_truth(tmp_path, 'target_point', None, errors)
    assert not samples
    assert len(errors) == 1 and errors[0].startswith('truth_mcap:')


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


def test_px4_setpoint_evidence_uses_each_log_sample_once():
    from types import SimpleNamespace
    from analyze_performance_trial import px4_setpoint_matches

    stamp = 1_000_000
    mode = SimpleNamespace(data={'timestamp': [0], **{
        flag: [True] for flag in ('flag_armed', 'flag_control_offboard_enabled',
                                 'flag_control_attitude_enabled', 'flag_control_position_enabled')
    }})
    attitude = SimpleNamespace(name='vehicle_attitude_setpoint', multi_id=0, data={
        'timestamp': [stamp, stamp], 'thrust_body[2]': [-0.4, -0.4],
        **{f'q_d[{i}]': [q, q] for i, q in enumerate([1, 0, 0, 0])}
    })
    position = SimpleNamespace(name='trajectory_setpoint', multi_id=0, data={
        'timestamp': [stamp], 'yaw': [0.0],
        **{f'position[{i}]': [0.0] for i in range(3)}
    })
    log = SimpleNamespace(data_list=[attitude, position], get_dataset=lambda _: mode)
    cycle = dict(sync_offset_ns=0)
    encoded = dict(attitude=[1, 0, 0, 0], thrust=0.4)
    sends = [(dict(tx_id=id_, sent_ns=stamp * 1000, interface='attitude'), encoded, cycle)
             for id_ in (3, 2, 1)]
    assert px4_setpoint_matches(log, sends) == {1: ('attitude', stamp)}
    sends.append((dict(tx_id=4, sent_ns=stamp * 1000, interface='position'),
                  dict(position=[0, 0, 0], yaw=0), cycle))
    attitude.data['timestamp'] = [stamp - 10, stamp - 1]
    assert px4_setpoint_matches(log, sends) == {
        1: ('attitude', stamp - 1), 2: ('attitude', stamp - 10), 4: ('position', stamp)
    }
