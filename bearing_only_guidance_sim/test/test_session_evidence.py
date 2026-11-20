"""Acceptance evidence gates: requested vs effective, cleanup, exit integrity."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from backend_selection import (effective_mismatch, expected_component_states,
                               resolve_backends)
from onboard_backend import evidence_status, final_exit_code, recorded_exit
from session_lifecycle import SessionLifecycle, cleanup_complete


def test_clean_shutdown_flag_alone_is_not_cleanup_complete():
    status = {
        'shutdown_complete': False,
        'clean_shutdown': True,
        'pending_components': ['board'],
        'shutdown_errors': [],
        'first_failure': None,
    }
    assert cleanup_complete(status) is False


def test_pending_component_blocks_then_exit_completes_cleanup():
    lifecycle = SessionLifecycle(['board'])
    lifecycle.process_started('board')
    lifecycle.shutdown()
    status = lifecycle.status()
    assert status['clean_shutdown'] is True
    assert status['shutdown_complete'] is False
    assert status['cleanup_complete'] is False
    assert status['pending_components'] == ['board']
    assert cleanup_complete(status) is False
    lifecycle.process_exit('board', 0)
    status = lifecycle.status()
    assert status['shutdown_complete'] is True
    assert status['cleanup_complete'] is True
    assert cleanup_complete(status) is True


def test_start_failure_and_forced_exit_are_not_clean():
    failed = SessionLifecycle(['board'])
    failed.process_start_failed('board')
    failed.shutdown()
    assert cleanup_complete(failed.status()) is False

    forced = SessionLifecycle(['board'])
    forced.process_started('board')
    forced.shutdown()
    forced.process_exit('board', -9)
    status = forced.status()
    assert status['shutdown_errors']
    assert cleanup_complete(status) is False


def test_cleanup_complete_rejects_errors_or_failure():
    base = {
        'shutdown_complete': True,
        'clean_shutdown': True,
        'pending_components': [],
        'shutdown_errors': [],
        'first_failure': None,
    }
    assert cleanup_complete(base) is True
    assert cleanup_complete(dict(base, shutdown_errors=[{'component': 'x'}])) is False
    assert cleanup_complete(dict(base, first_failure={'component': 'x'})) is False
    assert cleanup_complete(dict(base, clean_shutdown=False)) is False
    assert cleanup_complete(None) is False


def test_requested_onboard_does_not_accept_ros_components_as_effective():
    backends = resolve_backends(
        guidance_backend='onboard', enable_guidance=True,
        enable_los_estimator=True, enable_seeker=True, los_required=True)
    expected = expected_component_states(backends)
    assert expected == {
        'guidance_node': False,
        'los_estimator': False,
        'sim_seeker': True,
        'onboard_backend': True,
    }
    assert effective_mismatch(
        expected, {'sim_seeker': 'running', 'onboard_backend': 'running'}) == []
    issues = effective_mismatch(
        expected, {'guidance_node': 'running', 'sim_seeker': 'running',
                   'onboard_backend': 'running'})
    assert 'guidance_node_unexpected' in issues
    assert 'onboard_backend_not_started' in effective_mismatch(
        expected, {'sim_seeker': 'running'})
    assert 'los_estimator_unexpected' in effective_mismatch(
        expected, {'sim_seeker': 'running', 'onboard_backend': 'running'},
        [{'component': 'los_estimator', 'returncode': 0}])


def test_requested_ros_does_not_accept_onboard_component_as_effective():
    backends = resolve_backends(
        guidance_backend='ros', enable_guidance=True,
        enable_los_estimator=False, enable_seeker=True, los_required=True)
    expected = expected_component_states(backends)
    assert expected['guidance_node'] and expected['los_estimator']
    assert not expected['onboard_backend']
    assert effective_mismatch(
        expected, {'guidance_node': 'running', 'los_estimator': 'running',
                   'sim_seeker': 'running'}) == []
    assert 'onboard_backend_unexpected' in effective_mismatch(
        expected, {'guidance_node': 'running', 'los_estimator': 'running',
                   'sim_seeker': 'running', 'onboard_backend': 'running'})


def write_stop(session, result=0, extra=()):
    session.mkdir(parents=True, exist_ok=True)
    rows = [{'type': 'control_ready'}]
    rows.extend(extra)
    rows.append({'type': 'control_stop', 'result': result})
    (session / 'control.jsonl').write_text(
        ''.join(json.dumps(row) + '\n' for row in rows))


def test_evidence_requires_control_stop_and_consistent_exit(tmp_path):
    clean = tmp_path / 'clean'
    write_stop(clean)
    ok, reasons, stop = evidence_status(clean, 0)
    assert ok and reasons == [] and stop['result'] == 0

    ok, reasons, _ = evidence_status(clean, 7)
    assert not ok
    assert 'child_exit_7' in reasons and 'exit_code_mismatch' in reasons

    restore = tmp_path / 'restore'
    write_stop(restore, result=1)
    ok, reasons, _ = evidence_status(restore, 0)
    assert not ok and 'control_stop_result_1' in reasons

    missing = tmp_path / 'missing'
    ok, reasons, stop = evidence_status(missing, 0)
    assert not ok and 'control_stop_missing' in reasons and stop is None

    ok, reasons, _ = evidence_status(missing, None)
    assert not ok
    assert 'child_exit_missing' in reasons and 'control_stop_missing' in reasons


def test_exit_code_is_preserved_and_used():
    assert recorded_exit(None) == 1
    assert recorded_exit(0) == 0
    assert recorded_exit(7) == 7
    assert recorded_exit(-9) == 137
    assert final_exit_code(0, True) == 0
    assert final_exit_code(0, False) == 1
    assert final_exit_code(7, True) == 7
    assert final_exit_code(-9, False) == 137
