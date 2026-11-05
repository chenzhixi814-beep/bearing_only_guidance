import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from landing_acceptance import evaluate_landing


MS = 1_000_000
S = 1_000_000_000


def truth(ns, *, run='run-a', epoch=0, position=(0., 0., 0.),
          velocity=(0., 0., 0.), quaternion=(0., 0., 0., 1.),
          valid=True, header_ns=None, drop_valid=False):
    header_ns = ns if header_ns is None else header_ns
    sec, nanosec = divmod(header_ns, S)
    message = dict(
        header=dict(stamp=dict(sec=sec, nanosec=nanosec), frame_id='gazebo_world_ned'),
        run_id=run, epoch=epoch,
        custom_drone=dict(
            pose=dict(position=dict(x=position[0], y=position[1], z=position[2]),
                      orientation=dict(x=quaternion[0], y=quaternion[1],
                                       z=quaternion[2], w=quaternion[3])),
            twist=dict(linear=dict(x=velocity[0], y=velocity[1], z=velocity[2]))))
    if not drop_valid:
        message['custom_drone_valid'] = valid
    return dict(kind='truth', receipt_sim_ns=ns, message=message)


def land(ns, contact):
    return dict(kind='land', receipt_sim_ns=ns, message=dict(ground_contact=contact))


def write(tmp_path, rows):
    path = tmp_path/'states.jsonl'
    path.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    return path


def dense(*, contact=10*S, disarm=12*S, end=25*S, step=20*MS):
    rows = []
    for ns in range(0, end+step, step):
        rows.append(truth(ns))
    for ns in range(0, end+step, S):
        rows.append(land(ns, ns >= contact))
    return rows


def test_well_formed_50hz_truth_passes(tmp_path):
    path = write(tmp_path, dense())
    result = evaluate_landing(path, 12*S, 5*S)
    assert result['acceptance_passed']
    assert result['contact_sim_ns'] == 10*S
    assert result['window_end_sim_ns'] == 22*S
    assert result['max_tilt_deg'] == pytest.approx(0.)
    assert result['max_horizontal_drift_m'] == pytest.approx(0.)
    assert result['max_horizontal_speed_m_s'] == pytest.approx(0.)


def test_two_sparse_truth_points_fail(tmp_path):
    path = write(tmp_path, [truth(10*S), truth(20*S), land(10*S, True), land(10*S+500*MS, True)])
    result = evaluate_landing(path, 10*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'sampling_gap'


def test_late_first_truth_returns_failure_not_valueerror(tmp_path):
    path = write(tmp_path, [truth(10*S+200*MS+i*20*MS) for i in range(500)]
                + [land(10*S, True), land(10*S+500*MS, True)])
    result = evaluate_landing(path, 10*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'late_first_truth'


def test_empty_metric_window_returns_failure_not_valueerror(tmp_path):
    path = write(tmp_path, [truth(21*S), land(10*S, True), land(10*S+500*MS, True)])
    result = evaluate_landing(path, 10*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'no_truth'


def test_land_contact_requires_consecutive_messages(tmp_path):
    path = write(tmp_path, [truth(10*S), truth(10*S+500*MS),
                            land(10*S, True), land(15*S, True)])
    result = evaluate_landing(path, 10*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'missing_sustained_contact'


def test_internal_truth_gap_fails(tmp_path):
    rows = dense()
    rows = [row for row in rows if not (14*S <= row['receipt_sim_ns'] <= 14*S+200*MS)]
    path = write(tmp_path, rows)
    result = evaluate_landing(path, 12*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'sampling_gap'


def test_epoch_zero_is_valid_but_negative_or_non_integer_fails(tmp_path):
    path = write(tmp_path, dense())
    assert evaluate_landing(path, 12*S, 5*S)['acceptance_passed']
    for epoch in (-1, '0'):
        rows = dense()
        for row in rows:
            if row['kind'] == 'truth':
                row['message']['epoch'] = epoch
        path = write(tmp_path, rows)
        assert evaluate_landing(path, 12*S, 5*S)['detail'] == 'invalid_truth_identity'


def test_run_identity_change_fails(tmp_path):
    rows = dense()
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] >= 12*S:
            row['message']['run_id'] = 'run-b'
    path = write(tmp_path, rows)
    result = evaluate_landing(path, 12*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'run_identity_changed'


def test_header_stamp_regression_fails(tmp_path):
    rows = dense()
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] == 12*S:
            row['message']['header']['stamp']['sec'] = 11
            row['message']['header']['stamp']['nanosec'] = 900*MS
    path = write(tmp_path, rows)
    result = evaluate_landing(path, 12*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'non_monotonic_stamp'


def test_zero_and_non_unit_quaternions_fail(tmp_path):
    for quaternion in ((0., 0., 0., 0.), (1., 0., 0., 1.)):
        rows = dense()
        for row in rows:
            if row['kind'] == 'truth' and row['receipt_sim_ns'] == 12*S:
                row['message']['custom_drone']['pose']['orientation'].update(
                    x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3])
        path = write(tmp_path, rows)
        result = evaluate_landing(path, 12*S, 5*S)
        assert not result['acceptance_passed']
        assert result['detail'] == 'invalid_attitude'


def test_invalid_and_missing_validity_fail(tmp_path):
    for drop in (False, True):
        rows = dense()
        for row in rows:
            if row['kind'] == 'truth' and row['receipt_sim_ns'] == 12*S:
                if drop:
                    row['message'].pop('custom_drone_valid')
                else:
                    row['message']['custom_drone_valid'] = False
        path = write(tmp_path, rows)
        result = evaluate_landing(path, 12*S, 5*S)
        assert not result['acceptance_passed']
        assert result['detail'] == 'invalid_truth'


def test_stale_sample_and_receipt_header_mismatch_fail(tmp_path):
    rows = dense()
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] == 15*S:
            row['message']['header']['stamp']['sec'] = 10
            row['message']['header']['stamp']['nanosec'] = 0
    path = write(tmp_path, rows)
    result = evaluate_landing(path, 12*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == 'stale_sample'


def test_small_receipt_header_offset_within_tolerance_passes(tmp_path):
    for offset in (-200*MS, 200*MS):
        rows = dense()
        for row in rows:
            if row['kind'] == 'truth':
                row['message'] = json.loads(json.dumps(row['message']))
                stamp = row['receipt_sim_ns'] + offset
                row['message']['header']['stamp']['sec'], row['message']['header']['stamp']['nanosec'] = divmod(stamp, S)
        path = write(tmp_path, rows)
        assert evaluate_landing(path, 12*S, 5*S)['acceptance_passed']


def test_drift_and_speed_are_checked_separately(tmp_path):
    for field, value in (('position', (0.3, 0., 0.)), ('velocity', (0.3, 0., 0.))):
        rows = dense()
        for row in rows:
            if row['kind'] == 'truth' and row['receipt_sim_ns'] == 12*S:
                if field == 'position':
                    row['message']['custom_drone']['pose']['position']['x'] = value[0]
                else:
                    row['message']['custom_drone']['twist']['linear']['x'] = value[0]
        path = write(tmp_path, rows)
        result = evaluate_landing(path, 12*S, 5*S)
        assert not result['acceptance_passed']
        assert result.get('max_horizontal_drift_m', 0) > .2 or result.get('max_horizontal_speed_m_s', 0) > .2


def test_tilt_outside_window_is_ignored_and_inside_window_fails(tmp_path):
    rows = dense()
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] == 23*S:
            row['message']['custom_drone']['pose']['orientation'].update(x=1., w=0.)
    path = write(tmp_path, rows)
    assert evaluate_landing(path, 12*S, 5*S)['acceptance_passed']
    rows = dense()
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] == 21*S:
            row['message']['custom_drone']['pose']['orientation'].update(x=1., w=0.)
    path = write(tmp_path, rows)
    assert not evaluate_landing(path, 12*S, 5*S)['acceptance_passed']


def test_window_end_uses_later_of_contact_and_disarm(tmp_path):
    rows = dense(contact=10*S, disarm=15*S, end=26*S)
    for row in rows:
        if row['kind'] == 'truth' and row['receipt_sim_ns'] == 24*S:
            row['message']['custom_drone']['pose']['position']['x'] = .5
    path = write(tmp_path, rows)
    result = evaluate_landing(path, 15*S, 5*S)
    assert not result['acceptance_passed']
    assert result['window_end_sim_ns'] == 25*S
    assert result['max_horizontal_drift_m'] == pytest.approx(.5)


def test_malformed_json_returns_structured_failure(tmp_path):
    path = tmp_path/'states.jsonl'
    path.write_text('{\n')
    result = evaluate_landing(path, 10*S, 5*S)
    assert not result['acceptance_passed']
    assert result['reason'] == 'invalid states.jsonl'


@pytest.mark.parametrize('kind', ['land', 'truth'])
@pytest.mark.parametrize('receipt', [None, 'invalid', float('nan'), True])
def test_invalid_receipt_cannot_be_silently_skipped(tmp_path, kind, receipt):
    rows = dense()
    index = next(i for i, row in enumerate(rows)
                 if row['kind'] == kind and row['receipt_sim_ns'] == 10*S)
    invalid = land(10*S, False) if kind == 'land' else truth(10*S, valid=False)
    if receipt is None:
        invalid.pop('receipt_sim_ns')
    else:
        invalid['receipt_sim_ns'] = receipt
    rows.insert(index + 1, invalid)
    result = evaluate_landing(write(tmp_path, rows), 12*S, 5*S)
    assert not result['acceptance_passed']
    assert result['detail'] == f'invalid_{kind}_receipt'


def test_guidance_mapping_remains_coupled():
    import yaml
    package = Path(__file__).resolve().parents[1]
    limits = yaml.safe_load((package/'config/guidance.yaml').read_text())
    assert limits['acceleration_decoupled'] is False
