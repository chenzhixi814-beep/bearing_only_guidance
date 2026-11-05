#!/usr/bin/env python3
"""Evaluate PX4 estimates against synchronized Gazebo truth JSONL records.

The input is deliberately normalized JSONL so it can be exported from a bag or
another recorder without changing any live ROS/PJ topic. See docs for schema.
"""
import argparse
import bisect
import json
import math
from pathlib import Path


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(v):
    return math.sqrt(dot(v, v))


def mat_vec(m, v):
    return [dot(row, v) for row in m]


def transpose(m):
    return [list(row) for row in zip(*m)]


def quat_normalize(q):
    n = norm(q)
    if not math.isfinite(n) or n < 1e-12:
        raise ValueError('invalid quaternion')
    return [x / n for x in q]


def quat_rotate(q, v):
    # Hamilton quaternion in xyzw order.
    x, y, z, w = q
    u = [x, y, z]
    uv = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]]
    uuv = [u[1]*uv[2]-u[2]*uv[1], u[2]*uv[0]-u[0]*uv[2], u[0]*uv[1]-u[1]*uv[0]]
    return [v[i] + 2 * (w * uv[i] + uuv[i]) for i in range(3)]


def slerp(a, b, t):
    a, b = quat_normalize(a), quat_normalize(b)
    cosine = dot(a, b)
    if cosine < 0:
        b, cosine = [-x for x in b], -cosine
    if cosine > 0.9995:
        return quat_normalize([x + t * (y-x) for x, y in zip(a, b)])
    angle = math.acos(max(-1.0, min(1.0, cosine)))
    scale = math.sin(angle)
    return [math.sin((1-t)*angle)/scale*x + math.sin(t*angle)/scale*y
            for x, y in zip(a, b)]


def interpolate(a, b, t):
    return [x + t * (y-x) for x, y in zip(a, b)]


def _finite_vector(values, field, length=3):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise ValueError(f'{field} must have {length} values')
    result = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{field} must contain only finite numbers')
        result.append(float(value))
    return result


def validate_transform(matrix, translation):
    if not isinstance(matrix, (list, tuple)) or len(matrix) != 3:
        raise ValueError('R_NG must be 3x3 and translation_N_m must have 3 values')
    rows = [_finite_vector(row, 'R_NG row') for row in matrix]
    _finite_vector(translation, 'translation_N_m')
    for i in range(3):
        for j in range(3):
            expected = 1.0 if i == j else 0.0
            if abs(dot(rows[i], rows[j]) - expected) > 1e-5:
                raise ValueError('R_NG must be an orthonormal rotation matrix')
    det = (rows[0][0]*(rows[1][1]*rows[2][2]-rows[1][2]*rows[2][1])
           - rows[0][1]*(rows[1][0]*rows[2][2]-rows[1][2]*rows[2][0])
           + rows[0][2]*(rows[1][0]*rows[2][1]-rows[1][1]*rows[2][0]))
    if abs(det - 1.0) > 1e-5:
        raise ValueError('R_NG must be a proper rotation (determinant +1)')


class TruthMatchError(ValueError):
    pass


def match_truth(samples, times, sim_ns, max_gap_ns):
    index = bisect.bisect_left(times, sim_ns)
    if index < len(times) and times[index] == sim_ns:
        return samples[index], samples[index], 0.0
    if index == 0 or index == len(times):
        raise TruthMatchError('truth bracket unavailable; extrapolation refused')
    left, right = samples[index-1], samples[index]
    gap = times[index] - times[index-1]
    if gap <= 0 or gap > max_gap_ns:
        raise TruthMatchError('truth bracket exceeds max gap')
    return left, right, (sim_ns-times[index-1])/gap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mapping', type=Path, help='JSON calibration and segment mapping')
    parser.add_argument('records', type=Path, help='normalized JSONL truth/estimate records')
    parser.add_argument('--max-gap-ms', type=float, default=30.0)
    args = parser.parse_args()
    if not math.isfinite(args.max_gap_ms) or args.max_gap_ms <= 0:
        parser.error('--max-gap-ms must be finite and positive')

    config = json.loads(args.mapping.read_text())
    transform = config['spatial']
    r_ng, translation = transform['R_NG'], transform['translation_N_m']
    try:
        validate_transform(r_ng, translation)
    except ValueError as exc:
        raise SystemExit(f'{args.mapping}: {exc}')
    r_gn = transpose(r_ng)
    segments = {item['id']: item for item in config['time_segments']}
    truths, estimates = {}, []
    with args.records.open() as stream:
        for line_no, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                record = json.loads(line)
                if record['kind'] == 'truth':
                    key = (record['run_id'], int(record['epoch']))
                    truths.setdefault(key, []).append(record)
                elif record['kind'] == 'estimate':
                    estimates.append(record)
                else:
                    raise ValueError('kind must be truth or estimate')
            except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
                raise SystemExit(f'{args.records}:{line_no}: invalid record: {exc}')
    for rows in truths.values():
        rows.sort(key=lambda item: int(item['stamp_ns']))
    times_by_key = {key: [int(item['stamp_ns']) for item in rows]
                    for key, rows in truths.items()}

    emitted = 0
    for estimate in estimates:
        reason = None
        segment = segments.get(estimate.get('segment_id'))
        if segment is None:
            reason = 'time mapping segment missing'
        elif estimate.get('reset_counters') != segment.get('reset_counters'):
            reason = 'PX4 estimator reset counters do not match calibrated segment'
        elif (estimate.get('run_id') != segment.get('run_id')
              or int(estimate.get('epoch', -1)) != int(segment.get('epoch', -2))):
            reason = 'calibrated segment belongs to a different Gazebo run or epoch'
        else:
            px4_us = int(estimate['timestamp_sample_us'])
            slope = float(segment['px4_us_per_sim_ns'])
            intercept = float(segment['intercept_us'])
            if not math.isfinite(slope) or slope <= 0 or not math.isfinite(intercept):
                reason = 'time mapping invalid'
            else:
                sim_ns = round((px4_us - intercept) / slope)
                if not int(segment['sim_start_ns']) <= sim_ns <= int(segment['sim_end_ns']):
                    reason = 'mapped sample outside calibrated segment'
        truth = None
        if reason is None:
            key = (estimate.get('run_id'), int(estimate.get('epoch', -1)))
            samples = truths.get(key, [])
            times = times_by_key.get(key, [])
            try:
                truth = match_truth(samples, times, sim_ns, args.max_gap_ms * 1e6)
            except TruthMatchError as exc:
                reason = str(exc)

        row = {'kind': 'evaluation', 'run_id': estimate.get('run_id'),
               'epoch': estimate.get('epoch'), 'segment_id': estimate.get('segment_id'),
               'px4_timestamp_sample_us': estimate.get('timestamp_sample_us'),
               'matched_sim_time_ns': sim_ns if reason is None else None,
               'valid': reason is None, 'reason': reason}
        if truth is not None:
            left, right, t = truth
            p_true = interpolate(left['custom_drone']['position_N_m'], right['custom_drone']['position_N_m'], t)
            v_true = interpolate(left['custom_drone']['velocity_N_mps'], right['custom_drone']['velocity_N_mps'], t)
            q_true = slerp(left['custom_drone']['orientation_xyzw'], right['custom_drone']['orientation_xyzw'], t)
            p_n = [float(x) for x in estimate['position_N_m']]
            v_n = [float(x) for x in estimate['velocity_N_mps']]
            p_g = mat_vec(r_gn, [p_n[i]-float(translation[i]) for i in range(3)])
            v_g = mat_vec(r_gn, v_n)
            row['position_error_m'] = [p_g[i]-p_true[i] for i in range(3)]
            row['velocity_error_mps'] = [v_g[i]-v_true[i] for i in range(3)]
            q_est = quat_normalize(estimate['attitude_xyzw'])
            q_true = quat_normalize(q_true)
            # Transform truth axes from Gazebo NED into PX4 local NED.
            errors = []
            for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1]):
                est_axis_n = quat_rotate(q_est, axis)
                true_axis_n = mat_vec(r_ng, quat_rotate(q_true, axis))
                errors.append(math.acos(max(-1.0, min(1.0, dot(est_axis_n, true_axis_n)))))
            row['attitude_axis_error_rad'] = errors
        print(json.dumps(row, allow_nan=False))
        emitted += 1
    if emitted == 0:
        raise SystemExit('no estimate records found')


if __name__ == '__main__':
    main()
