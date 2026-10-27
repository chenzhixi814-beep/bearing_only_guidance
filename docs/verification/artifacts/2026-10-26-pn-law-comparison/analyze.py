"""Read-only ULog comparison of fixed-forward PN and closing-speed PN."""
from pathlib import Path
import json
import numpy as np
from pyulog import ULog
from scipy.spatial.transform import Rotation

SESSIONS = {
    'closing_speed_allocation': Path('/home/lazzzy/.ros/log/2026-10-26-02-48-18-685727-lazzy-3458566'),
    'fixed_forward_20': Path('/home/lazzzy/.ros/log/2026-10-26-03-27-12-236390-lazzy-3513063'),
}

def latest_at(data, stamp):
    return max(0, int(np.searchsorted(data['timestamp'], stamp, side='right')) - 1)

def analyze(name, session):
    path = next((session / 'px4_rootfs/log').rglob('*.ulg'))
    log = ULog(str(path))
    gt = log.get_dataset('vehicle_local_position_groundtruth').data
    sp = log.get_dataset('trajectory_setpoint').data
    mode = log.get_dataset('vehicle_control_mode').data
    active = np.where(mode['flag_armed'] & mode['flag_control_offboard_enabled'])[0]
    start = int(mode['timestamp'][active[0]])
    end = min(int(log.last_timestamp), start + 120_000_000)
    indexes = np.where((gt['timestamp'] >= start) & (gt['timestamp'] <= end))[0]
    positions = np.array([gt[k][indexes] for k in ('x', 'y', 'z')]).T
    velocities = np.array([gt[k][indexes] for k in ('vx', 'vy', 'vz')]).T
    relative = np.array([0., 0., -50.]) - positions
    ranges = np.linalg.norm(relative, axis=1)
    los = relative / ranges[:, None]
    closing = np.sum(velocities * los, axis=1)
    tangential = np.sqrt(np.maximum(0., np.sum(velocities**2, axis=1) - closing**2))
    speed = np.linalg.norm(velocities, axis=1)
    samples = []
    for dt in (0, 10, 30, 60, 90, 110):
        stamp = start + dt * 1_000_000
        i = latest_at(gt, stamp)
        j = latest_at(sp, stamp)
        p = np.array([gt[k][i] for k in ('x', 'y', 'z')])
        v = np.array([gt[k][i] for k in ('vx', 'vy', 'vz')])
        r = np.array([0., 0., -50.]) - p
        u = r / np.linalg.norm(r)
        vc = float(v @ u)
        vt = float(np.sqrt(max(0., v @ v - vc**2)))
        a = np.array([sp[f'acceleration[{k}]'][j] for k in range(3)])
        samples.append(dict(seconds_after_offboard=dt, range_m=float(np.linalg.norm(r)),
                            closing_speed_m_s=vc, tangential_speed_m_s=vt,
                            commanded_forward_m_s2=float(a @ u),
                            centripetal_requirement_m_s2=vt**2 / np.linalg.norm(r)))
    result = dict(session=str(session), ulog=str(path),
                  offboard_start_s=(start-log.start_timestamp)/1e6,
                  range_min_max_m=[float(ranges.min()), float(ranges.max())],
                  closing_min_max_m_s=[float(closing.min()), float(closing.max())],
                  tangential_min_max_m_s=[float(tangential.min()), float(tangential.max())],
                  speed_max_m_s=float(speed.max()), samples=samples)
    if name == 'fixed_forward_20':
        fd = log.get_dataset('failure_detector_status').data
        attitude = log.get_dataset('vehicle_attitude').data
        desired = log.get_dataset('vehicle_attitude_setpoint').data
        def pitch(data, field):
            q = np.array([data[f'{field}[{i}]'] for i in range(4)]).T
            return Rotation.from_quat(q[:, [1, 2, 3, 0]]).as_euler('xyz', degrees=True)[:, 1]
        flags = np.where(fd['fd_pitch'])[0]
        result['pitch_failure'] = dict(
            FD_FAIL_P_deg=log.initial_parameters['FD_FAIL_P'],
            FD_FAIL_P_TTRI_s=log.initial_parameters['FD_FAIL_P_TTRI'],
            MPC_TILTMAX_AIR_deg=log.initial_parameters['MPC_TILTMAX_AIR'],
            first_flag_s=(fd['timestamp'][flags[0]]-log.start_timestamp)/1e6,
            flagged_samples=len(flags),
            max_abs_actual_pitch_deg=float(np.max(np.abs(pitch(attitude, 'q')))),
            max_abs_setpoint_pitch_deg=float(np.max(np.abs(pitch(desired, 'q_d')))))
    return result

results = {name: analyze(name, path) for name, path in SESSIONS.items()}
Path(__file__).with_name('summary.json').write_text(json.dumps(results, indent=2)+'\n')
for name, result in results.items():
    print(name, 'range', result['range_min_max_m'], 'closing', result['closing_min_max_m_s'],
          'max speed', result['speed_max_m_s'])
