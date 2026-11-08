#!/usr/bin/env python3
"""Read MCAP/ULog offline, recompute first-pass metrics; never grants flight acceptance."""
import argparse
import csv
import hashlib
import json
import math
import yaml
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from first_approach import FirstApproach


def analyze(directory, target, active_start_ns=None, response=False):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory/'rosbag'), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if active_start_ns is None:
        summary_path = directory/'diagnostics.jsonl.summary.json'
        if summary_path.exists():
            active_start_ns = json.loads(summary_path.read_text()).get('active_start_ns')
    counts = {}; coverage = {}; sim_coverage = {}; rows = []; approach = FirstApproach()
    missing_truth = 0; errors = []
    while reader.has_next():
        topic, data, received = reader.read_next()
        counts[topic] = counts.get(topic, 0)+1
        coverage.setdefault(topic, [received, received])[1] = received
        msg = deserialize_message(data, get_message(types[topic]))
        sim_stamp = None
        if hasattr(msg, 'header'):
            sim_stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        elif hasattr(msg, 'timestamp'):
            sim_stamp = int(msg.timestamp)*1000
        elif topic == '/clock':
            sim_stamp = msg.clock.sec*10**9+msg.clock.nanosec
        elif topic == '/sim/guidance/constraints':
            sim_stamp = json.loads(msg.data).get('stamp_ns')
        if sim_stamp is not None:
            sim_coverage.setdefault(topic, [sim_stamp, sim_stamp])[1] = sim_stamp
        if topic != '/sim/truth/snapshot': continue
        if not msg.custom_drone_valid or not getattr(msg, target+'_valid'):
            missing_truth += 1
            continue
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        own, other = msg.custom_drone, getattr(msg, target)
        r = [getattr(other.pose.position, a)-getattr(own.pose.position, a) for a in 'xyz']
        v = [getattr(other.twist.linear, a)-getattr(own.twist.linear, a) for a in 'xyz']
        distance = math.hypot(*r)
        closing = -sum(a*b for a, b in zip(r, v))/distance if distance else 0.
        speed = math.hypot(own.twist.linear.x, own.twist.linear.y)
        rows.append([stamp, distance, closing, speed, own.twist.linear.z, own.pose.position.z])
        if active_start_ns is not None and stamp >= active_start_ns:
            try: approach.update(stamp, r, v, (msg.run_id, msg.epoch))
            except ValueError as exc: errors.append(str(exc))
    with (directory/'metrics.csv').open('w') as stream:
        writer = csv.writer(stream); writer.writerow(['stamp_ns','range_m','closing_m_s','own_horizontal_speed_m_s','own_vertical_speed_m_s','own_down_m']); writer.writerows(rows)
    snapshots = sorted((directory/'parameters').rglob('guidance.resolved.yaml'))
    interfaces = sorted((directory/'parameters').rglob('guidance_interface.resolved.json'))
    legacy = sorted((directory/'parameters').rglob('command_mode.resolved.json'))
    if interfaces:
        command_mode = json.loads(interfaces[0].read_text())['interface']
    elif legacy:
        command_mode = json.loads(legacy[0].read_text())['command_mode']
    else:
        command_mode = (yaml.safe_load(snapshots[0].read_text()).get('command_mode', 'attitude')
                        if snapshots else 'attitude')
    required = ['/clock','/sim/truth/snapshot','/fmu/out/vehicle_local_position_v1','/fmu/out/vehicle_attitude']
    if response:
        required += ['/fmu/out/vehicle_attitude_setpoint_v1']
    else:
        control_topic = ('/fmu/in/vehicle_attitude_setpoint_v1' if command_mode == 'attitude'
                         else '/fmu/in/trajectory_setpoint')
        required += ['/sim/guidance/status','/sim/guidance/constraints','/fmu/in/offboard_control_mode',control_topic]
    ulogs = []
    for path in directory.rglob('*.ulg'):
        item = dict(path=str(path.relative_to(directory)), parsed=False)
        try:
            from pyulog import ULog
            log = ULog(str(path))
            parameter_path = path.with_suffix('.parameters.json')
            parameter_path.write_text(json.dumps(log.initial_parameters, indent=2, default=float)+'\n')
            event_path = path.with_suffix('.events.csv')
            with event_path.open('w') as stream:
                writer = csv.writer(stream); writer.writerow(['timestamp_us','level','message'])
                writer.writerows((m.timestamp, m.log_level, m.message) for m in log.logged_messages)
            item.update(parsed=True, datasets=len(log.data_list), start_us=int(log.start_timestamp), last_us=int(log.last_timestamp))
        except Exception as exc: item['error'] = repr(exc)
        ulogs.append(item)
    snapshot_path = directory/'parameters/snapshot.json'
    parameter_snapshot = json.loads(snapshot_path.read_text()) if snapshot_path.is_file() else dict(complete=False, missing=['parameters/snapshot.json'])
    result = dict(command_mode=command_mode, parameter_snapshot=parameter_snapshot, acceptance_passed=False, reason='offline_data_validation_only', topic_counts=counts,
                  topic_types=types, receipt_coverage_ns=coverage, simulation_coverage_ns=sim_coverage, missing_topics=[t for t in required if not counts.get(t)],
                  invalid_truth_samples=missing_truth, errors=errors, ulogs=ulogs,
                  first_approach=approach.result() if active_start_ns is not None else None,
                  first_approach_start_ns=active_start_ns)
    crossing = approach.crossing_ns
    result['first_approach_coverage_complete'] = bool(crossing and active_start_ns is not None and
        all(t in sim_coverage and sim_coverage[t][0] <= active_start_ns and
            sim_coverage[t][1] >= crossing+2_000_000_000 for t in required))
    result['online_offline_sampled_minimum_agrees'] = None
    summary_path = directory/'diagnostics.jsonl.summary.json'
    if summary_path.exists() and approach.minimum:
        online = json.loads(summary_path.read_text()).get('first_approach', {}).get('sampled_minimum')
        if online:
            result['online_offline_sampled_minimum_agrees'] = abs(online['range_m']-approach.minimum['range_m']) <= 1e-6
    result['raw_data_readable'] = not result['missing_topics'] and not errors and bool(ulogs) and all(u['parsed'] for u in ulogs)
    if rows:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        t = [(row[0]-rows[0][0])/1e9 for row in rows]
        fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        for ax, index, label in zip(axes, (1,3,5), ('Range (m)','Horizontal speed (m/s)','Down position (m)')):
            ax.plot(t, [row[index] for row in rows]); ax.set_ylabel(label); ax.grid(True)
        axes[-1].set_xlabel('Simulation time since first truth sample (s)')
        fig.tight_layout(); fig.savefig(directory/'overview.png'); plt.close(fig)
    (directory/'offline-results.json').write_text(json.dumps(result, indent=2)+'\n')
    files = []
    for path in sorted(directory.rglob('*')):
        if path.is_file() and not path.is_symlink() and path.name != 'integrity.json':
            digest = hashlib.sha256()
            with path.open('rb') as stream:
                for block in iter(lambda: stream.read(1024*1024), b''): digest.update(block)
            files.append(dict(path=str(path.relative_to(directory)),size=path.stat().st_size,sha256=digest.hexdigest()))
    (directory/'integrity.json').write_text(json.dumps(files, indent=2)+'\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--target', choices=('target_point','target_drone'), default='target_point')
    parser.add_argument('--active-start-ns', type=int)
    parser.add_argument('--response', action='store_true')
    args = parser.parse_args()
    print(json.dumps(analyze(args.directory,args.target,args.active_start_ns,args.response),indent=2))


if __name__ == '__main__': main()
