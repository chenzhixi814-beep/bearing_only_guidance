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
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from first_approach import FirstApproach


_TRUTH_TOPIC = '/sim/truth/snapshot'
_TRUTH_TYPE = 'bearing_only_guidance_msgs/msg/TruthSnapshot'
_LEGACY_TRUTH_TYPE = 'bearing_only_guidance_msgs/msg/TruthSnapshotV1'
_LEGACY_TRUTH_HASH = 'RIHS01_c7d2b5fcb4815c7d21ccbbe6f9c99dd3dacedc889278156e20f8bd668d52a592'


def recorded_message_type_names(reader):
    topics = reader.get_all_topics_and_types()
    definitions = {definition.topic_type: definition
                   for definition in reader.get_all_message_definitions()}
    types = {}
    for topic in topics:
        definition = definitions.get(topic.type)
        recorded_hash = topic.type_description_hash or (definition.type_hash if definition else '')
        kind = topic.type
        if topic.name == _TRUTH_TOPIC and topic.type == _TRUTH_TYPE:
            if recorded_hash == _LEGACY_TRUTH_HASH:
                kind = _LEGACY_TRUTH_TYPE
            elif not recorded_hash:
                kind = None  # No layout identified yet.
                if definition and definition.encoding == 'ros2msg':
                    root = definition.encoded_message_definition.split('\n===', 1)[0]
                    fields = [line.split('#', 1)[0].split() for line in root.splitlines()]
                    fields = [('boolean' if field[0] == 'bool' else field[0], field[1])
                              for field in fields if len(field) == 2]
                    for candidate in (_TRUTH_TYPE, _LEGACY_TRUTH_TYPE):
                        expected = get_message(candidate).get_fields_and_field_types()
                        if fields == [(field_type, name) for name, field_type in expected.items()]:
                            kind = candidate
                            break
        types[topic.name] = kind
    return types


def decode_recorded_message(data, type_name):
    if type_name is not None:
        return deserialize_message(data, get_message(type_name))
    try:
        return deserialize_message(data, get_message(_TRUTH_TYPE))
    except rclpy_implementation.RMWError as current_error:
        try:
            legacy = deserialize_message(data, get_message(_LEGACY_TRUTH_TYPE))
        except rclpy_implementation.RMWError:
            raise current_error from None
        # A legacy decoder may ignore trailing bytes from a truncated newer sample.
        if len(serialize_message(legacy)) != len(data):
            raise
        return legacy


def analyze(directory, target, active_start_ns=None, response=False):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory/'rosbag'), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    decode_types = recorded_message_type_names(reader)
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
        msg = decode_recorded_message(data, decode_types[topic])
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


def onboard_truth(directory, target, active, errors):
    """Read only synchronous truth; legacy bags still supply simulation-time rates."""
    samples = []
    try:
        if not (directory / 'rosbag').is_dir():
            raise FileNotFoundError('rosbag/ is missing')
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'rosbag'), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        kind = recorded_message_type_names(reader)[_TRUTH_TOPIC]
        reader.set_filter(rosbag2_py.StorageFilter(topics=[_TRUTH_TOPIC]))
        while reader.has_next():
            _, raw, *_ = reader.read_next_ext()
            msg = decode_recorded_message(raw, kind)
            if not msg.custom_drone_valid or not getattr(msg, target + '_valid'):
                continue
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            capture = getattr(msg, 'capture_monotonic_ns', 0)
            own, other = msg.custom_drone, getattr(msg, target)
            position = [getattr(other.pose.position, a) - getattr(own.pose.position, a) for a in 'xyz']
            velocity = [getattr(other.twist.linear, a) - getattr(own.twist.linear, a) for a in 'xyz']
            samples.append((stamp, capture, position, velocity, (msg.run_id, msg.epoch)))
    except (KeyError, OSError, RuntimeError, ValueError) as exc:
        errors.append(f'truth_mcap: {exc}')
    approach = FirstApproach()
    crossing_covered = False
    if active:
        try:
            for stamp, capture, position, velocity, segment in samples:
                if active[0] <= capture <= active[1]:
                    crossing_covered = approach.update(stamp, position, velocity, segment)
        except ValueError as exc:
            errors.append(f'first_approach: {exc}')
    return samples, approach.result(), crossing_covered


def sample_rate(stamps):
    stamps = sorted(set(stamps))
    if len(stamps) > 1:
        return (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])
    return None


def px4_setpoint_matches(log, sends):
    """Return send IDs corroborated by setpoint content and armed Offboard mode."""
    from bisect import bisect_left, bisect_right

    mode = log.get_dataset('vehicle_control_mode').data
    datasets = {dataset.name: dataset.data for dataset in log.data_list if dataset.multi_id == 0}
    interfaces = {'attitude': 'vehicle_attitude_setpoint', 'position': 'trajectory_setpoint'}
    if not any(name in datasets for name in interfaces.values()):
        raise KeyError('PX4 setpoint datasets missing')
    matches = {}
    used_samples = set()

    def send_time(item):
        sent, _, cycle = item
        return (sent['sent_ns'] + cycle['sync_offset_ns']) // 1000, sent['tx_id']

    for sent, encoded, cycle in sorted(sends, key=send_time):
        interface = sent['interface']
        data = datasets.get(interfaces.get(interface))
        if data is None:
            continue
        # TIMESYNC offset is PX4 minus host. Tolerances are for evidence matching.
        px4_us, tx_id = send_time((sent, encoded, cycle))
        stamps = data['timestamp']
        candidates = range(bisect_left(stamps, px4_us - 100_000),
                           bisect_right(stamps, px4_us + 100_000))
        for i in sorted(candidates, key=lambda i: (abs(int(stamps[i]) - px4_us), i)):
            sample = (interface, int(stamps[i]))
            if sample in used_samples:
                continue
            j = bisect_right(mode['timestamp'], stamps[i]) - 1
            control_flag = ('flag_control_attitude_enabled' if interface == 'attitude'
                            else 'flag_control_position_enabled')
            if j < 0 or not all(mode[key][j] for key in (
                    'flag_armed', 'flag_control_offboard_enabled', control_flag)):
                continue
            if interface == 'attitude':
                q = [float(data[f'q_d[{k}]'][i]) for k in range(4)]
                expected = encoded['attitude']
                error = min(math.dist(q, expected), math.dist(q, [-x for x in expected]))
                equivalent = error <= 0.001 and abs(float(data['thrust_body[2]'][i]) + encoded['thrust']) <= 0.0001
            else:
                position = [float(data[f'position[{k}]'][i]) for k in range(3)]
                yaw_error = math.remainder(float(data['yaw'][i]) - encoded['yaw'], math.tau)
                equivalent = math.dist(position, encoded['position']) <= 0.001 and abs(yaw_error) <= 0.001
            if equivalent:
                matches[tx_id] = sample
                used_samples.add(sample)
                break
    return matches


def analyze_onboard_session(directory):
    """Read a launch session without changing raw evidence."""
    errors = []

    def read(path, lines=False):
        try:
            with (directory / path).open() as stream:
                return [json.loads(line) for line in stream] if lines else json.load(stream)
        except (OSError, ValueError) as exc:
            errors.append(f'{path}: {exc}')
            return [] if lines else {}

    launch = read('launch.resolved.json')
    status = read('session-status.json')
    config = read('core.resolved.json')
    vision_config = read('vision.resolved.json')
    try:
        targets = yaml.safe_load((directory / 'targets.resolved.yaml').read_text())
    except (OSError, yaml.YAMLError) as exc:
        errors.append(f'targets.resolved.yaml: {exc}')
        targets = {}
    bridge = read('onboard/bridge.jsonl', lines=True)
    rows = read('onboard/control-01/control.jsonl', lines=True)
    runtime_config = read('onboard/control-01/control.resolved.json')
    by_type = {}
    for row in rows:
        by_type.setdefault(row['type'], []).append(row)
    cycles = {row['cycle_id']: row for row in by_type.get('control_cycle', [])}
    encoded = {row['tx_id']: row for row in by_type.get('control_encoded', [])}
    vision = by_type.get('vision_frame', [])
    sends = []
    for sent in by_type.get('control_sent', []):
        cycle = cycles.get(sent['cycle_id'], {})
        command = encoded.get(sent['tx_id'])
        if (command and command['interface'] == sent['interface'] and not sent['priming_only']
                and cycle.get('armed') and cycle.get('offboard') and cycle.get('sync_valid')):
            sends.append((sent, command, cycle))

    matches = {}
    matching_ulog = None
    ulogs = sorted((directory / 'px4_rootfs').rglob('*.ulg'))
    for path in ulogs:
        try:
            from pyulog import ULog
            matched = px4_setpoint_matches(ULog(str(path)), sends)
            if len(set(matched.values())) > len(set(matches.values())):
                matches = matched
                matching_ulog = str(path.relative_to(directory))
        except (ImportError, KeyError, OSError, RuntimeError, ValueError) as exc:
            errors.append(f'{path.name}: {exc}')
    if not ulogs:
        errors.append('missing_px4_ulog')

    attitude_adopted = len({stamp for interface, stamp in matches.values() if interface == 'attitude'}) >= 3
    active = None
    if attitude_adopted:
        first = next(sent['sent_ns'] for sent, _, _ in sends
                     if matches.get(sent['tx_id'], (None,))[0] == 'attitude')
        later = [row for row in cycles.values() if row['now_ns'] >= first]
        if later:
            end = next((row['now_ns'] for row in later if not (row['offboard'] and row['armed'])),
                       later[-1]['now_ns'])
            active = (first, end)
    samples, approach, coverage = onboard_truth(directory, (targets or {}).get('tracked_target', 'target_drone'),
                                                active, errors)
    truth_times = {capture for _, capture, *_ in samples if capture > 0}
    received_valid = {row['capture_time_ns'] for row in vision
                      if row.get('target_valid') and row.get('forwarded')}
    selected = [row for row in cycles.values() if active and active[0] <= row['now_ns'] < active[1]]
    used = {row.get('observation_stamp') for row in cycles.values()
            if row.get('los_valid') and row.get('estimate_forwarded')} & received_valid
    active_used = {row.get('observation_stamp') for row in selected
                   if row.get('los_valid') and row.get('estimate_forwarded')} & received_valid

    loss = []
    was_lost = False
    for row in selected:
        if row.get('target_lost') and not was_lost:
            loss.append({'lost_host_ns': row['now_ns'], 'recovered_host_ns': None})
            was_lost = True
        elif was_lost and row.get('los_valid') and row.get('rate_valid'):
            loss[-1]['recovered_host_ns'] = row['now_ns']
            was_lost = False

    limits = config.get('guidance', {})
    attitude_commands = [command for sent, command, _ in sends if active
                         and active[0] <= sent['sent_ns'] < active[1] and sent['interface'] == 'attitude']
    thrust_hits = tilt_hits = None
    if attitude_commands and all(key in limits for key in ('thrust_min', 'thrust_max', 'tilt_max_deg')):
        thrust_hits = sum(command['thrust'] <= limits['thrust_min'] + 1e-4
                          or command['thrust'] >= limits['thrust_max'] - 1e-4 for command in attitude_commands)
        tilts = [math.degrees(math.acos(max(-1., min(1., 1 - 2 * (q[1]**2 + q[2]**2)))))
                 for q in (command['attitude'] for command in attitude_commands)]
        tilt_hits = sum(tilt >= limits['tilt_max_deg'] - .01 for tilt in tilts)

    bridge_evidence = next((row for row in reversed(bridge) if row.get('event') == 'evidence'), {})
    bridge_summary = next((row for row in reversed(bridge) if row.get('event') == 'summary'), {})
    expected_hash = launch.get('onboard_effective', {}).get('runtime_sha256')
    child = next((row for row in bridge if row.get('event') == 'child_start'), {})
    actual_hash = child.get('runtime_sha256')
    stops = by_type.get('control_stop', [])
    transport = [row.get('event', '') for row in by_type.get('transport_event', [])]
    restored = any('stage=restore id=331 ack=0 interval_received=1' in row for row in transport)
    managed = [row.split() for row in transport if row.startswith('MANAGED ')]
    cleanup = (status.get('cleanup_complete') is True and bridge_evidence.get('ok') is True
               and len(stops) == 1 and stops[0].get('result') == 0
               and (directory / 'onboard/px4_release').is_file())
    component_exits = {row['component'] for row in status.get('component_exits', [])}
    reported_vision = runtime_config.get('board_runtime', {}).get('vision', {})
    expected_vision = dict(vision_config)
    expected_vision.setdefault('video_mode', -1)
    vision_keys = ('port', 'bind_address', 'mapping_verified', 'units', 'alpha_source',
                   'alpha_sign', 'beta_source', 'beta_sign', 'video_mode')
    if 'allow_approximate_time' in expected_vision:
        vision_keys += ('allow_approximate_time',)
    checks = dict(
        onboard_selected=launch.get('backend_effective', {}).get('onboard_active') is True,
        onboard_components_observed={'onboard_backend', 'sim_seeker'} <= component_exits
        and not {'guidance_node', 'los_estimator'} & component_exits,
        runtime_hash_matches=bool(expected_hash and expected_hash == actual_hash),
        vision_config_matches=all(key in reported_vision and reported_vision[key] == expected_vision.get(key)
                                  for key in vision_keys),
        capture_used=bool(used & truth_times),
        active_capture_used=bool(active_used & truth_times),
        px4_adopted_attitude=attitude_adopted,
        first_approach_covered=coverage and approach['maximum_gap_s'] <= 0.1,
        intervals_restored=restored and bool(managed) and all('dirty=0' in row for row in managed),
        cleanup_complete=cleanup)
    return dict(sitl_evidence_complete=all(checks.values()) and not errors, checks=checks, errors=errors,
                px4_ulog=matching_ulog, px4_matching_sends=len(matches),
                px4_matching_samples=dict((name, len({stamp for interface, stamp in matches.values()
                                                     if interface == name})) for name in ('attitude', 'position')),
                used_captures=len(used), used_captures_in_truth=len(used & truth_times),
                active_used_captures_in_truth=len(active_used & truth_times),
                active_host_ns=active, first_approach=approach, target_loss=loss,
                thrust_limit_commands=thrust_hits, tilt_limit_commands=tilt_hits,
                truth_sampling_sim_hz=sample_rate(stamp for stamp, *_ in samples),
                vision_receive_host_hz=sample_rate(row['received_ns'] for row in vision),
                bridge_unclassified_datagrams=bridge_summary.get('unclassified_datagrams'),
                bridge_ignored_peer_datagrams=bridge_summary.get('ignored_peer_datagrams'),
                shutdown_errors=status.get('shutdown_errors', []))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--target', choices=('target_point','target_drone'), default='target_point')
    parser.add_argument('--active-start-ns', type=int)
    parser.add_argument('--response', action='store_true')
    parser.add_argument('--onboard-session', action='store_true', help='analyze a completed onboard SITL launch directory')
    parser.add_argument('--output', type=Path, help='new report file, outside the raw session directory')
    args = parser.parse_args()
    if args.onboard_session:
        if args.output is None or args.output.resolve().is_relative_to(args.directory.resolve()):
            parser.error('--onboard-session requires --output outside the session directory')
        result = analyze_onboard_session(args.directory)
        with args.output.open('x') as stream:
            json.dump(result, stream, indent=2)
            stream.write('\n')
        print(args.output)
        return 0 if result['sitl_evidence_complete'] else 1
    if args.output is not None:
        parser.error('--output requires --onboard-session')
    print(json.dumps(analyze(args.directory,args.target,args.active_start_ns,args.response),indent=2))


if __name__ == '__main__':
    raise SystemExit(main())
