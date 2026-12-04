#!/usr/bin/env python3
"""Audit inhibited or enabled control sessions from saved logs."""
import argparse
import collections
import json
import math
import re
import struct
from pathlib import Path


def integer(value):
    return type(value) is int


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def state_vectors(row):
    for field, size in (('position', 3), ('velocity', 3), ('q', 4)):
        value = row.get(field)
        if not isinstance(value, list) or len(value) != size or not all(map(finite, value)):
            raise ValueError(f'{field} 应为 {size} 维有限数值向量')
    norm = math.hypot(*row['q'])
    if not math.isfinite(norm) or norm == 0:
        raise ValueError('q 的模无效')


def interpolation_matches(row, left, right):
    t, lo, hi = row['observation_ns'], row['left_ns'], row['right_ns']
    if not lo <= t <= hi or hi - lo > 100_000_000:
        return False
    f = 0.0 if lo == hi else (t - lo) / (hi - lo)
    if abs(f - row['fraction']) >= 1e-10:
        return False
    for field in ('position', 'velocity'):
        expected = [(1 - f) * a + f * b for a, b in zip(left[field], right[field])]
        if not all(abs(x - y) < 1e-8 for x, y in zip(expected, row[field])):
            return False
    q0, q1 = left['q'], right['q']
    norm0, norm1 = math.hypot(*q0), math.hypot(*q1)
    q0 = [x / norm0 for x in q0]
    q1 = [x / norm1 for x in q1]
    dot = sum(x * y for x, y in zip(q0, q1))
    if dot < 0:
        q1 = [-x for x in q1]
    angle = math.acos(min(1.0, abs(dot)))
    if angle < 1e-6:
        q = [(1 - f) * x + f * y for x, y in zip(q0, q1)]
    else:
        a = math.sin((1 - f) * angle) / math.sin(angle)
        b = math.sin(f * angle) / math.sin(angle)
        q = [a * x + b * y for x, y in zip(q0, q1)]
    norm = math.hypot(*q)
    q = [x / norm for x in q]
    return min(math.dist(q, [sign * x for x in row['q']])
               for sign in (1, -1)) < 1e-7


def payload_consistent(encoded, written):
    msgid = encoded['msgid']
    if msgid != written['msgid'] or encoded['interface'] != written['interface']:
        return False
    boot_ms = (encoded['stamp_ns'] // 1_000_000) & 0xffffffff
    target = encoded['target_system']
    mask = encoded['type_mask']
    # Compare on-wire float32 values, including fields that the type mask
    # instructs the receiver to ignore. The runtime emits unsigned MAVLink 2.
    if msgid == 84 and encoded['interface'] == 'position':
        fields = ('position', 'yaw', 'type_mask', 'coordinate_frame')
        payload = struct.pack('<I11fHBBB', boot_ms, *encoded['position'],
                              0, 0, 0, 0, 0, 0, encoded['yaw'], 0, mask,
                              target, 1, encoded['coordinate_frame'])
    elif msgid == 82 and encoded['interface'] == 'attitude':
        fields = ('attitude', 'thrust', 'type_mask')
        # The zero thrust_body extension is truncated by MAVLink 2.
        payload = struct.pack('<I8fBBB', boot_ms, *encoded['attitude'],
                              0, 0, 0, encoded['thrust'], target, 1, mask)
    else:
        return False
    return (all(encoded[key] == written[key] for key in fields)
            and bytes.fromhex(written['payload_hex']) == payload
            and written['frame_bytes'] == len(payload) + 12)


def report(directory, scope='inhibited'):
    if scope not in ('inhibited', 'enabled'):
        raise ValueError('scope 应为 inhibited 或 enabled')
    path = Path(directory)
    failures, incomplete, review = [], [], []
    groups = collections.defaultdict(list)
    try:
        with (path / 'control.jsonl').open('rb') as source_file:
            for line, raw in enumerate(source_file, 1):
                try:
                    row = json.loads(raw.decode('utf-8'))
                    if not isinstance(row, dict) or not isinstance(row.get('type'), str) or not row['type']:
                        raise ValueError('应为带 type 的 JSON 对象')
                except ValueError as error:
                    incomplete.append(f'control.jsonl 第 {line} 行：{error}')
                    continue
                groups[row['type']].append((line, row))
    except OSError as error:
        incomplete.append(f'无法读取 control.jsonl：{error}')
    log_readable = not incomplete

    enabled = None
    log_version = None
    try:
        board = json.loads((path / 'control.resolved.json').read_text())['board_runtime']
        enabled = board['enable_control_tx']
        if type(enabled) is not bool:
            raise ValueError('enable_control_tx 应为布尔值')
        log_version = board.get('log_version')
        if log_version is not None and not integer(log_version):
            raise ValueError('log_version 应为整数')
    except (OSError, ValueError, TypeError, KeyError) as error:
        enabled = None
        log_version = None
        incomplete.append(f'control.resolved.json：{error}')
    v2 = isinstance(log_version, int) and log_version >= 2
    if scope == 'inhibited' and enabled is True:
        failures.append('会话配置启用了设定值发送')
    if scope == 'enabled' and enabled is False:
        incomplete.append('启用审计要求 enable_control_tx=true')

    exit_path = path.with_name(path.name + '.exit')
    exit_code = None
    try:
        exit_code = int(exit_path.read_text().strip())
        if exit_code != 0:
            failures.append(f'{exit_path.name} 第 1 行：进程退出码为 {exit_code}')
    except (OSError, ValueError):
        incomplete.append(f'{exit_path.name}：缺少退出码或第 1 行无法解析')

    stops = groups['control_stop']
    dropped_values = []
    totals = {'encoded_total': [], 'sent_total': [], 'priming_total': []}
    serial_values = []
    if not stops:
        incomplete.append('control.jsonl 缺少 control_stop')
    elif len(stops) > 1:
        incomplete.append('control_stop 重复，行号 ' + '、'.join(str(line) for line, _ in stops))
    for line, row in stops:
        context = f'control_stop 第 {line} 行'
        result = row.get('result')
        if not integer(result):
            incomplete.append(f'{context}：result 缺失或无效')
        else:
            if result != 0:
                failures.append(f'{context}：result 为 {result}')
            if exit_code is not None and result != exit_code:
                failures.append(f'{context}：result {result} 与外部退出码 {exit_code} 不一致')
        dropped = row.get('log_dropped')
        if integer(dropped) and dropped >= 0:
            dropped_values.append(dropped)
        else:
            incomplete.append(f'{context}：log_dropped 缺失或无效')
        require_totals = v2 or 'serial_total' in row or any(key in row for key in totals)
        for field, values in totals.items():
            if field in row:
                count = row[field]
                if integer(count) and count >= 0:
                    values.append(count)
                else:
                    incomplete.append(f'{context}：{field} 无效')
            elif require_totals:
                incomplete.append(f'{context}：{field} 缺失')
        if 'serial_total' in row:
            value = row['serial_total']
            if integer(value) and value >= 0:
                serial_values.append(value)
            else:
                incomplete.append(f'{context}：serial_total 无效')
        elif v2:
            incomplete.append(f'{context}：serial_total 缺失')

    dropped = dropped_values[0] if len(stops) == len(dropped_values) == 1 else None
    serial = serial_values[0] if len(serial_values) == 1 else None
    complete_rows = dropped == 0 and log_readable
    transport_events = [row.get('event') for _, row in groups['transport_event']]
    clean_shutdown = (complete_rows and exit_code == 0 and len(stops) == 1
                      and stops[0][1].get('result') == 0
                      and any(isinstance(event, str) and event.startswith('CLEANUP at=')
                              for event in transport_events)
                      and any(isinstance(event, str) and event.startswith('STOP monotonic_ms=')
                              for event in transport_events))
    ready_rows = groups['control_ready']
    ready_ns = None
    if len(ready_rows) > 1:
        incomplete.append('control_ready 重复，无法确定启动阶段')
    elif ready_rows:
        value = ready_rows[0][1].get('now_ns')
        if integer(value) and value >= 0:
            ready_ns = value
        else:
            incomplete.append('control_ready 缺少有效 now_ns')
    elif v2 and scope == 'enabled':
        incomplete.append('v2 会话缺少 control_ready 启动就绪标记')
    # Startup waits are expected until readiness is established; they stay
    # review items if the session never became ready or latched meanwhile.
    startup_reasons = {'heartbeat stale', 'sync invalid', 'odometry stale',
                       'unmapped odometry', 'state adapter exception',
                       'sample_semantics_unverified'}
    startup_faults = startup_cycles = 0
    counts_consistent = True
    encoded = len(groups['control_encoded'])
    sent_rows = groups['control_sent']
    sent = len(sent_rows)
    priming = execution = frozen_hold = unknown_write_kind = 0
    for line, row in sent_rows:
        flag = row.get('priming_only')
        if row.get('frozen_hold') is True and flag is False:
            frozen_hold += 1
        elif flag is True:
            priming += 1
        elif flag is False:
            execution += 1
        else:
            unknown_write_kind += 1
            incomplete.append(f'control_sent 第 {line} 行：priming_only 缺失或无效')
    if scope == 'inhibited' and (enabled is True or encoded or sent or
                                 any(totals['encoded_total'] + totals['sent_total'] +
                                     totals['priming_total'] + serial_values)):
        failures.append('禁发会话出现编码或整帧写出证据')
    for field, observed in (('encoded_total', encoded), ('sent_total', sent),
                            ('priming_total', priming)):
        values = totals[field]
        if len(set(values)) > 1:
            counts_consistent = False
            failures.append(f'{field} 在退出汇总中相互矛盾')
        if any(count < observed for count in values):
            counts_consistent = False
            failures.append(f'{field} 小于已保存的逐条记录数')
    if totals['encoded_total']:
        if max([sent] + totals['sent_total']) > min(totals['encoded_total']):
            counts_consistent = False
            failures.append('整帧写出数超过编码总数')
    elif complete_rows and max([sent] + totals['sent_total']) > encoded:
        counts_consistent = False
        failures.append('整帧写出数超过编码记录数')
    sent_upper = min(totals['sent_total']) if totals['sent_total'] else sent if complete_rows else None
    if sent_upper is not None and any(count > sent_upper for count in totals['priming_total']):
        counts_consistent = False
        failures.append('预热写出数超过整帧写出总数')
    if serial is not None:
        if v2:
            write_results_saved = [row.get('result') for _, row in groups['control_write']]
            completed = write_results_saved.count('complete')
            known_results = ('complete', 'partial', 'error', 'cancelled')
            if serial < completed:
                counts_consistent = False
                failures.append('serial_total 小于已保存的 control_write 整帧数')
            elif (complete_rows and serial != completed
                  and all(result in known_results for result in write_results_saved)):
                counts_consistent = False
                failures.append('serial_total 与 control_write 整帧数不一致')
        if totals['sent_total'] and serial < min(totals['sent_total']):
            counts_consistent = False
            failures.append('串口整帧写出总数小于通过写后检查的写出数')
        if serial < sent:
            counts_consistent = False
            failures.append('串口整帧写出总数小于已保存的写出记录数')
        if totals['encoded_total']:
            if serial > min(totals['encoded_total']):
                counts_consistent = False
                failures.append('串口整帧写出总数超过编码总数')
        elif complete_rows and serial > encoded:
            counts_consistent = False
            failures.append('串口整帧写出总数超过编码记录数')
    if dropped is None or dropped > 0:
        if any(not values for values in totals.values()):
            incomplete.append('逐条记录可能缺失，编码或整帧写出总数未知')
        if dropped:
            review.append(f'日志漏写 {dropped} 条，逐条记录数为下界')
    elif complete_rows and all(totals.values()):
        for field, observed in (('encoded_total', encoded), ('sent_total', sent),
                                ('priming_total', priming)):
            if field == 'priming_total' and unknown_write_kind:
                continue
            if len(totals[field]) == 1 and totals[field][0] != observed:
                counts_consistent = False
                failures.append(f'{field} 与逐条记录数不一致')

    requests = send_requests = 0
    states = collections.Counter()
    display_reasons = collections.Counter()
    estimator_statuses = collections.Counter()
    fault_cycles = latched_cycles = 0
    for line, row in groups['control_cycle']:
        for field in ('tx_enabled', 'send_requested'):
            if type(row.get(field)) is not bool:
                incomplete.append(f'control_cycle 第 {line} 行：{field} 缺失或无效')
        if scope == 'inhibited' and row.get('tx_enabled') is True:
            failures.append(f'control_cycle 第 {line} 行：周期记录显示发送已启用')
        if scope == 'enabled' and row.get('tx_enabled') is False:
            failures.append(f'control_cycle 第 {line} 行：启用会话的周期发送开关为 false')
        requests += row.get('tx_enabled') is False and row.get('send_requested') is True
        send_requests += row.get('send_requested') is True
        if isinstance(row.get('state'), str):
            states[row['state']] += 1
            if row['state'] == 'fault':
                stamp = row.get('now_ns')
                if v2 and ready_ns is not None and integer(stamp) and stamp < ready_ns:
                    startup_cycles += 1
                else:
                    fault_cycles += 1
        reason = row.get('display_reason')
        if not isinstance(reason, str):
            reason = row.get('reason')
        if isinstance(reason, str):
            display_reasons[reason] += 1
        if integer(row.get('estimator_status')):
            estimator_statuses[row['estimator_status']] += 1
        if row.get('latched') is True:
            latched_cycles += 1

    fault_reasons = collections.Counter()
    latched_faults = 0
    reviewed_faults = reviewed_latched = 0
    for line, row in groups['control_fault']:
        reason = row.get('reason')
        latched = row.get('latched')
        if not isinstance(reason, str) or type(latched) is not bool:
            incomplete.append(f'control_fault 第 {line} 行：reason 或 latched 缺失或无效')
        else:
            fault_reasons[reason] += 1
            latched_faults += latched
            stamp = row.get('now_ns')
            startup_wait = (v2 and not latched and ready_ns is not None
                            and integer(stamp) and stamp < ready_ns
                            and reason in startup_reasons)
            clean_stop = v2 and reason == 'runtime stopping' and clean_shutdown
            if startup_wait:
                startup_faults += 1
            elif clean_stop:
                pass
            else:
                reviewed_faults += 1
                reviewed_latched += latched
    if reviewed_faults or fault_cycles:
        review.append('存在故障记录或 fault 周期，需人工复核')
    if fault_cycles and not fault_reasons and dropped == 0:
        incomplete.append('存在 fault 周期但没有 control_fault 行')
    if reviewed_latched or latched_cycles:
        review.append(f'存在锁存故障：fault 行 {reviewed_latched}，周期 {latched_cycles}')
    ready_for_offboard = sum(row.get('ready_for_manual_offboard') is True
                             for _, row in sent_rows)
    sent_times = []
    valid_sent_times = True
    if scope == 'enabled':
        for line, row in sent_rows:
            stamp = row.get('sent_ns')
            if not integer(stamp) or stamp < 0:
                incomplete.append(f'control_sent 第 {line} 行：sent_ns 缺失或无效')
                valid_sent_times = False
                continue
            if sent_times and stamp < sent_times[-1][1]:
                previous_line = sent_times[-1][0]
                incomplete.append(f'control_sent 第 {line} 行：sent_ns 早于第 {previous_line} 行')
                valid_sent_times = False
            sent_times.append((line, stamp))
    if scope == 'enabled' and enabled is True:
        if send_requests and not encoded and (complete_rows or totals['encoded_total'] == [0]):
            failures.append('启用会话有发送请求但没有任何编码记录')
        if not encoded and not sent and not send_requests:
            incomplete.append('启用会话未记录发送请求、编码或写出')
        if sent and sent == priming:
            review.append('只有预热写出，没有执行发送记录')
        if encoded and not sent:
            review.append('存在编码记录但没有整帧写出记录')
        if execution and not any(states.get(state) for state in ('tracking', 'holding')):
            review.append('有执行写出但周期状态未进入 tracking/holding')

    # v2 sending audit: one terminal state per candidate, payload consistency,
    # contiguous-interval write coverage and latency observation.
    block_reasons = collections.Counter()
    write_results = collections.Counter()
    cancelled_reasons = collections.Counter()
    terminals = {}
    write_by_tx = {}
    latencies = []
    latency_text = None
    if v2:
        encoded_by_tx = {}
        for line, row in groups['control_encoded']:
            tx = row.get('tx_id')
            if not integer(tx) or tx <= 0:
                incomplete.append(f'control_encoded 第 {line} 行：tx_id 缺失或无效')
            elif tx in encoded_by_tx:
                failures.append(f'tx_id {tx} 存在多个编码记录')
            else:
                encoded_by_tx[tx] = row
        for line, row in groups['control_candidate']:
            tx = row.get('tx_id')
            disposition = row.get('disposition')
            if not integer(tx) or tx <= 0 or not isinstance(disposition, str):
                incomplete.append(f'control_candidate 第 {line} 行：tx_id 或 disposition 缺失或无效')
                continue
            if disposition not in {'expired', 'encoding_error', 'framing_error',
                                   'overwritten', 'cleared_no_output',
                                   'fault_cleared', 'reset'}:
                incomplete.append(f'control_candidate 第 {line} 行：未知终态 {disposition}')
                continue
            if tx in terminals:
                failures.append(f'tx_id {tx} 存在多个终态记录')
                continue
            terminals[tx] = ('candidate', row)
        for line, row in groups['control_write']:
            tx = row.get('tx_id')
            if not integer(tx) or tx <= 0:
                incomplete.append(f'control_write 第 {line} 行：tx_id 缺失或无效')
                continue
            if tx in terminals:
                failures.append(f'tx_id {tx} 存在多个终态记录')
                continue
            terminals[tx] = ('write', row)
            write_by_tx[tx] = (line, row)
        accepted_ids = set()
        valid_terminals = {tx for tx, (kind, _) in terminals.items()
                           if kind == 'candidate'}
        for tx, (line, row) in write_by_tx.items():
            result = row.get('result')
            write_results[result if isinstance(result, str) else '未知'] += 1
            if result not in ('complete', 'partial', 'error', 'cancelled'):
                incomplete.append(f'control_write 第 {line} 行：result 缺失或无效')
                continue
            encoded_row = encoded_by_tx.get(tx)
            has_frame = all(row.get(key) is not None
                            for key in ('msgid', 'frame_bytes', 'payload_hex'))
            if encoded_row is None:
                incomplete.append(f'control_write 第 {line} 行：缺少同 tx_id 的编码记录')
            elif not has_frame:
                incomplete.append(f'control_write 第 {line} 行：缺少可核对的最终帧信息')
            else:
                try:
                    consistent = payload_consistent(encoded_row, row)
                except (KeyError, TypeError):
                    incomplete.append(f'control_write 第 {line} 行：缺少可核对的帧字段')
                except (ValueError, OverflowError, struct.error):
                    failures.append(f'control_write 第 {line} 行：载荷格式无效')
                else:
                    if not consistent:
                        failures.append(f'tx_id {tx}：编码记录与最终写出载荷不一致')
            size, written = row.get('frame_bytes'), row.get('bytes_accepted')
            if not integer(size) or not integer(written):
                incomplete.append(f'control_write 第 {line} 行：缺少有效的帧长度或写出字节数')
            else:
                valid_bytes = (
                    size > 0 and
                    (written == size if result == 'complete' else
                     0 < written < size if result == 'partial' else written == 0))
                if not valid_bytes:
                    failures.append(f'tx_id {tx}：写出结果与已写字节数矛盾')
            if result == 'complete':
                post = row.get('post_write')
                if post is None:
                    incomplete.append(f'control_write 第 {line} 行：完整写出缺少写后校验结果')
                elif post == 'accepted':
                    accepted_ids.add(tx)
                    valid_terminals.add(tx)
                elif post == 'rejected_stopping':
                    valid_terminals.add(tx)
                    if not clean_shutdown:
                        incomplete.append(f'tx_id {tx}：写后停机缺少正常清理证据')
                else:
                    failures.append(f'tx_id {tx}：写后校验拒绝（{post}）')
                    valid_terminals.add(tx)
                value = row.get('latency_take_ns')
                if integer(value) and value >= 0:
                    latencies.append(value)
                else:
                    incomplete.append(f'control_write 第 {line} 行：完整写出缺少有效时延')
            elif result in ('partial', 'error'):
                if has_frame:
                    valid_terminals.add(tx)
                    failures.append(
                        f'tx_id {tx}：串口写出失败（{row.get("reason")}，'
                        f'已写 {row.get("bytes_accepted")} 字节）')
            else:
                reason = row.get('reason')
                cancelled_reasons[reason if isinstance(reason, str) else '未知'] += 1
                if reason == 'missing_transport_result':
                    incomplete.append(f'tx_id {tx}：串口所有者未记录写出结果')
                elif reason not in ('runtime_stopping', 'deadline', 'validity_recheck'):
                    incomplete.append(f'control_write 第 {line} 行：未知取消原因 {reason}')
                else:
                    if has_frame:
                        valid_terminals.add(tx)
        sent_ids = set()
        for line, row in sent_rows:
            tx = row.get('tx_id')
            if not integer(tx) or tx <= 0:
                incomplete.append(f'control_sent 第 {line} 行：tx_id 缺失或无效')
                continue
            if tx in sent_ids:
                failures.append(f'tx_id {tx} 存在多个写后接受记录')
            sent_ids.add(tx)
            terminal = terminals.get(tx)
            if terminal is not None and tx in valid_terminals and tx not in accepted_ids:
                failures.append(f'tx_id {tx}：终态与写后接受记录矛盾')
        if sent_ids != accepted_ids:
            if (complete_rows and len(sent_ids) == len(accepted_ids)
                    and len(sent_ids) == len(sent_rows)):
                failures.append('整帧写出与写后接受记录的 tx_id 不一致')
            else:
                incomplete.append('整帧写出与写后接受记录缺少对应 tx_id')
        for tx in sorted(encoded_by_tx.keys() - terminals.keys()):
            incomplete.append(f'编码记录 tx_id {tx} 缺少终态记录')
        cycles = []
        for line, row in groups['control_cycle']:
            cycle_id = row.get('cycle_id')
            if integer(cycle_id) and cycle_id > 0:
                cycles.append((cycle_id, row))
            else:
                incomplete.append(f'control_cycle 第 {line} 行：cycle_id 缺失或无效')
        cycles.sort(key=lambda item: item[0])
        candidate_ids = set()
        run = 0
        previous = None
        reported = False
        for cycle_id, row in cycles:
            skipped = row.get('skipped_cycles')
            late = row.get('late_cycles')
            reason = row.get('tx_block_reason')
            valid_cycle = ('tx_block_reason' in row
                           and (reason is None or isinstance(reason, str))
                           and integer(skipped) and skipped >= 0
                           and integer(late) and late >= 0)
            if not valid_cycle:
                incomplete.append(f'control_cycle cycle_id {cycle_id}：发送决策或调度字段缺失或无效')
                previous = None
                run = 0
                continue
            if previous is not None:
                prev_id, prev_late = previous
                if cycle_id != prev_id + 1:
                    incomplete.append(f'control_cycle cycle_id {prev_id} → {cycle_id}：周期缺失或重复')
                    run = 0
                if skipped > 0 or late > prev_late:
                    run = 0
            previous = (cycle_id, late)
            block_reasons[reason if reason is not None else '可发送候选'] += 1
            tx = row.get('tx_id')
            if tx is None and reason is not None:
                run = 0
                continue
            if not integer(tx) or tx <= 0 or tx not in valid_terminals:
                incomplete.append(f'control_cycle cycle_id {cycle_id}：候选缺少有效 tx_id 或终态')
                run = 0
                continue
            kind, terminal = terminals[tx]
            terminal_cycle = terminal.get('cycle_id')
            if not integer(terminal_cycle) or terminal_cycle <= 0:
                incomplete.append(f'tx_id {tx}：终态缺少有效的 cycle_id')
                run = 0
                continue
            if tx in candidate_ids or terminal_cycle != cycle_id:
                failures.append(f'tx_id {tx}：候选周期与终态的关联矛盾')
                run = 0
                continue
            candidate_ids.add(tx)
            stopping = ((kind == 'write'
                         and ((terminal.get('result') == 'cancelled'
                               and terminal.get('reason') == 'runtime_stopping')
                              or terminal.get('post_write') == 'rejected_stopping'))
                        or (kind == 'candidate' and terminal.get('disposition') == 'fault_cleared'
                            and terminal.get('reason') == 'runtime stopping'))
            if reason is not None or tx in accepted_ids or stopping:
                run = 0
            else:
                run += 1
                if run > 2 and not reported:
                    failures.append(
                        f'发送模块连续 {run} 个可发送周期没有成功写出'
                        f'（截至 cycle_id {cycle_id}）')
                    reported = True
        if terminals.keys() - candidate_ids:
            incomplete.append('存在未关联到候选周期的发送终态')
        if latencies:
            ordered = sorted(latencies)
            def percentile(p):
                return ordered[min(len(ordered) - 1,
                                   int(round(p * (len(ordered) - 1))))]
            latency_text = (f'n={len(ordered):,} '
                            f'P50={percentile(0.5) / 1e6:.3f} ms '
                            f'P95={percentile(0.95) / 1e6:.3f} ms '
                            f'max={ordered[-1] / 1e6:.3f} ms')

    starts, stop_events = [], []
    for line, row in groups['transport_event']:
        event = row.get('event')
        if not isinstance(event, str):
            incomplete.append(f'transport_event 第 {line} 行：event 缺失或无效')
        elif match := re.match(r'START monotonic_ms=(\d+)\b', event):
            starts.append(int(match[1]) * 1_000_000)
        elif match := re.match(r'STOP monotonic_ms=(\d+)\b', event):
            stop_events.append(int(match[1]) * 1_000_000)
    if len(starts) != 1:
        incomplete.append('缺少或不唯一 START，无法确定稳态窗口')
    if len(stop_events) != 1:
        incomplete.append('缺少或不唯一 STOP，无法确认会话完整')
    session_start = session_end = steady_start = None
    if len(starts) == len(stop_events) == 1:
        session_start = starts[0]
        if stop_events[0] <= session_start:
            incomplete.append('STOP 时间未晚于 START')
        else:
            # START and STOP are logged at millisecond precision.
            session_end = stop_events[0] + 1_000_000
            steady_start = session_start + 20_000_000_000
            if steady_start >= stop_events[0]:
                incomplete.append('会话在稳态窗口开始前已结束')
                steady_start = None

    sources = {}
    for line, row in groups['odometry']:
        if 'sample_ns' in row and row['sample_ns'] is None:
            continue
        if integer(row.get('epoch')) and integer(row.get('sample_ns')):
            sources[row['epoch'], row['sample_ns']] = (line, row)
        else:
            incomplete.append(f'odometry 第 {line} 行：epoch 或 sample_ns 缺失或无效')

    # Keep reading independent records even if one bracket or row is unusable.
    checked = missing = errors = matched = match_count = steady_count = steady_matched = 0
    unmatched_review = 0
    match_reasons = collections.Counter()
    for line, row in groups['observation_match']:
        context = f'observation_match 第 {line} 行'
        if type(row.get('matched')) is not bool:
            incomplete.append(f'{context}：matched 缺失或无效')
            continue
        match_count += 1
        matched += row['matched']
        if session_end is not None:
            received = row.get('received_ns')
            if not integer(received):
                incomplete.append(f'{context}：received_ns 缺失或无效')
            elif not session_start <= received < session_end:
                incomplete.append(f'{context}：received_ns 超出 START/STOP 会话范围')
            elif steady_start is not None and received >= steady_start:
                steady_count += 1
                steady_matched += row['matched']
        if not row['matched']:
            reason = row.get('reason')
            if isinstance(reason, str):
                match_reasons[reason] += 1
            else:
                incomplete.append(f'{context}：reason 缺失或无效')
            received = row.get('received_ns')
            # Pre-ready observations have no usable clock mapping yet; only
            # unmatched frames after readiness are review evidence.
            if ready_ns is None or not integer(received) or received >= ready_ns:
                unmatched_review += 1
            continue
        if not all(integer(row.get(k)) for k in ('epoch', 'left_ns', 'right_ns', 'observation_ns')) or not finite(row.get('fraction')):
            incomplete.append(f'{context}：匹配时间字段或 fraction 缺失或无效')
            continue
        try:
            state_vectors(row)
        except ValueError as error:
            incomplete.append(f'{context}：{error}')
            continue
        left = sources.get((row['epoch'], row['left_ns']))
        right = sources.get((row['epoch'], row['right_ns']))
        if left is None or right is None:
            missing += 1
            incomplete.append(f'{context}：缺少同段的前侧或后侧原始样本')
            continue
        invalid = False
        for source_line, state in {left[0]: left[1], right[0]: right[1]}.items():
            try:
                state_vectors(state)
            except ValueError as error:
                incomplete.append(f'odometry 第 {source_line} 行：{error}')
                invalid = True
        if invalid:
            continue
        checked += 1
        if not interpolation_matches(row, left[1], right[1]):
            errors += 1
            failures.append(f'{context}：保存的匹配数据与复算不一致')
    if not match_count or unmatched_review:
        review.append('缺少可用的收包匹配记录或存在未匹配记录')
    if steady_start is not None and not steady_count:
        incomplete.append('稳态窗口内没有可用的收包匹配记录')

    target_counts = collections.Counter()
    protocol_invalid = protocol_unknown = 0
    for line, row in groups['vision_frame']:
        protocol = row.get('protocol_valid')
        if protocol is False:
            protocol_invalid += 1
            continue
        if protocol is not True:
            protocol_unknown += 1
            incomplete.append(
                f'vision_frame 第 {line} 行：protocol_valid 缺失或无效')
            continue
        value = row.get('target_valid')
        if type(value) is not bool:
            incomplete.append(
                f'vision_frame 第 {line} 行：target_valid 缺失或无效')
            target_counts[None] += 1
        else:
            target_counts[value] += 1
    frames = sum(target_counts.values())
    datagrams = protocol_invalid + protocol_unknown + frames
    if groups['observation_match'] and frames == 0:
        incomplete.append(
            '有 observation_match 但没有协议有效的视觉帧'
            if datagrams else '有 observation_match 但没有保存视觉帧')
    if datagrams and frames == 0 and not groups['observation_match']:
        incomplete.append('视觉报文均协议无效或无法判读，不能作为目标证据')
    if frames and target_counts[False] == frames:
        review.append('保存的视觉帧全部无目标；收包匹配不等于有效目标估计')
    if target_counts[True] and states and not estimator_statuses.get(0):
        review.append('有目标帧但没有 OK 估计器状态')
    verdict = ('未通过' if failures else '证据不足' if incomplete else
               '需复核' if review else
               '启用发送本地证据检查通过' if scope == 'enabled'
               else '离线禁发证据检查通过')
    scope_text = '禁发' if scope == 'inhibited' else '启用发送'
    lines = ['# control 台架测试报告', '', f'**本报告结论：{verdict}**', '',
             f'结论仅覆盖已保存的离线{scope_text}诊断。']
    if scope == 'enabled':
        lines.append('启用模式只验证板端本地编码与串口整帧写出，不证明 PX4 接收、采用或飞行效果。')
    lines.append('')

    def item(label, value):
        lines.append(f'- {label}：{value}')

    item('审计范围', scope)
    item('控制发送配置', '未知' if enabled is None else '已禁用' if not enabled else '已启用')
    if scope == 'inhibited':
        item('发送禁用时记录到发送请求的周期数', requests)
    else:
        item('发送请求周期数', send_requests)
        item('已确认的执行写出记录数', execution)
        item('冻结位置保持写出记录数', frozen_hold)
        item('类型未知的写出记录数', unknown_write_kind)
        item('ready_for_manual_offboard 记录数', ready_for_offboard)
    item('已编码设定值记录数', encoded)
    item('完整写出设定值记录数', sent)
    item('预热写出数', priming)
    item('编码总数（退出汇总）', totals['encoded_total'][0] if len(totals['encoded_total']) == 1 else '未知')
    item('串口整帧写出总数（退出汇总）', '未知' if serial is None else serial)
    item('通过写后检查的写出数（退出汇总）', totals['sent_total'][0] if len(totals['sent_total']) == 1 else '未知')
    if serial is not None:
        if len(totals['sent_total']) == 1:
            accepted = totals['sent_total'][0]
            value = (serial - accepted if counts_consistent and serial >= accepted
                     else '不可计算')
            item('整帧写出后拒绝数（serial_total - sent_total）', value)
        elif complete_rows:
            value = (serial - sent if counts_consistent and serial >= sent
                     else '不可计算')
            item('整帧写出后拒绝数（serial_total - 逐条写出数）', value)
        else:
            item('整帧写出后拒绝数',
                 '未知' if counts_consistent else '不可计算')
    item('预热总数（退出汇总）', totals['priming_total'][0] if len(totals['priming_total']) == 1 else '未知')
    item('日志漏写数', '未知' if dropped is None else dropped)
    if v2:
        item('日志版本', log_version)
        item('发送决策原因分布', dict(block_reasons))
        item('每 tx_id 终态记录数', f'{len(terminals):,}')
        item('写出结果分布', dict(write_results) or '无')
        item('取消终态原因', dict(cancelled_reasons) or '无')
        item('take→整帧写完时延（仅观测）', latency_text or '无样本')
        item('启动阶段预期等待故障/周期', f'{startup_faults} / {startup_cycles}')
    item('核心状态', dict(states))
    item('板端显示原因', dict(display_reasons.most_common(8)))
    item('估计器状态', dict(estimator_statuses))
    item('故障记录', dict(fault_reasons) or '无')
    item('锁存故障', f'进入复核的 fault 行 {reviewed_latched}（共 {latched_faults}），周期 {latched_cycles}')
    item('包含启动阶段的收包匹配成功/总数', f'{matched}/{match_count}')
    item('启动20秒后稳态收包匹配成功/总数', '未知' if steady_start is None else f'{steady_matched:,}/{steady_count:,}')
    item('保存的视觉报文', '无视觉帧' if datagrams == 0 else
         f'协议无效 {protocol_invalid:,}，协议未知 {protocol_unknown:,}，协议有效 {frames:,}')
    if frames:
        item('协议有效视觉帧目标位',
             f'无目标 {target_counts[False]:,}，有目标 {target_counts[True]:,}，有效位未知 {target_counts[None]:,}')
    item('独立重算匹配数', checked)
    item('缺少前后原始样本的匹配数', missing)
    item('插值重算不一致数', errors)
    item('收包未匹配原因', dict(match_reasons))
    item('进程退出码', '缺少证据' if exit_code is None else exit_code)
    if valid_sent_times and len(sent_times) > 1:
        gaps = sorted((b - a) / 1e6 for (_, a), (_, b) in zip(sent_times, sent_times[1:]))
        item('本地写出间隔中位数/最大（ms）', f'{gaps[len(gaps)//2]:.3f}/{gaps[-1]:.3f}')
    for title, notes in (('未通过证据', failures), ('缺失或无效证据', incomplete), ('复核项', review)):
        if notes:
            lines += ['', f'## {title}', '']
            lines.extend(f'- {note}' for note in dict.fromkeys(notes))
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--output', required=True)
    parser.add_argument('--scope', choices=('inhibited', 'enabled'), default='inhibited')
    args = parser.parse_args()
    content = report(args.directory, scope=args.scope)
    with open(args.output, 'x') as output:
        output.write(content)
    print(content)
