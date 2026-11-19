#!/usr/bin/env python3
"""Audit inhibited or enabled control sessions from saved logs."""
import argparse
import collections
import json
import math
import re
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


def report(directory, scope='inhibited'):
    if scope not in ('inhibited', 'enabled'):
        raise ValueError('scope 应为 inhibited 或 enabled')
    path = Path(directory)
    failures, incomplete, review = [], [], []
    groups = collections.defaultdict(list)
    try:
        with (path / 'control.jsonl').open(errors='replace') as source_file:
            for line, raw in enumerate(source_file, 1):
                try:
                    row = json.loads(raw)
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
    try:
        enabled = json.loads((path / 'control.resolved.json').read_text())['board_runtime']['enable_control_tx']
        if type(enabled) is not bool:
            raise ValueError('enable_control_tx 应为布尔值')
    except (OSError, ValueError, TypeError, KeyError) as error:
        enabled = None
        incomplete.append(f'control.resolved.json：{error}')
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
        for field, values in totals.items():
            if field in row:
                count = row[field]
                if integer(count) and count >= 0:
                    values.append(count)
                else:
                    incomplete.append(f'{context}：{field} 无效')
            elif any(key in row for key in totals):
                incomplete.append(f'{context}：{field} 缺失')

    dropped = dropped_values[0] if len(stops) == len(dropped_values) == 1 else None
    encoded = len(groups['control_encoded'])
    sent_rows = [row for _, row in groups['control_sent']]
    sent = len(sent_rows)
    priming = sum(row.get('priming_only') is True for row in sent_rows)
    if scope == 'inhibited' and (enabled is True or encoded or sent or
                                 any(totals['encoded_total'] + totals['sent_total'] +
                                     totals['priming_total'])):
        failures.append('禁发会话出现编码或整帧写出证据')
    for field, observed in (('encoded_total', encoded), ('sent_total', sent),
                            ('priming_total', priming)):
        values = totals[field]
        if len(set(values)) > 1:
            failures.append(f'{field} 在退出汇总中相互矛盾')
        if any(count < observed for count in values):
            failures.append(f'{field} 小于已保存的逐条记录数')
    if totals['encoded_total']:
        if max([sent] + totals['sent_total']) > min(totals['encoded_total']):
            failures.append('整帧写出数超过编码总数')
    elif dropped == 0 and log_readable and max([sent] + totals['sent_total']) > encoded:
        failures.append('整帧写出数超过编码记录数')
    if totals['priming_total'] and max(totals['priming_total']) > min(totals['sent_total'] or [sent]):
        failures.append('预热写出数超过整帧写出总数')
    if dropped is None or dropped > 0:
        if any(not values for values in totals.values()):
            incomplete.append('逐条记录可能缺失，编码或整帧写出总数未知')
        if dropped:
            review.append(f'日志漏写 {dropped} 条，逐条记录数为下界')
    elif all(totals.values()):
        for field, observed in (('encoded_total', encoded), ('sent_total', sent),
                                ('priming_total', priming)):
            if len(totals[field]) == 1 and totals[field][0] != observed:
                failures.append(f'{field} 与逐条记录数不一致')
                break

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
            fault_cycles += row['state'] == 'fault'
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
    for line, row in groups['control_fault']:
        reason = row.get('reason')
        latched = row.get('latched')
        if not isinstance(reason, str) or type(latched) is not bool:
            incomplete.append(f'control_fault 第 {line} 行：reason 或 latched 缺失或无效')
        else:
            fault_reasons[reason] += 1
            latched_faults += latched
    if fault_reasons or fault_cycles:
        review.append('存在故障记录或 fault 周期，需人工复核')
    if fault_cycles and not fault_reasons and dropped == 0:
        incomplete.append('存在 fault 周期但没有 control_fault 行')
    if latched_faults or latched_cycles:
        review.append(f'存在锁存故障：fault 行 {latched_faults}，周期 {latched_cycles}')
    ready_for_offboard = sum(row.get('ready_for_manual_offboard') is True
                             for row in sent_rows)
    if scope == 'enabled' and enabled is True:
        execution = sent - priming
        if send_requests and not encoded:
            failures.append('启用会话有发送请求但没有任何编码记录')
        if not encoded and not sent and not send_requests:
            incomplete.append('启用会话未记录发送请求、编码或写出')
        if sent and not execution:
            review.append('只有预热写出，没有执行发送记录')
        if encoded and not sent:
            review.append('存在编码记录但没有整帧写出记录')
        if execution and not any(states.get(state) for state in ('tracking', 'holding')):
            review.append('有执行写出但周期状态未进入 tracking/holding')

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
    steady_start = starts[0] + 20_000_000_000 if len(starts) == 1 else None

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
    match_reasons = collections.Counter()
    for line, row in groups['observation_match']:
        context = f'observation_match 第 {line} 行'
        if type(row.get('matched')) is not bool:
            incomplete.append(f'{context}：matched 缺失或无效')
            continue
        match_count += 1
        matched += row['matched']
        if steady_start is not None:
            if not integer(row.get('received_ns')):
                incomplete.append(f'{context}：received_ns 缺失或无效')
            elif row['received_ns'] >= steady_start:
                steady_count += 1
                steady_matched += row['matched']
        if not row['matched']:
            reason = row.get('reason')
            if isinstance(reason, str):
                match_reasons[reason] += 1
            else:
                incomplete.append(f'{context}：reason 缺失或无效')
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
    if not match_count or matched < match_count:
        review.append('缺少可用的收包匹配记录或存在未匹配记录')

    target_counts = collections.Counter()
    for _, row in groups['vision_frame']:
        value = row.get('target_valid')
        target_counts[value if type(value) is bool else None] += 1
    frames = sum(target_counts.values())
    if groups['observation_match'] and frames == 0:
        incomplete.append('有 observation_match 但没有保存视觉帧')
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
        lines.append('启用模式只验证板端本地编码与整帧写出，不证明 PX4 接收、采用或飞行效果。')
    lines.append('')

    def item(label, value):
        lines.append(f'- {label}：{value}')

    item('审计范围', scope)
    item('控制发送配置', '未知' if enabled is None else '已禁用' if not enabled else '已启用')
    if scope == 'inhibited':
        item('发送禁用时记录到发送请求的周期数', requests)
    else:
        item('发送请求周期数', send_requests)
        item('实际执行写出数', sent - priming)
        item('ready_for_manual_offboard 记录数', ready_for_offboard)
    item('已编码设定值记录数', encoded)
    item('完整写出设定值记录数', sent)
    item('预热写出数', priming)
    item('编码总数（退出汇总）', totals['encoded_total'][0] if len(totals['encoded_total']) == 1 else '未知')
    item('整帧写出总数（退出汇总）', totals['sent_total'][0] if len(totals['sent_total']) == 1 else '未知')
    item('预热总数（退出汇总）', totals['priming_total'][0] if len(totals['priming_total']) == 1 else '未知')
    item('日志漏写数', '未知' if dropped is None else dropped)
    item('核心状态', dict(states))
    item('板端显示原因', dict(display_reasons.most_common(8)))
    item('估计器状态', dict(estimator_statuses))
    item('故障记录', dict(fault_reasons) or '无')
    item('锁存故障', f'fault 行 {latched_faults}，周期 {latched_cycles}')
    item('包含启动阶段的收包匹配成功/总数', f'{matched}/{match_count}')
    item('启动20秒后稳态收包匹配成功/总数', '未知' if steady_start is None else f'{steady_matched:,}/{steady_count:,}')
    item('保存的视觉帧', '无视觉帧' if frames == 0 else
         f'无目标 {target_counts[False]:,}，有目标 {target_counts[True]:,}，有效位未知 {target_counts[None]:,}')
    item('独立重算匹配数', checked)
    item('缺少前后原始样本的匹配数', missing)
    item('插值重算不一致数', errors)
    item('收包未匹配原因', dict(match_reasons))
    item('进程退出码', '缺少证据' if exit_code is None else exit_code)
    if scope == 'enabled':
        sent_times = [row['sent_ns'] for row in sent_rows if integer(row.get('sent_ns'))]
        if len(sent_times) > 1:
            gaps = sorted((b - a) / 1e6 for a, b in zip(sent_times, sent_times[1:]))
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
