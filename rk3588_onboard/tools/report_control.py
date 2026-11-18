#!/usr/bin/env python3
"""Summarize control evidence; generation success is not test success."""
import argparse
import collections
import json
import math
import re
from pathlib import Path


def report(directory):
    path = Path(directory)
    with (path / 'control.jsonl').open() as source_file:
        rows = [json.loads(line) for line in source_file]
    groups = collections.defaultdict(list)
    for row in rows:
        groups[row['type']].append(row)
    config = json.loads((path / 'control.resolved.json').read_text())['board_runtime']
    lines = ['# control 台架测试报告', '', '本报告不证明飞行效果或PX4实际采用；PX4端证据需单独核实。', '']
    def item(label, value):
        lines.append(f'- {label}：{value}')
    item('控制发送配置', config['enable_control_tx'])
    for name in ('odometry', 'observation_match', 'control_cycle', 'control_encoded', 'control_sent'):
        label = {'odometry':'飞控状态记录数','observation_match':'观测时间匹配记录数','control_cycle':'核心周期记录数','control_encoded':'已编码设定值记录数','control_sent':'完整写出设定值记录数'}[name]
        item(label, len(groups[name]))
    matches = groups['observation_match']
    item('包含启动阶段的匹配成功/总数', f"{sum(r['matched'] for r in matches)}/{len(matches)}")
    starts = [re.search(r'START monotonic_ms=(\d+)', r['event']) for r in groups['transport_event']]
    start = next((int(m[1])*1000000 for m in starts if m), None)
    if start is not None:
        steady = [r for r in matches if r['received_ns'] >= start+20000000000]
        item('启动20秒后匹配成功/总数', f"{sum(r['matched'] for r in steady)}/{len(steady)}")
    source = {(r['epoch'], r['sample_ns']): r for r in groups['odometry'] if r.get('sample_ns') is not None}
    checked, missing, errors = 0, 0, 0
    for r in matches:
        if not r['matched']:
            continue
        left = source.get((r['epoch'], r['left_ns']))
        right = source.get((r['epoch'], r['right_ns']))
        if left is None or right is None:
            missing += 1
            continue
        t, lo, hi = r['observation_ns'], r['left_ns'], r['right_ns']
        f = 0.0 if lo == hi else (t-lo)/(hi-lo)
        good = lo <= t <= hi and hi-lo <= 100000000 and abs(f-r['fraction']) < 1e-10
        for field in ('position', 'velocity'):
            expected = [a+f*(b-a) for a,b in zip(left[field], right[field])]
            good = good and all(x is not None and y is not None and abs(x-y)<1e-8 for x,y in zip(expected,r[field]))
        q0, q1 = left['q'], right['q']
        n0 = math.sqrt(sum(x*x for x in q0)); n1 = math.sqrt(sum(x*x for x in q1))
        q0 = [x/n0 for x in q0]; q1 = [x/n1 for x in q1]
        dot = sum(x*y for x,y in zip(q0,q1))
        if dot < 0:
            q1 = [-x for x in q1]; dot = -dot
        angle = math.acos(min(1.,dot))
        if angle < 1e-6:
            q = [(1-f)*x+f*y for x,y in zip(q0,q1)]
        else:
            q = [(math.sin((1-f)*angle)*x+math.sin(f*angle)*y)/math.sin(angle) for x,y in zip(q0,q1)]
        norm = math.sqrt(sum(x*x for x in q)); q = [x/norm for x in q]
        actual = r['q']
        good = good and min(sum((x-y)**2 for x,y in zip(q,actual)),sum((x+y)**2 for x,y in zip(q,actual))) < 1e-14
        checked += 1
        errors += not good
    item('独立重算匹配数', checked)
    item('缺少前后原始样本的匹配数', missing)
    item('插值重算不一致数', errors)
    item('匹配失败原因' , dict(collections.Counter(r.get('reason') for r in matches if not r['matched'])))
    item('核心状态', dict(collections.Counter(r['state'] for r in groups['control_cycle'])))
    item('故障记录', [r['reason'] for r in groups['control_fault']])
    item('结束记录', groups['control_stop'])
    exit_path = path.with_suffix('.exit')
    item('进程退出码', exit_path.read_text().strip() if exit_path.exists() else '缺少证据')
    complete = bool(groups['control_stop']) and exit_path.exists() and exit_path.read_text().strip() == '0'
    dropped = groups['control_stop'][-1].get('log_dropped', 0) if groups['control_stop'] else 0
    failed_stop = bool(groups['control_stop']) and groups['control_stop'][-1].get('result') != 0
    verdict = '未通过' if failed_stop else '证据不足' if not complete else '未通过' if errors else '需复核' if dropped or missing or not matches or any(not r['matched'] for r in matches) else '时间匹配检查通过；PX4采用待单独核实'
    lines.insert(2, '**本报告结论：' + verdict + '**')
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    content = report(args.directory)
    with open(args.output, 'x') as output:
        output.write(content)
    print(content)
