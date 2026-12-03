"""Generate a human-readable B02 report; standard library, no board access."""
import argparse
import hashlib
import json
import re
from pathlib import Path

from analyze_time import analyze


def build_report(flight, vision):
    checks = []
    details = []
    def number(value):
        return '无数据' if value is None else f'{value:.2f}'
    def add(name, status, explanation):
        checks.append((name, status, explanation))
    def check(name, ok, explanation, bad='需复核'):
        add(name, '通过' if ok else bad, explanation)
    for label, directory in [('飞控', flight), ('视觉', vision)]:
        exit_path = directory.with_name(directory.name + '.exit')
        try:
            code = int(exit_path.read_text().strip())
            check(label + '退出', code == 0, '程序正常结束（退出码0）' if code == 0 else f'程序报告异常结束，退出码为{code}', '未通过')
        except (OSError, ValueError):
            add(label + '退出', '证据不足', f'缺少或无法解析 {exit_path.name}')
    try:
        a = analyze(flight)
        events = (flight / 'events.log').read_text()
        start = int(re.search(r'START monotonic_ms=(\d+)', events)[1])
        stop = re.search(r'STOP monotonic_ms=(\d+)', events)
        if stop:
            duration = (int(stop[1]) - start) / 1000
            check('飞控运行时长', duration >= 899, f'运行了 {duration:.2f}秒，目标15分钟；计时起止允许相差1秒', '未通过')
        else:
            add('飞控运行时长', '证据不足', '缺少STOP，不能确认完整运行')
        steady = a['steady_after_20s']
        if steady:
            hz = steady['received_hz']
            check('飞控每秒收到多少条数据', 95 <= hz <= 105, f'启动20秒后，平均每秒收到 {hz:.2f}条；本次要求95～105条')
            coverage = steady['sync_valid_fraction']
            check('飞控数据的时间是否一直能换算', coverage == 1, f'启动20秒后，同步有效率 {coverage:.2%}，分母为收到的里程计记录。要求整个阶段都可用', '未通过')
            passed, total = steady['odometry_passed'], steady['records']
            details.append(f'启动20秒后，里程计检查通过 {passed:,}/{total:,}（{passed / total:.2%}）。')
            segments = steady['sync_invalid_segments_ns']
            if segments:
                lengths = [(end - begin) / 1e9 for begin, end in segments]
                details.append(f'按里程计接收时刻统计，同步失效共 {len(segments)} 段，最长 {max(lengths):.3f} 秒。'
                               '从每段首条失效记录计到首条恢复记录，未恢复的尾段计至会话结束。')
                details += [f'- 板端单调时间 {begin / 1e9:.3f}～{end / 1e9:.3f} 秒，持续 {length:.3f} 秒。'
                            for (begin, end), length in zip(segments, lengths)]
            else:
                details.append('稳态窗口内保存的里程计记录均未显示同步失效。')
            age = steady['sample_age_ms']
            details.append(f'通过检查的里程计样本在收到时的年龄中位数 {number(age["median"])} 毫秒，'
                           f'P95 {number(age["p95"])} 毫秒，范围 {number(age["min"])}～{number(age["max"])} 毫秒。')
            gap = steady['max_interval_including_boundaries_ms']
            check('最长多久没收到飞控数据', gap <= 100, f'启动20秒后，最长约 {gap:.2f}毫秒没有收到新的飞控里程计数据；要求不超过100毫秒，也检查统计起止处的等待')
        else:
            add('启动20秒后的飞控统计', '证据不足', '缺少启动20秒后的有效记录或结束记录，无法计算')
        reasons = a['reasons']
        rejected = {k: v for k, v in reasons.items() if k not in ('ready', 'sync_invalid')}
        check('飞控数据是否重复、时间是否异常', not rejected and not a['sample_repeats'] and not a['sample_regressions'],
              f'时间戳重复 {a["sample_repeats"]}次，时间往回跳 {a["sample_regressions"]}次；因其他检查不通过而未采用的数据：{rejected or "无"}')
        check('飞控是否重新计算过位置或姿态', a['odometry_reset_changes'] == 0,
              f'飞控报告位置或姿态估计被重置 {a["odometry_reset_changes"]}次；需核查当时环境和飞控状态，不能仅凭此认定时间同步有问题')
        managed = [dict(re.findall(r'(\w+)=([^ ]+)', l)) for l in events.splitlines() if l.startswith('MANAGED ') and 'id=331 ' in l]
        restored = bool(managed) and all(x.get('known') == '1' and x.get('dirty') == '0' for x in managed) and not a['restore_required']
        check('测试结束后是否恢复原来的发送频率', restored, '已记录原设置且没有待恢复项' if restored else '没有足够记录证明原来的发送频率已恢复', '未通过')
        restores = [l for l in events.splitlines() if l.startswith('RESULT ') and 'stage=restore' in l and 'id=331 ' in l]
        unchanged = any(x.get('original') == x.get('target') and
                        f"INTERVAL_UNCHANGED id=331 interval_us={x.get('original')}\n" in events
                        for x in managed)
        if any('interval_received=1' in l and 'ack=0 ' in l for l in restores):
            add('是否向飞控查回设置并确认恢复', '通过', '飞控确认设置命令，并返回了恢复后的发送间隔')
        elif restored and unchanged:
            add('是否向飞控查回设置并确认恢复', '通过', '查回的原间隔已等于目标，测试期间沿用该设置')
        else:
            add('是否向飞控查回设置并确认恢复', '证据不足', '没有找到向飞控重新查询并确认设置的记录')
        check('是否发生意外解锁或串口断开', not any(x in events for x in ('ARMED_ABORT', 'SERIAL_DISCONNECTED')), '检查意外解锁中止及串口断开事件', '未通过')
        rtt = a['accepted_rtt_ms']
        age = a['diagnostic_candidate_age_ms']
        details += [f'共收到 {a["odometry_records"]}条飞控里程计数据，其中 {reasons.get("ready", 0)}条通过时间和数据检查，{reasons.get("sync_invalid", 0)}条因时间换算尚不可用而未采用（包含刚启动的准备阶段）。',
                    f'同步请求收到回复 {a["sync_responses"]}次，其中 {a["sync_accepted"]}次通过响应检查。回复通过检查，不代表时间换算已经准备好。',
                    f'一次同步消息发出再收到回复，通常耗时 {number(rtt["median"])}毫秒，最长 {number(rtt["max"])}毫秒。这是往返耗时，不是两台设备时钟的误差。',
                    f'把飞控时间换算到板卡时间后，数据收到时通常已过去 {number(age["median"])}毫秒，候选值范围 {number(age["min"])}～{number(age["max"])}毫秒。负值表示换算后时间落在接收时刻之后；候选值还需要程序检查才能使用。']
    except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
        add('飞控日志分析', '证据不足', str(error))
    try:
        records = []
        malformed = 0
        for line in (vision / 'vision.jsonl').read_text().splitlines():
            try:
                record = json.loads(line)
            except ValueError:
                malformed += 1
                continue
            if isinstance(record, dict):
                records.append(record)
            else:
                malformed += 1
        summaries = [x for x in records if x.get('type') == 'vision_summary']
        frames = [x for x in records if x.get('type') == 'vision_frame']
        stops = [x for x in records if x.get('type') == 'vision_stop']
        check('视觉日志能否正常读取', malformed == 0, f'格式错误的记录 {malformed} 行（每行应为 JSON 对象）', '未通过')
        if summaries:
            s = summaries[-1]
            hz = s['receive_hz']
            check('视觉每秒收到多少条数据', hz is not None and 47.5 <= hz <= 52.5, f'整个接收阶段平均每秒约 {hz:.2f}条；本次要求47.5～52.5条' if hz is not None else '没有可用的接收速度统计')
            check('视觉数据格式是否正确', s['datagrams'] > 0 and s['datagrams'] == s['protocol_valid'], f'接收 {s["datagrams"]}，协议有效 {s["protocol_valid"]}', '未通过')
            check('收到的视觉数据是否都写进日志', len(frames) == s['datagrams'], f'逐帧记录 {len(frames)} / 接收 {s["datagrams"]}')
            details.append(f'可识别的新图像帧 {s["new_frames"]}条，可供算法使用的视觉观测 {s["eligible_observations"]}条。待机时这些数量可以为0；这表示数据包在传输，不表示已经拿到有效的目标观测。')
        else:
            add('视觉统计', '证据不足', '缺少vision_summary')
        if len(frames) > 1:
            span = (frames[-1]['received_ns'] - frames[0]['received_ns']) / 1e9
            gap = max(b['received_ns'] - a['received_ns'] for a, b in zip(frames, frames[1:])) / 1e6
            check('视觉是否持续接收了15分钟', span >= 899, f'逐帧首尾 {span:.3f}s；目标900秒，允许1秒边界差', '未通过')
            check('最长多久没收到视觉数据', gap <= 100, f'已保存的相邻两条数据最长相隔 {gap:.2f}毫秒；要求不超过100毫秒。日志若漏写，不能凭此确认实际接收间隔')
        else:
            add('视觉是否持续接收了15分钟及间隔', '证据不足', '不足两条逐帧记录')
        if stops:
            check('视觉结束', stops[-1]['result'] == 0, '已写入正常结束记录' if stops[-1]['result'] == 0 else f'结束记录显示错误，错误码{stops[-1]["result"]}', '未通过')
            dropped = stops[-1]['log_dropped']
            check('是否漏写了视觉诊断日志', dropped == 0, f'有 {dropped}条诊断记录没能写入日志；不一定是视觉数据包丢失，但会减少排查依据')
        else:
            add('视觉结束', '证据不足', '缺少vision_stop')
    except (OSError, ValueError, KeyError, TypeError) as error:
        add('视觉日志分析', '证据不足', str(error))
    statuses = {x[1] for x in checks}
    overall = ('未通过' if '未通过' in statuses else '证据不足' if '证据不足' in statuses else '需复核' if '需复核' in statuses else '通过')
    lines = ['# B02：飞控和视觉连续接收15分钟测试报告', '', f'**最终结论：{overall}**', '',
             '这次检查的是：飞控和视觉数据能否持续收到、飞控时间能否换算成板卡时间、测试能否正常结束。没有测试锁定目标后的视觉观测，也没有发送控制指令。', '',
             '|检查项|判定|实际情况与判断依据|', '|---|---|---|']
    for name, status, explanation in checks:
        lines.append(f'|{name}|{status}|{explanation.replace(chr(10), " ").replace("|", "/")}|')
    lines += ['', '## 哪些地方需要处理', '']
    for name, status, explanation in checks:
        if status != '通过':
            lines.append(f'- **{name}：{status}**。{explanation}')
    if any(name == '飞控数据的时间是否一直能换算' and status != '通过' for name, status, _ in checks):
        lines.append('建议先排查时间换算为什么中途不可用，再用相同条件重测。不要通过放宽门槛来把本轮改判为通过。')
    if overall == '通过':
        lines.append('本轮日志判读通过；保留日志、配置及版本信息，再按手册推进下一项测试。')
    lines += ['', '## 这些数字是什么意思', ''] + details
    lines += ['', '## 用了哪些日志，还有哪些没有验证', '', f'- 飞控目录：`{flight}`', f'- 视觉目录：`{vision}`',
              '- 未连接板卡，不能核实退出后资源释放、hezi运行及板端/电脑文件哈希一致性。',
              '- 平均每秒收包正常，不代表中间没有停顿。因此同时检查两条数据之间最长隔了多久。时间换算成功比例只统计已收到的数据。',
              '- 阈值来自B02手册，是离线验收条件，不修改板端行为。原始文件不改写。',
              '- 本命令退出0只代表报告生成成功，测试结论以报告为准。', '', '### 输入SHA256', '']
    for path in [flight/'timing.jsonl', flight/'events.log', vision/'vision.jsonl']:
        if path.is_file():
            lines.append(f'- `{path}`：`{hashlib.sha256(path.read_bytes()).hexdigest()}`')
    return overall, '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='生成B02可读报告；无需先运行两个分析命令')
    parser.add_argument('flight', type=Path, help='飞控会话目录')
    parser.add_argument('vision', type=Path, help='视觉会话目录')
    parser.add_argument('--output', type=Path, help='报告路径，默认飞控目录的父目录/B02-report.md')
    args = parser.parse_args()
    output = args.output or args.flight.parent/'B02-report.md'
    if output.exists():
        parser.error(f'报告已存在，使用--output指定新文件：{output}')
    # Refuse to overwrite existing files, including source logs.
    overall, report = build_report(args.flight, args.vision)
    with output.open('x') as stream:
        stream.write(report)
    print(report)
    print(f'报告位置：{output.resolve()}')


if __name__ == '__main__':
    main()
