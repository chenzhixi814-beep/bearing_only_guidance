"""Offline report regressions for incomplete and contradictory evidence."""
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest

spec = importlib.util.spec_from_file_location(
    'control_report', Path(__file__).parents[1] / 'tools/report_control.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ReportTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'session.with-suffix'
        self.path.mkdir()
        (self.path / 'control.resolved.json').write_text(json.dumps(
            {'board_runtime': {'enable_control_tx': False}}))
        self.exit = self.path.with_name(self.path.name + '.exit')
        self.exit.write_text('0\n')
        self.match = dict(type='observation_match', matched=True, epoch=0,
                          received_ns=25_000_000_000,
                          left_ns=100, right_ns=200, observation_ns=125,
                          fraction=.25, q=[1, 0, 0, 0], position=[2, 0, 0],
                          velocity=[2, 0, 0])
        self.stop = dict(type='control_stop', result=0, log_dropped=0)
        self.rows = [
            dict(type='odometry', epoch=0, sample_ns=t, q=[1, 0, 0, 0],
                 position=[v, 0, 0], velocity=[v, 0, 0])
            for t, v in [(100, 0), (200, 8)]
        ] + [self.match, self.stop,
             dict(type='transport_event', event='START monotonic_ms=0'),
             dict(type='transport_event', event='STOP monotonic_ms=1000000'),
             dict(type='vision_frame', protocol_valid=True, target_valid=True)]

    def report(self, *extra, verdict, scope='inhibited'):
        rows = [json.dumps(row) for row in self.rows] + list(extra)
        (self.path / 'control.jsonl').write_text('\n'.join(rows) + '\n')
        result = module.report(self.path, scope=scope)
        self.assertIn(f'**本报告结论：{verdict}**', result)
        return result

    def set_enabled(self, enabled=True):
        (self.path / 'control.resolved.json').write_text(json.dumps(
            {'board_runtime': {'enable_control_tx': enabled}}))

    def set_v2(self, enabled=True):
        (self.path / 'control.resolved.json').write_text(json.dumps(
            {'board_runtime': {'enable_control_tx': enabled,
                               'log_version': 2}}))

    def v2_enabled_rows(self, ready_ns=20_000_000_000, fault_ns=None,
                        write=None):
        rows = [row for row in self.rows
                if row.get('type') in ('odometry', 'observation_match')]
        cycle = dict(type='control_cycle', cycle_id=1, now_ns=25_000_000_000,
                     tx_enabled=True, send_requested=True, state='tracking',
                     estimator_status=0, latched=False, engaged=True,
                     display_reason='send requested', tx_block_reason=None,
                     skipped_cycles=0, late_cycles=0, tx_id=1)
        encoded = dict(type='control_encoded', tx_id=1, msgid=84,
                       interface='position', position=[2, 0, 0], yaw=0.0,
                       stamp_ns=25_000_000_000, target_system=1,
                       coordinate_frame=1, type_mask=2552)
        written = dict(type='control_write', tx_id=1, cycle_id=1,
                       result='complete', post_write='accepted',
                       bytes_accepted=65, msgid=84, interface='position',
                       position=[2, 0, 0], yaw=0.0, frame_bytes=65,
                       coordinate_frame=1, type_mask=2552,
                       payload_hex=struct.pack('<I11fHBBB', 25_000, 2,
                                               *([0] * 10), 2552, 1, 1, 1).hex(),
                       latency_take_ns=1_000_000)
        if write:
            written.update(write)
        rows += [
            dict(type='control_ready', now_ns=ready_ns, cycle_id=1,
                 mode='standby'),
            cycle, encoded, written,
            dict(type='control_sent', tx_id=1, cycle_id=1, priming_only=False,
                 sent_ns=25_000_000_000, ready_for_manual_offboard=True),
            dict(type='vision_frame', protocol_valid=True, target_valid=True),
            dict(type='control_stop', result=0, log_dropped=0,
                 encoded_total=1, serial_total=1, sent_total=1,
                 priming_total=0, control_tx_frames=1, serial_tx_frames=2),
            dict(type='transport_event', event='START monotonic_ms=0'),
            dict(type='transport_event', event='CLEANUP at=30000'),
            dict(type='transport_event', event='STOP monotonic_ms=40000000'),
        ]
        if fault_ns is not None:
            rows.insert(0, dict(type='control_fault', reason='sync invalid',
                                latched=False, now_ns=fault_ns))
        return rows

    def v2_report(self, rows, scope='enabled'):
        (self.path / 'control.jsonl').write_text(
            '\n'.join(json.dumps(row) for row in rows) + '\n')
        return module.report(self.path, scope=scope)

    def enabled_rows(self):
        rows = [row for row in self.rows
                if row.get('type') in ('odometry', 'observation_match')]
        rows += [
            dict(type='control_cycle', tx_enabled=True, send_requested=True,
                 state='tracking', estimator_status=0, latched=False,
                 engaged=True, display_reason='send requested'),
            dict(type='control_encoded'), dict(type='control_encoded'),
            dict(type='control_sent', priming_only=False, sent_ns=25_000_000_000,
                 ready_for_manual_offboard=True),
            dict(type='control_sent', priming_only=False, sent_ns=25_020_000_000,
                 ready_for_manual_offboard=True),
            dict(type='vision_frame', protocol_valid=True, target_valid=True),
            dict(type='control_stop', result=0, log_dropped=0,
                 encoded_total=2, serial_total=2, sent_total=2,
                 priming_total=0),
            dict(type='transport_event', event='START monotonic_ms=0'),
            dict(type='transport_event', event='STOP monotonic_ms=1000000'),
        ]
        return rows

    def test_disabled_request_is_consistent_with_zero_transmissions(self):
        self.rows.append(dict(type='control_cycle', tx_enabled=False, send_requested=True))
        self.stop.update(encoded_total=0, sent_total=0, priming_total=0)
        result = self.report(verdict='离线禁发证据检查通过')
        self.assertIn('发送禁用时记录到发送请求的周期数：1', result)
        self.assertIn('插值重算不一致数：0', result)

    def test_transmission_evidence_overrides_damaged_rows(self):
        for kind in ('control_sent', 'control_encoded'):
            with self.subTest(kind=kind):
                result = self.report(json.dumps({'type': kind}), 'null', verdict='未通过')
                self.assertIn('禁发会话出现编码或整帧写出证据', result)
                self.assertIn('第 9 行', result)

    def test_written_total_exceeds_encoded_total(self):
        self.stop.update(encoded_total=0, sent_total=1, log_dropped=2)
        result = self.report(verdict='未通过')
        self.assertIn('整帧写出数超过编码总数', result)

    def test_empty_vector_and_malformed_lines(self):
        self.match['velocity'] = []
        result = self.report('null', '{bad}', verdict='证据不足')
        self.assertIn('observation_match 第 3 行：velocity 应为 3 维有限数值向量', result)
        self.assertIn('control.jsonl 第 8 行', result)
        self.assertIn('control.jsonl 第 9 行', result)

    def test_invalid_utf8_line_is_incomplete_not_a_crash(self):
        data = '\n'.join(json.dumps(row) for row in self.rows) + '\n'
        (self.path / 'control.jsonl').write_bytes(data.encode() + b'\xff\n')
        result = module.report(self.path)
        self.assertIn('**本报告结论：证据不足**', result)
        self.assertIn('control.jsonl 第 8 行', result)

    def test_exit_conflict_and_missing_exit(self):
        self.exit.write_text('1\n')
        result = self.report(verdict='未通过')
        self.assertIn('result 0 与外部退出码 1 不一致', result)
        self.exit.unlink()
        self.assertIn('缺少退出码', self.report(verdict='证据不足'))

    def test_nonzero_stop_is_seen_before_a_later_zero_stop(self):
        result = self.report(json.dumps({**self.stop, 'result': -1}), verdict='未通过')
        self.assertIn('control_stop 重复', result)
        self.assertIn('control_stop 第 8 行：result 为 -1', result)

    def test_mismatch_overrides_missing_exit(self):
        self.exit.unlink()
        self.match['velocity'] = [3, 0, 0]
        self.assertIn('插值重算不一致数：1', self.report(verdict='未通过'))

    def test_old_format_and_dropped_logs(self):
        self.assertIn('编码总数（退出汇总）：未知',
                      self.report(verdict='离线禁发证据检查通过'))
        self.assertIn('串口整帧写出总数（退出汇总）：未知', self.report(
            verdict='离线禁发证据检查通过'))
        self.stop['log_dropped'] = 2
        result = self.report(verdict='证据不足')
        self.assertIn('逐条记录数为下界', result)
        self.assertIn('编码或整帧写出总数未知', result)


    def test_fault_is_reviewed_and_missing_latched_is_incomplete(self):
        self.report(json.dumps({'type': 'control_fault', 'reason': 'heartbeat stale',
                                'latched': False}), verdict='需复核')
        self.report(json.dumps({'type': 'control_fault', 'reason': 'heartbeat stale',
                                'latched': True}), verdict='需复核')
        self.report(json.dumps({'type': 'control_fault', 'reason': 'heartbeat stale'}),
                    verdict='证据不足')
        self.report(json.dumps({'type': 'control_cycle', 'tx_enabled': False,
                                'send_requested': False, 'state': 'fault'}),
                    verdict='证据不足')

    def test_missing_start_or_stop_is_incomplete(self):
        original = list(self.rows)
        for token in ('START', 'STOP'):
            with self.subTest(token=token):
                self.rows = [row for row in original
                             if not (row.get('type') == 'transport_event' and
                                     row.get('event', '').startswith(token))]
                self.report(verdict='证据不足')

    def test_short_or_inverted_session_has_no_steady_window(self):
        for start, stop, detail in [
                (0, 1, '会话在稳态窗口开始前已结束'),
                (0, 20_000, '会话在稳态窗口开始前已结束'),
                (1000, 999, 'STOP 时间未晚于 START')]:
            with self.subTest(start=start, stop=stop):
                self.rows[-3]['event'] = f'START monotonic_ms={start}'
                self.rows[-2]['event'] = f'STOP monotonic_ms={stop}'
                result = self.report(verdict='证据不足')
                self.assertIn(detail, result)
                self.assertIn('启动20秒后稳态收包匹配成功/总数：未知', result)

    def test_steady_window_excludes_records_after_stop(self):
        self.rows[-2]['event'] = 'STOP monotonic_ms=25000'
        self.match['received_ns'] = 25_000_999_999
        later = json.dumps(dict(self.match, received_ns=25_001_000_000))
        result = self.report(later, verdict='证据不足')
        self.assertIn('received_ns 超出 START/STOP 会话范围', result)
        self.assertIn('启动20秒后稳态收包匹配成功/总数：1/1', result)

    def test_dropped_totals_are_review_and_mismatch_fails(self):
        self.stop.update(encoded_total=0, sent_total=0, priming_total=0, log_dropped=2)
        self.assertIn('逐条记录数为下界', self.report(verdict='需复核'))
        self.set_enabled()
        self.rows = self.enabled_rows()
        self.rows[-3]['encoded_total'] = 3
        self.report(verdict='未通过', scope='enabled')

    def test_vision_frame_missing_target_valid_is_incomplete(self):
        del self.rows[-1]['target_valid']
        result = self.report(verdict='证据不足')
        self.assertIn('vision_frame 第 7 行：target_valid 缺失或无效', result)
        self.assertIn('有效位未知 1', result)

    def test_protocol_invalid_vision_is_not_target_evidence(self):
        self.rows[-1] = dict(type='vision_frame', protocol_valid=False,
                             length=32, target_valid=True)
        result = self.report(verdict='证据不足')
        self.assertIn('协议无效 1', result)
        self.assertIn('没有协议有效的视觉帧', result)
        self.assertNotIn('有目标 1', result)

    def test_short_protocol_invalid_frame_has_no_target_field_error(self):
        self.rows[-1] = dict(type='vision_frame', protocol_valid=False, length=7)
        result = self.report(verdict='证据不足')
        self.assertIn('协议无效 1', result)
        self.assertNotIn('target_valid 缺失或无效', result)

    def test_no_vision_frames_and_all_targetless(self):
        original = list(self.rows)
        self.rows = [row for row in original if row.get('type') != 'vision_frame']
        self.assertIn('无视觉帧', self.report(verdict='证据不足'))
        self.rows = [dict(row, target_valid=False)
                     if row.get('type') == 'vision_frame' else row
                     for row in original]
        self.assertIn('全部无目标', self.report(verdict='需复核'))

    def test_enabled_scope_pass_and_tx_disabled_fails(self):
        self.set_enabled()
        self.rows = self.enabled_rows()
        result = self.report(verdict='启用发送本地证据检查通过', scope='enabled')
        self.assertIn('启用发送本地证据检查通过', result)
        self.assertIn('不证明 PX4 接收、采用或飞行效果', result)
        self.assertIn('本地写出间隔中位数/最大（ms）：20.000/20.000', result)
        for row in self.rows:
            if row.get('type') == 'control_cycle':
                row['tx_enabled'] = False
        self.report(verdict='未通过', scope='enabled')

    def test_missing_or_invalid_write_timestamp_suppresses_intervals(self):
        self.set_enabled()
        for stamp in (None, '25000000000', -1):
            with self.subTest(stamp=stamp):
                self.rows = self.enabled_rows()
                first_write = self.rows[6]
                if stamp is None:
                    del first_write['sent_ns']
                else:
                    first_write['sent_ns'] = stamp
                result = self.report(verdict='证据不足', scope='enabled')
                self.assertIn('control_sent 第 7 行：sent_ns 缺失或无效', result)
                self.assertNotIn('本地写出间隔中位数/最大', result)

    def test_reversed_write_timestamps_suppress_intervals(self):
        self.set_enabled()
        self.rows = self.enabled_rows()
        first_write, second_write = self.rows[6:8]
        first_write['sent_ns'], second_write['sent_ns'] = (
            second_write['sent_ns'], first_write['sent_ns'])
        result = self.report(verdict='证据不足', scope='enabled')
        self.assertIn('control_sent 第 8 行：sent_ns 早于第 7 行', result)
        self.assertNotIn('本地写出间隔中位数/最大', result)

    def test_missing_or_invalid_write_kind_is_unknown(self):
        self.set_enabled()
        for flag in (None, 'false'):
            with self.subTest(flag=flag):
                self.rows = self.enabled_rows()
                for row in self.rows:
                    if row['type'] == 'control_sent':
                        if flag is None:
                            del row['priming_only']
                        else:
                            row['priming_only'] = flag
                self.rows[-3]['priming_total'] = 1
                result = self.report(verdict='证据不足', scope='enabled')
                self.assertIn('priming_only 缺失或无效', result)
                self.assertIn('已确认的执行写出记录数：0', result)
                self.assertIn('类型未知的写出记录数：2', result)
                self.assertIn('串口整帧写出总数（退出汇总）：2', result)

    def test_damaged_rows_leave_totals_unconfirmed(self):
        self.set_enabled()
        self.rows = [row for row in self.enabled_rows() if row['type'] != 'control_encoded']
        result = self.report('{bad}', 'null', verdict='证据不足', scope='enabled')
        self.assertNotIn('与逐条记录数不一致', result)
        self.rows[-3]['sent_total'] = 1
        result = self.report('{bad}', verdict='未通过', scope='enabled')
        self.assertIn('sent_total 小于已保存的逐条记录数', result)

    def test_missing_serial_total_from_older_summary_is_unknown(self):
        self.stop.update(encoded_total=0, sent_total=0, priming_total=0)
        result = self.report(verdict='离线禁发证据检查通过')
        self.assertIn('串口整帧写出总数（退出汇总）：未知', result)
        self.assertNotIn('整帧写出后拒绝数', result)

    def test_serial_only_summary_is_incomplete(self):
        self.stop.clear()
        self.stop.update(type='control_stop', result=0, log_dropped=0,
                         serial_total=0)
        result = self.report(verdict='证据不足')
        self.assertIn('control_stop 第 4 行：encoded_total 缺失', result)

    def test_serial_total_includes_post_write_rejects(self):
        self.set_enabled()
        self.rows = self.enabled_rows()
        self.rows[-3].update(encoded_total=3, serial_total=3, sent_total=2,
                             log_dropped=1)
        result = self.report(verdict='需复核', scope='enabled')
        self.assertIn('串口整帧写出总数（退出汇总）：3', result)
        self.assertIn('整帧写出后拒绝数（serial_total - sent_total）：1', result)

    def test_serial_total_must_bracket_accepted_and_encoded(self):
        self.set_enabled()
        self.rows = self.enabled_rows()
        self.rows[-3]['serial_total'] = 1
        result = self.report(verdict='未通过', scope='enabled')
        self.assertIn('串口整帧写出总数小于通过写后检查的写出数', result)
        self.assertIn('整帧写出后拒绝数（serial_total - sent_total）：不可计算', result)
        self.assertNotIn('：-1', result)
        self.rows = self.enabled_rows()
        self.rows[-3]['serial_total'] = 3
        result = self.report(verdict='未通过', scope='enabled')
        self.assertIn('串口整帧写出总数超过编码总数', result)
        self.assertIn('整帧写出后拒绝数（serial_total - sent_total）：不可计算', result)

    def test_null_serial_total_is_incomplete(self):
        self.set_enabled()
        self.rows = self.enabled_rows()
        self.rows[-3]['serial_total'] = None
        result = self.report(verdict='证据不足', scope='enabled')
        self.assertIn('serial_total 无效', result)
        self.assertIn('串口整帧写出总数（退出汇总）：未知', result)

    def test_inhibited_serial_total_is_failure(self):
        self.stop['serial_total'] = 1
        self.assertIn('禁发会话出现编码或整帧写出证据',
                      self.report(verdict='未通过'))

    def test_enabled_zero_send_and_priming_only(self):
        self.set_enabled()
        self.rows = [row for row in self.rows
                     if row.get('type') in ('odometry', 'observation_match')]
        self.rows += [
            dict(type='vision_frame', protocol_valid=True, target_valid=True),
            dict(type='control_stop', result=0, log_dropped=0,
                 encoded_total=0, sent_total=0, priming_total=0),
            dict(type='transport_event', event='START monotonic_ms=0'),
            dict(type='transport_event', event='STOP monotonic_ms=1000000'),
        ]
        self.report(verdict='证据不足', scope='enabled')
        self.rows.insert(-4, dict(type='control_cycle', tx_enabled=True,
                                  send_requested=True, state='holding'))
        self.report(verdict='未通过', scope='enabled')
        self.rows = self.enabled_rows()
        for row in self.rows:
            if row.get('type') == 'control_sent':
                row['priming_only'] = True
            if row.get('type') == 'control_stop':
                row.update(encoded_total=2, sent_total=2, priming_total=2)
        self.report(verdict='需复核', scope='enabled')

    def test_v2_encoded_count_is_reported(self):
        self.set_v2()
        text = self.v2_report(self.v2_enabled_rows())
        self.assertIn('已编码设定值记录数：1', text)

    def test_v2_stop_requires_all_four_totals(self):
        self.set_v2()
        fields = ('encoded_total', 'serial_total', 'sent_total', 'priming_total')
        for missing in (fields, *[(field,) for field in fields]):
            with self.subTest(missing=missing):
                rows = self.v2_enabled_rows()
                stop = next(row for row in rows if row['type'] == 'control_stop')
                for field in missing:
                    del stop[field]
                text = self.v2_report(rows)
                self.assertIn('本报告结论：证据不足', text)
                for field in missing:
                    self.assertIn(f'{field} 缺失', text)

    def test_v2_match_after_ready_does_not_hide_misses(self):
        self.set_v2()
        rows = self.v2_enabled_rows()
        miss = dict(type='observation_match', matched=False, reason='no_valid_bracket')
        text = self.v2_report(rows + [dict(miss, received_ns=19_999_999_999)])
        self.assertIn('本报告结论：启用发送本地证据检查通过', text)
        for stamp in (20_000_000_000, 26_000_000_000):
            with self.subTest(stamp=stamp):
                text = self.v2_report(rows + [dict(miss, received_ns=stamp)])
                self.assertIn('本报告结论：需复核', text)
                self.assertIn('存在未匹配记录', text)

    def test_v2_startup_wait_fault_is_not_reviewed(self):
        self.set_v2()
        text = self.v2_report(self.v2_enabled_rows(fault_ns=1_000_000_000))
        self.assertIn('**本报告结论：启用发送本地证据检查通过**', text)
        self.assertIn('启动阶段预期等待故障/周期：1 / 0', text)

    def test_v2_post_ready_fault_is_reviewed(self):
        self.set_v2()
        text = self.v2_report(self.v2_enabled_rows(fault_ns=30_000_000_000))
        self.assertIn('**本报告结论：需复核**', text)
        self.assertIn('存在故障记录或 fault 周期，需人工复核', text)

    def test_v2_cancelled_and_failed_write_rules(self):
        self.set_v2()
        cancelled = self.v2_enabled_rows()
        for row in cancelled:
            if row.get('type') == 'control_write':
                row.update(result='cancelled', reason='runtime_stopping',
                           post_write=None, latency_take_ns=None, bytes_accepted=0)
            if row.get('type') == 'control_stop':
                row.update(sent_total=0, serial_total=0, control_tx_frames=0)
        cancelled = [row for row in cancelled if row['type'] != 'control_sent']
        text = self.v2_report(cancelled)
        self.assertNotIn('串口写出失败', text)
        self.assertNotIn('本报告结论：未通过', text)
        self.assertIn('取消终态原因：{\'runtime_stopping\': 1}', text)
        failed = self.v2_enabled_rows()
        for row in failed:
            if row.get('type') == 'control_write':
                row.update(result='partial', reason='partial_then_error',
                           post_write=None, bytes_accepted=10)
        text = self.v2_report(failed)
        self.assertIn('**本报告结论：未通过**', text)
        self.assertIn('串口写出失败', text)

    def test_v2_payload_mismatch_fails(self):
        self.set_v2()
        rows = self.v2_enabled_rows()
        for row in rows:
            if row.get('type') == 'control_write':
                row['position'] = [9, 0, 0]
        text = self.v2_report(rows)
        self.assertIn('**本报告结论：未通过**', text)
        self.assertIn('编码记录与最终写出载荷不一致', text)

    def test_v2_rejects_conflicting_wire_evidence(self):
        self.set_v2()
        for kind, updates, message in (
                ('control_write', {'payload_hex': 'ff'}, '最终写出载荷不一致'),
                ('control_write', {'bytes_accepted': 0}, '已写字节数矛盾'),
                ('control_sent', {'tx_id': 90}, '记录的 tx_id 不一致')):
            with self.subTest(updates=updates):
                rows = self.v2_enabled_rows()
                next(row for row in rows if row['type'] == kind).update(updates)
                text = self.v2_report(rows)
                self.assertIn('本报告结论：未通过', text)
                self.assertIn(message, text)

    def test_v2_completed_frame_during_shutdown(self):
        self.set_v2()
        rows = self.v2_enabled_rows()
        copy_types = {'control_cycle', 'control_encoded', 'control_write'}
        for row in tuple(rows):
            if row['type'] in copy_types:
                rows.append(dict(row, tx_id=2, cycle_id=2))
                if row['type'] == 'control_write':
                    rows[-1]['post_write'] = 'rejected_stopping'
            if row['type'] == 'control_stop':
                row.update(encoded_total=2, serial_total=2, control_tx_frames=2)
        report = self.v2_report(rows)
        self.assertIn('本报告结论：启用发送本地证据检查通过', report)
        self.assertIn('整帧写出后拒绝数（serial_total - sent_total）：1', report)
        stop = next(row for row in rows if row['type'] == 'control_stop')
        for dropped in (0, 1):
            with self.subTest(dropped=dropped):
                stop.update(serial_total=1, log_dropped=dropped)
                report = self.v2_report(rows)
                self.assertIn('本报告结论：未通过', report)
                self.assertIn('serial_total 小于已保存的 control_write 整帧数', report)
                self.assertIn('整帧写出后拒绝数（serial_total - sent_total）：不可计算', report)
        stop.update(encoded_total=3, serial_total=3, log_dropped=0)
        rows.append(dict(
            next(row for row in rows if row['type'] == 'control_encoded'),
            tx_id=3, cycle_id=3))
        rows.append(dict(type='control_candidate', disposition='framing_error',
                         tx_id=3, cycle_id=3))
        rows.append(dict(
            next(row for row in rows if row['type'] == 'control_cycle'),
            tx_id=3, cycle_id=3))
        report = self.v2_report(rows)
        self.assertIn('本报告结论：未通过', report)
        self.assertIn('serial_total 与 control_write 整帧数不一致', report)
        stop['log_dropped'] = 1
        self.assertNotIn('serial_total 与 control_write 整帧数不一致', self.v2_report(rows))
        del rows[-3:]
        stop.update(encoded_total=2, serial_total=2, log_dropped=0)
        without_cleanup = [row for row in rows
                           if not row.get('event', '').startswith('CLEANUP')]
        report = self.v2_report(without_cleanup)
        self.assertIn('本报告结论：证据不足', report)
        write = next(row for row in rows
                     if row['type'] == 'control_write' and row['tx_id'] == 2)
        write['post_write'] = 'generation_mismatch'
        self.assertIn('本报告结论：未通过', self.v2_report(rows))
        write['post_write'] = 'rejected_stopping'
        self.exit.write_text('1\n')
        self.assertIn('本报告结论：未通过', self.v2_report(rows))

    def test_v2_missing_final_frame_is_incomplete(self):
        self.set_v2()
        for result, reason in (('cancelled', 'runtime_stopping'),
                               ('error', 'disconnect_before_write'),
                               ('cancelled', 'missing_transport_result')):
            with self.subTest(result=result, reason=reason):
                rows = [row for row in self.v2_enabled_rows()
                        if row['type'] != 'control_sent']
                for row in rows:
                    if row['type'] == 'control_write':
                        row.update(result=result, reason=reason, bytes_accepted=0,
                                   post_write=None, msgid=None, frame_bytes=None)
                    if row['type'] == 'control_stop':
                        row.update(serial_total=0, sent_total=0, control_tx_frames=0)
                report = self.v2_report(rows)
                self.assertIn('本报告结论：证据不足', report)
                self.assertNotIn('最终写出载荷不一致', report)

    def test_v2_only_counts_consecutive_cycles_with_known_outcomes(self):
        self.set_v2()
        for ids, save_terminal, blocked, verdict in (
                ((2, 3, 4), False, None, '证据不足'),
                ((3, 5, 7), True, None, '证据不足'),
                ((2, 3, 4), True, 3, '启用发送本地证据检查通过'),
                ((2, 3, 4), True, None, '未通过')):
            with self.subTest(ids=ids, save_terminal=save_terminal, blocked=blocked):
                rows = self.v2_enabled_rows()
                cycle = next(row for row in rows if row['type'] == 'control_cycle')
                for cid in ids:
                    rows.append(dict(cycle, cycle_id=cid, tx_id=cid,
                                     tx_block_reason='no_output' if cid == blocked else None))
                    if save_terminal:
                        rows.append(dict(type='control_candidate', tx_id=cid,
                                         cycle_id=cid, disposition='overwritten'))
                text = self.v2_report(rows)
                self.assertIn(f'本报告结论：{verdict}', text)
                if verdict != '未通过':
                    self.assertNotIn('发送模块连续', text)


if __name__ == '__main__':
    unittest.main()
