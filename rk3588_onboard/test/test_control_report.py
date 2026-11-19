"""Offline report regressions for incomplete and contradictory evidence."""
import importlib.util
import json
from pathlib import Path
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
             dict(type='vision_frame', target_valid=True)]

    def report(self, *extra, verdict, scope='inhibited'):
        rows = [json.dumps(row) for row in self.rows] + list(extra)
        (self.path / 'control.jsonl').write_text('\n'.join(rows) + '\n')
        result = module.report(self.path, scope=scope)
        self.assertIn(f'**本报告结论：{verdict}**', result)
        return result

    def set_enabled(self, enabled=True):
        (self.path / 'control.resolved.json').write_text(json.dumps(
            {'board_runtime': {'enable_control_tx': enabled}}))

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
            dict(type='vision_frame', target_valid=True),
            dict(type='control_stop', result=0, log_dropped=0,
                 encoded_total=2, sent_total=2, priming_total=0),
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

    def test_dropped_totals_are_review_and_mismatch_fails(self):
        self.stop.update(encoded_total=0, sent_total=0, priming_total=0, log_dropped=2)
        self.assertIn('逐条记录数为下界', self.report(verdict='需复核'))
        self.set_enabled()
        self.rows = self.enabled_rows()
        self.rows[-3]['encoded_total'] = 3
        self.report(verdict='未通过', scope='enabled')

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
        self.assertIn('启用发送本地证据检查通过',
                      self.report(verdict='启用发送本地证据检查通过', scope='enabled'))
        for row in self.rows:
            if row.get('type') == 'control_cycle':
                row['tx_enabled'] = False
        self.report(verdict='未通过', scope='enabled')

    def test_enabled_zero_send_and_priming_only(self):
        self.set_enabled()
        self.rows = [row for row in self.rows
                     if row.get('type') in ('odometry', 'observation_match')]
        self.rows += [
            dict(type='vision_frame', target_valid=True),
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


if __name__ == '__main__':
    unittest.main()
