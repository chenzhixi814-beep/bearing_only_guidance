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
                          left_ns=100, right_ns=200, observation_ns=125,
                          fraction=.25, q=[1, 0, 0, 0], position=[2, 0, 0],
                          velocity=[2, 0, 0])
        self.stop = dict(type='control_stop', result=0, log_dropped=0)
        self.rows = [
            dict(type='odometry', epoch=0, sample_ns=t, q=[1, 0, 0, 0],
                 position=[v, 0, 0], velocity=[v, 0, 0])
            for t, v in [(100, 0), (200, 8)]
        ] + [self.match, self.stop]

    def report(self, *extra, verdict):
        rows = [json.dumps(row) for row in self.rows] + list(extra)
        (self.path / 'control.jsonl').write_text('\n'.join(rows) + '\n')
        result = module.report(self.path)
        self.assertIn(f'**本报告结论：{verdict}**', result)
        return result

    def test_disabled_request_is_consistent_with_zero_transmissions(self):
        self.rows.append(dict(type='control_cycle', tx_enabled=False, send_requested=True))
        self.stop.update(encoded_total=0, sent_total=0)
        result = self.report(verdict='离线禁发证据检查通过')
        self.assertIn('发送禁用时记录到发送请求的周期数：1', result)
        self.assertIn('插值重算不一致数：0', result)

    def test_transmission_evidence_overrides_damaged_rows(self):
        for kind in ('control_sent', 'control_encoded'):
            with self.subTest(kind=kind):
                result = self.report(json.dumps({'type': kind}), 'null', verdict='未通过')
                self.assertIn('禁发会话出现编码或整帧写出证据', result)
                self.assertIn('第 6 行', result)

    def test_written_total_exceeds_encoded_total(self):
        self.stop.update(encoded_total=0, sent_total=1, log_dropped=2)
        result = self.report(verdict='未通过')
        self.assertIn('整帧写出数超过编码总数', result)

    def test_empty_vector_and_malformed_lines(self):
        self.match['velocity'] = []
        result = self.report('null', '{bad}', verdict='证据不足')
        self.assertIn('observation_match 第 3 行：velocity 应为 3 维有限数值向量', result)
        self.assertIn('control.jsonl 第 5 行', result)
        self.assertIn('control.jsonl 第 6 行', result)

    def test_exit_conflict_and_missing_exit(self):
        self.exit.write_text('1\n')
        result = self.report(verdict='未通过')
        self.assertIn('result 0 与外部退出码 1 不一致', result)
        self.exit.unlink()
        self.assertIn('缺少退出码', self.report(verdict='证据不足'))

    def test_nonzero_stop_is_seen_before_a_later_zero_stop(self):
        result = self.report(json.dumps({**self.stop, 'result': -1}), verdict='未通过')
        self.assertIn('control_stop 重复', result)
        self.assertIn('control_stop 第 5 行：result 为 -1', result)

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


if __name__ == '__main__':
    unittest.main()
