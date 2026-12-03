"""Missing/damaged evidence must never produce an acceptance pass."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[1] / 'tools'
sys.path.insert(0, str(TOOLS))
from report_stability import build_report


class ReportTest(unittest.TestCase):
    def test_missing_evidence(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            status, text = build_report(root/'flight', root/'vision')
            self.assertEqual(status, '证据不足')
            self.assertIn('缺少或无法解析 flight.exit', text)

    def test_damaged_visual_and_failed_exit(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            (root/'vision').mkdir()
            (root/'vision/vision.jsonl').write_text('{bad}\nnull\n[]\n' + json.dumps({'type': 'vision_stop', 'result': 0, 'log_dropped': 0}) + '\n')
            (root/'vision.exit').write_text('1')
            status, text = build_report(root/'flight', root/'vision')
            self.assertEqual(status, '未通过')
            self.assertIn('格式错误的记录 3 行', text)
            self.assertIn('缺少vision_summary', text)

    def test_sync_coverage_check_pass_rate_and_sample_age_are_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            flight = root / 'flight'
            flight.mkdir()
            (flight / 'events.log').write_text(
                'START monotonic_ms=0\n'
                'INTERVAL_UNCHANGED id=331 interval_us=10000\n'
                'MANAGED id=331 target=10000 original=10000 known=1 dirty=0\n'
                'STOP monotonic_ms=900000\n')
            rows = []
            for seconds, sync_valid, reason, age in [
                    (21, True, 'ready', 5_000_000),
                    (22, True, 'future_sample', None),
                    (23, False, 'sync_invalid', None),
                    (28, True, 'ready', 7_000_000),
                    (889, False, 'sync_invalid', None)]:
                stamp = seconds * 10**9
                rows.append(dict(type='odometry', received_ns=stamp, sample_us_px4=stamp // 1000,
                                 sample_ns=None if age is None else stamp - age, sync_valid=sync_valid,
                                 reason=reason, reset_counter=0, epoch=0))
            (flight / 'timing.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
            status, report = build_report(flight, root / 'vision')
            self.assertEqual(status, '未通过')
            self.assertIn('同步有效率 60.00%', report)
            self.assertIn('里程计检查通过 2/5（40.00%）', report)
            self.assertIn('查回的原间隔已等于目标，测试期间沿用该设置', report)
            self.assertIn('同步失效共 2 段，最长 11.000 秒', report)
            self.assertIn('持续 5.000 秒', report)
            self.assertIn('样本在收到时的年龄中位数 6.00 毫秒，P95 7.00 毫秒', report)

    def test_cli_report_and_overwrite_protection(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            cmd = [sys.executable, str(TOOLS/'report_stability.py'), str(root/'flight'), str(root/'vision')]
            result = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0)
            report = root/'B02-report.md'
            original = report.read_bytes()
            self.assertIn('最终结论：证据不足', result.stdout)
            self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            self.assertEqual(report.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
