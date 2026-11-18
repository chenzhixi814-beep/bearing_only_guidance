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
            (root/'vision/vision.jsonl').write_text('{bad}\n' + json.dumps({'type': 'vision_stop', 'result': 0, 'log_dropped': 0}) + '\n')
            (root/'vision.exit').write_text('1')
            status, text = build_report(root/'flight', root/'vision')
            self.assertEqual(status, '未通过')
            self.assertIn('损坏JSON行 1', text)
            self.assertIn('缺少vision_summary', text)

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
