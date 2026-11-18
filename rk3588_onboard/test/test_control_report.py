"""Report must detect wrong interpolation and missing exit evidence."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('control_report', Path(__file__).parents[1] / 'tools/report_control.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class ReportTests(unittest.TestCase):
    def test_recalculation_and_exit(self):
        with tempfile.TemporaryDirectory() as directory:
            p = Path(directory) / 'session'
            p.mkdir()
            (p/'control.resolved.json').write_text(json.dumps({'board_runtime':{'enable_control_tx':False}}))
            rows = [dict(type='odometry',epoch=0,sample_ns=t,q=[1,0,0,0],position=[v,0,0],velocity=[v,0,0]) for t,v in [(100,0),(200,8)]]
            rows += [dict(type='observation_match',matched=True,epoch=0,left_ns=100,right_ns=200,observation_ns=125,fraction=.25,q=[1,0,0,0],position=[2,0,0],velocity=[2,0,0]),dict(type='control_stop',result=0,log_dropped=0)]
            def save():
                (p/'control.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            save()
            self.assertIn('证据不足',module.report(p))
            p.with_suffix('.exit').write_text('0\n')
            self.assertIn('插值重算不一致数：0',module.report(p))
            rows[-2]['velocity']=[3,0,0]
            save()
            self.assertIn('未通过',module.report(p))

if __name__=='__main__':
    unittest.main()
