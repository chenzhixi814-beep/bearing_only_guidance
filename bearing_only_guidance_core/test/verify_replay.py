"""Pure stdlib validation of frozen Python oracle; no ROS, NumPy or SciPy required."""
import json
import math
from pathlib import Path
import subprocess
import sys
FIXTURES=Path(__file__).parent/'fixtures'

def compare(actual, expected, path='result'):
    if isinstance(expected,dict):
        assert isinstance(actual,dict),path
        for key,value in expected.items():compare(actual[key],value,path+'.'+key)
    elif isinstance(expected,list):
        assert isinstance(actual,list) and len(actual)==len(expected),path
        # Quaternions are rotations; a sign change is equivalent.
        sign=-1 if path.endswith('quaternion') and sum(a*b for a,b in zip(actual,expected))<0 else 1
        for i,(a,b) in enumerate(zip(actual,expected)):compare(a*sign if a is not None else a,b,f'{path}[{i}]')
    elif isinstance(expected,float):
        # ROS attitude setpoints use float32. Other math comparisons remain tighter.
        tol=2e-7 if '.attitude.' in path else 2e-9
        if path.endswith(('optical_error_rad', 'tilt')):tol=5e-8  # acos is ill-conditioned at cos(angle)=+/-1
        assert actual is not None and math.isclose(actual,expected,rel_tol=tol,abs_tol=tol),(path,actual,expected)
    else:assert actual==expected,(path,actual,expected)

def run(exe,name):
    events=(FIXTURES/f'{name}.events.jsonl').read_text()
    result=subprocess.run([exe,str(FIXTURES/('truth_reference.json' if name=='truth_guidance' else 'reference.json')),'--test-reference'],input=events,text=True,capture_output=True,check=True)
    rows=[json.loads(s) for s in result.stdout.splitlines()]
    expected=[json.loads(s) for s in (FIXTURES/f'{name}.expected.jsonl').read_text().splitlines()]
    assert len(rows)==len(expected)
    for i,(row,value) in enumerate(zip(rows,expected)):
        try:compare(row['result'],value)
        except AssertionError as error:raise AssertionError(f'{name} event {i+1} {row["type"]}: {error}') from error
    print(f'{name}: {len(rows)} events match Python oracle')

if __name__=='__main__':
    run(sys.argv[1],'math_estimator')
    run(sys.argv[1],'guidance')
    run(sys.argv[1],'truth_guidance')
