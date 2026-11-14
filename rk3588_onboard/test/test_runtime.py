"""Core reference equivalence plus independent MAVLink wire validation."""
import json
import subprocess
import sys
import struct
import math
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'rk3588_onboard/tools/mavlink_probe'))
from test_telemetry import packets,EXTRA
EXTRA.update({82:49,84:143})
exe=sys.argv[1];fixtures=root/'bearing_only_guidance_core/test/fixtures'
result=subprocess.run([exe,'replay',str(fixtures/'resolved.json')],input=(fixtures/'guidance.events.jsonl').read_text(),capture_output=True,text=True,check=True)
reference=subprocess.run([sys.argv[2],str(fixtures/'resolved.json')],input=(fixtures/'guidance.events.jsonl').read_text(),capture_output=True,text=True,check=True)
assert result.stdout==reference.stdout
records=[json.loads(l) for l in result.stderr.splitlines()]
assert records
expected={v['result']['stamp']:v['result'] for v in map(json.loads,result.stdout.splitlines()) if v['type']=='tick'}
for r in records:
    parsed,remain=packets(bytes.fromhex(r['test_packet_hex']))
    assert not remain and len(parsed)==1 and r['physical_control_tx']==0
    mid,p=parsed[0]
    target=expected[r["stamp"]]
    assert struct.unpack_from("<I",p)[0]==(r["stamp"]//1000000)%2**32
    assert mid in (82,84)
    if mid==82:
        p=p.ljust(51,b'\0');assert p[36:39]==bytes([1,1,7])
        assert all(math.isclose(a,b,abs_tol=1e-6) for a,b in zip(struct.unpack_from('<4f',p,4),target['attitude']['quaternion']))
        assert math.isclose(struct.unpack_from('<f',p,32)[0],target['attitude']['thrust'],abs_tol=1e-6)
    else:
        p=p.ljust(53,b'\0');assert p[48:53]==bytes([248,9,1,1,1])
        assert all(math.isclose(a,b,abs_tol=1e-6) for a,b in zip(struct.unpack_from('<3f',p,4),target['position']))
        assert math.isclose(struct.unpack_from('<f',p,40)[0],target['heading'],abs_tol=1e-6)
print('PASS core equivalence and',len(records),'CRC-valid control packets; no physical transport')
