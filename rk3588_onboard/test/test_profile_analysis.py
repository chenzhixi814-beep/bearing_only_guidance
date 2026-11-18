"""Acceptance rejects duplicates and gaps despite a high packet rate."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from analyze_mavlink import profile_analysis

def rows(step31=10,step32=20,duplicate=False,gap=False):
    result=[]
    for mid,step in ((31,step31),(32,step32)):
        for t in range(1000,301000,step):
            if gap and 150000<=t<150150:continue
            result.append(dict(px4='1',msgid=str(mid),rx_monotonic_ms=str(t),
                               producer_time_ms=str(1000 if duplicate else t)))
    return sorted(result,key=lambda r:int(r['rx_monotonic_ms']))
events='PROFILE_READY monotonic_ms=1000 managed=2\nCLEANUP at=301000\n'
r=profile_analysis(rows(),events)
assert r['cadence_pass'] and all(v['age_with_valid_sync_count']==0 for v in r['observations'].values())
assert not profile_analysis(rows(duplicate=True),events)['cadence_pass']
assert not profile_analysis(rows(gap=True),events)['cadence_pass']
assert not profile_analysis(rows(20,40),events)['cadence_pass']
assert not profile_analysis(rows(),events.replace('301000','300999'))['cadence_pass']
print('PASS complete window, independent new samples, gap, rate, unknown sync')

# Current runtime retains 31/32 metadata but intentionally omits field decoding.
metadata = rows()
for row in metadata:
    row['producer_time_ms'] = ''
r = profile_analysis(metadata, events)
assert r['applicable'] is False and r['cadence_pass'] is None
assert r['observations']['31']['count'] > 0
print('PASS metadata-only messages are not reported as sampled-data failures')
