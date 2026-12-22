"""Resolved JSON is strict; malformed production configuration cannot fall back."""
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
base=json.loads((Path(__file__).parent/'fixtures/resolved.json').read_text())
exe=sys.argv[1]
cases=[]
for path,value in [(('schema_version',),2),(('camera_tilt_deg',),True),
                   (('guidance','target_loss_hold_timeout_s'),None),
                   (('guidance','target_loss_hold_timeout_s'),0),
                   (('guidance','methods','pn','gain'),False),
                   (('guidance','thrust_min'),.9),
                   (('guidance','attitude_guidance','mode'),'invalid')]:
    j=copy.deepcopy(base);p=j
    for key in path[:-1]:p=p[key]
    p[path[-1]]=value;cases.append(j)
j=copy.deepcopy(base);j['camera_tilt_rad']=j.pop('camera_tilt_deg');cases.append(j)
j=copy.deepcopy(base);j['camera_tilt_rad']=0;cases.append(j)
j=copy.deepcopy(base);del j['guidance']['methods']['pn']['gain'];cases.append(j)
for field, other, invalid in [('speed_max', 'tilt_max_deg', (0, -1, None, '60', True)),
                              ('tilt_max_deg', 'speed_max', (0, 89, 90, None, '82', True))]:
    for value in invalid:
        document = copy.deepcopy(base)
        del document['guidance'][other]
        document['guidance'][field] = value
        cases.append(document)
with tempfile.TemporaryDirectory() as d:
    path=Path(d)/'config.json'
    for j in cases:
        path.write_text(json.dumps(j));p=subprocess.run([exe,str(path)],input='',text=True,capture_output=True)
        assert p.returncode!=0 and p.stderr and not p.stdout,(j,p)
    for tilt in (-10., 10.):
        path.write_text(json.dumps(dict(base, camera_tilt_deg=tilt)))
        los = dict(type='los', alpha=0, beta=0, q=[1, 0, 0, 0])
        p = subprocess.run([exe, str(path)], input=json.dumps(los)+'\n',
                           capture_output=True, text=True, check=True)
        angle = math.radians(tilt)
        expected = (math.sin(angle), 0, -math.cos(angle))
        actual = json.loads(p.stdout)['result']
        assert all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(actual, expected))
    path.write_text(json.dumps(base))
    for event in ('{"type":"unknown"}', '{"type":"published","stamp":1}', '{"type":"tick","now":1.5}'):
        p=subprocess.run([exe,str(path)],input=event+'\n',text=True,capture_output=True)
        assert p.returncode!=0 and 'event 1:' in p.stderr,p
print(f'{len(cases)} invalid configurations and 3 invalid event streams rejected')

# Validate the production serializer independently of the reference projection.
events = (Path(__file__).parent/'fixtures/math_estimator.events.jsonl').read_text()
result = subprocess.run([exe, str(Path(__file__).parent/'fixtures/resolved.json')],
                        input=events, text=True, capture_output=True, check=True)
with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / 'config.json'
    for omitted in [('speed_max',), ('tilt_max_deg',), ('speed_max', 'tilt_max_deg')]:
        document = copy.deepcopy(base)
        for field in omitted:
            del document['guidance'][field]
        path.write_text(json.dumps(document))
        run = subprocess.run([exe, str(path)], input=events, text=True, capture_output=True, check=True)
        assert run.stdout == result.stdout, omitted
keys = set('formula gain accel_max saturation_ratio closing_speed command unsaturated lateral_raw lateral_allocated rate_radial own_speed lateral_limit forward_available forward_allocated allocation_limited'.split())
allocations = [json.loads(line)['result'] for line in result.stdout.splitlines() if json.loads(line)['type'] == 'pn']
assert allocations
for allocation in allocations:
    assert set(allocation) == keys
    assert allocation['formula'] == 'priority_allocation'
    assert allocation['saturation_ratio'] is None
    assert allocation['gain'] == base['guidance']['methods']['pn']['gain']
    assert allocation['accel_max'] == base['guidance']['accel_max']
    lateral = math.hypot(*allocation['lateral_allocated'])
    forward = allocation['forward_allocated']
    assert forward == allocation['forward_available']
    assert math.isclose(math.hypot(lateral, forward), allocation['accel_max'], rel_tol=1e-12)

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory)/'no-estimator.json'
    for truth in (True, False):
        document = copy.deepcopy(base)
        document.pop('los_estimator')
        document['guidance']['methods']['pn']['truth'] = truth
        path.write_text(json.dumps(document))
        name = 'truth_guidance' if truth else 'guidance'
        events = (Path(__file__).parent/f'fixtures/{name}.events.jsonl').read_text()
        # These streams feed guidance directly, without running an estimator.
        rows = [json.loads(line) for line in events.splitlines()]
        rows = [row for row in rows if row['type'] not in ('velocity', 'observation', 'estimator_tick')]
        run = subprocess.run([exe, str(path)], input=''.join(json.dumps(row)+'\n' for row in rows),
                             text=True, capture_output=True)
        assert run.returncode == 0, run.stderr
        assert any(json.loads(line)['type'] == 'tick' for line in run.stdout.splitlines())
        for event in ('velocity', 'observation', 'estimator_tick'):
            run = subprocess.run([exe, str(path)], input=json.dumps(dict(type=event))+'\n',
                                 text=True, capture_output=True)
            assert run.returncode != 0 and 'event 1:' in run.stderr and 'requires los_estimator' in run.stderr
    document['los_estimator'] = dict(alpha=-1, beta=.1)
    path.write_text(json.dumps(document))
    run = subprocess.run([exe, str(path)], input='', text=True, capture_output=True)
    assert run.returncode != 0

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory)/'config.json'
    document = copy.deepcopy(base)
    document['guidance']['methods']['pn']['truth'] = True
    path.write_text(json.dumps(document))
    event = dict(type='truth', stamp=1000000000, relative_position=[0,0,0],
                 relative_velocity=[0,0,0], q=[1,0,0,0], own_velocity=[0,0,0], run_id='test', epoch=0)
    rows = []
    for distance in (10, 0, 1e-7, 10):
        event = dict(event, relative_position=[distance,0,0])
        rows.extend([event, dict(type='tick', now=1000000000)])
    run = subprocess.run([exe,str(path)], input=''.join(json.dumps(row)+'\n' for row in rows), text=True,capture_output=True)
    assert run.returncode == 0, run.stderr
    assert len(run.stdout.splitlines()) == len(rows)
    source = [json.loads(line) for line in (Path(__file__).parent/'fixtures/guidance.events.jsonl').read_text().splitlines()]
    estimate_event = next(row for row in source if row['type'] == 'estimate')
    for status in (-1, 7, 255, 6.9, True):
        run = subprocess.run([exe,str(path)], input=json.dumps(dict(estimate_event,status=status))+'\n', text=True,capture_output=True)
        assert run.returncode != 0 and 'invalid LOS status' in run.stderr
