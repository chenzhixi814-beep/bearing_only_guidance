"""Read-only paired-state comparison; no PX4 flight or historical state integration."""
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

repo = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(repo/'bearing_only_guidance_sim/scripts'))
from pn_math import acceleration, geometry

commit = '27c23a4ad5b8a10ed8636c454335cc36b5f7e73b'
path = 'bearing_only_guidance_sim/scripts/pn_math.py'
expected_blob = '26f6722cf0dfa28e4971053cd25f8c8ddeb79f44'
blob = subprocess.check_output(['git', 'rev-parse', f'{commit}:{path}'], cwd=repo, text=True).strip()
if blob != expected_blob:
    raise ValueError('old source does not match the GitHub-fetched blob')
source = subprocess.check_output(['git', 'show', f'{commit}:{path}'], cwd=repo, text=True)
old = {}
exec(compile(source, f'{commit}:{path}', 'exec'), old)
input_path = repo/'docs/verification/artifacts/2026-10-26-pn-flight/ulog-samples.json'
inputs = json.loads(input_path.read_text())
config = inputs['config']['methods']['pn_truth']
rows = []
for sample in inputs['samples']:
    position = sample['position_ned_m']
    own = sample['velocity_ned_m_s']
    relative = tuple(t-p for t, p in zip((0., 0., -50.), position))
    geo = geometry(relative, tuple(-v for v in own))
    previous = old['acceleration'](geo, 3., 2., 5.)
    previous_same_budget = old['acceleration'](geo, 3., 2., 20.)
    current, _, diagnostic = acceleration(geo, own, config, 20.)
    def tilt(a):
        return math.degrees(math.atan2(math.hypot(*a[:2]), 9.80665-a[2]))
    rows.append(dict(time_s=sample['time_s'], closing_speed=geo[2],
                     position_ned_m=position, own_velocity_ned_m_s=own,
                     old_defaults_accel=previous, old_same_budget_accel=previous_same_budget,
                     new_accel=current, new_diagnostic=diagnostic,
                     old_unsaturated_tilt_deg=tilt(previous),
                     new_unsaturated_tilt_deg=tilt(current)))
output = dict(commit=commit, github_blob_sha=blob,
              github_url=f'https://github.com/chenzhixi814-beep/bearing_only_guidance/blob/{commit}/{path}',
              input=str(input_path.relative_to(repo)), new_config=config,
              note='Paired ULog states, approximate geometry. Not a counterfactual flight replay; old defaults may differ from old successful flight overrides.',
              samples=rows)
Path(__file__).with_name('comparison.json').write_text(json.dumps(output, indent=2)+'\n')
for r in rows:
    print(f"{r['time_s']:.2f}s Vc={r['closing_speed']:.2f}: old={tuple(round(x,3) for x in r['old_defaults_accel'])}, new={tuple(round(x,3) for x in r['new_accel'])}")
