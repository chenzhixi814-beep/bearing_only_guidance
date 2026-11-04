import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from landing_acceptance import evaluate_landing


def test_contact_requires_land_command_and_stability(tmp_path):
    rows = []
    for i in range(251):
        ns = i*100_000_000
        rows.append(dict(kind='land', receipt_sim_ns=ns, message=dict(ground_contact=i < 10 or i >= 100)))
        rows.append(dict(kind='truth', receipt_sim_ns=ns, message=dict(custom_drone=dict(
            pose=dict(position=dict(x=0., y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.)),
            twist=dict(linear=dict(x=0., y=0., z=0.))))))
    path = tmp_path/'states.jsonl'
    path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    result = evaluate_landing(path, 12_000_000_000, 5_000_000_000)
    assert result['acceptance_passed']
    assert result['contact_sim_ns'] == 10_000_000_000
    rows[-1]['message']['custom_drone']['pose']['orientation'].update(x=1., w=0.)
    path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    assert not evaluate_landing(path, 12_000_000_000, 5_000_000_000)['acceptance_passed']
    assert not evaluate_landing(path, 24_000_000_000, 5_000_000_000)['acceptance_passed']


def test_guidance_mapping_remains_coupled():
    import yaml
    package = Path(__file__).resolve().parents[1]
    limits = yaml.safe_load((package/'config/guidance.yaml').read_text())
    assert limits['acceleration_decoupled'] is False
