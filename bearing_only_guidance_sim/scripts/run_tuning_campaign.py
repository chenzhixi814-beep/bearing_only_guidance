#!/usr/bin/env python3
"""Execute a frozen trial queue serially. Dry-run by default; never overwrite trials."""
import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys
from datetime import datetime, timezone

from analyze_tuning_campaign import load_manifest, verify_campaign, sha256


def verify_resumed_trial(output, row, attempt, campaign_sha):
    """Never accept an old directory on the strength of closed_loop alone."""
    metadata = json.loads((output/'trial.json').read_text())
    expected = dict(comparison_id=row['comparison_id'], scenario_id=row['scenario'],
                    repeat=row['repeat'], side=row['side'], attempt=attempt,
                    config_tag=row['config_tag'], campaign_sha=campaign_sha)
    if any(metadata.get(k) != v for k, v in expected.items()):
        raise ValueError('resumed trial identity mismatch')
    snapshots = metadata.get('snapshot_hashes', {})
    for name in ('guidance.yaml', 'targets.yaml', 'camera.yaml', 'vehicle.yaml'):
        if sha256(output/name) != snapshots.get(name):
            raise ValueError('resumed snapshot mismatch: '+name)
    if sha256(output/'guidance.yaml') != row['config_sha256']:
        raise ValueError('resumed candidate configuration mismatch')


def verify_health_evidence(evidence, base):
    """Require release and pitch measurements, not four arbitrary passing files."""
    paths = [row['path'] for row in evidence]
    kinds = [row.get('kind') for row in evidence]
    if len(paths) != 4 or len(set(paths)) != 4 or kinds.count('release') != 1 or kinds.count('pitch') != 3:
        raise ValueError('requires one release and three independent pitch health results')
    for row in evidence:
        path = Path(base)/row['path']
        if sha256(path) != row['sha256']:
            raise ValueError('health evidence hash mismatch')
        result = json.loads(path.read_text())
        if not result.get('acceptance_passed'):
            raise ValueError('health check failed')
        if row['kind'] == 'pitch' and (not result.get('response', {}).get('acceptance_passed')
                                      or result.get('landing_error')):
            raise ValueError('pitch response or landing evidence missing')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', required=True, type=Path)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--vehicle-config', type=Path, default=Path(__file__).resolve().parents[1]/'config/custom_drone.yaml')
    parser.add_argument('--camera-config', type=Path, default=Path(__file__).resolve().parents[1]/'config/camera_up.yaml')
    args = parser.parse_args()
    manifest = load_manifest(args.campaign)
    errors = verify_campaign(manifest, args.campaign.parent)
    if errors:
        raise SystemExit('; '.join(errors))
    try:
        verify_health_evidence(manifest.get('health_checks', []), args.campaign.parent)
    except (OSError, ValueError, KeyError) as exc:
        raise SystemExit(str(exc))
    if not manifest.get('formal'):
        raise SystemExit('only frozen formal manifests can execute')
    queue = manifest.get('trials', [])
    if not queue:
        raise SystemExit('manifest has no frozen trial queue')
    for row in queue:
        config = args.campaign.parent/row['config']
        from analyze_tuning_campaign import sha256
        if not config.is_file() or sha256(config) != row.get('config_sha256'):
            raise SystemExit('missing or changed trial config: '+row['id'])
    identities = [(r['comparison_id'], r['scenario'], r['repeat'], r['side']) for r in queue]
    if len(identities) != len(set(identities)):
        raise SystemExit('duplicate trial-side identity in queue')
    ids = [row['id'] for row in queue]
    if len(ids) != len(set(ids)) or any(Path(i).name != i or i in ('.', '..') for i in ids):
        raise SystemExit('trial ids must be unique directory names')
    runner = Path(__file__).resolve().parents[1]/'test/manual_los_flight.py'
    if not runner.exists():
        raise SystemExit('run from source checkout: test/manual_los_flight.py is required')
    root = args.root.resolve()
    if args.execute:
        root.mkdir(parents=True, exist_ok=True)
    def command(row, attempt):
        scenario = manifest['scenarios'][row['scenario']]
        output = root/(row['id']+'-a'+str(attempt))
        cmd = [sys.executable, str(runner), manifest['method'], str(output),
               '--vehicle-config', str(args.vehicle_config.resolve()),
               '--camera-config', str(args.camera_config.resolve()),
               '--target', scenario['target'], '--flight-seconds', str(scenario['seconds']),
               '--guidance-config', str((args.campaign.parent/row['config']).resolve()),
               '--scenario-id', row['scenario'], '--trial-id', row['id'],
               '--config-tag', row['config_tag'], '--campaign-manifest', str(args.campaign.resolve()),
               '--comparison-id', row['comparison_id'], '--repeat', str(row['repeat']),
               '--side', row['side'], '--attempt', str(attempt)]
        if scenario['target'] == 'target_drone':
            cmd += ['--release-gate', '--target-path', scenario['motion'], '--target-speed', str(scenario['speed'])]
            for key, value in scenario['geometry'].items():
                cmd += ['--target-'+key.replace('_', '-'), str(value)]
        else:
            cmd += ['--target-point', *map(str, scenario['position_enu'])]
        return cmd, output
    if not args.execute:
        for row in queue:
            print(json.dumps(command(row, 1)[0]))
        return 0
    with (root/'campaign.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        ledger_path = root/'launches.jsonl'
        launches = [json.loads(line) for line in ledger_path.read_text().splitlines()] if ledger_path.exists() else []
        budget = min(300, int(manifest.get('launch_budget', 300)))
        for row in queue:
            for attempt in (1, 2):
                cmd, output = command(row, attempt)
                result_path = output/'result.json'
                if output.exists():
                    if not result_path.exists():
                        raise SystemExit('incomplete attempt requires inspection: '+str(output))
                    try:
                        verify_resumed_trial(output, row, attempt, sha256(args.campaign))
                    except (OSError, ValueError, KeyError) as exc:
                        raise SystemExit(str(output)+': '+str(exc))
                    result = json.loads(result_path.read_text())
                else:
                    if len(launches) >= budget:
                        raise SystemExit('launch budget exhausted')
                    busy = subprocess.run(['pgrep', '-x', 'px4|gz sim server|gz-sim-server'], capture_output=True)
                    if busy.returncode == 0:
                        raise SystemExit('existing simulator session: do not stop or compete with it')
                    # Count before launch; a failed process creation still consumes an attempt.
                    record = dict(id=row['id'], attempt=attempt, command=cmd,
                                  utc=datetime.now(timezone.utc).isoformat())
                    with ledger_path.open('a') as stream:
                        stream.write(json.dumps(record)+'\n'); stream.flush()
                    launches.append(record)
                    completed = subprocess.run(cmd)
                    if not result_path.exists():
                        raise SystemExit('trial produced no result; inspect before resuming')
                    result = json.loads(result_path.read_text())
                    if completed.returncode and not result.get('failure_kind'):
                        raise SystemExit('unclassified trial failure: '+str(output))
                if result.get('failure_kind') == 'infrastructure' and attempt == 1:
                    continue
                if result.get('failure_kind') or not result.get('closed_loop'):
                    raise SystemExit('trial failed; retained at '+str(output))
                break
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
