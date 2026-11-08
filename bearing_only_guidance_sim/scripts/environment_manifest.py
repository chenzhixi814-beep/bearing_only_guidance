#!/usr/bin/env python3
"""Read-only provenance capture and optional external patch applicability checks."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

# filename, directory relative to the PX4 root
PATCHES = (
    ('px4.patch', ''),
    ('gz-models.patch', 'Tools/simulation/gz'),
    ('px4-airborne-handover.patch', ''),
    ('px4-imu-sample-time.patch', ''),
    ('px4-rate-telemetry.patch', ''),
)


def command(args, cwd=None):
    try:
        result = subprocess.run(args, cwd=cwd, capture_output=True, text=True, timeout=30)
        return {'returncode': result.returncode, 'stdout': result.stdout.strip(),
                'stderr': result.stderr.strip()}
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {'returncode': -1, 'stderr': str(exc)}


def sha256(path):
    path = Path(path)
    if not path.is_file():
        return None
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _default_prefix(package_share):
    package_share = Path(package_share)
    if package_share.parent.name == 'share':
        return package_share.parents[1]
    try:
        from ament_index_python.packages import get_package_prefix
        return Path(get_package_prefix('bearing_only_guidance_sim'))
    except Exception:
        return None


def _installed_artifacts(prefix, package_share, build_record):
    expected = build_record.get('build_artifacts', {}).get('sha256', {})
    installed = {}
    for relative, expected_hash in expected.items():
        if relative.startswith('lib/'):
            candidates = [Path(prefix) / relative] if prefix else []
        elif relative.startswith('bearing_only_guidance_msgs/msg/'):
            try:
                from ament_index_python.packages import get_package_share_directory
                msg_share = Path(get_package_share_directory('bearing_only_guidance_msgs'))
                candidates = [msg_share / 'msg' / Path(relative).name]
            except Exception:
                candidates = []
        else:
            candidates = [Path(package_share) / Path(relative).relative_to('bearing_only_guidance_sim')]
        existing = next((path for path in candidates if path.is_file()), None)
        actual = sha256(existing) if existing else None
        installed[relative] = {
            'path': str(existing) if existing else None,
            'build_sha256': expected_hash,
            'installed_sha256': actual,
            'matches_build': actual == expected_hash if actual is not None else None,
            'unknown_reason': None if actual is not None else 'installed file not found',
        }
    return installed


def capture(px4, qgc=None, *, runtime=None, package_share=None, prefix=None):
    px4 = Path(px4)
    baseline_file = Path(__file__).resolve().parents[1] / 'environment/baseline.json'
    package_share = Path(package_share) if package_share else Path(__file__).resolve().parents[1]
    prefix = Path(prefix) if prefix else _default_prefix(package_share)
    build_record_path = package_share / 'build_provenance.json'
    try:
        build_record = json.loads(build_record_path.read_text())
        build_record_error = None
    except (OSError, json.JSONDecodeError) as exc:
        build_record = {}
        build_record_error = str(exc)
    result = {
        'runtime': runtime,
        'provenance': {
            'build_record_path': str(build_record_path),
            'build_record_error': build_record_error,
            'build': build_record,
            'installed_artifacts': _installed_artifacts(prefix, package_share, build_record),
            'source_checkout': 'not inspected at runtime',
        },
        'custom_airframe': {
            'source_sha256': sha256(package_share/'environment/px4/airframes/22000_gz_custom_drone'),
            'installed_sha256': sha256(px4/'ROMFS/px4fmu_common/init.d-posix/airframes/22000_gz_custom_drone'),
            'built_sha256': sha256(px4/'build/px4_sitl_default/etc/init.d-posix/airframes/22000_gz_custom_drone'),
            'registration_count': sum(line.strip() == '22000_gz_custom_drone' for line in
                (px4/'ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt').read_text().splitlines())
                if (px4/'ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt').is_file() else 0,
        },
        'model_source': {'path': str(package_share/'models/custom_drone/model.sdf'),
                         'sha256': sha256(package_share/'models/custom_drone/model.sdf')},
        'px4_path': str(px4),
        'px4_head': command(['git', 'rev-parse', 'HEAD'], px4),
        'px4_submodules': command(['git', 'submodule', 'status', '--recursive'], px4),
        'px4_diff': command(['git', 'diff', '--', 'src', 'ROMFS'], px4),
        'gz_models_diff': command(['git', 'diff'], px4 / 'Tools/simulation/gz'),
        'px4_status': command(['git', 'status', '--short'], px4),
        'baseline': json.loads(baseline_file.read_text()) if baseline_file.exists() else None,
        'installed_scripts': {p.name: sha256(p) for p in package_share.joinpath('scripts').glob('*.py')},
        'project_head': build_record.get('source', {}).get('head'),
        'px4_msgs_upstream_commit': '64775a2815731ce13e20c47eddbc5569f5df9d9b',
        'px4_msgs_tree': build_record.get('source', {}).get('px4_msgs_tree_sha256'),
        'packages': command(['dpkg-query', '-W', '-f=${Package}\t${Version}\n',
                            'ros-lyrical-*', '*gz*']),
        'agent': {'path': shutil.which('MicroXRCEAgent'),
                  'sha256': sha256(shutil.which('MicroXRCEAgent') or '')},
        'qgc': {'path': str(qgc), 'sha256': sha256(qgc) if qgc else None},
        'environment': {key: os.environ.get(key) for key in
                        ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION',
                         'GZ_SIM_RESOURCE_PATH', 'GZ_SIM_SYSTEM_PLUGIN_PATH',
                         'PX4_SYS_AUTOSTART', 'PX4_SIM_SPEED_FACTOR')},
        'parameter_files': {str(p.relative_to(px4)): sha256(p) for pattern in
                            ('build/px4_sitl_default/rootfs/parameters*',
                             'ROMFS/px4fmu_common/init.d-posix/airframes/22000*')
                            for p in px4.glob(pattern) if p.is_file()},
    }
    source = build_record.get('source', {})
    root = Path(source['root_at_build']) if source.get('root_at_build') else None
    if root and root.is_dir():
        current = {}
        inventory = command(['git', 'ls-files', '--cached', '--others', '--exclude-standard', '-z'], root)
        if inventory['returncode'] == 0:
            for relative in inventory['stdout'].split('\0'):
                path = root / relative
                if relative and path.is_file() and '__pycache__' not in Path(relative).parts and path.suffix != '.pyc':
                    current[relative] = sha256(path)
        built = source.get('files_sha256', {})
        changed = sorted(name for name in built.keys() | current.keys()
                         if built.get(name) != current.get(name))
        result['provenance']['source_checkout'] = {
            'available': inventory['returncode'] == 0,
            'matches_build': not changed if inventory['returncode'] == 0 else None,
            'changed_since_build': changed if inventory['returncode'] == 0 else None,
            'unknown_reason': inventory['stderr'] or None if inventory['returncode'] != 0 else None,
        }
    elif root:
        result['provenance']['source_checkout'] = {
            'available': False, 'matches_build': None,
            'unknown_reason': f'build source path unavailable: {root}',
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('px4', type=Path)
    parser.add_argument('--qgc')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--check-patches', type=Path)
    parser.add_argument('--package-share', type=Path)
    parser.add_argument('--prefix', type=Path)
    args = parser.parse_args()
    package_share = args.package_share or Path(__file__).resolve().parents[1]
    prefix = args.prefix or _default_prefix(package_share)
    if prefix is None:
        parser.error('cannot determine install prefix; pass --prefix or --package-share')
    data = capture(args.px4, args.qgc, package_share=package_share, prefix=prefix)
    failed = False
    if args.check_patches:
        checks = {}
        for filename, relative in PATCHES:
            directory = args.px4 / relative if relative else args.px4
            patch = str((args.check_patches / filename).resolve())
            forward = command(['git', 'apply', '--check', patch], directory)
            reverse = command(['git', 'apply', '--reverse', '--check', patch], directory)
            status = ('applicable' if forward['returncode'] == 0 else
                      'already_applied' if reverse['returncode'] == 0 else 'conflict')
            failed |= status == 'conflict'
            checks[filename] = {'status': status, 'forward': forward, 'reverse': reverse}
        data['patch_checks'] = checks
    output = json.dumps(data, indent=2) + '\n'
    if args.output:
        args.output.write_text(output)
    else:
        print(output)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
