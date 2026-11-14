#!/usr/bin/env python3
"""Generate an immutable source and build artifact inventory for this build."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


EXCLUDED = {'.git', '.venv', 'build', 'install', 'log', '__pycache__'}


def included(path):
    return not any(part in EXCLUDED for part in path.parts) and path.suffix != '.pyc'


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(chunk)
    return value.hexdigest()


def git(root, *args):
    try:
        result = subprocess.run(['git', '-C', str(root), *args], check=True,
                                capture_output=True, text=True, timeout=20)
        return result.stdout.strip(), None
    except (OSError, subprocess.SubprocessError) as exc:
        return None, str(exc)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--package-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plugin', type=Path, required=True)
    parser.add_argument('--drag-plugin', type=Path)
    parser.add_argument('--core-node', type=Path)
    args = parser.parse_args()
    root = args.source_root.resolve()
    tracked, tracked_error = git(root, 'ls-files', '--cached', '--others', '--exclude-standard', '-z')
    files = {}
    if tracked is not None:
        for name in tracked.split('\0'):
            path = root / name
            if name and path.is_file() and included(Path(name)):
                files[name] = digest(path)
    head, head_error = git(root, 'rev-parse', 'HEAD')
    status, status_error = git(root, 'status', '--porcelain', '--untracked-files=all')

    package = args.package_root.resolve()
    artifact_paths = []
    for folder in ('scripts', 'launch', 'config', 'models'):
        artifact_paths.extend(p for p in (package / folder).rglob('*')
                              if p.is_file() and included(p.relative_to(root)))
    artifact_paths.extend((root / 'bearing_only_guidance_msgs').glob('msg/*.msg'))
    test_reference_nodes = {'scripts/guidance_node.py', 'scripts/los_estimator.py'}
    artifacts = {str(path.relative_to(root)): digest(path) for path in sorted(artifact_paths)
                 if not path.is_relative_to(package) or str(path.relative_to(package)) not in test_reference_nodes}
    artifacts['lib/libguidance_truth_system.so'] = digest(args.plugin.resolve())
    if args.drag_plugin:
        artifacts['lib/libguidance_quadratic_drag.so'] = digest(args.drag_plugin.resolve())
    if args.core_node:
        artifacts['lib/bearing_only_guidance_sim/core_nodes'] = digest(args.core_node.resolve())
    px4_msgs_inventory = json.dumps(
        {name: value for name, value in sorted(files.items()) if name.startswith('px4_msgs/')},
        sort_keys=True, separators=(',', ':')).encode()
    output = {
        'schema_version': 1,
        'source': {
            'root_at_build': str(root),
            'head': head,
            'head_error': head_error,
            'dirty': bool(status) if status is not None else None,
            'status': status.splitlines() if status is not None else None,
            'status_error': status_error,
            'files_sha256': files,
            'px4_msgs_tree_sha256': hashlib.sha256(px4_msgs_inventory).hexdigest(),
            'inventory_error': tracked_error,
        },
        'build_artifacts': {'sha256': artifacts},
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, sort_keys=True) + '\n')


if __name__ == '__main__':
    main()
