#!/usr/bin/env python3
"""Install the project's reserved PX4 airframe without overwriting unknown files."""
import argparse
from datetime import datetime, timezone
import hashlib
from pathlib import Path
import shutil
import json

NAME = '22000_gz_custom_drone'
RELATIVE = Path('ROMFS/px4fmu_common/init.d-posix/airframes')


def install(px4_dir, source, backup_dir, *, apply=False):
    directory = Path(px4_dir)/RELATIVE
    source = Path(source)
    target = directory/NAME
    cmake = directory/'CMakeLists.txt'
    text = cmake.read_text()
    conflicts = [p for p in directory.glob('22000*') if p != target]
    if conflicts or (target.exists() and target.read_bytes() != source.read_bytes()):
        raise ValueError(f'airframe ID 22000 conflict: {conflicts or [target]}')
    lines = text.splitlines()
    registrations = [line for line in lines if line.strip() == NAME]
    if len(registrations) > 1:
        raise ValueError('duplicate airframe registration')
    if not registrations:
        marker = '\t# [22000, 22999] Reserve for custom models'
        if text.count(marker) != 1:
            raise ValueError('cannot locate reserved custom-model CMake section')
        updated = text.replace(marker, marker+'\n\t'+NAME)
    else:
        updated = text
    matches = target.exists() and updated == text
    if apply and not matches:
        backup = Path(backup_dir)/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        backup.mkdir(parents=True)
        shutil.copy2(cmake, backup/'CMakeLists.txt')
        if target.exists():
            shutil.copy2(target, backup/NAME)
        (backup/'restore.json').write_text(json.dumps(dict(px4_dir=str(Path(px4_dir).resolve()),
            target_preexisted=target.exists(), airframe_sha256=hashlib.sha256(source.read_bytes()).hexdigest()), indent=2))
        shutil.copy2(source, target)
        cmake.write_text(updated)
        print(f'Backup: {backup}\nRestore CMakeLists.txt from backup; remove the installed airframe only if target_preexisted=false. Rebuild afterward.')
    return matches


def check_built(px4_dir, source):
    px4 = Path(px4_dir)
    built = px4/'build/px4_sitl_default/etc/init.d-posix/airframes'/NAME
    if not (px4/'build/px4_sitl_default/bin/px4').is_file():
        raise ValueError('PX4 SITL binary missing; run make px4_sitl_default')
    if not built.is_file() or built.read_bytes() != Path(source).read_bytes():
        raise ValueError('built custom airframe missing or stale; install airframe and run make px4_sitl_default')
    if not install(px4, source, Path('/unused'), apply=False):
        raise ValueError('custom airframe registration missing; run installer --apply and rebuild')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-dir', required=True, type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    source = root/'environment/px4/airframes'/NAME
    if not source.exists():
        source = Path(__file__).resolve().parents[1]/'environment/px4/airframes'/NAME
    # Installed entry points recover the existing checkout from build provenance.
    if not (root/'.git').exists():
        record = Path(__file__).resolve().parents[1]/'build_provenance.json'
        if record.is_file():
            root = Path(json.loads(record.read_text())['source']['root_at_build'])
        if not (root/'.git').exists():
            raise ValueError('run installer from the project checkout so backups remain in project data/')
    matched = install(args.px4_dir, source, root/'data/airframe-install-backups', apply=args.apply)
    print('Airframe already matches.' if matched else 'Rebuild: cd '+str(args.px4_dir)+' && make px4_sitl_default')
    return 0 if matched or args.apply else 1


if __name__ == '__main__':
    raise SystemExit(main())
