"""Content manifest, independent of generated header repository HEAD."""
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

headers, out = map(Path, sys.argv[1:])
manifest = {str(p.relative_to(headers)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(headers.rglob('*.h'))}
crc_line = next(line for line in (headers/'common/common.h').read_text().splitlines() if line.startswith('#define MAVLINK_MESSAGE_CRCS '))
extras = {int(a): int(b) for a,b in re.findall(r'\{(\d+),\s*(\d+),', crc_line)}
(out/'crc-extra.json').write_text(json.dumps(extras, sort_keys=True)+'\n')
canonical = json.dumps(manifest, sort_keys=True, separators=(',', ':')).encode()
(out/'mavlink-headers.sha256.json').write_text(json.dumps(manifest, indent=2)+'\n')
data = {'header_root': str(headers.resolve()), 'header_manifest_sha256': hashlib.sha256(canonical).hexdigest(),
        'compilers': {name: subprocess.check_output(args, text=True).splitlines()[0] for name, args in [('host', ['cc','--version']),('arm64', ['python-zig','version'])]},
        'artifacts': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.glob('onboard_runtime_aarch64') if p.is_file()},
        'sources': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.iterdir() if p.suffix in ('.c','.h','.sh','.py')}}
data['shared_headers']={str(p.relative_to(Path(__file__).resolve().parents[1])):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((Path(__file__).resolve().parents[1]/'include').rglob('*')) if p.is_file()}
(out/'provenance.json').write_text(json.dumps(data, indent=2)+'\n')
