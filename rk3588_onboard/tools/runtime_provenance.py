"""Archive content hashes of runtime sources, generated headers and build inputs."""
from pathlib import Path
import hashlib,json,subprocess,os
base=Path(__file__).resolve().parents[1];repo=base.parent;out=base/'artifacts/build'
def hashes(paths):
    return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(set(paths)) if p.is_file()}
sources=[]
for folder in (base/'include',base/'src',base/'test',base/'tools',repo/'bearing_only_guidance_core/include',repo/'bearing_only_guidance_core/src'):
    sources.extend(p for p in folder.rglob('*') if p.suffix in ('.h','.hpp','.cpp','.c','.py','.sh'))
sources.extend([base/'CMakeLists.txt',repo/'bearing_only_guidance_core/CMakeLists.txt'])
headers=[]
for folder in (Path(os.environ.get('MAVLINK_HEADERS','/home/lazzzy/Projects/mavlink/out')),Path('/usr/include/eigen3'),Path('/usr/include/nlohmann')):
    headers.extend(p for p in folder.rglob('*') if p.is_file())
data={'sources':hashes(sources),'dependency_files':hashes(headers),'artifacts':hashes([out/'onboard_runtime_aarch64',out/'preview.simulation-resolved.json']),
      'host_compiler':subprocess.check_output(['c++','--version'],text=True).splitlines()[0], 'zig':subprocess.check_output(['python-zig','version'],text=True).strip()}
(out/'runtime-provenance.json').write_text(json.dumps(data,indent=2)+'\n')
