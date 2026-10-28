"""Three isolated unarmed launch branches; run in the sourced ROS workspace."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parent
SHARE = Path(subprocess.check_output(['ros2', 'pkg', 'prefix', '--share', 'bearing_only_guidance_sim'], text=True).strip())
results = []
for name, extra in [('default', []), ('explicit', [f'vehicle_performance_config:={SHARE}/config/performance_6to1_200kph.yaml']), ('x500', ["vehicle_performance_config:=''"])]:
    folder = ROOT/name
    folder.mkdir(exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID='185', GZ_PARTITION='default_review_'+uuid.uuid4().hex, ROS_LOG_DIR=str(folder/'ros'))
    command = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', 'world:=default', 'enable_gui:=false', 'enable_qgc:=false', 'enable_bridge:=false', *extra]
    (folder/'command.json').write_text(json.dumps(command, indent=2))
    with (folder/'launch.log').open('w') as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic()+150
            while '[READY] Complete session' not in (folder/'launch.log').read_text():
                if process.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError(f'{name}: startup failed; inspect {folder}/launch.log')
                time.sleep(.5)
            # Read actual PX4 arming state from DDS; no command publisher exists here.
            topics = subprocess.check_output(['ros2', 'topic', 'list'], env=env, text=True)
            (folder/'topics.txt').write_text(topics)
            status_topic = next(t for t in topics.splitlines() if t=='/fmu/out/vehicle_status' or t.startswith('/fmu/out/vehicle_status_v'))
            probe = subprocess.run(['ros2', 'topic', 'echo', status_topic, '--once', '--field', 'arming_state'], env=env, text=True, capture_output=True, timeout=20)
            (folder/'arming_state.txt').write_text(probe.stdout+probe.stderr)
            if probe.returncode or probe.stdout.splitlines()[0].strip() != '1':
                raise RuntimeError('PX4 must remain disarmed: '+probe.stdout+probe.stderr)
            resolved = next((folder/'ros').rglob('launch.resolved.json'))
            run = resolved.parent
            launch = json.loads(resolved.read_text())
            assert launch['enable_guidance']=='false'
            assert Path(launch['guidance_config']).name=='guidance.yaml'
            assert not list(run.glob('**/guidance_6to1_truth.yaml'))
            if name!='x500':
                requested = json.loads((run/'px4_parameters.requested.json').read_text())
                actual = dict(line.split() for line in (run/'px4_parameters.actual.tsv').read_text().splitlines())
                assert actual.keys()==requested.keys()
                assert all(math.isclose(float(actual[k]),float(v),abs_tol=1e-4) for k,v in requested.items())
                if name=='default':
                    expected = {'MC_ROLLRATE_K':.28,'MC_PITCHRATE_K':.28,'MC_YAWRATE_K':.28,'MPC_XY_VEL_MAX':60,'MPC_Z_VEL_MAX_UP':40,'MPC_Z_VEL_MAX_DN':40,'MPC_THR_HOVER':1/6,'MPC_THR_MIN':.03,'MPC_THR_MAX':1,'MPC_TILTMAX_AIR':82,'FD_FAIL_R':85,'FD_FAIL_P':85}
                    expected.update({f'CA_ROTOR{i}_CT':6.5 for i in range(4)})
                    expected.update({f'CA_ROTOR{i}_KM':(.016 if i<2 else -.016) for i in range(4)})
                    assert all(math.isclose(float(actual[k]),float(v),abs_tol=1e-4) for k,v in expected.items())
                perf = json.loads((run/'vehicle_performance.resolved.json').read_text())
                assert ('airframe' in perf['calibration']) == (name=='default')
            else:
                assert launch['vehicle_performance_config']==''
                assert not (run/'vehicle_performance.resolved.json').exists()
            results.append(dict(branch=name, ready=True, disarmed=True, run=str(run)))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=40)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait()
            results.append(dict(branch=name, launch_returncode=process.returncode))
            (ROOT/'startup-results.json').write_text(json.dumps(results,indent=2))
