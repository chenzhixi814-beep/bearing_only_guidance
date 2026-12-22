"""One validated Python object supplies both compatibility YAML and native JSON."""
import json
from pathlib import Path
import sys
import pytest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from algorithm_inputs import fixed_limits, fixed_camera
from resolved_core_config import export_resolved_core
from guidance_core import load_limits


def test_json_and_yaml_share_calibrated_values(tmp_path):
    limits=fixed_limits();camera=fixed_camera()
    path=tmp_path/'core.resolved.json'
    export_resolved_core(path,limits,camera.config,dict(alpha=.85,beta=.182144335206))
    document=json.loads(path.read_text())
    legacy=tmp_path/'guidance.resolved.yaml';legacy.write_text(yaml.safe_dump(limits))
    assert document['schema_version']==1
    assert document['guidance']==load_limits(legacy)==limits
    assert document['guidance']['target_loss_hold_timeout_s']==3
    assert document['camera_tilt_deg']==camera.config['tilt_deg']


@pytest.mark.parametrize('timeout',[None,True,0,-1,float('inf'),float('nan')])
def test_normal_configuration_rejects_invalid_loss_timeout(tmp_path,timeout):
    limits=fixed_limits();limits['target_loss_hold_timeout_s']=timeout
    path=tmp_path/'guidance.yaml';path.write_text(yaml.safe_dump(limits))
    with pytest.raises(ValueError,match='target_loss_hold_timeout_s'):
        load_limits(path)


@pytest.mark.parametrize('truth', [True, False])
def test_guidance_without_estimator(tmp_path, truth):
    import os
    import signal
    import subprocess
    import time
    from ament_index_python.packages import get_package_prefix
    limits = fixed_limits()
    limits['methods']['pn']['truth'] = truth
    path = tmp_path/'core.resolved.json'
    export_resolved_core(path, limits, fixed_camera().config, None)
    assert 'los_estimator' not in json.loads(path.read_text())
    executable = Path(get_package_prefix('bearing_only_guidance_sim'))/'lib/bearing_only_guidance_sim/core_nodes'
    with (tmp_path/'node.log').open('w+') as log:
        process = subprocess.Popen([str(executable), 'guidance', str(path)],
            stdout=log, stderr=log, env=dict(os.environ, ROS_DOMAIN_ID='197', ROS_LOCALHOST_ONLY='1'))
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                log.seek(0)
                text = log.read()
                assert process.poll() is None, text
                if 'C++ core config:' in text:
                    break
                time.sleep(.05)
            else:
                pytest.fail('guidance initialization timed out: '+text)
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=5) == 0
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


@pytest.mark.parametrize('version', [None, 2, True, 1.0])
def test_estimator_rejects_invalid_schema(tmp_path, version):
    import subprocess
    from ament_index_python.packages import get_package_prefix
    path = tmp_path/'config.json'
    document = export_resolved_core(path, fixed_limits(), fixed_camera().config, dict(alpha=.85,beta=.18))
    if version is None:
        document.pop('schema_version')
    else:
        document['schema_version'] = version
    path.write_text(json.dumps(document))
    executable = Path(get_package_prefix('bearing_only_guidance_sim'))/'lib/bearing_only_guidance_sim/core_nodes'
    run = subprocess.run([str(executable), 'estimator', str(path)], text=True, capture_output=True, timeout=5)
    assert run.returncode != 0
    assert 'schema' in run.stderr or 'unsupported resolved config version' in run.stderr


def test_cli_without_estimator_uses_explicit_vehicle(tmp_path):
    import subprocess
    scripts = Path(__file__).resolve().parents[1]/'scripts'
    config = scripts.parent/'config'
    output = tmp_path/'cli.json'
    subprocess.run([sys.executable, str(scripts/'resolved_core_config.py'),
                    '--guidance-config', str(config/'guidance.yaml'),
                    '--camera-config', str(config/'camera_up.yaml'),
                    '--vehicle-config', str(config/'custom_drone.yaml'),
                    '--output', str(output)], check=True)
    document = json.loads(output.read_text())
    assert 'los_estimator' not in document
    from vehicle_performance import load_performance
    vehicle = load_performance(config/'custom_drone.yaml')
    assert document['guidance']['hover_thrust'] == 1/vehicle['thrust_to_weight']
