"""Opt-in dedicated unarmed PX4 sessions: GUIDANCE_SITL_TEST=1 pytest -s <file>."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('GUIDANCE_SITL_TEST') != '1', reason='opt-in full PX4 SITL')


def motion_config(tmp_path, mode):
    from yaml import safe_dump, safe_load
    path = tmp_path / 'target-motion.yaml'
    config = safe_load((Path(__file__).resolve().parents[1] / 'config/targets.yaml').read_text())
    config['motion']['mode'] = mode
    if mode == 'hover':
        config['motion']['hover']['position'] = dict(x=9, y=0, z=50)
    path.write_text(safe_dump(config))
    return path


@pytest.mark.parametrize('mode', ['hover', 'straight'])
@pytest.mark.parametrize('vehicle', ['custom_drone'])
@pytest.mark.parametrize('finish', ['interrupt', 'delete'])
def test_single_target_session(tmp_path, monkeypatch, mode, finish, vehicle):
    target = "target_drone"
    import rclpy
    from rclpy.context import Context
    from bearing_only_guidance_msgs.msg import BearingObservation, TruthSnapshot
    from gz.transport import Node, NodeOptions
    from gz.msgs.empty_pb2 import Empty
    from gz.msgs.scene_pb2 import Scene
    from gz.msgs.world_control_pb2 import WorldControl
    from gz.msgs.entity_pb2 import Entity
    from gz.msgs.boolean_pb2 import Boolean
    partition = 'acceptance_' + uuid.uuid4().hex
    monkeypatch.setenv('GZ_PARTITION', partition)
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    context = Context(); rclpy.init(context=context)
    node = rclpy.create_node('acceptance_probe', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    transport_options = NodeOptions()
    transport_options.partition = partition
    transport = Node(transport_options)
    samples = []
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', samples.append, 10)
    observations = []
    node.create_subscription(BearingObservation, '/seeker/observation', observations.append, 10)
    from geometry_msgs.msg import PointStamped
    from simulation_interfaces.msg import EntityState
    from sensor_msgs.msg import Image, JointState
    from rclpy.qos import qos_profile_sensor_data
    observed = {key: [] for key in ('truth', 'estimate', 'camera', 'motors')}
    for kind, topic, key in [(EntityState, '/sim/truth/custom_drone_0/state', 'truth'),
                             (PointStamped, '/sim/estimate/custom_drone_0/position', 'estimate'),
                             (Image, '/sim/camera/up/image_fov', 'camera'),
                             (JointState, '/sim/motors/speed_command', 'motors')]:
        node.create_subscription(kind, topic, observed[key].append, qos_profile_sensor_data)
    log_path = tmp_path / 'launch.log'
    log = log_path.open('w')
    process = subprocess.Popen(['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', f'data_dir:={tmp_path / "ros"}',
        'world:=default', f'target_config:={motion_config(tmp_path, mode)}', 'enable_qgc:=false', 'enable_bridge:=false',
        'enable_gui:=false', 'enable_camera:=true', 'enable_seeker:=true'],
        stdout=log, stderr=log, start_new_session=True)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.05)

    def request(service, msg, response=Boolean):
        sent, reply = transport.request('/world/default/' + service, msg, type(msg), response, 5000)
        assert sent
        if response is Boolean: assert reply.data
        return reply

    try:
        deadline = time.monotonic() + 180
        while '[READY]' not in log_path.read_text() and time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()
            spin(.2)
        assert '[READY]' in log_path.read_text(), log_path.read_text()
        assert len(resolved := list((tmp_path / 'ros').rglob('targets.resolved.yaml'))) == 1
        from yaml import safe_load
        assert safe_load(resolved[0].read_text()) == safe_load(motion_config(tmp_path, mode).read_text())
        scene = request('scene/info', Empty(), Scene)
        names = {model.name for model in scene.model}
        assert target in names and vehicle + '_0' in names
        spin(2)
        assert all(observed.values()), {key: len(value) for key, value in observed.items()}
        if mode == "hover":
            assert any(item.valid for item in observations)
            velocity = samples[-1].target_drone.twist.linear
            assert (velocity.x, velocity.y, velocity.z) == (0, 0, 0)
        info = transport.topic_info('/' + vehicle + '_0/command/motor_speed')
        assert info[0], info  # PX4 advertises the selected entity motor command topic
        assert samples and samples[-1].custom_drone_valid and getattr(samples[-1], target + '_valid')
        for name, count in [('target', 1), (target, 0), ('custom_drone_0', 1)]:
            assert node.count_publishers(f'/sim/truth/{name}/state') == count
        assert node.count_publishers('/sim/truth/target/state') == 1
        assert node.count_publishers('/sim/evaluation/target/relative_position') == 1
        request('control', WorldControl(pause=True)); spin(1)
        count = len(samples); spin(3)
        assert len(samples) == count and process.poll() is None
        request('control', WorldControl(pause=False)); spin(1)
        assert len(samples) > count and process.poll() is None
        if finish == 'delete':
            request('remove', Entity(name=target, type=Entity.MODEL))
        else:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=35)
        statuses = list((tmp_path / 'ros').rglob('session-status.json'))
        assert len(statuses) == 1
        status = json.loads(statuses[0].read_text())
        assert status['status'] == ('failed' if finish == 'delete' else 'stopped')
        if finish == 'delete':
            assert status['component'] == 'session_monitor'
            assert f'valid vehicle + {target}' in log_path.read_text()
        assert status['component_exits']
        assert status['shutdown_complete'] is True, status
        # Crashes are retained as independent shutdown findings, not hidden by stopped.
        (tmp_path / 'acceptance.json').write_text(json.dumps(dict(target=target, finish=finish,
            models=sorted(names), session=status), indent=2))
        spin(.5)
        assert '/world/default/control' not in transport.service_list()
        remaining = []
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit() or int(entry.name) == os.getpid(): continue
            try:
                environment = (entry / 'environ').read_bytes().split(b'\0')
                if f'GZ_PARTITION={partition}'.encode() in environment:
                    remaining.append((entry.name, (entry / 'cmdline').read_bytes().decode(errors='replace')))
            except (OSError, PermissionError):
                continue
        assert not remaining, remaining
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=35)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=5)
        log.close(); executor.shutdown(); node.destroy_node(); rclpy.shutdown(context=context)


@pytest.mark.parametrize('path', ['hover', 'straight', 'sine'])
@pytest.mark.parametrize('truth', [True,False])
@pytest.mark.parametrize('attitude_mode', ['pn','center','blend'])
def test_guidance_session(tmp_path, monkeypatch, path, truth, attitude_mode):
    """Independent unarmed sessions; finite sensor may reject the initial target."""
    import math
    import rclpy
    from rclpy.context import Context
    from geometry_msgs.msg import Vector3Stamped
    from std_msgs.msg import String
    from bearing_only_guidance_msgs.msg import GuidanceStatus
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
    partition = 'guidance_' + uuid.uuid4().hex
    monkeypatch.setenv('GZ_PARTITION', partition)
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('guidance_acceptance', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    statuses, previews, heartbeats, trajectories, constraints = [], [], [], [], []
    for kind, topic, samples in (
        (GuidanceStatus, '/sim/guidance/status', statuses),
        (Vector3Stamped, '/sim/guidance/acceleration_setpoint', previews),
        (OffboardControlMode, '/fmu/in/offboard_control_mode', heartbeats),
        (TrajectorySetpoint, '/fmu/in/trajectory_setpoint', trajectories),
        (String, '/sim/guidance/constraints', constraints)):
        node.create_subscription(kind, topic, samples.append, 10)
    from geometry_msgs.msg import PointStamped
    from simulation_interfaces.msg import EntityState
    from sensor_msgs.msg import Image, JointState
    from rclpy.qos import qos_profile_sensor_data
    observed = {key: [] for key in ('truth', 'estimate', 'camera', 'motors')}
    for kind, topic, key in [(EntityState, '/sim/truth/custom_drone_0/state', 'truth'),
                             (PointStamped, '/sim/estimate/custom_drone_0/position', 'estimate'),
                             (Image, '/sim/camera/up/image_fov', 'camera'),
                             (JointState, '/sim/motors/speed_command', 'motors')]:
        node.create_subscription(kind, topic, observed[key].append, qos_profile_sensor_data)
    log_path = tmp_path / 'launch.log'
    with log_path.open('w') as log:
        import yaml
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/guidance.yaml').read_text())
        config['methods']['pn']['truth'] = truth
        config['attitude_guidance']['mode'] = attitude_mode
        (tmp_path / 'guidance.yaml').write_text(yaml.safe_dump(config))
        args = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', f'data_dir:={tmp_path / "ros"}',
                'world:=default', f'target_config:={motion_config(tmp_path, path)}', 'enable_guidance:=true',
                f'guidance_config:={tmp_path / "guidance.yaml"}', 'enable_qgc:=false', 'enable_bridge:=false',
                'enable_gui:=false', 'enable_camera:=true']
        process = subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic() + 180
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.1)
                assert process.poll() is None, log_path.read_text()
                if '[READY]' in log_path.read_text() and ((any(s.ready for s in statuses) and len(previews) >= 20) or (not truth and len(statuses) >= 100)):
                    break
            assert '[READY]' in log_path.read_text(), log_path.read_text()
            assert 'C++ core config:' in log_path.read_text()
            if truth:
                assert any(s.ready for s in statuses), log_path.read_text()
                assert heartbeats and previews
            assert all(math.isfinite(v) for p in previews for v in (p.vector.x, p.vector.y, p.vector.z))
            for heartbeat in heartbeats:
                assert not heartbeat.velocity
                assert heartbeat.attitude != heartbeat.position
                if truth:
                    assert heartbeat.attitude
                assert not any((heartbeat.acceleration, heartbeat.body_rate,
                                heartbeat.thrust_and_torque, heartbeat.direct_actuator))
            diagnostics=[json.loads(msg.data) for msg in constraints]
            resolved=next((tmp_path/'ros').rglob('guidance.resolved.yaml'))
            resolved_config=yaml.safe_load(resolved.read_text())
            assert resolved_config['attitude_guidance']['mode']==attitude_mode
            if truth:
                assert diagnostics
                assert all(d['source']=='synchronous_gazebo_truth' and d['method']=='pn' for d in diagnostics)
                assert all(d['attitude_mode']==attitude_mode and 'run_id' in d for d in diagnostics)
                # Truth computation can precede the first PX4 mode sample at startup.
                assert all(d['state'] in ('preview','fault') and d['executed'] is None for d in diagnostics)
                assert any(d['state']=='preview' for d in diagnostics)
                assert all(d['control_stamp_ns']>=d['source_stamp_ns'] for d in diagnostics)
                if truth:
                    for d in diagnostics:
                        pn=d['pn_allocation']
                        assert pn['formula'] == 'priority_allocation'
                        assert pn['accel_max']==config['accel_max']
                        assert d['allocation_limited']==pn['allocation_limited']
                        assert math.hypot(*d['nominal'])<=pn['accel_max']+1e-7
                        assert d['saturation_ratio'] is None
                assert 'attitude_guidance' in log_path.read_text()
                parameter_file=next((tmp_path/'ros').rglob('px4_parameters.requested.json'))
                requested=json.loads(parameter_file.read_text())
                actual=dict(line.split() for line in parameter_file.with_name('px4_parameters.actual.tsv').read_text().splitlines())
                assert 'MPC_TILTMAX_AIR' not in requested
                assert actual.keys()==requested.keys()
                assert all(float(actual[name])==pytest.approx(float(value),abs=1e-4) for name,value in requested.items())
                assert 'not running' in parameter_file.with_name('px4_hte.actual.txt').read_text()
            assert not trajectories and not any(s.setpoint_published or s.offboard_active for s in statuses)
            shutdown_start = time.monotonic()
            process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
            shutdown_seconds = time.monotonic() - shutdown_start
            files = list((tmp_path / 'ros').rglob('session-status.json'))
            assert len(files) == 1
            session = json.loads(files[0].read_text())
            assert session['status'] == 'stopped', session
            assert session['component_exits']
            assert session['shutdown_complete'] is True, session
            remaining = []
            for entry in Path('/proc').iterdir():
                if not entry.name.isdigit() or int(entry.name) == os.getpid():
                    continue
                try:
                    if f'GZ_PARTITION={partition}'.encode() in (entry / 'environ').read_bytes().split(b'\0'):
                        remaining.append(entry.name)
                except (OSError, PermissionError):
                    continue
            assert not remaining, remaining
            (tmp_path / 'guidance-acceptance.json').write_text(json.dumps(dict(
                target="target_drone", path=path, truth=truth, attitude_mode=attitude_mode, ready=any(s.ready for s in statuses),
                previews=len(previews), heartbeats=len(heartbeats), trajectories=len(trajectories),
                shutdown_seconds=shutdown_seconds, session=session,
                diagnostic_samples=len(diagnostics),
                last_diagnostic=diagnostics[-1] if diagnostics else None,
                last_ros_preview=[previews[-1].vector.x,previews[-1].vector.y,previews[-1].vector.z] if previews else None,
                max_compute_ms=max((d['cycle_compute_ms'] for d in diagnostics),default=None)), indent=2))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=35)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


@pytest.mark.parametrize('camera', [False, True])
@pytest.mark.parametrize('stage', ['startup', 'ready', 'paused'])
def test_terminal_shutdown(tmp_path, monkeypatch, camera, stage):
    """Real terminal-generated SIGINT in each launch phase; never arm."""
    import fcntl
    import select
    import socket
    import termios
    from gz.transport import Node, NodeOptions
    from gz.msgs.world_control_pb2 import WorldControl
    from gz.msgs.boolean_pb2 import Boolean
    partition = 'terminal_' + uuid.uuid4().hex
    monkeypatch.setenv('GZ_PARTITION', partition)
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    master, slave = os.openpty()
    original = termios.tcgetattr(slave)
    def control():
        os.setsid()
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    process = subprocess.Popen(['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', f'data_dir:={tmp_path / "ros"}',
        'world:=default', 'enable_qgc:=false', 'enable_bridge:=false', 'enable_gui:=false',
        f'enable_camera:={str(camera).lower()}'], stdin=slave, stdout=slave, stderr=slave,
        preexec_fn=control)
    output = bytearray()
    def drain():
        ready, _, _ = select.select([master], [], [], .05)
        if ready:
            output.extend(os.read(master, 65536))
    try:
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            drain()
            assert process.poll() is None, output.decode(errors='replace')
            if stage == 'startup':
                if not termios.tcgetattr(slave)[3] & termios.ECHO:
                    break
            elif b'[READY]' in output:
                break
        else:
            pytest.fail(output.decode(errors='replace'))
        if stage == 'paused':
            transport_options = NodeOptions()
            transport_options.partition = partition
            transport = Node(transport_options)
            deadline = time.monotonic() + 5
            while '/world/default/control' not in transport.service_list() and time.monotonic() < deadline:
                drain()
            sent, reply = transport.request('/world/default/control', WorldControl(pause=True),
                                             WorldControl, Boolean, 5000)
            assert sent and reply.data
            time.sleep(.3)
        start = time.monotonic()
        os.write(master, b'\x03')
        while process.poll() is None and time.monotonic() - start < 20:
            drain()
        elapsed = time.monotonic() - start
        assert process.poll() is not None, output.decode(errors='replace')
        assert termios.tcgetattr(slave) == original
        files = list((tmp_path / 'ros').rglob('session-status.json'))
        assert len(files) == 1
        status = json.loads(files[0].read_text())
        assert status['shutdown_complete'] is True, status
        remaining = []
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit() or int(entry.name) == os.getpid():
                continue
            try:
                if f'GZ_PARTITION={partition}'.encode() in (entry / 'environ').read_bytes().split(b'\0'):
                    remaining.append(entry.name)
            except OSError:
                pass
        assert not remaining, remaining
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 8888))
        (tmp_path / 'shutdown.json').write_text(json.dumps(dict(camera=camera, stage=stage,
            shutdown_seconds=elapsed, launch_returncode=process.returncode,
            terminal_restored=True, remaining=remaining, agent_port_released=True, session=status), indent=2))
        assert elapsed < 10
    finally:
        (tmp_path / 'launch-terminal.log').write_bytes(output)
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        os.close(master)
        os.close(slave)




@pytest.mark.parametrize('required', [True, False])
def test_los_estimator_exit_policy(tmp_path, monkeypatch, required):
    """LOS dependency is fatal; optional truth-side estimation is degraded only."""
    import rclpy
    from rclpy.context import Context
    from bearing_only_guidance_msgs.msg import LosEstimate
    partition = 'los_lifecycle_' + uuid.uuid4().hex
    monkeypatch.setenv('GZ_PARTITION', partition)
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros'))
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('los_lifecycle_probe', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    samples = []
    node.create_subscription(LosEstimate, '/sim/guidance/los_estimate', samples.append, 10)
    log_path = tmp_path/'launch.log'
    import yaml
    config=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/guidance.yaml').read_text())
    config['methods']['pn']['truth']=not required
    config_path=tmp_path/'guidance.yaml';config_path.write_text(yaml.safe_dump(config))
    with log_path.open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py', f'data_dir:={tmp_path / "ros"}',
            'world:=default', f'target_config:={motion_config(tmp_path, "hover")}', 'enable_gui:=false', 'enable_qgc:=false',
            'enable_bridge:=false', 'enable_camera:=false', 'enable_guidance:=true',
            'enable_los_estimator:=true', 'guidance_config:='+str(config_path)],
            stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic()+100
            while (not samples or '[READY]' not in log_path.read_text()) and time.monotonic()<deadline:
                assert process.poll() is None, log_path.read_text()
                executor.spin_once(timeout_sec=.1)
            assert samples and '[READY]' in log_path.read_text(), log_path.read_text()
            candidates = []
            for entry in Path('/proc').iterdir():
                if not entry.name.isdigit(): continue
                try:
                    command = (entry/'cmdline').read_bytes().split(b'\0')
                    env = (entry/'environ').read_bytes().split(b'\0')
                    if len(command) >= 3 and Path(command[0].decode()).name == 'core_nodes' and command[1] == b'estimator' and Path(command[2].decode()).resolve().is_relative_to((tmp_path/'ros').resolve()) and f'GZ_PARTITION={partition}'.encode() in env:
                        candidates.append(int(entry.name))
                except (OSError, PermissionError):
                    pass
            assert len(candidates) == 1
            os.kill(candidates[0], signal.SIGTERM)
            if required:
                process.wait(timeout=25)
                report = json.loads(next((tmp_path/'ros').rglob('session-status.json')).read_text())
                assert report['status'] == 'failed' and report['component'] == 'los_estimator'
                assert report['shutdown_complete'] is True, report
            else:
                deadline = time.monotonic()+5
                while '[DEGRADED] los_estimator' not in log_path.read_text() and time.monotonic()<deadline:
                    executor.spin_once(timeout_sec=.1)
                assert '[DEGRADED] los_estimator' in log_path.read_text()
                assert process.poll() is None
            (tmp_path/'los-lifecycle.json').write_text(json.dumps(dict(required=required, passed=True)))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try: process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


@pytest.mark.parametrize('backend, enabled', [('ros', True), ('onboard', True), ('onboard', False)])
def test_installed_backend_session(tmp_path, monkeypatch, backend, enabled):
    """Exercise the installed launch and real PX4/Gazebo without arming."""
    import yaml

    monkeypatch.setenv('GZ_PARTITION', 'backend_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    target = tmp_path / 'target.yaml'
    config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/targets.yaml').read_text())
    config['motion']['mode'] = 'hover'
    config['motion']['hover']['position'] = {'x': 35, 'y': 0, 'z': 200}
    target.write_text(yaml.safe_dump(config))
    onboard = backend == 'onboard' and enabled
    camera = os.environ.get('GUIDANCE_SITL_BACKEND_CAMERA', 'false')
    command = ['ros2', 'launch', 'bearing_only_guidance_sim', 'sitl.launch.py',
               f'guidance_backend:={backend}', f'enable_guidance:={str(enabled).lower()}',
               f'target_config:={target}', f'data_dir:={tmp_path / "sessions"}',
               'world:=default', 'enable_gui:=false', 'enable_bridge:=false',
               'enable_qgc:=false', f'enable_camera:={camera}',
               f'record_data:={str(onboard).lower()}']
    console = tmp_path / 'console.log'

    def jsonl(path):
        if not path.is_file():
            return []
        lines = path.read_text().splitlines(keepends=True)
        return [json.loads(line) for line in lines if line.endswith('\n')]

    with console.open('w') as stream:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + 100
            while time.monotonic() < deadline:
                assert process.poll() is None, console.read_text()[-12000:]
                resolved = list((tmp_path / 'sessions').glob('*/launch.resolved.json'))
                if resolved and '[READY]' in console.read_text():
                    session = resolved[0].parent
                    if not onboard or any(row.get('los_valid') and row.get('rate_valid') and row.get('sync_valid')
                                          for row in jsonl(session / 'onboard/control-01/control.jsonl')):
                        break
                time.sleep(.25)
            else:
                pytest.fail(console.read_text()[-12000:])
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=40)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=15)

    launch = json.loads((session / 'launch.resolved.json').read_text())
    status = json.loads((session / 'session-status.json').read_text())
    terminated = {row['component'] for row in status['component_exits']}
    backend_labels = [line[line.index('[BACKEND]'):] for line in console.read_text().splitlines()
                      if '[BACKEND]' in line]
    expected_labels = {
        ('ros', True): ['[BACKEND] ROS 2 Offboard'],
        ('onboard', True): ['[BACKEND] Onboard'],
        ('onboard', False): [],
    }
    assert backend_labels == expected_labels[backend, enabled]
    assert launch['backend_effective']['onboard_active'] is onboard
    for name, expected in {'guidance_node': backend == 'ros' and enabled,
                           'los_estimator': not onboard, 'sim_seeker': True,
                           'onboard_backend': onboard}.items():
        assert launch['expected_components'][name] is expected
        assert (name in terminated) is expected
    if onboard:
        monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'scripts'))
        from analyze_performance_trial import onboard_truth

        bridge = jsonl(session / 'onboard/bridge.jsonl')
        board = jsonl(session / 'onboard/control-01/control.jsonl')
        assert any(row['event'] == 'child_start' and row['runtime_sha256'] ==
                   launch['onboard_effective']['runtime_sha256'] for row in bridge)
        assert any(row['type'] == 'control_ready' for row in board)
        assert any(row['type'] == 'odometry' and row['reason'] == 'ready' for row in board)
        assert any(row['type'] == 'vision_frame' and row['target_valid'] for row in board)
        errors = []
        samples, _, _ = onboard_truth(session, None, errors)
        assert not errors
        captures = {capture for _, capture, *_ in samples}
        waiting = {row['observation_ns'] for row in board if row['type'] == 'observation_match'
                   and row['target_valid'] and not row['matched']}
        used = {row['observation_stamp'] for row in board if row['type'] == 'control_cycle'
                and row['los_valid'] and row['rate_valid']}
        assert captures & waiting & used, 'no capture waited for ODOMETRY and then reached the estimator'
        assert any(row['type'] == 'transport_event' and 'stage=restore id=331 ack=0 interval_received=1'
                   in row['event'] for row in board)
        assert any(row['type'] == 'control_stop' and row['result'] == 0 for row in board)
        assert not any(row['type'] == 'control_cycle' and row['armed'] for row in board)
        assert (session / 'onboard/px4_release').is_file()
    assert status['cleanup_complete'] is True, status
    assert process.returncode == 0
