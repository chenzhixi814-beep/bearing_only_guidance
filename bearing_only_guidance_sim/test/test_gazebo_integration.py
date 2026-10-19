"""Opt-in real Gazebo integration using an explicitly synthetic physical X500.
Run after building/sourcing: GUIDANCE_GZ_TEST=1 python3 -m pytest -q <this file>.
Separate ROS_DOMAIN_ID/GZ_PARTITION isolates these fixtures from live sessions.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import pytest

TEST_PARTITION = 'guidance_test_' + uuid.uuid4().hex
pytestmark = pytest.mark.skipif(os.environ.get('GUIDANCE_GZ_TEST') != '1', reason='opt-in real Gazebo integration')


@pytest.mark.parametrize('mode,rate', [('hover', 1), ('line', 1), ('circle', .5), ('circle', 1), ('circle', 2)])
def test_real_sampler(tmp_path, mode, rate, monkeypatch):
    import rclpy
    from rclpy.context import Context
    from bearing_only_guidance_msgs.msg import TruthSnapshot
    from gz.transport import Node as GzNode
    from gz.msgs.world_control_pb2 import WorldControl
    from gz.msgs.boolean_pb2 import Boolean
    from ament_index_python.packages import get_package_prefix
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
    from target_drone_trajectory import trajectory, target_velocity
    monkeypatch.setenv('ROS_DOMAIN_ID', '183')
    monkeypatch.setenv('GZ_PARTITION', TEST_PARTITION)
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib'))
    sdf = tmp_path / 'synthetic.sdf'
    sdf.write_text(f'''<sdf version="1.9"><world name="synthetic">
      <physics name="physics" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>{rate}</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <model name="x500_0"><pose>1 2 3 0.4 -0.6 1.2</pose>
        <link name="base_link"><gravity>false</gravity><inertial><pose>0.2 0.3 0.4 0 0 0</pose><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link></model>
      <model name="target_point"><static>true</static><pose>0 0 20 0 0 0</pose><link name="link"/></model>
      <model name="target_drone"><static>true</static><link name="link"/></model>
</world></sdf>''')
    log = (tmp_path / 'gazebo.log').open('w')
    process = subprocess.Popen(['gz', 'sim', '-s', '-r', str(sdf)], stdout=log, stderr=log, start_new_session=True)
    import yaml
    package = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((package / 'config/targets.yaml').read_text())
    config['targets']['target_drone']['motion']['mode'] = mode
    config['targets']['target_drone']['motion']['line']['length'] = 1
    target_config = tmp_path / 'targets.yaml'
    target_config.write_text(yaml.safe_dump(config))
    loader = subprocess.Popen([sys.executable, str(package / 'scripts/load_world_system.py'),
                               'synthetic', str(target_config), '--world-timeout', '15'],
                              stdout=log, stderr=log, start_new_session=True)
    context = Context(); rclpy.init(context=context)
    node = rclpy.create_node('synthetic_snapshot_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import qos_profile_sensor_data
    clocks = []
    node.create_subscription(Clock, "/clock", clocks.append, qos_profile_sensor_data)
    samples = []
    node.create_subscription(TruthSnapshot, '/sim/truth/snapshot', samples.append, 1000)
    transport = GzNode()

    def spin(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.02)

    def control(**kwargs):
        msg = WorldControl()
        for key, value in kwargs.items(): setattr(msg, key, value)
        sent, reply = transport.request('/world/synthetic/control', msg, WorldControl, Boolean, 2000)
        assert sent and reply.data

    def stamp(msg): return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    try:
        deadline = time.monotonic() + 20
        while len(samples) < 120 and time.monotonic() < deadline:
            spin(.1)
        assert loader.wait(timeout=6) == 0, (tmp_path / 'gazebo.log').read_text()
        assert len(samples) >= 120, (tmp_path / 'gazebo.log').read_text()
        active = samples[-100:]
        assert all(stamp(b) - stamp(a) == pytest.approx(.02, abs=1e-8) for a, b in zip(active, active[1:]))
        for msg in active:
            assert msg.x500_valid and msg.target_point_valid and msg.target_drone_valid
            assert all(s.header == msg.header for s in (msg.x500, msg.target_point, msg.target_drone))
            assert math.isnan(msg.x500.twist.angular.x)
            p, v = msg.target_drone.pose.position, msg.target_drone.twist.linear
            # Velocity agrees with the actual curve/heading, including line reversals.
            if mode == 'hover': assert (p.x, p.y, p.z, v.x, v.y, v.z) == pytest.approx((0,20,-20,0,0,0))
            if mode == 'line':
                assert 20 - 1e-9 <= p.y <= 21 + 1e-9 and abs(v.y) == pytest.approx(2)
                assert p.x == pytest.approx(0)
            if mode == 'circle':
                assert math.hypot(p.x, p.y) == pytest.approx(2)
                assert (v.x, v.y) == pytest.approx((p.y, -p.x))
        # Independent COM lever arm check with nonzero roll/pitch/yaw.
        from gz.math import Quaterniond, Vector3d
        offset = Quaterniond(.4, -.6, 1.2).rotate_vector(Vector3d(.2, .3, .4))
        p = active[-1].x500.pose.position
        assert (p.x, p.y, p.z) == pytest.approx((2+offset.y(), 1+offset.x(), -3-offset.z()), abs=1e-5)
        control(pause=True); spin(.3); count = len(samples); spin(.4)
        assert len(samples) == count
        old = samples[-1]
        control(pause=False); spin(.3)
        assert stamp(samples[-1]) > stamp(old)
        reset = WorldControl(); reset.reset.all = True
        sent, reply = transport.request('/world/synthetic/control', reset, WorldControl, Boolean, 2000)
        assert sent and reply.data
        spin(.3); control(pause=False); spin(1)
        assert samples[-1].epoch > old.epoch
        assert samples[-1].run_id == old.run_id
        # Model deletion must never unload world infrastructure or fabricate truth.
        from gz.msgs.entity_pb2 import Entity
        for name in ('target_drone', 'target_point', 'x500_0'):
            before_clock = len(clocks)
            request = Entity(name=name, type=Entity.MODEL)
            sent, reply = transport.request('/world/synthetic/remove', request, Entity, Boolean, 2000)
            assert sent and reply.data
            spin(.5)
            assert process.poll() is None
            assert len(clocks) > before_clock
            msg = samples[-1]
            flag = 'x500_valid' if name == 'x500_0' else name + '_valid'
            state = msg.x500 if name == 'x500_0' else getattr(msg, name)
            assert not getattr(msg, flag)
            assert math.isnan(state.pose.position.x)
            assert state.header == msg.header
            if name == 'target_drone':
                assert msg.x500_valid and msg.target_point_valid
            if name == 'target_point':
                assert msg.x500_valid and not msg.target_drone_valid
            assert node.count_publishers('/clock') == 1

    finally:
        if loader.poll() is None:
            os.killpg(loader.pid, signal.SIGTERM); loader.wait(timeout=3)
        executor.shutdown(); node.destroy_node(); rclpy.shutdown(context=context)
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        log.close()
