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

pytestmark = pytest.mark.skipif(os.environ.get('GUIDANCE_GZ_TEST') != '1', reason='opt-in real Gazebo integration')


@pytest.mark.parametrize('mode,rate,speed,offset', [
    ('hover', 1, 2, 0), ('spin', 1, 2, 0), ('freefall', 100, 2, 0), ('line', 1, 2, 0), ('circle', .5, 2, 0),
    ('circle', 1, 2, 0), ('circle', 2, 2, 0),
    *[(m, 100, v, o) for m in ('straight', 'sine') for v in (10, 20) for o in (0, 400)], ('wrong_start', 100, 10, 0)])
def test_real_sampler(tmp_path, mode, rate, speed, offset, monkeypatch, record_property):
    spinning = mode == 'spin'
    if spinning: mode = 'hover'
    freefall = mode == 'freefall'
    if freefall: mode = 'hover'
    wrong_start = mode == 'wrong_start'
    if wrong_start: mode = 'straight'
    scenario = mode in ("straight", "sine")
    step = .1 if scenario else .004
    start = (5400 if wrong_start else 5500, offset, 50) if scenario else (20, 0, 20)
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
    monkeypatch.setenv('GZ_PARTITION', 'guidance_test_' + uuid.uuid4().hex)
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', str(Path(get_package_prefix('bearing_only_guidance_sim')) / 'lib'))
    sdf = tmp_path / 'synthetic.sdf'
    sdf.write_text(f'''<sdf version="1.9"><world name="synthetic">
      <physics name="physics" type="ignored"><max_step_size>{step}</max_step_size><real_time_factor>{rate}</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <model name="custom_drone_0"><pose>1 2 3 0.4 -0.6 1.2</pose>
        <link name="base_link"><gravity>{'true' if freefall else 'false'}</gravity><inertial><pose>0.2 0.3 0.4 0 0 0</pose><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link></model>
      <model name="target_point"><static>true</static><pose>0 0 20 0 0 0</pose><link name="link"/></model>

</world></sdf>''')
    if spinning:
        sdf.write_text(sdf.read_text().replace('</link></model>',
            '</link><plugin filename="gz-sim-velocity-control-system" '
            'name="gz::sim::systems::VelocityControl"><initial_angular>0.3 -0.2 0.4</initial_angular>'
            '</plugin></model>', 1))
    log = (tmp_path / 'gazebo.log').open('w')
    import yaml
    package = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((package / 'config/targets.yaml').read_text())
    config['tracked_target'] = 'target_drone'
    config['targets']['target_drone']['position'] = dict(zip('xyz', start))
    config['targets']['target_drone']['motion']['speed'] = speed
    config['targets']['target_drone']['motion']['mode'] = mode
    motion_amplitude = config['targets']['target_drone']['motion']['scenario']['amplitude']
    motion_wavelength = config['targets']['target_drone']['motion']['scenario']['wavelength']
    config['targets']['target_drone']['motion']['line']['length'] = 1
    target_config = tmp_path / 'targets.yaml'
    target_config.write_text(yaml.safe_dump(config))
    from load_world_system import plugin_xml
    text = sdf.read_text().replace('</world>', '<plugin filename="guidance_truth_system" name="bearing_only_guidance::TruthSystem">' + plugin_xml(config) + '</plugin></world>')
    sdf.write_text(text)
    process = subprocess.Popen(['gz', 'sim', '-s', str(sdf)], stdout=log, stderr=log, start_new_session=True)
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
        while '/world/synthetic/control' not in transport.service_list() and time.monotonic() < deadline:
            spin(.1)
        # World system is attached in SDF before any target exists.
        deadline = time.monotonic() + 10
        while node.count_publishers('/sim/truth/snapshot') != 1 and time.monotonic() < deadline:
            spin(.1)
        spin(1)  # Complete DDS discovery before the first target step.
        from gz.msgs.entity_factory_pb2 import EntityFactory
        from gz.msgs.scene_pb2 import Scene
        from gz.msgs.empty_pb2 import Empty
        initial = trajectory(mode, 0, start, (0, 0), speed=speed,
                             amplitude=motion_amplitude, wavelength=motion_wavelength)
        factory = EntityFactory(sdf='<sdf version="1.9"><model name="target_drone"><static>true</static><link name="link"/></model></sdf>')
        factory.pose.position.x, factory.pose.position.y, factory.pose.position.z = initial.x, initial.y, initial.z
        sent, reply = transport.request('/world/synthetic/create', factory, EntityFactory, Boolean, 2000)
        assert sent and reply.data
        spin(.3)
        sent, scene = transport.request('/world/synthetic/scene/info', Empty(), Empty, Scene, 2000)
        assert sent
        model = next(m for m in scene.model if m.name == 'target_drone')
        assert (model.pose.position.x, model.pose.position.y, model.pose.position.z) == pytest.approx((initial.x, initial.y, initial.z))
        control(pause=True, multi_step=1)
        spin(.3)
        valid = [m for m in samples if m.target_drone_valid]
        assert valid, (tmp_path / 'gazebo.log').read_text()
        first = valid[0]
        # This timestamp is the controlled first target step, never inferred from position.
        start_time = stamp(first)
        p = first.target_drone.pose.position
        assert (p.x, p.y, p.z) == pytest.approx((initial.y, initial.x, -initial.z), abs=.001)
        if wrong_start:
            with pytest.raises(AssertionError):
                assert_initial_position(p, offset)
            return
        if scenario:
            assert_initial_position(p, offset)
        samples.clear()
        samples.append(first)
        control(pause=True, multi_step=10010 if scenario else 1000)
        deadline = time.monotonic() + 40
        while (stamp(samples[-1])-start_time < (1000 if scenario else 3.9)) and time.monotonic() < deadline:
            spin(.1)
        assert len(samples) >= 120, (tmp_path / 'gazebo.log').read_text()
        active = samples if scenario else samples[-100:]
        if scenario: assert stamp(active[-1])-start_time >= 1000
        assert all(stamp(b) - stamp(a) == pytest.approx(.1 if scenario else .02, abs=1e-8) for a, b in zip(active, active[1:]))
        captures = [sample.capture_monotonic_ns for sample in active]
        assert 0 < captures[0] <= captures[-1] <= time.monotonic_ns()
        assert all(a < b for a, b in zip(captures, captures[1:]))
        max_position_error = max_speed_error = 0.
        for msg in active:
            assert msg.custom_drone_valid and not msg.target_point_valid and msg.target_drone_valid
            assert all(s.header == msg.header for s in (msg.custom_drone, msg.target_point, msg.target_drone))
            assert math.isfinite(msg.custom_drone.twist.angular.x)
            a = msg.custom_drone.acceleration.linear
            if not spinning:
                assert (a.x, a.y, a.z) == pytest.approx((0., 0., 9.8 if freefall else 0.), abs=1e-5)
            p, v = msg.target_drone.pose.position, msg.target_drone.twist.linear
            # Velocity agrees with the actual curve/heading, including line reversals.
            if mode == 'hover': assert (p.x, p.y, p.z, v.x, v.y, v.z) == pytest.approx((0,20,-20,0,0,0))
            if mode == 'line':
                assert 20 - 1e-9 <= p.y <= 21 + 1e-9 and abs(v.y) == pytest.approx(2)
                assert p.x == pytest.approx(0)
            if mode == 'circle':
                assert math.hypot(p.x, p.y) == pytest.approx(2)
                assert (v.x, v.y) == pytest.approx((p.y, -p.x))
            if mode in ('straight', 'sine'):
                elapsed = stamp(msg)-start_time
                expected = trajectory(mode, elapsed, start, (0, 0), speed=speed,
                                      amplitude=motion_amplitude, wavelength=motion_wavelength)
                error = math.dist((p.x, p.y, p.z), (expected.y, expected.x, -expected.z))
                max_position_error = max(max_position_error, error)
                assert error <= .01
                expected_v = target_velocity(mode, expected, speed, (0, 0))
                assert (v.x, v.y, v.z) == pytest.approx((expected_v[1], expected_v[0], 0), abs=1e-6)
                from frame_math import gazebo_orientation_to_ned_frd
                q = msg.target_drone.pose.orientation
                expected_q = gazebo_orientation_to_ned_frd((0, 0, math.sin(expected.yaw/2), math.cos(expected.yaw/2)))
                assert abs(sum(a*b for a, b in zip((q.x, q.y, q.z, q.w), expected_q))) == pytest.approx(1., abs=1e-8)
                assert math.hypot(v.x, v.y, v.z) == pytest.approx(speed, rel=.001)
        if scenario:
            for a, b in zip(active, active[1:]):
                pa, pb = a.target_drone.pose.position, b.target_drone.pose.position
                if a.target_drone.twist.linear.y * b.target_drone.twist.linear.y < 0:
                    continue  # A reversal inside this interval reduces displacement/s.
                actual_speed = math.hypot(pb.x-pa.x, pb.y-pa.y)/(stamp(b)-stamp(a))
                max_speed_error = max(max_speed_error, abs(actual_speed/speed-1.))
                assert actual_speed == pytest.approx(speed, rel=.001)
            record_property("max_position_error_m", max_position_error)
            record_property("max_relative_speed_error", max_speed_error)
        # Independent COM lever arm check with nonzero roll/pitch/yaw.
        from gz.math import Quaterniond, Vector3d
        offset = Quaterniond(.4, -.6, 1.2).rotate_vector(Vector3d(.2, .3, .4))
        p = active[-1].custom_drone.pose.position
        if not freefall and not spinning:
            assert (p.x, p.y, p.z) == pytest.approx((2+offset.y(), 1+offset.x(), -3-offset.z()), abs=1e-5)
        if spinning:
            from sim_truth import angular_rate_sample
            for sample in active:
                body = angular_rate_sample(sample.custom_drone)
                # VelocityControl is body FLU; the plotting topic must be body FRD.
                assert (body.vector.x, body.vector.y, body.vector.z) == pytest.approx((.3, .2, -.4), abs=1e-5)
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
        for name in ('target_drone', 'target_point', 'custom_drone_0'):
            before_clock = len(clocks)
            request = Entity(name=name, type=Entity.MODEL)
            sent, reply = transport.request('/world/synthetic/remove', request, Entity, Boolean, 2000)
            assert sent and reply.data
            spin(.5)
            assert process.poll() is None
            assert len(clocks) > before_clock
            msg = samples[-1]
            flag = 'custom_drone_valid' if name == 'custom_drone_0' else name + '_valid'
            state = msg.custom_drone if name == 'custom_drone_0' else getattr(msg, name)
            assert not getattr(msg, flag)
            assert math.isnan(state.pose.position.x)
            assert state.header == msg.header
            if name == 'target_drone':
                assert msg.custom_drone_valid and not msg.target_point_valid
            if name == 'target_point':
                assert msg.custom_drone_valid and not msg.target_drone_valid
            assert node.count_publishers('/clock') == 1

    finally:
        executor.shutdown(); node.destroy_node(); rclpy.shutdown(context=context)
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=3)
        log.close()


def assert_initial_position(position, offset):
    assert (position.x, position.y, position.z) == pytest.approx((offset, 5500, -50), abs=.01)
