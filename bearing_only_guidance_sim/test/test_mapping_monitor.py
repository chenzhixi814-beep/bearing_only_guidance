"""Isolated mapping lifecycle and real ROS executor scheduling regressions."""
from pathlib import Path
from types import SimpleNamespace
import json
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool
from px4_msgs.msg import VehicleStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import px4_mapping_monitor as monitor


class FakeNode:
    def __init__(self):
        self.ns = 0
        self.messages = []
        self.subscriptions = {}
        self.timers = []

    def create_publisher(self, *args):
        return SimpleNamespace(publish=lambda msg: self.messages.append(msg.data))

    def create_subscription(self, kind, topic, callback, *args, **kwargs):
        self.subscriptions[topic] = callback

    def create_timer(self, period, callback, **kwargs):
        self.timers.append((period, callback, kwargs['callback_group']))

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.ns))

    def status(self, mode=VehicleStatus.NAVIGATION_STATE_OFFBOARD):
        self.subscriptions['/fmu/out/vehicle_status_v4'](VehicleStatus(nav_state=mode))


@pytest.fixture
def setup_monitor(tmp_path, monkeypatch):
    node = FakeNode()
    monkeypatch.setattr(monitor.subprocess, 'run', lambda *a, **k: None)
    monkeypatch.setattr(monitor, 'read_parameters', lambda binary, expected: dict(expected))
    heartbeat, mapping, check, stop = monitor.install_monitor(node, 'param', tmp_path,
        {'MPC_ACC_DECOUPLE': 1, 'FIXED': 3, 'MC_ROLLRATE_K': 1})
    yield node, heartbeat, mapping, check
    stop(wait=True)


def test_lifecycle(setup_monitor):
    node, heartbeat, mapping, check = setup_monitor
    mapping()
    heartbeat()
    assert node.messages == [False]
    node.status()
    mapping()
    heartbeat()
    assert not node.messages[-1]
    node.ns = 1_200_000_000
    mapping()
    heartbeat()
    assert node.messages[-1]
    node.ns = 2_100_000_000
    mapping()
    heartbeat()
    assert not node.messages[-1]  # stale status
    for mode in (VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
                 VehicleStatus.NAVIGATION_STATE_AUTO_RTL):
        node.status(mode)
        mapping()
        heartbeat()
        assert not node.messages[-1]
    node.status()
    mapping()
    heartbeat()
    node.ns += 1_200_000_000
    node.status()
    mapping()
    heartbeat()
    assert node.messages[-1]


@pytest.mark.parametrize('error', [ValueError('mismatch'),
    subprocess.TimeoutExpired('param', 2), subprocess.CalledProcessError(1, 'param')])
@pytest.mark.parametrize('source', ['audit', 'mapping'])
def test_failure_latches(setup_monitor, monkeypatch, error, source):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    heartbeat()
    node.ns = 1_200_000_000
    mapping()
    heartbeat()
    assert node.messages[-1]
    node.subscriptions['/fmu/out/manual_control_setpoint'](SimpleNamespace(valid=True))
    monkeypatch.setattr(monitor, 'read_parameters', lambda *a: (_ for _ in ()).throw(error))
    node.ns += 600_000_000
    with pytest.raises(type(error)):
        (check if source == 'audit' else mapping)()
    assert not node.messages[-1]
    monkeypatch.setattr(monitor, 'read_parameters', lambda binary, expected: dict(expected))
    node.status()
    mapping()
    heartbeat()
    assert not node.messages[-1]


def test_audit_scope_and_snapshot(setup_monitor, monkeypatch, tmp_path):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    heartbeat()
    calls = []
    def read(binary, expected):
        calls.append(expected)
        return dict(expected, MC_ROLLRATE_K=1.5)
    monkeypatch.setattr(monitor, 'read_parameters', read)
    check()
    assert not calls  # wait for joystick
    node.subscriptions['/fmu/out/manual_control_setpoint'](SimpleNamespace(valid=True))
    check()
    assert calls == [{'FIXED': 3, 'MC_ROLLRATE_K': 1}]
    snapshot = json.loads((tmp_path / 'px4_parameters.after_joystick.json').read_text())
    assert snapshot['tuning_changes'] == {'MC_ROLLRATE_K': {'initial': 1., 'actual': 1.5}}


def test_parameter_validation(monkeypatch):
    monkeypatch.setattr(monitor.subprocess, 'run',
                        lambda *a, **k: SimpleNamespace(stdout='1.5'))
    assert monitor.read_parameters('param', {'MC_ROLLRATE_K': 1}) == {'MC_ROLLRATE_K': 1.5}
    with pytest.raises(ValueError, match='mapping changed'):
        monitor.read_parameters('param', {'FIXED': 1})
    monkeypatch.setattr(monitor.subprocess, 'run',
                        lambda *a, **k: SimpleNamespace(stdout='nan'))
    with pytest.raises(ValueError, match='Invalid'):
        monitor.read_parameters('param', {'MC_ROLLRATE_K': 1})


@pytest.mark.parametrize('slow_source', ['dynamic', 'audit', 'both'])
def test_slow_io_keeps_heartbeat_and_does_not_reenter(tmp_path, monkeypatch, slow_source):
    # Real executor and DDS; only PX4 subprocesses are replaced. No simulator or flight.
    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=169)
    node = rclpy.create_node('mapping_monitor_regression', context=context,
        parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    executor = SingleThreadedExecutor(context=context)
    samples, windows = [], []
    active = {'dynamic': 0, 'audit': 0}
    peak = dict(active)
    def read(binary, expected):
        source = 'audit' if 'FIXED' in expected else 'dynamic'
        if slow_source in (source, 'both'):
            active[source] += 1
            peak[source] = max(peak[source], active[source])
            start = time.monotonic()
            time.sleep(.75)
            windows.append((start, time.monotonic(), source))
            active[source] -= 1
        return dict(expected)
    monkeypatch.setattr(monitor, 'read_parameters', read)
    monkeypatch.setattr(monitor.subprocess, 'run', lambda *a, **k: None)
    _, _, _, stop = monitor.install_monitor(node, 'param', tmp_path,
        {'FIXED': 3, 'MPC_ACC_DECOUPLE': 1})
    # Shorten audit period below its duration to exercise mutual exclusion.
    audit_timer = list(node.timers)[-1]
    audit_timer.timer_period_ns = 300_000_000
    peer = rclpy.create_node('mapping_monitor_peer', context=context)
    peer_executor = SingleThreadedExecutor(context=context)
    peer_executor.add_node(peer)
    peer.create_subscription(Bool, '/sim/px4/offboard_mapping_ready',
        lambda msg: samples.append((time.monotonic(), msg.data,
                                   node.get_clock().now().nanoseconds/1e9)), 10)
    status_pub = peer.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v4', 10)
    from px4_msgs.msg import ManualControlSetpoint
    manual_pub = peer.create_publisher(ManualControlSetpoint, '/fmu/out/manual_control_setpoint', 10)
    from rosgraph_msgs.msg import Clock
    clock_pub = peer.create_publisher(Clock, '/clock', 10)
    started = time.monotonic()
    def feed():
        stamp_ns = int((1+time.monotonic()-started)*1e9)
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(stamp_ns, 1_000_000_000)
        clock_pub.publish(clock)
        status_pub.publish(VehicleStatus(nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD))
        manual_pub.publish(ManualControlSetpoint(valid=True))
    peer.create_timer(.05, feed)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin)
    spin_thread.start()
    peer_thread = threading.Thread(target=peer_executor.spin)
    peer_thread.start()
    try:
        time.sleep(4.5)
    finally:
        for timer in list(node.timers) + list(peer.timers):
            timer.cancel()
        time.sleep(.85)  # Let the bounded audit and queued DDS callbacks finish.
        executor.shutdown()
        spin_thread.join()
        stop(wait=True)
        peer_executor.shutdown()
        peer_thread.join()
        peer.destroy_node()
        node.destroy_node()
        context.shutdown()
    assert len(windows) >= 3
    assert max(peak.values()) == 1
    ready = [stamp for stamp, value, sim in samples if value]
    sim_ready = [sim for stamp, value, sim in samples if value]
    assert len(ready) > 10
    gaps = [b-a for a, b in zip(ready, ready[1:])]
    assert max(gaps) < .5
    assert max(b-a for a, b in zip(sim_ready, sim_ready[1:])) < .5
    first_ready = next(i for i, sample in enumerate(samples) if sample[1])
    assert all(sample[1] for sample in samples[first_ready:])
    assert any(sum(start < stamp < end for stamp in ready) >= 2 for start, end, source in windows)
    print(f'slow={slow_source}, reads={len(windows)}, peak={peak}, '
          f'max_ready_receive_gap_wall_s={max(gaps):.6f}, '
          f'max_ready_receive_gap_sim_s={max(b-a for a, b in zip(sim_ready, sim_ready[1:])):.6f}')


def test_fault_wins_over_inflight_verification(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    heartbeat()
    node.ns = 1_200_000_000
    node.subscriptions['/fmu/out/manual_control_setpoint'](SimpleNamespace(valid=True))
    reading = threading.Event()
    release = threading.Event()
    def read(binary, expected):
        if 'FIXED' in expected:
            raise ValueError('fixed parameter changed')
        reading.set()
        assert release.wait(2)
        return dict(expected)
    monkeypatch.setattr(monitor, 'read_parameters', read)
    worker = threading.Thread(target=mapping)
    worker.start()
    try:
        assert reading.wait(2)
        with pytest.raises(ValueError):
            check()
    finally:
        release.set()
        worker.join()
    heartbeat()
    assert node.messages[-2:] == [False, False]


def test_cached_verification_expires_in_both_clocks(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    wall = [0]
    monkeypatch.setattr(monitor.time, 'monotonic_ns', lambda: wall[0])
    node.status()
    mapping()
    node.ns = 1_200_000_000
    node.status()
    heartbeat()
    assert node.messages[-1]
    # No new read: ROS time alone must expire the cached verification.
    node.ns = monitor.VERIFICATION_MAX_AGE_NS+1
    node.status()
    heartbeat()
    assert not node.messages[-1]
    mapping()
    heartbeat()
    assert node.messages[-1]
    # A paused simulation must not keep an old result valid forever either.
    wall[0] = monitor.VERIFICATION_MAX_AGE_NS+1
    heartbeat()
    assert not node.messages[-1]


def test_mode_change_discards_inflight_verification(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    node.ns = 1_200_000_000
    heartbeat()
    assert node.messages[-1]
    reading, release = threading.Event(), threading.Event()
    def read(binary, expected):
        reading.set()
        assert release.wait(2)
        return dict(expected)
    monkeypatch.setattr(monitor, 'read_parameters', read)
    worker = threading.Thread(target=mapping)
    worker.start()
    try:
        assert reading.wait(2)
        node.status(VehicleStatus.NAVIGATION_STATE_AUTO_LAND)
        assert not node.messages[-1]  # revoked immediately by subscription
        heartbeat()
        assert not node.messages[-1]
        # Even a round trip to the same desired value must reject the old generation.
        node.status()
    finally:
        release.set()
        worker.join()
    heartbeat()
    assert not node.messages[-1]
    mapping()
    heartbeat()
    assert not node.messages[-1]  # new set still needs 1.2 s
    node.ns += 1_200_000_000
    node.status()
    mapping()
    heartbeat()
    assert node.messages[-1]


def test_pending_read_does_not_stop_heartbeat_but_cannot_extend_lease(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    wall = [0]
    monkeypatch.setattr(monitor.time, 'monotonic_ns', lambda: wall[0])
    node.status()
    mapping()
    node.ns = 1_200_000_000
    reading, release = threading.Event(), threading.Event()
    def read(binary, expected):
        reading.set()
        assert release.wait(2)
        return dict(expected)
    monkeypatch.setattr(monitor, 'read_parameters', read)
    worker = threading.Thread(target=mapping)
    worker.start()
    try:
        assert reading.wait(2)
        heartbeat()
        assert node.messages[-1]
        node.ns += monitor.VERIFICATION_MAX_AGE_NS+1
        wall[0] += monitor.VERIFICATION_MAX_AGE_NS+1
        node.status()
        heartbeat()
        assert not node.messages[-1]
    finally:
        release.set()
        worker.join()
    # A late result is dated at read start and cannot renew readiness.
    heartbeat()
    assert not node.messages[-1]


def test_clock_rewind_requires_new_mapping_and_warmup(setup_monitor):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    node.ns = 1_200_000_000
    node.status()
    mapping()
    heartbeat()
    assert node.messages[-1]
    node.ns = 0
    heartbeat()
    assert not node.messages[-1]
    node.status()
    mapping()
    heartbeat()
    assert not node.messages[-1]
    node.ns = 1_200_000_000
    node.status()
    mapping()
    heartbeat()
    assert node.messages[-1]


def test_slow_mode_set_keeps_false_heartbeat_available(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    mapping()
    node.ns = 1_200_000_000
    heartbeat()
    assert node.messages[-1]
    setting, release = threading.Event(), threading.Event()
    def set_parameter(*args, **kwargs):
        setting.set()
        assert release.wait(2)
    monkeypatch.setattr(monitor.subprocess, 'run', set_parameter)
    node.status(VehicleStatus.NAVIGATION_STATE_AUTO_RTL)
    worker = threading.Thread(target=mapping)
    worker.start()
    try:
        assert setting.wait(2)
        before = len(node.messages)
        for _ in range(10):
            heartbeat()
        assert node.messages[before:] == [False]*10
    finally:
        release.set()
        worker.join()
    heartbeat()
    assert not node.messages[-1]


def test_background_failure_is_raised_by_next_heartbeat(setup_monitor, monkeypatch):
    node, heartbeat, mapping, check = setup_monitor
    node.status()
    def fail(*args):
        raise ValueError('background read failed')
    monkeypatch.setattr(monitor, 'read_parameters', fail)
    node.timers[1][1]()  # ROS scheduler submits, rather than executes, dynamic I/O.
    deadline = time.monotonic()+2
    while time.monotonic() < deadline:
        try:
            heartbeat()
        except ValueError as error:
            assert str(error) == 'background read failed'
            assert not node.messages[-1]
            return
        time.sleep(.005)
    pytest.fail('worker failure was not propagated to the ROS callback')
