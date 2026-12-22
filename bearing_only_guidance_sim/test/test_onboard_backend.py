"""Fake-PX4/fake-child integration for the onboard backend bridge."""
import io
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import threading
import time
import types

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
BACKEND = SCRIPTS / 'onboard_backend.py'
sys.path.insert(0, str(SCRIPTS))
import onboard_backend

FAKE_RUNTIME = r'''#!/usr/bin/env python3
import json, os, signal, sys, time
session, pty = sys.argv[6], sys.argv[3]
mode = os.environ.get('FAKE_MODE', 'clean')
os.makedirs(session)
stop = False
def on_signal(signum, frame):
    global stop
    stop = True
def on_usr1(signum, frame):
    with open(os.path.join(session, 'sigusr1'), 'w') as marker:
        marker.write('1')
signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)
signal.signal(signal.SIGUSR1, on_usr1)
if mode == 'ignore':
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
with open(os.path.join(session, 'control.jsonl'), 'w') as log:
    log.write(json.dumps({'type': 'control_ready'}) + '\n')
    log.flush()
    if mode == 'ignore':
        while True:
            time.sleep(0.05)
    while not stop:
        time.sleep(0.01)
    if mode == 'cleanup_relay':
        with open(pty, 'wb', buffering=0) as stream:
            stream.write(b'cleanup')
    if mode == 'exit7':
        sys.exit(7)
    if mode == 'no_stop':
        sys.exit(0)
    log.write(json.dumps({'type': 'control_stop', 'result': 0}) + '\n')
    log.flush()
sys.exit(0)
'''


class FakePx4(threading.Thread):
    def __init__(self, local_port, remote_port):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', local_port))
        self.sock.settimeout(0.05)
        self.remote = ('127.0.0.1', remote_port)
        self.received = []
        self.sent = False
        self.stopped = threading.Event()

    def run(self):
        while not self.stopped.is_set():
            try:
                data, _ = self.sock.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            self.received.append(data)
            if not self.sent:
                try:
                    self.sock.sendto(b'PX4DATA', self.remote)
                except OSError:
                    pass
                self.sent = True

    def stop(self):
        self.stopped.set()
        self.join(timeout=2)
        self.sock.close()


def free_udp_ports(count):
    socks, ports = [], []
    try:
        for _ in range(count):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(('127.0.0.1', 0))
            socks.append(sock)
            ports.append(sock.getsockname()[1])
    finally:
        for sock in socks:
            sock.close()
    return ports


def write_inputs(tmp_path, vision_port):
    runtime = tmp_path / 'fake_runtime'
    runtime.write_text(FAKE_RUNTIME)
    runtime.chmod(0o755)
    config = tmp_path / 'core.json'
    config.write_text(json.dumps({
        'schema_version': 1,
        'camera_tilt_deg': 10,
        'guidance': {
            'methods': {'pn': {'truth': False}},
            'allow_unobserved_hold': False,
        },
        'los_estimator': {'alpha': 0.85, 'beta': 0.18},
    }))
    vision = tmp_path / 'vision.json'
    vision.write_text(json.dumps({
        'mapping_verified': True,
        'units': 'deg',
        'alpha_source': 'y',
        'beta_source': 'x',
        'alpha_sign': 1,
        'beta_sign': -1,
        'allow_approximate_time': False,
        'port': vision_port,
    }))
    return runtime, config, vision


@pytest.mark.parametrize('mode,expected_proc,expected_file,expect_cleanup', [
    ('clean', 0, 0, False),
    ('cleanup_relay', 0, 0, True),
    ('no_stop', 1, 0, False),
    ('exit7', 7, 7, False),
    ('ignore', 137, 137, False),
    ('sigusr1', 0, 0, False),
])
def test_bootstrap_relay_cleanup_and_evidence(tmp_path, mode, expected_proc,
                                              expected_file, expect_cleanup):
    local, remote, vision_port = free_udp_ports(3)
    runtime, config, vision = write_inputs(tmp_path, vision_port)
    session_parent = tmp_path / 'onboard'
    px4 = FakePx4(local, remote)
    px4.start()
    proc = subprocess.Popen([
        sys.executable, str(BACKEND),
        '--runtime', str(runtime),
        '--config', str(config),
        '--session-parent', str(session_parent),
        '--vision-config', str(vision),
        '--vision-port', str(vision_port),
        '--px4-local-port', str(local),
        '--px4-remote-port', str(remote),
        '--cleanup-seconds', '0.4',
        '--term-seconds', '0.2',
        '--wait-px4-timeout', '5',
        '--bootstrap-interval', '0.05',
    ], env={**os.environ, 'FAKE_MODE': mode},
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        control = session_parent / 'control-01' / 'control.jsonl'
        deadline = time.monotonic() + 8
        while not control.exists() and time.monotonic() < deadline and proc.poll() is None:
            time.sleep(0.02)
        if not control.exists():
            if proc.poll() is None:
                proc.kill()
            out, err = proc.communicate(timeout=2)
            pytest.fail(f'child did not start: rc={proc.returncode}\n{out}\n{err}')
        if mode == 'sigusr1':
            proc.send_signal(signal.SIGUSR1)
            marker = session_parent / 'control-01' / 'sigusr1'
            deadline = time.monotonic() + 5
            while not marker.exists() and time.monotonic() < deadline:
                time.sleep(0.02)
            assert marker.exists(), 'SIGUSR1 was not forwarded to the child'
        proc.send_signal(signal.SIGINT)
        out, err = proc.communicate(timeout=10)
        assert proc.returncode == expected_proc, (proc.returncode, out, err)
        exit_file = session_parent / 'control-01.exit'
        assert int(exit_file.read_text().strip()) == expected_file
        assert (session_parent / 'px4_release').exists()
        assert not (session_parent / 'px4_uart').exists()
        assert px4.received and px4.received[0] == b'\x00', px4.received
        assert (b'cleanup' in px4.received) is expect_cleanup, px4.received
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(('127.0.0.1', remote))
        probe.close()
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=2)
        px4.stop()


@pytest.mark.parametrize('outcome', ['cancel', 'timeout', 'release_error'])
def test_stop_while_waiting_for_px4(tmp_path, outcome):
    from session_lifecycle import SessionLifecycle

    local, remote, vision_port = free_udp_ports(3)
    runtime, config, vision = write_inputs(tmp_path, vision_port)
    session = tmp_path / 'onboard'
    release = session / 'px4_release'
    if outcome == 'release_error':
        release = config / 'px4_release'  # Parent is a regular file.
    command = [
        sys.executable, str(BACKEND), '--runtime', str(runtime), '--config', str(config),
        '--vision-config', str(vision), '--session-parent', str(session),
        '--px4-local-port', str(local), '--px4-remote-port', str(remote),
        '--shutdown-wait-file', str(release),
        '--wait-px4-timeout', '0.2' if outcome == 'timeout' else '10',
    ]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        log = session / 'bridge.jsonl'
        if outcome != 'timeout':
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and process.poll() is None:
                if log.exists() and '"event": "bootstrap"' in log.read_text():
                    break
                time.sleep(0.01)
            else:
                pytest.fail('bridge did not reach the PX4 wait')
            process.send_signal(signal.SIGINT)
        output = process.communicate(timeout=5)
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate(timeout=2)
    events = {row['event'] for row in map(json.loads, log.read_text().splitlines())}
    assert process.returncode == (0 if outcome == 'cancel' else 1), output
    assert ('startup_aborted_before_px4' in events) == (outcome != 'timeout')
    assert ('failure' in events) == (outcome == 'timeout')
    assert release.is_file() == (outcome != 'release_error')
    assert not {'child_start', 'evidence'} & events
    assert (session / 'control-01.exit').read_text().strip() == '1'
    assert not (session / 'px4_uart').exists()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1', remote))
    lifecycle = SessionLifecycle()
    lifecycle.process_started('onboard_backend')
    if outcome != 'timeout':
        lifecycle.shutdown()
    lifecycle.process_exit('onboard_backend', process.returncode)
    assert lifecycle.status()['cleanup_complete'] == (outcome == 'cancel')


def test_mavlink_datagram_splitting():
    def v2_frame(msgid, payload=8, incompat=0):
        body = bytearray(12 + payload)
        body[0] = 0xFD
        body[1] = payload
        body[2] = incompat
        body[5], body[6] = 1, 1
        body[7] = msgid & 0xFF
        body[8] = (msgid >> 8) & 0xFF
        body[9] = (msgid >> 16) & 0xFF
        return bytes(body)

    odometry = v2_frame(331)
    heartbeat = v2_frame(0)
    assert onboard_backend.mavlink_frames(heartbeat + odometry) == [(0, heartbeat), (331, odometry)]
    assert not onboard_backend.mavlink_frames(odometry[:5])
    assert not onboard_backend.mavlink_frames(odometry + heartbeat[:5])
    signed = bytearray(v2_frame(331, incompat=1))
    signed.extend(b'\x00' * 13)
    assert onboard_backend.mavlink_frames(bytes(signed)) == [(331, bytes(signed))]
    v1 = bytes([0xFE, 8, 0, 1, 1, 0]) + bytes(10)
    assert onboard_backend.mavlink_frames(v1) == [(0, v1)]


def test_odometry_delay_is_applied_only_to_331(monkeypatch):
    bridge = onboard_backend.Bridge(types.SimpleNamespace(
        session_parent=Path('.'), session_name='control-01',
        odometry_delay_ns=10_000_000, px4_local_port=14580))
    delivered = []
    bridge.queue_pty = lambda data: delivered.append(data)

    def frame(msgid):
        body = bytearray(20)
        body[0], body[1], body[5], body[6] = 0xFD, 8, 1, 1
        body[7] = msgid & 0xFF
        body[8] = (msgid >> 8) & 0xFF
        body[9] = (msgid >> 16) & 0xFF
        return bytes(body)

    class FakeUdp:
        def __init__(self, payload, port=14580):
            self.payload = payload
            self.port = port

        def recvfrom(self, _size):
            return self.payload, ('127.0.0.1', self.port)

    bridge.udp = FakeUdp(frame(0), 14581)
    bridge.read_udp()
    assert not bridge.px4_seen and not delivered
    assert bridge.ignored_peer_datagrams == 1

    bridge.udp = FakeUdp(frame(0) + frame(331) + frame(111))
    bridge.read_udp()
    assert delivered == [frame(0), frame(111)] and len(bridge.delayed) == 1
    due, delayed = bridge.delayed[0]
    bridge.delayed[0] = (time.monotonic_ns() - 1, delayed)
    bridge.flush_delayed()
    assert delivered == [frame(0), frame(111), frame(331)]
    assert bridge.delayed_pending_bytes == 0

    unsplittable = frame(331) + b'incomplete'
    bridge.udp = FakeUdp(unsplittable)
    bridge.read_udp()
    assert delivered[-1] == unsplittable
    assert not bridge.delayed
    assert bridge.unclassified_datagrams == 1

    bridge.options.odometry_delay_ns = 0
    bridge.log_file = io.StringIO()
    odometry = bytearray(frame(331))
    odometry[4] = 42
    odometry[10:18] = (192_876_000).to_bytes(8, 'little')
    mixed = bytes(odometry) + frame(111)
    bridge.udp = FakeUdp(mixed)
    bridge.read_udp()
    assert delivered[-1] == mixed
    assert bridge.unclassified_datagrams == 1
    timing = [json.loads(line) for line in bridge.log_file.getvalue().splitlines()]
    assert [(row['event'], row['msgid'], row['sequence']) for row in timing] == [
        ('px4_timing_rx', 331, 42), ('px4_timing_rx', 111, 0)]
    assert timing[0]['sample_us_px4'] == 192_876_000
    assert timing[0]['received_ns'] == timing[1]['received_ns']


def test_bridge_buffer_limit_counts_delayed_and_pending(monkeypatch):
    bridge = onboard_backend.Bridge(types.SimpleNamespace(
        session_parent=Path('.'), session_name='control-01'))
    monkeypatch.setattr(onboard_backend, 'BUFFER_LIMIT', 10)
    bridge.pending = bytearray(b'abc')
    bridge.delayed_pending_bytes = 6
    with pytest.raises(RuntimeError, match='buffer limit'):
        bridge.queue_pty(b'de')
    assert bridge.pending == b'abc'


def test_pty_is_raw_before_child_start(tmp_path):
    local, remote, vision_port = free_udp_ports(3)
    runtime, config, vision = write_inputs(tmp_path, vision_port)
    options = onboard_backend.parse_args([
        '--runtime', str(runtime), '--config', str(config),
        '--session-parent', str(tmp_path / 'onboard'), '--vision-config', str(vision),
        '--px4-local-port', str(local), '--px4-remote-port', str(remote),
    ])
    bridge = onboard_backend.Bridge(options)
    try:
        bridge.setup()
        packet = bytes([253, 13, 17, 3, 10])
        bridge.queue_pty(packet)
        assert select.select([bridge.slave], [], [], 1)[0]
        assert os.read(bridge.slave, len(packet)) == packet
        assert not select.select([bridge.master], [], [], 0.05)[0]
    finally:
        bridge.cleanup()


def test_partial_pty_write_is_buffered(monkeypatch):
    bridge = onboard_backend.Bridge(types.SimpleNamespace(
        session_parent=Path('.'), session_name='control-01'))
    bridge.master = 1
    bridge.pending = bytearray(b'abcdef')
    calls = []

    def write(fd, data):
        calls.append(bytes(data))
        return 2

    monkeypatch.setattr(onboard_backend.os, 'write', write)
    bridge.flush_pty()
    assert bridge.pending == b'cdef'
    assert bridge.tx_pty == 2 and bridge.partial == 1
    assert calls == [b'abcdef']


@pytest.mark.parametrize('key', ['truth', 'hold'])
def test_control_config_rejects_truth_and_accepts_legacy_hold(tmp_path, key):
    local, remote, vision_port = free_udp_ports(3)
    runtime, config, vision = write_inputs(tmp_path, vision_port)
    data = json.loads(config.read_text())
    if key == 'truth':
        data['guidance']['methods']['pn']['truth'] = True
    else:
        data['guidance']['allow_unobserved_hold'] = True
    config.write_text(json.dumps(data))
    result = subprocess.run([
        sys.executable, str(BACKEND),
        '--runtime', str(runtime),
        '--config', str(config),
        '--session-parent', str(tmp_path / 'onboard'),
        '--vision-config', str(vision),
        '--vision-port', str(vision_port),
        '--px4-local-port', str(local),
        '--px4-remote-port', str(remote),
        '--wait-px4-timeout', '1',
    ], env={**os.environ, 'FAKE_MODE': 'clean'},
        capture_output=True, text=True, timeout=10)
    assert result.returncode == 1
    expected = 'truth=false' if key == 'truth' else 'timed out waiting for PX4 MAVLink data'
    assert expected in result.stderr
    assert not (tmp_path / 'onboard' / 'px4_uart').exists()


def test_control_config_requires_camera_tilt_in_degrees(tmp_path):
    _, config, _ = write_inputs(tmp_path, free_udp_ports(1)[0])
    data = onboard_backend.load_control_config(config)
    assert data['camera_tilt_deg'] == 10
    data['camera_tilt_rad'] = 0.0
    for old_only in (False, True):
        if old_only:
            del data['camera_tilt_deg']
        config.write_text(json.dumps(data))
        with pytest.raises(ValueError, match='camera_tilt_deg'):
            onboard_backend.load_control_config(config)


def test_vision_port_mismatch_fails_before_px4(tmp_path):
    local, remote, vision_port = free_udp_ports(3)
    runtime, config, vision = write_inputs(tmp_path, vision_port)
    result = subprocess.run([
        sys.executable, str(BACKEND),
        '--runtime', str(runtime),
        '--config', str(config),
        '--session-parent', str(tmp_path / 'onboard'),
        '--vision-config', str(vision),
        '--vision-port', str(vision_port + 1),
        '--px4-local-port', str(local),
        '--px4-remote-port', str(remote),
        '--wait-px4-timeout', '1',
    ], env={**os.environ, 'FAKE_MODE': 'clean'},
        capture_output=True, text=True, timeout=10)
    assert result.returncode == 1
    assert 'vision config port' in result.stderr
    assert not (tmp_path / 'onboard' / 'px4_uart').exists()
