"""Contract tests for the hezi v1 encoder used by the simulated sensor."""
import json
import math
import socket
import struct
import types
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from vision_v1 import Mapping, FRAME_SIZE, HEADER, UdpSender, load_vision_config

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parent
CONFIG = {
    'mapping_verified': True,
    'units': 'deg',
    'alpha_source': 'y',
    'beta_source': 'x',
    'alpha_sign': 1,
    'beta_sign': -1,
}


def fields(packet):
    return struct.unpack('<2sBBBBhhIQQBB', packet)


def assert_checksum(packet):
    assert len(packet) == FRAME_SIZE
    assert packet[:2] == HEADER
    assert packet[31] == sum(packet[:31]) & 0xFF


def test_golden_valid_frame():
    packet = Mapping.from_config(CONFIG).encode(
        math.radians(5.68), math.radians(-5.71), True, 1,
        10_000_000_000, 10_001_000_000)
    assert_checksum(packet)
    header, info1, info2, version, mode, x_raw, y_raw, frame_id, capture, result, flags, _ = fields(packet)
    assert (header, info1, info2, version, mode) == (HEADER, 0x04, 0x00, 1, 0x00)
    assert (x_raw, y_raw) == (571, 568)
    assert (frame_id, capture, result) == (1, 10_000_000_000, 10_001_000_000)
    assert flags == 0x0B


def test_target_lost_frame_keeps_time_and_flags():
    packet = Mapping.from_config(CONFIG).encode(
        math.nan, math.nan, False, 7, 20_000_000_000, 20_000_000_001)
    assert_checksum(packet)
    *_, x_raw, y_raw, frame_id, capture, result, flags, _ = fields(packet)
    assert (x_raw, y_raw) == (0, 0)
    assert (frame_id, capture, result) == (7, 20_000_000_000, 20_000_000_001)
    assert flags == 0x0A


def test_radian_mapping_with_swapped_axes_and_signs():
    mapping = Mapping.from_config({
        'mapping_verified': True,
        'units': 'rad',
        'alpha_source': 'x',
        'beta_source': 'y',
        'alpha_sign': -1,
        'beta_sign': 1,
    })
    packet = mapping.encode(0.1, -0.2, True, 2, 1, 2)
    *_, x_raw, y_raw, _, _, _, flags, _ = fields(packet)
    assert (x_raw, y_raw, flags) == (-10, -20, 0x0B)


def test_rounding_and_int16_saturation():
    mapping = Mapping.from_config(CONFIG)
    *_, x_raw, y_raw, _, _, _, _, _ = fields(mapping.encode(
        math.radians(100.0), math.radians(-100.0), True, 1, 1, 1))
    assert (x_raw, y_raw) == (10000, 10000)
    *_, x_raw, y_raw, _, _, _, _, _ = fields(mapping.encode(
        math.radians(400.0), math.radians(400.0), True, 1, 1, 1))
    assert (x_raw, y_raw) == (-32768, 32767)
    *_, x_raw, y_raw, _, _, _, _, _ = fields(mapping.encode(
        math.radians(-400.0), math.radians(-400.0), True, 1, 1, 1))
    assert (x_raw, y_raw) == (32767, -32768)


@pytest.mark.parametrize('config', [
    {key: value for key, value in CONFIG.items() if key != 'mapping_verified'},
    dict(CONFIG, mapping_verified=False),
    dict(CONFIG, units='foo'),
    dict(CONFIG, alpha_source='x', beta_source='x'),
    dict(CONFIG, alpha_sign=2),
    dict(CONFIG, beta_sign=0),
    dict(CONFIG, video_mode=1),
    dict(CONFIG, bind_address='0.0.0.0'),
    dict(CONFIG, port=0),
    dict(CONFIG, unexpected=True),
])
def test_config_validation_rejects_invalid_mapping(config):
    with pytest.raises(ValueError):
        Mapping.from_config(config)


@pytest.mark.parametrize('mode,info1', [
    (0x00, 0x04), (0x20, 0x04), (0xA0, 0x84), (0x80, 0x84), (-1, 0x04),
])
def test_info1_tracks_video_mode(mode, info1):
    mapping = Mapping.from_config(dict(CONFIG, video_mode=mode))
    _, info1_value, _, _, mode_value, *_ = fields(
        mapping.encode(0.0, 0.0, True, 1, 1, 1))
    assert (info1_value, mode_value) == (info1, 0x00 if mode == -1 else mode)
    assert bool(info1_value & 0x80) == (mode_value in (0xA0, 0x80))


@pytest.mark.parametrize('valid,expected_flags', [(True, 0x0F), (False, 0x0E)])
def test_approximate_flag_describes_capture_time(valid, expected_flags):
    mapping = Mapping.from_config(CONFIG)
    *_, flags, _ = fields(mapping.encode(0.0, 0.0, valid, 1, 1, 1, approximate=True))
    assert flags == expected_flags


def test_time_and_frame_id_contract():
    mapping = Mapping.from_config(CONFIG)
    with pytest.raises(ValueError):
        mapping.encode(0.0, 0.0, True, 1, 10, 9)
    with pytest.raises(ValueError):
        mapping.encode(0.0, 0.0, True, 0x1_0000_0000, 1, 1)
    with pytest.raises(ValueError):
        mapping.encode(0.0, 0.0, True, 1, -1, 1)
    with pytest.raises(ValueError):
        mapping.encode(0.0, 0.0, True, 1, 1, 2 ** 64)
    with pytest.raises(ValueError):
        mapping.encode(math.nan, 0.0, True, 1, 1, 1)


def test_uint32_frame_id_boundaries():
    mapping = Mapping.from_config(CONFIG)
    for frame_id in (0, 0xFFFFFFFF):
        *_, encoded_id, _, _, _, _ = fields(mapping.encode(0.0, 0.0, True, frame_id, 1, 1))
        assert encoded_id == frame_id


def message(alpha, beta, valid=True, status=0, nsec=0, epoch=0, run_id='sample'):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=5, nanosec=nsec)),
        run_id=run_id, epoch=epoch, valid=valid, status=status,
        q_alpha=alpha, q_beta=beta)


def test_udp_sender_preserves_capture_through_callback_delay():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(('127.0.0.1', 0))
        receiver.settimeout(1)
        sender = UdpSender(Mapping.from_config(CONFIG), *receiver.getsockname())
        try:
            first = message(math.radians(1), math.radians(-2))
            sender.send(first, 1_000_000_000, 1_200_000_000)
            packet, _ = receiver.recvfrom(64)
            assert_checksum(packet)
            assert fields(packet)[5:11] == (200, 100, 0, 1_000_000_000, 1_200_000_000, 0x0B)

            # A repeated snapshot and an advancing snapshot with an invalid
            # capture time must leave both the packet and frame counter alone.
            sender.send(first, 1_001_000_000, 1_201_000_000)
            sender.send(message(0, 0, nsec=20), 0, 1_250_000_000)
            sender.send(message(0, 0, nsec=20), 1_300_000_000, 1_250_000_000)
            sender.send(message(0, 0, nsec=20), 999_000_000, 1_250_000_000)

            lost = message(math.nan, math.nan, False, 3, nsec=20)
            sender.send(lost, 1_020_000_000, 1_250_000_000)
            packet, _ = receiver.recvfrom(64)
            assert fields(packet)[5:11] == (0, 0, 1, 1_020_000_000, 1_250_000_000, 0x0A)
            sender.send(first, 1_030_000_000, 1_250_000_000)
            assert (sender.sent, sender.errors, sender.skipped, sender.lost) == (2, 0, 5, 1)

            sender.send(message(0, 0, epoch=1), 1_030_000_000, 1_250_000_000)
            sender.send(message(0, 0, nsec=40), 1_040_000_000, 1_250_000_000)
            assert sender.source_changed and sender.sent == 2
            receiver.settimeout(0.05)
            with pytest.raises(socket.timeout):
                receiver.recvfrom(64)
        finally:
            sender.close()


def test_sim_vision_config_resolves_default_and_custom_port(tmp_path):
    path = tmp_path / 'vision.json'
    path.write_text(json.dumps(CONFIG))
    mapping, resolved = load_vision_config(path)
    assert resolved['port'] == mapping.port == 12345
    assert resolved['bind_address'] == '127.0.0.1'
    path.write_text(json.dumps(dict(CONFIG, port=23456)))
    mapping, resolved = load_vision_config(path)
    assert resolved['port'] == mapping.port == 23456


@pytest.mark.parametrize('legacy_value', [False, True])
def test_legacy_time_switch_is_ignored_and_omitted_from_snapshot(tmp_path, legacy_value):
    path = tmp_path / 'vision.json'
    path.write_text(json.dumps(dict(CONFIG, allow_approximate_time=legacy_value)))
    mapping, resolved = load_vision_config(path)
    assert 'allow_approximate_time' not in resolved
    assert mapping == Mapping.from_config(CONFIG)


def test_project_vision_config_is_encodable():
    config = json.loads((REPO / 'rk3588_onboard/config/flight-vision.json').read_text())
    mapping = Mapping.from_config(config)
    packet = mapping.encode(math.radians(1.0), math.radians(-2.0), True, 1, 1, 2)
    assert_checksum(packet)
    assert fields(packet)[5:7] == (200, 100)


def test_sim_sender_against_onboard_decoder(tmp_path):
    import signal
    import subprocess
    import time

    runtime = REPO / 'rk3588_onboard/artifacts/build/runtime/onboard_runtime'
    if not runtime.is_file():
        pytest.skip('native onboard_runtime is not built')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(('127.0.0.1', 0))
        port = reservation.getsockname()[1]
    config_path = tmp_path / 'vision.json'
    config_path.write_text(json.dumps(dict(CONFIG, port=port, expected_rate_hz=40)))
    mapping, resolved = load_vision_config(config_path)
    assert resolved['expected_rate_hz'] == 40
    session = tmp_path / 'session'
    console_path = tmp_path / 'console.log'
    sender = UdpSender(mapping, '127.0.0.1', port)
    with console_path.open('w') as console:
        process = subprocess.Popen(
            [str(runtime), 'vision', '5', str(session), '--vision-config', str(config_path)],
            stdout=console, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 3
            while f'listen=127.0.0.1:{port}' not in console_path.read_text():
                assert process.poll() is None and time.monotonic() < deadline, console_path.read_text()
                time.sleep(0.01)
            result_ns = time.monotonic_ns()
            capture_ns = result_ns - 5_000_000
            sender.send(message(0, 0), result_ns - 150_000_000, result_ns)
            alpha, beta = math.radians(1.23), math.radians(-4.56)
            sender.send(message(alpha, beta, nsec=20), capture_ns, result_ns)
            sender.sock.sendto(mapping.encode(alpha, beta, True, 1, capture_ns, result_ns),
                               sender.address)
            sender.send(message(0, 0, valid=False, nsec=40), capture_ns + 1, result_ns)
            deadline = time.monotonic() + 2
            log_path = session / 'vision.jsonl'
            while time.monotonic() < deadline:
                if log_path.is_file() and log_path.read_text().count('"type":"vision_frame"') == 4:
                    break
                time.sleep(0.01)
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=3) == 1, console_path.read_text()
            assert "VISION_RESULT status=INCOMPLETE reason=interrupted" in console_path.read_text()
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
            sender.close()

    rows = [json.loads(line) for line in log_path.read_text().splitlines()]
    frames = [row for row in rows if row['type'] == 'vision_frame']
    assert [frame['reason'] for frame in frames] == [
        'capture_expired', 'accepted', 'duplicate', 'target_lost']
    assert (frames[1]['x_raw'], frames[1]['y_raw']) == (456, 123)
    assert frames[1]['capture_time_ns'] == capture_ns
    assert frames[1]['result_time_ns'] == result_ns
    assert any(row.get("expected_rate_hz") == 40 for row in rows if row["type"] == "vision_summary")
