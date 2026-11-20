"""Contract tests for the hezi v1 encoder used by the simulated seeker."""
import json
import math
import socket
import struct
import time
import types
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from vision_v1 import Mapping, FRAME_SIZE, HEADER, UdpSender, translate_capture

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parent
CONFIG = {
    'mapping_verified': True,
    'units': 'deg',
    'alpha_source': 'y',
    'beta_source': 'x',
    'alpha_sign': 1,
    'beta_sign': -1,
    'allow_approximate_time': False,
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


def test_approximate_flag_requires_explicit_permission():
    with pytest.raises(ValueError):
        Mapping.from_config(CONFIG).encode(0.0, 0.0, True, 1, 1, 1, approximate=True)
    mapping = Mapping.from_config(dict(CONFIG, allow_approximate_time=True))
    *_, flags, _ = fields(mapping.encode(0.0, 0.0, True, 1, 1, 1, approximate=True))
    assert flags == 0x0F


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


def test_capture_translation_preserves_age_and_monotonicity():
    sim_now, mono_now = 5_000_000_000, 900_000_000_000
    capture, result, stale = translate_capture(sim_now, sim_now, mono_now, 0)
    assert (capture, result, stale) == (mono_now, mono_now, False)
    capture, result, stale = translate_capture(sim_now - 20_000_000, sim_now,
                                               mono_now, 0)
    assert (capture, result, stale) == (mono_now - 20_000_000, mono_now, False)
    capture, result, stale = translate_capture(sim_now - 60_000_000, sim_now,
                                               mono_now, 0)
    assert (capture, result, stale) == (mono_now - 60_000_000, mono_now, True)
    capture, result, stale = translate_capture(sim_now, sim_now, mono_now,
                                               mono_now + 10)
    assert capture == mono_now + 11 and result == capture and not stale
    capture, result, stale = translate_capture(sim_now + 1_000_000, sim_now,
                                               mono_now, 0)
    assert (capture, result, stale) == (mono_now, mono_now, False)


def test_capture_translation_rejects_bad_inputs():
    with pytest.raises(ValueError):
        translate_capture(1, 1, 1, 1, max_age_ns=0)
    with pytest.raises(ValueError):
        translate_capture(1.0, 1, 1, 1)


def message(alpha, beta, valid=True, status=0, sec=5, nsec=0):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=sec, nanosec=nsec)),
        valid=valid, status=status, q_alpha=alpha, q_beta=beta)


def test_udp_sender_emits_valid_lost_and_stale_frames():
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(('127.0.0.1', 0))
    receiver.settimeout(1.0)
    sender = UdpSender(Mapping.from_config(CONFIG), '127.0.0.1',
                       receiver.getsockname()[1])
    try:
        sender.send(message(math.radians(1.0), math.radians(-2.0)),
                    5_000_000_000)
        packet, _ = receiver.recvfrom(64)
        assert_checksum(packet)
        assert fields(packet)[5:7] == (200, 100)
        assert (fields(packet)[7], fields(packet)[10]) == (0, 0x0B)

        sender.send(message(math.nan, math.nan, valid=False, status=3,
                            sec=5, nsec=20_000_000), 5_020_000_000)
        packet, _ = receiver.recvfrom(64)
        *_, x_raw, y_raw, frame_id, _, _, flags, _ = fields(packet)
        assert (x_raw, y_raw) == (0, 0)
        assert (frame_id, flags) == (1, 0x0A)

        # 200 ms old sample: mark lost instead of re-labelling it as fresh.
        sender.send(message(math.radians(1.0), math.radians(-2.0),
                            sec=5, nsec=0), 5_200_000_000)
        packet, _ = receiver.recvfrom(64)
        *_, _, _, frame_id, _, _, flags, _ = fields(packet)
        assert (frame_id, flags) == (2, 0x0A)
        assert sender.sent == 3 and sender.errors == 0
        assert sender.stale == 1 and sender.lost == 2
    finally:
        sender.close()
        receiver.close()


def test_project_vision_config_is_encodable():
    config = json.loads((REPO / 'rk3588_onboard/config/vision_hezi_v1.json').read_text())
    mapping = Mapping.from_config(config)
    packet = mapping.encode(math.radians(1.0), math.radians(-2.0), True, 1, 1, 2)
    assert_checksum(packet)
    assert fields(packet)[5:7] == (200, 100)
