"""Encode hezi v1 32-byte bearing frames from body_guidance_c angles.

The onboard decoder (`rk3588_onboard/include/rk3588_onboard/vision.hpp`) is the
authority for the wire contract.  This module only performs the inverse mapping
and packaging; it does not synthesize target validity or PX4 data.

Mapping used by the project config:
    alpha = Y_deg * alpha_sign * scale
    beta  = X_deg * beta_sign  * scale
so for the default `alpha_source=y, beta_source=x, alpha_sign=1,
beta_sign=-1, units=deg`:
    X_raw = round(-degrees(q_beta) * 100)
    Y_raw = round( degrees(q_alpha) * 100)
"""
import json
import math
import socket
import struct
import time
from dataclasses import dataclass
from pathlib import Path

FRAME_SIZE = 32
LOOPBACK = '127.0.0.1'
DEFAULT_PORT = 12345
HEADER = b'\xee\x16'
VERSION = 1
INFO1_TRACKING = 0x04  # bit2: not standby; bit7 follows the video mode.
FLAG_TARGET = 0x01
FLAG_CAPTURE = 0x02
FLAG_APPROXIMATE = 0x04
FLAG_RESULT = 0x08
VALID_STATUS = 0  # BearingObservation.VALID; kept local so this module is ROS-free.

_ALLOWED_KEYS = {
    'bind_address', 'port', 'mapping_verified', 'allow_approximate_time', 'expected_rate_hz',
    'units', 'alpha_source', 'beta_source', 'alpha_sign', 'beta_sign',
    'video_mode',
}
_MODES = {0x00, 0x20, 0xA0, 0x80}

_PACK = struct.Struct('<2sBBBBhhIQQBB')


def _int16(value):
    return max(-32768, min(32767, int(value)))


@dataclass(frozen=True)
class Mapping:
    """Validated inverse of the onboard alpha/beta mapping."""

    units: str
    alpha_source: str
    beta_source: str
    alpha_sign: int
    beta_sign: int
    mode: int = 0x00
    port: int = DEFAULT_PORT

    @classmethod
    def from_config(cls, config):
        if not isinstance(config, dict):
            raise ValueError('vision config must be an object')
        unknown = set(config) - _ALLOWED_KEYS
        if unknown:
            raise ValueError('unknown vision config key: ' + ', '.join(sorted(unknown)))
        if config.get('bind_address', LOOPBACK) != LOOPBACK:
            raise ValueError('vision bind_address must be 127.0.0.1')
        port = config.get('port', DEFAULT_PORT)
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('invalid vision port')
        if config.get('mapping_verified') is not True:
            raise ValueError('vision mapping_verified must be true')
        units = config.get('units')
        if units not in ('deg', 'rad'):
            raise ValueError('vision units must be deg or rad')
        alpha_source = config.get('alpha_source')
        beta_source = config.get('beta_source')
        if alpha_source not in ('x', 'y') or beta_source not in ('x', 'y'):
            raise ValueError('vision axes must be x or y')
        if alpha_source == beta_source:
            raise ValueError('alpha_source and beta_source must be distinct')
        alpha_sign = config.get('alpha_sign', 1)
        beta_sign = config.get('beta_sign', 1)
        if type(alpha_sign) is not int or alpha_sign not in (-1, 1):
            raise ValueError('alpha_sign must be -1 or 1')
        if type(beta_sign) is not int or beta_sign not in (-1, 1):
            raise ValueError('beta_sign must be -1 or 1')
        mode = config.get('video_mode', 0)
        if type(mode) is not int:
            raise ValueError('vision video_mode must be integer')
        if mode == -1:
            mode = 0
        if mode not in _MODES:
            raise ValueError('invalid vision video_mode')
        # Old configs can still be read, with either boolean value.
        if type(config.get('allow_approximate_time', False)) is not bool:
            raise ValueError('allow_approximate_time must be boolean')
        return cls(units, alpha_source, beta_source, alpha_sign, beta_sign,
                   mode, port)

    def _scale(self):
        return math.pi / 180.0 if self.units == 'deg' else 1.0

    def raw_angles(self, alpha, beta):
        scale = self._scale()
        source = {
            self.alpha_source: alpha / (self.alpha_sign * scale),
            self.beta_source: beta / (self.beta_sign * scale),
        }
        return tuple(_int16(round(source[axis] * 100.0)) for axis in ('x', 'y'))

    def encode(self, alpha, beta, valid, frame_id, capture_ns, result_ns,
               approximate=False):
        """Return one 32-byte v1 datagram.

        `capture_ns` and `result_ns` must already be in the receiver's
        CLOCK_MONOTONIC domain; this function does not translate sim time.
        """
        if type(valid) is not bool:
            raise ValueError('valid must be boolean')
        if type(frame_id) is not int or not 0 <= frame_id <= 0xFFFFFFFF:
            raise ValueError('frame_id must be uint32')
        for name, value in (('capture_ns', capture_ns), ('result_ns', result_ns)):
            if type(value) is not int or not 0 <= value <= 0xFFFFFFFFFFFFFFFF:
                raise ValueError(name + ' must be uint64')
        if result_ns < capture_ns:
            raise ValueError('result_ns precedes capture_ns')
        if valid:
            if not all(math.isfinite(v) for v in (alpha, beta)):
                raise ValueError('valid frame requires finite angles')
            x_raw, y_raw = self.raw_angles(alpha, beta)
        else:
            x_raw = y_raw = 0
        flags = FLAG_CAPTURE | FLAG_RESULT
        if valid:
            flags |= FLAG_TARGET
        if approximate:
            flags |= FLAG_APPROXIMATE
        info1 = INFO1_TRACKING | (0x80 if self.mode in (0xA0, 0x80) else 0x00)
        packet = bytearray(_PACK.pack(HEADER, info1, 0, VERSION, self.mode,
                                      x_raw, y_raw, frame_id, capture_ns,
                                      result_ns, flags, 0))
        packet[31] = sum(packet[:31]) & 0xFF
        return bytes(packet)


def load_vision_config(path):
    config = json.loads(Path(path).read_text())
    mapping = Mapping.from_config(config)
    config.pop('allow_approximate_time', None)
    return mapping, dict(config, bind_address=LOOPBACK, port=mapping.port)


class UdpSender:
    """Emit v1 frames from live samples in a single simulation segment."""

    def __init__(self, mapping, host, port):
        self.mapping = mapping
        self.address = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.segment = None
        self.source_changed = False
        self.frame_id = 0
        self.last_sample = -1
        self.last_capture = 0
        self.sent = self.errors = self.skipped = self.lost = 0

    def send(self, msg, capture_ns, result_ns):
        segment = (msg.run_id, msg.epoch)
        if self.segment is None:
            self.segment = segment
        if segment != self.segment:
            self.source_changed = True
        sample_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if (self.source_changed or sample_ns <= self.last_sample
                or not self.last_capture < capture_ns <= result_ns):
            self.skipped += 1
            return
        valid = bool(msg.valid and msg.status == VALID_STATUS
                     and math.isfinite(msg.q_alpha) and math.isfinite(msg.q_beta))
        if not valid:
            self.lost += 1
        try:
            packet = self.mapping.encode(
                msg.q_alpha, msg.q_beta, valid, self.frame_id, capture_ns, result_ns)
        except (ValueError, OverflowError):
            self.errors += 1
            return
        self.last_sample = sample_ns
        self.last_capture = capture_ns
        self.frame_id = (self.frame_id + 1) & 0xFFFFFFFF
        try:
            self.sock.sendto(packet, self.address)
            self.sent += 1
        except OSError:
            self.errors += 1

    def close(self):
        self.sock.close()
