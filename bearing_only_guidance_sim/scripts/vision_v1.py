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
import math
import socket
import struct
import time
from dataclasses import dataclass

FRAME_SIZE = 32
HEADER = b'\xee\x16'
VERSION = 1
INFO1_TRACKING = 0x04  # bit2: not standby; bit7 follows the video mode.
FLAG_TARGET = 0x01
FLAG_CAPTURE = 0x02
FLAG_APPROXIMATE = 0x04
FLAG_RESULT = 0x08
VALID_STATUS = 0  # BearingObservation.VALID; kept local so this module is ROS-free.

_ALLOWED_KEYS = {
    'bind_address', 'port', 'mapping_verified', 'allow_approximate_time',
    'units', 'alpha_source', 'beta_source', 'alpha_sign', 'beta_sign',
    'video_mode',
}
_MODES = {0x00, 0x20, 0xA0, 0x80}

_PACK = struct.Struct('<2sBBBBhhIQQBB')


def _int16(value):
    return max(-32768, min(32767, int(value)))


def translate_capture(sample_sim_ns, sim_now_ns, mono_now_ns, last_capture_ns,
                      max_age_ns=50_000_000):
    """Map a sim-time sample instant into the receiver's CLOCK_MONOTONIC.

    Returns (capture_ns, result_ns, stale).  The age is preserved so the
    onboard adapter cannot match an old bearing to a fresh attitude; stale
    samples are still emitted as target-lost by the caller, not silently
    relabelled with a fresh capture time.
    """
    for name, value in (('sample_sim_ns', sample_sim_ns), ('sim_now_ns', sim_now_ns),
                        ('mono_now_ns', mono_now_ns), ('last_capture_ns', last_capture_ns)):
        if type(value) is not int:
            raise ValueError(name + ' must be integer nanoseconds')
    if max_age_ns <= 0:
        raise ValueError('max_age_ns must be positive')
    age = max(0, sim_now_ns - sample_sim_ns)
    capture = max(1, mono_now_ns - age, last_capture_ns + 1)
    result = max(capture, mono_now_ns)
    return capture, result, age > max_age_ns


@dataclass(frozen=True)
class Mapping:
    """Validated inverse of the onboard alpha/beta mapping."""

    units: str
    alpha_source: str
    beta_source: str
    alpha_sign: int
    beta_sign: int
    mode: int = 0x00
    allow_approximate_time: bool = False

    @classmethod
    def from_config(cls, config):
        if not isinstance(config, dict):
            raise ValueError('vision config must be an object')
        unknown = set(config) - _ALLOWED_KEYS
        if unknown:
            raise ValueError('unknown vision config key: ' + ', '.join(sorted(unknown)))
        if config.get('bind_address', '127.0.0.1') != '127.0.0.1':
            raise ValueError('vision bind_address must be 127.0.0.1')
        if 'port' in config:
            port = config['port']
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
        if mode == -1:
            mode = 0
        if mode not in _MODES:
            raise ValueError('invalid vision video_mode')
        approximate = config.get('allow_approximate_time', False)
        if type(approximate) is not bool:
            raise ValueError('allow_approximate_time must be boolean')
        return cls(units, alpha_source, beta_source, alpha_sign, beta_sign,
                   mode, approximate)

    def _scale(self):
        return math.pi / 180.0 if self.units == 'deg' else 1.0

    def x_raw(self, alpha, beta):
        """Inverse-map core alpha/beta (rad) to the int16 X raw value."""
        scale = self._scale()
        alpha_units = alpha / (self.alpha_sign * scale)
        beta_units = beta / (self.beta_sign * scale)
        source = {self.alpha_source: alpha_units, self.beta_source: beta_units}
        return _int16(round(source['x'] * 100.0))

    def y_raw(self, alpha, beta):
        """Inverse-map core alpha/beta (rad) to the int16 Y raw value."""
        scale = self._scale()
        alpha_units = alpha / (self.alpha_sign * scale)
        beta_units = beta / (self.beta_sign * scale)
        source = {self.alpha_source: alpha_units, self.beta_source: beta_units}
        return _int16(round(source['y'] * 100.0))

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
        if approximate:
            if not self.allow_approximate_time:
                raise ValueError('approximate time is not enabled')
            if not valid:
                raise ValueError('approximate bit is only meaningful for valid frames')
        if valid:
            if not all(math.isfinite(v) for v in (alpha, beta)):
                raise ValueError('valid frame requires finite angles')
            x_raw, y_raw = self.x_raw(alpha, beta), self.y_raw(alpha, beta)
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


class UdpSender:
    """Emit one v1 frame per optical observation without crashing the node.

    The message is duck-typed (`header.stamp.sec/nanosec`, `valid`, `status`,
    `q_alpha`, `q_beta`) so this module stays importable without ROS.
    """

    def __init__(self, mapping, host, port, max_age_ns=50_000_000):
        self.mapping = mapping
        self.address = (host, port)
        self.max_age_ns = max_age_ns
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.frame_id = 0
        self.last_capture = 0
        self.sent = self.errors = self.stale = self.lost = 0

    def send(self, msg, sim_now_ns):
        valid = bool(msg.valid and msg.status == VALID_STATUS
                     and math.isfinite(msg.q_alpha) and math.isfinite(msg.q_beta))
        sample_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        mono_now = time.monotonic_ns()
        try:
            capture, result, stale = translate_capture(
                sample_ns, sim_now_ns, mono_now, self.last_capture, self.max_age_ns)
            if stale:
                valid = False
                self.stale += 1
            if not valid:
                self.lost += 1
            packet = self.mapping.encode(
                msg.q_alpha, msg.q_beta, valid, self.frame_id, capture, result)
        except (ValueError, OverflowError):
            self.errors += 1
            return
        self.last_capture = capture
        self.frame_id = (self.frame_id + 1) & 0xFFFFFFFF
        try:
            self.sock.sendto(packet, self.address)
            self.sent += 1
        except OSError:
            self.errors += 1

    def close(self):
        self.sock.close()
