#!/usr/bin/env python3
"""Read-only live Foxglove/CDR compatibility probe for the existing plotting topics.
Wire layout: https://github.com/foxglove/ws-protocol/blob/main/docs/spec.md
"""
import argparse
import base64
import hashlib
import json
import math
import os
import socket
import struct
import time

TRUTH_TOPICS = tuple(f'/sim/truth/{name}/state'
                     for name in ('x500_0', 'target_point', 'target_drone'))
IMU_TOPIC = '/fmu/out/sensor_combined'
SEEKER_TOPIC = '/seeker/observation'


GUIDANCE_TOPICS = ('/sim/guidance/status', '/sim/guidance/los_ned',
                   '/sim/evaluation/target_point/relative_position')


def required_topics(expect_seeker=False, expect_guidance=False):
    return (*TRUTH_TOPICS, IMU_TOPIC, *((SEEKER_TOPIC,) if expect_seeker or expect_guidance else ()),
            *(GUIDANCE_TOPICS if expect_guidance else ()))


class WebSocket:
    def __init__(self, host, port, deadline):
        self.deadline = deadline
        self.connection = socket.create_connection((host, port), timeout=min(5, self.remaining()))
        try:
            key = base64.b64encode(os.urandom(16)).decode()
            self.connection.sendall((f'GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n'
                f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n'
                'Sec-WebSocket-Protocol: foxglove.sdk.v1, foxglove.websocket.v1\r\n\r\n').encode())
            header = bytearray()
            while not header.endswith(b'\r\n\r\n'):
                header.extend(self.exact(1))
                if len(header) > 65536:
                    raise RuntimeError('Oversized Bridge HTTP response')
            lines = header.decode('ascii').split('\r\n')
            if b' 101 ' not in header.split(b'\r\n')[0]:
                raise RuntimeError(f'Bridge rejected handshake: {lines[0]}')
            expected = base64.b64encode(hashlib.sha1(
                (key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
            # Header values are case-sensitive, unlike their names.
            original = dict((line.split(':', 1)[0].lower(), line.split(':', 1)[1].strip())
                            for line in lines[1:] if ':' in line)
            if original.get('sec-websocket-accept') != expected:
                raise RuntimeError('Invalid Bridge WebSocket accept key')
            self.fragment_opcode = None
            self.fragments = bytearray()
        except BaseException:
            self.connection.close()
            raise

    def remaining(self):
        remaining = self.deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('Bridge read deadline reached')
        return remaining

    def exact(self, size):
        data = bytearray()
        while len(data) < size:
            self.connection.settimeout(self.remaining())
            chunk = self.connection.recv(size - len(data))
            if not chunk:
                raise EOFError('Bridge closed connection')
            data.extend(chunk)
        return bytes(data)

    def send(self, opcode, data):
        mask = os.urandom(4)
        size = len(data)
        header = bytes([0x80 | opcode])
        if size < 126:
            header += bytes([0x80 | size])
        elif size < 65536:
            header += bytes([0x80 | 126]) + struct.pack('!H', size)
        else:
            header += bytes([0x80 | 127]) + struct.pack('!Q', size)
        self.connection.settimeout(self.remaining())
        self.connection.sendall(header + mask + bytes(x ^ mask[i % 4] for i, x in enumerate(data)))

    def receive(self):
        while True:
            header = self.exact(2)
            final, opcode, size = bool(header[0] & 128), header[0] & 15, header[1] & 127
            if header[1] & 128:
                raise RuntimeError('Unexpected masked server frame')
            if size == 126:
                size = struct.unpack('!H', self.exact(2))[0]
            elif size == 127:
                size = struct.unpack('!Q', self.exact(8))[0]
            if len(self.fragments) + size > 32 * 1024 * 1024:
                raise RuntimeError('Oversized Bridge WebSocket message')
            payload = self.exact(size)
            if opcode == 8:
                raise EOFError('Bridge sent a close frame')
            if opcode == 9:
                self.send(10, payload)
                continue
            if opcode == 10:
                continue
            if opcode in (1, 2):
                if self.fragment_opcode is not None:
                    raise RuntimeError('Invalid fragmented Bridge message')
                self.fragment_opcode = opcode
            elif opcode != 0 or self.fragment_opcode is None:
                raise RuntimeError(f'Unexpected WebSocket opcode {opcode}')
            self.fragments.extend(payload)
            if final:
                result = self.fragment_opcode, bytes(self.fragments)
                self.fragment_opcode = None
                self.fragments.clear()
                return result


def probe_streams(host='localhost', port=8765, duration=12, expect_seeker=False,
                  *, min_messages=100, expect_guidance=False):
    from rclpy.serialization import deserialize_message
    from simulation_interfaces.msg import EntityState
    from px4_msgs.msg import SensorCombined
    if expect_seeker or expect_guidance:
        from bearing_only_guidance_msgs.msg import BearingObservation
    if expect_guidance:
        from bearing_only_guidance_msgs.msg import GuidanceStatus
        from geometry_msgs.msg import Vector3Stamped

    names = required_topics(expect_seeker, expect_guidance)
    result = {'ok': False, 'host': host, 'port': port, 'duration': duration,
              'topics': list(names), 'counts': dict.fromkeys(names, 0),
              'shared_truth_timestamps': 0}
    stamps = {name: set() for name in TRUTH_TOPICS}
    channels = {}
    ws = None
    try:
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError('duration must be finite and positive')
        deadline = time.monotonic() + duration
        ws = WebSocket(host, port, deadline)
        while time.monotonic() < deadline:
            try:
                opcode, payload = ws.receive()
            except TimeoutError:
                break
            if opcode == 1:
                msg = json.loads(payload)
                if msg.get('op') == 'advertise':
                    subscriptions = []
                    for channel in msg['channels']:
                        if channel['topic'] not in names:
                            continue
                        if channel['encoding'] != 'cdr':
                            raise RuntimeError(f"Unexpected encoding for {channel['topic']}")
                        sid = channel['id']
                        if sid not in channels:
                            channels[sid] = channel['topic']
                            subscriptions.append({'id': sid, 'channelId': sid})
                    if subscriptions:
                        ws.send(1, json.dumps({'op': 'subscribe', 'subscriptions': subscriptions}).encode())
                elif msg.get('op') == 'status' and msg.get('level') == 2:
                    raise RuntimeError(f'Bridge reported error: {msg}')
            elif payload and payload[0] == 1:
                if len(payload) < 13:
                    raise RuntimeError('Truncated Bridge message data')
                sid = struct.unpack('<I', payload[1:5])[0]
                name = channels[sid]
                kind = (EntityState if name in stamps else
                        SensorCombined if name == IMU_TOPIC else
                        BearingObservation if name == SEEKER_TOPIC else
                        GuidanceStatus if name == '/sim/guidance/status' else Vector3Stamped)
                msg = deserialize_message(payload[13:], kind)
                result['counts'][name] += 1
                if name in stamps:
                    expected_frame = ('gazebo_ekf_initial_ned' if name == TRUTH_TOPICS[0]
                                      else 'gazebo_world_ned')
                    if msg.header.frame_id != expected_frame:
                        raise RuntimeError(f'Wrong truth frame on {name}')
                    values = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z,
                              msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)
                    if not all(math.isfinite(x) for x in values):
                        raise RuntimeError(f'Non-finite plotting state on {name}')
                    stamps[name].add((msg.header.stamp.sec, msg.header.stamp.nanosec))
                elif name == SEEKER_TOPIC:
                    if (not msg.valid or msg.status != BearingObservation.VALID or
                            not all(math.isfinite(v) for v in (msg.q_beta, msg.q_alpha))):
                        raise RuntimeError('Ideal seeker did not produce valid finite angles')
                elif name in GUIDANCE_TOPICS[1:]:
                    values = (msg.vector.x, msg.vector.y, msg.vector.z)
                    if not all(math.isfinite(v) for v in values):
                        raise RuntimeError('Non-finite guidance monitoring vector')
                    if name == '/sim/guidance/los_ned' and abs(math.hypot(*values)-1) > 1e-6:
                        raise RuntimeError('Guidance LOS is not unit length')
        result['shared_truth_timestamps'] = len(set.intersection(*stamps.values()))
        missing = [name for name, count in result['counts'].items() if count < min_messages]
        if missing:
            raise RuntimeError(f'Insufficient messages (minimum {min_messages}): {", ".join(missing)}')
        if result['shared_truth_timestamps'] < min_messages:
            raise RuntimeError('Insufficient shared truth timestamps')
        result['ok'] = True
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        if ws is not None:
            ws.connection.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--duration', type=float, default=12)
    parser.add_argument('--expect-seeker', action='store_true')
    parser.add_argument('--expect-guidance', action='store_true')
    args = parser.parse_args()
    result = probe_streams(args.host, args.port, args.duration, args.expect_seeker,
                           expect_guidance=args.expect_guidance)
    print(json.dumps(result, indent=2))
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
