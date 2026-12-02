"""Exercise the live probe through a local synthetic WebSocket/CDR server."""
import base64
import hashlib
import json
import socket
import struct
import threading
import time

import pytest
from probe_plotting_streams import (
    IMU_TOPIC, SEEKER_TOPIC, TRUTH_TOPICS, probe_streams, required_topics,
)


def frame(opcode, data, final=True):
    size = len(data)
    header = bytes([(128 if final else 0) | opcode])
    if size < 126:
        header += bytes([size])
    else:
        header += bytes([126]) + struct.pack('!H', size)
    return header + data


@pytest.fixture
def server():
    threads = []
    listeners = []

    def start(mode='data', seeker=False):
        listener = socket.socket()
        listener.bind(('127.0.0.1', 0)); listener.listen(1)
        listener.settimeout(3)
        listeners.append(listener)
        port = listener.getsockname()[1]

        def serve():
            try:
                with listener.accept()[0] as connection:
                    connection.settimeout(3)
                    request = b''
                    while b'\r\n\r\n' not in request:
                        request += connection.recv(4096)
                    if mode == 'stalled_handshake':
                        time.sleep(.4)
                        return
                    key = next(line.split(b':', 1)[1].strip() for line in request.split(b'\r\n')
                               if line.lower().startswith(b'sec-websocket-key:'))
                    accept = base64.b64encode(hashlib.sha1(
                        key + b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
                    header = (b'HTTP/1.1 101 Switching Protocols\r\n'
                              b'Sec-WebSocket-Accept: ' + accept + b'\r\n\r\n')
                    # Deliberately fragment TCP handshake delivery.
                    connection.sendall(header[:12]); connection.sendall(header[12:])
                    if mode == 'closed':
                        return
                    if mode == 'silent':
                        time.sleep(.4)
                        return
                    from rclpy.serialization import serialize_message
                    from simulation_interfaces.msg import EntityState
                    from px4_msgs.msg import SensorCombined
                    from bearing_only_guidance_msgs.msg import BearingObservation
                    topics = required_topics(seeker)
                    advert = json.dumps({'op': 'advertise', 'channels': [
                        {'id': i, 'topic': topic, 'encoding': 'cdr'} for i, topic in enumerate(topics)]}).encode()
                    connection.sendall(frame(1, advert[:10], False) + frame(0, advert[10:]))
                    connection.recv(4096)  # Client's read-only subscriptions.
                    for stamp in range(3):
                        for i, topic in enumerate(topics):
                            if topic in TRUTH_TOPICS:
                                msg = EntityState()
                                msg.header.frame_id = ('gazebo_ekf_initial_ned' if topic == TRUTH_TOPICS[0]
                                                       else 'gazebo_world_ned')
                                msg.header.stamp.nanosec = stamp * 20_000_000
                            elif topic == IMU_TOPIC:
                                msg = SensorCombined()
                            else:
                                msg = BearingObservation(); msg.status = msg.VALID; msg.valid = True
                                msg.q_beta = msg.q_alpha = 0.0
                            payload = bytes([1]) + struct.pack('<IQ', i, 0) + serialize_message(msg)
                            connection.sendall(frame(2, payload))
                    # Let the client's bounded sample window end.
                    time.sleep(.4)
            except (OSError, EOFError):
                pass
        thread = threading.Thread(target=serve, daemon=True)
        thread.start(); threads.append(thread)
        return port

    yield start
    for thread in threads: thread.join(timeout=4)
    for listener in listeners: listener.close()


@pytest.mark.parametrize('seeker', [False, True])
def test_default_and_explicit_seeker_streams(server, seeker):
    result = probe_streams('127.0.0.1', server(seeker=seeker), .3, seeker, min_messages=2)
    assert result['ok'], result
    assert result['shared_truth_timestamps'] == 3
    assert (SEEKER_TOPIC in result['topics']) == seeker


@pytest.mark.parametrize('mode', ['stalled_handshake', 'silent', 'closed'])
def test_bounded_failure_for_bad_or_silent_bridge(server, mode):
    start = time.monotonic()
    result = probe_streams('127.0.0.1', server(mode), .15, min_messages=2)
    assert not result['ok'] and result['error']
    assert time.monotonic() - start < 1


def test_readiness_accepts_split_http_response(server):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
    from session_monitor import bridge_ready
    assert bridge_ready(server('silent'))


def test_integrated_pn_layout():
    from pathlib import Path
    import xml.etree.ElementTree as ET
    root=ET.parse(Path(__file__).resolve().parents[2]/'plotjuggler/IMU_Data_camera_up.pj4.xml')
    assert root.find("tabbed_widget/Tab[@tab_name='guidance_relative_camera']") is not None
    curves={(c.get('topic'),c.get('field')) for c in root.iter('curve')}
    assert ('/sim/guidance/los_rate_ned','azimuth_rate') in curves
    assert ('/sim/guidance/los_rate_ned','elevation_rate') in curves
    assert ('/sim/guidance/status','ready') in curves
    for axis in 'xyz':
        assert ('/sim/guidance/acceleration_setpoint','vector/'+axis) in curves
        assert ('/sim/guidance/los_ned','vector/'+axis) in curves
