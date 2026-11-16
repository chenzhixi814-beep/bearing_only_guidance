"""Dependency-free PTY integration tests; no flight hardware accessed."""
import csv
import math
import os
import pty
import select
import signal
import struct
import subprocess
import termios
import time
from pathlib import Path

BASE = Path(__file__).resolve().parent
EXE = BASE / '../artifacts/build/runtime/onboard_runtime'
EXTRA = {0: 50, 1: 124, 31: 246, 32: 185, 77: 143, 244: 95, 245: 130, 76: 152, 111: 34}


def crc(data):
    c = 65535
    for b in data:
        t = b ^ (c & 255)
        t ^= (t << 4) & 255
        c = ((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 65535
    return c


seq = 0

def frame(mid, payload, version=2, sys=1, comp=1):
    global seq
    seq = (seq + 1) % 256
    if version == 1:
        head = bytes([len(payload), seq, sys, comp, mid])
    else:
        head = bytes([len(payload), 0, 0, seq, sys, comp]) + mid.to_bytes(3, 'little')
    return bytes([254 if version == 1 else 253]) + head + payload + struct.pack('<H', crc(head + payload + bytes([EXTRA[mid]])))


def heartbeat(sys=1, comp=1, autopilot=12, kind=2, armed=0):
    return frame(0, struct.pack('<IBBBBB', 0, kind, autopilot, armed, 3, 3), sys=sys, comp=comp)


def packets(buf):
    result = []
    while len(buf) >= 12:
        assert buf[0] in (253, 254), buf
        h = 10 if buf[0] == 253 else 6
        size = h + buf[1] + 2
        if len(buf) < size:
            break
        mid = int.from_bytes(buf[7:10], 'little') if h == 10 else buf[5]
        payload = buf[h:size-2]
        assert crc(buf[1:size-2] + bytes([EXTRA[mid]])) == int.from_bytes(buf[size-2:size], 'little')
        result.append((mid, payload))
        buf = buf[size:]
    return result, buf


def scenario(parent, name, stop_signal=None, no_px4=False, query_only=False):
    m, s = pty.openpty()
    before = termios.tcgetattr(s)
    directory = parent / name
    duration = 2 if no_px4 else 25
    p = subprocess.Popen([str(EXE), "mavlink", 'telemetry-readback' if query_only else 'telemetry', os.ttyname(s), str(duration), '57600', str(directory)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    began = time.monotonic()
    next_rx = began + .15
    buf = b''
    commands = []
    restored = []
    sync_tokens = set()
    sync_replies = 0
    bad = bytearray(heartbeat()); bad[-1] ^= 1
    time.sleep(.1)
    os.write(m, bad)
    hb_sent = False
    signalled = False
    while p.poll() is None:
        now = time.monotonic()
        if now >= next_rx:
            # A forwarded armed QGC heartbeat must never abort or identify PX4.
            os.write(m, heartbeat(255, 190, 8, 6, 128))
            if not no_px4:
                h = heartbeat()
                os.write(m, h[:5]); time.sleep(.005); os.write(m, h[5:])
                hb_sent = True
                os.write(m, frame(31, struct.pack('<I7f', 1234, 1, 0, 0, 0, .1, .2, .3), version=1))
                os.write(m, frame(31, struct.pack('<I7f', 1235, math.nan, 0, 0, 0, 0, 0, 0), sys=2))
                os.write(m, frame(31, struct.pack('<I7f', 1236, math.nan, 0, 0, 0, 0, 0, 0)))
                os.write(m, frame(32, struct.pack('<I6f', 5678, 1, 2, -3, .4, .5, -.6)))
                os.write(m, frame(245, bytes([0, 1])))
                os.write(m, frame(1, struct.pack('<IIIHHhHHHHHHb', 7, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
            if not no_px4 and not query_only and now-began>11:
                token=time.monotonic_ns();sync_tokens.add(token)
                os.write(m,frame(111,struct.pack('<qqBB',0,token,1,191)))
            next_rx = now + .5
        if select.select([m], [], [], .02)[0]:
            buf += os.read(m, 4096)
            parsed, buf = packets(buf)
            for mid, payload in parsed:
                assert hb_sent, 'TX without PX4 identity'
                assert mid in (0, 76, 111), mid
                if mid == 111:
                    tc1,ts1=struct.unpack_from('<qq',payload)
                    if tc1==0:
                        os.write(m,frame(111,struct.pack('<qqBB',ts1+1000000000,ts1,1,191)))
                    else:
                        assert ts1 in sync_tokens and tc1>0
                        sync_replies+=1
                    continue
                if mid == 0:
                    continue
                vals = struct.unpack('<7fHBBB', payload.ljust(33, b'\0'))
                cmd, target_sys, target_comp = vals[7:10]
                msgid, interval = int(vals[0]), int(vals[1])
                assert cmd in (510, 511) and target_sys == target_comp == 1
                commands.append((cmd, msgid, interval))
                assert now - began >= 9.9, 'business request before passive window'
                if cmd == 510:
                    # id32 denied, id245 times out, id31 accepted, id1 disabled baseline.
                    if msgid == 245:
                        continue
                    ack = 2 if msgid == 32 else 0
                    os.write(m, frame(77, struct.pack('<HBBiBB', cmd, ack, 0, 0, 1, 191)))
                    if ack == 0:
                        original = 500000 if msgid == 31 else -1
                        os.write(m, frame(244, struct.pack('<iH', original, msgid)))
                else:
                    if interval in (500000, -1):
                        restored.append((msgid, interval))
                    # Simulate accepted SET lost ACK: it still requires restoration.
                    if msgid == 1 and interval == 1000000:
                        continue
                    # A foreign ACK must not advance state.
                    os.write(m, frame(77, struct.pack('<HBBiBB', cmd, 2, 0, 0, 1, 191), sys=2))
                    os.write(m, frame(77, struct.pack('<HBBiBB', cmd, 0, 0, 0, 1, 191)))
        if stop_signal and now-began > 22 and not signalled:
            p.send_signal(stop_signal); signalled = True
        assert now-began < 43, 'probe failed to terminate'
    out, err = p.communicate(timeout=2)
    assert p.returncode == (3 if no_px4 else 0), (out, err)
    assert termios.tcgetattr(s) == before
    # Exclusive flag cleared, device can be opened after process exit.
    reopened = os.open(os.ttyname(s), os.O_RDWR | os.O_NOCTTY); os.close(reopened)
    rows = list(csv.DictReader((directory / 'messages.csv').open()))
    assert rows and (directory / 'rx.bin').stat().st_size > 0
    if not no_px4:
        assert sorted(restored) == ([] if query_only else [(1, -1), (31, 500000)]), restored
        if query_only: assert all(cmd==510 for cmd,_,_ in commands)
        else: assert sync_replies>0, "no TIMESYNC server response"
        assert not any(c == 511 and i in (32, 245) for c, i, _ in commands)
        a = next(r for r in rows if r['msgid'] == '31' and r['px4'] == '1')
        assert a['mavlink_version'] == '1' and a['producer_time_ms'] == '1234' and 'norm=1;' in a['values']
        attitude = dict(v.split('=') for v in a['values'].split(';'))
        assert abs(float(attitude['rollspeed'])-.1)<1e-6
        position = dict(v.split('=') for v in next(r for r in rows if r['msgid']=='32' and r['px4']=='1')['values'].split(';'))
        assert float(position['z']) == -3 and abs(float(position['vz'])+.6)<1e-6
        assert any(r['px4'] == '0' and 'finite=0' in r['values'] for r in rows)
        assert all(r['producer_time_ms'] == '' for r in rows if r['msgid'] in ('0', '1', '245'))
        assert 'ARMED_ABORT' not in (directory / 'events.log').read_text()
    else:
        assert not commands and 'tx_frames=0' in out
    os.close(m); os.close(s)
    print('PASS', name, flush=True)


if __name__ == '__main__':
    # Logs remain under artifacts for reproducible inspection.
    parent = BASE / '../artifacts/logs' / time.strftime('pty-telemetry-%Y%m%dT%H%M%S')
    parent.mkdir(parents=True)
    scenario(parent, 'normal')
    scenario(parent, 'sigint', signal.SIGINT)
    scenario(parent, 'sigterm', signal.SIGTERM)
    scenario(parent, 'no-px4', no_px4=True)
    scenario(parent, 'readback', query_only=True)
    print('Evidence:', parent.resolve())
