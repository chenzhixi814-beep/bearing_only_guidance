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
