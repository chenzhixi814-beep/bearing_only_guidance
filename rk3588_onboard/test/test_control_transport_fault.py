"""Exercise pending control frames in the production loop using PTYs."""
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import errno
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
from tempfile import mkdtemp
import time
import tty

from test_telemetry import BASE, EXTRA, frame, packets


def check(executable, shim, config, parent, mode):
    master, slave = pty.openpty()
    tty.setraw(slave)
    session = parent / mode
    console_path = parent / f'{mode}.console.log'
    with console_path.open('w') as console:
        child = subprocess.Popen(
            [executable, 'control', str(config), os.ttyname(slave), '25',
             '460800', str(session), '--sample-verified', '--no-vision', '--enable-control-tx'],
            stdout=console, stderr=subprocess.PIPE,
            env=dict(os.environ, LD_PRELOAD=shim, ONBOARD_TEST_FAULT=mode),
        )
    start = time.monotonic()
    next_sample = start + 0.1
    buffer = b''
    interval = 10_000
    try:
        while child.poll() is None:
            now = time.monotonic()
            assert now - start < 32, mode
            if now >= next_sample:
                os.write(master, frame(0, struct.pack('<IBBBBB', 3 << 16, 2, 12, 1, 3, 3)))
                odometry = bytearray(233)
                struct.pack_into('<Q3f4f', odometry, 0,
                                 (time.monotonic_ns() + 990_000_000) // 1000,
                                 4, 5, -3, 1, 0, 0, 0)
                odometry[228:230] = bytes([1, 1])
                os.write(master, frame(331, odometry))
                next_sample = now + 0.01
            if select.select([master], [], [], 0.002)[0]:
                messages, buffer = packets(buffer + os.read(master, 8192))
                for msgid, payload in messages:
                    if msgid == 111:
                        tc, ts = struct.unpack_from('<qq', payload)
                        if tc == 0:
                            reply = struct.pack('<qqBB', time.monotonic_ns() + 1_000_000_000,
                                                ts, 1, 191)
                            os.write(master, frame(111, reply))
                    elif msgid == 76:
                        fields = struct.unpack('<7fHBBB', payload.ljust(33, b'\0'))
                        command = fields[7]
                        if command == 511:
                            interval = int(fields[1])
                        os.write(master, frame(77, struct.pack('<HBBiBB', command, 0, 0, 0, 1, 191)))
                        if command == 510:
                            os.write(master, frame(244, struct.pack('<iH', interval, 331)))
        _, errors = child.communicate(timeout=3)
        assert child.returncode == (0 if mode == 'shutdown' else 1), (mode, errors)
        rows = [json.loads(line) for line in (session / 'control.jsonl').read_text().splitlines()]
        candidates = Counter(row['tx_id'] for row in rows
                             if row['type'] == 'control_cycle' and 'tx_id' in row)
        terminals = Counter(row['tx_id'] for row in rows
                            if row['type'] in ('control_candidate', 'control_write'))
        assert candidates == terminals and all(count == 1 for count in terminals.values()), mode
        writes = [row for row in rows if row['type'] == 'control_write']
        assert rows[-1]['type'] == 'control_stop' and rows[-1]['log_dropped'] == 0
        periodic, final = console_path.read_text().split('\nCONTROL_RESULT ')
        assert 'OFFBOARD  frame=position' not in periodic
        if mode != 'shutdown':
            assert 'OFFBOARD  frame=none' in final
            assert 'OFFBOARD  frame=position' not in final
        if mode == 'link_error':
            assert not writes and rows[-1]['write_errors'] == 1
            return

        written, = writes
        expected = {
            'first_error': ('error', 'first_write_error', 0, errno.EIO),
            'before_write': ('error', 'disconnect_before_write', 0, errno.EIO),
            'partial': ('partial', 'partial_then_disconnect', 5, errno.EIO),
            'shutdown': ('complete', 'complete', 65, None),
        }
        actual = tuple(written[key] for key in ('result', 'reason', 'bytes_accepted', 'err'))
        assert actual == expected[mode], written
        assert written['msgid'] == 84 and written['frame_bytes'] == 65
        assert len(bytes.fromhex(written['payload_hex'])) == 53
        assert written['post_write'] == ('rejected_stopping' if mode == 'shutdown' else None)
        assert not any(row['type'] == 'control_sent' for row in rows)
        assert rows[-1]['serial_total'] == (1 if mode == 'shutdown' else 0)
        if mode == 'shutdown':
            assert f"OFFBOARD  frame=position msgid=84 tx_id={written['tx_id']} " in final
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=5)
        os.close(master)
        os.close(slave)


if __name__ == '__main__':
    executable, shim = sys.argv[1:]
    EXTRA.update({331: 91, 82: 49, 84: 143})
    logs = BASE.parent / 'artifacts' / 'logs'
    logs.mkdir(parents=True, exist_ok=True)
    parent = Path(mkdtemp(prefix='control-transport-fault-', dir=logs))
    resolved = json.loads((BASE / '../../bearing_only_guidance_core/test/fixtures/resolved.json').read_text())
    resolved['guidance']['methods']['pn']['truth'] = False
    resolved['guidance']['allow_unobserved_hold'] = True
    config = parent / 'resolved.json'
    config.write_text(json.dumps(resolved))
    print(f'Evidence: {parent}', flush=True)
    modes = ('link_error', 'first_error', 'before_write', 'partial', 'shutdown')
    with ThreadPoolExecutor(max_workers=len(modes)) as pool:
        for future in [pool.submit(check, executable, shim, config, parent, mode) for mode in modes]:
            future.result()
