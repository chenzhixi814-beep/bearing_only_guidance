"""Exercise the terminal control entry point with an unarmed PTY and loopback UDP."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import os
from pathlib import Path
import pty
import re
import select
import signal
import socket
import struct
import subprocess
import sys
import termios
from tempfile import TemporaryDirectory
import time

from test_telemetry import EXTRA, frame, heartbeat, packets

EXTRA.update({331: 91, 82: 49, 84: 143})
EXE = Path(sys.argv[1]).resolve()
CONFIG = Path(__file__).resolve().parents[1] / 'config'
CORE = CONFIG / 'flight-control.json'
BOARD_CONFIG = Path('/root/rk3588_onboard/configs')
DEFAULTS = '--defaults-with-bwrap' in sys.argv[2:]


def board_defaults(core=None, vision=None):
    # The host's /root is untouched. Expose only these fixtures in the sandbox.
    command = ['bwrap', '--ro-bind', '/', '/', '--dev-bind', '/dev', '/dev',
               '--proc', '/proc', '--tmpfs', '/root']
    for name, path in [('flight-control.json', core), ('flight-vision.json', vision)]:
        if path is not None:
            command += ['--ro-bind', path, BOARD_CONFIG / name]
    return command + ['--', EXE]


def vision_config(path, port):
    config = json.loads((CONFIG / 'flight-vision.json').read_text())
    config['port'] = port
    path.write_text(json.dumps(config))


def standby_packet(id):
    now = time.monotonic_ns()
    packet = bytearray(struct.pack('<2sBBBBhhIQQBB', b'\xee\x16', 4, 0, 1, 0,
                                   0, 0, id, now - 60_000_000, now, 14, 0))
    packet[-1] = sum(packet[:-1]) & 255
    return packet


def invalid_startup(base):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as occupied:
        occupied.bind(('127.0.0.1', 0))
        config = base / 'occupied.json'
        vision_config(config, occupied.getsockname()[1])
        missing = base / 'missing.json'
        invalid = base / 'invalid.json'
        invalid.write_text('{"port":0}')
        session = base / 'must-not-be-created'
        command = [EXE, 'control', '/dev/does-not-exist', '30', '460800']
        for args, reason, code in [
            (['--enable-control-tx', '--config', CORE, '--no-vision'], 'serial_open_error', 1),
            ([session, '--config', missing], 'invalid_control_config', 2),
            ([session, '--config', invalid], 'invalid_control_config', 2),
            ([session, '--config', CORE, '--vision-config', missing], 'invalid_vision_config', 2),
            ([session, '--config', CORE, '--vision-config', invalid], 'invalid_vision_config', 2),
            ([session, '--config', CORE, '--vision-config', config], 'vision_open_error', 1),
            ([session, '--config', CORE, '--vision-config', config, '--no-vision'], 'invalid_arguments', 2),
            (['--config', CORE, '--no-vision'], 'serial_open_error', 1),
        ]:
            result = subprocess.run(command + args, capture_output=True, text=True, timeout=3)
            assert result.returncode == code, result
            assert f'CONTROL_RESULT status=FAIL reason={reason}' in result.stdout, result
            assert not session.exists()
    help_text = subprocess.check_output([EXE, 'control', '--help'], text=True)
    assert str(BOARD_CONFIG / 'flight-control.json') in help_text
    assert str(BOARD_CONFIG / 'flight-vision.json') in help_text
    assert '<seconds|continuous>' in help_text
    for entry, duration in [('control', '0'), ('control', '3601'), ('mavlink', 'continuous')]:
        result = subprocess.run([EXE, entry, '/dev/does-not-exist', duration, '460800'],
                                capture_output=True, text=True, timeout=3)
        assert result.returncode == 2 and 'reason=invalid_arguments' in result.stdout + result.stderr
    if DEFAULTS:
        for core, reason in [(None, 'invalid_control_config'),
                             (CORE, 'invalid_vision_config')]:
            command = board_defaults(core) + ['control', '/dev/does-not-exist',
                                               '30', '460800']
            result = subprocess.run(command, capture_output=True, text=True, timeout=3)
            assert result.returncode == 2, result
            assert f'CONTROL_RESULT status=FAIL reason={reason}' in result.stdout, result


def run(base, case):
    base.mkdir()
    session = base / 'session'
    blocked = case in ('blocked', 'send_blocked')
    save = case in ('blocked', 'vision_loss')
    send = case in ('send', 'send_blocked')
    vision = send or case in ('standby', 'vision_loss')
    config = base / 'vision.json'
    m, s = pty.openpty()
    before = termios.tcgetattr(s)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
        reservation.bind(('127.0.0.1', 0))
        address = reservation.getsockname()
        vision_config(config, address[1])

    duration = {'send': '21', 'continuous': 'continuous'}.get(case, '18')
    command = [EXE, 'control', os.ttyname(s), duration, '460800']
    if save:
        command.append(session)
    command.append('--odometry-hz=100')
    if send:
        command.append('--enable-control-tx')
    if DEFAULTS:
        command = board_defaults(CORE, config) + command[1:]
    else:
        command += ['--config', CORE]
        command += ['--vision-config', config] if vision else ['--no-vision']
    read_pipe = write_pipe = None
    if blocked:
        read_pipe, write_pipe = os.pipe()
        capacity = fcntl.fcntl(write_pipe, fcntl.F_GETPIPE_SZ)
        assert os.write(write_pipe, b'x' * capacity) == capacity

    with (base / 'console.log').open('w') as console:
        child = subprocess.Popen(command, stdout=write_pipe if blocked else console,
                                 stderr=subprocess.PIPE)
        start = time.monotonic()
        next_input = start + .08
        current_interval = 50000
        interval_changes = []
        parsed = b''
        id = 0
        interrupted = False
        positions = []
        try:
            while child.poll() is None:
                now = time.monotonic()
                elapsed = now - start
                assert elapsed < 26, (case, 'runtime or cleanup stalled')
                if case == 'interrupt' and elapsed >= 16 and not interrupted:
                    child.send_signal(signal.SIGINT)
                    interrupted = True
                if case == 'continuous' and elapsed >= 19 and not interrupted:
                    child.send_signal(signal.SIGTERM)
                    interrupted = True
                if now >= next_input:
                    id += 1
                    os.write(m, heartbeat())
                    if case not in ('odometry_loss', 'send') or elapsed < 16:
                        payload = bytearray(233)
                        struct.pack_into('<Q', payload, 0,
                                         (time.monotonic_ns() + 990_000_000) // 1000)
                        if send:
                            struct.pack_into('<3f', payload, 8, 1.25, -2.5, -3.75)
                        struct.pack_into('<4f', payload, 20, 1, 0, 0, 0)
                        payload[228:230] = bytes([1, 1])
                        os.write(m, frame(331, payload))
                    if vision and (case != 'vision_loss' or elapsed < 16):
                        tx.sendto(standby_packet(id), address)
                    next_input = now + .01
                if select.select([m], [], [], .005)[0]:
                    parsed += os.read(m, 8192)
                    messages, parsed = packets(parsed)
                    for mid, payload in messages:
                        assert mid in ((0, 76, 111, 84) if send else (0, 76, 111)), (case, mid)
                        if mid == 84:
                            payload = payload.ljust(53, b'\0')
                            positions.append((*struct.unpack_from('<3f', payload, 4),
                                              struct.unpack_from('<f', payload, 40)[0]))
                        if mid == 111:
                            tc, ts = struct.unpack_from('<qq', payload)
                            if tc == 0:
                                os.write(m, frame(111, struct.pack(
                                    '<qqBB', time.monotonic_ns() + 1_000_000_000, ts, 1, 191)))
                        if mid == 76:
                            values = struct.unpack('<7fHBBB', payload.ljust(33, b'\0'))
                            cmd = values[7]
                            assert values[0] == 331 and cmd in (510, 511)
                            if cmd == 511:
                                current_interval = int(values[1])
                                interval_changes.append(current_interval)
                            os.write(m, frame(77, struct.pack('<HBBiBB', cmd, 0, 0, 0, 1, 191)))
                            if cmd == 510:
                                os.write(m, frame(244, struct.pack('<iH', current_interval, 331)))
            _, err = child.communicate(timeout=2)
            expected = {
                'standby': (0, 'PASS', 'none'),
                'blocked': (0, 'PASS', 'none'),
                'vision_loss': (1, 'FAIL', 'vision_stale'),
                'odometry_loss': (1, 'FAIL', 'odometry_stale'),
                'interrupt': (1, 'INCOMPLETE', 'interrupted'),
                'continuous': (1, 'INCOMPLETE', 'interrupted'),
                'send': (0, 'COMPLETE', 'none'),
                'send_blocked': (0, 'COMPLETE', 'none'),
            }
            code, status, reason = expected[case]
            assert child.returncode == code, (case, child.returncode, err,
                                              (base / 'console.log').read_text())
            assert interval_changes == [10000, 50000]
            assert termios.tcgetattr(s) == before
            if send:
                assert positions and positions[-1] == (1.25, -2.5, -3.75, 0.)
            if blocked:
                assert os.get_blocking(write_pipe)
            if not blocked:
                output = (base / 'console.log').read_text()
                core_path = BOARD_CONFIG / 'flight-control.json' if DEFAULTS else CORE
                assert f'config="{core_path}"' in output
                if DEFAULTS:
                    vision_path = BOARD_CONFIG / 'flight-vision.json'
                else:
                    vision_path = config if vision else 'disabled'
                assert f'vision_config="{vision_path}"' in output
                assert 'mode=standby heartbeat=fresh' in output
                assert '\n  TIMESYNC  sync=valid\n  ODOMETRY  odometry=fresh ' in output
                assert '\n\nCONTROL cycle=' in output
                if send:
                    periodic, final = output.split('\nCONTROL_RESULT ')
                    samples = list(re.finditer(
                        r'^  OFFBOARD  frame=position msgid=84 tx_id=\d+ age_ms=\S+\n'
                        r' {12}xyz_ned_m=\[([^]]+)\]\n {12}yaw_rad=(\S+)$',
                        output, re.MULTILINE))
                    assert len(samples) >= 2, output
                    last_summary = periodic[periodic.rindex('CONTROL cycle='):]
                    assert 'OFFBOARD  frame=none' in last_summary, last_summary
                    assert 'OFFBOARD  frame=position msgid=84' in final
                    for sample in samples:
                        values = (*map(float, sample[1].split(',')), float(sample[2]))
                        assert values in positions
                else:
                    assert '\n  DECISION  tx_block_reason=tx_disabled' in output
                    assert '\n  SERIAL    control_tx_frames=0 ' in output
                    assert 'OFFBOARD  frame=none' in output
                    assert 'OFFBOARD  frame=position' not in output
                    assert 'OFFBOARD  frame=attitude' not in output
                assert '\n            write_errors=' in output
                assert (f'CONTROL_RESULT status={status} reason={reason} exit={code} '
                        'restore=CONFIRMED') in output
                if vision:
                    assert '\n            target_valid=0 observation=waiting' in output
            if save:
                snapshot = json.loads((session / 'control.resolved.json').read_text())['board_runtime']
                assert snapshot['config_path'] == str(CORE)
                assert snapshot['vision_config_path'] == (str(config) if vision else None)
                rows = [json.loads(row) for row in (session / 'control.jsonl').read_text().splitlines()]
                stop = rows[-1]
                assert stop['result'] == code and stop['reason'] == reason and not stop['log_dropped']
                assert stop['control_tx_frames'] == 0 and stop['restore'] == 'CONFIRMED'
                assert stop['cycle_id'] == sum(row['type'] == 'control_cycle' for row in rows)
                if not blocked:
                    for key, value in [('cycles', stop['cycle_id']),
                                       ('serial_tx_frames', stop['serial_tx_frames'])]:
                        assert f'{key}={value}' in output.split('\nCONTROL_RESULT ')[-1].split()
                else:
                    assert stop['cycle_id'] >= 850, stop
            else:
                assert set(base.iterdir()) == {base / 'console.log', config}
        finally:
            if child.poll() is None:
                child.kill()
                child.wait()
            tx.close()
            os.close(m)
            os.close(s)
            if blocked:
                os.close(write_pipe)
                os.close(read_pipe)
    print('PASS', case, flush=True)


with TemporaryDirectory(prefix='control-diagnostic-') as directory:
    base = Path(directory)
    invalid_startup(base)
    if DEFAULTS:
        run(base / 'standby-defaults', 'standby')
    else:
        cases = ['standby', 'blocked', 'vision_loss', 'odometry_loss', 'interrupt', 'continuous',
                 'send', 'send_blocked']
        with ThreadPoolExecutor() as executor:
            results = [executor.submit(run, base / case, case) for case in cases]
            for result in results:
                result.result()
