"""Verify that the interactive relay filters only the displayed stream."""

import os
from pathlib import Path
import select
import subprocess
import sys
import time

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from px4_terminal import ConsoleFilter, _GAZEBO_WORDMARK, filter_line


PARAMETER = b'  SYS_AUTOSTART: curr: 0 -> new: 22000'
WRITER = b'INFO  [uxrce_dds_client] successfully created imu data writer, topic id: 14'
STARTED = b'INFO  [px4] Startup script returned successfully'
GAZEBO_START = b'INFO  [init] Starting gazebo with world: /worlds/default.sdf\n'


@pytest.mark.parametrize('line', [
    PARAMETER, WRITER,
    b'Warning [Utils.cc:132] [/pose]: XML Element[x], child of element[pose], not defined in SDF. Copying[x]',
    b'libEGL warning: egl: failed to create dri2 screen',
    b'pci id for fd 116: 10de:2b87, driver (null)',
    b'INFO  [init] Waiting for Gazebo world...',
])
def test_known_noise(line):
    assert not filter_line(b'\x1b[1;33m' + line + b'\x1b[0m', startup=True)


@pytest.mark.parametrize('line', [
    b'WARN  [health_and_arming_checks] Preflight Fail: No connection to the GCS',
    b'ERROR [uxrce_dds_client] failed to create imu data writer, topic id: 14',
    b'CRITICAL [logger] write failed',
    b'FATAL [init] world missing',
    b'Warning [Utils.cc:132] SDF root link could not be loaded',
    b'libEGL warning: failed to authenticate DRM device',
    b'INFO  [commander] Armed by external command',
])
def test_preserve_other_messages(line):
    assert filter_line(line, startup=True)


def test_split_lines_crlf_and_startup_boundary():
    console = ConsoleFilter()
    assert console.feed(PARAMETER[:19]) == b''
    assert console.feed(PARAMETER[19:] + b'\r') == b''
    assert console.feed(b'\n\n' + WRITER + b'\n\nwarming up\r') == b'\nwarming up\r'
    assert console.feed(b'\n' + STARTED + b'\n') == b'\n' + STARTED + b'\n'
    assert console.feed(PARAMETER + b'\n' + WRITER + b'\n') == PARAMETER + b'\n'


def test_partial_continuation_preserves_original_bytes():
    console = ConsoleFilter()
    assert console.feed(b'pxh> ') == b''
    assert console.flush_partial() == b'pxh> '
    assert console.feed(PARAMETER) == PARAMETER
    assert console.feed(b'\n' + PARAMETER + b'\n') == b'\n'
    color = b'\x1b[33mWARN  [demo] warning\x1b[0m'
    assert console.feed(color + b'\n') == color + b'\n'


def test_idle_ansi_prefix_does_not_exempt_next_line():
    console = ConsoleFilter()
    reset = b'\x1b[0m'
    assert console.feed(reset) == b''
    assert console.flush_partial() == reset
    assert console.feed(PARAMETER + b'\n') == b''


def test_px4_firmware_banner_is_preserved():
    banner = (
        b'______  __   __    ___ \n'
        rb'| ___ \ \ \ / /   /   |' b'\n'
        rb'| |_/ /  \ V /   / /| |' b'\n'
        rb'|  __/   /   \  / /_| |' b'\n'
        rb'| |     / /^\ \ \___  |' b'\n'
        rb'\_|     \/   \/     |_/' b'\n'
    )
    assert ConsoleFilter().feed(banner) == banner


def test_pty_prompt_and_raw_log(tmp_path):
    raw_log = tmp_path / 'px4_console.log'
    release = tmp_path / 'finish'
    warning = b'\x1b[33mWARN  [demo] retained\x1b[0m\n'
    first = b'\x1b[0m' + WRITER + b'\x1b[0m\r\n' + GAZEBO_START + warning + b'pxh> '
    last = b'\xfffinal output'
    child = f'''
import os, pathlib, time
os.write(1, {first!r})
deadline = time.monotonic() + 4
while not pathlib.Path({str(release)!r}).exists() and time.monotonic() < deadline:
    time.sleep(.01)
os.write(2, {last!r})
'''
    with subprocess.Popen(
        [sys.executable, str(SCRIPTS / 'px4_terminal.py'), sys.executable, '-c', child],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        env=dict(os.environ, PX4_RAW_LOG=str(raw_log)), start_new_session=True,
    ) as process:
        output = b''
        try:
            deadline = time.monotonic() + 3
            while b'pxh> ' not in output and time.monotonic() < deadline:
                ready, _, _ = select.select([process.stdout], [], [], .1)
                if ready:
                    block = os.read(process.stdout.fileno(), 4096)
                    if not block:
                        break
                    output += block
            assert output == _GAZEBO_WORDMARK + b'\n' + GAZEBO_START + warning + b'pxh> '
        finally:
            release.touch()
        tail, errors = process.communicate(timeout=6)
        assert process.returncode == 0, errors
    assert tail == last
    assert raw_log.read_bytes() == first + last
