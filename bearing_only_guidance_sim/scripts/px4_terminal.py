#!/usr/bin/env python3
"""Connect PX4's real interactive shell to the ROS launch terminal."""

import errno
import sys
import fcntl
import os
import re
import select
import signal
import subprocess
import termios
import tty
import time


RELEASE_TIMEOUT = 25.0
PARTIAL_TIMEOUT = 0.1
MAX_PARTIAL_BYTES = 65536

_ANSI = re.compile(rb'\x1b\[[0-?]*[ -/]*[@-~]')
_END_OF_STARTUP = b'INFO  [px4] Startup script returned successfully'
_GAZEBO_START = b'INFO  [init] Starting gazebo with world: '
_GAZEBO_WORDMARK = rb"""  _____       _       ______   ______    ____      ____
 / ____|     / \     |___  /  |  ____|  |  _ \    / __ \
| |  __     / _ \       / /   | |__     | |_) |  | |  | |
| | |_ |   / /_\ \     / /    |  __|    |  _ <   | |  | |
| |__| |  |  ___  |   / /__   | |____   | |_) |  | |__| |
 \_____/  |_|   |_|  /_____|  |______|  |____/    \____/"""
_WRITER = re.compile(rb'INFO +\[uxrce_dds_client\] successfully created .+ data writer, topic id: \d+')
_STARTUP_NOISE = re.compile(
    rb'px4 starting\.'
    rb'|[A-Z][A-Z0-9_]*: +curr: [-+\d.eE]+ -> new: [-+\d.eE]+'
    rb'|Warning \[Utils\.cc:\d+\] .*: XML Element\[.*\], child of element\[.*\], not defined in SDF\. Copying.*'
    rb'|(?:libEGL warning: )?pci id for fd \d+: [0-9a-fA-F]+:[0-9a-fA-F]+, driver \(null\)'
    rb'|libEGL warning: egl: failed to create dri2 screen'
    rb'|INFO +\[param\] selected parameter (?:default|backup) file .+'
    rb'|INFO +\[dataman\] data manager file .+ size is \d+ bytes'
    rb'|INFO +\[px4\] startup script: /bin/sh .*(?:px4_guidance_startup\.sh|env SYS_AUTOSTART: \d+)'
    rb'|INFO +\[init\] (?:Gazebo simulator [\d.]+|Waiting for Gazebo world\.\.\.'
    rb'|Gazebo model pose: [-+\d.eE ,]+|Starting gz gui)'
    rb'|INFO +\[uxrce_dds_client\] init UDP agent IP:[\d.]+, port:\d+'
    rb'|INFO +\[mavlink\] (?:mode: .+, data rate: \d+ B/s on udp port \d+ remote port \d+'
    rb'|MAVLink only on localhost \(set param MAV_\{i\}_BROADCAST = 1 to enable network\)'
    rb'|partner IP: [\d.]+)'
    rb'|INFO +\[logger\] (?:logger started \(mode=\w+\)|Max log file size: \d+ MiB'
    rb'|Start file log \(type: \w+\)|\[logger\] \./log/\S+|Opened full log file: \./log/\S+)'
    rb'|INFO +\[lockstep_scheduler\] setting initial absolute time to \d+ us'
    rb'|INFO +\[tone_alarm\] home set'
    rb'|INFO +\[vision_target_estimator\] VTE for static target init'
    rb'|INFO +\[gz_bridge\] world: \w+, model: \w+'
)


def filter_line(line, *, startup):
    """Return whether to display this PTY line. The caller retains its original bytes."""
    message = _ANSI.sub(b'', line).strip()
    if _WRITER.fullmatch(message):
        return False
    return not (startup and _STARTUP_NOISE.fullmatch(message))


class ConsoleFilter:
    def __init__(self):
        self.startup = True
        self.partial = bytearray()
        self.passthrough = False
        self.previous_blank = False
        self.previous_cr = None

    def feed(self, data):
        output = bytearray()
        offset = 0
        for match in re.finditer(rb'[\r\n]', data):
            end = match.start()
            delimiter = match.group()
            if self.previous_cr is not None and end == offset and delimiter == b'\n':
                if self.previous_cr:
                    output.extend(delimiter)
                self.previous_cr = None
                offset = match.end()
                continue
            self.partial.extend(data[offset:end])
            line = bytes(self.partial)
            visible = self.passthrough
            if not visible:
                message = _ANSI.sub(b'', line).strip()
                if message == _END_OF_STARTUP:
                    self.startup = False
                if self.startup and message.startswith(_GAZEBO_START):
                    output.extend(_GAZEBO_WORDMARK + b'\n')
                if filter_line(line, startup=self.startup):
                    blank = not message
                    visible = not (blank and self.previous_blank)
                    self.previous_blank = blank
            if visible:
                output.extend(line)
                output.extend(delimiter)
            self.partial.clear()
            self.passthrough = False
            self.previous_cr = visible if delimiter == b'\r' else None
            offset = match.end()
        if offset < len(data):
            self.previous_cr = None
            self.partial.extend(data[offset:])
            if self.passthrough or len(self.partial) >= MAX_PARTIAL_BYTES:
                output.extend(self.flush_partial())
        return bytes(output)

    def flush_partial(self):
        if not self.partial:
            return b''
        output = bytes(self.partial)
        self.partial.clear()
        # PX4 can write a color reset separately before starting its next line.
        # Forward the reset without bypassing filtering for the upcoming text.
        if _ANSI.sub(b'', output).strip():
            self.passthrough = True
            self.previous_blank = False
        return output


def signal_group(child, signum):
    try:
        os.killpg(child.pid, signum)
    except ProcessLookupError:
        pass


def cleanup_group(child, grace=2.0, interrupted=lambda: False):
    # The leader can exit before its descendants. Always signal the group.
    signal_group(child, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and not interrupted():
        child.poll()
        try:
            os.killpg(child.pid, 0)
        except ProcessLookupError:
            break
        time.sleep(0.05)
    signal_group(child, signal.SIGKILL)
    child.wait(timeout=2)


def main(command=None):
    command = command if command is not None else sys.argv[1:]
    if not command:
        raise ValueError('an explicit PX4 command is required')
    master = slave = terminal = output = raw_log = None
    raw_path = os.environ.get('PX4_RAW_LOG')
    console_filter = ConsoleFilter() if raw_path else None
    original_mode = None
    child = None
    stop_at = None
    wait_at = None
    wait_signal = None
    release_file = os.environ.get('ONBOARD_SHUTDOWN_WAIT_FILE')
    signals = 0
    saved_handlers = {}

    def restore_terminal():
        if original_mode is not None and terminal is not None:
            termios.tcsetattr(terminal, termios.TCSANOW, original_mode)

    def request_stop(signum, _frame):
        nonlocal stop_at, wait_at, wait_signal, signals
        signals += 1
        # Do not read another keystroke after an interrupt, even during setup.
        try:
            restore_terminal()
        except OSError:
            pass  # The final cleanup retries restoration independently.
        if signals == 1 and release_file and child is not None:
            # Keep PX4 alive while the onboard control restores message
            # intervals; the orchestrator creates the release marker.
            wait_at = time.monotonic() + RELEASE_TIMEOUT
            wait_signal = signum
            return
        wait_at = None
        stop_at = time.monotonic() + (2.0 if signals == 1 else 0.0)
        if child is not None:
            signal_group(child, signum)

    try:
        # Install before touching the controlling terminal or starting children.
        for signum in (signal.SIGINT, signal.SIGTERM):
            saved_handlers[signum] = signal.signal(signum, request_stop)
        master, slave = os.openpty()
        slave_mode = termios.tcgetattr(slave)
        slave_mode[1] &= ~termios.ONLCR
        termios.tcsetattr(slave, termios.TCSANOW, slave_mode)
        try:
            terminal = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK)
            original_mode = termios.tcgetattr(terminal)
            if stop_at is None:
                tty.setcbreak(terminal)
                mode = termios.tcgetattr(terminal)
                mode[3] &= ~termios.ECHO
                termios.tcsetattr(terminal, termios.TCSANOW, mode)
                # A signal may have run between either terminal operation.
                if stop_at is not None:
                    termios.tcsetattr(terminal, termios.TCSANOW, original_mode)
            fcntl.ioctl(slave, termios.TIOCSWINSZ, fcntl.ioctl(terminal, termios.TIOCGWINSZ, b'\0' * 8))
        except OSError:
            restore_terminal()
            if terminal is not None:
                os.close(terminal)
            terminal = None
        if stop_at is not None:
            return 0
        # Reopen to avoid changing the parent's shared stdout file flags.
        output = os.open('/proc/self/fd/1', os.O_WRONLY | os.O_NONBLOCK)
        if raw_path:
            raw_log = os.open(raw_path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o666)
        child = subprocess.Popen(command,
                                 stdin=slave, stdout=slave, stderr=slave,
                                 start_new_session=True)
        os.close(slave)
        slave = None
        if stop_at is not None:
            signal_group(child, signal.SIGINT)
        os.set_blocking(master, False)
        pending = b''
        eof = False
        drain_until = None
        last_data = time.monotonic()
        while True:
            if wait_at is not None:
                now = time.monotonic()
                if (signals > 1 or now >= wait_at
                        or os.path.exists(release_file)):
                    wait_at = None
                    stop_at = now + 2.0
                    if child is not None:
                        signal_group(child, wait_signal or signal.SIGINT)
            now = time.monotonic()
            if ((stop_at is not None and now >= stop_at)
                    or (drain_until is not None and now >= drain_until)):
                if console_filter is not None:
                    pending += console_filter.flush_partial()
                try:
                    while pending:
                        pending = pending[os.write(output, pending[:4096]):]
                except (BlockingIOError, BrokenPipeError):
                    pass
                break
            sources = [master] if not eof and len(pending) < MAX_PARTIAL_BYTES else []
            if terminal is not None and stop_at is None and child.poll() is None:
                sources.append(terminal)
            wait = .05
            if console_filter is not None and console_filter.partial:
                wait = min(wait, max(0., last_data + PARTIAL_TIMEOUT - now))
            ready, writable, _ = select.select(sources, [output] if pending else [], [], wait)
            if output in writable:
                try:
                    pending = pending[os.write(output, pending[:4096]):]
                except BlockingIOError:
                    pass
                except BrokenPipeError:
                    break
            if master in ready:
                try:
                    data = os.read(master, 65536)
                except BlockingIOError:
                    data = None
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    data = b''
                if data == b'':
                    eof = True
                if data:
                    last_data = time.monotonic()
                    if raw_log is not None:
                        unwritten = memoryview(data)
                        try:
                            while unwritten:
                                unwritten = unwritten[os.write(raw_log, unwritten):]
                        except OSError as exc:
                            raise OSError(f'Cannot write PX4 raw log {raw_path}: {exc}') from exc
                    pending += console_filter.feed(data) if console_filter is not None else data
            child_exited = child.poll() is not None
            if console_filter is not None and (
                    eof or child_exited and master not in ready
                    or time.monotonic() - last_data >= PARTIAL_TIMEOUT):
                pending += console_filter.flush_partial()
            if terminal in ready and stop_at is None:
                try:
                    data = os.read(terminal, 4096)
                    if data:
                        os.write(master, data)
                except BlockingIOError:
                    pass
            if eof and not pending:
                break
            if child_exited:
                if drain_until is None:
                    drain_until = time.monotonic() + .2
                if not pending and (eof or master not in ready):
                    break
        # Preserve the leader's code before terminating any remaining descendants.
        returncode = child.poll()
    finally:
        try:
            restore_terminal()
        finally:
            try:
                for fd in (terminal, master, slave, output, raw_log):
                    if fd is not None:
                        try:
                            os.close(fd)
                        except OSError:
                            pass
            finally:
                try:
                    if child is not None:
                        cleanup_group(child, interrupted=lambda: signals > 1)
                finally:
                    for signum, handler in saved_handlers.items():
                        signal.signal(signum, handler)
    if returncode is None:
        returncode = child.returncode
    if signals and returncode in (0, -signal.SIGINT, -signal.SIGTERM, 130, 143):
        return 0
    return 128 - returncode if returncode < 0 else returncode


if __name__ == '__main__':
    raise SystemExit(main())
