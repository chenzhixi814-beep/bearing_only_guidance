#!/usr/bin/env python3
"""Connect PX4's real interactive shell to the ROS launch terminal."""

import errno
import sys
import fcntl
import os
import select
import signal
import subprocess
import termios
import tty
import time


RELEASE_TIMEOUT = 25.0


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
    master = slave = terminal = output = None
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
        while True:
            if wait_at is not None:
                now = time.monotonic()
                if (signals > 1 or now >= wait_at
                        or os.path.exists(release_file)):
                    wait_at = None
                    stop_at = now + 2.0
                    if child is not None:
                        signal_group(child, wait_signal or signal.SIGINT)
            if stop_at is not None and time.monotonic() >= stop_at:
                break
            sources = [master] if not eof and len(pending) < 65536 else []
            if terminal is not None and stop_at is None and child.poll() is None:
                sources.append(terminal)
            ready, writable, _ = select.select(sources, [output] if pending else [], [], .05)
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
                    pending += data
            if terminal in ready and stop_at is None:
                try:
                    data = os.read(terminal, 4096)
                    if data:
                        os.write(master, data)
                except BlockingIOError:
                    pass
            if eof and not pending:
                break
            if child.poll() is not None:
                if drain_until is None:
                    drain_until = time.monotonic() + .2
                if (not pending and (eof or master not in ready)) or time.monotonic() >= drain_until:
                    break
        # Preserve the leader's code before terminating any remaining descendants.
        returncode = child.poll()
    finally:
        try:
            restore_terminal()
        finally:
            try:
                for fd in (terminal, master, slave, output):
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
