#!/usr/bin/env python3
"""Connect PX4's real interactive shell to the ROS launch terminal."""

import errno
import fcntl
import os
import select
import signal
import subprocess
import sys
import termios
import tty
import time


def signal_group(child, signum):
    try:
        os.killpg(child.pid, signum)
    except ProcessLookupError:
        pass


def cleanup_group(child, grace=2.0):
    # A dead group leader can leave living descendants; always address the group.
    signal_group(child, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        child.poll()
        try:
            os.killpg(child.pid, 0)
        except ProcessLookupError:
            break
        time.sleep(0.05)
    signal_group(child, signal.SIGKILL)
    child.wait(timeout=2)


def main():
    master, slave = os.openpty()
    terminal = None
    original_mode = None
    child = None

    try:
        slave_mode = termios.tcgetattr(slave)
        slave_mode[1] &= ~termios.ONLCR
        termios.tcsetattr(slave, termios.TCSANOW, slave_mode)
        try:
            terminal = os.open('/dev/tty', os.O_RDONLY | os.O_NONBLOCK)
            original_mode = termios.tcgetattr(terminal)
            tty.setcbreak(terminal)
            # PX4 echoes and edits keystrokes on its own pseudo-terminal.
            mode = termios.tcgetattr(terminal)
            mode[3] &= ~termios.ECHO
            termios.tcsetattr(terminal, termios.TCSANOW, mode)
            fcntl.ioctl(slave, termios.TIOCSWINSZ, fcntl.ioctl(terminal, termios.TIOCGWINSZ, b'\0' * 8))
        except OSError:
            if terminal is not None:
                if original_mode is not None:
                    termios.tcsetattr(terminal, termios.TCSANOW, original_mode)
                os.close(terminal)
            terminal = None

        child = subprocess.Popen(
            ['make', 'px4_sitl', 'gz_x500'],
            stdin=slave,
            stdout=slave,
            stderr=slave,
            start_new_session=True,
        )
        os.close(slave)
        slave = -1

        stop_at = None

        def forward_signal(signum, _frame):
            nonlocal stop_at
            signal_group(child, signum)
            if stop_at is None:
                stop_at = time.monotonic() + 2.0

        signal.signal(signal.SIGINT, forward_signal)
        signal.signal(signal.SIGTERM, forward_signal)

        while True:
            if stop_at is not None and time.monotonic() >= stop_at:
                break
            sources = [master]
            if terminal is not None and child.poll() is None:
                sources.append(terminal)
            ready, _, _ = select.select(sources, [], [], 0.2)
            if master in ready:
                try:
                    data = os.read(master, 65536)
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    break
                if not data:
                    break
                os.write(sys.stdout.fileno(), data)
            if terminal is not None and terminal in ready:
                try:
                    data = os.read(terminal, 4096)
                except BlockingIOError:
                    continue
                if data:
                    os.write(master, data)
            if child.poll() is not None and master not in ready:
                break

        cleanup_group(child)
        returncode = child.returncode
        return 128 - returncode if returncode < 0 else returncode
    finally:
        if original_mode is not None and terminal is not None:
            termios.tcsetattr(terminal, termios.TCSANOW, original_mode)
        if terminal is not None:
            os.close(terminal)
        os.close(master)
        if slave >= 0:
            os.close(slave)
        if child is not None:
            cleanup_group(child)


if __name__ == '__main__':
    raise SystemExit(main())
