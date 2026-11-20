"""Exercise the wrapper under a real controlling terminal, including shell reuse."""
import fcntl
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import time

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
import px4_terminal


@pytest.mark.parametrize('iteration', range(20))
def test_controlling_terminal_restored(tmp_path, iteration):
    master, slave = os.openpty()
    before = termios.tcgetattr(slave)
    # The supervisor stays alive after main() to check terminal state and echo.
    program = '''
import os, sys, termios, subprocess
sys.path.insert(0, sys.argv[1])
from px4_terminal import main
before = termios.tcgetattr(0)
rc = main([sys.executable, '-c', "import time; print('CHILD_READY', flush=True); time.sleep(30)"])
assert termios.tcgetattr(0) == before
assert rc == 0, rc
print('RESTORED', flush=True)
subprocess.run(['bash', '--noprofile', '--norc', '-c',
                'read -r command; test "$command" = shell_command && echo SHELL_OK'], check=True)
'''
    def controlling_terminal():
        os.setsid()
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    process = subprocess.Popen([sys.executable, '-c', program, str(SCRIPTS)],
                               stdin=slave, stdout=slave, stderr=slave,
                               preexec_fn=controlling_terminal)
    received = b''
    def wait_for(marker):
        nonlocal received
        deadline = time.monotonic() + 8
        while marker not in received and time.monotonic() < deadline:
            ready, _, _ = select.select([master], [], [], .1)
            if ready:
                received += os.read(master, 65536)
        assert marker in received, received
    try:
        wait_for(b'CHILD_READY')
        started = time.monotonic()
        os.write(master, b'\x03')
        wait_for(b'RESTORED')
        assert time.monotonic() - started < 6
        assert termios.tcgetattr(slave) == before
        os.write(master, b'shell_command\n')
        wait_for(b'SHELL_OK')
        assert b'shell_command\r\n' in received
        assert process.wait(timeout=3) == 0
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        os.close(master)
        os.close(slave)


def test_release_file_holds_px4_until_marker(tmp_path, monkeypatch):
    import threading
    release = tmp_path / 'px4_release'
    monkeypatch.setenv('ONBOARD_SHUTDOWN_WAIT_FILE', str(release))
    child = ('import signal,time; '
             'signal.signal(signal.SIGINT, signal.SIG_IGN); '
             'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
             'time.sleep(30)')

    def interrupt():
        time.sleep(1.0)
        os.kill(os.getpid(), signal.SIGINT)
        time.sleep(0.2)
        release.write_text('1')

    thread = threading.Thread(target=interrupt)
    thread.start()
    started = time.monotonic()
    code = px4_terminal.main([sys.executable, '-c', child])
    elapsed = time.monotonic() - started
    thread.join(timeout=2)
    assert release.exists()
    assert elapsed >= 1.2
    assert elapsed < 8
    assert code != 0


def test_early_exit_preserves_code(capfd):
    assert px4_terminal.main([sys.executable, '-c',
        "print('LAST_OUTPUT', flush=True); raise SystemExit(7)"]) == 7
    assert 'LAST_OUTPUT' in capfd.readouterr().out


def test_cleanup_failure_still_restores_terminal(monkeypatch):
    def fail(*args, **kwargs):
        raise RuntimeError('cleanup injected')
    old = signal.getsignal(signal.SIGINT)
    monkeypatch.setattr(px4_terminal, 'cleanup_group', fail)
    with pytest.raises(RuntimeError, match='cleanup injected'):
        px4_terminal.main([sys.executable, '-c', 'pass'])
    assert signal.getsignal(signal.SIGINT) == old


@pytest.mark.parametrize('scenario', ['initialization', 'terminate', 'repeat', 'descendant', 'ignore', 'closed_output', 'blocked_output', 'restore_error'])
def test_shutdown_faults_with_controlling_terminal(tmp_path, scenario):
    master, slave = os.openpty()
    before = termios.tcgetattr(slave)
    result = tmp_path / 'result'
    ready = tmp_path / 'ready'
    descendant = tmp_path / 'descendant'
    program = '''
import os, sys, signal, termios, pathlib
sys.path.insert(0, sys.argv[1])
import px4_terminal as wrapper
scenario, result, ready, descendant = sys.argv[2:]
before = termios.tcgetattr(0)
if scenario == 'initialization':
    original = wrapper.tty.setcbreak
    def interrupt(fd):
        original(fd)
        os.kill(os.getpid(), signal.SIGINT)
    wrapper.tty.setcbreak = interrupt
if scenario == 'restore_error':
    original = wrapper.termios.tcsetattr
    failed = False
    def fail_once(fd, when, mode):
        global failed
        if mode == before and not failed:
            failed = True
            raise OSError('injected restoration failure')
        original(fd, when, mode)
    wrapper.termios.tcsetattr = fail_once
child = "import pathlib, time, signal, os; "
if scenario in ('repeat', 'ignore'):
    child += "signal.signal(signal.SIGINT, signal.SIG_IGN); signal.signal(signal.SIGTERM, signal.SIG_IGN); "
if scenario == 'descendant':
    child += "pid=os.fork(); pathlib.Path(" + repr(descendant) + ").write_text(str(os.getpid())) if pid == 0 else None; "
    child += "os._exit(7) if pid else None; "
child += "pathlib.Path(" + repr(ready) + ").touch(); "
child += "print('output' * " + ("100000" if scenario == "blocked_output" else "1") + ", flush=True); time.sleep(30)"
if scenario in ('closed_output', 'blocked_output'):
    saved = os.dup(1)
    rd, wr = os.pipe()
    if scenario == 'closed_output': os.close(rd)
    os.dup2(wr, 1); os.close(wr)
try:
    rc = wrapper.main([sys.executable, '-c', child])
except OSError:
    assert scenario == 'restore_error'
    rc = 0
assert termios.tcgetattr(0) == before
pathlib.Path(result).write_text(str(rc))
'''
    def control():
        os.setsid()
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)
    process = subprocess.Popen([sys.executable, '-c', program, str(SCRIPTS), scenario,
                                str(result), str(ready), str(descendant)],
                               stdin=slave, stdout=slave, stderr=slave, preexec_fn=control)
    start = time.monotonic()
    try:
        if scenario in ('terminate', 'repeat', 'ignore', 'blocked_output', 'restore_error'):
            deadline = time.monotonic() + 4
            while not ready.exists() and time.monotonic() < deadline:
                time.sleep(.01)
            assert ready.exists()
            if scenario == 'terminate':
                process.send_signal(signal.SIGTERM)
            else:
                os.write(master, b'\x03')
            if scenario == 'repeat':
                time.sleep(.1)
                os.write(master, b'\x03')
        assert process.wait(timeout=9) == 0
        expected = {'descendant': 7, 'repeat': 137, 'ignore': 137, 'closed_output': 143}.get(scenario, 0)
        assert int(result.read_text()) == expected
        assert termios.tcgetattr(slave) == before
        assert time.monotonic() - start < 9
        if descendant.exists():
            pid = descendant.read_text()
            stat = Path('/proc') / pid / 'stat'
            assert not stat.exists() or stat.read_text().split()[2] == 'Z'
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        os.close(master)
        os.close(slave)
