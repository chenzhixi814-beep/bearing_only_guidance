#!/usr/bin/env python3
"""Run the onboard control against PX4 SITL through a PTY and hezi v1 UDP.

The bridge is deliberately raw: PX4's heartbeat, mode, ODOMETRY and TIMESYNC
bytes are relayed unchanged.  The only injected bytes are the startup bootstrap
datagram that lets PX4 learn this UDP peer's address; the board supplies its
own heartbeat once it sees PX4.

Lifecycle contract:
  - the board child runs in its own process group;
  - SIGINT/SIGTERM stop the child but the PTY/UDP relay keeps running while the
    child restores message intervals;
  - a marker file releases the PX4 wrapper only after the child is gone;
  - <session>.exit preserves the child process code, not control_stop.result.
"""
import argparse
import errno
import json
import os
import pty
import select
import signal
import socket
import subprocess
import sys
import termios
import time
from dataclasses import dataclass
from pathlib import Path

BOOTSTRAP = b'\x00'
SUPPORTED_BAUD = {57600, 115200, 460800, 921600}
POLL_SECONDS = 0.05


def probe_runtime(path, timeout=10.0):
    """Run --help so an ARM binary or loader failure is reported at startup."""
    try:
        result = subprocess.run([str(path), '--help'], capture_output=True,
                                text=True, timeout=timeout)
    except OSError as exc:
        raise RuntimeError(f'cannot execute onboard runtime {path}: {exc}') from exc
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f'onboard runtime --help timed out: {path}') from exc
    text = (result.stdout or '') + (result.stderr or '')
    if result.returncode != 0 or 'control' not in text:
        raise RuntimeError(
            f'onboard runtime --help failed ({result.returncode}): {text.strip()}')
    return text


def recorded_exit(returncode):
    """Shell-style exit code used in <session>.exit; None means never started."""
    if returncode is None:
        return 1
    return 128 - returncode if returncode < 0 else returncode


def final_exit_code(returncode, evidence_ok):
    """Failure of the child dominates; otherwise incomplete evidence is failure."""
    if returncode is not None and returncode != 0:
        return recorded_exit(returncode)
    return 0 if evidence_ok else 1


def session_control_stop(session):
    """Return the control_stop record from control.jsonl, if present."""
    path = Path(session) / 'control.jsonl'
    try:
        with path.open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if row.get('type') == 'control_stop':
                    return row
    except OSError:
        return None
    return None


def evidence_status(session, returncode):
    """Check the independent facts: child code, stop record, consistency."""
    reasons = []
    if returncode is None:
        reasons.append('child_exit_missing')
    elif returncode != 0:
        reasons.append(f'child_exit_{returncode}')
    stop = session_control_stop(session)
    if stop is None:
        reasons.append('control_stop_missing')
    else:
        result = stop.get('result')
        if result != 0:
            reasons.append(f'control_stop_result_{result}')
        if returncode is not None and result is not None and returncode != result:
            reasons.append('exit_code_mismatch')
    return not reasons, reasons, stop


def is_odometry_datagram(data):
    """Return True when a raw MAVLink datagram contains an ODOMETRY frame.

    The bytes are not modified; the bridge only uses this to apply the optional
    sim-only transport delay.  Only complete frames are considered.
    """
    index, size = 0, len(data)
    while index < size:
        if data[index] == 0xFD and index + 12 <= size:
            length = data[index + 1]
            end = index + 12 + length
            if data[index + 2] & 0x01:
                end += 13  # MAVLink 2 signature
            if end > size:
                return False
            msgid = data[index + 7] | (data[index + 8] << 8) | (data[index + 9] << 16)
            if msgid == 331:
                return True
            index = end
        elif data[index] == 0xFE and index + 8 <= size:
            length = data[index + 1]
            end = index + 8 + length
            if end > size:
                return False
            if data[index + 5] == 331:
                return True
            index = end
        else:
            return False
    return False


def load_control_config(path):
    data = json.loads(Path(path).read_text())
    guidance = data.get('guidance')
    if not isinstance(guidance, dict):
        raise ValueError('control config has no guidance mapping')
    pn = guidance.get('methods', {}).get('pn', {})
    if pn.get('truth') is not False:
        raise ValueError('control config requires guidance.methods.pn.truth=false')
    if guidance.get('allow_unobserved_hold', False) is not False:
        raise ValueError('onboard sim requires guidance.allow_unobserved_hold=false')
    if not isinstance(data.get('los_estimator'), dict):
        raise ValueError('control config requires los_estimator alpha/beta')
    return data


def load_vision_config(path, expected_port):
    data = json.loads(Path(path).read_text())
    if data.get('mapping_verified') is not True:
        raise ValueError('vision mapping_verified must be true')
    if data.get('allow_approximate_time', False) is not False:
        raise ValueError('vision approximate time must be false for sim input')
    port = data.get('port', 12345)
    if port != expected_port:
        raise ValueError(
            f'vision config port {port} does not match --vision-port {expected_port}')
    return data


@dataclass
class Options:
    runtime: Path
    config: Path
    session_parent: Path
    session_name: str
    vision_config: Path
    vision_port: int
    px4_local_port: int
    px4_remote_port: int
    pty_link: Path
    shutdown_wait_file: Path
    log_path: Path
    baud: int
    seconds: int
    wait_px4_timeout: float
    bootstrap_interval: float
    cleanup_seconds: float
    term_seconds: float
    odometry_delay_ns: int


class Bridge:
    def __init__(self, options):
        self.options = options
        self.session = options.session_parent / options.session_name
        self.exit_path = self.session.with_name(self.session.name + '.exit')
        self.master = self.slave = self.udp = None
        self.child = None
        self.child_code = None
        self.stop_requested = False
        self.stop_signal = signal.SIGINT
        self.fast_stop = False
        self.signals = 0
        self.px4_seen = False
        self.last_bootstrap = 0.0
        self.pending = bytearray()
        self.delayed = []
        self.delayed_frames = self.delayed_bytes = 0
        self.bootstrap_count = 0
        self.rx_udp = self.tx_udp = self.rx_pty = self.tx_pty = 0
        self.drops = self.partial = 0
        self.log_file = None
        self.cleaned = False
        self.session_owned = False
        self.old_handlers = {}

    # -- logging ---------------------------------------------------------
    def log(self, event, **fields):
        if self.log_file is None:
            return
        row = {'type': 'bridge_event', 'monotonic_ns': time.monotonic_ns(),
               'event': event}
        row.update(fields)
        try:
            self.log_file.write(json.dumps(row) + '\n')
            self.log_file.flush()
        except OSError:
            pass

    # -- setup / teardown ------------------------------------------------
    def setup(self):
        o = self.options
        o.session_parent.mkdir(parents=True, exist_ok=True)
        if self.session.exists() or self.session.is_symlink():
            raise RuntimeError(f'new session directory required: {self.session}')
        self.session_owned = True
        self.exit_path.unlink(missing_ok=True)
        self.log_file = self.options.log_path.open('w')
        load_control_config(o.config)
        load_vision_config(o.vision_config, o.vision_port)
        if not o.runtime.is_file() or not os.access(o.runtime, os.X_OK):
            raise RuntimeError(f'onboard runtime is not executable: {o.runtime}')
        self.master, self.slave = pty.openpty()
        mode = termios.tcgetattr(self.slave)
        mode[1] &= ~termios.ONLCR
        termios.tcsetattr(self.slave, termios.TCSANOW, mode)
        os.set_blocking(self.master, False)
        o.pty_link.parent.mkdir(parents=True, exist_ok=True)
        if o.pty_link.exists() or o.pty_link.is_symlink():
            o.pty_link.unlink()
        os.symlink(os.ttyname(self.slave), str(o.pty_link))
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setblocking(False)
        self.udp.bind(('127.0.0.1', o.px4_remote_port))
        self.log('ready', pty=str(o.pty_link), config=str(o.config),
                 vision_config=str(o.vision_config),
                 px4_local_port=o.px4_local_port,
                 px4_remote_port=o.px4_remote_port)

    def write_exit(self):
        if self.child is None and not self.session_owned:
            return
        code = recorded_exit(self.child_code)
        try:
            self.exit_path.write_text(f'{code}\n')
        except OSError as exc:
            self.log('exit_write_error', error=str(exc))

    def touch_release(self):
        try:
            self.options.shutdown_wait_file.parent.mkdir(parents=True, exist_ok=True)
            self.options.shutdown_wait_file.touch()
            self.log('px4_release', path=str(self.options.shutdown_wait_file))
        except OSError as exc:
            self.log('px4_release_error', error=str(exc))

    def cleanup(self):
        if self.cleaned:
            return
        self.cleaned = True
        if self.child is not None and self.child.poll() is None:
            self.signal_child(signal.SIGTERM)
            try:
                self.child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.signal_child(signal.SIGKILL)
                try:
                    self.child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
        if self.child is not None:
            self.child_code = self.child.returncode
        self.write_exit()
        self.touch_release()
        self.log('summary', child_code=self.child_code, bootstrap=self.bootstrap_count,
                 rx_udp=self.rx_udp, tx_udp=self.tx_udp, rx_pty=self.rx_pty,
                 tx_pty=self.tx_pty, drops=self.drops, partial=self.partial,
                 px4_seen=self.px4_seen, delayed_frames=self.delayed_frames,
                 delayed_bytes=self.delayed_bytes)
        for fd_name in ('master', 'slave'):
            fd = getattr(self, fd_name)
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
                setattr(self, fd_name, None)
        if self.udp is not None:
            try:
                self.udp.close()
            except OSError:
                pass
            self.udp = None
        try:
            self.options.pty_link.unlink(missing_ok=True)
        except OSError:
            pass
        if self.log_file is not None:
            try:
                self.log_file.close()
            except OSError:
                pass
            self.log_file = None
        for signum, handler in self.old_handlers.items():
            try:
                signal.signal(signum, handler)
            except (ValueError, OSError):
                pass
        self.old_handlers = {}

    # -- signals ---------------------------------------------------------
    def on_stop(self, signum, _frame):
        self.signals += 1
        self.stop_requested = True
        self.stop_signal = signum
        if self.signals > 1:
            self.fast_stop = True
        self.log('stop_requested', signum=signum, count=self.signals)

    def on_sigusr1(self, _signum, _frame):
        if self.child is not None and self.child.poll() is None:
            try:
                os.killpg(self.child.pid, signal.SIGUSR1)
                self.log('sigusr1_forwarded', pid=self.child.pid)
            except ProcessLookupError:
                self.log('sigusr1_child_gone')
        else:
            self.log('sigusr1_without_child')

    def signal_child(self, signum):
        if self.child is None:
            return
        try:
            os.killpg(self.child.pid, signum)
        except ProcessLookupError:
            pass

    # -- UDP / PTY relay -------------------------------------------------
    def send_bootstrap(self):
        try:
            self.udp.sendto(BOOTSTRAP, ('127.0.0.1', self.options.px4_local_port))
            self.bootstrap_count += 1
            if self.bootstrap_count == 1:
                self.log('bootstrap', count=self.bootstrap_count)
        except OSError as exc:
            self.log('bootstrap_error', error=str(exc))

    def read_udp(self):
        try:
            data, _ = self.udp.recvfrom(65536)
        except BlockingIOError:
            return
        except OSError as exc:
            self.log('udp_receive_error', error=str(exc))
            return
        if not data:
            return
        self.px4_seen = True
        self.rx_udp += len(data)
        if self.options.odometry_delay_ns > 0 and is_odometry_datagram(data):
            self.delayed.append(
                (time.monotonic_ns() + self.options.odometry_delay_ns, bytes(data)))
            self.delayed_frames += 1
            self.delayed_bytes += len(data)
        else:
            self.queue_pty(data)

    def flush_delayed(self):
        if not self.delayed:
            return
        now = time.monotonic_ns()
        while self.delayed and self.delayed[0][0] <= now:
            _due, data = self.delayed.pop(0)
            self.queue_pty(data)

    def next_delay_timeout(self):
        if not self.delayed:
            return POLL_SECONDS
        remaining = self.delayed[0][0] - time.monotonic_ns()
        return min(POLL_SECONDS, max(0.0, remaining / 1e9))

    def queue_pty(self, data):
        self.pending += data
        self.flush_pty()

    def flush_pty(self):
        while self.pending:
            before = len(self.pending)
            try:
                written = os.write(self.master, self.pending)
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno == errno.EIO:
                    break
                raise
            if written <= 0:
                break
            del self.pending[:written]
            self.tx_pty += written
            if written < before:
                self.partial += 1
                break

    def send_udp(self, data):
        try:
            self.udp.sendto(data, ('127.0.0.1', self.options.px4_local_port))
            self.tx_udp += len(data)
        except OSError:
            self.drops += 1

    def drain_master(self):
        """Flush bytes the child wrote just before exiting."""
        while True:
            try:
                data = os.read(self.master, 65536)
            except BlockingIOError:
                return
            except OSError as exc:
                if exc.errno == errno.EIO:
                    return
                raise
            if not data:
                return
            self.rx_pty += len(data)
            self.send_udp(data)

    # -- phases ----------------------------------------------------------
    def wait_for_px4(self):
        deadline = time.monotonic() + self.options.wait_px4_timeout
        self.send_bootstrap()
        self.last_bootstrap = time.monotonic()
        while not self.px4_seen:
            if self.stop_requested:
                return False
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError('timed out waiting for PX4 MAVLink data')
            if now - self.last_bootstrap >= self.options.bootstrap_interval:
                self.send_bootstrap()
                self.last_bootstrap = now
            self.flush_delayed()
            try:
                ready, _, _ = select.select(
                    [self.udp], [], [],
                    min(POLL_SECONDS, max(0.0, deadline - now),
                        self.next_delay_timeout()))
            except InterruptedError:
                continue
            if self.udp in ready:
                self.read_udp()
        self.log('px4_seen', bytes=self.rx_udp)
        return True

    def start_child(self):
        o = self.options
        cmd = [str(o.runtime), 'control', str(o.config), str(o.pty_link),
               str(o.seconds), str(o.baud), str(self.session),
               '--enable-control-tx', '--sample-verified',
               '--odometry-hz=100', '--vision-config', str(o.vision_config)]
        self.child = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=None, stderr=None,
            close_fds=True, start_new_session=True)
        self.log('child_start', pid=self.child.pid, argv=cmd)

    def relay(self):
        phase = None
        deadline = 0.0
        while True:
            if self.child.poll() is not None:
                self.child_code = self.child.returncode
                try:
                    self.drain_master()
                except OSError as exc:
                    self.log('drain_error', error=str(exc))
                self.log('child_exit', returncode=self.child_code)
                return
            now = time.monotonic()
            if self.stop_requested:
                if phase is None:
                    phase = 'sigint'
                    deadline = now + self.options.cleanup_seconds
                    self.signal_child(self.stop_signal)
                    self.log('child_signal', phase=phase,
                             signum=self.stop_signal)
                elif phase == 'sigint' and (self.fast_stop or now >= deadline):
                    phase = 'sigterm'
                    deadline = now + self.options.term_seconds
                    self.signal_child(signal.SIGTERM)
                    self.log('child_signal', phase=phase,
                             signum=signal.SIGTERM)
                elif phase == 'sigterm' and (self.fast_stop or now >= deadline):
                    phase = 'sigkill'
                    self.signal_child(signal.SIGKILL)
                    self.log('child_signal', phase=phase,
                             signum=signal.SIGKILL)
            self.flush_delayed()
            readable = [self.master, self.udp]
            writable = [self.master] if self.pending else []
            try:
                ready_r, ready_w, _ = select.select(
                    readable, writable, [], self.next_delay_timeout())
            except InterruptedError:
                continue
            if self.master in ready_w:
                self.flush_pty()
            if self.master in ready_r:
                try:
                    data = os.read(self.master, 65536)
                except BlockingIOError:
                    data = b''
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    data = b''
                if data:
                    self.rx_pty += len(data)
                    self.send_udp(data)
            if self.udp in ready_r:
                self.read_udp()

    # -- run -------------------------------------------------------------
    def run(self):
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            self.old_handlers[signum] = signal.signal(signum, self.on_stop)
        self.old_handlers[signal.SIGUSR1] = signal.signal(
            signal.SIGUSR1, self.on_sigusr1)
        try:
            self.setup()
            if not self.wait_for_px4():
                self.log('startup_aborted_before_px4')
                return 1
            self.start_child()
            self.relay()
            ok, reasons, _stop = evidence_status(self.session, self.child_code)
            self.log('evidence', ok=ok, reasons=reasons,
                     child_code=self.child_code)
            if reasons:
                print('onboard_backend: evidence incomplete: ' +
                      ', '.join(reasons), file=sys.stderr)
            return final_exit_code(self.child_code, ok)
        except Exception as exc:
            self.log('failure', error=str(exc))
            print(f'onboard_backend: {exc}', file=sys.stderr)
            return 1
        finally:
            self.cleanup()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--session-parent', required=True)
    parser.add_argument('--session-name', default='control-01')
    parser.add_argument('--vision-config', required=True)
    parser.add_argument('--vision-port', type=int, default=12345)
    parser.add_argument('--px4-local-port', type=int, default=14580)
    parser.add_argument('--px4-remote-port', type=int, default=14540)
    parser.add_argument('--pty-link')
    parser.add_argument('--shutdown-wait-file')
    parser.add_argument('--log')
    parser.add_argument('--baud', type=int, default=460800,
                        choices=sorted(SUPPORTED_BAUD))
    parser.add_argument('--seconds', type=int, default=3600)
    parser.add_argument('--wait-px4-timeout', type=float, default=60.0)
    parser.add_argument('--bootstrap-interval', type=float, default=1.0)
    parser.add_argument('--cleanup-seconds', type=float, default=20.0)
    parser.add_argument('--term-seconds', type=float, default=2.0)
    parser.add_argument('--odometry-delay-ms', type=float, default=0.0,
                        help='sim-only ODOMETRY delivery delay; emulates UART/transport')
    args = parser.parse_args(argv)
    if not 1 <= args.seconds <= 3600:
        parser.error('--seconds must be 1..3600')
    if not 1 <= args.vision_port <= 65535:
        parser.error('--vision-port must be 1..65535')
    if not 1 <= args.px4_local_port <= 65535 or not 1 <= args.px4_remote_port <= 65535:
        parser.error('PX4 ports must be 1..65535')
    if args.cleanup_seconds < 0 or args.term_seconds < 0:
        parser.error('cleanup waits must be non-negative')
    if not 0 <= args.odometry_delay_ms <= 100:
        parser.error('--odometry-delay-ms must be 0..100')
    if args.wait_px4_timeout <= 0 or args.bootstrap_interval <= 0:
        parser.error('timeouts/intervals must be positive')
    if '/' in args.session_name or not args.session_name:
        parser.error('--session-name must be a leaf name')
    parent = Path(args.session_parent)
    return Options(
        runtime=Path(args.runtime), config=Path(args.config),
        session_parent=parent, session_name=args.session_name,
        vision_config=Path(args.vision_config), vision_port=args.vision_port,
        px4_local_port=args.px4_local_port,
        px4_remote_port=args.px4_remote_port,
        pty_link=Path(args.pty_link) if args.pty_link else parent / 'px4_uart',
        shutdown_wait_file=(Path(args.shutdown_wait_file)
                            if args.shutdown_wait_file else parent / 'px4_release'),
        log_path=Path(args.log) if args.log else parent / 'bridge.jsonl',
        baud=args.baud, seconds=args.seconds,
        wait_px4_timeout=args.wait_px4_timeout,
        bootstrap_interval=args.bootstrap_interval,
        cleanup_seconds=args.cleanup_seconds, term_seconds=args.term_seconds,
        odometry_delay_ns=int(round(args.odometry_delay_ms * 1e6)))


def main(argv=None):
    options = parse_args(argv)
    return Bridge(options).run()


if __name__ == '__main__':
    raise SystemExit(main())
