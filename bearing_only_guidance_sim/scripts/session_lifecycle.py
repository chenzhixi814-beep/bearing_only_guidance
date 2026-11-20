"""Preserve runtime failure and every component exit, including during shutdown."""
import json
import os
from pathlib import Path
import signal


TERMINAL_STATES = frozenset(('exited', 'start_failed', 'canceled'))


class SessionLifecycle:
    def __init__(self, components=None):
        self.stopping = False
        self.failure = None
        self.first_failure = None
        self.component_exits = []
        self.shutdown_errors = []
        self.component_states = {}
        for name in components or ():
            self.register(name)

    def register(self, name):
        self.component_states.setdefault(name, 'pending')

    def process_scheduled(self, name):
        self.register(name)
        if self.component_states[name] == 'pending':
            self.component_states[name] = 'scheduled'

    def process_started(self, name):
        self.register(name)
        if self.component_states[name] in ('pending', 'scheduled', 'canceled'):
            self.component_states[name] = 'running'

    def process_canceled(self, name, *, allow_scheduled=False):
        self.register(name)
        state = self.component_states[name]
        if state == 'pending' or (allow_scheduled and state == 'scheduled'):
            self.component_states[name] = 'canceled'

    def process_exit(self, name, returncode, *, one_shot=False, degraded=False):
        self.register(name)
        if self.component_states[name] in TERMINAL_STATES:
            # A duplicate ProcessExited must not duplicate failure bookkeeping.
            return None
        self.component_states[name] = 'exited'
        record = {'component': name, 'returncode': returncode,
                  'during_shutdown': self.stopping}
        self.component_exits.append(record)
        reason = f'{name} exited with code {returncode}'
        if self.stopping:
            if returncode not in (0, -signal.SIGINT, -signal.SIGTERM, 130, 143):
                self.shutdown_errors.append(record.copy())
            return None
        if degraded or (one_shot and returncode == 0):
            return None
        self.failure = reason
        self.first_failure = dict(record, reason=reason)
        self.stopping = True
        return reason

    def process_start_failed(self, name, *, degraded=False):
        self.register(name)
        if self.component_states[name] in TERMINAL_STATES:
            return None
        self.component_states[name] = 'start_failed'
        if degraded or self.failure:
            return None
        reason = f'{name} failed to start'
        self.failure = reason
        self.first_failure = dict(component=name, returncode=None,
                                  during_shutdown=self.stopping, reason=reason)
        self.stopping = True
        return reason

    def shutdown(self):
        self.stopping = True
        for name, state in self.component_states.items():
            if state == 'pending':
                self.component_states[name] = 'canceled'

    def pending_components(self):
        return sorted(name for name, state in self.component_states.items()
                      if state not in TERMINAL_STATES)

    def shutdown_complete(self):
        return bool(self.stopping and not self.pending_components())

    def status(self):
        result = {'status': 'failed' if self.failure else ('stopped' if self.stopping else 'running'),
                  'clean_shutdown': self.stopping and not self.failure and not self.shutdown_errors,
                  'first_failure': self.first_failure,
                  'component_exits': self.component_exits,
                  'shutdown_errors': self.shutdown_errors,
                  'component_states': dict(self.component_states),
                  'pending_components': self.pending_components(),
                  'shutdown_complete': self.shutdown_complete(),
                  'cleanup_complete': bool(
                      self.stopping and not self.failure
                      and not self.shutdown_errors
                      and not self.pending_components())}
        if self.first_failure:
            result.update({key: self.first_failure[key] for key in ('component', 'returncode', 'reason')})
        return result


def cleanup_complete(status):
    """Acceptance gate: clean_shutdown alone is not proof that cleanup ended.

    Older status files lack `cleanup_complete`; the individual fields still
    decide.  A present false value is authoritative.
    """
    return bool(status
                and status.get('shutdown_complete') is True
                and status.get('clean_shutdown') is True
                and status.get('cleanup_complete', True) is True
                and not status.get('pending_components')
                and not status.get('shutdown_errors')
                and not status.get('first_failure'))


def write_status(path, payload):
    """Replace the status file atomically so readers never see partial JSON."""
    path = Path(path)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(payload, indent=2))
    os.replace(temporary, path)


def read_status(path):
    """Return the status mapping, or None when missing/unreadable/partial."""
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError):
        return None
    return data if isinstance(data, dict) else None
