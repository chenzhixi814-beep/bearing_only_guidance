"""Preserve runtime failure and every component exit, including during shutdown."""
import signal


class SessionLifecycle:
    def __init__(self):
        self.stopping = False
        self.failure = None
        self.first_failure = None
        self.component_exits = []
        self.shutdown_errors = []

    def process_exit(self, name, returncode, *, one_shot=False, degraded=False):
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

    def shutdown(self):
        self.stopping = True

    def status(self):
        result = {'status': 'failed' if self.failure else ('stopped' if self.stopping else 'running'),
                  'clean_shutdown': self.stopping and not self.failure and not self.shutdown_errors,
                  'first_failure': self.first_failure,
                  'component_exits': self.component_exits,
                  'shutdown_errors': self.shutdown_errors}
        if self.first_failure:
            result.update({key: self.first_failure[key] for key in ('component', 'returncode', 'reason')})
        return result
