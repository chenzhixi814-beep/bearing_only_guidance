"""ExecuteProcess wrapper that records scheduled/started/failed lifecycle states."""
from launch.actions import ExecuteProcess
from launch.events import Shutdown

from session_lifecycle import TERMINAL_STATES, write_status


class TrackedExecuteProcess(ExecuteProcess):
    def __init__(self, *args, lifecycle, component_name, one_shot=False,
                 degraded=False, tracked=True, status_path=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.lifecycle = lifecycle
        self.component_name = component_name
        self.one_shot = one_shot
        self.degraded = degraded
        self.tracked = tracked
        self.status_path = status_path
        self._context = None
        if tracked:
            lifecycle.register(component_name)

    def _write_status(self):
        if self.status_path is not None:
            write_status(self.status_path, self.lifecycle.status())

    def _start_failed(self, context):
        reason = self.lifecycle.process_start_failed(
            self.component_name, degraded=self.degraded)
        self._write_status()
        if reason and not context.is_shutdown:
            context.emit_event_sync(Shutdown(reason=reason))

    def execute(self, context):
        self._context = context
        if context.is_shutdown:
            # Do not call the parent: it would run prepare() even though the
            # launch service will not start this process.
            self.lifecycle.process_canceled(self.component_name)
            self._write_status()
            return None
        self.lifecycle.process_scheduled(self.component_name)
        try:
            result = super().execute(context)
        except Exception:
            self._start_failed(context)
            raise
        future = self.get_asyncio_future()
        if future is None:
            details = self.process_details
            has_pid = bool(details and 'pid' in details)
            if context.is_shutdown and not has_pid:
                # No async task and no subprocess: safe to cancel a scheduled
                # entry.  A component with a real pid must keep blocking.
                self.lifecycle.process_canceled(self.component_name, allow_scheduled=True)
                self._write_status()
            elif not has_pid:
                self._start_failed(context)
        else:
            future.add_done_callback(self._completed)
        return result

    def _completed(self, _future):
        state = self.lifecycle.component_states.get(self.component_name)
        if state in TERMINAL_STATES or state == 'running':
            return
        details = self.process_details
        # process_details exists from prepare() onward; only a real pid proves
        # that the subprocess was actually created.
        if details and 'pid' in details:
            # Normal exit is handled by OnProcessExit, never synthesized here.
            return
        if self._context is not None:
            self._start_failed(self._context)
