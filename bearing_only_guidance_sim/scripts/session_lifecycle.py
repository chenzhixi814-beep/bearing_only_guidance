"""Keep the first unexpected component exit as the session failure cause."""


class SessionLifecycle:
    def __init__(self):
        self.stopping = False
        self.failure = None

    def process_exit(self, name, returncode, *, one_shot=False):
        if self.stopping or (one_shot and returncode == 0):
            return None
        self.failure = f'{name} exited with code {returncode}'
        self.stopping = True
        return self.failure

    def shutdown(self):
        self.stopping = True
