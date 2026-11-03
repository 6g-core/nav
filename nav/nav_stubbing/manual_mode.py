"""Process-local demo arbitration. No state files or environment keys are read.

Copied into each independently deployed service; keep copies identical.
The owner token distinguishes the controller, not untrusted network clients.
"""
import contextlib
import threading
import uuid


class ModeError(Exception):
    def __init__(self, message, status=423):
        super().__init__(message)
        self.status = status


class ManualMode:
    def __init__(self):
        self.lock = threading.RLock()
        self.owner = None
        self.generation = uuid.uuid4().hex
        self.active = 0

    def status(self):
        with self.lock:
            return {'ok': True, 'mode': 'manual' if self.owner else 'auto',
                    'busy': self.active > 0, 'generation': self.generation}

    def change(self, operation, owner):
        if not isinstance(owner, str) or not 16 <= len(owner) <= 128:
            raise ModeError('valid owner token required', 400)
        with self.lock:
            if self.active:
                raise ModeError('action in progress; mode unchanged', 409)
            if operation == 'resume' and self.owner and self.owner != owner:
                raise ModeError('another controller owns manual mode', 409)
            if operation == 'takeover':
                if self.owner != owner:
                    self.owner = owner
                    self.generation = uuid.uuid4().hex
            elif operation == 'resume':
                if self.owner is not None:
                    self.owner = None
                    self.generation = uuid.uuid4().hex
            else:
                raise ModeError('unknown control operation', 404)
            return self.status()

    @contextlib.contextmanager
    def action(self, owner=None, generation=None):
        with self.lock:
            if generation is not None and generation != self.generation:
                raise ModeError('stale queued action rejected')
            if self.owner is not None and owner != self.owner:
                raise ModeError('manual mode: automatic action rejected')
            # A manual request arriving after resume/restart is stale too.
            if owner and owner != self.owner:
                raise ModeError('manual session expired; take over again')
            self.active += 1
            ticket = self.generation
        try:
            yield ticket
        finally:
            with self.lock:
                self.active -= 1


_creation_lock = threading.Lock()


def server_mode(server):
    with _creation_lock:
        if not hasattr(server, 'manual_mode'):
            server.manual_mode = ManualMode()
        return server.manual_mode
