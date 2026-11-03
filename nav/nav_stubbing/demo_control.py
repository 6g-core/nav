"""Persistent round ownership. Vendored identically in nav, dog-ctrl and arm.

Linux flock protocol is shared with the arm C++ executor. State is two lines:
auto|manual and an opaque generation. Never delete state to unlock a round.
"""
import contextlib
import hmac
import os
from pathlib import Path
import uuid


class ControlError(RuntimeError):
    def __init__(self, message, status=423):
        super().__init__(message)
        self.status = status


@contextlib.contextmanager
def file_lock(path, blocking=True):
    f = open(str(path), 'a+b')
    acquired = False
    try:
        if os.name == 'nt':
            import msvcrt
            if f.tell() == 0:
                f.write(b'0')
                f.flush()
            f.seek(0)
            msvcrt.locking(f.fileno(), msvcrt.LK_LOCK if blocking else msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX | (0 if blocking else fcntl.LOCK_NB))
        acquired = True
        yield
    finally:
        if acquired:
            if os.name == 'nt':
                f.seek(0)
                msvcrt.locking(f.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(f, fcntl.LOCK_UN)
        f.close()


class ControlGate:
    def __init__(self, service, path=None, key=None):
        self.path = Path(path or os.environ.get('DEMO_CONTROL_STATE') or
                         Path.home() / '.local/state/go2-demo' / (service + '.state'))
        self.key = os.environ.get('DEMO_CONTROL_KEY', '') if key is None else key
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self._lock():
            if not self.path.exists():
                self._write('auto', uuid.uuid4().hex)

    def _lock(self):
        return file_lock(str(self.path) + '.lock')

    def _read(self):
        parts = self.path.read_text(encoding='ascii').splitlines()
        if len(parts) != 2 or parts[0] not in ('auto', 'manual') or len(parts[1]) != 32:
            raise ControlError('invalid control state; operator intervention required', 503)
        return parts

    def _write(self, mode, epoch):
        temp = str(self.path) + '.tmp'
        with open(temp, 'w', encoding='ascii', newline='\n') as f:
            f.write(mode + '\n' + epoch + '\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, self.path)
        if os.name == 'posix':
            directory = os.open(str(self.path.parent), os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)

    def _busy(self):
        try:
            with file_lock(str(self.path) + '.active', False):
                return False
        except OSError:
            return True

    def _status(self):
        mode, epoch = self._read()
        return dict(ok=True, control_version=1, resume_supported=True,
                    mode=mode, epoch=epoch, busy=self._busy())

    def state(self):
        with self._lock():
            return self._status()

    def authenticate(self, headers):
        supplied = headers.get('X-Demo-Control-Key', '')
        if not self.key or not hmac.compare_digest(self.key, supplied):
            raise ControlError('manual control key missing or invalid', 403)

    def takeover(self, headers):
        self.authenticate(headers)
        with self._lock():
            mode, epoch = self._read()
            if mode != 'manual' or headers.get('X-Demo-Control-Invalidate') == 'true':
                self._write('manual', uuid.uuid4().hex)
            return self._status()

    def resume(self, headers):
        """Explicit operator acknowledgement; compare-and-swap prevents stale unlocks."""
        self.authenticate(headers)
        with self._lock():
            mode, epoch = self._read()
            if headers.get('X-Demo-Old-Flows-Stopped') != 'true':
                raise ControlError('old automatic flows must be stopped first', 400)
            if mode != 'manual' or headers.get('X-Demo-Control-Epoch') != epoch:
                raise ControlError('stale unlock request', 409)
            if self._busy():
                raise ControlError('device action still running', 409)
            self._write('auto', uuid.uuid4().hex)
            return self._status()

    def ticket(self, headers=None):
        """Capture generation at admission; revalidate it at actual execution."""
        headers = headers or {}
        manual = 'X-Demo-Control-Epoch' in headers
        with self._lock():
            mode, epoch = self._read()
            if manual:
                self.authenticate(headers)
                if mode != 'manual' or headers['X-Demo-Control-Epoch'] != epoch:
                    raise ControlError('stale manual round')
            elif mode != 'auto':
                raise ControlError('manual takeover locked this round')
            return mode, epoch

    @contextlib.contextmanager
    def execute(self, ticket):
        active = file_lock(str(self.path) + '.active', False)
        with self._lock():
            if tuple(self._read()) != tuple(ticket):
                raise ControlError('request belongs to an invalidated round')
            try:
                active.__enter__()
            except OSError:
                raise ControlError('device action still running', 409)
        try:
            yield
        finally:
            active.__exit__(None, None, None)

    def resume_locally(self):
        with self._lock():
            if self._busy():
                raise ControlError('cannot start a new round while executing', 409)
            self._write('auto', uuid.uuid4().hex)
            return self._status()


if __name__ == '__main__':
    import argparse
    import json
    parser = argparse.ArgumentParser(description='Run locally after stopping old automatic flows.')
    parser.add_argument('--service', required=True, choices=['nav', 'dog-ctrl', 'arm'])
    parser.add_argument('--new-round', action='store_true')
    parser.add_argument('--old-flows-stopped', action='store_true')
    args = parser.parse_args()
    gate = ControlGate(args.service)
    if args.new_round and not args.old_flows_stopped:
        parser.error('--new-round requires --old-flows-stopped')
    print(json.dumps(gate.resume_locally() if args.new_round else gate.state()))
