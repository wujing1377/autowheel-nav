import os
from pathlib import Path
import signal
import subprocess
import time


def live_group_pids(group):
    found = []
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = path.read_text().rsplit(')', 1)[1].split()
            if int(fields[2]) == group and fields[0] != 'Z':
                found.append(int(path.parent.name))
        except (OSError, ValueError, IndexError):
            continue
    return found


def _apply_nice(nice):
    try:
        os.nice(nice)
    except OSError:
        pass


class ProcessGroup:
    def __init__(self, command, root, log_path, environment, stop_through_stdin=False, nice=None):
        self.log = log_path.open('w')
        try:
            self.process = subprocess.Popen(
                command, cwd=root, env=environment,
                stdin=subprocess.PIPE if stop_through_stdin else None,
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True,
                preexec_fn=(lambda: _apply_nice(nice)) if nice is not None else None)
        except Exception:
            self.log.close()
            raise
        self.group = self.process.pid

    def stop(self, grace=20.0):
        if self.process.stdin is not None:
            self.process.stdin.close()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        forced = False
        for sig, timeout in ((signal.SIGINT, grace), (signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
            if not live_group_pids(self.group):
                break
            forced = forced or sig == signal.SIGKILL
            try:
                os.killpg(self.group, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while live_group_pids(self.group) and time.monotonic() < deadline:
                time.sleep(.05)
        remaining = live_group_pids(self.group)
        if remaining:
            raise RuntimeError('owned process group did not stop: ' + str(remaining))
        self.process.wait(timeout=3)
        self.log.close()
        return {'group': self.group, 'forced': forced, 'exit_code': self.process.returncode}
