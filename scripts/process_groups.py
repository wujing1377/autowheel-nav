import ctypes
import os
from pathlib import Path
import signal
import subprocess
import time


_PR_SET_PDEATHSIG = 1
_LIBC = None


def _set_pdeathsig(sig=signal.SIGTERM):
    global _LIBC
    try:
        if _LIBC is None:
            _LIBC = ctypes.CDLL('libc.so.6', use_errno=False)
        _LIBC.prctl(
            ctypes.c_int(_PR_SET_PDEATHSIG),
            ctypes.c_ulong(int(sig)),
            ctypes.c_ulong(0),
            ctypes.c_ulong(0),
            ctypes.c_ulong(0),
        )
    except OSError:
        pass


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


def reclaim_orphan_owner_processes():
    """Terminate leftover processes tagged with a dead AUTOWHEEL_OWNER_PID."""
    my_uid = os.getuid()
    orphan_groups = set()
    for env_path in Path('/proc').glob('[0-9]*/environ'):
        try:
            if env_path.stat().st_uid != my_uid:
                continue
            pid = int(env_path.parent.name)
            for item in env_path.read_bytes().split(b'\x00'):
                if item.startswith(b'AUTOWHEEL_OWNER_PID='):
                    owner = int(item.split(b'=', 1)[1])
                    if not Path(f'/proc/{owner}').exists():
                        pgid = os.getpgid(pid)
                        if pgid > 1:
                            orphan_groups.add(pgid)
                    break
        except (OSError, ValueError):
            continue
    for pgid in orphan_groups:
        for sig, timeout in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            if not live_group_pids(pgid):
                break
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while live_group_pids(pgid) and time.monotonic() < deadline:
                time.sleep(0.05)


def _apply_nice(nice):
    try:
        os.nice(nice)
    except OSError:
        pass


def _apply_affinity(cpu_affinity):
    if not cpu_affinity or not hasattr(os, 'sched_setaffinity'):
        return
    try:
        os.sched_setaffinity(0, set(cpu_affinity))
    except OSError:
        pass


def _preexec(nice=None, pdeathsig=False, cpu_affinity=None):
    if pdeathsig:
        _set_pdeathsig(signal.SIGTERM)
    if cpu_affinity:
        _apply_affinity(cpu_affinity)
    if nice is not None:
        _apply_nice(nice)


class ProcessGroup:
    def __init__(self, command, root, log_path, environment, stop_through_stdin=False,
                 nice=None, pdeathsig=False, cpu_affinity=None):
        self.log = log_path.open('w')
        use_preexec = nice is not None or pdeathsig or bool(cpu_affinity)
        try:
            self.process = subprocess.Popen(
                command, cwd=root, env=environment,
                stdin=subprocess.PIPE if stop_through_stdin else None,
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True,
                preexec_fn=(lambda: _preexec(nice=nice, pdeathsig=pdeathsig, cpu_affinity=cpu_affinity)) if use_preexec else None)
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
