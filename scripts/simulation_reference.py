import bisect
import json
import math
import os
import signal
import subprocess
import threading
import time
from collections import deque

from process_groups import _set_pdeathsig, live_group_pids


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SimulationReference:
    def __init__(self):
        self.samples = deque(maxlen=30000)
        self.lock = threading.Lock()
        self.process = subprocess.Popen(
            ['gz', 'topic', '-e', '-t', '/world/campus/dynamic_pose/info', '--json-output'],
            stdout=subprocess.PIPE,
            text=True,
            start_new_session=True,
            preexec_fn=_set_pdeathsig,
        )
        self.group = self.process.pid
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        for line in self.process.stdout:
            try:
                message = json.loads(line)
                stamp = message['header']['stamp']
                seconds = float(stamp.get('sec', 0)) + float(stamp.get('nsec', 0)) * 1e-9
                for pose in message['pose']:
                    if pose['name'] != 'autowheel':
                        continue
                    q = pose['orientation']
                    position = pose['position']
                    yaw = math.atan2(
                        2.0 * (q.get('w', 0) * q.get('z', 0) + q.get('x', 0) * q.get('y', 0)),
                        1.0 - 2.0 * (q.get('y', 0) ** 2 + q.get('z', 0) ** 2))
                    with self.lock:
                        self.samples.append((seconds, position.get('x', 0.0),
                                             position.get('y', 0.0), yaw))
            except (ValueError, KeyError, TypeError):
                continue

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None

    def at(self, seconds):
        with self.lock:
            samples = list(self.samples)
        index = bisect.bisect_left([sample[0] for sample in samples], seconds)
        if index == 0 or index == len(samples):
            return None
        before, after = samples[index - 1], samples[index]
        interval = after[0] - before[0]
        if interval <= 0.0 or interval > 0.1:
            return None
        ratio = (seconds - before[0]) / interval
        return (seconds,
                before[1] + ratio * (after[1] - before[1]),
                before[2] + ratio * (after[2] - before[2]),
                wrap(before[3] + ratio * wrap(after[3] - before[3])))

    def close(self):
        for sig, timeout in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0)):
            if not live_group_pids(self.group):
                break
            try:
                os.killpg(self.group, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while live_group_pids(self.group) and time.monotonic() < deadline:
                time.sleep(0.05)
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            pass
        if self.process.stdout is not None:
            try:
                self.process.stdout.close()
            except OSError:
                pass
        self.thread.join(timeout=3)
