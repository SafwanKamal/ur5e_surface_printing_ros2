"""Async process ownership and logs; workers never access Tk or invoke a shell."""
from collections import deque
from dataclasses import dataclass, field
import os
import queue
import signal
import subprocess
import threading
import time


@dataclass
class Job:
    name: str
    process: subprocess.Popen
    session: object
    kind: str
    started: float = field(default_factory=time.monotonic)
    tail: deque = field(default_factory=lambda: deque(maxlen=80))
    interrupted: float | None = None
    signals: list = field(default_factory=list)
    argv: list = field(default_factory=list)

    def argv_timeout(self, code):
        """True when a time-bounded read-only command simply reached its limit."""
        return bool(self.argv) and self.argv[0] == 'timeout' and code == 124

    def elapsed(self, now=None):
        return (time.monotonic() if now is None else now) - self.started


class ProcessManager:
    # Escalation for non-motion jobs that ignore SIGINT (e.g. a hung launch).
    ESCALATION = (signal.SIGINT, signal.SIGTERM, signal.SIGKILL)

    def __init__(self):
        self.events = queue.Queue()
        self.jobs = {}
        self.finished = {}

    def start(self, name, argv, session, kind='command'):
        if name in self.jobs:
            raise ValueError(f'{name} is already running')
        process = subprocess.Popen(
            argv, cwd=session.workspace, env=session.environment(),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            errors='replace', bufsize=1, start_new_session=True,
        )
        job = Job(name, process, session, kind, argv=list(argv))
        self.jobs[name] = job
        threading.Thread(target=self._read, args=(job,), daemon=True).start()
        return job

    def _read(self, job):
        try:
            for line in job.process.stdout:
                line = line.rstrip()
                job.tail.append(line)
                self.events.put(('log', job.name, line))
        finally:
            job.process.stdout.close()
            self.events.put(('exit', job.name, job.process.wait()))

    def reap(self, name):
        job = self.jobs.pop(name, None)
        if job is not None:
            self.finished[name] = job
            if len(self.finished) > 50:
                self.finished.pop(next(iter(self.finished)))
        return job

    def output(self, name):
        job = self.jobs.get(name) or self.finished.get(name)
        return list(job.tail) if job else []

    def _signal(self, job, sig):
        try:
            os.killpg(job.process.pid, sig)
            job.signals.append(sig)
        except ProcessLookupError:
            pass

    def interrupt(self, name):
        job = self.jobs.get(name)
        if job and job.process.poll() is None:
            if job.interrupted is None:
                job.interrupted = time.monotonic()
            self._signal(job, signal.SIGINT)

    def force(self, name):
        """Escalate SIGINT -> SIGTERM -> SIGKILL. Never used for motion jobs."""
        job = self.jobs.get(name)
        if not job or job.process.poll() is not None:
            return None
        if job.kind == 'motion':
            raise ValueError('Motion clients are stopped with REQUEST STOP so their cleanup runs')
        if job.interrupted is None:
            job.interrupted = time.monotonic()
        sent = [s for s in job.signals if s in self.ESCALATION]
        index = min(len(set(sent)), len(self.ESCALATION) - 1)
        sig = self.ESCALATION[index]
        self._signal(job, sig)
        return sig

    def moving(self):
        return [j for j in self.jobs.values() if j.kind == 'motion']
