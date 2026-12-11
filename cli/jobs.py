"""The job limit `brio check` and `brio fit` share, and the token pool that
holds the compiles they start to it.

THE LIMIT is $BRIO_JOBS (a count from 1 to 1024), else the machine's core
count: the number of jobs that run at once over everything one command
starts - the family scripts' fixtures, every preset's build, the external
guard's and the vector needs fixture's builds and, under `brio check all`,
the ten strata running side by side.

THE POOL is a FIFO holding one byte per job slot, the GNU make jobserver's
protocol: a job takes a byte before it starts and writes it back when it
ends. What takes a byte, one per job:

  - each compile, link or guard run a family script starts
    (cli/checks/par.sh);
  - each preset's configure and build in `brio fit` and the link guard,
    each external guard build, each vector needs fixture build - the byte
    is the slot ninja runs its first job on;
  - each further job of those ninja builds, which take no -j and read
    MAKEFLAGS's --jobserver-auth=fifo:<path> (ninja 1.13 and later; an
    older ninja is given -j1 instead, and the command says so).

What takes none: the Python processes and the shells that wait on the
jobs, the banner guard, the shared-word lint, the clock lint, the vector
guard and the vector needs guard over the built images, and `ninja -t
targets`.

The process that makes the pool (the outermost `brio check` or `brio fit`)
names it to everything it starts in BRIO_JOBSERVER (read by a nested
`brio check` and by the family scripts) and in MAKEFLAGS (read by ninja),
and removes it when it ends, on TERM included.

A BYTE COMES BACK FROM EVERY HOLDER THAT LIVES TO GIVE IT. A thread of
this module gives its byte back in a `finally`; a family script's jobs and
launcher recover the bytes of their own dead jobs (cli/checks/par.sh). The
residual is a ninja killed while it holds bytes beyond its first slot:
those are lost for the rest of the run. That cannot stop the run - the
thread that started the build gives its own byte back, so the pool never
empties for good - and under `brio check all` a stratum whose `brio check`
dies by a signal fails the run at once and the others are stopped
(cli/check.py).

STOPPING. After Ctrl-C or TERM the pool is cancelled: a thread waiting for
a byte, or one that has just taken one, gives it back and starts nothing,
and every build started through Pool.run() - each in a process group of
its own, which the pool records - is sent TERM."""

import contextlib
import os
import re
import select
import shutil
import signal
import subprocess
import tempfile
import threading

ENV = "BRIO_JOBSERVER"
TOKEN = b"+"
MAX_JOBS = 1024


class Cancelled(Exception):
    """The pool was cancelled: the job was not started."""


def limit():
    """$BRIO_JOBS, else the core count; a value that is not a count from 1
    to MAX_JOBS is refused by name."""
    raw = os.environ.get("BRIO_JOBS")
    if raw is None or raw == "":
        return min(os.cpu_count() or 4, MAX_JOBS)
    if not raw.isdigit() or not 1 <= int(raw) <= MAX_JOBS:
        raise SystemExit("brio: BRIO_JOBS=%r is not a count from 1 to %d" % (raw, MAX_JOBS))
    return int(raw)


_ninja = None


def _ask_ninja():
    """(version text, reads a FIFO jobserver), asked once per process."""
    global _ninja
    if _ninja is None:
        try:
            out = subprocess.run(["ninja", "--version"], capture_output=True, text=True).stdout.strip()
        except OSError:
            out = ""
        m = re.match(r"(\d+)\.(\d+)", out)
        _ninja = (out or "unknown", bool(m) and (int(m.group(1)), int(m.group(2))) >= (1, 13))
    return _ninja


def build_args():
    """What a preset's `cmake --build` takes after `--`: nothing with a
    ninja that reads the pool, -j1 with an older one."""
    return [] if _ask_ninja()[1] else ["-j1"]


_told = False


def older_ninja_line(who):
    """The one line a process prints when the ninja cannot read the pool -
    the first time it is asked - else None."""
    global _told
    version, reads = _ask_ninja()
    if reads or _told:
        return None
    _told = True
    return "%s: ninja %s reads no jobserver (1.13 does): each build runs with -j1 on the slot it holds" % (
        who, version)


class Pool:
    """The job pool: made here, or joined when the environment names one."""

    def __init__(self):
        path = os.environ.get(ENV)
        self.owner = not (path and os.path.exists(path))
        self.dir = None
        self.kept = {}
        self.cancelled = threading.Event()
        self.lock = threading.Lock()
        self.running = set()
        self.old_term = None
        if self.owner:
            size = limit()   # refused before anything is made
            self.dir = tempfile.mkdtemp(prefix="brio-jobs-")
            path = os.path.join(self.dir, "pool")
            os.mkfifo(path, 0o600)
        self.path = path
        # Opened for reading AND writing: the FIFO never reads end-of-file
        # while this process lives, and its bytes outlive every client.
        # Non-blocking: take() waits in select(), so a cancel is seen.
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        if self.owner:
            self.size = size
            os.write(self.fd, TOKEN * size)
            self.kept = {k: os.environ.get(k) for k in (ENV, "MAKEFLAGS")}
            os.environ[ENV] = path
            os.environ["MAKEFLAGS"] = "-j%d --jobserver-auth=fifo:%s" % (size, path)
            if threading.current_thread() is threading.main_thread():
                # TERM unwinds like Ctrl-C, so the code that removes the
                # FIFO runs.
                self.old_term = signal.signal(signal.SIGTERM, raise_terminated)

    def cancel(self):
        """No byte is handed out from now on, and every command started
        through run() is stopped: TERM to its process group (a session
        of its own that run() made, no other)."""
        self.cancelled.set()
        with self.lock:
            running = list(self.running)
        for proc in running:
            _stop(proc)

    def run(self, args, **kw):
        """subprocess.run(args, capture_output=True, text=True, **kw) in a
        session of its own, stopped by cancel(); a CompletedProcess."""
        proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                start_new_session=True, **kw)
        with self.lock:
            self.running.add(proc)
        try:
            if self.cancelled.is_set():
                _stop(proc)
            out, err = proc.communicate()
        finally:
            with self.lock:
                self.running.discard(proc)
            if proc.poll() is None:
                _stop(proc)
                proc.wait()
        return subprocess.CompletedProcess(args, proc.returncode, out, err)

    def take(self):
        """One byte from the pool, waiting while there is none; Cancelled
        when the pool is, before or just after the byte is taken."""
        while True:
            if self.cancelled.is_set():
                raise Cancelled()
            ready, _, _ = select.select([self.fd], [], [], 0.5)
            if not ready:
                continue
            try:
                token = os.read(self.fd, 1)
            except BlockingIOError:   # another thread took it
                continue
            if self.cancelled.is_set():
                self.give(token)
                raise Cancelled()
            return token

    def give(self, token):
        os.write(self.fd, token)

    @contextlib.contextmanager
    def slot(self):
        """The body runs holding one slot, given back on every way out."""
        token = self.take()
        try:
            yield
        finally:
            self.give(token)

    def close(self):
        os.close(self.fd)
        if self.owner:
            for k, v in self.kept.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v
            if self.old_term is not None:
                signal.signal(signal.SIGTERM, self.old_term)
            shutil.rmtree(self.dir, ignore_errors=True)


def _stop(proc):
    """TERM to the process group of a command run() started."""
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass


def raise_terminated(signum, frame):
    """A SIGTERM handler: unwind as an exit with the signal's status."""
    raise SystemExit(128 + signum)


@contextlib.contextmanager
def pool():
    """A Pool for the body's duration, cancelled when the body is left by
    an exception (Ctrl-C and TERM among them)."""
    p = Pool()
    try:
        yield p
    except BaseException:
        p.cancel()
        raise
    finally:
        p.close()


def run_each(p, items, work):
    """work(item) for every item at once, one thread each, every one taking
    its bytes from the pool `p`; the results in the items' order. When the
    caller is interrupted (Ctrl-C, TERM) or a work raises, the pool is
    cancelled before the threads are waited for, so no queued item
    starts."""
    from concurrent.futures import ThreadPoolExecutor
    ex = ThreadPoolExecutor(max_workers=max(1, len(items)))
    try:
        futures = [ex.submit(work, item) for item in items]
        results = [f.result() for f in futures]
    except BaseException:
        p.cancel()
        ex.shutdown(wait=True, cancel_futures=True)
        raise
    ex.shutdown(wait=True)
    return results
