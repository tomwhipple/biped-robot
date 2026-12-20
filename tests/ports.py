"""Loopback ports for tests that must name a port before the process that uses it binds it (#416).

A twin, a console and bipedd are told their ports on the command line, so a test picks them first. Probing
that a port is free says nothing about the time until it is bound: the same test may draw it again for
something else, and so may another worker or another checkout's run. `reserve` therefore also takes a lock
on each port it hands out, kept until this process exits, and passes over every port already locked: two
tests that take their ports here never get the same one. Used by tests/ and by pi/bipedd/tests.

The locks are POSIX record locks on one file per user, byte N for port N: the kernel drops them when the
process ends, however it ends, and no child inherits them. They bind only those who ask here. What does not
is kept off by the range: keep it below the kernel's ephemeral ports (32768 up on Linux), so that no socket
bound to port 0 lands in it.
"""
import fcntl
import os
import random
import socket
import tempfile

_LOCK_FILE = os.path.join(tempfile.gettempdir(), f"robot-test-ports-{os.getuid()}.lock")
_fd = None
_pid = None
_mine: set = set()                # handed out by this process: its own record locks do not stop it


def _lock(port):
    """Take `port` for this process; False if anyone, this process included, has it already."""
    global _fd, _pid
    if _pid != os.getpid():       # the first call, or a fork, which keeps the memory and not the locks
        _fd = os.open(_LOCK_FILE, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o600)
        _pid = os.getpid()
    if port in _mine:
        return False
    try:
        fcntl.lockf(_fd, fcntl.LOCK_EX | fcntl.LOCK_NB, 1, port)
    except OSError:
        return False
    _mine.add(port)
    return True


def _unlock(port):
    fcntl.lockf(_fd, fcntl.LOCK_UN, 1, port)
    _mine.discard(port)


def _bindable(port):
    """Nobody holds the port now, as TCP or as UDP (what does not take its ports here)."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as t, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as u:
        try:
            t.bind(("127.0.0.1", port))
            u.bind(("127.0.0.1", port))
        except OSError:
            return False
    return True


def reserve(n, lo, hi):
    """The first of `n` consecutive ports in [lo, hi) that are free and, until this process exits, nobody
    else's who asks here. The search starts at a random place and covers the whole range."""
    starts = hi - lo - n + 1
    first = random.randrange(starts)
    for i in range(starts):
        base = lo + (first + i) % starts
        got = []
        for port in range(base, base + n):
            if not _lock(port):
                break
            got.append(port)
            if not _bindable(port):
                break
        else:
            return base
        for port in got:
            _unlock(port)
    raise RuntimeError(f"no {n} free ports together in {lo}-{hi}")
