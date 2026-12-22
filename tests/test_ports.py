"""tests/ports.py: a port handed out is nobody else's, in this process or another, until the process ends.

Each test works inside a block this process has reserved the ordinary way, with a second copy of the module
on a lock file of its own: nothing else on the machine draws from the block meanwhile."""
import importlib.util
import os
import socket
import subprocess
import sys

import pytest
from conftest import free_udp_ports

PORTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ports.py")


@pytest.fixture
def fresh(tmp_path, monkeypatch):
    """ports.py as a process that has reserved nothing has it, its lock file in tmp_path."""
    monkeypatch.setattr("tempfile.tempdir", str(tmp_path))
    spec = importlib.util.spec_from_file_location("ports_under_test", PORTS)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _take(tmp_path, n, lo, hi):
    """Another process: take `n` ports of [lo, hi), print them, and hold them until its stdin closes."""
    code = ("import sys; sys.path.insert(0, sys.argv[1]); import ports\n"
            "n, lo, hi = map(int, sys.argv[2:])\n"
            "print(*[ports.reserve(1, lo, hi) for _ in range(n)], flush=True)\n"
            "sys.stdin.read()\n")
    return subprocess.Popen([sys.executable, "-c", code, os.path.dirname(PORTS), str(n), str(lo), str(hi)],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                            env=dict(os.environ, TMPDIR=str(tmp_path)))


def test_no_port_is_handed_out_twice(fresh):
    lo = free_udp_ports(20)
    assert sorted(fresh.reserve(1, lo, lo + 20) for _ in range(20)) == list(range(lo, lo + 20))
    with pytest.raises(RuntimeError):
        fresh.reserve(1, lo, lo + 20)


def test_blocks_do_not_overlap(fresh):
    lo = free_udp_ports(40)
    bases = [fresh.reserve(4, lo, lo + 40) for _ in range(5)]     # five always fit, wherever they fall
    taken = [b + k for b in bases for k in range(4)]
    assert len(set(taken)) == 20 and min(taken) >= lo and max(taken) < lo + 40


def test_two_processes_never_hold_the_same_port(fresh, tmp_path):
    lo = free_udp_ports(20)
    other = _take(tmp_path, 12, lo, lo + 20)
    try:
        theirs = {int(p) for p in other.stdout.readline().split()}
        assert len(theirs) == 12
        ours = {fresh.reserve(1, lo, lo + 20) for _ in range(8)}
        assert ours | theirs == set(range(lo, lo + 20))
        with pytest.raises(RuntimeError):
            fresh.reserve(1, lo, lo + 20)
    finally:
        other.communicate(timeout=10)
    # It has exited: its ports are free again.
    assert {fresh.reserve(1, lo, lo + 20) for _ in range(12)} == theirs


@pytest.mark.parametrize("kind", [socket.SOCK_DGRAM, socket.SOCK_STREAM])
def test_a_port_somebody_has_bound_is_passed_over(fresh, kind):
    lo = free_udp_ports(5)
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", lo + 2))
        got = {fresh.reserve(1, lo, lo + 5) for _ in range(4)}
        assert got == {lo, lo + 1, lo + 3, lo + 4}
        with pytest.raises(RuntimeError):
            fresh.reserve(1, lo, lo + 5)
