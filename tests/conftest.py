"""pytest wiring for tests/ (the pre-push hook's link-tests gate).

JAX is pinned to the CPU before any test module imports it, as sim/sil's
conftest does for the SIL suite. The gates are CPU checks, and on the
training box a test that let JAX pick the GPU opened a CUDA context beside
the night campaign's run (AGENTS.md, "GPU BOUNDARY"). Subprocesses the tests
spawn inherit it. Most test modules set the same default themselves; this
covers the ones that do not. Set JAX_PLATFORMS explicitly to override.
"""
import ctypes
import gc
import inspect
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # `import paths`
os.environ.setdefault("JAX_PLATFORMS", "cpu")
# torch too (test_mac_train): its trainer runs on the CPU, but torch.accelerator
# still opens a CUDA context, which OOMs whenever ollama holds the 12 GB card
# (2026-11-03: 11.6 GB, all three mac_train tests errored at setup). The gates
# are CPU checks; set CUDA_VISIBLE_DEVICES explicitly to override.
os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")


import ports


def free_udp_ports(n=4):
    """The first of `n` consecutive ports that are this process's until it exits.

    Tests that spawn a twin and a console need ports they can name up front.
    Fixed ones collide when two pytest runs overlap (the pre-push hook in two
    worktrees at once, #148), and the twins bind with SO_REUSEADDR so a
    collision splits the packet stream instead of failing. ports.reserve keeps
    every other test, xdist worker and checkout off them (#416).
    """
    return ports.reserve(n, 20000, 32000)


# --- pytest-xdist: tests that must share one worker (make pytest: --dist loadgroup) ---
# Test modules whose tests cannot run on two workers at once, by module name.
# Everything else is isolated per test (tmp_path, ephemeral or per-worker
# ports); the audit is in the PR for #329. With one process (PYTEST_WORKERS=0)
# the groups change nothing.
XDIST_GROUPS = {
    # fixed UDP ports 4491/4492 (arm_script --port/--tlm-port)
    "test_robot_prep": "fixed-udp-4491",
    # infra/night shell scripts: fake night dirs, but the scripts' own flock /
    # detached-runner behaviour is timing-sensitive; one worker runs them in turn
    "test_night_continue": "infra-night",
}


import pytest


def runs_parity_test(item):
    """Whether the test function's source names parity_test.py as a string literal."""
    function = getattr(item, "function", None)
    if function is None:
        return False
    source = inspect.getsource(function)
    return '"parity_test.py"' in source or "'parity_test.py'" in source


# tryfirst: xdist's own modifyitems hook reads the xdist_group markers to tag
# each nodeid "@<group>"; a marker added after it is silently ignored and the
# group's tests scatter over the workers.
@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config, items):
    for item in items:
        group = XDIST_GROUPS.get(item.module.__name__.rsplit(".", 1)[-1])
        if group:
            item.add_marker(pytest.mark.xdist_group(group))
    # The tests that run sim/mjx/parity_test.py go first (#458). Each holds 3 to 6 GB in its subprocess, and
    # a worker is small only until it has run jax itself: late in the run, eight such pairs took 75 GB.
    # Dealt into xdist groups instead, they took less memory, but one worker finished its group alone, 8 min or more late.
    # (A stable sort: the same order on every worker, which xdist needs.)
    items.sort(key=lambda item: not runs_parity_test(item))


# --- memory: a worker gives back what a finished module left behind (#458) ---
# A worker that has run jax-heavy modules keeps their compiled programs, and glibc keeps much of the
# memory freed since. Released only when the process is large: clearing makes later tests compile
# again (done after every test that grew the process, it cost a third of the run's time).
RELEASE_OVER_GB = 4.0


def rss_gb():
    """This process's resident set (Linux)."""
    with open("/proc/self/statm") as f:
        return int(f.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 2**30


def malloc_trim():
    ctypes.CDLL("libc.so.6").malloc_trim(0)


def release_memory():
    """Over RELEASE_OVER_GB: collect, drop jax's compiled programs, trim the heap. Linux only."""
    if not sys.platform.startswith("linux") or rss_gb() <= RELEASE_OVER_GB:
        return
    gc.collect()
    if "jax" in sys.modules:        # never imported for this
        sys.modules["jax"].clear_caches()
        gc.collect()
    malloc_trim()


# wrapper: the code after the yield runs once the module's fixtures are torn down.
@pytest.hookimpl(wrapper=True)
def pytest_runtest_protocol(item, nextitem):
    result = yield
    if nextitem is None or nextitem.module is not item.module:
        release_memory()
    return result
