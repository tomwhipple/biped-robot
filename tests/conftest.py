"""pytest wiring for tests/ (the pre-push hook's link-tests gate).

JAX is pinned to the CPU before any test module imports it, as sim/sil's
conftest does for the SIL suite. The gates are CPU checks, and on the
training box a test that let JAX pick the GPU opened a CUDA context beside
the night campaign's run (AGENTS.md, "GPU BOUNDARY"). Subprocesses the tests
spawn inherit it. Most test modules set the same default themselves; this
covers the ones that do not. Set JAX_PLATFORMS explicitly to override.
"""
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


# tryfirst: xdist's own modifyitems hook reads the xdist_group markers to tag
# each nodeid "@<group>"; a marker added after it is silently ignored and the
# group's tests scatter over the workers.
@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config, items):
    for item in items:
        group = XDIST_GROUPS.get(item.module.__name__.rsplit(".", 1)[-1])
        if group:
            item.add_marker(pytest.mark.xdist_group(group))
