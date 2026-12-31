"""The gate's memory measures in conftest.py (#458): the parity subprocess tests
first, while the workers are small, and a large worker releasing memory between modules."""
import sys
import types

import pytest

import conftest


# What the ordering reads the source of. At module level: a test whose own source held the
# literal would be moved itself.
def _runs_parity():
    return ["parity_test.py", "--some-block"]


def _mentions_parity():
    """sim/mjx/parity_test.py R0, not run here."""


class _Item:
    module = types.ModuleType("test_fake")

    def __init__(self, function):
        self.function = function


def test_parity_tests_go_first_and_the_rest_keep_their_order():
    a, b, c = _Item(_mentions_parity), _Item(None), _Item(_mentions_parity)
    p, q = _Item(_runs_parity), _Item(_runs_parity)
    items = [a, p, b, q, c]
    conftest.pytest_collection_modifyitems(None, items)
    assert items == [p, q, a, b, c]


@pytest.fixture
def calls(monkeypatch):
    """What release_memory does, with a fake jax and no real trim."""
    done = []
    jax = types.ModuleType("jax")
    jax.clear_caches = lambda: done.append("clear_caches")
    monkeypatch.setitem(sys.modules, "jax", jax)
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(conftest, "malloc_trim", lambda: done.append("malloc_trim"))
    return done


def test_release_does_nothing_under_the_threshold(calls, monkeypatch):
    monkeypatch.setattr(conftest, "rss_gb", lambda: conftest.RELEASE_OVER_GB - 0.1)
    conftest.release_memory()
    assert calls == []


def test_release_over_the_threshold(calls, monkeypatch):
    monkeypatch.setattr(conftest, "rss_gb", lambda: conftest.RELEASE_OVER_GB + 0.1)
    conftest.release_memory()
    assert calls == ["clear_caches", "malloc_trim"]


def test_release_is_linux_only(calls, monkeypatch):
    monkeypatch.setattr(sys, "platform", "darwin")
    monkeypatch.setattr(conftest, "rss_gb", lambda: pytest.fail("no /proc off Linux"))
    conftest.release_memory()
    assert calls == []
