"""The gate's memory measures in conftest.py (#458): parity subprocess tests in at most
conftest.PARITY_GROUPS xdist groups, and a large worker releasing memory between modules."""
import sys
import types

import pytest

import conftest


# What the grouping reads the source of. At module level: a test whose own source held the
# literal would be grouped itself.
def _runs_parity():
    return ["parity_test.py", "--some-block"]


def _mentions_parity():
    """sim/mjx/parity_test.py R0, not run here."""


class _Item:
    module = types.ModuleType("test_fake")

    def __init__(self, function, group=None):
        self.function = function
        self.markers = [pytest.mark.xdist_group(group).mark] if group else []

    def add_marker(self, marker):
        self.markers.append(marker.mark)

    def get_closest_marker(self, name):
        return next((m for m in self.markers if m.name == name), None)

    def groups(self):
        return [m.args[0] for m in self.markers if m.name == "xdist_group"]


def test_parity_tests_are_dealt_into_the_groups_in_order():
    own = _Item(_runs_parity, group="own")
    other = _Item(_mentions_parity)
    sourceless = _Item(None)
    parity = [_Item(_runs_parity) for _ in range(2 * conftest.PARITY_GROUPS + 1)]
    conftest.pytest_collection_modifyitems(None, [own, other, sourceless, *parity])
    assert own.groups() == ["own"]
    assert other.groups() == sourceless.groups() == []
    assert [i.groups() for i in parity] == [[f"parity-{k % conftest.PARITY_GROUPS}"]
                                            for k in range(len(parity))]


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
