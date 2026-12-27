"""The referee's 45-deg cable crossings of the lab world (#419): every cable from every side, beside lab_cables and in
no default list."""
import math
import os
import sys

import numpy as np
import pytest

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import world_geoms as WG  # noqa: E402

SOLE = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")


def test_the_45_deg_crossings():
    import eval_precision as EP
    world = WG.load("lab_2026_12")
    cables = {p["id"]: p for p in world["primitives"] if p["group"] == "cable"}
    xs = EP.lab_crossings_45(world)
    assert len(xs) == 4 * len(cables) == 20 and len({(c, round(y, 6)) for c, _, _, y in xs}) == 20
    for cid, ang, (x0, y0), yaw in xs:
        p = cables[cid]
        # through the cable's middle, half a metre away at the start
        along = (p["pos"][0] - x0) * math.cos(yaw) + (p["pos"][1] - y0) * math.sin(yaw)
        off = -(p["pos"][0] - x0) * math.sin(yaw) + (p["pos"][1] - y0) * math.cos(yaw)
        assert along == pytest.approx(EP.LAB_APPROACH) and off == pytest.approx(0, abs=1e-9)
        # +45: the cable runs ahead to the left; -45: ahead to the right
        assert math.degrees(p["yaw"] - yaw) % 180 == pytest.approx(ang % 180)
    first = xs[:8]
    assert {c for c, *_ in first} == set(cables) and sorted(a for _, a, *_ in first) == [-45] * 4 + [45] * 4
    # beside the old scenario, which is as it was, and in no default list
    assert [(c, a) for c, a, *_ in EP.lab_crossings(world)] == [("k1", 90), ("k1", 45), ("k5", 90), ("k5", 45)]
    assert EP.LAB_SCENARIOS == ["lab_wander", "lab_route", "lab_cables"]
    name = "lab_cables_45"
    assert name in EP._registry() and name in EP.EXTRA_SCENARIOS and name not in EP.ORDER
    assert not any(name in v for v in EP.FAMILY_SCENARIOS.values())
    assert EP._headline(name, {"crossed": {"mean": 0.5}}) == "crossed 50%"


def test_the_45_deg_scenario_runs():
    import eval_precision as EP
    env = EP.make_env({}, 2.0, True, SOLE, extra=EP.ENV_EXTRA["lab_cables_45"])
    xs = EP.lab_crossings_45(WG.load("lab_2026_12"))
    act = lambda obs: np.zeros(env.action_space.shape[0], np.float32)   # noqa: E731
    for i in (0, 1):
        res = EP.run_one(env, act, EP._registry()["lab_cables_45"][1], seed=100 * i + 7, record=False,
                         N=float(env._nominal_h), mass=float(env.model.body_mass.sum()))
        assert res["metrics"]["angle"] == xs[i][1] and res["success"] is False      # a stand does not cross
        assert res["headline"].startswith(f"{xs[i][0]}@")
