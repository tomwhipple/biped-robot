"""The correction scale at play time, the kick probes and the cable foot log (#417,
docs/design-v6/2027-01-01-walk-correction-scale.md): off, nothing changes; on, the action is scaled and nothing else."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
for p in ("experiments/policy/shaper-train", "experiments/policy/stand-still", "link", "sim", "sim/mjx"):
    sys.path.insert(0, os.path.join(ROOT, p))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import walk_cable_feet as W  # noqa: E402
import walk_room_falls as F  # noqa: E402

RUN = "cf7_r7_labc_s128r24d1"            # the candidate, tracked in firmware/deployed
DEPLOYED = os.path.join(ROOT, "firmware", "deployed", "runs")


@pytest.fixture(autouse=True)
def fresh(monkeypatch):
    monkeypatch.setattr(F, "RUN_ROOT", DEPLOYED)
    monkeypatch.setattr(F, "_ENV", {})


def test_room_falls_scales_the_action_only():
    env, a1, _ = F.build(RUN, "analytic7", "measured", "push_gauntlet")
    obs = np.asarray(env.reset(seed=7)[0], np.float32)
    K = dict(env._wr_K)
    full = a1(obs)
    env, a5, _ = F.build(RUN, "analytic7@scale=0.5", "measured", "push_gauntlet")
    assert np.array_equal(a5(obs), np.asarray(0.5 * full, np.float32)) and np.abs(full).max() > 0
    assert env._wr_K.keys() == K.keys() and all(np.array_equal(env._wr_K[k], K[k]) for k in K)


def test_grade_scales_the_action_only_when_asked(monkeypatch):
    import grade as G
    monkeypatch.setattr(G.simh, "run_root", lambda run: DEPLOYED)
    monkeypatch.setattr(G, "_REF_ENV", {})
    monkeypatch.setattr(G, "_REF_ACT", {})
    for k in ("GRADE_WALK_REF", "GRADE_SERVO_CHAIN", "GRADE_XML", "GRADE_ACTION_SCALE"):
        monkeypatch.delenv(k, raising=False)
    env, act = G.ref_env(RUN, 9.0)
    assert act is G._REF_ACT[RUN]                                            # the policy itself, no wrapper
    obs = np.asarray(env.reset(seed=7)[0], np.float32)
    monkeypatch.setenv("GRADE_ACTION_SCALE", "0.5")
    assert np.array_equal(G.ref_env(RUN, 9.0)[1](obs), np.asarray(0.5 * act(obs), np.float32))


def test_one_kick_is_the_seeds_and_comes_once():
    class Env:
        class data:
            qvel = np.zeros(6)
    class Drv:
        seed = 107
    kicks = []
    for _ in range(2):
        Env.data.qvel = np.zeros(6)
        build, _ = F.kick_factory(0.2, 0.3, None, 0.12)
        ctrl, ev = build()
        ev["_env"] = Env
        ev["_setup"](Env, Drv)
        gt = dict(x=0.0, y=0.0, yaw=0.0)
        for t in np.arange(0.0, 6.0, 0.02):
            ctrl(t, gt, ev)
            if t < 3.99:
                assert not Env.data.qvel.any()
        kicks.append(Env.data.qvel[:2].copy())
    assert np.array_equal(*kicks) and 0.2 <= math.hypot(*kicks[0]) <= 0.3


def log(path, d, cab, tilt=None, cab_d=0.5):
    """a foot log: the left foot's toe pads at d (m past the cable), its swing from 1.0 to 1.6 s and again at 2.3 s"""
    n = len(d)
    z = {k: np.zeros((n, 2), np.float32) for k in ("d_rear", "d_front", "z_heel", "z_toe", "floor", "cab", "cab_drag", "cab_d", "v")}
    z["d_front"][:, 0], z["d_rear"][:, 0] = d, d - 0.13
    z["d_front"][:, 1], z["d_rear"][:, 1] = -1.0, -1.13
    sw = np.zeros((n, 2), bool)
    for a in (0, 50, 115):
        sw[a:a + 30, 0] = True
    z["floor"][:, 0] = np.where(sw[:, 0], 0.0, 10.0)
    z["cab"][:, 0], z["cab_d"][:, 0] = cab, cab_d
    np.savez(path, fell=tilt is not None, dt=0.02, angle=90, cable="c", radius=0.0035, top=0.007, swing=sw,
             tilt=np.zeros(n) if tilt is None else tilt, **z)
    return W.episode(path)


def test_cable_steps_are_named(tmp_path):
    t = np.arange(150)
    step = -0.25 + 0.13 * np.clip(t / 30, 0, 1)                             # a free step far from the cable
    over = step + 0.16 * np.clip((t - 50) / 30, 0, 1)                       # then one onto it
    cab = np.where((t >= 82) & (t < 112), 10.0, 0.0)
    fell = np.where(t > 120, 0.5, 0.0)
    kinds = lambda e: [x["kind"] for x in e["steps"] if x["t"] < 2.0]  # noqa: E731
    assert kinds(log(tmp_path / "a.npz", over, cab)) == ["stood on"]
    e = log(tmp_path / "b.npz", over, cab, tilt=fell)
    assert e["fell"] and e["why"]["kind"] == "stood on" and e["tip"] == pytest.approx(2.42)
    assert kinds(log(tmp_path / "c.npz", over, 0.0 * cab)) == ["clean"]
    short = step + 0.10 * np.clip((t - 50) / 30, 0, 1) * 0.0 + np.where(t >= 50, 0.09, 0.0)   # jumps, then no travel
    stub = np.where((t >= 60) & (t < 70), 10.0, 0.0)
    assert kinds(log(tmp_path / "d.npz", np.where(t >= 50, short[50], step), stub, cab_d=1.4)) == ["blocked"]
