"""sim/catch_step_v9.py (#417): the catch-step analysis behind docs/design-v6/2026-12-22-v9-catch-step.md.

No rollout runs here: the statics and the ledger are checked against closed forms, the scripted step's
inverse kinematics on the standing plant, and the probe's bookkeeping on made-up rows.
"""
import datetime
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import catch_step_v9 as C  # noqa: E402

CFG = dict(w_upright=0.8, w_orientation=1.0, w_track_v=2.0, w_feet_phase=2.0, swing_height=0.025, feet_phase_s2=0.002,
           w_mimic=1.5, mimic_lift=0.02, w_joint_speed=0.2, joint_speed_soft_dps=120.0, w_qacc=4e-5)


@pytest.fixture(scope="module")
def plant():
    import mujoco
    import paths
    m = mujoco.MjModel.from_xml_path(paths.resolve_plant(C.PLANTS["v9"]))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return m, d


def test_whole_com_is_right_after_a_mass_draw_and_subtree_com_is_not():
    import mujoco
    import paths
    m = mujoco.MjModel.from_xml_path(paths.resolve_plant(C.PLANTS["v9"]))
    d = mujoco.MjData(m)
    d.qpos[0] = 3.0                                     # a spawn 3 m from the world origin
    mujoco.mj_forward(m, d)
    np.testing.assert_allclose(C.whole_com(m, d), d.subtree_com[1], atol=1e-6)
    m.body_mass[m.body("torso").id] *= 1.25             # as the envs' randomisation does
    mujoco.mj_forward(m, d)
    assert abs(C.whole_com(m, d)[0] - 3.0) < 0.01
    assert abs(d.subtree_com[1][0] - 3.0) > 0.3         # scaled about the origin


def test_pendulum_forms():
    tc = C.time_constant(0.34)
    assert tc == pytest.approx(0.1862, abs=1e-4)
    assert C.capture_point(0.01, 0.2, 0.34) == pytest.approx(0.01 + 0.2 * tc)
    # an overshoot of latest_start grows to exactly the reach during the swing
    assert C.latest_start(tc, 0.3, 0.1) * math.exp(0.3 / tc) == pytest.approx(0.1)
    assert C.kick_survival(1.0 - math.exp(-1.0), 0.5, 10.0) == pytest.approx(0.2)
    assert C.uniform_share_above(0.0, 1.0, 0.25) == pytest.approx(0.75)


def test_reward_forms():
    assert C.feet_phase_mean(0.02, 0.02, 0.002) == 1.0
    assert C.feet_phase_mean(0.0, 0.03, 0.002) < C.feet_phase_mean(0.0, 0.02, 0.002) < 1.0
    assert C.lean_cost(0.0, CFG) == 0.0
    s, c = math.sin(math.radians(15)), math.cos(math.radians(15))
    assert C.lean_cost(15.0, CFG) == pytest.approx(0.8 * (1 - c) + s * s)
    assert C.lean_cost(15.0, dict(CFG, w_pitch_hinge=20.0)) == pytest.approx(
        C.lean_cost(15.0, CFG) + 20.0 * math.radians(10) ** 2)
    assert C.speed_pay(0.1, CFG) == pytest.approx(20.0)


def test_lift_ledger_charges_speed_only_past_the_soft_limit():
    def ref(h, ph):
        return np.array([20.0 * h * max(0.0, math.sin(ph))])

    slow, on, fast = C.lift_ledger(ref, CFG, 0.75, [0.005, 0.02, 0.05])
    assert slow["speed"] == 0.0 and on["speed"] == 0.0 and fast["speed"] < 0.0
    assert on["mimic"] == pytest.approx(CFG["w_mimic"])
    assert fast["peak_dps"] == pytest.approx(math.degrees(20 * 0.05 * 2 * math.pi * 0.75), rel=0.02)


def test_trace_row_reads_lean_and_landings():
    n = 200
    t = 0.02 * np.arange(1, n + 1)
    con = np.ones(n, bool)
    con[100:110] = False                                # lands at tick 110
    tr = dict(t=t, x=0.1 * t, y=0 * t, yaw=0 * t, up_z=np.full(n, math.cos(math.radians(8))), con_l=con,
              foot_dx=np.full(n, 0.03), meta=dict(fell=False, seed=7))
    r = C.trace_row(tr, tc=0.2)
    assert r["lean"] == pytest.approx(8.0)
    assert len(r["landings"]) == 1
    assert r["landings"][0][1:] == pytest.approx((0.03, 0.03 + C.TOE - 0.02))


def test_scripted_step_lands_the_sole_level_ahead_of_the_com(plant):
    import mujoco
    m, d = plant
    env = SimpleNamespace(model=m, data=d, control_dt=0.02, _sole_gids=[m.geom("L_sole").id, m.geom("R_sole").id],
                          _servo_names=[m.joint(j).name for j in range(1, m.njnt)])
    env._sole_z0 = float(d.geom_xpos[env._sole_gids[0]][2])
    st = C.ScriptedStep(env, 0, 0.10)
    for _ in range(st.n):
        q = st.targets()
    e = mujoco.MjData(m)
    e.qpos[:] = d.qpos
    for i, v in zip(st.idx, q):
        e.qpos[m.jnt_qposadr[m.joint(env._servo_names[i]).id]] = v
    mujoco.mj_kinematics(m, e)
    p = e.geom_xpos[env._sole_gids[0]]
    assert p[0] - C.whole_com(m, d)[0] == pytest.approx(0.10, abs=0.02)
    assert abs(e.geom_xmat[env._sole_gids[0]].reshape(3, 3)[2, 0]) < 0.1


def test_night_window_and_refusal(monkeypatch):
    day = datetime.datetime(2026, 12, 22)
    assert C.night(day.replace(hour=22)) and C.night(day.replace(hour=6, minute=59))
    assert not C.night(day.replace(hour=7)) and not C.night(day.replace(hour=21, minute=44))
    monkeypatch.setattr(C, "night", lambda: True)
    with pytest.raises(SystemExit, match="21:45"):
        C.main(["probe", "--run", "x"])


def test_job_runs_the_other_arms_only_on_falling_draws(monkeypatch):
    import eval_precision as EP
    calls = []

    def episode(env, act, seed, arm, vx, seconds):
        calls.append((seed, arm))
        return dict(seed=seed, arm=arm, fell=seed == 7)

    space = SimpleNamespace(shape=(3,))
    monkeypatch.setattr(C, "_env", lambda d, r, s: (SimpleNamespace(observation_space=space, action_space=space), {}, "rd"))
    monkeypatch.setattr(EP, "load_policy", lambda rd, n_obs, n_act: None)
    monkeypatch.setattr(C, "episode", episode)
    rows = C._job(("dir", "run", [7, 107], ["base", "ankle0", "clock"], 0.24, 9.0))
    assert calls == [(7, "base"), (7, "ankle0"), (7, "clock"), (107, "base")]
    assert all(r["run"] == "run" for r in rows)


def test_summary_counts_saved_draws():
    def row(seed, arm, fell, lean):
        return dict(seed=seed, arm=arm, fell=fell, lean=lean, draws=dict(ankle=-lean))

    rows = [row(s, "base", s < 2, 10.0 - s) for s in range(6)] + [row(0, "ankle0", False, 5.0), row(1, "ankle0", True, 9.0)]
    out = C.summarise(rows)
    assert "base: 2 of 6 fall" in out
    assert "ankle0   saves 1 of 2" in out
    assert "rank corr with lean -1.00" in out
