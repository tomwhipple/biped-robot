"""grade.py on a walking-reference run (#263, #417; experiments/policy/shaper-train): a policy that corrects
the analytic walking controller is graded on the referee's env, where the controller runs, and walks there
what the walking record says it walks; the bench-robot chain, which gave it a stopped clock, refuses it.

Runs the walk candidate as deployed (tracked in firmware/deployed: R7 seed 84 d1 on controller analytic7)."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
for p in ("experiments/policy/shaper-train", "experiments/policy/stand-still", "experiments/policy/rca",
          "link", "sim", "sim/mjx"):
    sys.path.insert(0, os.path.join(ROOT, p))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import grade as G  # noqa: E402

RUN = "cf7_r7_labc_s128r24d1"
LEGS_RUN = "robot_legs_walk16_act_s128r24"
DEPLOYED = os.path.join(ROOT, "firmware", "deployed", "runs")


@pytest.fixture(autouse=True)
def deployed_runs(monkeypatch):
    monkeypatch.setattr(G.simh, "run_root", lambda run: DEPLOYED)
    monkeypatch.setattr(G, "_REF_ENV", {})
    for k in ("GRADE_WALK_REF", "GRADE_SERVO_CHAIN", "GRADE_XML", "GRADE_ROLL_LASH", "GRADE_ROLL_SERIES",
              "GRADE_PLANT_TERMS", "GRADE_ONE_YIELD", "DQ_OBS_WINDOW", "COMPASS", "ONLY"):
        monkeypatch.delenv(k, raising=False)


def test_the_env_is_the_runs_own():
    env, _ = G.ref_env(RUN, 11.0)
    assert env.walk_ref == "analytic7" and env._wr_K["wz_max"] == 0.5      # the controller, with its turn cap
    assert env.walk_ref_feedback and env.fw_shaper_hz == 8.0                # nothing taken off the run's chain
    assert len(env.held_joints) == 5 and "v6ar_meas_sole" in G.simh.ESA._xml(G.run_config(RUN))
    assert env.act_lag_hz == 4.24                                           # servo chain `measured`


def test_it_walks_what_the_walking_record_says():
    """The record's in-range probe (walk_speed_probe, 0.12 m/s for 10 s, chain `measured`: 0 falls, 1.00 m
    over its 8 seeds) on two of those seeds, against the probe itself. The probe reads its travel one tick
    before the end."""
    import walk_speed_probe as W
    env, act = G.ref_env(RUN, W.SECS)
    m = float(env.model.body_mass.sum())
    sched = [(0.0, G.STAND_CMD), (1.0 + G.DT, G.walk(0.12))]                # first walking tick: t = 1.0 s
    for s in (0, 3):
        want = G.simh._EP.run_one(env, act, W.factory(0.12), 100 * s + 7, False, float(env._nominal_h), m)
        got = G.episode_ref(dict(run=RUN, cmd_schedule=sched), s, W.SECS)
        assert got["referee_seed"] == 100 * s + 7 and not want["fell"] and not got["fell"]
        assert got["dx"] == pytest.approx(want["metrics"]["dx"], abs=0.006)
        assert 0.8 < got["dx"] < 1.2


def test_the_policy_acts_and_zero_holds_it():
    p = dict(run=RUN, cmd_schedule=G.follow_probes()["follow turn +0.3"]["cmd_schedule"], follow=True)
    a = G.episode_ref(p, 0, 9.0)["compass_segs"][0]
    z = G.episode_ref(dict(p, zero=True), 0, 9.0)["compass_segs"][0]
    assert a["wz"] != z["wz"] and a["wz"] > 0.15 and z["wz"] > 0.1          # both turn left; the policy matters
    assert a["ref_cmd"] == [0.0, 0.0, 0.3]


def test_the_bench_chain_refuses_it():
    """Until 2026-12-31 this chain ran it, with the controller reading a gait frequency of 0: it fell."""
    with pytest.raises(ValueError, match="episode_ref"):
        G.episode(dict(run=RUN, shaper_hz=8.0), run_s=1.0)
    assert not G.is_ref_run(LEGS_RUN)


def test_what_it_refuses(monkeypatch):
    assert G.ref_refusals(G.compass_probes()) == [] and G.ref_refusals(G.follow_probes()) == []
    assert G.ref_refusals(G.DIRS and {k: G.PROBES[k] for k in G.DIRS}) == []
    assert "push 0.4" in G.ref_refusals(G.PROBES)[0]
    monkeypatch.setenv("GRADE_PLANT_TERMS", "sag_L=6.4")
    assert "GRADE_PLANT_TERMS" in G.ref_refusals(G.compass_probes())[0]
    v = G.runs_set([RUN, "zero:" + RUN], 8.0)
    assert [x["zero"] for x in v.values()] == [False, True] and all(x["ref"] for x in v.values())
    with pytest.raises(SystemExit):
        G.runs_set([RUN, LEGS_RUN], 8.0)
    with pytest.raises(SystemExit):
        G.runs_set(["zero:" + LEGS_RUN], 8.0)


def test_commands_go_through_the_firmwares_clamp():
    env, _ = G.ref_env(RUN, 9.0)
    c = G.fw_clamp(env, (0.6, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0))
    assert c[:3] == (0.24, 0.0, 1.0)
    vx, vy = G.fw_clamp(env, (0.24, 0.25, 0.0, 1.0, 0.0, 0.0, 0.0))[:2]
    assert (vx / 0.24) ** 2 + (vy / 0.25) ** 2 == pytest.approx(1.0) and vy / vx == pytest.approx(0.25 / 0.24)
    for p in G.compass_probes().values():                                   # the compass is inside the volume
        for _, c in p["cmd_schedule"]:
            assert G.fw_clamp(env, c) == pytest.approx(c)


def test_what_the_controller_sets_out_to_walk():
    K = G.ref_env(RUN, 9.0)[0]._wr_K
    assert G.ref_command(K, G._heading(45, 0.06)) == (0.0, 0.0, 0.0)        # both axes inside the stand band
    assert G.ref_command(K, (0.24, 0.0, 0.0)) == pytest.approx((0.15, 0.0, 0.0))
    assert G.ref_command(K, (0.0, 0.0, 0.8)) == pytest.approx((0.0, 0.0, 0.5))
    vx, vy, wz = G.ref_command(K, (-0.15, 0.0, 0.4))                        # fractions 1.5 + 0.8 of the maxima
    assert (vx, vy, wz) == pytest.approx((-0.15 / 2.3, 0.0, 0.4 / 2.3))


def test_a_command_inside_the_stand_band_is_measured_by_the_follow_probes():
    n = int(9.0 / G.DT)
    sched = [(0.0, G.STAND_CMD), (1.0, G._heading(0, 0.04))]
    still = [0.0] * n
    assert G.compass_metrics(still, still, still, sched, False)["compass_segs"] == []
    s = G.compass_metrics(still, still, still, sched, False, settle=2.0, band=0.0)["compass_segs"][0]
    assert s["along"] == 0.0 and not s["hold"]
    x = np.maximum(np.arange(n) * G.DT - 1.0, 0.0) * 0.02                   # half the commanded speed
    s = G.compass_metrics(x, still, still, sched, False, settle=2.0, band=0.0)["compass_segs"][0]
    assert s["along"] == pytest.approx(0.5) and math.isclose(s["speed_ratio"], 0.5, rel_tol=1e-6)


def test_follow_table():
    e = dict(variant="v", probe="follow F 0.08", fell=False,
             compass_segs=[dict(cmd=[0.08, 0.0, 0.0], ref_cmd=[0.08, 0.0, 0.0], v_body=[0.06, 0.0], wz=0.01, along=0.75)])
    md = G.follow_table([e, dict(e, fell=True)], ["v"])
    assert "| F 0.08 |" in md and "| 0.75 | — | 1/2 |" in md
