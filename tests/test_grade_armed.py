"""grade.py on an armed (17-joint) plant (#417; experiments/policy/shaper-train): a policy over the 12
leg joints runs its probes with the neck and arms held, on every grading plant (A-E); the legs-only
bench robot's torso numbers stay off that body; the legs-only path is as it was.

Runs the deployed legs policy (tracked in firmware/deployed) from the zero pose, so it needs neither
sim/runs nor the gitignored flight recordings."""
import json
import math
import os
import sys

import mujoco
import numpy as np
import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
for p in ("experiments/policy/shaper-train", "experiments/policy/stand-still", "experiments/policy/rca",
          "link", "sim", "sim/mjx"):
    sys.path.insert(0, os.path.join(ROOT, p))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import grade as G  # noqa: E402
import paths  # noqa: E402
import robot_plant  # noqa: E402

RUN = "robot_legs_walk16_act_s128r24"
DEPLOYED = os.path.join(ROOT, "firmware", "deployed", "runs")
ARMED = paths.v6_plant("bimo_biped_v6ar_meas.xml")
LEGS = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")
HELD = {"neck_yaw": 0.0, "L_shoulder": -15.0, "L_elbow": -95.0, "R_shoulder": -15.0, "R_elbow": -95.0}
PLAY = "play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0"
PLANTS = {"A": {}, "B": {"GRADE_PLANT_TERMS": PLAY},
          "C": {"GRADE_PLANT_TERMS": PLAY + ",sole_in_L=8,sole_in_R=-12"},
          "D": {"GRADE_PLANT_TERMS": "sag_L=6.4,sag_R=2.9"},
          "E": {"GRADE_ROLL_SERIES": "L_hip=10.3,L_ankle=11.3"}}


@pytest.fixture
def grade_on(monkeypatch):
    """grade_on(xml, env vars) -> (spec, the list the episode's env lands in)."""
    monkeypatch.setitem(G.S._Q0, "q", np.zeros(12))      # not the recorded stand2 pose
    monkeypatch.setattr(G.simh, "run_root", lambda run: DEPLOYED)
    for k in ("GRADE_ROLL_LASH", "GRADE_ROLL_SERIES", "GRADE_PLANT_TERMS", "DQ_OBS_WINDOW",
              "GRADE_ONE_YIELD"):
        monkeypatch.delenv(k, raising=False)
    envs = []
    build0 = G.simh.build

    def build(*a, **k):
        out = build0(*a, **k)
        envs.append(out[0])
        return out
    monkeypatch.setattr(G.simh, "build", build)

    def on(xml, plant=None):
        monkeypatch.setattr(G.simh.ESA, "_xml", lambda cfg: xml)
        for k, x in (plant or {}).items():
            monkeypatch.setenv(k, x)
        return dict(run=RUN, shaper_hz=8.0, stand_phase=G.P2, clock="coast"), envs
    return on


def _deployed_cfg():
    return json.load(open(os.path.join(DEPLOYED, RUN, "config.json")))


def _xml_mass(xml):
    return float(mujoco.MjModel.from_xml_path(xml).body_mass.sum())


def test_a_legs_run_gets_the_neck_and_arms_held_only_where_the_plant_has_them():
    cfg = _deployed_cfg()
    assert not cfg.get("held_joints")
    assert robot_plant.hold_unpoliced(cfg, LEGS) is cfg
    out = robot_plant.hold_unpoliced(cfg, ARMED)
    assert out["held_joints"] == HELD and not cfg.get("held_joints")      # a copy
    kp = out["servo_kp_scale"]
    assert all(kp[n] == kp["L_hip_yaw"] for n in HELD)                     # an STS3215 at the factory P
    assert {k: kp[k] for k in cfg["servo_kp_scale"]} == cfg["servo_kp_scale"]
    own = dict(cfg, held_joints={"neck_yaw": 5.0})
    assert robot_plant.hold_unpoliced(own, ARMED) is own                   # a run's own holds stand


@pytest.mark.parametrize("plant", sorted(PLANTS))
def test_an_armed_episode_runs_on_every_grading_plant(grade_on, plant):
    spec, envs = grade_on(ARMED, PLANTS[plant])
    p = G.PROBES["stride1 0.3 robot"]
    spec.update({k: x for k, x in p.items() if k != "run_s"})
    m = G.episode(spec, seed=0, run_s=2.4)
    env = envs[-1]
    assert env._n_servo == 17 and list(env._act_names) == list(G.rec.POL)
    # the body is the XML's: the bench fit's torso x0.702 / -6.8 mm CoM are not on it
    assert float(env.model.body_mass.sum()) == pytest.approx(_xml_mass(ARMED))
    assert m["armed_body"] == dict(mass_kg=round(_xml_mass(ARMED), 3), held=HELD)
    # the hold holds, and the per-joint numbers are the legs'
    for n, deg in HELD.items():
        q = float(env.data.qpos[env._jq0 + env._sname2i[n]])
        assert abs(math.degrees(q) - deg) < 10.0, n
    assert list(m["joint_decel_by"]) == list(G.rec.POL)
    assert m["joint_decel_peak_dps2"] == pytest.approx(max(m["joint_decel_by"].values()), abs=1.0)
    assert math.isfinite(m["peak_rate"])
    # each plant's terms are live on the leg rolls, and only there
    legs = np.array([n in G.rec.POL for n in env._servo_names])
    live = {"B": lambda: env._rp_h, "C": lambda: env._rp_h, "D": lambda: env._fs_mask,
            "E": lambda: env._gate_alpha}.get(plant)
    if live:
        assert np.any(live()[legs] > 0) and not np.any(live()[~legs])


def test_the_policy_reads_its_own_joints_not_the_first_twelve_servos(grade_on):
    """The series-spring view maps servo -> policy joints (it took the first 12 servos)."""
    sys.path.insert(0, os.path.join(ROOT, "experiments", "policy", "weight-transfer-gate"))
    import gate_common as GC
    spec, envs = grade_on(ARMED)
    env = G.simh.build("fit", run=RUN, ep_s=4.0)[0]
    env.domain_rand = False
    env.reset(seed=0)
    o0 = env._obs().copy()
    i = env._sname2i["L_hip_roll"]
    alpha = np.zeros(17)
    alpha[i] = 0.5
    GC.set_series_view(env, alpha)
    env._last_target = np.array(env.data.qpos[env._sqpos], float)
    env._last_target[i] += 0.2
    d = env._obs()[:12] - o0[:12]
    assert d[env._jname2i["L_hip_roll"]] == pytest.approx(0.1, abs=2e-3)
    assert np.abs(np.delete(d, env._jname2i["L_hip_roll"])).max() < 2e-3


def test_the_bench_robots_masses_are_refused_on_an_armed_body(grade_on):
    spec, _ = grade_on(ARMED, {"GRADE_PLANT_TERMS": "torso_kg=0.4855,pack=0.083,zoff_La=0"})
    with pytest.raises(ValueError, match="pack.*torso_kg"):
        G.episode(spec, seed=0, run_s=0.2)


def test_a_policy_that_drives_the_arms_is_refused():
    class Env:
        _act_names = list(G.rec.POL) + ["L_shoulder"]
        held_joints = {"neck_yaw": 0.0}
    with pytest.raises(ValueError, match="12 leg joints"):
        G.policy_targets(Env())


def test_the_legs_only_body_is_graded_as_before(grade_on):
    """The fit's torso terms, the deployed action map and no armed note on the legs-only plant."""
    spec, envs = grade_on(LEGS)
    m = G.episode(spec, seed=0, run_s=0.2)
    env = envs[-1]
    nom = mujoco.MjModel.from_xml_path(LEGS)
    b = env._torso_bid
    assert float(env.model.body_mass[b]) == float(nom.body_mass[b]) * 0.702
    assert G.policy_targets(env) is G.rec.action_to_angles
    assert "armed_body" not in m and not env.held_joints


def test_caveats_name_the_armed_body_and_the_episodes_that_did_not_run():
    ok = dict(variant="v", probe="stand", fell=False)
    assert G.caveats([ok]) == ""
    md = G.caveats([dict(ok, armed_body=dict(mass_kg=2.482, held=HELD))])
    assert "ARMED" in md and "2.482 kg" in md and "not calibrated" in md
    md = G.caveats([ok, dict(ok, fell=True, error="ValueError('x')")])
    assert "NOT GRADED: 1 of 2" in md and "ValueError('x')" in md


# -- one yield model per plant (docs/design-v6/2026-12-23-armed-adverse-plants.md) -------------------
SAG = {"L": (3.2, 9.6), "R": (1.45, 4.35)}      # what the v9 walking recipe trains with (--footoff-sag)


def _models_on(env):
    return {k for k, on in (("sag", env._fs_theta is not None), ("play", env._rp_h is not None),
                            ("spring", env._ser_c is not None or np.any(getattr(env, "_gate_alpha", 0) > 0)))
            if on}


@pytest.mark.parametrize("xml, plant, on, replaced", [
    (ARMED, "A", {"sag"}, None), (ARMED, "B", {"play"}, ["footoff_sag"]),
    (ARMED, "C", {"play"}, ["footoff_sag"]), (ARMED, "D", {"sag"}, ["footoff_sag"]),
    (ARMED, "E", {"spring"}, ["footoff_sag"]),
    # the legs-only body as it always was, the run's own sag under B, C and E included
    (LEGS, "A", {"sag"}, None), (LEGS, "B", {"sag", "play"}, None), (LEGS, "C", {"sag", "play"}, None),
    (LEGS, "D", {"sag"}, None), (LEGS, "E", {"sag", "spring"}, None)])
def test_an_armed_plants_roll_give_replaces_the_one_the_run_trained_with(grade_on, monkeypatch, xml, plant,
                                                                         on, replaced):
    spec, envs = grade_on(xml, PLANTS[plant])
    build = G.simh.build

    def trained_with_sag(*a, **k):
        out = build(*a, **k)
        out[0].footoff_sag = dict(SAG)
        return out
    monkeypatch.setattr(G.simh, "build", trained_with_sag)
    m = G.episode(spec, seed=0, run_s=0.2)
    env = envs[-1]
    assert _models_on(env) == on
    assert m.get("replaced") == replaced
    if plant == "D":
        assert np.degrees(env._fs_theta) == pytest.approx([3.2, 1.45])      # the plant's, not the draw
    assert ("ONE YIELD MODEL" in G.caveats([dict(m, variant="v", probe="p")])) == bool(replaced)


@pytest.mark.parametrize("plant, on", [("A", {"sag"}), ("B", {"play"}), ("C", {"play"}), ("D", {"sag"}),
                                       ("E", {"spring"})])
def test_grade_one_yield_replaces_the_runs_model_on_the_legs_only_body(grade_on, monkeypatch, plant, on):
    spec, envs = grade_on(LEGS, dict(PLANTS[plant], GRADE_ONE_YIELD="1"))
    build = G.simh.build

    def trained_with_sag(*a, **k):
        out = build(*a, **k)
        out[0].footoff_sag = dict(SAG)
        return out
    monkeypatch.setattr(G.simh, "build", trained_with_sag)
    m = G.episode(spec, seed=0, run_s=0.2)
    assert _models_on(envs[-1]) == on
    assert m.get("replaced") == (None if plant == "A" else ["footoff_sag"])
    assert "armed_body" not in m
    md = G.caveats([dict(m, variant="v", probe="p")])
    assert ("ONE YIELD MODEL" in md and "GRADE_ONE_YIELD=1 on the legs-only body" in md) == (plant != "A")


def test_grade_one_yield_is_off_unless_asked_and_changes_nothing_when_off(grade_on, monkeypatch):
    spec, _ = grade_on(LEGS, PLANTS["C"])
    unset = G.episode(spec, seed=0, run_s=0.4)
    for off in ("", "0"):
        monkeypatch.setenv("GRADE_ONE_YIELD", off)
        assert json.dumps(G.episode(spec, seed=0, run_s=0.4), default=str) == json.dumps(unset, default=str)
    monkeypatch.setenv("GRADE_ONE_YIELD", "yes")
    with pytest.raises(ValueError, match="GRADE_ONE_YIELD"):
        G.episode(spec, seed=0, run_s=0.2)


def test_a_plant_without_a_yield_term_leaves_the_runs_own_model_on():
    class Env:
        held_joints = {"neck_yaw": 0.0}
        footoff_sag, roll_play_deg, roll_series_k = dict(SAG), None, None
    e = Env()
    assert G.one_yield(e, {"sole_in_L": 8.0}) == []
    assert e.footoff_sag == SAG


def test_what_the_plants_give_under_each_bodys_own_weight(grade_on):
    """support_statics: B, D and E are three models of one left-stance reading (4.65 deg at 0.84 N m) on
    the legs-only body; the armed body's extra hip torque moves E with the load, B and D hardly."""
    import support_statics as SS
    give = {}
    for name, xml in (("legs", LEGS), ("armed", ARMED)):
        for p in ("B", "D", "E"):
            grade_on(xml)
            give[name, p] = SS.statics(SS.build(RUN, **SS.PLANTS[p]), "L")
    os.environ.pop("GRADE_ROLL_SERIES", None)
    for p in ("B", "D", "E"):
        assert give["legs", p]["give_deg"] == pytest.approx(4.65, abs=0.8)
        assert give["armed", p]["tau_hip"] > 1.35 * give["legs", p]["tau_hip"]
    e = give["armed", "E"]
    assert e["give_hip_deg"] == pytest.approx(math.degrees(e["tau_hip"] / 10.3), rel=1e-3)
    assert e["give_deg"] > 1.35 * give["legs", "E"]["give_deg"]
    for p in ("B", "D"):
        assert give["armed", p]["give_deg"] - give["legs", p]["give_deg"] < 0.6
    # the armed body leaves the left spring pair next to no stiffness over gravity's
    assert give["legs", "E"]["margin"] > 4.0 and abs(e["margin"]) < 2.0


def test_the_records_do_not_say_whether_the_give_grows_with_the_load():
    """Why no plant is rescaled for the armed body: on neither side do the sessions tell a give that
    grows with the hip torque from a constant one."""
    sys.path.insert(0, os.path.join(ROOT, "experiments", "gear-compliance"))
    import load_law
    body = json.load(open(os.path.join(ROOT, "experiments", "gear-compliance", "body.json")))
    for s in "LR":
        f = load_law.load_law(body[s]["sessions"])
        assert f["law"] == "not identified"
        assert f["tau_hip"][2] < 0.9            # N m: the armed body asks for 1.2
