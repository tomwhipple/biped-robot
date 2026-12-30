"""The forward get-up's referee scenarios (issue #417, 2026-12-18).

Torso v9 replaced the seat push with a FORWARD get-up (sim/getup_ref_analytic.py
fwd_getup): getup_ref_v6ar_fwd_supine.npz rolls from the back onto the front and
then runs the same pike / press / rock / rise as getup_ref_v6ar_fwd_prone.npz. The
old scenarios start from the old references' poses and find the phase by a
"sit up" keyframe the new references do not have, so a forward run is graded on
recover_supine_fwd (the supine reference's first frame, phase 0) and
recover_prone_fwd (the prone reference's first frame, at the phase where the
run's OWN reference lies face down: ref_prone_phase). These pin the phase
lookup, the family dispatch (old reference -> old names, forward -> new) and
each new scenario's start state.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

SUP = "getup_ref_v6ar_fwd_supine.npz"
PRO = "getup_ref_v6ar_fwd_prone.npz"


def _end_of_flatten(npz):
    z = np.load(os.path.join(SIM, npz))
    lab = [str(x) for x in z["label"]]
    k = len(lab) - 1 - lab[::-1].index("flatten")
    return float(z["t"][k + 1]), z


def test_prone_phase_of_each_reference():
    import eval_precision as ep
    t_end, z = _end_of_flatten(SUP)
    t = ep.ref_prone_phase(SUP)
    assert abs(t - t_end) <= 0.5
    k = int(round(t / float(z["control_dt"])))
    assert ep._torso_x_up(z["qpos"][k:k + 1])[0] < -0.9       # face down there
    assert z["qpos"][k][2] < 0.08                               # and lying
    assert ep.ref_prone_phase(PRO) == 0.0                       # starts prone
    assert ep.ref_prone_phase("getup_ref_v6ar_prone_ik.npz") == 0.0
    assert ep.ref_prone_phase(None) == 0.0


def test_prone_phase_without_labels_scans_the_root(tmp_path):
    """A reference without keyframe labels: the first second it lies face
    down, low and still -- the end of the roll, not the later down-dog."""
    import eval_precision as ep
    t_end, z = _end_of_flatten(SUP)
    p = str(tmp_path / "nolabel.npz")
    np.savez(p, **{k: z[k] for k in z.files if k != "label"})
    t = ep.ref_prone_phase(p)
    assert abs(t - t_end) <= 1.0
    # a reference that never lies face down (the seat push's): no phase
    z0 = np.load(os.path.join(SIM, "getup_ref_v6ar.npz"))
    p0 = str(tmp_path / "supine_seat.npz")
    np.savez(p0, **{k: z0[k] for k in z0.files if k != "label"})
    assert ep.ref_prone_phase(p0) == 0.0


def test_family_dispatch_follows_the_reference():
    import eval_precision as ep
    old = ep.family_scenarios("getup", "getup_ref_v6ar_prone_ikc.npz")
    assert old == ep.FAMILY_SCENARIOS["getup"]
    assert {"recover_supine_ph", "recover_prone_fall"} <= set(old)
    assert ep.family_scenarios("getup", None) == ep.FAMILY_SCENARIOS["getup"]
    for npz in (SUP, PRO):
        assert ep.ref_is_forward(npz)
        new = ep.family_scenarios("getup", npz)
        assert {"recover_supine_fwd", "recover_prone_fwd"} <= set(new)
        assert not {"recover_supine", "recover_supine_ph", "recover_prone",
                    "recover_prone_fall"} & set(new)
    assert not ep.ref_is_forward("getup_ref_v6ar_prone_ikc.npz")
    assert ep.family_scenarios("loco", SUP) == ep.FAMILY_SCENARIOS["loco"]
    assert ep.family_scenarios("all", SUP) is None
    reg = ep._registry()
    for name, secs in (("recover_supine_fwd", 62.0), ("recover_prone_fwd", 52.0)):
        assert reg[name][0] == secs and reg[name][2] is False
        assert name in ep.EXTRA_SCENARIOS and name in ep.ENV_EXTRA
        assert ep._headline(name, {"time_to_stand": {"mean": 40.0}}) == "up in 40.0s"
    # the old scenarios are untouched (old runs' cards reproduce)
    assert reg["recover_supine_ph"][0] == 32.0 and reg["recover_prone_fall"][0] == 45.0


def test_the_kneel_references_are_forward_and_match_their_sequences():
    """The low-load forward references (2026-12-30, #365): the referee treats them as forward ones,
    and the recordings are the sequences in getup_ref_analytic.py."""
    import eval_precision as ep
    import getup_ref_analytic as A
    seqs = A.sequences()
    for start in ("supine", "prone"):
        npz = f"getup_ref_v6ar_fwdk_{start}.npz"
        assert ep.ref_is_forward(npz)
        z = np.load(os.path.join(SIM, npz))
        lab = [str(x) for x in z["label"]]
        seq = seqs[f"{start}_fwdk"][1]
        assert list(dict.fromkeys(lab)) == [k[0] for k in seq]
        assert abs(len(lab) - sum(k[2] + k[3] for k in seq) / float(z["control_dt"])) <= len(seq) * 2
        assert float(z["final_up"]) > 0.99
        j = [str(x) for x in z["joint_names"]].index("L_knee")
        k = len(lab) - 1 - lab[::-1].index("kneel")
        assert abs(np.degrees(z["q"][k][j]) + 90) < 1.0
    assert ep.ref_prone_phase("getup_ref_v6ar_fwdk_prone.npz") == 0.0
    t_end, _ = _end_of_flatten("getup_ref_v6ar_fwdk_supine.npz")
    assert abs(ep.ref_prone_phase("getup_ref_v6ar_fwdk_supine.npz") - t_end) <= 0.5


def test_distill_gate_follows_the_teachers_family():
    """infra/night_distill.sh referees a student on distill_gate() (#454)."""
    import eval_precision as ep
    getup = {"train": {"family": "getup"}}
    assert ep.distill_gate({**getup, "rise_ref_npz": SUP}) == ["recover_supine_fwd", "recover_prone_fwd"]
    assert ep.distill_gate({**getup, "rise_ref_npz": "getup_ref_v6ar_prone_ikc.npz"}) == [
        "recover_supine_ph", "recover_prone_fall"]
    walk = ["walk_steps_L", "walk_steps_R", "stand_10s"]
    assert ep.distill_gate({"train": {"family": "loco"}, "walk_ref": "analytic3"}) == walk
    assert ep.distill_gate({}) == walk
    with open(os.path.join(HERE, "..", "infra", "night_distill.sh")) as f:
        assert "e.distill_gate(" in f.read()


def _env(name, npz, secs=None):
    import eval_precision as ep
    import robot_plant
    kw = robot_plant.robot_env_kwargs()
    held = {k: v for k, v in kw["held_joints"].items()
            if robot_plant._role(k) not in ("shoulder", "elbow")}
    cfg = dict(kw, held_joints=held, rise_ref_npz=npz, rise_ref_residual=0.15,
               w_rise_ref=8.0, rise_ref_hold=True, precision=True, action_map="full")
    reg_secs, factory, _ = ep._registry()[name]
    env = ep.make_env(cfg, secs or reg_secs, True, kw["xml_path"], extra=ep.ENV_EXTRA[name])
    return env, factory


def test_scenario_setups_start_supine_and_prone():
    import eval_precision as ep
    cases = (("recover_supine_fwd", SUP, +1, 0.0),
             ("recover_supine_fwd", PRO, +1, 0.0),
             ("recover_prone_fwd", SUP, -1, ep.ref_prone_phase(SUP)),
             ("recover_prone_fwd", PRO, -1, 0.0))
    for name, npz, side, t0 in cases:
        env, factory = _env(name, npz)
        env.reset(seed=3)
        drv = ep.Driver(env, None, 3, False)
        _, ev = factory[0]()
        ev["_setup"](env, drv)
        xz = ep._torso_x_up(np.asarray(env.data.qpos)[None])[0]
        assert side * xz > 0.9, (name, npz, xz)
        assert env.data.qpos[2] < 0.1                         # lying
        assert env._rise_t0 == t0
    assert ep.ref_prone_phase(SUP) > 10.0


def test_short_replay_smoke_and_track_break():
    """2 s of each scenario with the zero action (the --ref-replay policy):
    the episode runs from the scenario's start, run_one records the phase,
    and ref_track_break reads where it left the reference."""
    import eval_precision as ep
    for name, npz in (("recover_supine_fwd", SUP), ("recover_prone_fwd", SUP)):
        env, factory = _env(name, npz, secs=2.0)
        act = np.zeros(env.action_space.shape[0], np.float32)
        res = ep.run_one(env, lambda obs: act, factory, seed=7, record=False,
                         N=float(env._nominal_h), mass=float(env.model.body_mass.sum()))
        assert not res["success"]                             # 2 s: nobody stands
        assert res["rise_t0"] == (0.0 if name == "recover_supine_fwd"
                                  else ep.ref_prone_phase(SUP))
        assert len(res["heights"]) == 100
        assert "within 10 cm" in ep.ref_track_break(npz, res)
    # a body that never leaves the floor: the break is where the reference's pelvis
    # first rises 10 cm above it (in the roll), and its keyframe label is named
    z = np.load(os.path.join(SIM, SUP))
    ts = np.arange(1, 2400) * 0.02
    fake = dict(rise_t0=0.0, heights=[(t, 0.04) for t in ts])
    k = next(int(round(t / 0.02)) for t in ts
             if abs(0.04 - z["qpos"][int(round(t / 0.02))][2]) > 0.1)
    msg = ep.ref_track_break(SUP, fake)
    assert f'"{z["label"][k]}"' in msg and str(z["label"][k]).startswith("roll"), msg
    # the same body started at the prone phase: the break moves to the pike
    t0 = ep.ref_prone_phase(SUP)
    msg = ep.ref_track_break(SUP, dict(fake, rise_t0=t0))
    assert "headpike" in msg, msg
