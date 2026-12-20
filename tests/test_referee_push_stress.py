"""Push-stress grade (get-up campaign, 2026-10-27).

The referee pins pushes to the hardware claim, 5 N torso shoves held one control
step at 1 % per tick, whatever the run trained with. The get-up policies pass
that at 47/48 - 48/48, yet stand only 8-12/16 at 15 N @ 2 %, so the campaign
grades push robustness on its own card: eval_precision.py --push-force/--push-prob
replace the pinned pushes, and train_mjx.py --push-force trains with them.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")


def _env(cfg_extra, nominal=False, scenario=None):
    import eval_precision as ep
    import robot_plant
    kw = robot_plant.robot_env_kwargs()
    cfg = dict(kw, precision=True, action_map="full", push_force=40.0, push_prob=0.5,
               **cfg_extra)
    return ep.make_env(cfg, 10.0, nominal, kw["xml_path"], extra=ep.ENV_EXTRA.get(scenario))


def test_push_gauntlet_still_gets_the_pinned_pushes():
    """Its ENV_EXTRA entry asks for 0.6-1.4 m/s kicks at 8 %; it has always run the standard 5 N
    shoves, and every card's push_gauntlet row was made that way."""
    import eval_precision as ep
    assert ep.ENV_EXTRA["push_gauntlet"] == dict(push_prob=0.08, kick_range=(0.6, 1.4))
    env = _env({"push_kick": True, "kick_range": [0.1, 1.0]}, scenario="push_gauntlet")
    assert (env.push_kick, env.push_force, env.push_prob) == (False, 5.0, 0.01)
    assert "push_gauntlet" in ep.ORDER and "push_gauntlet" in ep.FAMILY_SCENARIOS["loco"]


def test_kick_gauntlet_gets_the_kicks_its_settings_ask_for():
    import numpy as np
    want = (True, 0.0, 0.08, (0.6, 1.4))
    for cfg, nominal in (({}, False), ({}, True), ({"kick_range": [0.1, 1.0]}, False),
                         ({"_referee_push_force": 15.0, "_referee_push_prob": 0.02}, False)):
        env = _env(cfg, nominal, scenario="kick_gauntlet")
        assert (env.push_kick, env.push_force, env.push_prob, tuple(env.kick_range)) == want
    # and they land: a tick that draws a kick moves the torso 0.6-1.4 m/s off the same tick without
    a, b = (_env({}, nominal=True, scenario="kick_gauntlet") for _ in range(2))
    a.push_prob, b.push_prob = 1.0, 0.0
    for e in (a, b):
        e.reset(seed=3)
        e.step(np.zeros(e.action_space.shape[0], np.float32))
    dv = float(np.hypot(*(a.data.qvel[:2] - b.data.qvel[:2])))
    assert 0.3 < dv < 1.6


def test_kick_gauntlet_is_opt_in():
    import eval_precision as ep
    assert "kick_gauntlet" in ep._registry() and "kick_gauntlet" in ep.EXTRA_SCENARIOS
    assert "kick_gauntlet" not in ep.ORDER + ep.LAB_SCENARIOS
    assert not any("kick_gauntlet" in v for v in ep.FAMILY_SCENARIOS.values())
    assert ep._headline("kick_gauntlet", {"distance": {"mean": 1.0}}) == "d=1.0m"


def test_referee_pins_the_hardware_claim_pushes_whatever_the_run_trained_with():
    env = _env({})
    assert (env.push_force, env.push_prob) == (5.0, 0.01)


def test_push_stress_replaces_the_pinned_pushes():
    env = _env({"_referee_push_force": 15.0, "_referee_push_prob": 0.02})
    assert (env.push_force, env.push_prob) == (15.0, 0.02)


def test_nominal_grade_has_no_pushes_even_under_stress_flags():
    env = _env({"_referee_push_force": 15.0, "_referee_push_prob": 0.02}, nominal=True)
    assert (env.push_force, env.push_prob) == (0.0, 0.0)


def test_trainer_passes_push_force_to_the_env():
    import train_mjx as T
    base = ["--robot", "--robot-arms", "--precision", "--family", "getup"]
    kw0 = T.build_env_kw(T.make_parser().parse_args(base))
    assert "push_force" not in kw0 and kw0["push_kick"]      # the preset kicks
    kw = T.build_env_kw(T.make_parser().parse_args(
        base + ["--push-prob", "0.02", "--push-force", "15"]))
    assert (kw["push_force"], kw["push_prob"], kw["push_kick"]) == (15.0, 0.02, False)
