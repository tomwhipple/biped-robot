"""The referee's --servo-chain (#417, 2026-12-22): the training's servo chain in the CPU env.

The default referee (eval_precision.make_env) grades with no servo dead time, the act-lag pole
pinned to 0 and no firmware goal speed. walker_env takes env_mjx's three elements under names of its
own (act_delay_type_ticks, act_lag_stages, goal_speed_slew), so a referee rebuilding from a run's
config.json never inherits them; --servo-chain turns them on.

  1. OFF: the defaults are off; make_env on a config that trained with the chain does not inherit it;
     the chain presets resolve from the run's config (train-*) or the measured constants.
  2. THE LAWS (CPU env): per-type dead time (and its per-episode draw, which draws nothing for a fixed
     range), the first-order lag, the goal speed's slew.
  3. CPU == MJX: parity_test.py R31 (`--servo-chain`), in a subprocess.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
for _p in (SIM, os.path.join(SIM, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")
XML = "bimo_biped_v6ar_meas_sole.xml"


def _cfg():
    return json.load(open(B1_CFG))


def _cpu(**kw):
    import paths
    import robot_plant
    import walker_env as W
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=False,
                imu_obs=True, latency_ms=0.0, backlash_deg=0.0, quantize_ticks=False,
                cmd_fixed=(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


def _referee(chain=None):
    import eval_precision as EP
    import paths
    cfg = _cfg()
    return EP.make_env(cfg, 10.0, False, paths.resolve_plant(cfg["xml_path"]), servo_chain=chain)


# -- 1. off and the presets ------------------------------------------------------------------
def test_defaults_off():
    import inspect
    import walker_env as W
    sig = inspect.signature(W.BimoWalkerEnv.__init__).parameters
    assert sig["act_delay_type_ticks"].default is None
    assert sig["act_lag_stages"].default == 3
    assert sig["goal_speed_slew"].default is False
    # named apart from env_mjx's, so make_env's config.json pass-through never inherits them
    cfg = _cfg()
    for k in ("act_delay_type_ticks", "act_lag_stages", "goal_speed_slew"):
        assert k not in cfg
    assert cfg["act_delay_types"] and cfg["fw_goal_speed"] and cfg["act_lag_order"] == 1


def test_referee_off_does_not_inherit_the_training_chain():
    env = _referee()
    assert env.act_delay_type_ticks is None and env._adt_lo is None
    assert env.act_lag_hz == 0.0 and env._act_lag_ep == 0.0 and env.act_lag_stages == 3
    assert not env.goal_speed_slew and not env._act_delay_vec.any()
    assert env.fw_shaper_hz == 8.0          # the firmware shaper IS inherited (it is the robot)
    assert _referee("off").act_delay_type_ticks is None


def test_chain_presets_from_the_run_config():
    import eval_precision as EP
    cfg = _cfg()
    slow = EP.servo_chain_kwargs("train-slow", cfg)
    assert slow == dict(act_lag_stages=1, act_lag_scale="sts2026", goal_speed_slew=True,
                        act_delay_type_ticks={"sts3215": (4, 4), "sts3250": (1, 1)}, act_lag_hz=2.65)
    fast = EP.servo_chain_kwargs("train-fast", cfg)
    assert fast["act_delay_type_ticks"] == {"sts3215": (2, 2), "sts3250": (0, 0)}
    assert fast["act_lag_hz"] == 8.0
    tr = EP.servo_chain_kwargs("train", cfg)
    assert tr["act_delay_type_ticks"] == {"sts3215": (2, 4), "sts3250": (0, 1)}
    assert (tr["act_lag_hz"], tr["act_lag_dr_max"]) == (2.65, 8.0)
    m = EP.servo_chain_kwargs("measured", cfg)
    assert m["act_delay_type_ticks"] == {"sts3215": (1, 1), "sts3250": (0, 0)}
    assert m["act_lag_stages"] == 1 and m["goal_speed_slew"]
    assert abs(m["act_lag_hz"] * m["act_lag_scale"]["hip_roll"] - 8.0) < 1e-9
    assert EP.servo_chain_kwargs("off", cfg) == {} and EP.servo_chain_kwargs(None, cfg) == {}
    with pytest.raises(ValueError):
        EP.servo_chain_kwargs("nope", cfg)
    bare = {k: v for k, v in cfg.items() if not k.startswith("act_")}
    with pytest.raises(ValueError):
        EP.servo_chain_kwargs("train-slow", bare)
    # no firmware shaper in the run: no goal speed (the CPU env refuses it there)
    noshp = dict(cfg, fw_shaper_hz=0.0)
    assert not EP.servo_chain_kwargs("measured", noshp)["goal_speed_slew"]
    assert "SERVO CHAIN train-slow" in EP.servo_chain_note("train-slow", cfg)


def test_referee_with_a_chain():
    env = _referee("train-slow")
    hip = np.array([n.endswith("hip_roll") for n in env._servo_names])
    assert np.all(env._act_delay_type[hip] == 1) and np.all(env._act_delay_type[~hip] == 4)
    assert env.act_lag_hz == 2.65 and env.act_lag_stages == 1 and env.goal_speed_slew
    assert np.all(env._act_lag_scale[hip] == 4.0) and np.all(env._act_lag_scale[~hip] == 1.0)
    env.reset(seed=3)
    for _ in range(5):
        _, r, term, _, _ = env.step(np.zeros(env.action_space.shape[0], np.float32))
        assert np.isfinite(r)


# -- 2. the laws -------------------------------------------------------------------------------
def test_per_type_dead_time():
    """the STS3250 hip rolls (0 ticks) serve a new target at once, the STS3215s 2 ticks later"""
    env = _cpu(act_delay_type_ticks={"sts3215": (2, 2), "sts3250": (0, 0)})
    env.reset(seed=0)
    hip = np.array([n.endswith("hip_roll") for n in env._servo_names])
    a1 = 0.4 * np.ones(env.action_space.shape[0], np.float32)
    t1 = env._to_servo(env._action_to_ctrl(a1))
    pol = np.abs(t1 - env._sdefault) > 1e-6
    env.step(a1)
    np.testing.assert_allclose(env.data.ctrl[hip], t1[hip], atol=1e-9)
    np.testing.assert_allclose(env.data.ctrl[~hip & pol], env._sdefault[~hip & pol], atol=1e-9)
    env.step(a1)
    np.testing.assert_allclose(env.data.ctrl[~hip & pol], env._sdefault[~hip & pol], atol=1e-9)
    env.step(a1)
    np.testing.assert_allclose(env.data.ctrl, t1, atol=1e-9)


def test_dead_time_draw_per_servo_and_fixed_range_draws_nothing():
    env = _cpu(act_delay_type_ticks={"sts3215": (1, 3), "sts3250": (0, 1)})
    hip = np.array([n.endswith("hip_roll") for n in env._servo_names])
    draws = []
    for s in range(8):
        env.reset(seed=s)
        d = env._act_delay_type.copy()
        assert np.all((d[hip] >= 0) & (d[hip] <= 1)) and np.all((d[~hip] >= 1) & (d[~hip] <= 3))
        draws.append(tuple(d))
    assert len(set(draws)) > 1 and len({x for t in draws for x in t}) >= 3
    a, b = _cpu(), _cpu(act_delay_type_ticks={"sts3215": (2, 2), "sts3250": (0, 0)})
    a.reset(seed=5)
    b.reset(seed=5)
    assert a.np_random.bit_generator.state == b.np_random.bit_generator.state


def test_first_order_lag():
    env = _cpu(act_lag_hz=5.0, act_lag_stages=1)
    env.reset(seed=0)
    a = 0.5 * np.ones(env.action_space.shape[0], np.float32)
    y0 = np.asarray(env._sdefault, np.float64)
    env.step(a)
    k = 1.0 - math.exp(-2.0 * math.pi * 5.0 * env.control_dt)
    want = y0 + k * (env._to_servo(env._action_to_ctrl(a)) - y0)
    np.testing.assert_allclose(env.data.ctrl, want, atol=1e-12)
    assert np.array_equal(env._lag_y[0], env._lag_y[2])
    three = _cpu(act_lag_hz=5.0)
    three.reset(seed=0)
    three.step(a)
    assert np.max(np.abs(three.data.ctrl - want)) > 1e-3       # the cascade lags further


def test_goal_speed_slews_the_set_point():
    """the served set point ends the tick at last + clip(target - last, +-v t), v = 1.25 |goal -
    present| / dt clipped to 50..3400 steps/s; it never passes the target"""
    import walker_env as W
    env = _cpu(fw_shaper_hz=50.0, goal_speed_slew=True)
    off = _cpu(fw_shaper_hz=50.0)
    env.reset(seed=0)
    off.reset(seed=0)
    a = 0.8 * np.ones(env.action_space.shape[0], np.float32)
    last = env._last_target.copy()
    q0 = np.asarray(env.data.qpos[env._sqpos], np.float64).copy()
    env.step(a)
    off.step(a)
    tgt = env.data.ctrl.copy()                  # the shaped goal (no dead time, no lag here)
    np.testing.assert_allclose(tgt, off.data.ctrl, atol=1e-12)
    v = np.clip(W._GOAL_SPEED_HEADROOM * np.abs(tgt - q0) / env.control_dt,
                W._GOAL_SPEED_FLOOR * W._TICK_RAD, W._GOAL_SPEED_MAX * W._TICK_RAD)
    t_end = env.n_substeps * env.sim_dt
    want = last + np.clip(tgt - last, -v * t_end, v * t_end)
    np.testing.assert_allclose(env._last_target, want, atol=1e-12)
    assert np.all(np.abs(env._last_target - last) <= np.abs(tgt - last) + 1e-12)
    np.testing.assert_allclose(off._last_target, tgt, atol=1e-12)   # off: a step
    with pytest.raises(AssertionError):
        _cpu(goal_speed_slew=True)               # needs the firmware shaper (or limiter)


def test_goal_speed_with_the_motion_limiter_runs():
    env = _cpu(fw_shaper_hz=10.0, fw_limit="180,3000", goal_speed_slew=True)
    env.reset(seed=1)
    for i in range(10):
        _, r, _, _, _ = env.step((0.3 * np.sin(0.3 * i) * np.ones(env.action_space.shape[0])).astype(np.float32))
        assert np.isfinite(r) and np.all(np.isfinite(env._last_target))


# -- 3. CPU == MJX -----------------------------------------------------------------------------
def test_cpu_mjx_parity():
    """sim/mjx/parity_test.py R31, in a subprocess (parity_test turns jax_enable_x64 on)."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--servo-chain"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
