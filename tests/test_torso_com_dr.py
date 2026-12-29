"""Vertical / sagittal torso CoM DR (2026-12-18, #417): --torso-com-z / --torso-com-x.

The v9 upper body is unweighed and the pack / Pi placement moves its CoM, so a walking
policy for the armed plant should not know one CoM height. The two flags add U(-R, R) m to
the torso body's body_ipos z / x per episode (CPU env) or per env (MJX batch), exactly like
--torso-com-y does on y. What this file pins:

  1. OFF BY DEFAULT, BIT-IDENTICAL: 0 (the default) leaves the CPU env's random stream and
     the MJX batched model exactly as before (the y draw included).
  2. THE DRAW: on, z / x land inside +-R on the torso body only, both signs, and spread;
     the y draw is the same with them on as off (they draw after it / on their own keys).
  3. THE TRAINER: train_mjx maps the flags into env_kw (-> config.json), absent when unset;
     preflight rejects a malformed value before building an env.
"""
import importlib.util
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
for _p in (SIM, os.path.join(SIM, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import robot_plant  # noqa: E402

ARMED = "bimo_biped_v6ar_meas.xml"


# ------------------------------------------------------------------------- CPU env
def _cpu_env(xml=ARMED, **kw):
    import walker_env as W
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=True,
                latency_ms=0.0, backlash_deg=0.0, push_prob=0.0, push_force=0.0, imu_obs=True,
                torso_mass_range=0.4, torso_com_y=0.015)
    base.update(robot_plant.robot_env_kwargs(xml))
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


def _ipos_after_resets(env, n=24):
    t = env._torso_bid
    out = []
    for sd in range(n):
        obs, _ = env.reset(seed=sd)
        out.append((env.model.body_ipos[t] - env._nom_ipos[t]).copy())
        out[-1] = np.r_[out[-1], obs[:4], env.model.body_mass[t]]
    return np.array(out)


def test_cpu_off_is_bit_identical():
    a = _ipos_after_resets(_cpu_env())
    b = _ipos_after_resets(_cpu_env(torso_com_z=0.0, torso_com_x=0.0))
    np.testing.assert_array_equal(a, b)
    assert np.all(a[:, 0] == 0) and np.all(a[:, 2] == 0)       # x, z untouched
    assert np.ptp(a[:, 1]) > 0.01                               # y still drawn


def test_cpu_draw_bounds_and_y_unchanged():
    off = _ipos_after_resets(_cpu_env())
    on = _ipos_after_resets(_cpu_env(torso_com_z=0.02, torso_com_x=0.01))
    dx, dy, dz = on[:, 0], on[:, 1], on[:, 2]
    assert np.abs(dz).max() <= 0.02 + 1e-12 and dz.min() < 0 < dz.max() and np.ptp(dz) > 0.02
    assert np.abs(dx).max() <= 0.01 + 1e-12 and dx.min() < 0 < dx.max() and np.ptp(dx) > 0.01
    np.testing.assert_array_equal(dy, off[:, 1])                # the y draw comes first
    env = _cpu_env(torso_com_z=0.02, torso_com_x=0.01)
    env.reset(seed=3)
    moved = np.flatnonzero(np.any(env.model.body_ipos != env._nom_ipos, axis=1))
    assert list(moved) == [env._torso_bid]


def test_cpu_draws_do_not_compound():
    env = _cpu_env(torso_com_z=0.02, torso_com_x=0.01)
    t = env._torso_bid
    for sd in range(30):
        env.reset(seed=sd)
        d = env.model.body_ipos[t] - env._nom_ipos[t]
        assert abs(d[2]) <= 0.02 + 1e-12 and abs(d[0]) <= 0.01 + 1e-12


# ------------------------------------------------------------------------- MJX batch
def _batched(xml=ARMED, n=64, **kw):
    import jax
    import train_mjx as T
    a = ("--robot --xml %s --precision --family loco --out t --envs %d --episode-seconds 2 "
         "--torso-mass-range 0.4 --torso-com-y 0.015 %s" % (xml, n, kw.pop("extra", ""))).split()
    args = T.make_parser().parse_args(a)
    env_kw = T.build_env_kw(args)
    env = T.BimoMJXEnv(**env_kw)
    wrapped = T.BatchedEnv(env, env.max_steps, num_envs=n)
    model, axes = wrapped._batched_model(n)
    del jax
    return env_kw, env, model, axes


def test_mjx_off_is_bit_identical():
    kw0, env0, m0, ax0 = _batched()
    kw1, env1, m1, ax1 = _batched(extra="--torso-com-z 0 --torso-com-x 0")
    assert "torso_com_z" not in kw0 and "torso_com_x" not in kw0
    for f in ("body_ipos", "body_mass", "body_inertia", "geom_friction"):
        np.testing.assert_array_equal(np.asarray(getattr(m0, f)), np.asarray(getattr(m1, f)))
    t = env0._torso_bid
    d = np.asarray(m0.body_ipos)[:, t] - np.asarray(env0._nom_ipos)[t]
    assert np.all(d[:, 0] == 0) and np.all(d[:, 2] == 0) and np.ptp(d[:, 1]) > 0.01


def test_mjx_draw_bounds_and_y_unchanged():
    _, env0, m0, _ = _batched()
    kw, env, m, axes = _batched(extra="--torso-com-z 0.02 --torso-com-x 0.01")
    assert (kw["torso_com_z"], kw["torso_com_x"]) == (0.02, 0.01)
    assert axes.body_ipos == 0
    t = env._torso_bid
    nom = np.asarray(env._nom_ipos)
    d = np.asarray(m.body_ipos)[:, t] - nom[t]
    assert np.abs(d[:, 2]).max() <= 0.02 + 1e-6 and d[:, 2].min() < 0 < d[:, 2].max() and np.ptp(d[:, 2]) > 0.02
    assert np.abs(d[:, 0]).max() <= 0.01 + 1e-6 and d[:, 0].min() < 0 < d[:, 0].max() and np.ptp(d[:, 0]) > 0.01
    np.testing.assert_array_equal(np.asarray(m.body_ipos)[:, t, 1], np.asarray(m0.body_ipos)[:, t, 1])
    np.testing.assert_array_equal(np.asarray(m.body_mass), np.asarray(m0.body_mass))
    other = np.delete(np.asarray(m.body_ipos), t, axis=1)
    np.testing.assert_array_equal(other, np.broadcast_to(np.delete(nom, t, axis=0), other.shape))


def test_mjx_z_alone_moves_only_z():
    _, env, m, _ = _batched(extra="--torso-com-z 0.02")
    _, _, mx, _ = _batched(extra="--torso-com-z 0.02 --torso-com-x 0.01")
    t = env._torso_bid
    np.testing.assert_array_equal(np.asarray(m.body_ipos)[:, t, 2], np.asarray(mx.body_ipos)[:, t, 2])
    assert np.all(np.asarray(m.body_ipos)[:, t, 0] == float(np.asarray(env._nom_ipos)[t, 0]))


# ------------------------------------------------------------------------- preflight
def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_t", os.path.join(HERE, "..", "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("bad", ["-0.01", "abc"])
def test_preflight_rejects_a_bad_torso_com(tmp_path, bad):
    pf = _preflight()
    pf.CODE = os.path.abspath(os.path.join(HERE, ".."))
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    jf = tmp_path / "1218220001-x"
    jf.write_text("BRANCH=sim/walk-v9\n# test\n--out torso_com_preflight_test_never_a_run --robot "
                  f"--xml {ARMED} --torso-com-z {bad}\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--torso-com-z" in x for x in e["errors"]), e
