"""data.subtree_com under randomised masses, in each engine a run trains or is graded on (2026-12-22).

MuJoCo and Warp divide the mass-weighted positions by the model's body_subtreemass, which the compiler
derives once. Mass DR rewrote body_mass only, so the CoM came out scaled about the world origin by
(drawn / compiled mass). MJX's jax pipeline sums body_mass itself and was right.
docs/design-v6/2026-12-22-subtree-com.md
"""
import os
import sys

import numpy as np
import pytest

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim", "mjx"))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402
import walker_env as W  # noqa: E402

XML = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")
XY = (2.0, -1.5)       # metres from the world origin, as a robot in the lab room


def _true_com(mass, xipos):
    return (mass[:, None] * xipos).sum(0) / mass.sum()


def _cpu_env(**kw):
    return W.BimoWalkerEnv(xml_path=XML, command_mode=True, ext_cmd=True, actuator_model="sts3215", **kw)


def _cpu_com(env):
    env.data.qpos[:2] = XY
    mujoco.mj_forward(env.model, env.data)
    b = env._torso_bid
    return env.data.subtree_com[b].copy(), _true_com(env.model.body_mass, env.data.xipos)


def test_refresh_is_the_compilers_field():
    for name in ("bimo_biped_v6legs_meas_sole.xml", "bimo_biped_v6ar.xml"):
        m = mujoco.MjModel.from_xml_path(paths.v6_plant(name))
        want = m.body_subtreemass.copy()
        W.refresh_subtree_mass(m)
        np.testing.assert_array_equal(m.body_subtreemass, want)      # bit for bit: a nominal env is unchanged
        m.body_mass[1:] *= np.linspace(0.8, 1.3, m.nbody - 1)
        W.refresh_subtree_mass(m)
        got = m.body_subtreemass.copy()
        mujoco.mj_setConst(m, mujoco.MjData(m))
        np.testing.assert_allclose(got, m.body_subtreemass, rtol=1e-14)


def test_cpu_env_com_under_mass_dr():
    env = _cpu_env(domain_rand=True, torso_mass_range=0.4, torso_com_y=0.015)
    nominal = float(env._nom_mass.sum())
    off = []
    for seed in range(4):
        env.reset(seed=seed)
        com, true = _cpu_com(env)
        np.testing.assert_allclose(com, true, atol=1e-9)
        off.append(abs(env.model.body_mass.sum() / nominal - 1.0))
    assert max(off) > 0.02       # the draws do move the total mass


def test_cpu_env_com_after_a_callers_mass_edit():
    # the card's robot plant (eval_stand_arm.apply_fitted_plant) scales the torso of a built env, then resets it
    env = _cpu_env(domain_rand=False)
    env.model.body_mass[env._torso_bid] *= 0.7
    env.reset(seed=0)
    com, true = _cpu_com(env)
    np.testing.assert_allclose(com, true, atol=1e-9)


def test_gate_terms_com():
    # apply_terms edits the masses after the reset
    d = os.path.join(HERE, "..", "experiments", "policy", "weight-transfer-gate")
    sys.path.insert(0, d)
    import gate_common as GC
    env = _cpu_env(domain_rand=False)
    env.reset(seed=0)
    GC.apply_terms(env, dict(torso_kg=0.45, pack=0.083))
    com, true = _cpu_com(env)
    np.testing.assert_allclose(com, true, atol=1e-9)


@pytest.mark.parametrize("impl", ["jax", "warp"])
def test_batched_com_under_mass_dr(impl):
    """The trainer's own batched model (BatchedEnv), each env's CoM against its drawn masses."""
    import jax
    import jax.numpy as jp
    from mujoco import mjx
    import train_mjx as T
    n = 4
    argv = ["--robot", "--xml", os.path.basename(XML), "--precision", "--mjx-impl", impl,
            "--torso-mass-range", "0.4", "--torso-com-y", "0.015", "--envs", str(n)]

    def coms(extra):
        env = T.BimoMJXEnv(**T.build_env_kw(T.make_parser().parse_args(argv + extra)))
        model, axes = T.BatchedEnv(env, env.max_steps, num_envs=n)._batched_model(n)
        q = jp.asarray(env.mj_model.qpos0).at[jp.array([0, 1])].set(jp.array(XY))
        host = env.mj_model

        def one(m):
            d = (mjx.make_data(host, impl="warp", naconmax=64 * n, njmax=200) if impl == "warp"
                 else mjx.make_data(m))
            d = mjx.forward(m, d.replace(qpos=q.astype(d.qpos.dtype)))
            return d.subtree_com[env._torso_bid], d.xipos, d.qacc
        com, xipos, qacc = (np.asarray(x) for x in jax.jit(jax.vmap(one, in_axes=(axes,)))(model))
        mass = np.asarray(model.body_mass)
        true = np.stack([_true_com(mass[i], xipos[i]) for i in range(n)])
        return np.linalg.norm(com - true, axis=1), qacc

    # the trainer's precision, whatever an earlier test in this process left on (test_rom_contacts sets x64,
    # and Warp's kernels take float32 only)
    with jax.enable_x64(False):
        err, qacc = coms([])
        stale, qacc_stale = coms(["--stale-subtree-mass"])
    assert err.max() < 1e-5
    if impl == "warp":
        assert stale.max() > 0.05       # the runs before 2026-12-22, and what the flag repeats
    else:
        assert stale.max() < 1e-5       # MJX's jax pipeline never read the field
    # the reference point only: the dynamics are the same to float32 rounding
    assert np.abs(qacc - qacc_stale).max() <= 1e-4 * np.abs(qacc).max()
