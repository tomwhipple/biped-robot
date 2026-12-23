"""w_feet_slip with slip_at_sole (#434): a foot is charged for how fast it moves where it stands, not for how
fast the foot body would move at the robot's CoM. On the CPU env and on both of the trainer's engines.
docs/design-v6/2026-12-23-slip-at-sole.md
"""
import json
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
ARGV = ["--robot", "--xml", os.path.basename(XML), "--precision", "--floor-contacts", "feet"]


def _cpu_env(**kw):
    return W.BimoWalkerEnv(xml_path=XML, command_mode=True, ext_cmd=True, actuator_model="sts3215",
                           domain_rand=False, **kw)


def _pose(m, pads, motion):
    """(qpos, qvel): the home pose 3 m from the world origin, moving as one rigid body, both feet on the floor.
    slide: flat, 0.2 m/s along the floor. rock: tipped 4 deg onto the toe pads, turning about their contact at
    1 rad/s. pivot: flat, turning about the vertical through the left sole's centre at 1 rad/s."""
    d = mujoco.MjData(m)
    q = m.qpos0.copy()
    q[:2] = 3.0, -2.0
    if motion == "rock":
        q[3:7] = np.cos(np.radians(2)), 0, np.sin(np.radians(2)), 0
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    r = m.geom_size[pads[0][0]][0]
    xyz = d.geom_xpos[np.array(pads).ravel()]
    q[2] -= xyz[:, 2].min() - r + 2e-4                  # the lowest pad 0.2 mm into the floor
    low = xyz[xyz[:, 2] < xyz[:, 2].min() + 1e-3]
    qv = np.zeros(m.nv)
    if motion == "slide":
        qv[:2] = 0.16, -0.12
    else:
        if motion == "rock":
            assert len(low) < len(xyz)
            w, about = np.array([0, 1.0, 0]), low.mean(0) - [0, 0, r]
        else:
            w, about = np.array([0, 0, 1.0]), d.geom_xpos[m.geom("L_sole").id]
        qv[:3] = np.cross(w, d.qpos[:3] - about)
        qv[3:6] = d.xmat[1].reshape(3, 3).T @ w         # a free joint's angular velocity is in the body frame
    return q, qv


def _charges(m, qpos, qvel, pads):
    """(at the CoM, at the sole), (2,) m/s each, from MuJoCo's own point velocities (mj_jac)."""
    d = mujoco.MjData(m)
    d.qpos[:], d.qvel[:] = qpos, qvel
    mujoco.mj_forward(m, d)
    r = m.geom_size[pads[0][0]][0]
    jac = np.zeros((3, m.nv))

    def speed(p, bid):
        mujoco.mj_jac(m, d, jac, None, p, bid)
        return np.linalg.norm((jac @ d.qvel)[:2])
    com, sole = [], []
    for gs in pads:
        bid = m.geom_bodyid[gs[0]]
        com.append(speed(d.subtree_com[1], bid))
        p = d.geom_xpos[list(gs)]
        low = p[p[:, 2] < p[:, 2].min() + W.SLIP_PAD_BAND]
        sole.append(np.mean([speed(q - [0, 0, r], bid) for q in low]))
    return np.array(com), np.array(sole)


def _check(motion, com, sole):
    if motion == "slide":
        np.testing.assert_allclose(sole, 0.2, atol=2e-5)
        np.testing.assert_allclose(com, 0.2, atol=2e-5)
    elif motion == "rock":
        assert com.min() > 0.15          # the CoM is ~0.26 m above the toes
        assert sole.max() < 1e-3
    else:
        # a foot turning on the spot does slip: 1 rad/s at the pads' mean 42 mm
        np.testing.assert_allclose(sole[0], 0.042, atol=3e-3)


@pytest.mark.parametrize("motion", ["slide", "rock", "pivot"])
def test_reading_cpu(motion):
    env = _cpu_env(slip_at_sole=True)
    env.reset(seed=0)
    q, qv = _pose(env.model, env._pad_gids, motion)
    env.data.qpos[:], env.data.qvel[:] = q, qv
    mujoco.mj_forward(env.model, env.data)
    com, sole = _charges(env.model, q, qv, env._pad_gids)
    got = env._sole_slip()
    _check(motion, com, got)
    np.testing.assert_allclose(got, sole, atol=1e-6)
    env.model.body_subtreemass[:] *= 0.9          # a stale CoM (--stale-subtree-mass) does not reach it
    mujoco.mj_forward(env.model, env.data)
    np.testing.assert_allclose(env._sole_slip(), sole, atol=1e-6)


@pytest.mark.parametrize("impl", ["jax", "warp"])
def test_reading_mjx(impl):
    import jax
    import jax.numpy as jp
    from mujoco import mjx
    import train_mjx as T
    with jax.enable_x64(False):
        env = T.BimoMJXEnv(**T.build_env_kw(T.make_parser().parse_args(
            ARGV + ["--slip-at-sole", "--mjx-impl", impl])))
        m = env.mj_model

        @jax.jit
        def read(q, qv):
            d = (mjx.make_data(m, impl="warp", naconmax=64, njmax=200) if impl == "warp"
                 else mjx.make_data(env.model))
            return env._sole_slip(mjx.forward(env.model, d.replace(qpos=q, qvel=qv)))
        for motion in ("slide", "rock", "pivot"):
            q, qv = _pose(m, env._pad_gids, motion)
            com, sole = _charges(m, q, qv, env._pad_gids)
            got = np.asarray(read(jp.asarray(q, jp.float32), jp.asarray(qv, jp.float32)))
            _check(motion, com, got)
            np.testing.assert_allclose(got, sole, atol=2e-5)


@pytest.mark.parametrize("motion", ["slide", "rock", "pivot"])
def test_reward_cpu(motion):
    """The reward itself over five env steps from each motion: off is the old formula, on the sole's reading."""
    def run(**kw):
        env = _cpu_env(gait_clock=True, **kw)
        env.reset(seed=0)
        env.data.qpos[:], env.data.qvel[:] = _pose(env.model, env._pad_gids, motion)
        mujoco.mj_forward(env.model, env.data)
        out = []
        for _ in range(5):
            r = env.step(np.zeros(env.action_space.shape, np.float32))[1]
            con = np.array(env._foot_contacts(), float)
            old = np.linalg.norm(env.data.cvel[list(env._foot_bids), 3:5], axis=1)
            sole = (W.sole_slip_speed(env.data.cvel[list(env._foot_bids)], env.data.subtree_com[1],
                                      env.data.geom_xpos[np.array(env._pad_gids)],
                                      env.model.geom_size[env._pad_gids[0][0]][0]))
            out.append((r, con @ old, con @ sole, con.sum()))
        return np.array(out).T
    r0, old, sole, con = run(w_feet_slip=0.0)
    r_def = run(w_feet_slip=0.5)[0]
    r_off = run(w_feet_slip=0.5, slip_at_sole=False)[0]
    r_on = run(w_feet_slip=0.5, slip_at_sole=True)[0]
    assert con.any()
    np.testing.assert_array_equal(r_def, r_off)
    np.testing.assert_allclose(r0 - r_off, 0.5 * old, atol=1e-5)
    np.testing.assert_allclose(r0 - r_on, 0.5 * sole, atol=1e-5)


@pytest.mark.parametrize("impl", ["jax", "warp"])
def test_reward_mjx(impl):
    """The trainer's step on the same state with the flag off and on: the rewards differ by the two readings."""
    import jax
    import jax.numpy as jp
    import train_mjx as T
    with jax.enable_x64(False):
        def make(extra):
            return T.BimoMJXEnv(**{**T.build_env_kw(T.make_parser().parse_args(
                ARGV + ["--mjx-impl", impl] + extra)), "domain_rand": False, "push_prob": 0.0})
        off, on = make([]), make(["--slip-at-sole"])
        assert off.w_feet_slip == on.w_feet_slip > 0
        poses = [_pose(off.mj_model, off._pad_gids, k) for k in ("slide", "rock", "pivot")]
        q, qv = (jp.asarray(np.stack(x), jp.float32) for x in zip(*poses))

        def one(q, qv):
            s = off.reset(jax.random.PRNGKey(0))
            s = s._replace(data=s.data.replace(qpos=q, qvel=qv))
            a = jp.zeros(off.action_size)
            s0, s1 = off.step(s, a), on.step(s, a)
            d = s0.data
            com = jp.linalg.norm(d.cvel[jp.array(off._foot_bids), 3:5], axis=1)
            con = off._foot_contacts(d).astype(jp.float32)
            return s0.reward, s1.reward, con @ com, con @ on._sole_slip(d), con
        r0, r1, com, sole, con = (np.asarray(x) for x in jax.jit(jax.vmap(one))(q, qv))
    assert con.any(axis=1).all()
    np.testing.assert_allclose(r1 - r0, off.w_feet_slip * (com - sole), atol=2e-5)
    assert np.abs(r1 - r0)[1] > 1e-3         # the rocking robot


def test_config_and_old_runs():
    """The option is written to config.json only when it is on; the distil and the CPU referee read both kinds."""
    import distill_student as D
    import eval_precision as E
    import train_mjx as T
    old = T.build_env_kw(T.make_parser().parse_args(ARGV))
    new = T.build_env_kw(T.make_parser().parse_args(ARGV + ["--slip-at-sole"]))
    assert "slip_at_sole" not in old
    assert new == {**old, "slip_at_sole": True}
    for kw, want in ((old, False), (new, True)):
        cfg = json.loads(json.dumps(kw))
        assert T.BimoMJXEnv(**D.env_kwargs(cfg, "jax", 2)).slip_at_sole is want
        assert E.make_env(cfg, 2.0, True, XML).slip_at_sole is want


def test_needs_pads():
    spec = mujoco.MjSpec.from_file(XML)
    for g in list(spec.geoms):
        if "_pad_" in g.name:
            g.name = g.name.replace("_pad_", "_dot_")
    spec.compile()
    xml = os.path.join(os.path.dirname(XML), f"_nopads_{os.getpid()}.xml")
    try:
        with open(xml, "w") as f:
            f.write(spec.to_xml())
        with pytest.raises(ValueError, match="sole pads"):
            W.BimoWalkerEnv(xml_path=xml, command_mode=True, ext_cmd=True, actuator_model="sts3215",
                            slip_at_sole=True)
    finally:
        os.remove(xml)
