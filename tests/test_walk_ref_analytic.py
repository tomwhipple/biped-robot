"""sim/walk_ref_analytic.py (#417): the analytic walking reference of docs/design-v6/2026-12-22-walk-ref-analytic.md.

Kinematic consistency (the joint targets put the ankles where the task-space plan says, soles flat),
the limits the record states (joint speeds, the policy range with 2 deg margin, the stance ankle,
the knee's reach), numpy == jax (the envs' two copies), the npz round trip, and a short open-loop
walk on the referee's CPU env. Version 2 (`analytic2`, section 15): numpy == jax on its own state,
the committed npz current, the halt's state machine (trigger, arming, hold, release on a command
change, back-off and brace). Version 3 (`analytic3`, section 16): numpy == jax with the arm input, the
committed npz current, the wall reaction (trigger on a shoulder deflection either way, arming, threshold,
the turn away from the pushed side, release, baseline drift) and its targets.
"""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
sys.path.insert(0, os.path.join(HERE, "..", "sim", "mjx"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import walk_ref_analytic as W  # noqa: E402

BINS = [(0.12, 0.0, 0.0), (0.15, 0.0, 0.0), (-0.08, 0.0, 0.0), (0.0, 0.08, 0.0), (0.0, -0.08, 0.0),
        (0.0, 0.0, 0.5), (0.0, 0.0, -0.5), (0.1, 0.05, 0.3)]


@pytest.fixture(scope="module")
def K():
    return W.make_consts()


@pytest.fixture(scope="module")
def plant():
    import mujoco
    import paths
    m = mujoco.MjModel.from_xml_path(paths.resolve_plant("bimo_biped_v6ar_meas_sole.xml"))
    return m, mujoco.MjData(m)


def test_constants_are_the_plants(K):
    assert K["mass"] == pytest.approx(2.499, abs=0.01)
    assert K["z_com"] == pytest.approx(0.32, abs=0.01)
    assert K["Tc"] == pytest.approx(math.sqrt(K["z_com"] / 9.81))
    assert 0.6 < K["kappa_x"] < 0.95 and 0.6 < K["kappa_y"] < 0.95


def test_ik_puts_the_ankles_on_the_plan_soles_flat(plant):
    """forward kinematics of ref_q on the plant: every ankle-roll point within 1 mm of ref_feet
    (0.1 mm but where a corner command stretches a leg into the IK's reach clip), every sole level
    and yawed as planned (sag feed-forward off: it is a joint-space push)"""
    import mujoco
    m, d = plant
    K = W.make_consts(dict(sag_L=0.0, sag_R=0.0))
    rng = np.random.default_rng(0)
    errs = []
    for _ in range(60):
        cmd = np.array([rng.uniform(-0.1, 0.15), rng.uniform(-0.1, 0.1), rng.uniform(-0.7, 0.7)])
        ph = rng.uniform(-np.pi, np.pi)
        # the reachable engagement states (eng_step): the step ramps only once the sway (crouch) is in
        e = rng.uniform(0, 2)
        eng = np.array([min(e, 1.0), max(e - 1.0, 0.0)])
        pos, yaws, pitch = W.ref_feet(K, ph, 0.75, cmd, eng)
        q = W.ref_q(K, ph, 0.75, cmd, eng, clip=False)
        d.qpos[:] = 0.0
        d.qpos[2] = 1.0
        d.qpos[3:7] = [math.cos(pitch / 2), 0, math.sin(pitch / 2), 0]
        for j, nm in enumerate(W.LEG_JOINTS):
            d.qpos[m.joint(nm).qposadr[0]] = q[j]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        for i, s in enumerate("LR"):
            anc = d.xanchor[m.joint(f"{s}_ankle_roll").id]
            errs.append(np.linalg.norm(anc - (np.array([0, 0, 1.0]) + pos[i])))
            R = d.xmat[m.body(f"{s}_foot").id].reshape(3, 3)
            assert math.degrees(math.acos(min(1.0, R[2, 2]))) < 0.05
            assert math.atan2(R[1, 0], R[0, 0]) == pytest.approx(float(yaws[i]), abs=1e-6)
    errs = np.array(errs)
    assert errs.max() < 1e-3 and np.mean(errs < 1e-6) > 0.9


def test_stand_is_the_policy_default_pose_with_the_com_over_the_soles(K, plant):
    """eng = 0 (stand): straight legs (the full map's default, all zeros) but for the trunk offset
    that centres the CoM over the soles, and the arms' folded rest"""
    q = W.ref_q(K, 0.3, 0.75, np.zeros(3), np.zeros(2))
    assert np.abs(q[[3, 9]]).max() < math.radians(10.0)      # knees near straight
    assert abs(K["x_trunk_stand"]) < 0.02


def test_limits_within_the_record(K):
    """the demands the record states: <= 180 deg/s, the policy range with 2 deg margin, the stance
    ankle within +-38 deg, the knee bent >= 15 deg (reach), at f = 0.7, 0.75, 0.8"""
    import walker_env as WE
    import mujoco
    import paths
    m = mujoco.MjModel.from_xml_path(paths.resolve_plant("bimo_biped_v6ar_meas_sole.xml"))
    names = [m.actuator(a).name for a in range(m.nu)]
    lo, hi = WE.policy_range(m, within_stops=True)
    idx = [next(i for i, n in enumerate(names) if n.endswith(j) or n == j) for j in W.LEG_JOINTS]
    lo, hi = lo[idx], hi[idx]
    for b in BINS:
        for f in (0.7, 0.75, 0.8):
            L = W.limits(K, b, f, lo, hi)
            assert L["speed"].max() <= 181.0, (b, f, L["speed"])
            assert L["margin"] >= 1.99, (b, f)
            assert L["stance_ankle"] <= 38.0, (b, f)
            assert L["knee_min_flex"] >= 15.0, (b, f)


def test_saturation_keeps_direction_and_caps(K):
    vx, vy, wz = W.saturate(K, np.array([0.3, 0.1, 0.0]))
    assert vx / K["vx_max"] + vy / K["vy_max"] == pytest.approx(1.0)
    assert vy / vx == pytest.approx(0.1 / 0.3)
    assert W.saturate(K, np.array([0.3, 0.0, 0.0]))[0] == pytest.approx(K["vx_max"])
    assert W.saturate(K, np.array([-0.3, 0.0, 0.0]))[0] == pytest.approx(-K["vx_back"])


def test_engagement_sway_first_then_step_and_back(K):
    e = np.zeros(2)
    seen = []
    for i in range(150):
        e = W.eng_step(K, e, True, 0.02)
        seen.append(e.copy())
    seen = np.array(seen)
    first_step = np.argmax(seen[:, 1] > 0)
    assert seen[first_step - 1, 0] >= 1.0 and np.all(seen[-1] == 1.0)
    for i in range(150):
        e = W.eng_step(K, e, False, 0.02)
    assert np.all(e == 0.0)


def test_left_swings_while_sin_phase_positive(K):
    ph = np.linspace(-np.pi, np.pi, 97)[:-1]
    sw, u = W.swing_u(K, ph)
    assert np.all(~sw[:, 0][np.sin(ph) < -1e-9]) and np.all(~sw[:, 1][np.sin(ph) > 1e-9])
    pos, _, _ = W.ref_feet(K, ph, 0.75, np.broadcast_to([0.12, 0, 0], (96, 3)), np.ones((96, 2)))
    zL = pos[:, 0, 2] - pos[:, 0, 2].min()
    assert zL[np.sin(ph) > 0].max() > 0.015 and zL[np.sin(ph) < 0].max() == pytest.approx(0.0, abs=1e-12)


def test_numpy_and_jax_agree(K):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        rng = np.random.default_rng(1)
        n = 64
        ph = rng.uniform(-np.pi, np.pi, n)
        f = rng.uniform(0.7, 0.8, n)
        cmd = np.stack([rng.uniform(-0.12, 0.2, n), rng.uniform(-0.1, 0.1, n), rng.uniform(-0.8, 0.8, n)], -1)
        eng = rng.uniform(0, 1, (n, 2))
        up = np.stack([rng.normal(0, 0.05, n), rng.normal(0, 0.05, n), np.ones(n)], -1)
        up /= np.linalg.norm(up, axis=-1, keepdims=True)
        gyro = rng.normal(0, 0.3, (n, 3))
        s = W.fb_init((n,))
        s_np, out_np = W.fb_step(K, s, up, gyro, ph, f, eng, 0.02)
        s_np, out_np = W.fb_step(K, s_np, up, gyro, ph, f, eng, 0.02)
        q_np = W.ref_q(K, ph, f, cmd, eng, fb=out_np)

        @jax.jit
        def go(ph, f, cmd, eng, up, gyro):
            s = W.fb_init((n,), jnp)
            s, o = W.fb_step(K, s, up, gyro, ph, f, eng, 0.02, jnp)
            s, o = W.fb_step(K, s, up, gyro, ph, f, eng, 0.02, jnp)
            return W.ref_q(K, ph, f, cmd, eng, jnp, fb=o)

        q_j = np.asarray(go(ph, f, cmd, eng, up, gyro))
        np.testing.assert_allclose(q_j, q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_npz_round_trip(K, tmp_path):
    p = W.record(str(tmp_path / "w.npz"), K)
    K2 = W.load_consts(p)
    ph = np.linspace(-3, 3, 7)
    cmd = np.broadcast_to([0.1, 0.02, 0.2], (7, 3))
    np.testing.assert_array_equal(W.ref_q(K2, ph, 0.75, cmd, np.ones((7, 2))),
                                  W.ref_q(K, ph, 0.75, cmd, np.ones((7, 2))))
    z = np.load(p)
    assert z["cycle_q"].shape == (len(W.BINS), 64, 12) and "sin(phase) > 0" in str(z["phase_convention"])


def test_committed_reference_is_current(K):
    """sim/walk_ref_v6ar.npz is what make_consts() gives today (re-record after a change)"""
    K2 = W.load_consts(os.path.join(HERE, "..", "sim", "walk_ref_v6ar.npz"))
    for k, v in K2.items():
        np.testing.assert_allclose(np.asarray(K[k], float), np.asarray(v, float), rtol=1e-9, atol=1e-12, err_msg=k)


def test_short_walk_on_the_referee_env(K):
    """open loop on the referee's CPU env (clean plant): 1 s stand, 4 s at 0.12 m/s, no fall, it
    goes forward; and with the feedback on a randomised draw"""
    r = W.rollout(K, 0, [(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0))], nominal=True)
    assert not r["fell"] and r["fwd"] > 0.25
    r = W.rollout(K, 3001, [(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0))], feedback=True)
    assert not r["fell"] and r["fwd"] > 0.25


# -- version 2 (section 15) ---------------------------------------------------------------------
@pytest.fixture(scope="module")
def K2():
    return dict(W.make_consts(), **W.V2_PARAMS)


def _v2_inputs(rng, n, K2):
    N = W.WREF_N
    s0 = rng.uniform(-0.2, 1.0, (n, W.wref_n(K2)))
    s0[:, 0:2] = np.clip(s0[:, 0:2], 0.0, 1.0)
    s0[:, 13] = rng.uniform(size=n) < 0.5
    s0[:, N] = np.clip(s0[:, N], 0.0, 1.0)
    s0[:, N + 1] = rng.uniform(-0.5, 1.0, n) * K2["hb_t"]
    s0[:, N + 5] = rng.normal(0.0, 0.08, n)
    s0[:, N + 6] = rng.uniform(0.0, 1.2, n) * K2["hb_arm"]
    cmd = rng.uniform([-0.12, -0.1, -0.8], [0.25, 0.1, 0.8], (n, 3))
    ph, f = rng.uniform(-np.pi, np.pi, n), rng.uniform(0.7, 0.8, n)
    up = rng.normal([0.0, 0.0, 1.0], 0.06, (n, 3))
    gy = rng.normal(0.0, 0.5, (n, 3))
    return s0, cmd, ph, f, up, gy


def test_v2_state_size_and_dispatch(K, K2):
    assert W.wref_n(K) == W.WREF_N == 14 and W.wref_n(K2) == 14 + W.WREF_V2_EXTRA == 21
    assert W.resolve_walk_ref("analytic2").endswith("walk_ref_v6ar_v2.npz")
    assert W.resolve_walk_ref("analytic").endswith("walk_ref_v6ar.npz")
    s0, cmd, ph, f, up, gy = _v2_inputs(np.random.default_rng(3), 16, K2)
    for fb in (False, True):
        s, q = W.wref_step(K2, s0, cmd, ph, f, up, gy, 0.02, fb)
        assert s.shape == s0.shape and q.shape == (16, 12) and np.all(np.isfinite(q))


def test_v2_numpy_and_jax_agree(K2):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy = _v2_inputs(np.random.default_rng(4), 64, K2)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K2, s0, cmd, ph, f, up, gy, 0.02, fb)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K2, *a, 0.02, fb, xp=jnp))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_v2_committed_reference_is_current(K2):
    """sim/walk_ref_v6ar_v2.npz is make_consts() + V2_PARAMS today (`record --v2` after a change)"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic2"))
    assert set(W.V2_PARAMS) <= set(Kz)
    for k, v in Kz.items():
        np.testing.assert_allclose(np.asarray(K2[k], float), np.asarray(v, float), rtol=1e-9, atol=1e-12, err_msg=k)


def _halt_run(K2, pitch_of_t, cmd_of_t, secs, dt=0.02):
    """one env through the v2 tick with the feedback on and the IMU pitched by pitch_of_t(t) (rad, +
    forward): (t, halt level h, halt timer) per tick"""
    s = W.wref_init(n=W.wref_n(K2))
    out = []
    for k in range(int(round(secs / dt))):
        t = k * dt
        p = pitch_of_t(t)
        up = np.array([math.sin(p), 0.0, math.cos(p)])
        ph = (2 * math.pi * 0.75 * t) % (2 * math.pi) - math.pi
        s, _ = W.wref_step(K2, s, np.asarray(cmd_of_t(t), float), ph, 0.75, up, np.zeros(3), dt, True)
        out.append((t, s[W.WREF_N], s[W.WREF_N + 1]))
    return np.array(out)


def _walk(t):
    return (0.12, 0.0, 0.0) if t >= 1.0 else (0.0, 0.0, 0.0)


def _lean(t):
    return -math.radians(6.0) if t >= 6.0 else 0.0


def test_v2_halt_off_by_default(K2):
    """the committed default never halts (hb_on -1 rad), even leaning back 6 deg"""
    assert K2["hb_on"] <= -1.0
    assert _halt_run(K2, _lean, _walk, 8.0)[:, 1].max() == 0.0


def test_v2_halt_triggers_holds_and_releases(K2):
    K2 = dict(K2, hb_on=-0.052)                                                  # the tested setting
    assert _halt_run(K2, lambda t: 0.0, _walk, 8.0)[:, 1].max() == 0.0          # level: never
    # a backward lean of 6 deg from t = 6 s (armed: stepping since ~1.5 s): it triggers within ~3 low-pass
    # time constants and h ramps to 1
    r = _halt_run(K2, _lean, _walk, 8.0)
    k = int(np.argmax(r[:, 1] > 0))
    assert 6.0 < r[k, 0] < 6.0 + 3 * K2["hb_lp"] + 0.1 and r[-1, 1] == pytest.approx(1.0)
    # the same lean before the arming time: nothing
    r = _halt_run(K2, lambda t: -math.radians(6.0) if 1.0 <= t < 3.0 else 0.0, _walk, 4.0)
    assert r[:, 1].max() == 0.0
    # a short lean: held hb_t after the detector recovers, then ramped back out (the retry)
    r = _halt_run(K2, lambda t: -math.radians(6.0) if 6.0 <= t < 6.6 else 0.0, _walk, 10.0)
    assert r[:, 1].max() == pytest.approx(1.0) and r[-1, 1] == 0.0
    # a command change releases it at once (the timer still running without it)
    blip = (lambda t: -math.radians(6.0) if 6.0 <= t < 6.6 else 0.0)
    turn = (lambda t: (0.12, 0.0, 0.5) if t >= 7.0 else _walk(t))
    assert _halt_run(K2, blip, _walk, 7.1)[-1, 2] > 0.0
    assert _halt_run(K2, blip, turn, 7.1)[-1, 2] == 0.0
    # backward command: never
    back = (lambda t: (-0.08, 0.0, 0.0) if t >= 1.0 else (0.0, 0.0, 0.0))
    assert _halt_run(K2, _lean, back, 8.0)[:, 1].max() == 0.0


def test_v2_halt_backs_off_and_braces(K2):
    """at h = 0 (level IMU, k_vy 1) v2 is v1's feedback reference; at h = 1 its targets are a back-off
    at hb_ret with hb_lift of the swing lift cut"""
    K2 = dict(K2, hb_on=-0.052)
    s0, cmd, ph, f, up, gy = _v2_inputs(np.random.default_rng(5), 8, K2)
    N = W.WREF_N
    cmd[:, 0] = 0.12
    up[:] = (0.0, 0.0, 1.0)
    gy[:] = 0.0
    s0[:, 0:2] = 1.0
    s0[:, 2:5] = cmd
    s0[:, N + 2:N + 5] = cmd
    s0[:, N + 5] = 0.0
    K1 = dict(K2, k_vy=1.0)
    s_off = s0.copy()
    s_off[:, N:N + 2] = 0.0
    _, q2 = W.wref_step(K1, s_off, cmd, ph, f, up, gy, 0.02, True)
    _, q1 = W.wref_step(W.make_consts(), s_off[:, :N], cmd, ph, f, up, gy, 0.02, True)
    np.testing.assert_allclose(q2, q1, atol=1e-12)
    s_on = s0.copy()
    s_on[:, N] = 1.0
    s_on[:, N + 1] = 1.0
    st, q_h = W.wref_step(K1, s_on, cmd, ph, f, up, gy, 0.02, True)
    fbs = dict(base=s_on[:, 5:7], foot=s_on[:, 7:11].reshape(-1, 2, 2), cap=s_on[:, 11:13], seeded=s_on[:, 13])
    _, fb, _, _ = W.fb_step2(K1, fbs, up, gy, ph, f, st[:, 0:2], 0.02)
    back = cmd.copy()
    back[:, 0] = -K1["hb_ret"]
    q_ref = W.ref_q(K1, ph, f, back, st[:, 0:2], fb=dict(fb, lift=1.0 - K1["hb_lift"]))
    np.testing.assert_allclose(q_h, q_ref, atol=1e-12)


def test_v2_short_walk_on_the_referee_env(K2):
    r = W.rollout(K2, 3001, [(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0))], feedback=True)
    assert not r["fell"] and r["fwd"] > 0.25


# -- version 3 (section 16): the arm servos as the wall signal ----------------------------------
ARM_REST = np.radians([-15.0, -15.0, -95.0, -95.0])     # WREF_ARM_SERVOS' rest (L sh, R sh, L el, R el)


@pytest.fixture(scope="module")
def K3():
    return dict(W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS)


def _v3_inputs(rng, n, K3):
    N = W.WREF_N
    s0, cmd, ph, f, up, gy = _v2_inputs(rng, n, dict(K3, v3=0.0))     # v2's draws on a 21-wide state
    s0 = np.concatenate([s0[:, :N], np.zeros((n, W.WREF_V3_EXTRA))], axis=1)
    s0[:, N] = rng.uniform(0.0, 1.0, n)
    s0[:, N + 1] = np.maximum(rng.uniform(-0.3, 1.0, n), 0.0) * (K3["rx_back"] + K3["rx_turn"])
    s0[:, N + 2] = np.sign(rng.uniform(-1.0, 1.0, n))
    s0[:, N + 3:N + 7] = ARM_REST + rng.normal(0.0, 0.01, (n, 4))
    s0[:, N + 7] = rng.uniform(0.0, 1.2, n) * K3["ad_arm"]
    s0[:, N + 8] = rng.uniform(size=n) < 0.8
    arm = s0[:, N + 3:N + 7] + rng.normal(0.0, 1.5 * K3["ad_thr"], (n, 4))
    return s0, cmd, ph, f, up, gy, arm


def test_v3_state_size_dispatch_and_names(K, K2, K3):
    assert W.wref_n(K3) == 14 + W.WREF_V3_EXTRA == 23 and W.wref_n(K2) == 21 and W.wref_n(K) == 14
    assert W.resolve_walk_ref("analytic3").endswith("walk_ref_v6ar_v3.npz")
    assert W.WREF_ARM_SERVOS == ("L_shoulder", "R_shoulder", "L_elbow", "R_elbow")
    s0, cmd, ph, f, up, gy, arm = _v3_inputs(np.random.default_rng(6), 16, K3)
    for fb in (False, True):
        s, q = W.wref_step(K3, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
        assert s.shape == s0.shape and q.shape == (16, 12) and np.all(np.isfinite(q))
    # v1 and v2 ignore the arm input
    s1, q1 = W.wref_step(K2, _v2_inputs(np.random.default_rng(7), 4, K2)[0], cmd[:4], ph[:4], f[:4], up[:4],
                         gy[:4], 0.02, True)
    s1a, q1a = W.wref_step(K2, _v2_inputs(np.random.default_rng(7), 4, K2)[0], cmd[:4], ph[:4], f[:4], up[:4],
                           gy[:4], 0.02, True, arm=arm[:4])
    assert np.array_equal(q1, q1a) and np.array_equal(s1, s1a)


def test_v3_numpy_and_jax_agree(K3):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm = _v3_inputs(np.random.default_rng(8), 64, K3)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K3, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K3, *a[:6], 0.02, fb, xp=jnp, arm=a[6]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_v3_committed_reference_is_current(K3):
    """sim/walk_ref_v6ar_v3.npz is make_consts() + V2_PARAMS + V3_PARAMS today (`record --v3` after a change)"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic3"))
    assert set(W.V3_PARAMS) <= set(Kz) and set(W.V2_PARAMS) <= set(Kz)
    for k, v in Kz.items():
        np.testing.assert_allclose(np.asarray(K3[k], float), np.asarray(v, float), rtol=1e-9, atol=1e-12, err_msg=k)


def _react_run(K3, arm_of_t, cmd_of_t, secs, dt=0.02):
    """one env through the v3 tick, feedback on, level IMU, the arm servos read arm_of_t(t) (rad):
    (t, h, timer, side, walked-command proxy: the state's filtered command is the operator's) per tick"""
    s = W.wref_init(n=W.wref_n(K3))
    out = []
    for k in range(int(round(secs / dt))):
        t = k * dt
        ph = (2 * math.pi * 0.75 * t) % (2 * math.pi) - math.pi
        s, _ = W.wref_step(K3, s, np.asarray(cmd_of_t(t), float), ph, 0.75, np.array([0.0, 0.0, 1.0]),
                           np.zeros(3), dt, True, arm=np.asarray(arm_of_t(t), float))
        out.append((t, s[W.WREF_N], s[W.WREF_N + 1], s[W.WREF_N + 2]))
    return np.array(out)


def _push(t0, t1, joint, deg):
    def f(t):
        a = ARM_REST.copy()
        if t0 <= t < t1:
            a[joint] += math.radians(deg)
        return a
    return f


def test_v3_reaction_triggers_backs_off_turns_away_and_releases(K3):
    T = K3["rx_back"] + K3["rx_turn"]
    quiet = (lambda t: ARM_REST)
    assert _react_run(K3, quiet, _walk, 10.0)[:, 1].max() == 0.0                       # held arms: never
    # the right shoulder pushed back 1 deg for 0.1 s at 6 s: fires on that tick, turns LEFT (+), released
    # after rx_back + rx_turn and the ramp out
    r = _react_run(K3, _push(6.0, 6.1, 1, 1.0), _walk, 6.0 + T + K3["rx_fall"] + 0.5)
    k = int(np.argmax(r[:, 2] > 0))
    assert r[k, 0] == pytest.approx(6.0) and r[k, 3] == 1.0
    assert r[:, 1].max() == pytest.approx(1.0) and r[-1, 1] == 0.0 and r[-1, 2] == 0.0
    # the left shoulder pushed FORWARD (ad_abs: either way): turns right (-)
    r = _react_run(K3, _push(6.0, 6.1, 0, -1.0), _walk, 6.2)
    assert r[:, 2].max() > 0 and r[-1, 3] == -1.0
    # under the threshold (3 ticks): nothing; an elbow (ad_el 0): nothing
    assert _react_run(K3, _push(6.0, 7.0, 1, 0.25), _walk, 8.0)[:, 2].max() == 0.0
    assert _react_run(K3, _push(6.0, 7.0, 3, 2.0), _walk, 8.0)[:, 2].max() == 0.0
    # before the arming time: nothing
    assert _react_run(K3, _push(2.0, 2.5, 1, 2.0), _walk, 3.0)[:, 2].max() == 0.0
    # not walking forward (backward command): nothing; a stop command ends a running reaction at once
    back = (lambda t: (-0.08, 0.0, 0.0) if t >= 1.0 else (0.0, 0.0, 0.0))
    assert _react_run(K3, _push(6.0, 6.1, 1, 1.0), back, 8.0)[:, 2].max() == 0.0
    stop = (lambda t: (0.0, 0.0, 0.0) if t >= 6.5 else _walk(t))
    r = _react_run(K3, _push(6.0, 6.1, 1, 1.0), stop, 6.6)
    assert r[-1, 2] == 0.0
    # a slow drift (baseline EMA) never fires: 1 deg over 5 s
    drift = (lambda t: ARM_REST + np.array([0.0, math.radians(min(max(t - 5.0, 0.0), 5.0) / 5.0), 0.0, 0.0]))
    assert _react_run(K3, drift, _walk, 11.0)[:, 2].max() == 0.0


def test_v3_reaction_targets(K3):
    """at h = 0 v3 is v2 (halt off); at h = 1 in the back phase its targets walk (-rx_ret, 0, 0) with rx_lift
    of the lift cut, in the turn phase (0, 0, side rx_wz)"""
    s0, cmd, ph, f, up, gy, arm = _v3_inputs(np.random.default_rng(9), 8, K3)
    N = W.WREF_N
    up[:] = (0.0, 0.0, 1.0)
    gy[:] = 0.0
    cmd[:, 0] = 0.12
    s0[:, 0:2] = 1.0
    s0[:, 2:5] = cmd
    s0[:, N + 7] = 0.0                       # not armed: no trigger this tick
    arm = s0[:, N + 3:N + 7].copy()
    s_off = s0.copy()
    s_off[:, N:N + 3] = 0.0
    _, q3 = W.wref_step(K3, s_off, cmd, ph, f, up, gy, 0.02, True, arm=arm)
    K2 = dict(W.make_consts(), **W.V2_PARAMS)
    s2 = np.concatenate([s_off[:, :N], np.zeros((8, W.WREF_V2_EXTRA))], axis=1)
    _, q2 = W.wref_step(K2, s2, cmd, ph, f, up, gy, 0.02, True)
    np.testing.assert_allclose(q3, q2, atol=1e-12)
    fbs = dict(base=s0[:, 5:7], foot=s0[:, 7:11].reshape(-1, 2, 2), cap=s0[:, 11:13], seeded=s0[:, 13])
    g = np.array([1.0, K3["k_vy"], K3["k_wz"]])
    for tmr, want, lift in ((K3["rx_back"] + K3["rx_turn"], (-K3["rx_ret"], 0.0, 0.0), 1.0 - K3["rx_lift"]),
                            (0.5 * K3["rx_turn"], (0.0, 0.0, -K3["rx_wz"]), 1.0)):
        s_on = s0.copy()
        s_on[:, N] = 1.0
        s_on[:, N + 1] = tmr + 0.02
        s_on[:, N + 2] = -1.0
        st, q_h = W.wref_step(K3, s_on, cmd, ph, f, up, gy, 0.02, True, arm=arm)
        _, fb, _, _ = W.fb_step2(K3, fbs, up, gy, ph, f, st[:, 0:2], 0.02, hprev=s_on[:, N])
        w = np.broadcast_to(np.asarray(want, float), cmd.shape)
        gw = np.where(np.arange(3) == 0, np.where(w[:, :1] < 0, K3["k_back"], 1.0), g)
        q_ref = W.ref_q(K3, ph, f, w * gw, st[:, 0:2], fb=dict(fb, lift=np.full(8, lift)))
        np.testing.assert_allclose(q_h, q_ref, atol=1e-12)


def test_v3_short_walk_on_the_referee_env(K3):
    """open floor: the arms never trigger and v3 walks as v2 does"""
    r3 = W.rollout(K3, 3001, [(1.0, (0, 0, 0)), (6.0, (0.12, 0, 0))], feedback=True)
    r2 = W.rollout(dict(W.make_consts(), **W.V2_PARAMS), 3001, [(1.0, (0, 0, 0)), (6.0, (0.12, 0, 0))],
                   feedback=True)
    assert not r3["fell"] and r3["fwd"] > 0.35 and r3["fwd"] == pytest.approx(r2["fwd"], abs=1e-9)
