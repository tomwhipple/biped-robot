"""--walk-ref analytic4 (#417 section 22): the analytic controller v4 -- v3 with a posture response at the wall.

  1. THE REFERENCE: v3's 23-float state, the name and npz, numpy == jax (defaults and every shaping term on),
     the committed npz is current, the defaults are v3 with the reaction's ramp-in cut to one tick (bit for
     bit), and each shaping term (lean, trunk shift, pause, ramp) does what section 22 says, from the timer.
  2. v1-v3 UNTOUCHED: their K has no 'v4' key; the reaction's length is v3's.
  3. THE ENVS / TRAINER / NIGHT / REFEREE: both envs carry the state and read the arm, train_mjx and preflight
     take the name, the referee's --walk-ref-replay and a swapped config build it, the R8 option accepts it,
     zero action == the rollout, and parity R30v4 (`--walk-ref4`) in a subprocess.
"""
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
SIM = os.path.join(ROOT, "sim")
for _p in (SIM, os.path.join(SIM, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import walk_ref_analytic as W  # noqa: E402
from walk_ref_pin import assert_pin_is_current  # noqa: E402

XML = "bimo_biped_v6ar_meas_sole.xml"
ARGS = ["--robot", "--xml", XML, "--servo-kp-scale", "asbuilt", "--precision", "--mjx-impl", "jax",
        "--family", "loco", "--action-map", "full", "--quantize", "--supply-voltage", "12",
        "--gait-freq", "0.7,0.8"]
B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")
ARM_REST = np.radians([-15.0, -15.0, -95.0, -95.0])
N = W.WREF_N


@pytest.fixture(scope="module")
def K3():
    return dict(W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS)


@pytest.fixture(scope="module")
def K4():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS}


def _inputs(rng, n, K):
    s0 = rng.uniform(-0.2, 1.0, (n, W.wref_n(K)))
    s0[:, 0:2] = np.clip(s0[:, 0:2], 0.0, 1.0)
    s0[:, 13] = rng.uniform(size=n) < 0.5
    s0[:, N] = rng.uniform(0.0, 1.0, n)
    s0[:, N + 1] = np.maximum(rng.uniform(-0.3, 1.0, n), 0.0) * W.react_len(K)
    s0[:, N + 2] = np.sign(rng.uniform(-1.0, 1.0, n))
    s0[:, N + 3:N + 7] = ARM_REST + rng.normal(0.0, 0.01, (n, 4))
    s0[:, N + 7] = rng.uniform(0.0, 1.2, n) * K["ad_arm"]
    s0[:, N + 8] = rng.uniform(size=n) < 0.8
    cmd = rng.uniform([-0.05, -0.1, -0.8], [0.25, 0.1, 0.8], (n, 3))
    ph, f = rng.uniform(-np.pi, np.pi, n), rng.uniform(0.7, 0.8, n)
    up = rng.normal([0.0, 0.0, 1.0], 0.06, (n, 3))
    gy = rng.normal(0.0, 0.5, (n, 3))
    arm = s0[:, N + 3:N + 7] + rng.normal(0.0, 1.5 * K["ad_thr"], (n, 4))
    return s0, cmd, ph, f, up, gy, arm


SHAPED = dict(pz_pitch=0.05, pz_x=0.02, pz_t=0.8, pz_fade=0.3, rx_pause=0.3, rx_ramp=0.4, rx_rise=0.1)


# -- 1. the reference -------------------------------------------------------------------------------
def test_v4_state_size_names_and_keys(K3, K4):
    assert W.wref_n(K4) == W.wref_n(K3) == 23
    assert W.resolve_walk_ref("analytic4").endswith("walk_ref_v6ar_v4.npz")
    assert K4["v3"] == 1.0 and K4["v4"] == 1.0 and "v4" not in K3
    assert W.react_len(K4) == K4["rx_pause"] + K4["rx_back"] + K4["rx_turn"]
    assert W.V4_PARAMS["rx_rise"] == 0.02 and W.V3_PARAMS["rx_rise"] == 0.2      # v3's own value untouched


@pytest.mark.parametrize("shaped", [False, True])
def test_v4_numpy_and_jax_agree(K4, shaped):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    K = dict(K4, **SHAPED) if shaped else K4
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm = _inputs(np.random.default_rng(41), 64, K)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K, *a[:6], 0.02, fb, xp=jnp, arm=a[6]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_v4_committed_reference_is_current(K4):
    """sim/walk_ref_v6ar_v4.npz is make_consts() + V2 + V3 + V4 params today (`record --v4`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic4"))
    assert set(W.V4_PARAMS) <= set(Kz)
    assert_pin_is_current(K4, Kz)


def test_v4_defaults_are_v3_with_a_one_tick_ramp_in(K3, K4):
    """lean, shift, pause and ramp all 0 -> v4 is v3 with rx_rise one tick, bit for bit, every state"""
    K3f = dict(K3, rx_rise=K4["rx_rise"])
    s0, cmd, ph, f, up, gy, arm = _inputs(np.random.default_rng(42), 128, K4)
    for fb in (False, True):
        s4, q4 = W.wref_step(K4, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
        s3, q3 = W.wref_step(K3f, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
        assert np.array_equal(s4, s3) and np.array_equal(q4, q3)


def test_v4_posture_terms_from_the_timer(K4):
    K = dict(K4, **SHAPED)
    L = W.react_len(K)
    tau = np.array([0.0, 0.15, 0.3, 0.5, 0.7, 0.8, 0.95, 1.1, L])
    tmr = L - tau
    h = np.ones_like(tau)
    sb, lean = W.posture4(K, h, tmr, 0.02)
    np.testing.assert_allclose(sb, np.clip((tau - 0.3) / 0.4, 0.0, 1.0))          # pause 0.3 s, ramp 0.4 s
    np.testing.assert_allclose(lean, np.clip((0.8 - tau) / 0.3, 0.0, 1.0))         # window 0.8 s, fade 0.3 s
    assert lean[-1] == 0.0 and sb[-1] == 1.0                                        # idle: nothing
    np.testing.assert_allclose(W.posture4(K, 0.5 * h, tmr, 0.02)[1], 0.5 * lean)   # scaled by h
    # no ramp: a step at the pause's end
    sb0, _ = W.posture4(dict(K, rx_ramp=0.0), h, tmr, 0.02)
    np.testing.assert_array_equal(sb0, (tau >= 0.3 - 0.01).astype(float))


def test_v4_lean_and_shift_reach_the_targets(K4):
    """at h = 1 inside the window the targets are ref_q with the pelvis pitch + pz_pitch and both feet pz_x back;
    in the pause the walked command is 0 (vx) with the brace"""
    K = dict(K4, **SHAPED)
    rng = np.random.default_rng(43)
    s0, cmd, ph, f, up, gy, arm = _inputs(rng, 8, K)
    up[:] = (0.0, 0.0, 1.0)
    gy[:] = 0.0
    cmd[:, 0] = 0.12
    s0[:, 0:2] = 1.0
    s0[:, 2:5] = cmd
    s0[:, N] = 1.0
    s0[:, N + 1] = W.react_len(K) - 0.1 + 0.02         # 0.1 s after the trigger once this tick has run
    s0[:, N + 2] = 1.0
    s0[:, N + 7] = 0.0                                  # not armed: no new trigger
    arm = s0[:, N + 3:N + 7].copy()
    st, q = W.wref_step(K, s0, cmd, ph, f, up, gy, 0.02, True, arm=arm)
    fbs = dict(base=s0[:, 5:7], foot=s0[:, 7:11].reshape(-1, 2, 2), cap=s0[:, 11:13], seeded=s0[:, 13])
    _, fb, _, _ = W.fb_step2(K, fbs, up, gy, ph, f, st[:, 0:2], 0.02, hprev=s0[:, N])
    tau = W.react_len(K) - st[:, N + 1]
    sb, lean = W.posture4(K, st[:, N], st[:, N + 1], 0.02)
    assert np.all(sb == 0.0) and np.all(lean == 1.0) and np.allclose(tau, 0.1)
    fb_w = dict(fb, pitch=fb["pitch"] + K["pz_pitch"], foot=fb["foot"] - np.array([K["pz_x"], 0.0]),
                lift=np.full(8, 1.0 - K["rx_lift"]))
    w = np.zeros((8, 3))                                # the pause: (-rx_ret x 0, 0, side rx_wz x (1 - wb=1))
    q_ref = W.ref_q(K, ph, f, w * np.array([1.0, K["k_vy"], K["k_wz"]]), st[:, 0:2], fb=fb_w)
    np.testing.assert_allclose(q, q_ref, atol=1e-12)


def _react_run(K, arm_of_t, secs, dt=0.02):
    s = W.wref_init(n=W.wref_n(K))
    out = []
    for k in range(int(round(secs / dt))):
        t = k * dt
        ph = (2 * math.pi * 0.75 * t) % (2 * math.pi) - math.pi
        cmd = (0.12, 0.0, 0.0) if t >= 1.0 else (0.0, 0.0, 0.0)
        s, _ = W.wref_step(K, s, np.asarray(cmd, float), ph, 0.75, np.array([0.0, 0.0, 1.0]), np.zeros(3), dt,
                           True, arm=np.asarray(arm_of_t(t), float))
        out.append((t, s[N], s[N + 1]))
    return np.array(out)


def test_v4_commits_on_the_trigger_tick(K3, K4):
    push = (lambda t: ARM_REST + (np.radians([0.0, 1.0, 0.0, 0.0]) if 6.0 <= t < 6.1 else 0.0))
    r4, r3 = _react_run(K4, push, 9.5), _react_run(K3, push, 9.5)
    k4, k3 = int(np.argmax(r4[:, 2] > 0)), int(np.argmax(r3[:, 2] > 0))
    assert k4 == k3 and r4[k4, 0] == pytest.approx(6.0)
    assert r4[k4, 1] == 1.0 and r3[k3, 1] == pytest.approx(0.1)        # v4: h 1 at once; v3: 0.02 / 0.2
    assert r4[-1, 1] == 0.0                                            # released as v3 is


# -- 2. v1-v3 untouched -----------------------------------------------------------------------------
def test_v1_to_v3_have_no_v4_terms(K3):
    for name in ("analytic", "analytic2", "analytic3"):
        Kz = W.load_consts(W.resolve_walk_ref(name))
        assert "v4" not in Kz and not any(k in Kz for k in ("pz_pitch", "pz_x", "rx_pause", "rx_ramp"))
    assert W.react_len(K3) == K3["rx_back"] + K3["rx_turn"]


# -- 3. envs, trainer, night, referee ---------------------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v4_envs_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic4", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
             "--walk-ref-residual-pitch", "0.05", "--walk-ref-residual-pitch-react", "0.15")
    assert kw["walk_ref"] == "analytic4"
    from env_mjx import BimoMJXEnv
    import jax
    g = BimoMJXEnv(**kw)
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (23,) and g._wref_arm(st).shape == (4,) and g._wr_K.get("v4")
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v4", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223290001-x"
    jf.write_text("BRANCH=sim/walk-v9-r8\n# test\n--out walk_ref4_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic4 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic4", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v4") and env.walk_ref_feedback
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (23,)


@pytest.mark.parametrize("feedback", [False, True])
def test_v4_zero_action_reproduces_the_rollout(feedback):
    K = W.load_consts(W.resolve_walk_ref("analytic4"))
    sched = [(1.0, (0.0, 0.0, 0.0)), (4.0, (0.12, 0.0, 0.0))]
    a = W.rollout(K, 3000, sched, feedback=feedback)
    b = W.rollout(K, 3000, sched, feedback=feedback, via_env=True)
    assert a["fell"] == b["fell"]
    assert abs(a["fwd"] - b["fwd"]) < 0.01 and abs(a["yaw"] - b["yaw"]) < 1.0, (a, b)


def test_cpu_mjx_parity_v4():
    """sim/mjx/parity_test.py R30v4, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref4"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
