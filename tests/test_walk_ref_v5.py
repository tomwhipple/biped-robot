"""--walk-ref analytic5 (#417 section 23): the analytic controller v5 -- v4 with the wall reaction's ramp-in at
0.08 s and walk-onset terms (all committed at 0).

  1. THE REFERENCE: state 27 (v3's 23 + the onset timers and the stance trims), the name and npz, numpy == jax
     (defaults and every onset term on), the committed npz is current, the defaults are v4 with rx_rise 0.08 (bit
     for bit in the targets and the first 23 floats), and each onset term does what section 23 says.
  2. v1-v4 UNTOUCHED: their K has no 'v5' key; v4's ramp-in is still one tick.
  3. THE ENVS / TRAINER / NIGHT / REFEREE: both envs carry the 27-float state, train_mjx and preflight take the
     name, the referee's --walk-ref-replay builds it, the R8 option accepts it, zero action == the rollout, and
     parity R30v5 (`--walk-ref5`) in a subprocess.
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
N3 = W.WREF_N + W.WREF_V3_EXTRA
ONSET = dict(on_gate=0.03, on_gate_t=1.0, on_t=3.0, on_a=0.1, on_ka=0.5, on_kd=0.1, on_dx=0.01, st_k=1.0,
             st_tau=0.5, st_max=0.06)


@pytest.fixture(scope="module")
def K4():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS}


@pytest.fixture(scope="module")
def K5():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS}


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
    if W.wref_n(K) > N3:
        s0[:, N3] = rng.uniform(0.0, 3.0, n)
        s0[:, N3 + 1] = np.maximum(rng.uniform(-0.5, 3.0, n), 0.0)
        s0[:, N3 + 2:N3 + 4] = rng.normal(0.0, 0.04, (n, 2))
    cmd = rng.uniform([-0.05, -0.1, -0.8], [0.25, 0.1, 0.8], (n, 3))
    ph, f = rng.uniform(-np.pi, np.pi, n), rng.uniform(0.7, 0.8, n)
    up = rng.normal([0.0, 0.0, 1.0], 0.06, (n, 3))
    gy = rng.normal(0.0, 0.5, (n, 3))
    arm = s0[:, N + 3:N + 7] + rng.normal(0.0, 1.5 * K["ad_thr"], (n, 4))
    return s0, cmd, ph, f, up, gy, arm


# -- 1. the reference -------------------------------------------------------------------------------
def test_v5_state_size_names_and_keys(K4, K5):
    assert W.wref_n(K5) == 27 and W.wref_n(K4) == 23
    assert W.resolve_walk_ref("analytic5").endswith("walk_ref_v6ar_v5.npz")
    assert K5["v3"] == K5["v4"] == K5["v5"] == 1.0 and "v5" not in K4
    assert W.V5_PARAMS["rx_rise"] == 0.08 and W.V4_PARAMS["rx_rise"] == 0.02     # v4's own value untouched
    for k in ("on_gate", "on_t", "on_a", "on_ka", "on_kd", "on_dx", "st_k"):     # committed: every onset term off
        assert W.V5_PARAMS[k] == 0.0, k


@pytest.mark.parametrize("onset", [False, True])
def test_v5_numpy_and_jax_agree(K5, onset):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    K = dict(K5, **ONSET) if onset else K5
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm = _inputs(np.random.default_rng(51), 64, K)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K, *a[:6], 0.02, fb, xp=jnp, arm=a[6]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_v5_committed_reference_is_current(K5):
    """sim/walk_ref_v6ar_v5.npz is make_consts() + V2 + V3 + V4 + V5 params today (`record --v5`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic5"))
    assert set(W.V5_PARAMS) <= set(Kz)
    assert_pin_is_current(K5, Kz)


def test_v5_defaults_are_v4_with_the_0p08_ramp_in(K4, K5):
    """every onset term 0 -> v5 is v4 with rx_rise 0.08, bit for bit in the targets and v4's 23 floats"""
    K4f = dict(K4, rx_rise=K5["rx_rise"])
    s0, cmd, ph, f, up, gy, arm = _inputs(np.random.default_rng(52), 128, K5)
    for fb in (False, True):
        for a in (arm, None):
            s5, q5 = W.wref_step(K5, s0, cmd, ph, f, up, gy, 0.02, fb, arm=a)
            s4, q4 = W.wref_step(K4f, s0[:, :N3], cmd, ph, f, up, gy, 0.02, fb, arm=a)
            assert np.array_equal(s5[:, :N3], s4) and np.array_equal(q5, q4)


def test_v5_ramp_in_over_four_ticks(K4, K5):
    """a shoulder trigger: v5's level h climbs 0.25 a tick (0.08 s), v4's is 1 on the trigger tick"""
    def run(K):
        s = W.wref_init(n=W.wref_n(K))
        hs = []
        for k in range(int(round(8.0 / 0.02))):
            t = k * 0.02
            ph = (2 * math.pi * 0.75 * t) % (2 * math.pi) - math.pi
            cmd = (0.12, 0.0, 0.0) if t >= 1.0 else (0.0, 0.0, 0.0)
            arm = ARM_REST + (np.radians([0.0, 1.0, 0.0, 0.0]) if 6.0 <= t < 6.1 else 0.0)
            s, _ = W.wref_step(K, s, np.asarray(cmd, float), ph, 0.75, np.array([0.0, 0.0, 1.0]), np.zeros(3),
                               0.02, True, arm=np.asarray(arm, float))
            hs.append(s[N])
        return np.array(hs)
    h5, h4 = run(K5), run(K4)
    k = int(np.argmax(h4 > 0))
    assert h4[k] == 1.0 and int(np.argmax(h5 > 0)) == k
    np.testing.assert_allclose(h5[k:k + 4], [0.25, 0.5, 0.75, 1.0], atol=1e-9)


def test_v5_onset_timers_and_gate(K5):
    eng_old = np.array([[1.0, 0.0], [1.0, 0.0], [1.0, 0.4]])
    eng = np.array([[1.0, 0.04], [1.0, 0.04], [1.0, 0.44]])
    mv = np.array([True, True, True])
    t_mv, t_st = np.array([0.8, 0.8, 2.0]), np.array([0.0, 0.0, 0.5])
    cap = np.array([0.05, 0.01, 0.05])
    # gate off: the timed start, the timers count
    e, tm, ts = W.onset_step5(K5, eng_old, eng, mv, t_mv, t_st, cap, 0.02)
    assert np.array_equal(e, eng)
    np.testing.assert_allclose(tm, t_mv + 0.02)
    np.testing.assert_allclose(ts, [0.02, 0.02, 0.52])
    # gate 0.03 rad: the first waits (capture pitch 0.05), the second starts, the third already steps
    e, _, ts = W.onset_step5(dict(K5, on_gate=0.03), eng_old, eng, mv, t_mv, t_st, cap, 0.02)
    np.testing.assert_allclose(e[:, 1], [0.0, 0.04, 0.44])
    np.testing.assert_allclose(ts, [0.0, 0.02, 0.52])
    # ... at most on_gate_t past the sway's ramp
    late = t_mv + K5["t_sway_on"] + 1.0
    e, _, _ = W.onset_step5(dict(K5, on_gate=0.03), eng_old, eng, mv, late, t_st, cap, 0.02)
    np.testing.assert_allclose(e[:, 1], eng[:, 1])


def test_v5_stance_trim_and_speed_limit(K5):
    K = dict(K5, st_tau=0.5)
    ph = np.linspace(-np.pi, np.pi, 64, endpoint=False)
    sw, _ = W.swing_u(K, ph)
    tr0 = np.zeros((64, 2))
    eng = np.ones((64, 2))
    tr = W.trim_step5(K, tr0, np.full(64, 0.05), ph, eng, 0.02)
    single = np.stack([sw[:, 1], sw[:, 0]], axis=-1)
    np.testing.assert_allclose(tr[single], 0.05 * 0.02 / 0.5)
    assert np.all(tr[~single] == 0.0)
    assert np.all(W.trim_step5(K, tr0, np.full(64, 0.05), ph, 0.5 * eng, 0.02) == 0.0)   # not yet stepping
    # on_a: the forward speed walked is capped at on_a x the time since the first step
    rng = np.random.default_rng(53)
    s0, cmd, ph, f, up, gy, arm = _inputs(rng, 16, K5)
    s0[:, 0:2] = 1.0
    s0[:, N3 + 1] = 0.98
    cmd[:] = (0.14, 0.0, 0.0)           # under the saturation (vx_max 0.15), so the filter and cap alone act
    s0[:, 2:5] = cmd
    s0[:, N:N + 2] = 0.0                # no reaction running (level, timer)
    s0[:, N + 7] = 0.0
    arm = s0[:, N + 3:N + 7].copy()
    _, q0 = W.wref_step(K5, s0, cmd, ph, f, up, gy, 0.02, True, arm=arm)
    _, q1 = W.wref_step(dict(K5, on_a=0.1), s0, cmd, ph, f, up, gy, 0.02, True, arm=arm)
    assert not np.allclose(q0, q1)
    # == the reference walking the capped speed (0.1 m/s^2 x 1.0 s since the first step) outright
    s_lim, c_lim = s0.copy(), cmd.copy()
    s_lim[:, 2] = c_lim[:, 0] = 0.1 * 1.0
    _, q2 = W.wref_step(K5, s_lim, c_lim, ph, f, up, gy, 0.02, True, arm=arm)
    np.testing.assert_allclose(q1, q2, atol=1e-12)


# -- 2. v1-v4 untouched -----------------------------------------------------------------------------
def test_v1_to_v4_have_no_v5_terms():
    for name in ("analytic", "analytic2", "analytic3", "analytic4"):
        Kz = W.load_consts(W.resolve_walk_ref(name))
        assert "v5" not in Kz and not any(k in Kz for k in ("on_gate", "on_t", "st_k"))
        assert W.wref_n(Kz) == {"analytic": 14, "analytic2": 21}.get(name, 23)
    assert float(W.load_consts(W.resolve_walk_ref("analytic4"))["rx_rise"]) == 0.02


# -- 3. envs, trainer, night, referee ---------------------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v5_envs_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic5", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
             "--walk-ref-residual-pitch", "0.05", "--walk-ref-residual-pitch-react", "0.15")
    assert kw["walk_ref"] == "analytic5"
    from env_mjx import BimoMJXEnv
    import jax
    g = BimoMJXEnv(**kw)
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (27,) and g._wref_arm(st).shape == (4,) and g._wr_K.get("v5")
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v5", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1224100001-x"
    jf.write_text("BRANCH=sim/walk-v9-r8\n# test\n--out walk_ref5_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic5 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05 "
                  "--walk-ref-residual-pitch-react 0.15\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic5", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v5") and env.walk_ref_feedback
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (27,)


@pytest.mark.parametrize("feedback", [False, True])
def test_v5_zero_action_reproduces_the_rollout(feedback):
    K = W.load_consts(W.resolve_walk_ref("analytic5"))
    sched = [(1.0, (0.0, 0.0, 0.0)), (4.0, (0.12, 0.0, 0.0))]
    a = W.rollout(K, 3000, sched, feedback=feedback)
    b = W.rollout(K, 3000, sched, feedback=feedback, via_env=True)
    assert a["fell"] == b["fell"]
    assert abs(a["fwd"] - b["fwd"]) < 0.01 and abs(a["yaw"] - b["yaw"]) < 1.0, (a, b)


def test_cpu_mjx_parity_v5():
    """sim/mjx/parity_test.py R30v5, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref5"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
