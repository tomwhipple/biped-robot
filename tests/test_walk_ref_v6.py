"""--walk-ref analytic6 (#417 section 24): the analytic controller v6 -- v5 plus the stand's per-leg calibration
estimate from the leg servos' own error, and its re-zero of the leg targets.

  1. THE REFERENCE: state 29 (v5's 27 + rock_hat and the standing time), the name and npz, numpy == jax, the
     committed npz is current; without the servo errors (or with them 0) v6 is v5 bit for bit in the targets and
     v5's 27 floats; the estimator integrates only standing still past cal_t0, converges to the measured rock,
     clips, holds while walking, and its correction is the DR's rock pattern reversed.
  2. v1-v5 UNTOUCHED: their K has no 'v6' key.
  3. THE ENVS / TRAINER / NIGHT / REFEREE: both envs carry the 29-float state and feed the servo errors, the
     trainer and preflight take the name, the referee's --walk-ref-replay builds it; on the CPU referee a forced
     rock of +4 deg is estimated during the stand; parity R30v6 (`--walk-ref6`) in a subprocess.
"""
import json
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
N5 = N3 + W.WREF_V5_EXTRA


@pytest.fixture(scope="module")
def K5():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS}


@pytest.fixture(scope="module")
def K6(K5):
    return {**K5, **W.V6_PARAMS}


def _inputs(rng, n, K, stand=0.4):
    s0 = rng.uniform(-0.2, 1.0, (n, W.wref_n(K)))
    s0[:, 0:2] = np.clip(s0[:, 0:2], 0.0, 1.0)
    s0[:, 13] = rng.uniform(size=n) < 0.5
    s0[:, N] = rng.uniform(0.0, 1.0, n)
    s0[:, N + 1] = np.maximum(rng.uniform(-0.3, 1.0, n), 0.0) * W.react_len(K)
    s0[:, N + 2] = np.sign(rng.uniform(-1.0, 1.0, n))
    s0[:, N + 3:N + 7] = ARM_REST + rng.normal(0.0, 0.01, (n, 4))
    s0[:, N + 7] = rng.uniform(0.0, 1.2, n) * K["ad_arm"]
    s0[:, N + 8] = rng.uniform(size=n) < 0.8
    s0[:, N3] = rng.uniform(0.0, 3.0, n)
    s0[:, N3 + 1] = np.maximum(rng.uniform(-0.5, 3.0, n), 0.0)
    s0[:, N3 + 2:N3 + 4] = rng.normal(0.0, 0.04, (n, 2))
    cmd = rng.uniform([-0.05, -0.1, -0.8], [0.25, 0.1, 0.8], (n, 3))
    if W.wref_n(K) > N5:
        s0[:, N5] = rng.uniform(-1.0, 1.0, n) * K["cal_max"]
        s0[:, N5 + 1] = rng.uniform(0.0, 1.0, n)
        st = rng.uniform(size=n) < stand
        s0[st, 0:2] = 0.0
        cmd[st] = 0.0
    ph, f = rng.uniform(-np.pi, np.pi, n), rng.uniform(0.7, 0.8, n)
    up = rng.normal([0.0, 0.0, 1.0], 0.06, (n, 3))
    gy = rng.normal(0.0, 0.5, (n, 3))
    arm = s0[:, N + 3:N + 7] + rng.normal(0.0, 1.5 * K["ad_thr"], (n, 4))
    le = rng.normal(0.0, 0.03, (n, 6))
    return s0, cmd, ph, f, up, gy, arm, le


# -- 1. the reference -------------------------------------------------------------------------------
def test_v6_state_size_names_and_keys(K5, K6):
    assert W.wref_n(K6) == 29 and W.wref_n(K5) == 27
    assert W.resolve_walk_ref("analytic6").endswith("walk_ref_v6ar_v6.npz")
    assert K6["v5"] == K6["v6"] == 1.0 and "v6" not in K5
    assert W.CAL_LEG_JOINTS == ("L_hip_pitch", "L_knee", "L_ankle", "R_hip_pitch", "R_knee", "R_ankle")


def test_cal_layout_is_the_dr_pattern():
    import walker_env as WE
    assert np.array_equal(W.CAL_W, WE.rock_layout(list(W.LEG_JOINTS)))


def test_v6_numpy_and_jax_agree(K6):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(61), 64, K6)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K6, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K6, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


def test_v6_committed_reference_is_current(K6):
    """sim/walk_ref_v6ar_v6.npz is make_consts() + V2..V6 params today (`record --v6`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic6"))
    assert set(W.V6_PARAMS) <= set(Kz)
    assert_pin_is_current(K6, Kz)


def test_v6_without_an_estimate_is_v5(K5, K6):
    """rock_hat 0 and no servo errors (or errors without a rock while walking) -> v5 bit for bit"""
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(62), 128, K6)
    s0[:, N5] = 0.0
    for fb in (False, True):
        for a in (arm, None):
            s6, q6 = W.wref_step(K6, s0, cmd, ph, f, up, gy, 0.02, fb, arm=a)
            s5, q5 = W.wref_step(K5, s0[:, :N5], cmd, ph, f, up, gy, 0.02, fb, arm=a)
            assert np.array_equal(s6[:, :N5], s5) and np.array_equal(q6, q5)
            assert np.all(s6[:, N5] == 0.0)
            s6e, q6e = W.wref_step(K6, s0, cmd, ph, f, up, gy, 0.02, fb, arm=a, legerr=np.zeros((128, 6)))
            assert np.array_equal(s6e[:, :N5], s5) and np.array_equal(q6e, q5)


def test_v6_estimator(K6):
    """integrates only standing still past cal_t0, toward the measured rock; clips; holds while walking"""
    K = dict(K6)
    rho = np.radians(3.0)
    s = W.wref_init(n=W.wref_n(K))
    z, up = np.zeros(3), np.array([0.0, 0.0, 1.0])

    def err(rk):        # the servo errors a body with rock rho shows with rk already re-zeroed (tilt residual)
        r = rho - rk
        return np.array([-r / 3, r / 3, -r / 3, r / 3, -r / 3, r / 3])

    ts = []
    for i in range(100):
        s, q = W.wref_step(K, s, z, 0.0, 0.75, up, z, 0.02, True, arm=ARM_REST, legerr=err(s[N5]))
        ts.append((s[N5 + 1], s[N5]))
    assert ts[10][1] == 0.0                            # before cal_t0 (0.3 s): nothing
    assert abs(s[N5] - rho) < 1e-3                      # 2 s standing: converged
    # the correction: the left leg's tilt -rock_hat, the right's +rock_hat (the DR pattern reversed)
    s0 = W.wref_init(n=W.wref_n(K))
    s0[N5] = rho
    _, q1 = W.wref_step(K, s0, z, 0.0, 0.75, up, z, 0.02, True, arm=ARM_REST)
    _, q0 = W.wref_step(K, W.wref_init(n=W.wref_n(K)), z, 0.0, 0.75, up, z, 0.02, True, arm=ARM_REST)
    np.testing.assert_allclose(q1 - q0, -rho * W.CAL_W, atol=1e-12)
    # walking: holds
    sw = s.copy()
    for _ in range(20):
        sw, _ = W.wref_step(K, sw, np.array([0.12, 0.0, 0.0]), 0.0, 0.75, up, z, 0.02, True, arm=ARM_REST,
                            legerr=err(0.0) * 5)
    assert sw[N5] == s[N5] and sw[N5 + 1] == 0.0
    # the clip
    sc = s.copy()
    for _ in range(200):
        sc, _ = W.wref_step(K, sc, z, 0.0, 0.75, up, z, 0.02, True, arm=ARM_REST, legerr=err(0.0) * 10)
    assert abs(sc[N5]) == pytest.approx(K["cal_max"])


def test_v1_to_v5_have_no_v6_terms():
    for name in ("analytic", "analytic2", "analytic3", "analytic4", "analytic5"):
        Kz = W.load_consts(W.resolve_walk_ref(name))
        assert "v6" not in Kz and "cal_tau" not in Kz


# -- 3. envs, trainer, night, referee ---------------------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v6_envs_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic6", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
             "--walk-ref-residual-pitch", "0.05")
    assert kw["walk_ref"] == "analytic6"
    from env_mjx import BimoMJXEnv
    import jax
    g = BimoMJXEnv(**kw)
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (29,) and g._wref_legerr(st).shape == (6,) and g._wr_K.get("v6")
    st = jax.jit(g.step)(st, jax.numpy.zeros(g.action_size))
    assert st.wref.shape == (29,) and bool(np.all(np.isfinite(np.asarray(st.wref))))
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v6", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1224110001-x"
    jf.write_text("BRANCH=sim/walk-v9-r11\n# test\n--out walk_ref6_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic6 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic6", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v6") and env.walk_ref_feedback
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (29,) and env._wref_legerr().shape == (6,)


def test_v6_estimates_a_forced_rock_on_the_referee():
    """the CPU referee env (b1 config, DR on, zero action): a +4 deg rock moved into the draw's pitch-chain offsets
    (walk_v9_onset's rock=4) is estimated during a 1 s stand, within 1 deg, and v5 carries no estimate"""
    import eval_precision as EP
    import paths
    import walker_env as WE
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic6", True)
    env = EP.make_env(cfg, 3.0, False, paths.resolve_plant(cfg["xml_path"]))
    env.reset(seed=707)
    nm = env._servo_names
    rock0 = float(WE.leg_tilts(nm, np.degrees(env._zero_off))[3])
    env._zero_off = env._zero_off + np.radians(4.0 - rock0) * WE.rock_layout(nm)
    z = np.zeros(env.action_space.shape, np.float32)
    env.set_command(0.0, 0.0, 0.0, 1.0, 0.0)
    for _ in range(50):
        env.step(z)
    assert abs(np.degrees(env._wref[N5]) - 4.0) < 1.0, np.degrees(env._wref[N5])


def test_cpu_mjx_parity_v6():
    """sim/mjx/parity_test.py R30v6, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref6"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
