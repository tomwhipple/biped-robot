"""--walk-ref analytic7 (#417 section 26): the analytic controller v7 -- v6 with the turn rate capped at 0.5 rad/s
(wz_max 0.70 -> 0.50), which takes the open-floor turn-in-place falls of lab_route out.

  1. THE REFERENCE: the name and npz, the committed npz is current (make_consts() + V2..V7 params + V7_PARAMS_SET);
     v7 is v6 with wz_max 0.5 bit for bit (state and targets, numpy and jax agree); a turn command above 0.5 rad/s
     saturates, one below it does not change; no new state.
  2. v1-v6 UNTOUCHED: their K has no 'v7' key and their committed npz files are what their record gives today.
  3. THE ENVS / TRAINER / NIGHT / REFEREE / ONSET PROBE: both envs carry v6's 29-float state on v7, the trainer and
     preflight take the name, the referee's --walk-ref-replay builds it, walk_v9_onset names it; parity R30v7
     (`--walk-ref7`) in a subprocess.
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
from walk_ref_pin import assert_pin_is_current, record_on_the_pins_plant  # noqa: E402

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
def K6():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS, **W.V6_PARAMS}


@pytest.fixture(scope="module")
def K7(K6):
    return {**K6, **W.V7_PARAMS, **W.V7_PARAMS_SET}


def _inputs(rng, n, K, stand=0.3):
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
    s0[:, N5] = rng.uniform(-1.0, 1.0, n) * K["cal_max"]
    s0[:, N5 + 1] = rng.uniform(0.0, 1.0, n)
    cmd = rng.uniform([-0.05, -0.1, -0.8], [0.25, 0.1, 0.8], (n, 3))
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
def test_v7_names_keys_and_state(K6, K7):
    assert W.resolve_walk_ref("analytic7").endswith("walk_ref_v6ar_v7.npz")
    assert W.wref_n(K7) == W.wref_n(K6) == 29
    assert K7["v7"] == K7["v6"] == 1.0 and "v7" not in K6
    assert K7["wz_max"] == 0.5 and K6["wz_max"] == pytest.approx(0.7)
    assert set(W.V7_PARAMS_SET) == {"wz_max"}


def test_v7_committed_reference_is_current(K7):
    """sim/walk_ref_v6ar_v7.npz is make_consts() + V2..V7 params + V7_PARAMS_SET today (`record --v7`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic7"))
    assert set(W.V7_PARAMS) <= set(Kz) and Kz["wz_max"] == 0.5
    assert_pin_is_current(K7, Kz)


def test_v7_is_v6_with_the_turn_cap(K6, K7):
    """v7 == v6 run with wz_max 0.5, bit for bit; and == v6 itself wherever |wz| stays inside both caps' share"""
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(71), 128, K7)
    K6c = dict(K6, wz_max=0.5)
    for fb in (False, True):
        s7, q7 = W.wref_step(K7, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        s6, q6 = W.wref_step(K6c, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        assert np.array_equal(s7, s6) and np.array_equal(q7, q6)
    # a straight command (wz 0, the filtered command's wz 0 too) with no wall reaction running is v6's exactly (the
    # reaction's own turn, rx_wz 0.5 blended with the back-off, is capped too)
    c0, z0 = cmd.copy(), s0.copy()
    c0[:, 2] = 0.0
    z0[:, 4] = 0.0                              # cmdf: eng (2), then vx, vy, wz
    z0[:, N:N + 2] = 0.0                        # reaction level and timer
    a0 = z0[:, N + 3:N + 7].copy()              # the arms at their baselines: no trigger
    s7, q7 = W.wref_step(K7, z0, c0, ph, f, up, gy, 0.02, True, arm=a0, legerr=le)
    s6, q6 = W.wref_step(K6, z0, c0, ph, f, up, gy, 0.02, True, arm=a0, legerr=le)
    assert np.array_equal(s7, s6) and np.array_equal(q7, q6)


def test_v7_turn_in_place_saturates(K6, K7):
    """a 0.6 rad/s turn in place saturates to 0.5 on v7 (0.6 on v6); 0.4 passes on both; a walking turn shares the
    cap (vx 0.075 = half of vx_max with wz 0.3: the sum of fractions 1.1 on v7 -> both scaled by 1 / 1.1)"""
    def sat(K, c):
        return np.array(W.saturate(K, np.asarray(c, float)))
    np.testing.assert_allclose(sat(K7, [0.0, 0.0, 0.6]), [0.0, 0.0, 0.5], atol=1e-12)
    np.testing.assert_allclose(sat(K6, [0.0, 0.0, 0.6]), [0.0, 0.0, 0.6], atol=1e-12)
    np.testing.assert_allclose(sat(K7, [0.0, 0.0, -0.4]), [0.0, 0.0, -0.4], atol=1e-12)
    np.testing.assert_allclose(sat(K7, [0.075, 0.0, 0.3]), np.array([0.075, 0.0, 0.3]) / 1.1, atol=1e-12)
    np.testing.assert_allclose(sat(K6, [0.075, 0.0, 0.3]), [0.075, 0.0, 0.3], atol=1e-12)


def test_v7_numpy_and_jax_agree(K7):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(72), 64, K7)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K7, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K7, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


# -- 2. v1-v6 untouched -----------------------------------------------------------------------------
@pytest.mark.parametrize("name,flags", [("analytic", []), ("analytic2", ["--v2"]), ("analytic3", ["--v3"]),
                                        ("analytic4", ["--v4"]), ("analytic5", ["--v5"]), ("analytic6", ["--v6"])])
def test_v1_to_v6_unchanged(name, flags, tmp_path, monkeypatch):
    Kz = W.load_consts(W.resolve_walk_ref(name))
    assert "v7" not in Kz
    out = tmp_path / f"{name}.npz"
    record_on_the_pins_plant(monkeypatch, W, Kz)
    W.main(["record", *flags, "--out", str(out)])
    a, b = np.load(W.resolve_walk_ref(name)), np.load(out)
    assert np.array_equal(a["cycle_q"], b["cycle_q"])
    assert json.loads(str(a["params_json"])) == json.loads(str(b["params_json"]))


# -- 3. envs, trainer, night, referee, onset probe ---------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v7_envs_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic7", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
             "--walk-ref-residual-pitch", "0.05")
    assert kw["walk_ref"] == "analytic7"
    from env_mjx import BimoMJXEnv
    import jax
    g = BimoMJXEnv(**kw)
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (29,) and g._wr_K.get("v7") and g._wr_K["wz_max"] == 0.5
    st = jax.jit(g.step)(st, jax.numpy.zeros(g.action_size))
    assert bool(np.all(np.isfinite(np.asarray(st.wref))))
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v7", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1224130099-x"
    jf.write_text("BRANCH=sim/walk-v9-r13\n# test\n--out walk_ref7_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic7 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic7", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v7") and env._wr_K["wz_max"] == 0.5 and env.walk_ref_feedback
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (29,)
    import walk_v9_onset as WO
    assert WO.SUBJECTS["z7"][1] == "analytic7" and WO.SUBJECTS["r7d1v7"][1] == "analytic7"


def test_cpu_mjx_parity_v7():
    """sim/mjx/parity_test.py R30v7, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref7"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
