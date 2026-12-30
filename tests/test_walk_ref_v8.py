"""--walk-ref analytic8 (#417 section 28): the analytic controller v8 -- v7 plus the forward range sensor
(sim/range_sensor.py) as a second trigger of the existing wall reaction.

  1. THE REFERENCE: the name and npz, the committed npz is current (make_consts() + V2..V8 params + V8_PARAMS_SET);
     no new state (29 floats); with the readings at max range (or rng None) v8 is v7 bit for bit; a reading under
     rg_x while stepping forward fires the reaction (the same timer, back-off and turn as an arm trigger), not while
     standing, not under a backward or a slow command, not again while a reaction runs (rg_idle 1), not before rg_arm;
     the side rules (rg_side 0-3); an arm trigger on the same tick wins the side; numpy and jax agree.
  2. v1-v7 UNTOUCHED: their K has no 'v8' key and their committed npz files are what their record gives today.
  3. THE ENVS / TRAINER / REFEREE / ONSET PROBE: both envs build v8 only with the sensor and feed it the delivered
     readings; the referee's --walk-ref-replay analytic8 adds the sensor; walk_v9_onset names it; parity R30v8
     (`--walk-ref8`) in a subprocess.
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
def K7():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS, **W.V6_PARAMS,
            **W.V7_PARAMS, **W.V7_PARAMS_SET}


@pytest.fixture(scope="module")
def K8(K7):
    return {**K7, **W.V8_PARAMS, **W.V8_PARAMS_SET}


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


def _walking(K, n=4, tmr=0.0, side=1.0, cmd=(0.15, 0.0, 0.0), t_on=None):
    """n stepping states (engagement 1), the arms at their baselines (no arm trigger), the reaction idle"""
    rng = np.random.default_rng(5)
    s0, _, ph, f, up, gy, _, le = _inputs(rng, n, K, stand=0.0)
    s0[:, 0:2] = 1.0
    s0[:, 2:5] = np.asarray(cmd)
    s0[:, N] = 0.0
    s0[:, N + 1] = tmr
    s0[:, N + 2] = side
    s0[:, N + 3:N + 7] = ARM_REST
    s0[:, N + 7] = K["ad_arm"] if t_on is None else t_on
    s0[:, N + 8] = 1.0
    c = np.tile(np.asarray(cmd, float), (n, 1))
    return s0, c, ph, f, up, gy, np.tile(ARM_REST, (n, 1)), le


# -- 1. the reference -------------------------------------------------------------------------------
def test_v8_names_keys_and_state(K7, K8):
    assert W.resolve_walk_ref("analytic8").endswith("walk_ref_v6ar_v8.npz")
    assert W.wref_n(K8) == W.wref_n(K7) == 29
    assert K8["v8"] == K8["v7"] == 1.0 and "v8" not in K7
    assert set(W.V8_PARAMS) == {"v8", "rg_x", "rg_arm", "rg_idle", "rg_side"}


def test_v8_committed_reference_is_current(K8):
    """sim/walk_ref_v6ar_v8.npz is make_consts() + V2..V8 params + V8_PARAMS_SET today (`record --v8`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic8"))
    assert set(W.V8_PARAMS) <= set(Kz)
    assert_pin_is_current(K8, Kz)


def test_v8_without_a_return_is_v7(K7, K8):
    """the readings at max range (nothing ahead), or no readings: v8 == v7 bit for bit"""
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(81), 256, K8)
    far = np.full((256, 1), 2.0)
    for fb in (False, True):
        s7, q7 = W.wref_step(K7, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        s8, q8 = W.wref_step(K8, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=far)
        s8n, q8n = W.wref_step(K8, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        assert np.array_equal(s7, s8) and np.array_equal(q7, q8)
        assert np.array_equal(s7, s8n) and np.array_equal(q7, q8n)
        # and v7 given readings ignores them
        s7r, _ = W.wref_step(K7, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=np.zeros((256, 1)))
        assert np.array_equal(s7, s7r)


def _tick(K, st, rng):
    s0, c, ph, f, up, gy, arm, le = st
    return W.wref_step(K, s0, c, ph, f, up, gy, 0.02, True, arm=arm, legerr=le, rng=rng)[0]


def test_v8_range_trigger(K8):
    x = K8["rg_x"]
    near, far = np.full((4, 1), x - 0.01), np.full((4, 1), x + 0.01)
    s = _tick(K8, _walking(K8), near)
    np.testing.assert_allclose(s[:, N + 1], W.react_len(K8))           # fired: the full reaction ahead
    s = _tick(K8, _walking(K8), far)
    assert np.all(s[:, N + 1] == 0.0)
    # not standing, not backward, not below rx_vmin, not before rg_arm
    st = _walking(K8)
    st[0][:, 0:2] = 0.0
    assert np.all(_tick(K8, st, near)[:, N + 1] == 0.0)
    assert np.all(_tick(K8, _walking(K8, cmd=(-0.1, 0.0, 0.0)), near)[:, N + 1] == 0.0)
    assert np.all(_tick(K8, _walking(K8, cmd=(0.5 * K8["rx_vmin"], 0.0, 0.0)), near)[:, N + 1] == 0.0)
    K8a = dict(K8, rg_arm=2.0)
    assert np.all(_tick(K8a, _walking(K8a, t_on=1.0), near)[:, N + 1] == 0.0)
    np.testing.assert_allclose(_tick(K8a, _walking(K8a, t_on=2.5), near)[:, N + 1], W.react_len(K8a))
    # rg_idle 1: a running reaction is not restarted; rg_idle 0: it is
    s = _tick(K8, _walking(K8, tmr=1.0), near)
    np.testing.assert_allclose(s[:, N + 1], 1.0 - 0.02)
    K8i = dict(K8, rg_idle=0.0)
    np.testing.assert_allclose(_tick(K8i, _walking(K8i, tmr=1.0), near)[:, N + 1], W.react_len(K8i))
    # the fan: the minimum over the rays
    fan = np.tile([2.0, 2.0, x - 0.01], (4, 1))
    np.testing.assert_allclose(_tick(K8, _walking(K8), fan)[:, N + 1], W.react_len(K8))


def test_v8_side_rules(K8):
    x = K8["rg_x"]
    near = np.full((4, 1), x - 0.01)
    # 0: the command's turn sign (left when straight)
    assert np.all(_tick(K8, _walking(K8, side=-1.0), near)[:, N + 2] == 1.0)
    assert np.all(_tick(K8, _walking(K8, side=1.0, cmd=(0.15, 0.0, -0.3)), near)[:, N + 2] == -1.0)
    # 1: the last side; 2: alternate
    K1, K2 = dict(K8, rg_side=1.0), dict(K8, rg_side=2.0)
    assert np.all(_tick(K1, _walking(K1, side=-1.0), near)[:, N + 2] == -1.0)
    assert np.all(_tick(K2, _walking(K2, side=-1.0), near)[:, N + 2] == 1.0)
    assert np.all(_tick(K1, _walking(K1, side=0.0, cmd=(0.15, 0.0, -0.2)), near)[:, N + 2] == -1.0)
    # 3: the fan's longer side ray (left 1.5, right 0.4: turn left); a single ray falls back to 0
    K3 = dict(K8, rg_side=3.0)
    fan = np.tile([1.5, x - 0.01, 0.4], (4, 1))
    assert np.all(_tick(K3, _walking(K3, side=-1.0, cmd=(0.15, 0.0, -0.3)), fan)[:, N + 2] == 1.0)
    fan = np.tile([0.4, x - 0.01, 1.5], (4, 1))
    assert np.all(_tick(K3, _walking(K3, side=1.0), fan)[:, N + 2] == -1.0)
    assert np.all(_tick(K3, _walking(K3, side=-1.0), near)[:, N + 2] == 1.0)
    # an arm trigger on the same tick wins the side (the right shoulder pushed back: turn left, +1)
    st = list(_walking(K8, cmd=(0.15, 0.0, -0.3)))
    st[6] = st[6].copy()
    st[6][:, 1] += 2.0 * K8["ad_thr"]
    s = _tick(K8, tuple(st), near)
    assert np.all(s[:, N + 2] == 1.0)
    np.testing.assert_allclose(s[:, N + 1], W.react_len(K8))


def test_v8_numpy_and_jax_agree(K8):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        for side in (0.0, 1.0, 2.0, 3.0):
            K = dict(K8, rg_side=side)
            s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(82), 64, K)
            s0[:21, N + 1] = 0.0
            rr = np.random.default_rng(83).uniform(0.5, 1.5, (64, 3)) * K["rg_x"]
            for fb in (False, True):
                s_np, q_np = W.wref_step(K, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rr)
                s_j, q_j = jax.jit(lambda *a: W.wref_step(K, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7],
                                                          rng=a[8]))(
                    *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le, rr)))
                np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
                np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


# -- 2. v1-v7 untouched -----------------------------------------------------------------------------
@pytest.mark.parametrize("name,flags", [("analytic", []), ("analytic2", ["--v2"]), ("analytic3", ["--v3"]),
                                        ("analytic4", ["--v4"]), ("analytic5", ["--v5"]), ("analytic6", ["--v6"]),
                                        ("analytic7", ["--v7"])])
def test_v1_to_v7_unchanged(name, flags, tmp_path, monkeypatch):
    Kz = W.load_consts(W.resolve_walk_ref(name))
    assert "v8" not in Kz
    out = tmp_path / f"{name}.npz"
    record_on_the_pins_plant(monkeypatch, W, Kz)
    W.main(["record", *flags, "--out", str(out)])
    a, b = np.load(W.resolve_walk_ref(name)), np.load(out)
    assert np.array_equal(a["cycle_q"], b["cycle_q"])
    assert json.loads(str(a["params_json"])) == json.loads(str(b["params_json"]))


# -- 3. envs, trainer, referee, onset probe ----------------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v8_envs_need_the_sensor_and_get_its_readings():
    import robot_plant
    from walker_env import BimoWalkerEnv
    from env_mjx import BimoMJXEnv
    import jax
    kw = robot_plant.robot_env_kwargs(XML)
    base = dict(actuator_model="sts3215", command_mode=True, domain_rand=False, ext_cmd=True, gait_clock=True,
                walk_ref="analytic8", walk_ref_residual=0.15, walk_ref_feedback=True, **kw)
    with pytest.raises(ValueError):
        BimoWalkerEnv(**base)
    c = BimoWalkerEnv(range_sensor=True, **base)
    c.reset(seed=0)
    for _ in range(3):
        c.step(np.zeros(c.action_space.shape, np.float32))
    assert c._wref.shape == (29,) and c._rs_deliv.shape == (1,)
    # the env feeds the delivered reading: walking with the reaction idle, a near reading fires it on the next tick
    c.set_command(0.15, 0.0, 0.0, 1.0, 0.0)
    for _ in range(150):
        c.step(np.zeros(c.action_space.shape, np.float32))
    assert c._wref[1] > 0.5 and c._wref[N + 1] == 0.0          # stepping, no reaction (open floor)
    c._rs_s[0] = 0.2                                           # delivered on the next tick
    c._rs_tab = dict(c._rs_tab, floor_z=-1.0e3)                 # nothing near from here on
    c.step(np.zeros(c.action_space.shape, np.float32))
    np.testing.assert_allclose(c._wref[N + 1], W.react_len(c._wr_K), atol=1e-12)
    kwm = _kw("--walk-ref", "analytic8", "--walk-ref-residual", "0.15", "--walk-ref-feedback", "--range-sensor")
    g = BimoMJXEnv(**kwm)
    st = jax.jit(g.step)(g.reset(jax.random.PRNGKey(0)), jax.numpy.zeros(g.action_size))
    assert st.wref.shape == (29,) and st.rs.shape == (3,) and g._wr_K.get("v8")


def test_v8_referee_and_onset():
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic8", True)
    assert cfg["range_sensor"]["max_range"] == 2.0
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v8") and env._rs is not None
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (29,)
    import walk_v9_onset as WO
    assert WO.SUBJECTS["z8"][1] == "analytic8" and WO.SUBJECTS["r7d1v8"][1] == "analytic8"


def test_cpu_mjx_parity_v8():
    """sim/mjx/parity_test.py R30v8, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref8"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
