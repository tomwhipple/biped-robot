"""--walk-ref analytic9 (#417 section 29): the analytic controller v9 -- v8 with the range trigger's own reaction
(v8 answers a range reading under rg_x with the arm touch's back-off and turn; v9's range reaction turns without the
back-off, so the robot does not walk backward onto a cable near a wall).

  1. THE REFERENCE: the name and npz, the committed npz is current (make_consts() + V2..V9 params + V9_PARAMS_SET);
     one more state float (30: the running reaction's source); v9 with its range-reaction parameters set to the arm
     reaction's is v8 bit for bit; without a return v9 is v8 (= v7); a range trigger starts the range reaction (source
     1, timer rg_back + rg_turn), an arm trigger v3's (source 0, the full rx_back + rx_turn, also over a running range
     reaction); rg_clear ends the range turn early; the slow-and-steer scale; numpy and jax agree.
  2. v1-v8 UNTOUCHED: their K has no 'v9' key and their committed npz files are what their record gives today.
  3. THE ENVS / TRAINER / PREFLIGHT / REFEREE / ONSET PROBE: both envs build v9 only with the sensor and carry its 30
     floats; the trainer and preflight refuse analytic9 without --range-sensor; the referee's --walk-ref-replay
     analytic9 adds the sensor; walk_v9_onset names it; parity R30v9 (`--walk-ref9`) in a subprocess.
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
N9 = N5 + W.WREF_V6_EXTRA            # v9's reaction source


@pytest.fixture(scope="module")
def K8():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS, **W.V6_PARAMS,
            **W.V7_PARAMS, **W.V7_PARAMS_SET, **W.V8_PARAMS, **W.V8_PARAMS_SET}


@pytest.fixture(scope="module")
def K9(K8):
    return {**K8, **W.V9_PARAMS, **W.V9_PARAMS_SET}


def as_v8(K9):
    """v9 with its range reaction set to the arm reaction's and v8's trigger distance (v8's behaviour)"""
    return dict(K9, rg_back=K9["rx_back"], rg_turn=K9["rx_turn"], rg_ret=K9["rx_ret"], rg_lift=K9["rx_lift"],
                rg_clear=0.0, rg_tlift=0.0, rg_slow=0.0, rg_x=W.V8_PARAMS["rg_x"])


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
    if s0.shape[1] > N9:
        s0[:, N9] = rng.uniform(size=n) < 0.5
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


def _walking(K, n=4, tmr=0.0, side=1.0, cmd=(0.15, 0.0, 0.0), kind=0.0):
    """n stepping states (engagement 1), the arms at their baselines (no arm trigger), the reaction idle"""
    rng = np.random.default_rng(5)
    s0, _, ph, f, up, gy, _, le = _inputs(rng, n, K, stand=0.0)
    s0[:, 0:2] = 1.0
    s0[:, 2:5] = np.asarray(cmd)
    s0[:, N] = 0.0 if tmr <= 0.0 else 1.0
    s0[:, N + 1] = tmr
    s0[:, N + 2] = side
    s0[:, N + 3:N + 7] = ARM_REST
    s0[:, N + 7] = K["ad_arm"]
    s0[:, N + 8] = 1.0
    s0[:, N9] = kind
    c = np.tile(np.asarray(cmd, float), (n, 1))
    return s0, c, ph, f, up, gy, np.tile(ARM_REST, (n, 1)), le


def _tick(K, st, rng, fb=True):
    s0, c, ph, f, up, gy, arm, le = st
    return W.wref_step(K, s0, c, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rng)


# -- 1. the reference -------------------------------------------------------------------------------
def test_v9_names_keys_and_state(K8, K9):
    assert W.resolve_walk_ref("analytic9").endswith("walk_ref_v6ar_v9.npz")
    assert W.wref_n(K8) == 29 and W.wref_n(K9) == 30
    assert K9["v9"] == K9["v8"] == K9["v7"] == 1.0 and "v9" not in K8
    assert set(W.V9_PARAMS) == {"v9", "rg_back", "rg_ret", "rg_turn", "rg_clear", "rg_tmin", "rg_lift", "rg_tlift",
                                "rg_slow", "rg_steer"}


def test_v9_committed_reference_is_current(K9):
    """sim/walk_ref_v6ar_v9.npz is make_consts() + V2..V9 params + V9_PARAMS_SET today (`record --v9`), the plant numbers within
    PLANT_TOL"""
    Kz = W.load_consts(W.resolve_walk_ref("analytic9"))
    assert set(W.V9_PARAMS) <= set(Kz)
    assert_pin_is_current(K9, Kz)


def test_v9_with_the_arm_reaction_is_v8(K8, K9):
    """the range reaction's parameters set to the arm reaction's: v9 == v8 bit for bit (targets, v8's 29 floats),
    whatever the source float holds, with readings under and over rg_x, feedback off and on"""
    Kv = as_v8(K9)
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(91), 512, Kv)
    rr = np.random.default_rng(92).uniform(0.5, 2.5, (512, 1)) * K9["rg_x"]
    for fb in (False, True):
        s8, q8 = W.wref_step(K8, s0[:, :N9], cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rr)
        s9, q9 = W.wref_step(Kv, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rr)
        assert np.array_equal(q8, q9) and np.array_equal(s8, s9[:, :N9])


def test_v9_without_a_return_is_v8(K8, K9):
    """nothing ahead (every reading at max range) or no readings, and no range reaction running: v9 == v8 bit for
    bit; the source float stays 0"""
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(93), 256, K9)
    s0[:, N9] = 0.0
    far = np.full((256, 1), 2.0)
    for fb in (False, True):
        s8, q8 = W.wref_step(K8, s0[:, :N9], cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=far)
        for r in (far, None):
            s9, q9 = W.wref_step(K9, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=r)
            assert np.array_equal(q8, q9) and np.array_equal(s8, s9[:, :N9])
            assert np.all(s9[:, N9] == 0.0)


def test_v9_range_and_arm_reactions(K9):
    x = K9["rg_x"]
    near, far = np.full((4, 1), x - 0.01), np.full((4, 1), x + 0.01)
    s, _ = _tick(K9, _walking(K9), near)
    np.testing.assert_allclose(s[:, N + 1], K9["rg_back"] + K9["rg_turn"])   # the range reaction's length
    assert np.all(s[:, N9] == 1.0)
    s, _ = _tick(K9, _walking(K9), far)
    assert np.all(s[:, N + 1] == 0.0) and np.all(s[:, N9] == 0.0)
    # not standing, not backward, not while a reaction runs (rg_idle 1)
    st = _walking(K9)
    st[0][:, 0:2] = 0.0
    assert np.all(_tick(K9, st, near)[0][:, N + 1] == 0.0)
    assert np.all(_tick(K9, _walking(K9, cmd=(-0.1, 0.0, 0.0)), near)[0][:, N + 1] == 0.0)
    s, _ = _tick(K9, _walking(K9, tmr=1.0, kind=0.0), near)
    np.testing.assert_allclose(s[:, N + 1], 1.0 - 0.02)
    assert np.all(s[:, N9] == 0.0)
    # an arm trigger: v3's full reaction and source 0, also over a running range reaction, and with a near reading
    for tmr, kind in ((0.0, 0.0), (1.0, 1.0)):
        st = list(_walking(K9, tmr=tmr, kind=kind, cmd=(0.15, 0.0, -0.3)))
        st[6] = st[6].copy()
        st[6][:, 1] += 2.0 * K9["ad_thr"]
        s, _ = _tick(K9, tuple(st), near)
        np.testing.assert_allclose(s[:, N + 1], W.react_len(K9))
        assert np.all(s[:, N9] == 0.0) and np.all(s[:, N + 2] == 1.0)
    # the range reaction's side: the command's turn sign (left when straight), as v8's rg_side 0
    assert np.all(_tick(K9, _walking(K9, side=-1.0), near)[0][:, N + 2] == 1.0)
    assert np.all(_tick(K9, _walking(K9, side=1.0, cmd=(0.15, 0.0, -0.3)), near)[0][:, N + 2] == -1.0)


def test_v9_range_reaction_does_not_back_off(K9):
    """with rg_back 0 a range reaction under way (turn phase) walks the same targets as v8's turn phase: no backward
    command; v8's back-off phase walks different ones"""
    K = dict(K9, rg_back=0.0, rg_turn=K9["rx_turn"], rg_clear=0.0, rg_tlift=0.0, rg_slow=0.0)
    far = np.full((4, 1), 2.0)
    t_turn = K["rx_turn"] - 0.3
    _, q9 = _tick(K, _walking(K, tmr=t_turn, kind=1.0), far)
    _, q8t = _tick(as_v8(K), _walking(K, tmr=t_turn, kind=1.0), far)
    np.testing.assert_allclose(q9, q8t, atol=1e-12)
    # at the trigger tick: v9's command is the turn, v8's the back-off
    s9, _ = _tick(K, _walking(K), np.full((4, 1), 0.2))
    s8, _ = _tick(as_v8(K), _walking(K), np.full((4, 1), 0.2))
    np.testing.assert_allclose(s9[:, N + 1], K["rx_turn"])
    np.testing.assert_allclose(s8[:, N + 1], W.react_len(K))


def test_v9_clear_ends_the_turn(K9):
    K = dict(K9, rg_back=0.0, rg_turn=3.0, rg_clear=0.5, rg_tmin=0.3)
    clear, mid = np.full((4, 1), 0.6), np.full((4, 1), 0.45)
    # after rg_tmin of turning, a clear reading ends it; a reading under rg_clear does not
    s, _ = _tick(K, _walking(K, tmr=2.0, kind=1.0), clear)
    assert np.all(s[:, N + 1] == 0.0)
    s, _ = _tick(K, _walking(K, tmr=2.0, kind=1.0), mid)
    np.testing.assert_allclose(s[:, N + 1], 2.0 - 0.02)
    # not before rg_tmin; not an arm reaction
    s, _ = _tick(K, _walking(K, tmr=2.9, kind=1.0), clear)
    np.testing.assert_allclose(s[:, N + 1], 2.9 - 0.02)
    s, _ = _tick(K, _walking(K, tmr=1.0, kind=0.0), clear)
    np.testing.assert_allclose(s[:, N + 1], 1.0 - 0.02)


def test_v9_slow_and_steer(K9):
    K = dict(K9, rg_slow=0.65, rg_steer=0.3, rg_x=0.35)
    cmdf = np.array([[0.15, 0.0, 0.0], [0.15, 0.0, -0.2], [0.15, 0.0, 0.0], [-0.05, 0.0, 0.1]])
    rd = np.array([[0.5], [0.35], [2.0], [0.4]])
    out = W.slow9(K, cmdf, rd)
    np.testing.assert_allclose(out[0], [0.15 * 0.5, 0.0, 0.3 * 0.5])        # half way: half speed, half the steer
    np.testing.assert_allclose(out[1], [0.0, 0.0, -0.2 - 0.3])              # at rg_x: stopped, steering right
    np.testing.assert_allclose(out[2], cmdf[2])                             # clear: unchanged
    np.testing.assert_allclose(out[3], cmdf[3])                             # backward: unchanged
    assert W.slow9(dict(K, rg_slow=0.0), cmdf, rd) is cmdf


def test_v9_numpy_and_jax_agree(K9):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        for over in ({}, dict(rg_back=0.3, rg_clear=0.5, rg_turn=3.0), dict(rg_slow=0.6, rg_steer=0.3),
                     dict(rg_tlift=0.3, rg_lift=0.0, rg_back=0.5)):
            K = dict(K9, **over)
            s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(94), 64, K)
            s0[:21, N + 1] = 0.0
            rr = np.random.default_rng(95).uniform(0.5, 2.5, (64, 1)) * K["rg_x"]
            for fb in (False, True):
                s_np, q_np = W.wref_step(K, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rr)
                s_j, q_j = jax.jit(lambda *a: W.wref_step(K, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7],
                                                          rng=a[8]))(
                    *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le, rr)))
                np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
                np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


# -- 2. v1-v8 untouched -----------------------------------------------------------------------------
@pytest.mark.parametrize("name,flags", [("analytic", []), ("analytic2", ["--v2"]), ("analytic3", ["--v3"]),
                                        ("analytic4", ["--v4"]), ("analytic5", ["--v5"]), ("analytic6", ["--v6"]),
                                        ("analytic7", ["--v7"]), ("analytic8", ["--v8"])])
def test_v1_to_v8_unchanged(name, flags, tmp_path, monkeypatch):
    Kz = W.load_consts(W.resolve_walk_ref(name))
    assert "v9" not in Kz
    out = tmp_path / f"{name}.npz"
    record_on_the_pins_plant(monkeypatch, W, Kz)
    W.main(["record", *flags, "--out", str(out)])
    a, b = np.load(W.resolve_walk_ref(name)), np.load(out)
    assert np.array_equal(a["cycle_q"], b["cycle_q"])
    assert json.loads(str(a["params_json"])) == json.loads(str(b["params_json"]))
    assert np.array_equal(a["consts_vals"], b["consts_vals"]) and list(a["consts_keys"]) == list(b["consts_keys"])


# -- 3. envs, trainer, preflight, referee, onset probe ------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_v9_envs_need_the_sensor_and_carry_the_source():
    import robot_plant
    from walker_env import BimoWalkerEnv
    from env_mjx import BimoMJXEnv
    import jax
    kw = robot_plant.robot_env_kwargs(XML)
    base = dict(actuator_model="sts3215", command_mode=True, domain_rand=False, ext_cmd=True, gait_clock=True,
                walk_ref="analytic9", walk_ref_residual=0.15, walk_ref_feedback=True, **kw)
    with pytest.raises(ValueError):
        BimoWalkerEnv(**base)
    c = BimoWalkerEnv(range_sensor=True, **base)
    c.reset(seed=0)
    c.set_command(0.15, 0.0, 0.0, 1.0, 0.0)
    for _ in range(150):
        c.step(np.zeros(c.action_space.shape, np.float32))
    assert c._wref.shape == (30,) and c._wref[1] > 0.5 and c._wref[N + 1] == 0.0
    c._rs_s[0] = 0.2                                           # delivered on the next tick
    c._rs_tab = dict(c._rs_tab, floor_z=-1.0e3)                 # nothing near from here on
    c.step(np.zeros(c.action_space.shape, np.float32))
    K = c._wr_K
    np.testing.assert_allclose(c._wref[N + 1], K["rg_back"] + K["rg_turn"], atol=1e-12)
    assert c._wref[N9] == 1.0
    kwm = _kw("--walk-ref", "analytic9", "--walk-ref-residual", "0.15", "--walk-ref-feedback", "--range-sensor")
    g = BimoMJXEnv(**kwm)
    st = jax.jit(g.step)(g.reset(jax.random.PRNGKey(0)), jax.numpy.zeros(g.action_size))
    assert st.wref.shape == (30,) and g._wr_K.get("v9")


def test_v9_trainer_and_preflight_need_the_sensor(tmp_path):
    with pytest.raises((SystemExit, ValueError)):
        _kw("--walk-ref", "analytic9", "--walk-ref-residual", "0.15")
    kw = _kw("--walk-ref", "analytic9", "--walk-ref-residual", "0.15", "--walk-ref-feedback", "--range-sensor")
    assert kw["walk_ref"] == "analytic9" and kw["range_sensor"]["max_range"] == 2.0
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v9", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    head = ("BRANCH=sim/walk-v9-range2\n# test\n--out v9_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --world lab_2026_12 --world-spawn "
            "--world-groups wall,furniture,clutter,cable --walk-ref-residual 0.15 --walk-ref-feedback ")
    jf = tmp_path / "1225169999-x"
    jf.write_text(head + "--walk-ref analytic9 --range-sensor\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text(head + "--walk-ref analytic9\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("analytic9 requires --range-sensor" in x for x in e["errors"])
    import eval_precision as EP
    import range_sensor as RS
    assert EP.with_range_sensor({"walk_ref": "analytic9"})["range_sensor"] == RS.DEFAULTS


def test_v9_referee_and_onset():
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic9", True)
    assert cfg["range_sensor"]["max_range"] == 2.0
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v9") and env._rs is not None
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (30,)
    import walk_v9_onset as WO
    assert WO.SUBJECTS["z9"][1] == "analytic9" and WO.SUBJECTS["r7d1v9"][1] == "analytic9"


def test_cpu_mjx_parity_v9():
    """sim/mjx/parity_test.py R30v9, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref9"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
