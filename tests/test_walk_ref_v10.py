"""--walk-ref analytic10 (#263, docs/design-v6/2026-12-31-walk-v10-reach.md): the analytic controller v10 -- v7 with
the weight shift of a sidestep and a slower sideways start and stop; v10r (an npz by path) also limits combined
commands on an ellipsoid instead of v7's sum.

  1. THE REFERENCE: the names and npz, the committed npz files are current; no new state; walking straight ahead,
     turning in place and standing are v7 bit for bit; the reach rules; the knee's speed over the compass commands;
     the wider shift; the late sideways start and the slower stop; numpy and jax agree.
  2. v1-v9 UNTOUCHED: their K has no 'v10' key and their committed npz files are what their record gives today.
  3. THE ENVS / PREFLIGHT / REFEREE / ONSET PROBE take the name; parity R30v10 (`--walk-ref10`) in a subprocess.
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
for _p in (HERE, SIM, os.path.join(SIM, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import walk_ref_analytic as W  # noqa: E402
from test_walk_ref_v7 import ARGS, B1_CFG, N, XML, _inputs  # noqa: E402
from walk_ref_pin import assert_pin_is_current, record_on_the_pins_plant  # noqa: E402


@pytest.fixture(scope="module")
def K7():
    return {**W.make_consts(), **W.V2_PARAMS, **W.V3_PARAMS, **W.V4_PARAMS, **W.V5_PARAMS, **W.V6_PARAMS,
            **W.V7_PARAMS, **W.V7_PARAMS_SET}


@pytest.fixture(scope="module")
def K10(K7):
    return {**K7, **W.V10_PARAMS, **W.V10_PARAMS_SET}


@pytest.fixture(scope="module")
def K10r(K10):
    return {**K10, **W.V10_REACH_SET}


def _sat(K, c):
    return np.array(W.saturate(K, np.asarray(c, float)))


# -- 1. the reference -------------------------------------------------------------------------------
def test_v10_names_keys_and_state(K7, K10, K10r):
    assert W.resolve_walk_ref("analytic10").endswith("walk_ref_v6ar_v10.npz")
    assert W.resolve_walk_ref("walk_ref_v6ar_v10r.npz") == W.WALK_REF_V10R
    assert_pin_is_current(K10r, W.load_consts(W.WALK_REF_V10R))
    assert W.wref_n(K10) == W.wref_n(K7) == 29
    assert "v10" not in K7 and "v8" not in K10 and "v9" not in K10
    Kz = W.load_consts(W.resolve_walk_ref("analytic10"))
    assert set(W.V10_PARAMS) <= set(Kz)
    assert_pin_is_current(K10, Kz)


@pytest.mark.parametrize("wide", [False, True])
def test_v10_straight_turning_in_place_and_standing_are_v7(K7, K10, K10r, wide):
    """forward, a turn in place, a stand: the same targets and state bit for bit, feedback off and on, with no
    sideways speed in the filter and no wall reaction running (its back-off uses the wider backward limit)"""
    K10 = K10r if wide else K10
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(101), 192, K7)
    s0[:, 3] = 0.0                                                  # cmdf vy
    s0[:, N:N + 2] = 0.0
    arm = s0[:, N + 3:N + 7].copy()
    cmd[:, 1] = 0.0
    third = np.arange(len(cmd)) % 3
    cmd[third == 0, 2] = s0[third == 0, 4] = 0.0                    # forward
    cmd[third == 1, 0] = s0[third == 1, 2] = 0.0                    # in place
    cmd[third == 2] = 0.0                                           # a stop out of a forward walk
    s0[third == 2, 4] = 0.0
    cmd[:, 0], s0[:, 2] = np.abs(cmd[:, 0]), np.abs(s0[:, 2])
    for fb in (False, True):
        s7, q7 = W.wref_step(K7, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        s10, q10 = W.wref_step(K10, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        assert np.array_equal(s7, s10) and np.array_equal(q7, q10)


def test_v10_reach(K7, K10, K10r):
    """single axes stop at their own limit. v10 limits a combined command as v7 does (at its own backward limit);
    v10r keeps the direction and gets further"""
    for K in (K10, K10r):
        for c, want in (([0.24, 0, 0], [0.15, 0, 0]), ([-0.2, 0, 0], [-0.125, 0, 0]), ([0, 0.15, 0], [0, 0.10, 0]),
                        ([0, 0, 0.6], [0, 0, 0.5]), ([0, 0, 0.4], [0, 0, 0.4])):
            np.testing.assert_allclose(_sat(K, c), want, atol=1e-12)
    for deg in range(0, 360, 45):
        for wz in (0.0, 0.4, -0.4):
            c = np.array([0.15 * np.cos(np.radians(deg)), 0.15 * np.sin(np.radians(deg)), wz])
            a, b = _sat(K10r, c), _sat(K10, c)
            np.testing.assert_allclose(b, _sat(dict(K7, vx_back=K10["vx_back"]), c), atol=1e-12)
            np.testing.assert_allclose(np.cross(a, c), 0.0, atol=1e-12)
            assert np.linalg.norm(a) >= np.linalg.norm(b) - 1e-12
            assert np.linalg.norm(a[:2]) >= 0.6 * 0.15                # the compass bar asks for half


@pytest.mark.parametrize("wide", [False, True])
def test_v10_knee_speed(K10, K10r, wide):
    """no compass command asks a joint for more than 2 % over the 180 deg/s budget; without the extra crouch a
    sidestep would"""
    K10 = K10r if wide else K10
    def peak(K, c):
        return max(W.limits(K, c, f)["speed"].max() for f in (0.7, 0.75, 0.8))
    for deg in range(0, 181, 45):
        for wz in (0.0, 0.4):
            c = (0.15 * np.cos(np.radians(deg)), 0.15 * np.sin(np.radians(deg)), wz)
            assert peak(K10, c) <= 1.02 * 180.0, (deg, wz)
    assert peak(dict(K10, drop_vy=0.0), (0.0, 0.15, 0.0)) > 220.0


def test_v10_weight_shift_follows_the_feet(K7, K10):
    """in mid single support of a sidestep the pelvis is closer to the stance foot than on v7, on both sides"""
    one = np.ones(2)
    for vy in (0.08, -0.08):
        for ph, i in ((np.pi / 2, 1), (-np.pi / 2, 0)):             # R alone, then L alone on the floor
            y7 = W.ref_feet(K7, ph, 0.75, np.array([0.0, vy, 0.0]), one)[0][i, 1]
            y10 = W.ref_feet(K10, ph, 0.75, np.array([0.0, vy, 0.0]), one)[0][i, 1]
            assert abs(y10) < abs(y7) - 0.004


def test_v10_sideways_starts_with_the_step_and_stops_slower(K7, K10):
    def run(K, cmds):
        r = W.WalkRef(K)
        out = []
        for i, c in enumerate(cmds):
            r.step(c, W._wrap(i * 2 * np.pi * 0.75 * 0.02), 0.75)
            out.append(r.s[:5].copy())                              # sway, step, cmdf
        return np.array(out)
    go = run(K10, [(0.0, 0.1, 0.0)] * 150)
    k = int(np.argmax(go[:, 1] > 0.0))
    assert k > 0 and np.all(go[:k + 1, 3] == 0.0) and go[-1, 3] > 0.05

    def off(K, c):
        s = run(K, [c] * 200 + [(0.0, 0.0, 0.0)] * 100)[200:, 1]
        return 0.02 * int(np.argmax(s <= 0.0))
    assert off(K10, (0.0, 0.1, 0.0)) > off(K7, (0.0, 0.1, 0.0)) + 0.1
    assert off(K10, (0.12, 0.0, 0.0)) == off(K7, (0.12, 0.0, 0.0))


@pytest.mark.parametrize("wide", [False, True])
def test_v10_numpy_and_jax_agree(K10, K10r, wide):
    K10 = K10r if wide else K10
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(102), 64, K10)
        for fb in (False, True):
            s_np, q_np = W.wref_step(K10, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K10, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


# -- 2. v1-v9 untouched -----------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["analytic"] + [f"analytic{i}" for i in range(2, 10)])
def test_v1_to_v9_unchanged(name, tmp_path, monkeypatch):
    Kz = W.load_consts(W.resolve_walk_ref(name))
    assert "v10" not in Kz
    out = tmp_path / f"{name}.npz"
    record_on_the_pins_plant(monkeypatch, W, Kz)
    flags = [] if name == "analytic" else ["--v" + name.removeprefix("analytic")]
    W.main(["record", *flags, "--out", str(out)])
    a, b = np.load(W.resolve_walk_ref(name)), np.load(out)
    assert np.array_equal(a["cycle_q"], b["cycle_q"])
    assert json.loads(str(a["params_json"])) == json.loads(str(b["params_json"]))


# -- 3. envs, night, referee, onset probe ------------------------------------------------------------
def test_v10_envs_preflight_referee(tmp_path):
    import train_mjx
    kw = train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + [
        "--walk-ref", "analytic10", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
        "--walk-ref-residual-pitch", "0.05"]))
    assert kw["walk_ref"] == "analytic10"
    from env_mjx import BimoMJXEnv
    import jax
    g = BimoMJXEnv(**kw)
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (29,) and g._wr_K.get("v10")
    st = jax.jit(g.step)(st, jax.numpy.zeros(g.action_size))
    assert bool(np.all(np.isfinite(np.asarray(st.wref))))
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v10", os.path.join(ROOT, "infra", "night",
                                                                                 "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    for i, ref in enumerate(("analytic10", "walk_ref_v6ar_v10r.npz")):
        jf = tmp_path / f"123113009{i}-x"
        jf.write_text(f"BRANCH=main\n# test\n--out walk_ref10_preflight_test_never_a_run{i} --robot "
                      f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref {ref} "
                      "--walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05\n")
        e = pf.check_job(str(jf), set())
        assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic10", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v10") and env.walk_ref_feedback
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (29,)
    import walk_v9_onset as WO
    assert WO.SUBJECTS["z10"][1] == "analytic10" and WO.SUBJECTS["r7d1v10"][1] == "analytic10"


def test_cpu_mjx_parity_v10():
    """sim/mjx/parity_test.py R30v10, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref10"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
