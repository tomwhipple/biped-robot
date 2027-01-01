"""--walk-ref analytic11 (#263, docs/design-v6/2027-01-01-walk-v10r-range.md): the analytic controller v11 -- v10r (the
sidestep's weight shift and the wide reach) with v9's range reaction.

  1. THE REFERENCE: the name and npz, the committed npz is current; without a return it is v10r bit for bit, in one
     tick and over a walk; a near reading starts v9's range reaction; numpy and jax agree.
  2. v1-v10 UNTOUCHED: their K has no 'v11' key and their committed npz files are what their record gives today.
  3. THE ENVS / TRAINER / PREFLIGHT / REFEREE take the name and ask for the sensor; parity R30v11 in a subprocess.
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
from test_walk_ref_v9 import ARGS, B1_CFG, N, N9, XML, _inputs, _tick, _walking  # noqa: E402
from walk_ref_pin import assert_pin_is_current, record_on_the_pins_plant  # noqa: E402


@pytest.fixture(scope="module")
def K10r():
    return {**W.make_consts(), **W._params([], v10=True), **W.V10_REACH_SET}


@pytest.fixture(scope="module")
def K11():
    return W.make_consts(W._params([], v11=True))


# -- 1. the reference -------------------------------------------------------------------------------
def test_v11_names_keys_and_state(K10r, K11):
    """v11 is v10r's constants plus v9's range keys, and nothing else; v9's 30 floats"""
    assert W.resolve_walk_ref("analytic11") == W.WALK_REF_V11
    Kz, K10z = W.load_consts(W.WALK_REF_V11), W.load_consts(W.WALK_REF_V10R)
    assert_pin_is_current(K11, Kz)
    assert set(Kz) - set(K10z) == set(W.V8_PARAMS) | set(W.V9_PARAMS) | {"v11"}
    for k, v in K10z.items():
        assert np.array_equal(v, Kz[k]), k                          # the committed files, plant numbers too
    K9z = W.load_consts(W.WALK_REF_V9)
    for k in set(W.V8_PARAMS) | set(W.V9_PARAMS):
        assert Kz[k] == K9z[k], k
    assert W.wref_n(K11) == 30 and W.wref_n(K10r) == 29 and "v11" not in K10r


def test_v11_without_a_return_is_v10r():
    """every reading at the sensor's 2.0 m (no return, or no sensor), or no readings: the targets and v10r's 29 floats
    bit for bit on random states, feedback off and on, with arm reactions running and starting"""
    K11, K10r = W.load_consts(W.WALK_REF_V11), W.load_consts(W.WALK_REF_V10R)
    s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(111), 1024, K11)
    s0[:, N9] = 0.0
    for fb in (False, True):
        sa, qa = W.wref_step(K10r, s0[:, :N9], cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le)
        for r in (np.full((1024, 1), 2.0), None):
            sb, qb = W.wref_step(K11, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=r)
            assert np.array_equal(qa, qb) and np.array_equal(sa, sb[:, :N9]) and np.all(sb[:, N9] == 0.0)


def test_v11_without_a_return_walks_as_v10r():
    """the same over 20 s of changing commands with an arm touch every 4 s: the whole rollout, tick for tick"""
    rng = np.random.default_rng(112)
    a = W.WalkRef(W.load_consts(W.WALK_REF_V10R), feedback=True)
    b = W.WalkRef(W.load_consts(W.WALK_REF_V11), feedback=True)
    rest, reacted = np.radians([-15.0, -15.0, -95.0, -95.0]), False
    for i in range(1000):
        if i % 100 == 0:
            cmd = rng.uniform([-0.1, -0.1, -0.5], [0.24, 0.1, 0.5]) * (i % 500 != 0)
        kw = dict(up=rng.normal([0.0, 0.0, 1.0], 0.03), gyro=rng.normal(0.0, 0.2, 3), legerr=rng.normal(0.0, 0.02, 6),
                  arm=rest + (np.array([0.5, 0.0, 0.0, 0.0]) if i % 200 == 199 else 0.0))
        ph = W._wrap(i * 2 * np.pi * 0.75 * 0.02)
        qa, qb = a.step(cmd, ph, 0.75, **kw), b.step(cmd, ph, 0.75, rng=[2.0], **kw)
        assert np.array_equal(qa, qb) and np.array_equal(a.s, b.s[:N9]), i
        reacted |= a.s[N + 1] > 0
    assert reacted


def test_v11_near_reading_starts_v9s_reaction(K11):
    near, far = np.full((4, 1), K11["rg_x"] - 0.01), np.full((4, 1), K11["rg_x"] + 0.01)
    s, _ = _tick(K11, _walking(K11), near)
    np.testing.assert_allclose(s[:, N + 1], 0.3 + 1.5)
    assert np.all(s[:, N9] == 1.0)
    s, _ = _tick(K11, _walking(K11), far)
    assert np.all(s[:, N + 1] == 0.0) and np.all(s[:, N9] == 0.0)


def test_v11_numpy_and_jax_agree(K11):
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    jax.config.update("jax_enable_x64", True)
    try:
        s0, cmd, ph, f, up, gy, arm, le = _inputs(np.random.default_rng(113), 64, K11)
        s0[:21, N + 1] = 0.0
        rr = np.random.default_rng(114).uniform(0.5, 2.5, (64, 1)) * K11["rg_x"]
        for fb in (False, True):
            s_np, q_np = W.wref_step(K11, s0, cmd, ph, f, up, gy, 0.02, fb, arm=arm, legerr=le, rng=rr)
            s_j, q_j = jax.jit(lambda *a: W.wref_step(K11, *a[:6], 0.02, fb, xp=jnp, arm=a[6], legerr=a[7], rng=a[8]))(
                *(jnp.asarray(x) for x in (s0, cmd, ph, f, up, gy, arm, le, rr)))
            np.testing.assert_allclose(np.asarray(s_j), s_np, atol=1e-9)
            np.testing.assert_allclose(np.asarray(q_j), q_np, atol=1e-9)
    finally:
        jax.config.update("jax_enable_x64", False)


# -- 2. v1-v10 untouched ----------------------------------------------------------------------------
@pytest.mark.parametrize("ref,flags", [("analytic", [])] + [(f"analytic{i}", [f"--v{i}"]) for i in range(2, 11)] + [
    ("walk_ref_v6ar_v10r.npz", ["--v10", "--set", "sat_p=2", "wz_share=0.6"])])
def test_v1_to_v10_unchanged(ref, flags, tmp_path, monkeypatch):
    Kz = W.load_consts(W.resolve_walk_ref(ref))
    assert "v11" not in Kz
    out = tmp_path / "ref.npz"
    record_on_the_pins_plant(monkeypatch, W, Kz)
    W.main(["record", *flags, "--out", str(out)])
    a, b = np.load(W.resolve_walk_ref(ref)), np.load(out)
    assert np.array_equal(a["cycle_q"], b["cycle_q"])
    assert json.loads(str(a["params_json"])) == json.loads(str(b["params_json"]))


# -- 3. envs, trainer, preflight, referee -------------------------------------------------------------
def test_v11_envs_trainer_preflight_referee(tmp_path):
    import jax
    import train_mjx
    from env_mjx import BimoMJXEnv
    line = ["--walk-ref", "analytic11", "--walk-ref-residual", "0.15", "--walk-ref-feedback"]
    with pytest.raises(SystemExit):
        train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + line))
    g = BimoMJXEnv(**train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + line + ["--range-sensor"])))
    st = jax.jit(g.step)(g.reset(jax.random.PRNGKey(0)), jax.numpy.zeros(g.action_size))
    assert st.wref.shape == (30,) and g._wr_K.get("v11") and bool(np.all(np.isfinite(np.asarray(st.wref))))
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_v11", os.path.join(ROOT, "infra", "night",
                                                                                 "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    head = ("BRANCH=main\n# test\n--out v11_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 {' '.join(line)}")
    jf = tmp_path / "0101270001-x"
    jf.write_text(head + " --range-sensor\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text(head + "\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("analytic11 requires --range-sensor" in x for x in e["errors"])
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic11", True)
    assert cfg["range_sensor"]["max_range"] == 2.0
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    env.reset(seed=0)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert env._wref.shape == (30,) and env._wr_K.get("v11")


def test_cpu_mjx_parity_v11():
    """sim/mjx/parity_test.py R30v11, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref11"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]


# -- 4. the falls driver (sim/walk_room_falls.py) -----------------------------------------------------
def test_room_falls_names_the_cause():
    """the tip is the last lean past 0.25 rad for good; the cause is the last thing touched in the 1.5 s before it"""
    import walk_room_falls as F
    assert F.split_ref("analytic11@rg_x=0.35+rg_back=0.5") == ("analytic11", dict(rg_x=0.35, rg_back=0.5))
    row = dict(tilt=0.0, x=0.0, y=0.0, cmd=[0.2, 0.0, 0.0], tmr=0.0, kind=0.0, rd=1.0, hits=[])
    L = [dict(row) for _ in range(300)]
    for r in L[:20] + L[250:]:
        r["tilt"] = 0.5                                             # an early lean it recovers from, then the fall
    for j in range(200, 211):
        L[j]["hits"] = [("furniture", "L_forearm", 0.2, 0.2, 0.4)]
    L[230]["hits"] = [("cable", "R_foot", 0.0, -0.05, 0.0)]
    o = F.summary(L, True, 0.02)
    assert o["tip"] == pytest.approx(5.0) and o["cause"] == "cable" and o["groups"] == ["cable", "furniture"]
    L[230]["hits"] = []
    o = F.summary(L, True, 0.02)
    assert o["cause"] == "furniture" and o["touch"] == pytest.approx(4.0) and o["bearing"] == pytest.approx(45.0)
    for j in range(200, 211):
        L[j]["hits"] = []
    assert F.summary(L, True, 0.02)["cause"] == "none"
    assert F.sign_p(0, 0) == 1.0 and F.sign_p(9, 2) == pytest.approx(0.0654, abs=1e-3)
