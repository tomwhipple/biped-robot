"""--walk-ref-residual-pitch-react (#417 section 21, arm R8): the reaction-gated pitch authority.

  1. OFF: the default is off in both envs, the trainer records nothing, and the map is R7's (the per-joint scale of
     walk_ref_residual_pitch); react equal to pitch gives R7's targets bit for bit even with v3's reaction running,
     and with the reaction never engaged the option changes nothing.
  2. THE GATE: the sagittal chain's scale is pitch + (react - pitch) h, h = v3's reaction level in the reference
     state after this tick's step (walk_ref_analytic.react_gate); every other joint keeps walk_ref_residual; a push
     on the forearm while walking engages it (h ramps 0 -> 1) and the pitch scale follows; observation and action
     shapes are unchanged.
  3. THE TRAINER / NIGHT: train_mjx maps the flag into env_kw (-> config.json) and rejects it without
     --walk-ref-residual-pitch or --walk-ref-feedback or below 0; the envs reject it without v3; preflight builds
     the env from a job line with it and rejects a bad value, a missing dependency or a non-v3 reference; the
     distill env and the referee inherit it from config.json.
  4. CPU == MJX: parity_test.py R34 (`--residual-pitch-react`), in a subprocess.
"""
import importlib.util
import inspect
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

import walk_ref_analytic as WRA  # noqa: E402

XML = "bimo_biped_v6ar_meas_sole.xml"
ARGS = ["--robot", "--xml", XML, "--servo-kp-scale", "asbuilt", "--precision", "--mjx-impl", "jax",
        "--family", "loco", "--action-map", "full", "--quantize", "--supply-voltage", "12",
        "--gait-freq", "0.7,0.8"]
WR = ["--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
      "--walk-ref-residual-pitch", "0.05"]
B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")
PITCH = ("L_hip_pitch", "L_knee", "L_ankle", "R_hip_pitch", "R_knee", "R_ankle")
H, TM = WRA.WREF_N, WRA.WREF_N + 1


def _kw(*extra, args=ARGS):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(list(args) + list(extra)))


def _cpu(**kw):
    import robot_plant
    import walker_env as W
    import paths
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=False,
                gait_clock=True, imu_obs=True, w_mimic=1.0, cmd_fixed=(0.12, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
                walk_ref="analytic3", walk_ref_residual=0.15, walk_ref_feedback=True,
                walk_ref_residual_pitch=0.05)
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


def _push_walk(e, push=True, n=400, rng=None):
    """walk forward (zero or random actions), a 15 N push backward on the right forearm at ticks 300-309;
    per tick: (h after the step, the pitch-chain scale the step used, the policy targets, the action)"""
    import mujoco
    e.reset(seed=0)
    bid = mujoco.mj_name2id(e.model, mujoco.mjtObj.mjOBJ_BODY, "R_forearm")
    pitch = np.array([nm in PITCH for nm in e._act_names])
    out = []
    for k in range(n):
        e.data.xfrc_applied[bid, :3] = (-15.0, 0.0, 0.0) if (push and 300 <= k < 310) else (0.0, 0.0, 0.0)
        a = (np.zeros(12, np.float32) if rng is None else rng.uniform(-1, 1, 12).astype(np.float32))
        e.step(a)
        out.append((float(e._wref[H]), e._action_to_ctrl(a), a, e._wr_q.copy()))
    return out, pitch


# -- 1. off ------------------------------------------------------------------------------------
def test_default_off_and_not_recorded():
    import walker_env as W
    from env_mjx import BimoMJXEnv
    for cls in (W.BimoWalkerEnv, BimoMJXEnv):
        assert inspect.signature(cls.__init__).parameters["walk_ref_residual_pitch_react"].default is None
    assert "walk_ref_residual_pitch_react" not in _kw(*WR)
    e = _cpu()
    assert e.walk_ref_residual_pitch_react is None and e._wr_react_d is None


def test_helpers():
    names = list(WRA.LEG_JOINTS)
    d = WRA.residual_react_delta(names, 0.15, 0.05, 0.15)
    assert d.shape == (12,) and d.dtype == np.float64
    for n, v in zip(names, d):
        assert np.isclose(v, 0.10 if n in PITCH else 0.0) and (v == 0.0) == (n not in PITCH), n
    assert not WRA.residual_react_delta(names, 0.15, 0.05, 0.05).any()
    base = WRA.residual_scale(names, 0.15, 0.05)
    np.testing.assert_array_equal(WRA.residual_react_scale(base, d, 0.0), base)
    np.testing.assert_allclose(WRA.residual_react_scale(base, d, 1.0), WRA.residual_scale(names, 0.15, 0.15))
    s = np.zeros(WRA.wref_n(dict(v3=1)))
    s[H] = 0.37
    assert WRA.react_gate(s) == 0.37
    for bad in ((0.15, None, 0.15), (0.15, 0.05, -0.1), (0.0, 0.05, 0.15)):
        with pytest.raises(ValueError):
            WRA.residual_react_delta(names, *bad)


def test_react_equal_pitch_is_r7_bit_for_bit_with_the_reaction_running():
    r7, eq = _cpu(), _cpu(walk_ref_residual_pitch_react=0.05)
    o7, _ = _push_walk(r7, rng=np.random.default_rng(1))
    oe, _ = _push_walk(eq, rng=np.random.default_rng(1))
    assert max(x[0] for x in oe) == 1.0                      # the reaction ran
    for x, y in zip(o7, oe):
        np.testing.assert_array_equal(x[1], y[1])
    np.testing.assert_array_equal(r7.data.qpos, eq.data.qpos)


def test_no_reaction_no_difference():
    r7, rx = _cpu(), _cpu(walk_ref_residual_pitch_react=0.15)
    for e in (r7, rx):
        e.reset(seed=4)
    rng = np.random.default_rng(0)
    for _ in range(60):
        a = rng.uniform(-1, 1, 12).astype(np.float32)
        o1, r1 = r7.step(a)[:2]
        o2, r2 = rx.step(a)[:2]
        np.testing.assert_array_equal(o1, o2)
        assert r1 == r2 and rx._wref[H] == 0.0
        np.testing.assert_array_equal(r7._action_to_ctrl(a), rx._action_to_ctrl(a))
    np.testing.assert_array_equal(r7.data.qpos, rx.data.qpos)


# -- 2. the gate ----------------------------------------------------------------------------------
@pytest.mark.parametrize("S2", [0.15, 0.0])
def test_gated_map_follows_h(S2):
    e = _cpu(walk_ref_residual_pitch_react=S2)
    assert e.action_space.shape == (12,) and e.observation_space.shape == _cpu().observation_space.shape
    out, pitch = _push_walk(e)
    hs = np.array([x[0] for x in out])
    assert hs[:300].max() == 0.0 and hs.max() == 1.0 and ((hs > 0) & (hs < 1)).any()
    a = np.linspace(-1, 1, 12).astype(np.float32)
    # check the map at the current (last) tick and at an engaged mid-ramp state set by hand
    for h_set in (None, 0.4, 1.0, 0.0):
        if h_set is not None:
            e._wref[H] = h_set
        h = float(e._wref[H])
        want = np.clip(e._wr_q + np.where(pitch, 0.05 + (S2 - 0.05) * h, 0.15) * a, e._lo, e._hi)
        np.testing.assert_allclose(e._action_to_ctrl(a), want, atol=1e-7)
    # in the walk: before the push the R7 map, engaged the gated one
    for k in (299, 303, 306, 330):
        h, tgt, act, q = out[k]
        want = np.clip(q + (np.where(pitch, 0.05 + (S2 - 0.05) * h, 0.15)).astype(np.float32) * act,
                       e._lo, e._hi)
        np.testing.assert_array_equal(tgt, want)


def test_mjx_vectors_and_rejects():
    from env_mjx import BimoMJXEnv
    g = BimoMJXEnv(**_kw(*WR, "--walk-ref-residual-pitch-react", "0.15"))
    d = np.asarray(g._wr_react_d)
    assert d.shape == (12,) and d.dtype == np.float32
    for n, v in zip(g._act_names, d):
        assert np.isclose(v, 0.10 if n in PITCH else 0.0), n
    assert g.walk_ref_residual_pitch_react == 0.15 and BimoMJXEnv(**_kw(*WR))._wr_react_d is None
    for bad in (dict(walk_ref_residual_pitch=None), dict(walk_ref_feedback=False),
                dict(walk_ref="analytic2"), dict(walk_ref_residual_pitch_react=-0.1)):
        with pytest.raises(ValueError):
            _cpu(**dict(dict(walk_ref_residual_pitch_react=0.15), **bad))


def test_mjx_step_uses_the_gate():
    """MJX: one jitted step from the same state with h forced to 0 and to 1 (timer running): the pitch
    targets differ by (react - pitch) x action, every other joint is equal"""
    import jax
    import jax.numpy as jp
    from env_mjx import BimoMJXEnv
    g = BimoMJXEnv(**_kw(*WR, "--walk-ref-residual-pitch-react", "0.15"))
    step = jax.jit(g.step)
    st = g.reset(jax.random.PRNGKey(0))
    a = jp.asarray(np.linspace(-0.9, 0.9, 12).astype(np.float32))
    tg = {}
    for h in (0.0, 1.0):
        w = st.wref.at[H].set(h).at[TM].set(2.0 if h else 0.0)
        tg[h] = np.asarray(step(st._replace(wref=w), a).last_target)
    pitch = np.array([nm in PITCH for nm in g._act_names])
    # last_target is the servo vector: map the policy joints
    idx = np.array([g._servo_names.index(n) for n in g._act_names])
    dt = tg[1.0][idx] - tg[0.0][idx]
    assert np.abs(dt[pitch]).max() > 0.02 and np.abs(dt[~pitch]).max() < 1e-6


# -- 3. the trainer, preflight, distill, referee -------------------------------------------------
def test_trainer_flag():
    kw = _kw(*WR, "--walk-ref-residual-pitch-react", "0.15")
    assert kw["walk_ref_residual_pitch_react"] == 0.15 and kw["walk_ref_residual_pitch"] == 0.05
    json.dumps(kw)
    assert _kw(*WR, "--walk-ref-residual-pitch-react", "0")["walk_ref_residual_pitch_react"] == 0.0
    wr_nofb = ["--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-residual-pitch", "0.05"]
    for bad in (["--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-feedback",
                 "--walk-ref-residual-pitch-react", "0.15"],
                wr_nofb + ["--walk-ref-residual-pitch-react", "0.15"],
                WR + ["--walk-ref-residual-pitch-react", "-0.1"]):
        with pytest.raises(SystemExit):
            _kw(*bad)


def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_rpr", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_preflight(tmp_path):
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223280001-x"
    head = ("BRANCH=sim/walk-v9-r8\n# test\n--out residual_pitch_react_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 ")
    ok_line = ("--walk-ref analytic3 --walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05 "
               "--walk-ref-residual-pitch-react 0.15\n")
    jf.write_text(head + ok_line)
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    for line, msg in (
            (ok_line.replace("0.15\n", "-1\n"), "--walk-ref-residual-pitch-react: expected"),
            (ok_line.replace("--walk-ref-residual-pitch 0.05 ", ""),
             "--walk-ref-residual-pitch-react requires --walk-ref-residual-pitch"),
            (ok_line.replace("--walk-ref-feedback ", ""), "--walk-ref-residual-pitch-react requires --walk-ref-feedback"),
            (ok_line.replace("analytic3", "analytic2"), "needs --walk-ref analytic3")):
        jf.write_text(head + line)
        e = pf.check_job(str(jf), set())
        assert not e["ok"] and any(msg in x for x in e["errors"]), (line, e)


def test_distill_and_referee_inherit_it():
    import distill_student as DS
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic3", True)
    cfg["walk_ref_residual"] = 0.15
    cfg["walk_ref_residual_pitch"] = 0.05
    cfg["walk_ref_residual_pitch_react"] = 0.15
    kw = DS.env_kwargs(cfg, "jax", 8)
    assert kw["walk_ref_residual_pitch_react"] == 0.15
    assert "walk_ref_residual_pitch_react" in EP._ENV_PARAMS
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env.walk_ref_residual_pitch_react == 0.15
    assert sorted(set(np.round(env._wr_react_d, 12).tolist())) == [0.0, 0.1]
    del cfg["walk_ref_residual_pitch_react"]
    assert EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))._wr_react_d is None


# -- 4. CPU == MJX -------------------------------------------------------------------------------
def test_cpu_mjx_parity_r34():
    """sim/mjx/parity_test.py R34, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--residual-pitch-react"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
