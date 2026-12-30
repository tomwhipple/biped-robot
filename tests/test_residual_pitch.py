"""--walk-ref-residual-pitch (#417 section 19, arm R7): the per-joint residual authority.

  1. OFF: the default is off in both envs, the trainer records nothing, and the map is the parent's (the scalar
     walk_ref_residual); S equal to walk_ref_residual gives the same targets bit for bit.
  2. THE MAP: S scales both legs' hip pitch, knee and ankle pitch, walk_ref_residual every other joint; S 0
     leaves the pitch channels at the reference; the action count is unchanged (12).
  3. THE TRAINER / NIGHT: train_mjx maps the flag into env_kw (-> config.json) and rejects it without
     --walk-ref-residual or below 0; preflight builds the env from a job line with it and rejects a bad value
     or a missing --walk-ref-residual; the distill env and the referee inherit it from config.json.
  4. CPU == MJX: parity_test.py R33 (`--residual-pitch`), in a subprocess.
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
WR = ["--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-feedback"]
B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")
PITCH = ("L_hip_pitch", "L_knee", "L_ankle", "R_hip_pitch", "R_knee", "R_ankle")


def _kw(*extra, args=ARGS):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(list(args) + list(extra)))


def _cpu(**kw):
    import robot_plant
    import walker_env as W
    import paths
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=False,
                gait_clock=True, imu_obs=True, w_mimic=1.0, cmd_fixed=(0.12, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
                walk_ref="analytic3", walk_ref_residual=0.15, walk_ref_feedback=True)
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


def _walk(e, n=30, seed=0):
    e.reset(seed=seed)
    z = np.zeros(e.action_space.shape, np.float32)
    for _ in range(n):
        e.step(z)
    return e._wr_q.copy()


# -- 1. off ------------------------------------------------------------------------------------
def test_default_off_and_not_recorded():
    import walker_env as W
    from env_mjx import BimoMJXEnv
    for cls in (W.BimoWalkerEnv, BimoMJXEnv):
        assert inspect.signature(cls.__init__).parameters["walk_ref_residual_pitch"].default is None
    assert "walk_ref_residual_pitch" not in _kw(*WR)
    e = _cpu()
    assert e.walk_ref_residual_pitch is None and e._wr_scale == 0.15 and isinstance(e._wr_scale, float)


def test_scale_helper():
    names = list(WRA.LEG_JOINTS)
    assert WRA.residual_scale(names, 0.15) == 0.15 and isinstance(WRA.residual_scale(names, 0.15), float)
    s = WRA.residual_scale(names, 0.15, 0.05)
    assert s.shape == (12,)
    for n, v in zip(names, s):
        assert v == (0.05 if n in PITCH else 0.15), n
    with pytest.raises(ValueError):
        WRA.residual_scale(names, 0.0, 0.05)
    with pytest.raises(ValueError):
        WRA.residual_scale(names, 0.15, -0.01)


def test_off_equals_pitch_at_the_residual_bit_for_bit():
    off, eq = _cpu(), _cpu(walk_ref_residual_pitch=0.15)
    for e in (off, eq):
        e.reset(seed=4)
    rng = np.random.default_rng(0)
    for _ in range(25):
        a = rng.uniform(-1, 1, off.action_space.shape).astype(np.float32)
        o1, r1 = off.step(a)[:2]
        o2, r2 = eq.step(a)[:2]
        np.testing.assert_array_equal(o1, o2)
        assert r1 == r2
        np.testing.assert_array_equal(off._action_to_ctrl(a), eq._action_to_ctrl(a))   # (after a step: the reference)
    np.testing.assert_array_equal(off.data.qpos, eq.data.qpos)


# -- 2. the map --------------------------------------------------------------------------------
@pytest.mark.parametrize("S", [0.075, 0.05, 0.0])
def test_pitch_map(S):
    e = _cpu(walk_ref_residual_pitch=S)
    assert e.action_space.shape == (12,)
    q = _walk(e)
    assert e._wref[0] > 0.0
    pitch = np.array([n in PITCH for n in e._act_names])
    assert pitch.sum() == 6
    a = np.linspace(-1, 1, 12).astype(np.float32)
    want = np.clip(q + np.where(pitch, S, 0.15) * a, e._lo, e._hi)
    np.testing.assert_allclose(e._action_to_ctrl(a), want, atol=1e-7)
    z = np.zeros(12, np.float32)
    np.testing.assert_array_equal(e._action_to_ctrl(z), np.clip(q, e._lo, e._hi))   # action 0 = the reference
    if S == 0.0:
        np.testing.assert_array_equal(e._action_to_ctrl(a)[pitch], np.clip(q, e._lo, e._hi)[pitch])


def test_mjx_scale_vector():
    from env_mjx import BimoMJXEnv
    g = BimoMJXEnv(**_kw(*WR, "--walk-ref-residual-pitch", "0.05"))
    s = np.asarray(g._wr_scale)
    assert s.shape == (12,) and s.dtype == np.float32
    for n, v in zip(g._act_names, s):
        assert np.isclose(v, 0.05 if n in PITCH else 0.15), n
    g0 = BimoMJXEnv(**_kw(*WR))
    assert g0.walk_ref_residual_pitch is None and g0._wr_scale == 0.15


def test_env_rejects_bad_combinations():
    with pytest.raises(ValueError):
        _cpu(walk_ref_residual=0.0, walk_ref_feedback=False, walk_ref_residual_pitch=0.05)
    with pytest.raises(ValueError):
        _cpu(walk_ref=None, walk_ref_residual=0.0, walk_ref_feedback=False, walk_ref_residual_pitch=0.05)
    with pytest.raises(ValueError):
        _cpu(walk_ref_residual_pitch=-0.05)


# -- 3. the trainer, preflight, distill, referee -------------------------------------------------
def test_trainer_flag():
    kw = _kw(*WR, "--walk-ref-residual-pitch", "0.05")
    assert kw["walk_ref_residual_pitch"] == 0.05
    json.dumps(kw)
    assert _kw(*WR, "--walk-ref-residual-pitch", "0")["walk_ref_residual_pitch"] == 0.0
    for bad in (["--walk-ref", "analytic3", "--walk-ref-residual-pitch", "0.05"],
                WR + ["--walk-ref-residual-pitch", "-0.1"]):
        with pytest.raises(SystemExit):
            _kw(*bad)


def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_rp", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_preflight(tmp_path):
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223260001-x"
    head = ("BRANCH=sim/walk-v9-r7\n# test\n--out residual_pitch_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic3 ")
    jf.write_text(head + "--walk-ref-residual 0.15 --walk-ref-feedback --walk-ref-residual-pitch 0.05\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text(head + "--walk-ref-residual 0.15 --walk-ref-residual-pitch 0\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text(head + "--walk-ref-residual 0.15 --walk-ref-residual-pitch -1\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--walk-ref-residual-pitch: expected" in x for x in e["errors"]), e
    jf.write_text(head + "--walk-ref-residual-pitch 0.05\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--walk-ref-residual-pitch requires --walk-ref-residual" in x
                               for x in e["errors"]), e


def test_distill_and_referee_inherit_it():
    import distill_student as DS
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic3", True)
    cfg["walk_ref_residual_pitch"] = 0.05
    kw = DS.env_kwargs(cfg, "jax", 8)
    assert kw["walk_ref_residual_pitch"] == 0.05
    assert "walk_ref_residual_pitch" in EP._ENV_PARAMS
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env.walk_ref_residual_pitch == 0.05
    s = np.asarray(env._wr_scale)
    assert sorted(set(s.tolist())) == [0.05, 0.15]
    del cfg["walk_ref_residual_pitch"]
    assert EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"])).walk_ref_residual_pitch is None


# -- 4. CPU == MJX -------------------------------------------------------------------------------
def test_cpu_mjx_parity_r33():
    """sim/mjx/parity_test.py R33, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--residual-pitch"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
