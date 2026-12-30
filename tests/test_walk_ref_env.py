"""--walk-ref (#417): the analytic walking reference (sim/walk_ref_analytic.py) in the training envs.

  1. OFF: the defaults are off in both envs, the trainer records nothing, the MJX state carries an empty
     reference state (the rest of the parity suite runs the off path bit for bit).
  2. THE MAP: with walk_ref_residual the leg targets are clip(reference + scale x action); action 0 is the
     reference; the mimic reward tracks it.
  3. THE TRAINER / NIGHT: train_mjx maps the flags into env_kw (-> config.json) and rejects them without
     --walk-ref or outside the loco family; preflight builds the env from a job line with them and rejects a
     missing npz; the distill env and the referee inherit them from config.json; the referee's
     --walk-ref-replay sets them up.
  4. ZERO ACTION: the env's own reference at action 0 walks exactly as walk_ref_analytic's open-loop rollout
     (the Part 1 grids).
  5. CPU == MJX: parity_test.py R30 (`--walk-ref`), in a subprocess.
  6. VERSION 2 (`analytic2`, section 15): the envs carry its 21-float state, the trainer / preflight / referee
     resolve the name, zero action walks as the rollout, and R30v2 (`--walk-ref2`).
  7. VERSION 3 (`analytic3`, section 16): the 23-float state, the arm servos' reading (the policy observation
     unchanged), a push on a forearm triggers the reaction, trainer / preflight / referee, zero action == the
     rollout, and R30v3 (`--walk-ref3`).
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
B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")


def _kw(*extra, args=ARGS):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(list(args) + list(extra)))


def _cpu(**kw):
    import robot_plant
    import walker_env as W
    import paths
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=False,
                gait_clock=True, imu_obs=True, w_mimic=1.0, cmd_fixed=(0.12, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


# -- 1. off --------------------------------------------------------------------------------
def test_defaults_off_and_not_recorded():
    import walker_env as W
    from env_mjx import BimoMJXEnv
    for cls in (W.BimoWalkerEnv, BimoMJXEnv):
        ps = inspect.signature(cls.__init__).parameters
        assert ps["walk_ref"].default is None
        assert ps["walk_ref_residual"].default == 0.0
        assert ps["walk_ref_feedback"].default is False
    kw = _kw()
    assert not any(k.startswith("walk_ref") for k in kw)


def test_off_env_carries_nothing():
    e = _cpu()
    e.reset(seed=0)
    e.step(np.zeros(e.action_space.shape, np.float32))
    assert e._wr_K is None and e._wref is None and e._wr_q is None


# -- 2. the map ----------------------------------------------------------------------------
def test_residual_map_and_zero_action_is_the_reference():
    e = _cpu(walk_ref="analytic", walk_ref_residual=0.15, walk_ref_feedback=True)
    e.reset(seed=0)
    z = np.zeros(e.action_space.shape, np.float32)
    for _ in range(30):
        e.step(z)
    q = e._wr_q.copy()
    assert e._wref[0] > 0.0                       # the walk command engaged the sway
    np.testing.assert_array_equal(e._action_to_ctrl(z), np.clip(q, e._lo, e._hi))
    a = np.linspace(-1, 1, len(q)).astype(np.float32)
    np.testing.assert_allclose(e._action_to_ctrl(a), np.clip(q + 0.15 * a, e._lo, e._hi), atol=1e-7)
    # the policy joints are the 12 leg joints, in the env's order
    np.testing.assert_array_equal(np.asarray(WRA.LEG_JOINTS)[e._wr_idx], e._act_names)


def test_mimic_tracks_the_reference_without_the_residual():
    """walk_ref alone (no residual): the action map is the plain full map, the mimic reward is the
    analytic reference's"""
    on = _cpu(walk_ref="analytic")
    off = _cpu()
    a = np.full(on.action_space.shape, 0.1, np.float32)
    np.testing.assert_array_equal(on._action_to_ctrl(a), off._action_to_ctrl(a))
    on.reset(seed=2)
    off.reset(seed=2)
    r_on = sum(on.step(np.zeros_like(a))[1] for _ in range(30))
    r_off = sum(off.step(np.zeros_like(a))[1] for _ in range(30))
    assert abs(r_on - r_off) > 1e-3


def test_env_rejects_bad_combinations():
    with pytest.raises(ValueError):
        _cpu(walk_ref_residual=0.15)
    with pytest.raises(ValueError):
        _cpu(walk_ref_feedback=True)
    with pytest.raises(ValueError):
        _cpu(walk_ref="analytic", gait_clock=False)
    with pytest.raises(ValueError):
        _cpu(walk_ref="no_such_reference.npz")
    with pytest.raises(ValueError):
        _cpu(walk_ref="analytic", walk_ref_residual=-0.1)


# -- 3. the trainer, preflight, distill, referee ----------------------------------------------
def test_trainer_flags():
    kw = _kw("--walk-ref", "analytic", "--walk-ref-residual", "0.15", "--walk-ref-feedback")
    assert kw["walk_ref"] == "analytic" and kw["walk_ref_residual"] == 0.15
    assert kw["walk_ref_feedback"] is True
    json.dumps(kw)                                                # config.json-ready
    kw = _kw("--walk-ref", "analytic")
    assert "walk_ref_residual" not in kw and "walk_ref_feedback" not in kw
    for bad in (["--walk-ref-residual", "0.15"], ["--walk-ref-feedback"]):
        with pytest.raises(SystemExit):
            _kw(*bad)
    args = [a if a != "loco" else "all" for a in ARGS]
    with pytest.raises(SystemExit):
        _kw("--walk-ref", "analytic", args=args)


def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_wr", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_preflight_builds_the_walk_ref_env(tmp_path):
    pf = _preflight()
    # the checkout under test, not the night clone (which has the npz once the branch is there)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1222220001-x"
    jf.write_text("BRANCH=sim/walk-v9-ref\n# test\n--out walk_ref_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic "
                  "--walk-ref-residual 0.15 --walk-ref-feedback\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text("BRANCH=sim/walk-v9-ref\n# test\n--out walk_ref_preflight_test_never_a_run2 --robot "
                  f"--xml {XML} --walk-ref no_such_reference.npz\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--walk-ref npz" in x for x in e["errors"]), e
    jf.write_text("BRANCH=sim/walk-v9-ref\n# test\n--out walk_ref_preflight_test_never_a_run3 --robot "
                  f"--xml {XML} --walk-ref-residual 0.15\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--walk-ref-residual requires --walk-ref" in x for x in e["errors"]), e


def test_distill_and_referee_inherit_it():
    import distill_student as DS
    import eval_precision as EP
    cfg = json.load(open(B1_CFG))
    EP.apply_walk_ref_replay(cfg, "analytic", True)
    assert cfg["walk_ref"] == "analytic" and cfg["walk_ref_residual"] == 0.15 and cfg["walk_ref_feedback"]
    # the distill env: the teacher's config.json -> BimoMJXEnv kwargs
    kw = DS.env_kwargs(cfg, "jax", 8)
    assert kw["walk_ref"] == "analytic" and kw["walk_ref_residual"] == 0.15 and kw["walk_ref_feedback"]
    # the referee's env from the same config
    for k in ("walk_ref", "walk_ref_residual", "walk_ref_feedback"):
        assert k in EP._ENV_PARAMS
    import paths
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K is not None and env.walk_ref_residual == 0.15 and env.walk_ref_feedback
    # a run's own residual scale is kept
    cfg2 = dict(json.load(open(B1_CFG)), walk_ref_residual=0.2)
    assert EP.apply_walk_ref_replay(cfg2)["walk_ref_residual"] == 0.2


# -- 4. zero action == the Part 1 rollout ----------------------------------------------------
@pytest.mark.parametrize("feedback", [False, True])
def test_zero_action_reproduces_the_open_loop_rollout(feedback):
    K = WRA.load_consts(WRA.resolve_walk_ref("analytic"))
    sched = [(1.0, (0.0, 0.0, 0.0)), (4.0, (0.12, 0.0, 0.0))]
    for seed in (3000, 3001):
        a = WRA.rollout(K, seed, sched, feedback=feedback)
        b = WRA.rollout(K, seed, sched, feedback=feedback, via_env=True)
        assert a["fell"] == b["fell"]
        # the wrapper goes through the full map's float32 inverse, the env adds the reference exactly
        assert abs(a["fwd"] - b["fwd"]) < 0.01 and abs(a["yaw"] - b["yaw"]) < 1.0, (a, b)


# -- 5. CPU == MJX -----------------------------------------------------------------------------
def test_cpu_mjx_parity():
    """sim/mjx/parity_test.py R30, in a subprocess (parity_test turns jax_enable_x64 on)."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]


# -- 6. version 2 ------------------------------------------------------------------------------
def test_v2_env_state_and_map():
    e = _cpu(walk_ref="analytic2", walk_ref_residual=0.15, walk_ref_feedback=True)
    e.reset(seed=0)
    z = np.zeros(e.action_space.shape, np.float32)
    for _ in range(30):
        e.step(z)
    assert e._wr_K.get("v2") and e._wref.shape == (WRA.wref_n(e._wr_K),) == (21,)
    np.testing.assert_array_equal(e._action_to_ctrl(z), np.clip(e._wr_q, e._lo, e._hi))
    from env_mjx import BimoMJXEnv
    g = BimoMJXEnv(**_kw("--walk-ref", "analytic2", "--walk-ref-residual", "0.15", "--walk-ref-feedback"))
    import jax
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (21,)


def test_v2_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic2", "--walk-ref-residual", "0.15", "--walk-ref-feedback")
    assert kw["walk_ref"] == "analytic2"
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223240001-x"
    jf.write_text("BRANCH=sim/walk-v9-ref2\n# test\n--out walk_ref2_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic2 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic2", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v2") and env.walk_ref_feedback


@pytest.mark.parametrize("feedback", [False, True])
def test_v2_zero_action_reproduces_the_rollout(feedback):
    K = WRA.load_consts(WRA.resolve_walk_ref("analytic2"))
    sched = [(1.0, (0.0, 0.0, 0.0)), (4.0, (0.12, 0.0, 0.0))]
    for seed in (3000, 3001):
        a = WRA.rollout(K, seed, sched, feedback=feedback)
        b = WRA.rollout(K, seed, sched, feedback=feedback, via_env=True)
        assert a["fell"] == b["fell"]
        assert abs(a["fwd"] - b["fwd"]) < 0.01 and abs(a["yaw"] - b["yaw"]) < 1.0, (a, b)


def test_cpu_mjx_parity_v2():
    """sim/mjx/parity_test.py R30v2, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref2"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]


# -- 7. version 3 (section 16): the arm servos as the wall signal ------------------------------
def test_v3_env_state_map_and_arm_reading():
    e = _cpu(walk_ref="analytic3", walk_ref_residual=0.15, walk_ref_feedback=True)
    e.reset(seed=0)
    z = np.zeros(e.action_space.shape, np.float32)
    for _ in range(30):
        e.step(z)
    assert e._wr_K.get("v3") and e._wref.shape == (WRA.wref_n(e._wr_K),) == (23,)
    np.testing.assert_array_equal(e._action_to_ctrl(z), np.clip(e._wr_q, e._lo, e._hi))
    # the arm reading: the held servos' joints, at encoder ticks, the policy observation untouched
    idx = e._wref_arm_idx()
    assert [e._servo_names[i] for i in idx] == list(WRA.WREF_ARM_SERVOS)
    a = e._wref_arm(idx)
    np.testing.assert_allclose(a, e.data.qpos[e._jq0 + idx], atol=np.radians(0.088))
    assert e.observation_space.shape == _cpu().observation_space.shape
    from env_mjx import BimoMJXEnv
    g = BimoMJXEnv(**_kw("--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-feedback"))
    import jax
    st = g.reset(jax.random.PRNGKey(0))
    assert st.wref.shape == (23,) and g._wref_arm(st).shape == (4,)


def test_v3_a_push_on_the_forearm_triggers_the_reaction():
    """walking forward on the CPU env, a 15 N push backward on the right forearm for 0.2 s: the shoulder
    deflects, the reaction starts and turns left (+); without the push nothing triggers"""
    import mujoco
    out = {}
    for push in (False, True):
        e = _cpu(walk_ref="analytic3", walk_ref_residual=0.15, walk_ref_feedback=True)
        e.reset(seed=0)
        bid = mujoco.mj_name2id(e.model, mujoco.mjtObj.mjOBJ_BODY, "R_forearm")
        z = np.zeros(e.action_space.shape, np.float32)
        tm = []
        for k in range(400):
            on = push and 300 <= k < 310
            e.data.xfrc_applied[bid, :3] = (-15.0, 0.0, 0.0) if on else (0.0, 0.0, 0.0)
            e.step(z)
            tm.append((e._wref[WRA.WREF_N + 1], e._wref[WRA.WREF_N + 2]))
        out[push] = np.array(tm)
    assert out[False][:, 0].max() == 0.0
    k = int(np.argmax(out[True][:, 0] > 0))
    assert 300 <= k <= 310 and out[True][k, 1] == 1.0


def test_v3_trainer_preflight_referee(tmp_path):
    kw = _kw("--walk-ref", "analytic3", "--walk-ref-residual", "0.15", "--walk-ref-feedback")
    assert kw["walk_ref"] == "analytic3"
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223250001-x"
    jf.write_text("BRANCH=sim/walk-v9-ref2\n# test\n--out walk_ref3_preflight_test_never_a_run --robot "
                  f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic3 "
                  "--walk-ref-residual 0.15 --walk-ref-feedback\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    import eval_precision as EP
    import paths
    cfg = EP.apply_walk_ref_replay(json.load(open(B1_CFG)), "analytic3", True)
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env._wr_K.get("v3") and env.walk_ref_feedback


@pytest.mark.parametrize("feedback", [False, True])
def test_v3_zero_action_reproduces_the_rollout(feedback):
    K = WRA.load_consts(WRA.resolve_walk_ref("analytic3"))
    sched = [(1.0, (0.0, 0.0, 0.0)), (4.0, (0.12, 0.0, 0.0))]
    for seed in (3000, 3001):
        a = WRA.rollout(K, seed, sched, feedback=feedback)
        b = WRA.rollout(K, seed, sched, feedback=feedback, via_env=True)
        assert a["fell"] == b["fell"]
        assert abs(a["fwd"] - b["fwd"]) < 0.01 and abs(a["yaw"] - b["yaw"]) < 1.0, (a, b)


def test_cpu_mjx_parity_v3():
    """sim/mjx/parity_test.py R30v3, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--walk-ref3"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
