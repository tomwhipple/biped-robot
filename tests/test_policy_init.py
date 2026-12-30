"""Starting at the reference (#417, docs/design-v6/2026-12-22-walk-ref-analytic.md section 13).

  1. OFF: the flags default off; train_mjx's network factory is then brax's make_ppo_networks partial
     with the sizes the parent commit passed, so the initial params hash as brax's own; the envs'
     w_residual defaults to 0 and build_env_kw records nothing.
  2. --policy-zero-init: the policy's mean is exactly 0 for any observation (deterministic action 0);
     the hidden layers, the scale half and the value net are brax's.
  3. --policy-init-std S: the Gaussian's (pre-tanh) scale is S for every observation and action, and
     it stays a learned parameter (its gradient reaches the bias).
  4. Config round trip: the flags land in config.json's train dict, w_residual in the env kwargs that
     the distill env and the referee rebuild from it; bad values and --init-from are refused.
  5. Preflight accepts the flags (and refuses the bad ones).
  6. The residual cost: reward(w) - reward(0) = -w mean(clip(a)^2) in the CPU env; CPU == MJX is
     parity_test.py R32 (`--residual-cost`), in a subprocess.
"""
import functools
import hashlib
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

import jax  # noqa: E402
import jax.numpy as jp  # noqa: E402

XML = "bimo_biped_v6ar_meas_sole.xml"
ARGS = ["--robot", "--xml", XML, "--servo-kp-scale", "asbuilt", "--precision", "--mjx-impl", "jax",
        "--family", "loco", "--action-map", "full", "--quantize", "--supply-voltage", "12",
        "--gait-freq", "0.7,0.8", "--walk-ref", "analytic", "--walk-ref-residual", "0.15"]
OBS, ACT = 165, 12


def _args(*extra):
    import train_mjx
    a = train_mjx.make_parser().parse_args(ARGS + list(extra))
    return a, train_mjx.build_env_kw(a)


def _nets(args):
    import train_mjx
    from brax.training.acme import running_statistics
    return train_mjx.make_network_factory(args)(
        OBS, ACT, preprocess_observations_fn=running_statistics.normalize)


def _norm():
    from brax.training.acme import running_statistics, specs
    return running_statistics.init_state(specs.Array((OBS,), jp.float32))


def _obs(n=32, seed=0):
    return jp.asarray(np.random.default_rng(seed).normal(0.0, 3.0, (n, OBS)), jp.float32)


def _hash(tree):
    h = hashlib.sha256()
    for leaf in jax.tree_util.tree_leaves(tree):
        h.update(np.asarray(leaf).tobytes())
    return h.hexdigest()


def _last(params):
    layers = params["params"]
    return layers[max((k for k in layers if k.startswith("hidden_")), key=lambda k: int(k[7:]))]


KEY = jax.random.PRNGKey(84)


# -- 1. off ----------------------------------------------------------------------------------
def test_defaults_off_and_factory_is_brax():
    import walker_env as W
    from env_mjx import BimoMJXEnv
    from brax.training.agents.ppo import networks as ppo_networks
    a, kw = _args()
    assert a.policy_zero_init is False and a.policy_init_std is None and a.w_residual is None
    assert "w_residual" not in kw
    for cls in (W.BimoWalkerEnv, BimoMJXEnv):
        assert inspect.signature(cls.__init__).parameters["w_residual"].default == 0.0
    import train_mjx
    f = train_mjx.make_network_factory(a)
    # the parent commit's literal partial (train_mjx.main before #417 section 13)
    parent = functools.partial(ppo_networks.make_ppo_networks,
                               policy_hidden_layer_sizes=(512, 256, 128),
                               value_hidden_layer_sizes=(512, 256, 128))
    assert isinstance(f, functools.partial) and f.func is parent.func
    assert f.args == parent.args and f.keywords == parent.keywords
    from brax.training.acme import running_statistics
    n_off = f(OBS, ACT, preprocess_observations_fn=running_statistics.normalize)
    n_par = parent(OBS, ACT, preprocess_observations_fn=running_statistics.normalize)
    assert _hash(n_off.policy_network.init(KEY)) == _hash(n_par.policy_network.init(KEY))
    assert _hash(n_off.value_network.init(KEY)) == _hash(n_par.value_network.init(KEY))


# -- 2. zero mean ------------------------------------------------------------------------------
def test_zero_mean_at_init():
    a_off, _ = _args()
    a_on, _ = _args("--policy-zero-init")
    off, on = _nets(a_off), _nets(a_on)
    p_off, p_on = off.policy_network.init(KEY), on.policy_network.init(KEY)
    obs = _obs()
    lg_off = np.asarray(off.policy_network.apply(_norm(), p_off, obs))
    lg_on = np.asarray(on.policy_network.apply(_norm(), p_on, obs))
    assert np.all(lg_on[:, :ACT] == 0.0)                         # the mean, exactly
    assert np.all(np.asarray(on.parametric_action_distribution.mode(jp.asarray(lg_on))) == 0.0)
    np.testing.assert_array_equal(lg_on[:, ACT:], lg_off[:, ACT:])   # brax's scale head untouched
    assert np.abs(lg_off[:, :ACT]).max() > 1e-3                  # brax's own mean is not zero
    # every other layer and the value net: brax's init
    for k in p_off["params"]:
        if p_off["params"][k] is not _last(p_off):
            for leaf in ("kernel", "bias"):
                np.testing.assert_array_equal(p_on["params"][k][leaf], p_off["params"][k][leaf])
    assert _hash(on.value_network.init(KEY)) == _hash(off.value_network.init(KEY))


# -- 3. the std ---------------------------------------------------------------------------------
@pytest.mark.parametrize("s", [0.3, 0.15, 0.08, 0.04])
def test_std_as_set_state_independent_and_learnable(s):
    a, _ = _args("--policy-zero-init", "--policy-init-std", str(s))
    nets = _nets(a)
    dist = nets.parametric_action_distribution
    p = nets.policy_network.init(KEY)
    obs = _obs(64, seed=1)
    lg = nets.policy_network.apply(_norm(), p, obs)
    scale = np.asarray(dist.create_dist(lg).scale)
    np.testing.assert_allclose(scale, s, rtol=1e-6)               # every obs, every action
    assert np.all(np.asarray(lg)[:, :ACT] == 0.0)

    def mean_scale(pp):
        return jp.mean(dist.create_dist(nets.policy_network.apply(_norm(), pp, obs)).scale)
    g = _last(jax.grad(mean_scale)(p))
    assert np.all(np.asarray(g["bias"])[ACT:] > 0.0)              # a learned parameter


def test_std_alone_keeps_brax_mean():
    a_off, _ = _args()
    a_s, _ = _args("--policy-init-std", "0.2")
    off, on = _nets(a_off), _nets(a_s)
    obs = _obs()
    lg_off = np.asarray(off.policy_network.apply(_norm(), off.policy_network.init(KEY), obs))
    lg_on = np.asarray(on.policy_network.apply(_norm(), on.policy_network.init(KEY), obs))
    np.testing.assert_array_equal(lg_on[:, :ACT], lg_off[:, :ACT])
    np.testing.assert_allclose(np.asarray(on.parametric_action_distribution.create_dist(
        jp.asarray(lg_on)).scale), 0.2, rtol=1e-6)


def test_softplus_inverse_and_brax_default_scale():
    import train_mjx
    for y in (0.001, 0.04, 0.15, 0.6931, 3.0):
        assert abs(float(np.log1p(np.exp(train_mjx.softplus_inv(y)))) - y) < 1e-12 * max(1.0, y)
    # brax's scale at a zero raw output: softplus(0) + min_std
    from brax.training import distribution
    d = distribution.NormalTanhDistribution(ACT)
    assert abs(float(d.create_dist(jp.zeros(2 * ACT)).scale[0]) - (np.log(2.0) + 0.001)) < 1e-6


# -- 4. config round trip, refusals ------------------------------------------------------------
def test_config_round_trip_and_refusals():
    import distill_student as DS
    import eval_precision as EP
    from env_mjx import BimoMJXEnv
    a, kw = _args("--policy-zero-init", "--policy-init-std", "0.08", "--w-residual", "0.25")
    assert kw["w_residual"] == 0.25
    cfg = json.loads(json.dumps(dict(kw, train=vars(a))))        # what main() writes
    assert cfg["train"]["policy_zero_init"] is True and cfg["train"]["policy_init_std"] == 0.08
    assert cfg["train"]["w_residual"] == 0.25 and cfg["w_residual"] == 0.25
    dkw = DS.env_kwargs(cfg, "jax", 4)
    assert dkw["w_residual"] == 0.25 and "train" not in dkw
    assert BimoMJXEnv(**dkw).w_residual == 0.25
    assert "w_residual" in EP._ENV_PARAMS                          # the referee's CPU env takes it
    for bad in (["--policy-init-std", "0.0005"], ["--policy-init-std", "0"],
                ["--policy-zero-init", "--init-from", "robot_v9_walk_r1f_labc"],
                ["--policy-init-std", "0.1", "--init-from", "robot_v9_walk_r1f_labc"],
                ["--w-residual", "-0.1"]):
        with pytest.raises(SystemExit):
            _args(*bad)
    import walker_env as W
    with pytest.raises(ValueError):
        W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, w_residual=-1.0, **_cpu_kw())
    with pytest.raises(ValueError):
        BimoMJXEnv(**dict(dkw, w_residual=-1.0))


# -- 5. preflight ---------------------------------------------------------------------------------
def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_pi", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_preflight_accepts_the_flags(tmp_path):
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1223220001-x"
    head = ("BRANCH=sim/walk-v9-init\n# test\n--out policy_init_preflight_test_never_a_run{} --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic --walk-ref-residual 0.15 ")
    jf.write_text(head.format(1) + "--policy-zero-init --policy-init-std 0.08 --w-residual 0.25\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    for i, (bad, msg) in enumerate((("--policy-init-std 0.0001", "--policy-init-std"),
                                    ("--policy-init-std x", "--policy-init-std"),
                                    ("--policy-zero-init --init-from robot_v9_walk_r1f_labc",
                                     "fresh policy"),
                                    ("--w-residual -1", "--w-residual"))):
        jf.write_text(head.format(10 + i) + bad + "\n")
        e = pf.check_job(str(jf), set())
        assert not e["ok"] and any(msg in x for x in e["errors"]), (bad, e)


# -- 6. the residual cost -----------------------------------------------------------------------
def _cpu_kw():
    import robot_plant
    import paths
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=False,
                gait_clock=True, imu_obs=True, w_mimic=1.0, walk_ref="analytic",
                walk_ref_residual=0.15, cmd_fixed=(0.12, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    return base


def test_residual_cost_cpu():
    import walker_env as W
    base = _cpu_kw()
    on = W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, w_residual=0.5, **base)
    off = W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)
    on.reset(seed=4)
    off.reset(seed=4)
    rng = np.random.default_rng(4)
    for _ in range(25):
        a = rng.uniform(-1.5, 1.5, on.action_space.shape).astype(np.float32)
        r_on, r_off = on.step(a)[1], off.step(a)[1]
        assert abs((r_on - r_off) + 0.5 * float(np.mean(np.clip(a, -1, 1) ** 2))) < 1e-9
    np.testing.assert_array_equal(on.data.qpos, off.data.qpos)    # a reward term only


def test_cpu_mjx_parity():
    """sim/mjx/parity_test.py R32, in a subprocess (parity_test turns jax_enable_x64 on)."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--residual-cost"],
                       cwd=os.path.join(SIM, "mjx"), env=env, capture_output=True, text=True,
                       timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
