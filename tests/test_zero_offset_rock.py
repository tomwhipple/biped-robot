"""--zero-offset-rock-deg R --zero-offset-rock-prob P (#417 section 24, arm R11): the per-leg calibration tilt DR.

  1. THE PATTERN: rock_layout splits a per-leg sole-flat tilt change (+r left, -r right) in thirds over hip pitch,
     knee and ankle pitch; the lean is kept, every pitch-chain joint is clipped to ROCK_CLIP_DEG; leg_tilts
     reproduces section 23's seed-707 numbers.
  2. OFF: the default is off in both envs, the trainer records nothing, the draws are the parent's (no RNG used).
  3. THE DRAW: on, both envs keep the plain draw and add r x the layout on a share P (P 1: every episode); the
     CPU env records r; the MJX env's off episodes are its off draw bit for bit (fold_in).
  4. THE TRAINER / NIGHT / REFEREE: train_mjx maps the flags (and rejects bad combinations); preflight checks
     and builds the env with them; the distill inherits them; the referee DROPS them (its draws stay plain).
  5. THE ROCK PROBE: walk_v9_onset's job list and table.
  6. CPU == MJX: parity_test.py R35 (`--zero-offset-rock`), in a subprocess.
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

import walker_env as W  # noqa: E402

XML = "bimo_biped_v6ar_meas_sole.xml"
ARGS = ["--robot", "--xml", XML, "--servo-kp-scale", "asbuilt", "--precision", "--mjx-impl", "jax",
        "--family", "loco", "--action-map", "full", "--quantize", "--supply-voltage", "12",
        "--gait-freq", "0.7,0.8", "--zero-offset-deg", "2"]
ROCK = ["--zero-offset-rock-deg", "4", "--zero-offset-rock-prob", "0.25"]
B1_CFG = os.path.join(SIM, "walk_ref_referee_b1_config.json")
NAMES = ["L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle", "L_ankle_roll",
         "R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "R_ankle_roll", "neck_yaw"]


def _kw(*extra, args=ARGS):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(list(args) + list(extra)))


def _cpu(**kw):
    import robot_plant
    import paths
    base = dict(supply_voltage=12.0, action_map="full", ext_cmd=True, domain_rand=True, gait_clock=True,
                imu_obs=True, cmd_fixed=(0.12, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0), zero_offset_deg=2.0)
    base.update(robot_plant.robot_env_kwargs(XML))
    base["xml_path"] = paths.resolve_plant(XML)
    base.update(kw)
    return W.BimoWalkerEnv(actuator_model="sts3215", command_mode=True, **base)


# -- 1. the pattern ------------------------------------------------------------------------------
def test_layout_moves_the_tilts_and_keeps_the_lean():
    w = W.rock_layout(NAMES)
    assert np.count_nonzero(w) == 6 and np.allclose(np.abs(w[w != 0]), 1.0 / 3.0)
    base = np.random.default_rng(1).uniform(-1.0, 1.0, (64, len(NAMES)))
    r = np.random.default_rng(2).uniform(-1.0, 1.0, 64)
    t0 = W.leg_tilts(NAMES, base)
    t1 = W.leg_tilts(NAMES, base + r[:, None] * w)
    assert np.allclose(t1[0] - t0[0], r) and np.allclose(t1[1] - t0[1], -r)
    assert np.allclose(t1[2], t0[2]) and np.allclose(t1[3] - t0[3], r)
    with pytest.raises(ValueError):
        W.rock_layout(NAMES[:6])


def test_apply_clips_the_pitch_chain_only():
    w = W.rock_layout(NAMES)
    clip = np.deg2rad(W.ROCK_CLIP_DEG)
    base = np.deg2rad(np.full(len(NAMES), 2.5))
    z = W.rock_apply(base, np.deg2rad(6.0), w, clip)
    assert np.max(np.abs(z[w != 0])) <= clip + 1e-15 and np.array_equal(z[w == 0], base[w == 0])
    assert np.array_equal(W.rock_apply(base, 0.0, w, clip), base)


def test_seed_707_numbers():
    """section 23.1: L +3.8, R -4.9, lean -0.6, rock +4.4 deg"""
    zd = dict(zip(NAMES, [0.0] * len(NAMES)))
    zd.update(L_hip_pitch=-2.00, L_knee=-0.17, L_ankle=-1.99, R_hip_pitch=1.38, R_knee=-1.60, R_ankle=1.96)
    tl, tr, lean, rock = W.leg_tilts(NAMES, np.array([zd[n] for n in NAMES]))
    assert round(float(tl), 1) == 3.8 and round(float(tr), 1) == -4.9
    assert round(float(lean), 1) == -0.6 and round(float(rock), 1) == 4.4


def test_check_rock():
    W.check_rock(2.0, 0.0, 0.0)
    W.check_rock(2.0, 4.0, 0.25)
    for bad in ((2.0, 4.0, 0.0), (0.0, 4.0, 0.25), (3.5, 4.0, 0.25), (2.0, -1.0, 0.25), (2.0, 4.0, 1.5)):
        with pytest.raises(ValueError):
            W.check_rock(*bad)


# -- 2. off ------------------------------------------------------------------------------------
def test_default_off_and_not_recorded():
    from env_mjx import BimoMJXEnv
    for cls in (W.BimoWalkerEnv, BimoMJXEnv):
        ps = inspect.signature(cls.__init__).parameters
        assert ps["zero_offset_rock_deg"].default == 0.0 and ps["zero_offset_rock_prob"].default == 0.0
    kw = _kw()
    assert "zero_offset_rock_deg" not in kw and "zero_offset_rock_prob" not in kw


def test_cpu_off_draws_unchanged():
    """off consumes no RNG: the zero offsets and the next per-episode draw equal an env built without the keys"""
    a, b = _cpu(), _cpu(zero_offset_rock_deg=0.0, zero_offset_rock_prob=0.0)
    for s in range(4):
        a.reset(seed=s)
        b.reset(seed=s)
        assert np.array_equal(a._zero_off, b._zero_off) and a._rock_r == 0.0
        assert np.array_equal(a.data.qpos, b.data.qpos) and np.array_equal(a._cmd, b._cmd)
        assert a.np_random.uniform() == b.np_random.uniform()


# -- 3. the draw ---------------------------------------------------------------------------------
def test_cpu_draw_adds_the_pattern():
    off, on = _cpu(), _cpu(zero_offset_rock_deg=4.0, zero_offset_rock_prob=1.0)
    w = W.rock_layout(on._servo_names)
    hits = 0
    for s in range(16):
        off.reset(seed=s)
        on.reset(seed=s)
        r = on._rock_r
        assert -4.0 <= r <= 4.0 and r != 0.0
        want = W.rock_apply(off._zero_off, np.deg2rad(r), w, np.deg2rad(W.ROCK_CLIP_DEG))
        assert np.allclose(on._zero_off, want, atol=1e-15)
        assert np.max(np.abs(np.degrees(on._zero_off))) <= W.ROCK_CLIP_DEG + 1e-9
        if np.all(np.abs(off._zero_off + np.deg2rad(r) * w) < np.deg2rad(W.ROCK_CLIP_DEG)):
            hits += 1
            assert np.isclose(W.leg_tilts(on._servo_names, np.degrees(on._zero_off))[3]
                              - W.leg_tilts(off._servo_names, np.degrees(off._zero_off))[3], r)
    assert hits >= 4
    part = _cpu(zero_offset_rock_deg=4.0, zero_offset_rock_prob=0.25)
    n_on = 0
    for s in range(200):
        part.reset(seed=s)
        n_on += part._rock_r != 0.0
    assert 25 <= n_on <= 75
    nodr = _cpu(domain_rand=False, zero_offset_rock_deg=4.0, zero_offset_rock_prob=1.0)
    nodr.reset(seed=0)
    assert nodr._zero_off is None and nodr._rock_r == 0.0


def test_mjx_draw():
    import jax
    from env_mjx import BimoMJXEnv
    g0 = BimoMJXEnv(**_kw())
    g1 = BimoMJXEnv(**_kw("--zero-offset-rock-deg", "4", "--zero-offset-rock-prob", "1"))
    gp = BimoMJXEnv(**_kw(*ROCK))
    assert g0.zero_offset_rock_deg == 0.0 and not hasattr(g0, "_rock_w")
    keys = jax.random.split(jax.random.PRNGKey(3), 256)
    z0, z1, zp = (np.asarray(jax.vmap(lambda k, g=g: g._draw_episode(k)[-1])(keys), np.float64)
                  for g in (g0, g1, gp))
    names = g0._servo_names
    w = W.rock_layout(names)
    dr = W.leg_tilts(names, np.degrees(z1))[3] - W.leg_tilts(names, np.degrees(z0))[3]
    assert np.all(np.abs(dr) <= 4.0 + 1e-4) and np.std(dr) > 1.5
    assert np.array_equal(z1[:, w == 0], z0[:, w == 0])
    assert np.max(np.abs(np.degrees(z1[:, w != 0]))) <= W.ROCK_CLIP_DEG + 1e-4
    hit = np.any(zp != z0, axis=1)
    assert 0.15 < hit.mean() < 0.35 and np.array_equal(zp[~hit], z0[~hit])
    assert np.array_equal(zp[hit], z1[hit])           # the same r per key: P only gates it


# -- 4. the trainer, preflight, distill, referee -------------------------------------------------
def test_trainer_flag():
    kw = _kw(*ROCK)
    assert kw["zero_offset_rock_deg"] == 4.0 and kw["zero_offset_rock_prob"] == 0.25
    json.dumps(kw)
    noz = [a for a in ARGS if a not in ("--zero-offset-deg", "2")]
    for bad in (["--zero-offset-rock-deg", "4"], ["--zero-offset-rock-prob", "0.25"],
                ["--zero-offset-rock-deg", "4", "--zero-offset-rock-prob", "0"],
                ["--zero-offset-rock-deg", "-4", "--zero-offset-rock-prob", "0.25"]):
        with pytest.raises(SystemExit):
            _kw(*bad)
    with pytest.raises(SystemExit):
        _kw(*ROCK, args=noz)
    with pytest.raises(SystemExit):
        _kw(*ROCK, args=noz + ["--zero-offset-deg", "3.5"])


def _preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_rock", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_preflight(tmp_path):
    pf = _preflight()
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    jf = tmp_path / "1224110001-x"
    head = ("BRANCH=sim/walk-v9-r11\n# test\n--out zero_offset_rock_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --walk-ref analytic5 --walk-ref-residual 0.15 ")
    jf.write_text(head + "--zero-offset-deg 2 --zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    jf.write_text(head + "--zero-offset-deg 2 --zero-offset-rock-deg 4 --zero-offset-rock-prob 2\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--zero-offset-rock-deg R" in x for x in e["errors"]), e
    jf.write_text(head + "--zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--zero-offset-rock-deg requires --zero-offset-deg" in x for x in e["errors"]), e
    jf.write_text(head + "--zero-offset-deg 2 --zero-offset-rock-deg 4\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("requires --zero-offset-rock-prob" in x for x in e["errors"]), e


def test_distill_inherits_and_referee_drops_it():
    import distill_student as DS
    import eval_precision as EP
    import paths
    cfg = json.load(open(B1_CFG))
    plain = EP.make_env(dict(cfg), 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    cfg.update(zero_offset_deg=2.0, zero_offset_rock_deg=4.0, zero_offset_rock_prob=1.0)
    kw = DS.env_kwargs(cfg, "jax", 8)
    assert kw["zero_offset_rock_deg"] == 4.0 and kw["zero_offset_rock_prob"] == 1.0
    assert "zero_offset_rock_deg" in EP._ENV_PARAMS
    env = EP.make_env(cfg, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    assert env.zero_offset_rock_deg == 0.0 and env.zero_offset_rock_prob == 0.0
    cfg2 = {k: v for k, v in cfg.items() if not k.startswith("zero_offset_rock")}
    env2 = EP.make_env(cfg2, 2.0, False, paths.resolve_plant(cfg["xml_path"]))
    for s in (7, 707):
        env.reset(seed=s)
        env2.reset(seed=s)
        assert np.array_equal(env._zero_off, env2._zero_off)
    assert plain.zero_offset_rock_deg == 0.0


# -- 5. the rock probe ---------------------------------------------------------------------------
def test_rock_probe_jobs_and_table():
    import walk_v9_onset as O
    jobs = O.rock_jobs("z5,run:some_run", rocks="plain,4,-4", speeds="0.12,0.18", i0=0, n=3)
    assert len(jobs) == 2 * 2 * 3 * 3
    j = [x for x in jobs if x["tag"] == "rock|z5|0.18|-4|107|measured|"][0]
    assert j["sets"] == ["rock=-4"] and j["zero"] and j["ref"] == "analytic5" and j["scen"] == "probe:0.18"
    assert [x for x in jobs if x["tag"].startswith("rock|run:some_run|0.12|plain|7|")][0]["sets"] == []
    assert O.subject("zero:r:analytic3") == ("r", "analytic3", True)
    with pytest.raises(SystemExit):
        O.subject("nope")
    rows = [dict(tag=x["tag"], fell=(i % 3 == 0), t_end=(3.0 if i % 2 else 8.0)) for i, x in enumerate(jobs)]
    import io
    buf = io.StringIO()
    O.rock_table(rows, out=buf)
    txt = buf.getvalue()
    assert "| rock | 0.12 | 0.18 | all |" in txt and "| plain |" in txt and "| -4 |" in txt


# -- 6. CPU == MJX -------------------------------------------------------------------------------
def test_cpu_mjx_parity_r35():
    """sim/mjx/parity_test.py R35, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--zero-offset-rock"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
