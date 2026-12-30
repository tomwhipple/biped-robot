"""--range-sensor / --obs-range (#417 section 28): a simulated forward range sensor (VL53-class time of flight) on the
torso front, in both envs (sim/range_sensor.py).

  1. THE MODEL: parse (defaults, overrides, unknown keys), the analytic cast against closed-form answers (a wall box,
     a yawed box, a capsule, the floor; an origin inside a box reads 0; max range when nothing), numpy and jax agree,
     the reading (bias, quantum, clip, dropout and a miss read max_range), the per-episode draws (DR bounds, none
     without DR), one tick of latency.
  2. THE WORLD: the lab world's table (boxes, capsules, a level floor), the default mount's ray from the standing
     robot sees the floor at ~1.78 m and never the robot's own bodies.
  3. THE ENVS AND THE TRAINER: off is the default and adds nothing (no state, no draw); on with a controller that
     ignores it (v7) walks bit for bit as off in both envs; --obs-range adds one term per obs frame (165 -> 168 with
     R7's 3-frame history) and the mirror loss treats it as invariant; the trainer writes the resolved parameters to
     config.json and the distil path rebuilds the same env from it; flags that need the sensor refuse without it;
     preflight takes the new flags. Parity R36 (`--range-sensor`) in a subprocess.
"""
import json
import math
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

import range_sensor as RS  # noqa: E402

XML = "bimo_biped_v6ar_meas_sole.xml"
ARGS = ["--robot", "--xml", XML, "--servo-kp-scale", "asbuilt", "--precision", "--mjx-impl", "jax",
        "--family", "loco", "--action-map", "full", "--quantize", "--supply-voltage", "12",
        "--gait-freq", "0.7,0.8", "--world", "lab_2026_12", "--world-spawn",
        "--world-groups", "wall,furniture,clutter,cable"]
LAB = dict(world="lab_2026_12", groups=["wall", "furniture", "clutter", "cable"], spawn=True)


def _tab(boxes=(), caps=(), floor_z=0.0):
    """a hand-made table: boxes (centre, yaw, half-sizes), capsules (a, b, r)"""
    bc, bR, bh = [], [], []
    for c, yaw, h in boxes:
        cy, sy = math.cos(yaw), math.sin(yaw)
        bc.append(c)
        bR.append([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        bh.append(h)
    return dict(floor_z=floor_z, box_c=np.array(bc, float).reshape(-1, 3), box_R=np.array(bR, float).reshape(-1, 3, 3),
                box_h=np.array(bh, float).reshape(-1, 3),
                cap_a=np.array([c[0] for c in caps], float).reshape(-1, 3),
                cap_b=np.array([c[1] for c in caps], float).reshape(-1, 3),
                cap_r=np.array([c[2] for c in caps], float).reshape(-1))


# -- 1. the model -----------------------------------------------------------------------------------
def test_parse():
    assert RS.parse(None) is None and RS.parse(False) is None
    assert RS.parse(True) == RS.DEFAULTS
    P = RS.parse("fan_deg=10,dropout=0.1")
    assert P["fan_deg"] == 10.0 and P["dropout"] == 0.1 and RS.n_rays(P) == 3 and RS.state_n(P) == 5
    assert RS.parse({"tilt_deg": 20})["tilt_deg"] == 20.0
    assert RS.n_rays(RS.DEFAULTS) == 1
    for bad in ("nope=1", "dropout=2", "max_range=0", "noise_mm=-1"):
        with pytest.raises(ValueError):
            RS.parse(bad)
    d = RS.DEFAULTS
    assert (d["max_range"], d["noise_mm"], d["noise_frac"], d["quant_mm"], d["tilt_deg"], d["tilt_dr_deg"],
            d["bias_dr_mm"]) == (2.0, 5.0, 0.01, 1.0, 15.0, 2.0, 10.0)


def test_cast_closed_form():
    o = np.array([0.0, 0.0, 0.5])
    fwd = np.array([[1.0, 0.0, 0.0]])
    # a wall box: front face at x = 1.0
    t = _tab(boxes=[([1.1, 0.0, 0.5], 0.0, [0.1, 1.0, 0.5])], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == pytest.approx(1.0, abs=1e-12)
    # the same box yawed 45 deg about its centre: its corner faces the ray, at x = 1.1 - 0.1 sqrt(2)
    t = _tab(boxes=[([1.1, 0.0, 0.5], math.pi / 4, [0.1, 0.1, 0.5])], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == pytest.approx(1.1 - 0.1 * math.sqrt(2.0), abs=1e-12)
    # an origin inside a box reads 0
    t = _tab(boxes=[([0.0, 0.0, 0.5], 0.0, [0.2, 0.2, 0.2])], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == 0.0
    # a capsule across the ray (axis along y, radius 0.05, centre line at x 0.8): its body at 0.75; an end cap
    t = _tab(caps=[([0.8, -1.0, 0.5], [0.8, 1.0, 0.5], 0.05)], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == pytest.approx(0.75, abs=1e-12)
    t = _tab(caps=[([0.8, 0.0, 0.5], [0.8, 1.0, 0.5], 0.05)], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == pytest.approx(0.75, abs=1e-12)          # the end sphere at y 0
    # the floor: 30 deg down from 0.5 m reads 1.0
    d30 = np.array([[math.cos(math.radians(30)), 0.0, -0.5]])
    assert RS.cast(_tab(), o, d30, 2.0)[0] == pytest.approx(1.0, abs=1e-12)
    # nothing (looking up or level over an empty floor) reads max_range; a hit beyond it too
    assert RS.cast(_tab(), o, fwd, 2.0)[0] == 2.0
    t = _tab(boxes=[([3.0, 0.0, 0.5], 0.0, [0.1, 1.0, 0.5])])
    assert RS.cast(t, o, fwd, 2.0)[0] == 2.0
    # a box behind the origin is not seen
    t = _tab(boxes=[([-1.0, 0.0, 0.5], 0.0, [0.1, 1.0, 0.5])], floor_z=-10.0)
    assert RS.cast(t, o, fwd, 2.0)[0] == 2.0


def test_true_range_pose_and_fan():
    """the mount in the torso frame and the tilt: a level torso at z 0.39 sees the floor at
    (0.39 + 0.07) / sin(15 deg) (the mount 0.10 forward does not change the slant range); yawing the torso by 90 deg
    turns the ray; the fan's rays are left, centre, right"""
    P = RS.parse(True)
    q = np.array([0.0, 0.0, 0.39, 1.0, 0.0, 0.0, 0.0])
    d = RS.true_range(P, _tab(), q, 0.0)
    assert d[0] == pytest.approx(0.46 / math.sin(math.radians(15.0)), abs=1e-9)
    # a wall at x = 0.6 in front, nothing at the sides: the centre ray hits it
    wall = _tab(boxes=[([0.7, 0.0, 0.5], 0.0, [0.1, 0.05, 1.0])], floor_z=-10.0)
    P3 = RS.parse({"fan_deg": 30.0})
    d3 = RS.true_range(P3, wall, q, 0.0)
    assert d3[1] == pytest.approx(0.5 / math.cos(math.radians(15.0)), abs=1e-9) and d3[0] == d3[2] == 2.0
    # yaw +90 deg: the robot faces +y, the wall is on its right: no return
    qy = q.copy()
    qy[3:7] = [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]
    assert RS.true_range(P, wall, qy, 0.0)[0] == 2.0
    # a positive tilt error looks further down
    assert RS.true_range(P, _tab(), q, math.radians(5.0))[0] < d[0]


def test_numpy_and_jax_agree():
    jax = pytest.importorskip("jax")
    import jax.numpy as jnp
    rng = np.random.default_rng(3)
    tab = _tab(boxes=[([1.0, 0.3, 0.4], 0.4, [0.2, 0.3, 0.4]), ([0.5, -1.0, 0.2], -0.2, [0.4, 0.1, 0.2])],
               caps=[([0.3, -0.5, 0.01], [1.5, 0.5, 0.01], 0.01)])
    P = RS.parse({"fan_deg": 10.0})
    q = np.zeros((256, 7))
    q[:, 0:2] = rng.uniform(-0.5, 0.5, (256, 2))
    q[:, 2] = rng.uniform(0.3, 0.42, 256)
    yaw = rng.uniform(-np.pi, np.pi, 256)
    q[:, 3], q[:, 6] = np.cos(yaw / 2), np.sin(yaw / 2)
    te = rng.uniform(-0.03, 0.03, 256)
    d_np = RS.true_range(P, tab, q, te)
    tj = RS.table_as(tab, jnp, jnp.float32)
    d_j = jax.jit(lambda qq, tt: RS.true_range(P, tj, qq, tt, jnp))(jnp.asarray(q, jnp.float32),
                                                                   jnp.asarray(te, jnp.float32))
    assert np.max(np.abs(np.asarray(d_j) - d_np)) < 1e-4
    assert np.sum(d_np < 2.0) > 100


def test_reading_and_state():
    P = RS.parse(True)
    d = np.array([0.5, 1.2346, 2.0])
    n0 = np.zeros(3)
    u = np.full(3, 0.5)
    r = RS.reading(P, d, np.array(0.004), n0, u)
    np.testing.assert_allclose(r, [0.504, 1.239, 2.0], atol=1e-12)          # + bias, 1 mm quantum, a miss is max
    r = RS.reading(P, np.array([0.5]), np.array(0.0), np.array([1.0]), np.array([0.5]))
    assert r[0] == pytest.approx(0.510, abs=1e-12)                        # + 1 sigma = 5 mm + 1 % of 0.5 m
    r = RS.reading(P, np.array([0.001]), np.array(-0.01), np.zeros(1), u[:1])
    assert r[0] == 0.0                                                    # clipped at 0
    Pd = RS.parse({"dropout": 0.25})
    r = RS.reading(Pd, np.array([0.5, 0.5]), np.array(0.0), np.zeros(2), np.array([0.1, 0.3]))
    np.testing.assert_allclose(r, [2.0, 0.5])
    # the per-episode draws: bounds with DR, none without; the readings start at max_range
    s = RS.init_state(P, 1.0, 0.0, True)
    np.testing.assert_allclose(s, [2.0, math.radians(2.0), -0.010], atol=1e-12)
    np.testing.assert_allclose(RS.init_state(P, 0.9, 0.1, False), [2.0, 0.0, 0.0])
    np.testing.assert_allclose(RS.init_state(RS.parse({"bias_mm": 7.0}), 0.5, 0.5, True), [2.0, 0.0, 0.007],
                               atol=1e-12)
    # one tick of latency: step delivers the previous state's readings and stores the new one
    tab = _tab(boxes=[([1.0, 0.0, 0.5], 0.0, [0.1, 1.0, 1.0])], floor_z=-10.0)
    q = np.array([0.0, 0.0, 0.39, 1.0, 0.0, 0.0, 0.0])
    P0 = RS.parse({"noise_mm": 0.0, "noise_frac": 0.0, "tilt_deg": 0.0})
    s0 = RS.init_state(P0, 0.5, 0.5, False)
    s1, dl = RS.step(P0, tab, s0, q, np.zeros(1), np.ones(1))
    assert dl[0] == 2.0 and s1[0] == pytest.approx(0.8, abs=1e-12)
    s2, dl = RS.step(P0, tab, s1, q, np.zeros(1), np.ones(1))
    assert dl[0] == pytest.approx(0.8, abs=1e-12)


# -- 2. the lab world ---------------------------------------------------------------------------------
@pytest.fixture(scope="module")
def lab_env():
    import robot_plant
    from walker_env import BimoWalkerEnv
    kw = robot_plant.robot_env_kwargs(XML)
    env = BimoWalkerEnv(actuator_model="sts3215", command_mode=True, domain_rand=False, ext_cmd=True,
                        world=LAB, range_sensor=True, **kw)
    return env


def test_lab_world_table_and_floor(lab_env):
    import mujoco
    tab = lab_env._rs_tab
    assert tab["floor_z"] == 0.0 and len(tab["box_c"]) >= 30 and len(tab["cap_a"]) >= 1
    lab_env.reset(seed=7)
    q = np.array(lab_env.data.qpos[:7])
    q[3:7] = [1.0, 0.0, 0.0, 0.0]                # level, facing +x
    d_floor = RS.true_range(lab_env._rs, dict(tab, box_c=tab["box_c"][:0], box_R=tab["box_R"][:0],
                                              box_h=tab["box_h"][:0], cap_a=tab["cap_a"][:0],
                                              cap_b=tab["cap_b"][:0], cap_r=tab["cap_r"][:0]), q, 0.0)[0]
    assert d_floor == pytest.approx((q[2] + 0.07) / math.sin(math.radians(15.0)), abs=1e-6)
    assert 1.7 < d_floor < 1.85
    # the robot's own bodies are not on the ray (mj_ray over the robot's geoms only, standing at the spawn)
    m, d = lab_env.model, lab_env.data
    R = RS.quat_mat(np.array(d.qpos[3:7]))
    P = lab_env._rs
    o = d.qpos[0:3] + R @ np.array([P["mount_x"], P["mount_y"], P["mount_z"]])
    dw = (RS.local_dirs(P, 0.0) @ R.T)[0]
    gid = np.array([-1], np.int32)
    t = mujoco.mj_ray(m, d, o, dw, None, 0, 0, gid)                 # flg_static 0: moving bodies only
    assert t < 0 or t > 2.0


# -- 3. envs and trainer ------------------------------------------------------------------------------
def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_off_is_default_and_sensor_with_v7_walks_as_off():
    import robot_plant
    from walker_env import BimoWalkerEnv
    kw = robot_plant.robot_env_kwargs(XML)
    base = dict(actuator_model="sts3215", command_mode=True, domain_rand=True, ext_cmd=True, world=LAB, gait_clock=True,
                walk_ref="analytic7", walk_ref_residual=0.15, walk_ref_feedback=True, **kw)
    e0 = BimoWalkerEnv(**base)
    e1 = BimoWalkerEnv(range_sensor=True, **base)
    assert e0._rs is None and e0._rs_s is None and e0.range_sensor is None
    rows = []
    for e in (e0, e1):
        o, _ = e.reset(seed=3)
        rng = np.random.default_rng(3)
        r = [o]
        for _ in range(60):
            o, rew, term, trunc, _ = e.step(rng.uniform(-0.5, 0.5, e.action_space.shape).astype(np.float32))
            r += [o, [rew], e.data.qpos.copy()]
        rows.append(np.concatenate([np.ravel(x) for x in r]))
    assert np.array_equal(rows[0], rows[1])
    assert e1._rs_s.shape == (3,) and np.all(e1._rs_s[:1] <= 2.0)


def test_mjx_sensor_with_v7_walks_as_off_and_obs_range():
    import jax
    from env_mjx import BimoMJXEnv
    k0 = _kw("--walk-ref", "analytic7", "--walk-ref-residual", "0.15", "--walk-ref-feedback")
    k1 = _kw("--walk-ref", "analytic7", "--walk-ref-residual", "0.15", "--walk-ref-feedback", "--range-sensor")
    k2 = _kw("--walk-ref", "analytic8", "--walk-ref-residual", "0.15", "--walk-ref-feedback", "--range-sensor",
             "--obs-range")
    assert "range_sensor" not in k0 and k1["range_sensor"] == RS.DEFAULTS and k2["obs_range"] is True
    out = []
    for kw in (k0, k1):
        g = BimoMJXEnv(**kw)
        st = g.reset(jax.random.PRNGKey(1))
        step = jax.jit(g.step)
        rng = np.random.default_rng(1)
        rows = []
        for _ in range(12):
            st = step(st, jax.numpy.asarray(rng.uniform(-0.5, 0.5, g.action_size).astype(np.float32)))
            rows += [np.asarray(st.data.qpos), np.asarray(st.obs), np.asarray(st.reward)[None]]
        out.append(np.concatenate([np.ravel(x) for x in rows]))
        if kw is k0:
            assert st.rs is None
    assert np.array_equal(out[0], out[1])
    g2 = BimoMJXEnv(**k2)
    g1 = BimoMJXEnv(**k1)
    assert g2.obs_frame == g1.obs_frame + 1 and g2.obs_size - g1.obs_size == g2.obs_size // g2.obs_frame
    st = jax.jit(g2.step)(g2.reset(jax.random.PRNGKey(0)), jax.numpy.zeros(g2.action_size))
    assert st.rs.shape == (3,)
    assert float(np.asarray(st.obs)[g2.obs_frame - 1]) == pytest.approx(float(st.rs[0]))
    # the mirror loss: the range term is invariant (the obs permutation maps it onto itself with sign +1)
    import mirror
    perm, sign = mirror.obs_perm_signs(g2.mj_model, ncmd=(7 if g2.ext_cmd else 2), hist_len=g2.obs_hist_len,
                                       joints=g2._act_names, extra=1)
    assert len(perm) == g2.obs_size
    for h in range(g2.obs_hist_len):
        j = (h + 1) * g2.obs_frame - 1
        assert int(perm[j]) == j and float(sign[j]) == 1.0
    p1, _ = mirror.obs_perm_signs(g1.mj_model, ncmd=(7 if g1.ext_cmd else 2), hist_len=g1.obs_hist_len,
                                  joints=g1._act_names)
    assert np.array_equal(p1[:g1.obs_frame], perm[:g1.obs_frame])        # the rest of the frame unchanged


def test_a_varied_room_is_the_one_the_ray_sees():
    """--world-room-variation (#419) moves the furniture per env after the compile: both envs cast against the moved
    geoms (the literal room's table would report chairs that are not there)."""
    import jax
    import jax.numpy as jp
    import robot_plant
    import train_mjx
    from env_mjx import BimoMJXEnv
    from walker_env import BimoWalkerEnv
    kw = _kw("--range-sensor", "--world-room-variation")
    assert kw["world"]["room_variation"] is True
    cpu = BimoWalkerEnv(actuator_model="sts3215", command_mode=True, domain_rand=True, ext_cmd=True, world=kw["world"],
                        range_sensor=True, **robot_plant.robot_env_kwargs(XML))
    lit = {k: np.copy(v) for k, v in cpu._rs_tab.items()}
    seen = []
    for seed in range(2):
        cpu.reset(seed=seed)
        want = RS.world_table(cpu.model)
        assert all(np.array_equal(cpu._rs_tab[k], want[k]) for k in want)
        assert np.abs(want["box_c"] - lit["box_c"]).max() > 0.01
        seen.append(want["box_c"])
    assert np.abs(seen[0] - seen[1]).max() > 0.01
    # table_moved on the model's own fields is world_table
    m = cpu.model
    got = RS.table_moved(lit, RS.table_gids(m), m.geom_pos, m.geom_quat, m.geom_size)
    assert all(np.allclose(got[k], want[k], atol=1e-6) for k in want)
    # the batch: each env's reading is the cast in its own room
    n = 3
    b = train_mjx.BatchedEnv(BimoMJXEnv(**kw), 100, n)
    st = jax.jit(b.reset)(jax.random.split(jax.random.PRNGKey(4), n)).info["st"]
    bm, ax = b._batched_model(n)
    env, P = b._env, dict(b._env._rs, noise_mm=0.0, noise_frac=0.0, dropout=0.0, quant_mm=0.0)
    env._rs = P
    rs = np.asarray(jax.vmap(env._range_tick, in_axes=(0, ax))(st, bm))
    nr, differs = RS.n_rays(P), 0
    for i in range(n):
        tab = RS.table_moved(lit, RS.table_gids(m), np.asarray(bm.geom_pos[i]), np.asarray(bm.geom_quat[i]),
                             np.asarray(bm.geom_size[i]))
        s0, q = np.asarray(st.rs[i], float), np.asarray(st.data.qpos[i, :7], float)
        d = RS.true_range(P, tab, q, s0[nr])
        r = np.clip(d + s0[nr + 1], 0.0, P["max_range"])
        assert np.allclose(rs[i, :nr], np.where(d >= P["max_range"], P["max_range"], r), atol=2e-3)
        # several headings: one ray may meet the same floor in both rooms
        for yaw in np.linspace(0, 2 * np.pi, 24, endpoint=False):
            qy = np.r_[q[:3], np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
            j = np.asarray(env._rsm.true_range(P, env._rsm.table_moved(
                env._rs_tab, env._rs_gids, bm.geom_pos[i], bm.geom_quat[i], bm.geom_size[i], xp=jp),
                jp.asarray(qy), 0.0 * st.rs[i, nr], xp=jp))
            c = RS.true_range(P, tab, qy, 0.0)
            assert np.allclose(j, c, atol=5e-3)
            differs += int(np.abs(c - RS.true_range(P, lit, qy, 0.0)).max() > 0.02)
    assert differs > 0


def test_referee_driver_patches_the_command_before_the_range_term():
    """#417 section 30: the referee's Driver patches this tick's command into the head frame in place. With
    obs_range the frame ends with the range term, so the command channels are one slot earlier; the patch must
    leave the range term alone (it overwrote it with the crouch channel and shifted the command by one before)."""
    import robot_plant
    import eval_precision as EP
    from walker_env import BimoWalkerEnv, cmd_obs_slice
    kw = robot_plant.robot_env_kwargs(XML)
    base = dict(actuator_model="sts3215", command_mode=True, domain_rand=False, ext_cmd=True, world=LAB,
                gait_clock=True, walk_ref="analytic8", walk_ref_residual=0.15, walk_ref_feedback=True,
                range_sensor=True, **kw)
    for obs_range in (False, True):
        env = BimoWalkerEnv(obs_range=obs_range, **base)
        fed = []

        def act(o):
            fed.append(o.copy())
            return np.zeros(env.action_space.shape, np.float32)
        drv = EP.Driver(env, act, seed=3, record=False)
        fw, nc = env.obs_frame, env._ncmd
        for cmd in ((0.15, 0.0, 0.2), (0.1, 0.0, -0.1)):
            before = np.asarray(drv.obs).copy()
            drv.step(cmd)
            o = fed[-1]
            want = np.array([cmd[0], cmd[1], cmd[2], 1.0, 0.0, 0.0, 0.0])
            assert np.allclose(o[cmd_obs_slice(env)], want)
            assert np.array_equal(o[fw:], before[fw:])                     # the older frames untouched
            if obs_range:
                assert cmd_obs_slice(env) == slice(fw - 1 - nc, fw - 1)
                assert o[fw - 1] == before[fw - 1]                          # the range term kept
                assert np.array_equal(o[:fw - 1 - nc], before[:fw - 1 - nc])
            else:
                assert cmd_obs_slice(env) == slice(fw - nc, fw)
                assert np.array_equal(o[:fw - nc], before[:fw - nc])


def test_flags_need_the_sensor_and_config_roundtrip(tmp_path):
    import train_mjx
    for bad in (["--obs-range"], ["--range-sensor-set", "fan_deg=10"],
                ["--walk-ref", "analytic8", "--walk-ref-residual", "0.15"]):
        with pytest.raises((SystemExit, ValueError)):
            _kw(*bad)
    kw = _kw("--range-sensor", "--range-sensor-set", "fan_deg=10,dropout=0.1", "--obs-range")
    assert kw["range_sensor"]["fan_deg"] == 10.0 and kw["range_sensor"]["dropout"] == 0.1
    # the distil path: distill_student.env_kwargs on a config.json carrying the keys builds the same env
    import distill_student
    from env_mjx import BimoMJXEnv
    cfg = json.loads(json.dumps(dict(kw, train={}, git_sha="x")))
    k2 = distill_student.env_kwargs(cfg, "jax", 8)
    assert k2["range_sensor"] == kw["range_sensor"] and k2["obs_range"] is True
    assert BimoMJXEnv(**k2).obs_size == BimoMJXEnv(**kw).obs_size
    # the CPU referee takes them from config.json (they are BimoWalkerEnv parameters)
    import eval_precision as EP
    assert "range_sensor" in EP._ENV_PARAMS and "obs_range" in EP._ENV_PARAMS
    # a v8 swap on a config without the sensor gets its defaults
    c = EP.with_range_sensor({"walk_ref": "analytic8"})
    assert c["range_sensor"] == RS.DEFAULTS
    assert "range_sensor" not in EP.with_range_sensor({"walk_ref": "analytic7"})
    assert train_mjx  # noqa


def test_preflight_takes_the_flags(tmp_path):
    import importlib.util
    spec = importlib.util.spec_from_file_location("preflight_rs", os.path.join(ROOT, "infra", "night",
                                                                                "preflight.sh.py"))
    pf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pf)
    pf.CODE = os.path.abspath(ROOT)
    pf.code_tree = lambda branch: (pf.CODE, "")        # this checkout, not the night's preflight-tree
    pf.VENV = sys.executable
    head = ("BRANCH=sim/walk-v9-range\n# test\n--out range_preflight_test_never_a_run --robot "
            f"--xml {XML} --family loco --precision --gait-freq 0.7,0.8 --world lab_2026_12 --world-spawn "
            "--world-groups wall,furniture,clutter,cable --walk-ref-residual 0.15 --walk-ref-feedback ")
    jf = tmp_path / "1225149999-x"
    jf.write_text(head + "--walk-ref analytic8 --range-sensor --obs-range\n")
    e = pf.check_job(str(jf), set())
    assert e["ok"], e
    assert "obs=168" in e["env"] or "range_sensor=True" in e["env"], e
    jf.write_text(head + "--walk-ref analytic8\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("requires --range-sensor" in x for x in e["errors"])
    jf.write_text(head + "--walk-ref analytic7 --obs-range\n")
    e = pf.check_job(str(jf), set())
    assert not e["ok"] and any("--obs-range requires --range-sensor" in x for x in e["errors"])


def test_cpu_mjx_parity_range_sensor():
    """sim/mjx/parity_test.py R36, in a subprocess."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--range-sensor"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=2400)
    assert p.returncode == 0 and "PARITY (R36): PASS" in p.stdout, p.stdout[-3000:] + p.stderr[-2000:]


def test_terrain_mosaic_floor_is_its_mean_plane():
    """the referee's line_rough (terrain_mosaic, an hfield floor) with the sensor on: the env builds (it raised,
    night of 12-25 robot_v9_walk_r14_labc*) and the sensor sees a level plane at the mosaic's mean surface height"""
    import robot_plant
    from walker_env import BimoWalkerEnv
    kw = robot_plant.robot_env_kwargs(XML)
    env = BimoWalkerEnv(actuator_model="sts3215", command_mode=True, domain_rand=False, ext_cmd=True,
                        terrain_mosaic=True, range_sensor=True, **kw)
    field = np.asarray(env._mosaic["field"], dtype=np.float64)      # metres, amplitude baked in
    assert 0.0 < field.mean() < 0.02
    assert env._rs_tab["floor_z"] == pytest.approx(field.mean(), abs=1e-6)
    env.reset(seed=7)
    for _ in range(5):
        env.step(np.zeros(env.action_space.shape, np.float32))
    assert np.all(np.isfinite(env._rs_s)) and np.all(env._rs_s[:1] <= 2.0)


def test_tilted_or_other_floor_still_refused():
    import mujoco
    tilted = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><geom name="floor" type="plane" size="1 1 0.1" euler="5 0 0"/></worldbody></mujoco>')
    with pytest.raises(ValueError, match="level"):
        RS.world_table(tilted)
    box = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><geom name="floor" type="box" size="1 1 0.1"/></worldbody></mujoco>')
    with pytest.raises(ValueError, match="plane or a heightfield"):
        RS.world_table(box)
