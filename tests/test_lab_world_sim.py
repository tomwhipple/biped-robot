"""The lab world in the biped's simulators and the referee (#419): sim/world_geoms.py.

Both envs insert the same static geoms and give the same robot geoms the world's collision bit; no world leaves
every model as it was; spawns are free; a cable stops a foot; the trainer's flags reach config.json and come back;
the referee's three lab scenarios run.
"""
import json
import math
import os
import sys

import numpy as np
import pytest

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim", "mjx"))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402

import world_geoms as WG  # noqa: E402

XML = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")
ALL = "wall,furniture,clutter,cable"
WORLD = dict(world="lab_2026_12", groups=ALL, spawn=True)
FIELDS = ("geom_type", "geom_size", "geom_pos", "geom_quat", "geom_friction", "geom_contype", "geom_conaffinity",
          "geom_priority", "geom_condim", "geom_bodyid")


def _cpu(**kw):
    from walker_env import BimoWalkerEnv
    return BimoWalkerEnv(xml_path=XML, command_mode=True, ext_cmd=True, **kw)


def _mjx(**kw):
    from env_mjx import BimoMJXEnv
    return BimoMJXEnv(xml_path=XML, ext_cmd=True, mjx_impl="jax", **kw)


def _world_gids(m):
    return [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("world_")]


@pytest.fixture(scope="module")
def pair():
    return _cpu(world=WORLD, floor_contacts="feet"), _mjx(world=WORLD, floor_contacts="feet")


def test_parity_cpu_and_mjx_build_the_same_static_geoms(pair):
    c, x = pair
    a, b = c.model, x.mj_model
    world = WG.load("lab_2026_12")
    assert a.ngeom == b.ngeom
    ga, gb = _world_gids(a), _world_gids(b)
    assert ga == gb and len(ga) == len(world["primitives"])
    for f in FIELDS:
        assert np.array_equal(getattr(a, f), getattr(b, f)), f    # every geom: the robot's collision bits too
    # the shapes are the JSON's: positions, and cylinders as boxes of the same footprint area
    by = {p["id"]: p for p in world["primitives"]}
    for g in ga:
        p = by[a.geom(g).name[len("world_"):]]
        if p["kind"] == "capsule":
            assert a.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE
            assert np.allclose(a.geom_size[g][:2], [p["size"][0], p["size"][1] / 2], atol=1e-5)
        else:
            assert a.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
            assert np.allclose(a.geom_pos[g], p["pos"], atol=1e-5)
            if p["kind"] == "cylinder":
                s = a.geom_size[g]
                assert s[0] == pytest.approx(s[1]) and (2 * s[0]) ** 2 == pytest.approx(math.pi * p["size"][0] ** 2,
                                                                                          rel=1e-4)
    # the floor stays geom 0 and the only geom named floor
    assert a.geom("floor").id == 0
    # the robot geoms that meet the world: the big ones, the same in both
    ids = WG.robot_geoms(a)
    assert [g for g in range(a.ngeom) if a.geom_contype[g] & WG.WORLD_BIT] == ids
    names = {a.geom(g).name for g in ids}
    assert {"torso_housing", "L_foot_plate", "R_foot_plate", "L_shin_link", "R_shin_link"} <= names
    assert len(ids) == 10


def test_no_world_leaves_the_models_as_they_were():
    from walker_env import apply_floor_contacts
    raw = mujoco.MjModel.from_xml_path(XML)
    apply_floor_contacts(raw, "feet")
    c = _cpu(floor_contacts="feet")
    assert c.world is None and c._world_spawn is None
    for f in FIELDS + ("body_mass", "opt.timestep"):
        o = raw
        for k in f.split("."):
            o = getattr(o, k)
        e = c.model
        for k in f.split("."):
            e = getattr(e, k)
        assert np.array_equal(np.asarray(o), np.asarray(e)), f
    assert c.model.nnumeric == raw.nnumeric
    with open(XML) as f:
        xml = f.read()
    assert WG.inject(xml, None) is xml
    x = _mjx(floor_contacts="feet")
    assert x.world is None and x._world_pts is None and x.mj_model.nnumeric == raw.nnumeric
    assert not _world_gids(x.mj_model) and x.mj_model.ngeom == raw.ngeom
    assert np.array_equal(x.mj_model.geom_contype, raw.geom_contype)
    assert np.array_equal(x.mj_model.geom_conaffinity, raw.geom_conaffinity)


def test_spawns_are_in_the_spawn_set_and_touch_nothing(pair):
    c, x = pair
    world = WG.load("lab_2026_12")
    pts, cell = WG.spawn_points(world), WG.spawn_cell(world)
    wid = set(_world_gids(c.model))
    yaws = []
    for s in range(24):
        c.reset(seed=s)
        d = c.data
        xy = d.qpos[:2]
        assert np.min(np.max(np.abs(pts - xy), axis=1)) <= cell / 2 + 1e-9
        assert not any(d.contact[i].geom1 in wid or d.contact[i].geom2 in wid for i in range(d.ncon))
        yaws.append(math.atan2(2 * d.qpos[3] * d.qpos[6], 1 - 2 * d.qpos[6] ** 2))
    assert np.ptp(yaws) > 3.0                    # headings spread
    import jax
    for k in range(6):
        st = x.reset(jax.random.PRNGKey(k))
        xy = np.asarray(st.data.qpos[:2])
        assert np.min(np.max(np.abs(pts - xy), axis=1)) <= cell / 2 + 1e-6
        q = np.asarray(st.data.qpos[3:7])
        assert abs(np.linalg.norm(q) - 1) < 1e-5 and abs(q[1]) < 1e-6 and abs(q[2]) < 1e-6
        # the heading integrator starts at the spawn's heading
        assert float(st.head_ref) == pytest.approx(math.atan2(2 * q[0] * q[3], 1 - 2 * q[3] ** 2), abs=1e-5)


def test_without_world_spawn_the_robot_starts_on_the_home_marker():
    c = _cpu(world=dict(world="lab_2026_12"))
    c.reset(seed=3)
    assert np.allclose(c.data.qpos[:2], 0.0) and c.world["groups"] == list(WG.DEFAULT_GROUPS)
    assert c._world_spawn is None


def _foot_model(z_pad):
    """A foot plate with the plant's sole pads (8 spheres, r 3 mm) on a slide joint along x, its pads' bottoms
    z_pad above the floor, driven at 0.8 m/s (a swing) by a force-limited velocity servo, toward cable k3."""
    world = WG.load("lab_2026_12")
    cab = [p for p in world["primitives"] if p["group"] == "cable"][0]
    one = dict(world, primitives=[dict(cab, pos=[0.0, 0.0, cab["pos"][2]], yaw=math.pi / 2)])
    geoms = WG.geoms_xml(one, ["cable"])
    zc = z_pad + 0.003
    pads = "".join('<geom type="sphere" size="0.003" pos="%g %g 0" contype="1" conaffinity="0"/>' % (x, y)
                   for x in (-0.06, -0.02, 0.02, 0.06) for y in (-0.035, 0.035))
    xml = f"""<mujoco><option timestep="0.002"/><worldbody>
      <geom name="floor" type="plane" size="1 1 .1" contype="1" conaffinity="1"/>
      {geoms}
      <body name="foot" pos="-0.15 0 {zc}"><joint name="sx" type="slide" axis="1 0 0"/>
        <geom name="plate" type="box" size="0.065 0.042 0.003" pos="0 0 0.006" contype="{2 | WG.WORLD_BIT}"
              conaffinity="0" mass="0.1"/>{pads}</body></worldbody>
      <actuator><velocity joint="sx" kv="50" forcerange="-15 15"/></actuator></mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


@pytest.mark.parametrize("z_pad,blocked", [(0.002, True), (0.012, False)])
def test_a_swinging_foot_does_not_pass_through_a_cable(z_pad, blocked):
    m = _foot_model(z_pad)
    d = mujoco.MjData(m)
    cid = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("world_")][0]
    touched = False
    for _ in range(int(0.6 / m.opt.timestep)):
        d.ctrl[0] = 0.8
        mujoco.mj_step(m, d)
        touched |= any(cid in (d.contact[i].geom1, d.contact[i].geom2) for i in range(d.ncon))
    x = d.qpos[0] - 0.15                         # the foot's centre; the cable lies at x 0
    if blocked:
        assert touched and x < 0.0               # stopped behind the cable, not tunnelled through it
    else:
        assert not touched and x > 0.2           # 1 cm higher it swings over


def test_standing_with_a_cable_under_one_sole_is_stable():
    c = _cpu(world=dict(world="lab_2026_12", groups=["cable"]), domain_rand=False, floor_contacts="all")
    m, d = c.model, c.data
    world = WG.load("lab_2026_12")
    cab = [p for p in world["primitives"] if p["group"] == "cable" and p["id"] == "k3"][0]
    c.reset(seed=0)
    # put the left sole's centre on the cable's middle: the robot stands across it
    lf = d.geom_xpos[m.geom("L_foot_plate").id][:2]
    d.qpos[0] += cab["pos"][0] - lf[0]
    d.qpos[1] += cab["pos"][1] - lf[1]
    d.qpos[2] += 0.008
    mujoco.mj_forward(m, d)
    cid = m.geom("world_k3").id
    h0 = d.qpos[2]
    touch = 0
    vmax = 0.0
    for k in range(int(5.0 / m.opt.timestep)):
        d.ctrl[:] = c._sdefault
        mujoco.mj_step(m, d)
        touch += any(cid in (d.contact[i].geom1, d.contact[i].geom2) for i in range(d.ncon))
        if k > 500:
            vmax = max(vmax, float(np.abs(d.qvel[:6]).max()))
    assert np.all(np.isfinite(d.qpos))
    assert touch > 0.5 * int(5.0 / m.opt.timestep)            # it stands on the cable, not beside it
    assert vmax < 0.5 and d.qpos[2] > h0 - 0.05                # no jitter, no explosion, still standing


def test_trainer_flags_reach_config_and_come_back(tmp_path):
    import train_mjx
    from distill_student import env_kwargs
    args = train_mjx.make_parser().parse_args(
        ["--out", "t", "--robot", "--xml", "bimo_biped_v6legs_meas_sole.xml", "--precision",
         "--world", "lab_2026_12", "--world-groups", "wall,cable", "--world-spawn"])
    kw = train_mjx.build_env_kw(args)
    assert kw["world"] == dict(world="lab_2026_12", groups=["wall", "cable"], spawn=True, cable_as="capsule")
    cfg = json.loads(json.dumps({k: (list(v) if isinstance(v, tuple) else v) for k, v in kw.items()}))
    back = env_kwargs(cfg, "jax")
    assert WG.spec_from(**back["world"]) == kw["world"]
    plain = train_mjx.build_env_kw(train_mjx.make_parser().parse_args(["--out", "t", "--robot"]))
    assert "world" not in plain
    with pytest.raises(SystemExit):
        train_mjx.build_env_kw(train_mjx.make_parser().parse_args(["--out", "t", "--world-spawn"]))


def test_the_route_keeps_clear_and_goes_through_the_door():
    world = WG.load("lab_2026_12")
    route = WG.lab_route(world)
    grid = WG.clearance_grid(world)
    dense = np.concatenate([np.linspace(a, b, max(2, int(np.hypot(*(b - a)) / 0.02)))
                            for a, b in zip(route[:-1], route[1:])])
    assert min(WG.clearance_at(grid, *p) for p in dense) >= 0.18 - 0.04     # simplification cuts <= 4 cm
    assert np.allclose(route[0], [0, 0])
    door = np.array(world["doorways"][0]["center"])
    assert route[-1][0] == pytest.approx(door[0] + 1.0)
    assert np.hypot(*(dense - door).T).min() < 0.05     # through the doorway's centre


def test_referee_lab_scenarios_smoke():
    import eval_precision as EP
    reg = EP._registry()
    for name in EP.LAB_SCENARIOS:
        assert name in reg and name in EP.EXTRA_SCENARIOS and name not in EP.ORDER
        assert not any(name in v for v in EP.FAMILY_SCENARIOS.values())
    from walker_env import BimoWalkerEnv
    for name in EP.LAB_SCENARIOS:
        extra = dict(EP.ENV_EXTRA[name])
        extra["world"] = dict(extra["world"], world="lab_2026_12")
        env = BimoWalkerEnv(xml_path=XML, command_mode=True, ext_cmd=True, episode_seconds=2.0, imu_obs=True,
                            **extra)
        act = lambda obs: np.zeros(env.action_space.shape[0], np.float32)   # noqa: E731
        res = EP.run_one(env, act, reg[name][1], seed=1, record=False, N=float(env._nominal_h),
                         mass=float(env.model.body_mass.sum()))
        assert "metrics" in res and isinstance(res["success"], bool), name
    # a run with a world grades the comparable scenarios on the open plane
    env = EP.make_env({"world": WORLD}, 2.0, True, XML)
    assert env.world is None
    env = EP.make_env({"world": dict(WORLD, world="lab_2026_12")}, 2.0, True, XML, extra=EP.ENV_EXTRA["lab_route"])
    assert env.world["world"] == "lab_2026_12" and env.world["spawn"] is False
