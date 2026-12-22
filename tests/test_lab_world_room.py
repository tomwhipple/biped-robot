"""A varied room per environment in the lab world (#419).

The literal room is the compiled one; draws stay in their stated ranges and leave the walls and every other geom
alone; numpy and jax draw the same room; starts keep clear of their own env's room; the trainer's batch gets one
room per env and nothing else moves; off = absent; the referee never inherits it.
"""
import json
import math
import os
import sys

import numpy as np
import pytest

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402

import world_geoms as WG  # noqa: E402

SOLE = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")
GROUPS = ["wall", "furniture", "clutter", "cable"]
WORLD = dict(world="lab_2026_12", groups=GROUPS, spawn=True)
VARY = dict(WORLD, room_variation=True)
FIELDS = ("geom_pos", "geom_quat", "geom_size", "geom_rbound", "geom_aabb")


def _cpu(xml=SOLE, **kw):
    from walker_env import BimoWalkerEnv
    return BimoWalkerEnv(xml_path=xml, command_mode=True, ext_cmd=True, **kw)


def _mjx(xml=SOLE, **kw):
    from env_mjx import BimoMJXEnv
    return BimoMJXEnv(xml_path=xml, ext_cmd=True, mjx_impl="jax", **kw)


def _mats(q):
    out = np.zeros((len(q), 9))
    for i, qq in enumerate(np.asarray(q, dtype=np.float64)):
        mujoco.mju_quat2Mat(out[i], qq)
    return out


@pytest.fixture(scope="module")
def cpu():
    return _cpu(world=VARY, domain_rand=True)


def test_the_literal_room_is_the_compiled_one():
    env = _cpu(world=VARY, domain_rand=False)
    rv, m = env._room, env.model
    g = rv.gids
    pos, quat, size, rb, aabb = rv.tables(rv.nominal())
    assert np.allclose(pos, m.geom_pos[g], atol=1e-5) and np.allclose(_mats(quat), _mats(m.geom_quat[g]), atol=1e-4)
    assert np.allclose(size, m.geom_size[g], atol=1e-5) and np.allclose(rb, m.geom_rbound[g], atol=1e-5)
    assert np.allclose(aabb, m.geom_aabb[g], atol=1e-5)
    # what moves: furniture, clutter and cables, a chair's legs and seat as one object; walls stay
    prims = {p["id"]: p for p in WG.load("lab_2026_12")["primitives"]}
    group = {int(i): prims[m.geom(int(i)).name[len("world_"):]]["group"] for i in rv.all_gids}
    assert {group[int(i)] for i in g} == {"furniture", "clutter", "cable"}
    assert all(group[int(i)] in WG.ROOM_FIXED for i in set(rv.all_gids.tolist()) - set(g.tolist()))
    f4 = rv.names.index("f4")
    assert sorted(m.geom(int(i)).name for i in g[rv.g_obj == f4]) == [
        "world_f4_leg1", "world_f4_leg2", "world_f4_leg4", "world_f4_seat"]
    assert rv.cable.sum() == 5 and rv.n_obj == 18
    # the height ranges: a chair's seat 0.40-0.50 (lab_world.HEIGHTS), an unlabelled block ROOM_UNLABELLED_H
    assert (rv.h_lo[f4], rv.h_hi[f4]) == (0.40, 0.50)
    c1 = rv.names.index("c1")
    assert (rv.h_lo[c1], rv.h_hi[c1]) == WG.ROOM_UNLABELLED_H
    # without domain_rand every episode has the literal room
    before = [a.copy() for a in env._room_fields()]
    env.reset(seed=0)
    assert all(np.array_equal(a, b) for a, b in zip(env._room_fields(), before))


def test_box_cables_lie_along_their_cable():
    """cable_as="box": the literal tables are the compiled ones, and a box cable covers the capsule's strip (it
    lay across its cable before 2026-12-21), also in a varied room."""
    caps = _cpu(world=VARY, domain_rand=False)
    box = _cpu(world=dict(VARY, cable_as="box"), domain_rand=False)
    rc, rb_, m = caps._room, box._room, box.model
    g = rb_.gids
    pos, quat, size, rb, aabb = rb_.tables(rb_.nominal())
    assert np.allclose(pos, m.geom_pos[g], atol=1e-5) and np.allclose(_mats(quat), _mats(m.geom_quat[g]), atol=1e-4)
    assert np.allclose(size, m.geom_size[g], atol=1e-5) and np.allclose(rb, m.geom_rbound[g], atol=1e-5)
    assert np.allclose(aabb, m.geom_aabb[g], atol=1e-5)
    u = np.random.default_rng(3).uniform(size=(rc.n_obj, rc.N_U))
    for tc, tb in ((rc.tables(rc.nominal()), rb_.tables(rb_.nominal())), (rc.draw(u), rb_.draw(u))):
        for k in np.flatnonzero(rc.cable):
            ic, ib = np.flatnonzero(rc.g_obj == k)[0], np.flatnonzero(rb_.g_obj == k)[0]
            r, h = tc[2][ic, :2]
            c, yaw = tc[0][ic, :2], np.arctan2(tc[1][ic, 1], -tc[1][ic, 2])      # the capsule's axis
            along = c + np.outer(np.linspace(-h, h, 5), [np.cos(yaw), np.sin(yaw)])
            pb = tb[0][ib:ib + 1].copy()
            pb[:, 2] = np.maximum(pb[:, 2], 0.0)                                   # absent ones too
            d = WG.floor_dist(along, pb, tb[1][ib:ib + 1], tb[2][ib:ib + 1], np.array([False]))
            assert np.all(d < 1e-6) and np.isclose(tb[2][ib, 0], h + r) and np.isclose(tb[2][ib, 1], r)


def test_draws_stay_in_their_ranges(cpu):
    rv = cpu._room
    rng = np.random.default_rng(1)
    pos0 = rv.tables(rv.nominal())[0]
    gone = []
    for _ in range(300):
        u = rng.uniform(size=(rv.n_obj, rv.N_U))
        prm = rv.params(u)
        assert np.all(np.hypot(prm[:, 0], prm[:, 1]) <= WG.ROOM_MOVE + 1e-12)
        assert np.all(np.abs(prm[:, 2]) <= np.where(rv.cable, WG.ROOM_CABLE_TURN, WG.ROOM_TURN) + 1e-12)
        lo = np.where(rv.cable, WG.ROOM_CABLE_LEN[0], WG.ROOM_SCALE[0])
        hi = np.where(rv.cable, WG.ROOM_CABLE_LEN[1], WG.ROOM_SCALE[1])
        assert np.all((prm[:, 3] >= lo) & (prm[:, 3] <= hi))
        assert np.all((prm[:, 4] >= rv.h_lo) & (prm[:, 4] <= rv.h_hi))
        pos, quat, size, rb, aabb = rv.draw(u)
        out = pos[:, 2] < -1
        for k in range(rv.n_obj):
            mine = rv.g_obj == k
            assert np.all(out[mine]) or not np.any(out[mine])       # an object is there or not, whole
            if out[mine][0]:
                gone.append(k)
                continue
            if rv.cable[k]:
                r = size[mine, 0]
                assert np.all((r >= WG.ROOM_CABLE_R[0]) & (r <= WG.ROOM_CABLE_R[1])) and np.allclose(pos[mine, 2], r)
            else:
                top = np.max(pos[mine, 2] + size[mine, 2])
                assert rv.h_lo[k] - 1e-9 <= top <= rv.h_hi[k] + 1e-9 or np.isclose(top, rv.h0[k])
            # a rigid move with one scale: the distances between an object's parts scale together
            p, p0 = pos[mine, :2], pos0[mine, :2]
            if len(p) > 1:
                d, d0 = np.hypot(*(p - p[0]).T)[1:], np.hypot(*(p0 - p0[0]).T)[1:]
                assert np.allclose(d / d0, d[0] / d0[0])
        # the home marker keeps its clearance; MuJoCo's bounds follow the sizes
        assert floor_home(rv, pos, quat, size) >= WG.ROOM_CLEAR
        cap = rv.kind == 1
        assert np.allclose(rb[cap], size[cap, 0] + size[cap, 1])
        assert np.allclose(rb[~cap], np.linalg.norm(size[~cap], axis=1))
    share = len(gone) / (300 * rv.n_obj)
    assert 0.07 < share < 0.13


def floor_home(rv, pos, quat, size):
    return WG.floor_dist(np.array([WG.ROOM_HOME]), pos, quat, size, rv.kind == 1)[0].min()


def test_floor_dist():
    s = math.sqrt(0.5)
    pos = np.array([[0, 0, 0.1], [1, 0, 0.0035], [5, 5, -9.9]])
    quat = np.array([[s, 0, 0, s], [s, 0, -s, 0], [1, 0, 0, 0]])      # a box turned 90 deg, a capsule along x
    size = np.array([[0.5, 0.25, 0.1], [0.01, 0.3, 0], [1, 1, 1]])
    d = WG.floor_dist(np.array([[0, 1.0], [1.0, 0.5], [1.5, 0], [0.4, 0]]), pos, quat, size,
                      np.array([False, True, False]))
    # the turned box reaches 0.5 along y and 0.25 along x; the capsule 0.3 + 0.01 along x and 0.01 across
    assert d[0, 0] == pytest.approx(0.5) and d[3, 0] == pytest.approx(0.15)
    assert d[1, 1] == pytest.approx(0.49) and d[2, 1] == pytest.approx(0.19)
    assert np.all(np.isinf(d[:, 2]))                                  # sunk: not there


def test_numpy_and_jax_draw_the_same_room(cpu):
    import jax.numpy as jp
    rv = cpu._room
    u = np.random.default_rng(2).uniform(size=(rv.n_obj, rv.N_U)).astype(np.float32)
    for a, b in zip(rv.draw(u), rv.draw(jp.asarray(u), jp)):
        assert np.allclose(a, np.asarray(b), atol=2e-6)
    pts = WG.spawn_points(WG.load("lab_2026_12"))[:50]
    m = cpu.model
    assert np.allclose(rv.clearance(pts, m.geom_pos, m.geom_quat, m.geom_size),
                       np.asarray(rv.clearance(jp.asarray(pts, jp.float32), jp.asarray(m.geom_pos, jp.float32),
                                               jp.asarray(m.geom_quat, jp.float32),
                                               jp.asarray(m.geom_size, jp.float32), jp)), atol=1e-5)


def test_every_literal_start_keeps_the_clearance(cpu):
    """ROOM_CLEAR is below what the literal room's spawn cells keep (their corners included), so the literal room
    never moves a start."""
    w = WG.load("lab_2026_12")
    pts, cell = WG.spawn_points(w), WG.spawn_cell(w)
    env = _cpu(world=VARY, domain_rand=False)
    m = env.model
    corners = np.concatenate([pts + np.array([a, b]) * cell / 2 for a in (-1, 1) for b in (-1, 1)])
    assert env._room.clearance(corners, m.geom_pos, m.geom_quat, m.geom_size).min() >= WG.ROOM_CLEAR


def test_cpu_episodes_draw_rooms_and_start_clear(cpu):
    env, rv = cpu, cpu._room
    m = env.model
    rest = np.setdiff1d(np.arange(m.ngeom), rv.gids)
    nom = {f: getattr(m, f).copy() for f in FIELDS}
    seen = []
    for s in range(6):
        env.reset(seed=s)
        assert all(np.array_equal(getattr(m, f)[rest], nom[f][rest]) for f in FIELDS)    # walls, robot, floor
        seen.append(m.geom_pos[rv.gids].copy())
        # MuJoCo puts the geoms where the tables say, and the start keeps clear of this episode's room
        assert np.allclose(env.data.geom_xpos[rv.gids], m.geom_pos[rv.gids])
        xy = env.data.qpos[None, :2]
        assert rv.clearance(xy, m.geom_pos, m.geom_quat, m.geom_size)[0] >= WG.ROOM_CLEAR
        env.step(np.zeros(env.action_space.shape[0], np.float32))
    assert min(np.abs(a - b).max() for i, a in enumerate(seen) for b in seen[:i]) > 0.01


def test_cpu_contacts_follow_a_moved_object():
    # CPU MuJoCo's midphase culls with the world body's bounding-volume tree, built at compile time: with it on, an
    # object moved onto the robot touches nothing. The varied room turns it off
    env = _cpu(world=VARY, domain_rand=True)
    m, d = env.model, env.data
    assert m.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_MIDPHASE
    env.reset(seed=0)
    room = set(env._room.gids.tolist())
    g = m.geom("world_f1").id
    m.geom_pos[g, :2] = d.qpos[:2]             # the box under the robot's feet, far from its literal place

    def touching():
        mujoco.mj_forward(m, d)
        return {m.body(m.geom_bodyid[c.geom2 if c.geom1 == g else c.geom1]).name
                for c in d.contact[:d.ncon] if g in (c.geom1, c.geom2) and (c.geom1 in room) != (c.geom2 in room)}

    hit = touching()
    assert {"L_shin", "R_shin", "L_foot", "R_foot"} <= hit, hit
    m.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE)
    assert touching() == set()                 # the bug the flag fixes: the stale tree drops every contact


def test_the_batch_has_a_room_per_env_and_nothing_else_moves():
    import jax
    import jax.numpy as jp
    import train_mjx
    n = 3
    key = jax.random.split(jax.random.PRNGKey(4), n)
    out = {}
    for name, w in (("lit", WORLD), ("vary", VARY)):
        b = train_mjx.BatchedEnv(_mjx(world=w, domain_rand=True, contact_mu_range=(0.3, 0.7)), 4, n)
        st = jax.jit(b.reset)(key)
        out[name] = (b, st, *b._batched_model(n))
    b0, s0, m0, a0 = out["lit"]
    b1, s1, m1, a1 = out["vary"]
    rv = b1._env._room
    g = rv.gids
    # without the option the room fields are not batched; with it, only they are added
    assert all(getattr(a0, f) is None for f in FIELDS) and all(getattr(a1, f) == 0 for f in FIELDS)
    l0, l1 = jax.tree_util.tree_leaves_with_path(m0), dict(jax.tree_util.tree_leaves_with_path(m1))
    for path, v in l0:
        name = jax.tree_util.keystr(path)
        if any(f in name for f in FIELDS):
            continue
        assert np.array_equal(np.asarray(v), np.asarray(l1[path])), name
    # each env its own room; the walls, the robot and the floor as compiled
    pos = np.asarray(m1.geom_pos)
    rest = np.setdiff1d(np.arange(pos.shape[1]), g)
    assert np.allclose(pos[:, rest], np.asarray(m0.geom_pos)[rest][None])
    assert min(np.abs(pos[i, g] - pos[j, g]).max() for i in range(n) for j in range(i)) > 0.01
    # the env's data has its own room, and its start keeps clear of it
    xpos = np.asarray(s1.info["st"].data.geom_xpos)
    assert np.allclose(xpos[:, g], pos[:, g], atol=1e-5)
    for i in range(n):
        c = rv.clearance(np.asarray(s1.info["st"].data.qpos)[i:i + 1, :2], pos[i], np.asarray(m1.geom_quat)[i],
                         np.asarray(m1.geom_size)[i])
        assert c[0] >= WG.ROOM_CLEAR
    # no other draw moves: the episode's draws are the same with and without the option
    for f in ("servo", "lat_ms", "lash", "zero_off", "imu_R", "imu_bias", "cmd", "gyro_gain", "zone_mu"):
        assert np.array_equal(np.asarray(getattr(s0.info["st"], f)), np.asarray(getattr(s1.info["st"], f))), f
    step = jax.jit(b1.step)
    st = s1
    for _ in range(5):                                        # past the 4-step episode: the auto-reset's reseed
        st = step(st, jp.zeros((n, b1._env.action_size)))
    assert np.isfinite(np.asarray(st.obs)).all()
    assert np.allclose(np.asarray(st.info["st"].data.geom_xpos)[:, g], pos[:, g], atol=1e-5)


def test_off_is_absent():
    assert "room_variation" not in WG.spec_from("lab_2026_12")
    assert WG.spec_from("lab_2026_12", room_variation=False) == WG.spec_from("lab_2026_12")
    assert WG.spec_from(**WG.spec_from(**VARY)) == WG.spec_from(**VARY)
    assert WG.spec_from(**VARY)["room_variation"] is True
    for w in (None, WORLD):
        env = _cpu(world=w)
        assert env._room is None
        assert not env.model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_MIDPHASE    # midphase stays on


def test_the_trainer_flag():
    import train_mjx
    from distill_student import env_kwargs
    base = ["--out", "t", "--robot", "--xml", "bimo_biped_v6legs_meas_sole.xml", "--precision"]
    parse = train_mjx.make_parser().parse_args
    kw = train_mjx.build_env_kw(parse(base + ["--world", "lab_2026_12", "--world-room-variation"]))
    assert kw["world"]["room_variation"] is True and kw["domain_rand"] is True
    cfg = json.loads(json.dumps({k: (list(v) if isinstance(v, tuple) else v) for k, v in kw.items()}))
    assert env_kwargs(cfg, "jax")["world"] == kw["world"]
    off = train_mjx.build_env_kw(parse(base + ["--world", "lab_2026_12"]))
    assert "room_variation" not in off["world"]
    for bad in (["--world-room-variation"], ["--world", "lab_2026_12", "--world-room-variation", "--discovery"]):
        with pytest.raises(SystemExit):
            train_mjx.build_env_kw(parse(base + bad))


def test_the_referee_grades_the_literal_room():
    import eval_precision as EP
    run = {"world": VARY}                                     # a run that trained with it
    lab = EP.make_env(run, 2.0, False, SOLE, extra=EP.ENV_EXTRA["lab_route"])
    assert lab.world["world"] == "lab_2026_12" and "room_variation" not in lab.world and lab._room is None
