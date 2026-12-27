"""Friction per floor zone of the lab world (#419).

The lookup (numpy and jax), what MuJoCo's contacts really get in each zone on both kinds of plant, nothing
left over for the next episode, the two engines' tables equal, the other random draws untouched, off = absent.
"""
import copy
import json
import os
import subprocess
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

SOLE = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")      # pads: friction 0.5, priority 1 (their own value holds)
MAXED = paths.v6_plant("bimo_biped_v6legs_meas.xml")          # pads: friction 1.0, priority 0 (the pair's max holds)
WORLD = dict(world="lab_2026_12", groups=["wall", "furniture", "clutter"], spawn=True)
ZONES = dict(WORLD, floor_friction=True)
LAB, DOOR, HALL = (1.6, 0.1), (3.9, -1.3), (6.0, -1.3)        # a point in each surface
OUT = (-6.0, 6.0)                                             # and one outside every zone
NAMES = ["lab carpet", "lab carpet (doorway, to the seam)", "hallway carpet"]


def _cpu(xml=SOLE, **kw):
    from walker_env import BimoWalkerEnv
    return BimoWalkerEnv(xml_path=xml, command_mode=True, ext_cmd=True, **kw)


def _mjx(xml=SOLE, **kw):
    from env_mjx import BimoMJXEnv
    return BimoMJXEnv(xml_path=xml, ext_cmd=True, mjx_impl="jax", **kw)


def _put(env, xy):
    env.data.qpos[:2] = xy
    mujoco.mj_forward(env.model, env.data)


def _pad_contact_mu(env):
    """The sliding friction MuJoCo gave each pad-floor contact of the last step."""
    pads = {g for side in env._pad_gids for g in side}
    d = env.data
    return np.array([d.contact[i].friction[0] for i in range(d.ncon)
                     if {int(d.contact[i].geom1), int(d.contact[i].geom2)} & pads
                     and env._floor_gid in (d.contact[i].geom1, d.contact[i].geom2)])


def test_the_lookup_finds_the_surface_under_a_point_in_both_engines():
    import jax.numpy as jp
    zf = _cpu(world=ZONES)._zone_fr
    assert zf.names == NAMES                                  # the three lab-carpet polygons are one surface
    xy = np.array([LAB, DOOR, HALL, OUT, (-0.5, 0.5), (2.6, -1.9), (4.1, -1.3), (-0.4, -1.7)])
    k, inside = zf.zone_of(xy)
    assert inside.tolist() == [True, True, True, False, True, True, True, True]     # seams and corners are inside
    assert k[inside].tolist() == [0, 1, 2, 0, 0, 1, 0]        # on the doorway/hallway seam: the first in the file
    kj, ij = zf.zone_of(jp.asarray(xy, jp.float32), jp)
    assert np.array_equal(np.asarray(kj), k) and np.array_equal(np.asarray(ij), inside)
    # every range in the committed world is stated as an assumption
    for z in WG.load("lab_2026_12")["floor_zones"]:
        assert z["friction"]["basis"] == "assumed" and z["friction"]["slide"][0] < z["friction"]["slide"][1]


def test_a_bad_zone_is_refused():
    world = WG.load("lab_2026_12")
    args = ((1,), (2,)), 0, {1: 0, 2: 0}, 0
    WG.FloorFriction(world, *args)
    for change, msg in ((lambda z: z[0]["polygon"].reverse(), "counter-clockwise"),
                        (lambda z: z[0]["friction"].update(slide=[0.9, 0.4]), "0 < lo <= hi"),
                        (lambda z: z[2]["friction"].update(slide=[0.1, 0.2]), "two friction ranges"),
                        (lambda z: z.clear(), "no floor_zones")):
        w = copy.deepcopy(world)
        change(w["floor_zones"])
        with pytest.raises(ValueError, match=msg):
            WG.FloorFriction(w, *args)
    with pytest.raises(ValueError, match="priority"):
        WG.FloorFriction(world, ((1,), (2,)), 0, {1: 0, 2: 0}, 1)


@pytest.mark.parametrize("xml,plain", [(SOLE, 0.5), (MAXED, 1.0)])
def test_contacts_have_the_friction_of_their_zone(xml, plain):
    """In MuJoCo's own contact list, for pads that win by priority and for pads that take the pair's max."""
    env = _cpu(xml, world=ZONES, domain_rand=False)
    env.reset(seed=0)
    assert np.allclose(env._zone_mu, 0.65)                    # no randomisation: the middle of 0.4-0.9
    mu = np.array([0.42, 0.55, 0.81])
    for xy, want in ((LAB, 0.42), (DOOR, 0.55), (HALL, 0.81), (OUT, plain)):
        env.reset(seed=0)
        env._zone_mu = mu
        _put(env, xy)
        for _ in range(5):
            env.step(np.zeros(env.action_space.shape[0], np.float32))
        got = _pad_contact_mu(env)
        assert len(got) >= 4 and np.allclose(got, want), (xy, got)
    # astride the doorway's seam: each pad has its own side's value
    env.reset(seed=0)
    env._zone_mu = mu
    _put(env, (4.1, -1.3))
    env.step(np.zeros(env.action_space.shape[0], np.float32))
    assert {round(v, 6) for v in env.model.geom_friction[env._zone_fr.pads, 0]} == {0.55, 0.81}


def test_episodes_draw_each_surface_and_leave_nothing_behind():
    env = _cpu(MAXED, world=ZONES, domain_rand=True)
    nom = env.model.geom_friction.copy()
    seen = []
    for s in range(6):
        env.reset(seed=s)
        zf = env._zone_fr
        assert np.all((env._zone_mu >= zf.lo) & (env._zone_mu <= zf.hi)) and env._zone_mu.shape == (3,)
        seen.append(env._zone_mu.copy())
        # reset has taken the last episode's values off: the pads' own, and the floor's usual draw around 1.0
        assert np.array_equal(env.model.geom_friction[zf.pads], nom[zf.pads])
        assert 0.6 <= env.model.geom_friction[env._floor_gid, 0] <= 1.4
        env.step(np.zeros(env.action_space.shape[0], np.float32))
        assert np.all(env.model.geom_friction[zf.pads, 0] < 1.0)
        rest = np.setdiff1d(np.arange(env.model.ngeom), np.append(zf.pads, env._floor_gid))
        assert np.array_equal(env.model.geom_friction[rest], nom[rest])     # no other geom, no torsion
        assert np.array_equal(env.model.geom_friction[:, 1:], nom[:, 1:])
    assert np.ptp(np.array(seen), axis=0).min() > 0.05


@pytest.mark.parametrize("xml", [SOLE, MAXED])
def test_both_engines_put_the_same_friction_under_the_pads(xml):
    import jax
    import jax.numpy as jp
    c, x = _cpu(xml, world=ZONES, domain_rand=False), _mjx(xml, world=ZONES, domain_rand=False)
    st = x.reset(jax.random.PRNGKey(0))
    assert np.allclose(st.zone_mu, 0.65)
    mu = np.array([0.42, 0.55, 0.81])
    before = np.array(x.model.geom_friction)
    for xy in (LAB, DOOR, HALL, OUT, (4.1, -1.3), (3.65, -1.3)):
        c.reset(seed=1)
        c._zone_mu = mu
        _put(c, xy)
        s = st._replace(zone_mu=jp.asarray(mu, jp.float32),
                        data=st.data.replace(geom_xpos=jp.asarray(c.data.geom_xpos, jp.float32)))
        table = np.asarray(x._zone_friction(x.model, s).geom_friction)
        c.step(np.zeros(c.action_space.shape[0], np.float32))
        assert np.allclose(table, c.model.geom_friction, atol=1e-6), xy
    assert np.array_equal(np.array(x.model.geom_friction), before)


def test_the_option_moves_no_other_draw_and_trains_under_contact_mu():
    """The trainer's batched env: the same key gives the same start with the zones on; contact-mu's draw holds
    outside them; a reseeded episode draws again."""
    import jax
    import jax.numpy as jp
    import train_mjx
    n = 3
    key = jax.random.split(jax.random.PRNGKey(4), n)
    obs, envs = [], []
    for w in (WORLD, ZONES):
        b = train_mjx.BatchedEnv(_mjx(world=w, domain_rand=True, contact_mu_range=(0.3, 0.35)), 4, n)
        st = jax.jit(b.reset)(key)
        obs.append((np.asarray(st.obs), np.asarray(st.info["st"].data.qpos), np.asarray(b._batched_model(n)[0]
                                                                                      .geom_friction)))
        envs.append((b, st))
    for a, z in zip(*obs):
        assert np.array_equal(a, z)
    b, st = envs[0]
    assert st.info["st"].zone_mu.shape == (n, 0)
    b, st = envs[1]
    env, zf = b._env, b._env._zone_fr
    first = np.asarray(st.info["st"].zone_mu)
    assert first.shape == (n, 3) and first.min() >= 0.4 and first.max() <= 0.9 and len(np.unique(first)) == 3 * n
    # outside every zone each env keeps its own contact-mu draw
    s = st.info["st"]
    far = s._replace(data=s.data.replace(geom_xpos=s.data.geom_xpos + jp.array([50.0, 0, 0])))
    model, axes = b._batched_model(n)
    table = np.asarray(jax.vmap(lambda m, q: env._zone_friction(m, q).geom_friction,
                                in_axes=(axes, 0))(model, far))
    assert np.array_equal(table[:, zf.pads, 0], np.asarray(model.geom_friction)[:, zf.pads, 0])
    assert table[:, zf.pads, 0].max() <= 0.35
    step = jax.jit(b.step)
    for _ in range(5):                                        # past the 4-step episode: the auto-reset's reseed
        st = step(st, jp.zeros((n, env.action_size)))
    assert np.isfinite(np.asarray(st.obs)).all()
    again = np.asarray(st.info["st"].zone_mu)
    assert again.shape == (n, 3) and not np.any(again == first)


def test_off_is_absent():
    assert "floor_friction" not in WG.spec_from("lab_2026_12")
    assert WG.spec_from("lab_2026_12", floor_friction=False) == WG.spec_from("lab_2026_12")
    assert WG.spec_from(**WG.spec_from(**ZONES)) == WG.spec_from(**ZONES)
    assert WG.spec_from(**ZONES)["floor_friction"] is True
    for w in (None, WORLD):
        c = _cpu(world=w)
        assert c._zone_fr is None and c._zone_mu is None


def test_the_trainer_flag():
    import train_mjx
    from distill_student import env_kwargs
    base = ["--out", "t", "--robot", "--xml", "bimo_biped_v6legs_meas_sole.xml", "--precision"]
    kw = train_mjx.build_env_kw(train_mjx.make_parser().parse_args(
        base + ["--world", "lab_2026_12", "--world-floor-friction"]))
    assert kw["world"]["floor_friction"] is True
    cfg = json.loads(json.dumps({k: (list(v) if isinstance(v, tuple) else v) for k, v in kw.items()}))
    assert env_kwargs(cfg, "jax")["world"] == kw["world"]
    off = train_mjx.build_env_kw(train_mjx.make_parser().parse_args(base + ["--world", "lab_2026_12"]))
    assert "floor_friction" not in off["world"]
    with pytest.raises(SystemExit):
        train_mjx.build_env_kw(train_mjx.make_parser().parse_args(base + ["--world-floor-friction"]))


def test_the_referee_uses_the_zones_only_when_asked():
    import eval_precision as EP
    run = {"world": ZONES}                                    # a run that trained with them
    assert EP.make_env(run, 2.0, True, SOLE).world is None
    lab = EP.make_env(run, 2.0, True, SOLE, extra=EP.ENV_EXTRA["lab_route"])
    assert lab.world["world"] == "lab_2026_12" and lab._zone_fr is None
    on = EP.make_env(dict(run, _referee_zone_friction=True), 2.0, False, SOLE, extra=EP.ENV_EXTRA["lab_route"])
    on.reset(seed=7)
    assert on._zone_fr is not None and len(set(on._zone_mu)) == 3
    assert EP.make_env(dict(run, _referee_zone_friction=True), 2.0, True, SOLE).world is None
    assert "floor_friction" not in EP.ENV_EXTRA["lab_route"]["world"]


def test_cpu_mjx_parity():
    """sim/mjx/parity_test.py R30, in a subprocess (parity_test turns jax_enable_x64 on)."""
    env = dict(os.environ, JAX_PLATFORMS="cpu", MUJOCO_GL="disabled")
    p = subprocess.run([sys.executable, "parity_test.py", "--floor-zones"], cwd=os.path.join(SIM, "mjx"),
                       env=env, capture_output=True, text=True, timeout=1800)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
