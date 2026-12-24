"""A lab world's static shapes as MuJoCo geoms in the biped's plant (#419).

The world description (sim/worlds/<name>.json, written by sim/lab_world.py) carries walls, furniture, clutter
and cables as boxes, cylinders and capsules in the rover map's home frame (+x south, +y east, origin the home
marker). This module turns them into <geom> elements and inserts them into the plant's MJCF text before compile.
The CPU env (sim/walker_env.py) and the MJX env (sim/mjx/env_mjx.py `_prep_model`) both call `inject()` on the
same XML text, so their static geoms are identical by construction, as the --terrain mosaic's are.

No world (spec None) = the XML is returned untouched: the default model does not change at all.

Choices (the record, docs/design-v6/2026-12-18-lab-world.md, "Simulator integration"):

  * FRAME: the sim frame IS the world's home frame. The robot's default spawn is the origin with yaw 0, which is
    the home marker, facing south (+x). Nothing else in the envs assumes the floor is the only static geom except
    `_prep_model`'s exactly-one-`floor` check, which still holds: the world adds no geom named floor, and the plane
    is infinite for collision (its size is drawing only).
  * WHICH ROBOT GEOMS COLLIDE (apply(), after compile, in both envs): the big ones -- the torso deck and housing,
    the thigh and shin links, the ankle blocks, the foot plates, and on the armed plant the arm links and the head
    (largest half-extent >= ROBOT_MIN_HALF) -- get WORLD_BIT in their contype; walls, furniture and clutter have
    conaffinity WORLD_BIT, so only those meet them. The servo cases sit inside those boxes and would only multiply
    the contacts (a corner shove: 150 contacts with every box, see the record). Cables have conaffinity
    WORLD_BIT | 1, so the sole pads (contype 1) meet them too. World geoms never test against each other (all on
    the world body). `--floor-contacts feet` changes only the floor's conaffinity: a shin still hits a box.
  * CYLINDERS become boxes: MJX's jax collision has no cylinder-box function (mujoco/mjx collision_driver
    _COLLISION_FUNC), and the robot is boxes. A cylinder of radius r becomes an upright square box of the same
    footprint area (side r * sqrt(pi)) and the same height; the JSON keeps the cylinder.
  * CABLES stay capsules (capsule-box and capsule-sphere exist in every backend); `cable_as="box"` makes them
    low boxes instead (a 2r x 2r cross-section) should capsules prove unreliable.
  * FRICTION: world geoms have sliding friction PRIM_FRICTION (0.6) and priority 2, so a robot geom against a
    world geom always gets 0.6, whatever --contact-mu draws for the floor and the pads (MuJoCo takes the higher
    priority's friction; at equal priority it would be the element-wise max).
  * FLOOR ZONES: one plane, by default with one friction. `floor_friction=True` (opt-in) gives each of the world's
    floor zones its own sliding friction, as a lookup per sole pad (FloorFriction below): the plane stays one
    geom, with no seam for a foot to catch on and no extra contact.
  * ROOM VARIATION: one room, by default the literal one. `room_variation=True` (opt-in) moves, turns, resizes and
    drops the furniture, clutter and cables per environment within assumed ranges (RoomVariation below), through
    the model's geom fields: the XML, the geom count and the collision pairs stay as they are.
"""
from __future__ import annotations

import json
import math
import os
import re

import numpy as np

WORLD_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "worlds")
GROUPS = ("wall", "furniture", "clutter", "cable", "door")
DEFAULT_GROUPS = ("wall", "furniture", "clutter")
PRIM_FRICTION = (0.6, 0.005, 0.0001)
PRIORITY = 2
# collision bits: the plant's boxes are contype 2, its sole pads contype 1, the floor conaffinity 3 (1 under
# --floor-contacts feet). apply() adds WORLD_BIT to the contype of the robot geoms that meet the world (ROBOT_MIN_HALF
# below); world geoms have contype 0 and conaffinity WORLD_BIT, cables WORLD_BIT | 1 (the pads too).
WORLD_BIT = 4
CONTYPE = 0
CONAFFINITY = {"cable": WORLD_BIT | 1}
# a robot geom meets the world when its largest half-extent is at least this: the torso deck and housing, the thigh
# and shin links, the ankle blocks, the foot plates (and, on the armed plant, the arm links and the head); not the
# servo cases, which sit inside those, and not the pads (the plates meet a box first) except against cables
ROBOT_MIN_HALF = 0.03
RGBA = {"wall": "0.74 0.75 0.78 1", "furniture": "0.40 0.50 0.72 1", "clutter": "0.62 0.62 0.64 1",
        "cable": "0.12 0.12 0.12 1", "door": "0.70 0.52 0.32 1"}


def resolve(name):
    """A world name (sim/worlds/<name>.json) or a path to a world JSON -> its absolute path."""
    if name is None:
        return None
    p = str(name)
    if os.path.sep not in p and not p.endswith(".json"):
        p = os.path.join(WORLD_DIR, p + ".json")
    p = os.path.abspath(p)
    if not os.path.exists(p):
        raise FileNotFoundError(f"world {name!r}: no file {p}")
    return p


def parse_groups(groups):
    """'a,b,c' | iterable | None -> a tuple of known groups (None = DEFAULT_GROUPS)."""
    if groups is None or groups == "":
        return DEFAULT_GROUPS
    if isinstance(groups, str):
        groups = [g.strip() for g in groups.split(",") if g.strip()]
    out = tuple(dict.fromkeys(str(g) for g in groups))
    bad = [g for g in out if g not in GROUPS]
    if bad:
        raise ValueError(f"world groups {bad}: known groups are {GROUPS}")
    return out


def load(name):
    with open(resolve(name)) as f:
        world = json.load(f)
    if world.get("schema") != "biped-lab-world/1":
        raise ValueError(f"world {name!r}: schema {world.get('schema')!r}, expected biped-lab-world/1")
    return world


def _f(v):
    return "%.6g" % float(v)


def sim_shapes(world, groups=DEFAULT_GROUPS, cable_as="capsule"):
    """The world's primitives in the groups, as the sim builds them: [{name, type, size (MuJoCo half-sizes),
    pos, yaw, group}]. Cylinders become boxes of equal footprint area (see the docstring)."""
    groups = parse_groups(groups)
    if cable_as not in ("capsule", "box"):
        raise ValueError(f"cable_as={cable_as!r}: 'capsule' or 'box'")
    out = []
    for p in world["primitives"]:
        if p["group"] not in groups:
            continue
        x, y, z = (float(v) for v in p["pos"])
        yaw = float(p.get("yaw", 0.0))
        if p["kind"] == "box":
            lx, ly, lz = (float(v) for v in p["size"])
            t, size = "box", (lx / 2, ly / 2, lz / 2)
        elif p["kind"] == "cylinder":
            r, length = float(p["size"][0]), float(p["size"][1])
            s = r * math.sqrt(math.pi) / 2
            t, size = "box", (s, s, length / 2)
        elif p["kind"] == "capsule":
            r, length = float(p["size"][0]), float(p["size"][1])
            if cable_as == "box":
                t, size = "box", (length / 2 + r, r, r)      # long along the yaw, as the capsule lies
            else:
                t, size = "capsule", (r, length / 2)
        else:
            raise ValueError(f"primitive {p['id']}: kind {p['kind']!r}")
        out.append(dict(name="world_" + p["id"], type=t, size=size, pos=(x, y, z), yaw=yaw, group=p["group"],
                        kind=p["kind"]))
    return out


def _geom_xml(s):
    a = ""
    if s["type"] == "capsule":
        # a lying capsule: its axis (local z) along the world's (cos yaw, sin yaw, 0)
        c, si = math.cos(s["yaw"]), math.sin(s["yaw"])
        h = s["size"][1]
        x, y, z = s["pos"]
        a = 'fromto="%s %s %s %s %s %s" size="%s"' % (
            _f(x - c * h), _f(y - si * h), _f(z), _f(x + c * h), _f(y + si * h), _f(z), _f(s["size"][0]))
    else:
        # quat, not euler: independent of the plant's <compiler angle=...>
        a = 'pos="%s %s %s" quat="%s 0 0 %s" size="%s %s %s"' % (
            *(_f(v) for v in s["pos"]), _f(math.cos(s["yaw"] / 2)), _f(math.sin(s["yaw"] / 2)),
            *(_f(v) for v in s["size"]))
    return ('<geom name="%s" type="%s" %s contype="%d" conaffinity="%d" condim="3" priority="%d" '
            'friction="%s %s %s" group="0" rgba="%s"/>' % (
                s["name"], s["type"], a, CONTYPE, CONAFFINITY.get(s["group"], WORLD_BIT), PRIORITY,
                *(_f(v) for v in PRIM_FRICTION),
                RGBA.get(s["group"], RGBA["clutter"])))


def geoms_xml(world, groups=DEFAULT_GROUPS, cable_as="capsule"):
    return "\n    ".join(_geom_xml(s) for s in sim_shapes(world, groups, cable_as))


def inject(xml, spec):
    """The plant's MJCF text with the world's geoms right after its one `floor` geom; spec None -> xml as is.
    spec: {"world": name | path, "groups": ..., "cable_as": ...} (see spec_from())."""
    if not spec:
        return xml
    world = load(spec["world"])
    body = geoms_xml(world, spec.get("groups"), spec.get("cable_as", "capsule"))
    if not body:
        return xml
    floors = list(re.finditer(r'<geom name="floor"[^>]*?/>', xml, flags=re.S))
    if len(floors) != 1:
        raise ValueError(f"world geoms: expected exactly one floor geom, found {len(floors)}")
    e = floors[0].end()
    return xml[:e] + "\n    " + body + xml[e:]


def robot_geoms(model):
    """Ids of the robot geoms that meet the world: colliding (contype or conaffinity set), not on the world body,
    largest half-extent >= ROBOT_MIN_HALF (spheres: radius)."""
    out = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == 0 or not (model.geom_contype[g] or model.geom_conaffinity[g]):
            continue
        if float(np.max(model.geom_size[g])) >= ROBOT_MIN_HALF:
            out.append(g)
    return out


def apply(model, spec):
    """After compile, in BOTH envs (sim/walker_env, sim/mjx/env_mjx): give the robot geoms that meet the world
    WORLD_BIT. No-op without a world. Returns the ids."""
    if not spec:
        return []
    ids = robot_geoms(model)
    for g in ids:
        model.geom_contype[g] |= WORLD_BIT
    return ids


def spec_from(world=None, groups=None, spawn=False, cable_as="capsule", floor_friction=False,
              room_variation=False):
    """The one dict both envs and the trainer's config carry; None when no world. floor_friction and
    room_variation are in it only when on, so every spec without them is the dict it was before they existed."""
    if not world:
        return None
    out = dict(world=str(world), groups=list(parse_groups(groups)), spawn=bool(spawn), cable_as=str(cable_as))
    if floor_friction:
        out["floor_friction"] = True
    if room_variation:
        out["room_variation"] = True
    return out


class FloorFriction:
    """Sliding friction per floor zone, for both envs (xp = numpy or jax.numpy). None is measured: each zone of the
    world JSON states a range, basis "assumed".

    MuJoCo takes the element-wise max of a contact pair's friction (or the higher priority geom's), so a floor
    cannot go below the sole's. As --contact-mu does, the value is therefore set on the SOLE PADS, and the floor
    is held at the lowest value in play: the pair then has the pad's value, whichever rule the plant's pads follow.
    At the start of every control tick each pad gets the friction of the zone under its centre; a pad outside every
    zone has the friction it has without zones (--contact-mu's draw, or the plant's). The body's other geoms keep
    their own friction, again as under --contact-mu.

    Zones of the same name are one surface with one value, drawn uniformly from its range per episode; without
    domain randomisation, the middle of the range. Where zones overlap, the first in the file holds."""

    def __init__(self, world, pad_gids, floor_gid, pad_priority, floor_priority):
        zones = world.get("floor_zones") or []
        if not zones:
            raise ValueError(f"world {world.get('name')!r} has no floor_zones: no friction per zone")
        self.names, rng, self.group, planes = [], {}, [], []
        for z in zones:
            fr = tuple(float(v) for v in z["friction"]["slide"])
            if len(fr) != 2 or not 0 < fr[0] <= fr[1]:
                raise ValueError(f"floor zone {z['name']!r}: slide {fr}, expected 0 < lo <= hi")
            if rng.setdefault(z["name"], fr) != fr:
                raise ValueError(f"floor zone {z['name']!r}: one surface with two friction ranges")
            if z["name"] not in self.names:
                self.names.append(z["name"])
            self.group.append(self.names.index(z["name"]))
            planes.append(self._half_planes(z))
        self.lo = np.array([rng[n][0] for n in self.names])
        self.hi = np.array([rng[n][1] for n in self.names])
        e = max(len(p) for p in planes)
        # (zones, edges, 3): inside where a x + b y <= c for every edge; padding rows (0, 0, 1) always hold
        self.planes = np.array([p + [(0.0, 0.0, 1.0)] * (e - len(p)) for p in planes])
        self.group = np.array(self.group, dtype=np.int32)
        self.pads = np.array([g for side in pad_gids for g in side], dtype=np.int32)
        self.floor = int(floor_gid)
        pp = np.array([pad_priority[g] for g in self.pads]) if len(self.pads) else np.array([])
        if np.any(pp < floor_priority):
            raise ValueError("floor zones: the floor's contact priority is above the pads'")
        self.pad_rules = pp > floor_priority      # a pad of higher priority: its own friction, not the pair's max

    @staticmethod
    def _half_planes(z):
        p = np.array(z["polygon"], dtype=float)
        d = np.roll(p, -1, axis=0) - p
        turn = d[:, 0] * np.roll(d, -1, axis=0)[:, 1] - d[:, 1] * np.roll(d, -1, axis=0)[:, 0]
        if len(p) < 3 or not np.all(turn > 0):
            raise ValueError(f"floor zone {z['name']!r}: the polygon must be convex and counter-clockwise")
        n = np.stack([d[:, 1], -d[:, 0]], axis=1) / np.hypot(*d.T)[:, None]
        # 1e-6 m of slack: a point on the seam between two zones is in one of them, in float32 too
        return [(float(a), float(b), float(a * q[0] + b * q[1] + 1e-6)) for (a, b), q in zip(n, p)]

    def outside(self, friction, xp=np):
        """Per pad, the sliding friction its floor contact has in this friction table without zones."""
        own = friction[self.pads, 0]
        return xp.where(xp.asarray(self.pad_rules), own, xp.maximum(own, friction[self.floor, 0]))

    def zone_of(self, xy, xp=np):
        """(index into names, inside any zone) per point of xy [N, 2]."""
        pl = xp.asarray(self.planes, dtype=xy.dtype)
        inside = xp.all(pl[None, :, :, 0] * xy[:, None, None, 0] + pl[None, :, :, 1] * xy[:, None, None, 1]
                        <= pl[None, :, :, 2], axis=-1)
        return xp.asarray(self.group)[xp.argmax(inside, axis=-1)], xp.any(inside, axis=-1)

    def slides(self, mu, pad_xy, outside, xp=np):
        """(per pad, floor) sliding friction, from mu (one per name), the pads' centres and outside()."""
        k, inside = self.zone_of(pad_xy, xp)
        return xp.where(inside, mu[k], outside), xp.minimum(xp.min(mu), xp.min(outside))


# ------------------------------------------------------------------------------------------- room variation (#419)
# Every range here is ASSUMED: nothing about the room's error is measured. The record states them and why
# (docs/design-v6/2026-12-18-lab-world.md, "Room variation").
ROOM_MOVE = 0.15                  # m: an object's or a cable's centre moves uniformly over a disc of this radius
ROOM_TURN = math.radians(15.0)    # an object turns about its centre by up to this, either way
ROOM_SCALE = (0.8, 1.2)           # an object's footprint, as a factor: its sides and its parts' places alike
ROOM_UNLABELLED_H = (0.10, 0.60)  # m: the height of an unlabelled block (lab_world.HEIGHTS has no row for it)
ROOM_OTHER_H = (0.5, 1.5)         # a label lab_world.HEIGHTS does not know: its height times this
ROOM_CABLE_TURN = math.pi / 2     # a cable lies in any direction (its two ends are alike)
ROOM_CABLE_LEN = (0.8, 1.2)       # a cable's length, as a factor
ROOM_CABLE_R = (0.0025, 0.005)    # m: a cable's radius, 5-10 mm across
ROOM_DROP = 0.1                   # the chance that an object or a cable is not there
ROOM_SUNK = 10.0                  # m: one that is not there sits this far under the floor (no geom is removed)
ROOM_CLEAR = 0.20                 # m: a start (and the home marker) keeps this from every shape of its env's room
ROOM_SPAWN_TRIES = 16             # starts drawn per episode; the first that keeps ROOM_CLEAR is used
ROOM_FIXED = ("wall", "door")     # groups that never move: the room's outline is the measured part
ROOM_HOME = (0.0, 0.0)


def floor_dist(pts, pos, quat, size, capsule, xp=np):
    """[N, G]: the floor-plan distance (m) from each point [N, 2] to each geom's footprint, from the geom's own
    fields (pos [G, 3], quat [G, 4], size [G, 3]): a box turned about z is its rectangle, a lying capsule
    (capsule [G] True) the strip along its axis. A geom sunk under the floor (z < -1) is infinitely far."""
    w, qx, qy, qz = quat[:, 0], quat[:, 1], quat[:, 2], quat[:, 3]
    # a box's local x axis; a capsule's axis (its local z), both in the floor plane
    ux = xp.where(capsule, 2 * (qx * qz + w * qy), 1 - 2 * (qy * qy + qz * qz))
    uy = xp.where(capsule, 2 * (qy * qz - w * qx), 2 * (qx * qy + w * qz))
    n = xp.sqrt(ux * ux + uy * uy)
    ux, uy = ux / n, uy / n
    dx = pts[:, 0, None] - pos[None, :, 0]
    dy = pts[:, 1, None] - pos[None, :, 1]
    a = xp.abs(dx * ux + dy * uy) - xp.where(capsule, size[:, 1], size[:, 0])
    b = xp.abs(dy * ux - dx * uy) - xp.where(capsule, 0.0, size[:, 1])
    a, b = xp.maximum(a, 0.0), xp.maximum(b, 0.0)
    d = xp.sqrt(a * a + b * b) - xp.where(capsule, size[:, 0], 0.0)
    return xp.where(pos[None, :, 2] < -1.0, xp.inf, d)


class RoomVariation:
    """A varied copy of the world's room, for both envs (xp = numpy or jax.numpy): its furniture, clutter and cables
    moved, turned, resized and dropped, through the compiled model's geom fields (geom_pos, geom_quat, geom_size and
    the bounds MuJoCo derives from them, geom_rbound and geom_aabb). Walls and doors stay put. The XML, the number
    of geoms and every collision pair are the same as without it.

    An OBJECT is the primitives whose ids share the part before "_" (a chair's legs and seat move as one). Per object,
    from 6 uniform numbers u in [0, 1): its centre moves within ROOM_MOVE, it turns by up to ROOM_TURN about its
    centre, its footprint scales by ROOM_SCALE, its height is drawn from its label's range in lab_world.HEIGHTS (the
    plausible range the world's converter keeps, also for a height estimated from the keyframes, which
    lab_world.apply_heights() keeps inside it; ROOM_UNLABELLED_H for an unlabelled block; a measured height stays),
    every z scaling with it; with ROOM_DROP it is not there. A CABLE moves the same, lies in any direction, scales
    its length by ROOM_CABLE_LEN and draws its radius from ROOM_CABLE_R. An object or cable that would come within
    ROOM_CLEAR of the home marker keeps its place.

    The envs draw starts against the varied room with clearance() and pick(): the world's spawn cells keep 0.25 m
    from the literal room, not from a varied one."""

    N_U = 6
    TRIES = ROOM_SPAWN_TRIES

    def __init__(self, world, spec, geom_id):
        """world: the world JSON (load()); spec: spec_from()'s dict; geom_id: geom name -> id in the compiled
        model."""
        from lab_world import HEIGHTS       # jax-free; the converter's label table
        shapes = sim_shapes(world, spec.get("groups"), spec.get("cable_as", "capsule"))
        prims = {p["id"]: p for p in world["primitives"]}
        self.all_gids = np.array([geom_id(s["name"]) for s in shapes], dtype=np.int32)
        self.all_capsule = np.array([s["type"] == "capsule" for s in shapes])
        objs = {}
        for s in shapes:
            if s["group"] not in ROOM_FIXED:
                objs.setdefault(s["name"][len("world_"):].split("_")[0], []).append(s)
        if not objs:
            raise ValueError("room variation: the world's groups have nothing that moves (walls and doors stay)")
        self.names = list(objs)
        cen, h0, hr, cable = [], [], [], []
        gids, gobj, kind, off, z0, yaw0, size0, half = [], [], [], [], [], [], [], []
        for k, (name, ss) in enumerate(objs.items()):
            p = prims[ss[0]["name"][len("world_"):]]
            is_cable = p["group"] == "cable"
            corners = []
            for s in ss:
                c, si = math.cos(s["yaw"]), math.sin(s["yaw"])
                hx, hy = (s["size"][1] + s["size"][0], s["size"][0]) if s["type"] == "capsule" else s["size"][:2]
                corners += [(s["pos"][0] + c * a - si * b, s["pos"][1] + si * a + c * b)
                            for a, b in ((hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy))]
            corners = np.array(corners)
            centre = 0.5 * (corners.min(0) + corners.max(0))
            if is_cable:
                r0 = float(p["size"][0])           # the JSON capsule: radius, length
                top, rng = r0, ROOM_CABLE_R
            else:
                top = max(s["pos"][2] + s["size"][2] for s in ss)
                if (p.get("basis_detail") or {}).get("height") == "measured":
                    rng = (top, top)
                elif p.get("label") in HEIGHTS:
                    rng = HEIGHTS[p["label"]][2]
                elif p.get("label") in (None, "", "unlabelled"):
                    rng = ROOM_UNLABELLED_H
                else:
                    rng = (ROOM_OTHER_H[0] * top, ROOM_OTHER_H[1] * top)
            cen.append(centre)
            h0.append(top)
            hr.append(rng)
            cable.append(is_cable)
            for s in ss:
                gids.append(geom_id(s["name"]))
                gobj.append(k)
                kd = (1 if s["type"] == "capsule" else 2) if is_cable else 0
                kind.append(kd)
                off.append(np.array(s["pos"][:2]) - centre)
                z0.append(s["pos"][2])
                yaw0.append(s["yaw"])
                size0.append(s["size"] if len(s["size"]) == 3 else (*s["size"], 0.0))
                # a cable's half length without its end caps
                half.append(s["size"][1] if kd == 1 else (s["size"][0] - s["size"][1] if kd == 2 else 0.0))
        self.centre = np.array(cen)
        self.h0 = np.array(h0)
        self.h_lo, self.h_hi = (np.array(v) for v in zip(*hr))
        self.cable = np.array(cable)
        self.gids = np.array(gids, dtype=np.int32)
        self.g_obj = np.array(gobj, dtype=np.int32)
        self.kind = np.array(kind, dtype=np.int32)
        self.off = np.array(off)
        self.z0 = np.array(z0)
        self.yaw0 = np.array(yaw0)
        self.size0 = np.array(size0, dtype=float)
        self.half = np.array(half)
        # [objects, geoms]: which geoms make up each object
        self.member = self.g_obj[None, :] == np.arange(len(self.names))[:, None]

    @property
    def n_obj(self):
        return len(self.names)

    def nominal(self):
        """[objects, 6] parameters of the literal room: move x, y, turn, scale, height (a cable: radius), absent."""
        n = self.n_obj
        return np.stack([np.zeros(n), np.zeros(n), np.zeros(n), np.ones(n), self.h0, np.zeros(n)], axis=1)

    def params(self, u, xp=np):
        """[objects, 6] parameters from u [objects, N_U] uniform in [0, 1)."""
        r = ROOM_MOVE * xp.sqrt(u[:, 0])
        a = 2 * math.pi * u[:, 1]
        cable = xp.asarray(self.cable)
        turn = xp.where(cable, ROOM_CABLE_TURN, ROOM_TURN) * (2 * u[:, 2] - 1)
        s = xp.where(cable, ROOM_CABLE_LEN[0] + u[:, 3] * (ROOM_CABLE_LEN[1] - ROOM_CABLE_LEN[0]),
                     ROOM_SCALE[0] + u[:, 3] * (ROOM_SCALE[1] - ROOM_SCALE[0]))
        h = xp.asarray(self.h_lo) + u[:, 4] * xp.asarray(self.h_hi - self.h_lo)
        gone = (u[:, 5] < ROOM_DROP).astype(u.dtype)
        return xp.stack([r * xp.cos(a), r * xp.sin(a), turn, s, h, gone], axis=1)

    def tables(self, prm, xp=np):
        """(pos [G, 3], quat [G, 4], size [G, 3], rbound [G], aabb [G, 6]) for the geoms self.gids, from
        params()."""
        o = self.g_obj
        tx, ty, turn, s, h, gone = (prm[o, i] for i in range(6))
        c, si = xp.cos(turn), xp.sin(turn)
        ox, oy = s * self.off[:, 0], s * self.off[:, 1]
        x = self.centre[o, 0] + tx + c * ox - si * oy
        y = self.centre[o, 1] + ty + si * ox + c * oy
        yaw = self.yaw0 + turn
        kind, s0 = self.kind, self.size0
        f = h / self.h0[o]                  # an object's height factor
        cap = kind == 1
        sx = xp.where(cap, h, xp.where(kind == 2, s * self.half + h, s * s0[:, 0]))
        sy = xp.where(cap, s * self.half, xp.where(kind == 2, h, s * s0[:, 1]))
        sz = xp.where(cap, s0[:, 2], xp.where(kind == 2, h, f * s0[:, 2]))
        z = xp.where(kind > 0, h, f * self.z0) - ROOM_SUNK * gone
        zero = xp.zeros_like(x)
        # a box turned about z (_geom_xml); a lying capsule as MuJoCo compiles fromto: its local z along -(cos, sin)
        r2 = math.sqrt(0.5)
        quat = xp.where(cap[:, None],
                        xp.stack([zero + r2, r2 * xp.sin(yaw), -r2 * xp.cos(yaw), zero], axis=1),
                        xp.stack([xp.cos(yaw / 2), zero, zero, xp.sin(yaw / 2)], axis=1))
        size = xp.stack([sx, sy, sz], axis=1)
        rbound = xp.where(cap, sx + sy, xp.sqrt(sx * sx + sy * sy + sz * sz))
        aabb = xp.stack([zero, zero, zero, sx, xp.where(cap, sx, sy), xp.where(cap, sx + sy, sz)], axis=1)
        return xp.stack([x, y, z], axis=1), quat, size, rbound, aabb

    def draw(self, u, xp=np):
        """tables() of the room drawn from u, with any object that would come within ROOM_CLEAR of the home marker
        left in its place."""
        prm = self.params(u, xp)
        pos, quat, size, _, _ = self.tables(prm, xp)
        d = floor_dist(xp.asarray([ROOM_HOME], dtype=pos.dtype), pos, quat, size, xp.asarray(self.kind == 1), xp)[0]
        near = xp.min(xp.where(xp.asarray(self.member), d[None, :], xp.inf), axis=1) < ROOM_CLEAR
        return self.tables(xp.where(near[:, None], xp.asarray(self.nominal(), dtype=prm.dtype), prm), xp)

    def clearance(self, pts, geom_pos, geom_quat, geom_size, xp=np):
        """[N]: each point's floor-plan distance to the nearest world geom (walls too) of a model's geom tables."""
        g = self.all_gids
        return xp.min(floor_dist(pts, geom_pos[g], geom_quat[g], geom_size[g], xp.asarray(self.all_capsule), xp),
                      axis=1)

    @staticmethod
    def pick(clear, xp=np):
        """The first start that keeps ROOM_CLEAR, or the clearest when none does."""
        ok = clear >= ROOM_CLEAR
        return xp.where(xp.any(ok), xp.argmax(ok), xp.argmax(clear))


def spawn_points(world):
    """The spawn cells' centres [N, 2] (cells known free with the world's clearance to every primitive)."""
    s = world["spawn"]
    pts = [((s["x0"] + ix + 0.5) * s["cell_m"], (s["y0"] + iy + 0.5) * s["cell_m"])
           for ix, a, b in s["intervals"] for iy in range(a, b + 1)]
    return np.array(pts, dtype=np.float64).reshape(-1, 2)


def spawn_cell(world):
    return float(world["spawn"]["cell_m"])


def yaw_quat(yaw):
    """(w, x, y, z) of a turn about +z."""
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


# ---------------------------------------------------------------------------------------------- clearance and routes
def clearance_grid(world, groups=DEFAULT_GROUPS, res=0.025, margin=0.3):
    """(D, x0, y0, res): D[i, j] = the distance (m) from the cell centre (x0 + (i + .5) res, y0 + (j + .5) res) to the
    nearest sim shape's footprint in the groups (cables count as the thin strips they are)."""
    from scipy import ndimage
    shapes = sim_shapes(world, groups)
    corners = []
    for s in shapes:
        c, si = math.cos(s["yaw"]), math.sin(s["yaw"])
        hx, hy = (s["size"][1] + s["size"][0], s["size"][0]) if s["type"] == "capsule" else s["size"][:2]
        for a, b in ((hx, hy), (-hx, hy), (hx, -hy), (-hx, -hy)):
            corners.append((s["pos"][0] + c * a - si * b, s["pos"][1] + si * a + c * b))
    corners = np.array(corners)
    lo = corners.min(0) - margin
    n = np.ceil((corners.max(0) + margin - lo) / res).astype(int)
    cx = lo[0] + (np.arange(n[0]) + 0.5) * res
    cy = lo[1] + (np.arange(n[1]) + 0.5) * res
    X, Y = np.meshgrid(cx, cy, indexing="ij")
    B = np.zeros(X.shape, bool)
    for s in shapes:
        c, si = math.cos(s["yaw"]), math.sin(s["yaw"])
        u = c * (X - s["pos"][0]) + si * (Y - s["pos"][1])
        v = -si * (X - s["pos"][0]) + c * (Y - s["pos"][1])
        if s["type"] == "capsule":
            B |= (np.hypot(np.clip(np.abs(u) - s["size"][1], 0, None), v) <= s["size"][0] + res / 2)
        else:
            B |= (np.abs(u) <= s["size"][0] + res / 2) & (np.abs(v) <= s["size"][1] + res / 2)
    D = ndimage.distance_transform_edt(~B) * res
    return D, float(lo[0]), float(lo[1]), res


def clearance_at(grid, x, y):
    D, x0, y0, res = grid
    i = int(np.clip((x - x0) / res, 0, D.shape[0] - 1))
    j = int(np.clip((y - y0) / res, 0, D.shape[1] - 1))
    return float(D[i, j])


def plan_route(world, goals, groups=DEFAULT_GROUPS, keep_out=0.18, want=0.30, tol=0.04, res=0.025):
    """A polyline [[x, y], ...] through the goals (in order) over free floor: least length, with a penalty for
    passing closer than `want` to a shape; never closer than `keep_out` (the robot's half-width with margin).
    Dijkstra on the clearance grid, simplified to `tol` (corners cut by at most that)."""
    import heapq
    grid = clearance_grid(world, groups, res)
    D, x0, y0, res = grid
    nx, ny = D.shape
    ok = D >= keep_out
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    pen = 1.0 + 6.0 * np.clip(want - D, 0, None) / want

    def cell(p):
        return (int(np.clip((p[0] - x0) / res, 0, nx - 1)), int(np.clip((p[1] - y0) / res, 0, ny - 1)))

    out = []
    for a, b in zip(goals[:-1], goals[1:]):
        s, t = cell(a), cell(b)
        if not ok[s] or not ok[t]:
            raise ValueError(f"route goal {a if not ok[s] else b} is within {keep_out} m of a shape")
        dist = {s: 0.0}
        prev = {}
        pq = [(0.0, s)]
        while pq:
            d, c = heapq.heappop(pq)
            if c == t:
                break
            if d > dist.get(c, math.inf):
                continue
            for di, dj, w in steps:
                q = (c[0] + di, c[1] + dj)
                if not (0 <= q[0] < nx and 0 <= q[1] < ny) or not ok[q]:
                    continue
                nd = d + w * res * 0.5 * (pen[c] + pen[q])
                if nd < dist.get(q, math.inf):
                    dist[q] = nd
                    prev[q] = c
                    heapq.heappush(pq, (nd, q))
        if t not in dist:
            raise ValueError(f"no route from {a} to {b} with {keep_out} m clearance")
        path = [t]
        while path[-1] != s:
            path.append(prev[path[-1]])
        pts = [(x0 + (i + 0.5) * res, y0 + (j + 0.5) * res) for i, j in reversed(path)]
        pts[0], pts[-1] = tuple(a), tuple(b)
        out.extend(pts if not out else pts[1:])
    return _rdp(np.array(out), tol)


def _rdp(pl, tol):
    keep = np.zeros(len(pl), bool)
    keep[[0, -1]] = True
    stack = [(0, len(pl) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        d = pl[j] - pl[i]
        n = max(math.hypot(*d), 1e-12)
        q = pl[i + 1:j] - pl[i]
        dist = np.abs(q[:, 0] * d[1] - q[:, 1] * d[0]) / n
        k = int(np.argmax(dist))
        if dist[k] > tol:
            keep[i + 1 + k] = True
            stack += [(i, i + 1 + k), (i + 1 + k, j)]
    return pl[keep]


def lab_route(world, groups=DEFAULT_GROUPS):
    """The referee's lab_route: the home marker -> the spawn cell nearest the room's centre (across the room) ->
    the doorway's centre -> 1 m into the hallway, through free floor (plan_route)."""
    home = (0.0, 0.0)
    rc = np.array(world["room"]["center"])
    sp = spawn_points(world)
    mid = tuple(sp[np.argmin(np.hypot(*(sp - rc).T))])
    dw = world["doorways"][0]
    door = tuple(dw["center"])
    side = dw["side"]
    out = {"south": (1, 0), "north": (-1, 0), "east": (0, 1), "west": (0, -1)}[side]
    beyond = (door[0] + out[0], door[1] + out[1])
    return plan_route(world, [home, mid, door, beyond], groups)
