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
    priority's friction; at equal priority it would be the element-wise max). Floor zones are not used: one plane.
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
                t, size = "box", (r, length / 2 + r, r)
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


def spec_from(world=None, groups=None, spawn=False, cable_as="capsule"):
    """The one dict both envs and the trainer's config carry; None when no world."""
    if not world:
        return None
    return dict(world=str(world), groups=list(parse_groups(groups)), spawn=bool(spawn), cable_as=str(cable_as))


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
