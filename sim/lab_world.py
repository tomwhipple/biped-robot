"""A simulated lab world for the biped, built from the rover's saved map (#419).

    .venv/bin/python sim/lab_world.py build --map ~/rover-data/map-archive/rover/map-20261212-210117 \
        --also ~/rover-data/map-archive/rover/map-20261210-205944 --out sim/worlds/lab_2026_12.json
    .venv/bin/python sim/lab_world.py plot   --world sim/worlds/lab_2026_12.json --out docs/img/lab_world_2026_12_top.png
    .venv/bin/python sim/lab_world.py mjcf   --world sim/worlds/lab_2026_12.json --out build/lab_world/lab_2026_12.xml
    .venv/bin/python sim/lab_world.py render --world sim/worlds/lab_2026_12.json --out docs/img/lab_world_2026_12_view.png
    .venv/bin/python sim/lab_world.py check  --world sim/worlds/lab_2026_12.json
    .venv/bin/python sim/lab_world.py heights --world sim/worlds/lab_2026_12.json \
        --heights sim/worlds/lab_2026_12_heights.json --out sim/worlds/lab_2026_12.json

`build` reads a map archive directory of the rover (rover-bot's map archive: `map.json`, `snap-NNNN.json` with the
labelled objects, stations and trails, `snap-NNNN.npz` with the `occupancy` and `stuck` layers; or, with `--tiles`,
a saved revision's `tiles.rvmap` / `stuck.rvmap`) and writes a WORLD DESCRIPTION: a JSON file of static shapes on a
floor. It reads numbers only, never a picture. The record is docs/design-v6/2026-12-18-lab-world.md.
`render` runs on the CPU (Mesa llvmpipe EGL, docs/assembly.md), never on the GPU.

THE WORLD DESCRIPTION (schema "biped-lab-world/1")
===================================================
One JSON object. Units: metres, radians. Every coordinate is in the rover map's frame:

    frame       origin = the map's origin, the HOME marker (the yellow tape triangle on the lab floor, its centroid; the
                rover is set on it to begin a map); +x = south (along the triangle's centre line, toward its point),
                +y = east, +z = up (right-handed). A yaw is about +z, from +x toward +y. MuJoCo uses this frame as is.

Top-level keys:

    schema          "biped-lab-world/1"
    name            the world's name (the output file's stem)
    built           {"date": "YYYY-MM-DD", "by": "sim/lab_world.py build", "args": [...]}
    frame           {"origin", "x", "y", "z", "units", "yaw"}: the text above
    sources         [{"map_id", "snap", "role": "room"|"hallway shape", "time_utc", "began_at_home", "home_evidence",
                      "labeller", "layers"}]
    home_marker     {"centroid": [0, 0], "point": [0.173, 0], "side_m": 0.30, "polygon": [[x, y] x 3]}
    room            {"yaw", "center": [x, y], "size": [along x', along y'] (inner faces), "corners": [[x, y] x 4],
                     "basis", "fit": {...}}: the room's free floor as one rectangle (x', y' = the room's own axes)
    doorways        [{"name", "center": [x, y], "width_m", "axis_yaw", "side", "basis", "measured_width_m", "notes"}]
    hallway         {"width_m", "length_m", "side", "lateral_offset_m", "measured_width_m", "measured_length_m",
                     "stub"} or null: the assumed corridor beyond the doorway (its walls are primitives labelled
                     "hallway wall (...)"); "stub": true when no hallway map was given and a 1 m stub closes the door
    floor_zones     [{"name", "polygon": [[x, y], ...] (counter-clockwise), "surface", "friction": {"slide": [lo, hi],
                      "basis": "assumed", "notes"}, "basis"}]: floor materials. NO friction here is measured; the ranges
                     are priors for randomisation.
    primitives      [PRIMITIVE]: the static collision shapes (below)
    optional_hazards [PRIMITIVE + "placement"]: things that exist but whose place is not known; not in the fixed world
    spawn           {"cell_m", "x0", "y0", "clearance_m", "intervals": [[ix, iy0, iy1], ...], "count", "area_m2",
                     "basis"}: cells KNOWN FREE (the map's free cells and the rover's driven path) inside the room with
                     at least `clearance_m` to every primitive whose bottom is below the biped's height. A cell
                     (ix, iy) covers x in [(x0 + ix) * cell_m, (x0 + ix + 1) * cell_m) and likewise y; an interval
                     [ix, iy0, iy1] is the cells ix, iy0..iy1 inclusive. `spawn_points()` decodes it.
    rover_path      {"half_width_m", "polylines": [[[x, y], ...]], "stations": [[x, y], ...]}: where the rover drove
                     (its trails, as recorded in the map's frame) and its keyframe stations
    grid            {"cell_m", "x0", "y0", "shape": [nx, ny], "encoding": "zlib+base64 uint8 [nx, ny] C order",
                     "classes": {"0": "unknown", "1": "free", "2": "occupied", "3": "firmly occupied"}, "data"}:
                     the room map's cells, classed (log-odds <= -8 free, >= 8 occupied, >= 24 firmly), for the plot
    excluded        [{"source", "label", "pos": [x, y], "reason"}]: map objects and occupied components left out
    registration    the second map against the first: best rigid shift and turn, scores, the decision
    stats           counts and areas

PRIMITIVE:

    {"id": "ws1" (walls w<side><n>, furniture f<n>[_leg<k>|_seat|_top|_base], clutter c<n>, cables k<n>), "kind": "box"|"cylinder"|"capsule",
     "pos": [x, y, z]        the shape's centre,
     "size": box [lx, ly, lz] FULL extents along its own x, y, z; cylinder [radius, length] (upright, along z);
             capsule [radius, length between the end caps' centres] (lying flat, along its yaw),
     "yaw": rad, "height": the top above the floor (m), "bottom": its lowest point above the floor (m),
     "label": what it is, "group": "wall"|"door"|"furniture"|"clutter"|"cable"|"hazard",
     "basis": "measured"|"labelled"|"assumed"   what decides its PLACE: occupied map cells / a labelled map object /
                                                 a document or a rule,
     "basis_detail": {"place", "footprint", "height"} each measured|labelled|assumed; a height may also be
                     "estimated": from the rover's keyframes by a local vision model and the camera's geometry
                     (`heights`, apply_heights(); how, in "source": {"height_estimate": {...}}),
     "confidence": 0..1,
     "source": {"cells": n, "component": k, "objects": [ids], "map": map_id, "notes": "..."}}

Extraction (the rules, with their numbers, are in the record):
  * walls: each side of the room sits at a percentile of the outermost free cell reachable from home, per 5 cm of
    its length; free floor beyond a side, big enough, is a step of the outline (an alcove). Walls are 1.0 m tall and
    5 cm thick, in pieces up to 1.0 m, `measured` where occupied cells lie along them, `assumed` where the map is
    unknown (a closed room: an open side lets a simulated robot walk off). The doorway is where the reachable free
    floor crosses a side (the side and place of the documented door); beyond it an assumed hallway, closed.
  * furniture and clutter: connected occupied cells inside the room -> oriented rectangles, matched to labelled
    objects within 0.4 m for a label and a height from HEIGHTS (the vision model's own height only when it falls in
    the table's range); unmatched: a 0.3 m box (footprint measured, height assumed).
  * cables: labelled cables -> thin capsules on the floor.
  * the rover drove there: no shape lower than the rover may cover its path (buffered by its half-width); a shape
    that does is shrunk, or dropped.
"""
from __future__ import annotations

import argparse
import base64
import datetime
import json
import math
import os
import pathlib
import re
import struct
import sys
import zlib

import numpy as np

SCHEMA = "biped-lab-world/1"
CELL = 0.05
OCC, FIRM, FREE = 8, 24, -8          # log-odds thresholds of rover-bot docs/slam.md (planner, firmly, free)

# the rover and the biped
ROVER_HALF_W = 0.12                   # the rover's half-width, for its driven path
ROVER_TOP = 0.30                      # the rover is ~0.26 m tall: anything whose bottom is above this let it pass under
BIPED_TOP = 0.61                      # the biped's height: shapes whose bottom is above it do not limit the spawn set
BIPED_FOOT = (0.130, 0.084)
SPAWN_CLEARANCE = 0.25

# walls
WALL_H, WALL_T = 1.0, 0.05
WALL_PIECE = 1.0                      # a stretch this long with no occupied cells along it is an assumed piece
WALL_BAND = (-0.15, 0.30)             # occupied cells this far inside / outside the inner face support a wall
WALL_SUPPORT = 0.30                   # share of a piece's length with support -> measured

# the doorway (rover-bot docs/2026-12-10-doorway.md): free gap 0.45 m in the map, physical opening about 0.8 m;
# threshold plane near x 2.97, y -1.0..-1.75 in that day's map; the carpet seam 0.4-0.5 m beyond the jamb line
DOOR_HINT = dict(side="south", lateral=-1.4, tol=0.8)  # in the wall across +x, y -1.0..-1.75 in that day's map
DOOR_WIDTH = (0.45, 0.80)
ROOM_Q = 75                           # a wall stands where the free floor ends along at least a quarter of its side
ALCOVE_W, ALCOVE_D = 0.50, 0.20       # free floor beyond a wall this wide and deep moves the wall out there
HALL_WIDTH = (0.9, 1.5)               # a hallway is at least 0.9 m wide; the camera draws its floor in strips
HALL_LENGTH = (1.0, 6.0)
PATH_PUSH_MAX = 0.35                  # the rover's path further beyond a wall than this is drift, not floor
SEAM_BEYOND = 0.45
LEAF = dict(length=0.80, thickness=0.04, height=1.0)
FAN_R, FAN_H = 0.11, 0.90

# the home marker (rover-bot docs/2026-12-09-home-marker.md): outline triangle, side 0.30 m, point toward +x
HOME_SIDE = 0.30

# furniture
MATCH_R = 0.4
MIN_CELLS = 3
SPLIT_FILL, SPLIT_AREA = 0.40, 0.15
CONF_MATCH = 0.5
CONF_ALONE, KF_ALONE = 0.9, 5
CAP_LAB, CAP_ALL = 40, 60

# label -> (template, default height, plausible height range, footprint side range).
# Templates: block (a solid box), drum (an upright cylinder), chair (4 legs + a seat slab), office_chair (a low base
# disc + a seat slab), table (4 legs 0.72 + a top), tripod (3 legs), rack (4 posts), pole (a thin cylinder).
HEIGHTS = {
    "cardboard box": ("block", 0.30, (0.10, 0.60), (0.15, 0.60)),
    "box": ("block", 0.30, (0.10, 0.60), (0.15, 0.60)),
    "plastic container": ("block", 0.30, (0.10, 0.50), (0.15, 0.60)),
    "plastic bin": ("block", 0.35, (0.15, 0.60), (0.20, 0.60)),
    "black bin": ("drum", 0.35, (0.20, 0.60), (0.20, 0.45)),
    "bin": ("drum", 0.35, (0.20, 0.60), (0.20, 0.45)),
    "trash bin": ("drum", 0.35, (0.20, 0.60), (0.20, 0.45)),
    "laundry basket": ("block", 0.35, (0.20, 0.60), (0.35, 0.70)),
    "bag": ("block", 0.35, (0.15, 0.60), (0.20, 0.50)),
    "paper bag": ("block", 0.35, (0.15, 0.60), (0.15, 0.45)),
    "backpack": ("block", 0.40, (0.20, 0.60), (0.20, 0.45)),
    "chair": ("chair", 0.45, (0.40, 0.50), (0.38, 0.50)),
    "office chair": ("office_chair", 0.45, (0.40, 0.55), (0.50, 0.70)),
    "stool": ("drum", 0.25, (0.15, 0.70), (0.25, 0.45)),
    "desk": ("table", 0.72, (0.65, 0.80), (0.50, 1.60)),
    "table": ("table", 0.72, (0.40, 0.80), (0.40, 1.60)),
    "filing cabinet": ("block", 0.70, (0.50, 1.40), (0.30, 0.60)),
    "cabinet": ("block", 0.80, (0.40, 1.20), (0.30, 0.90)),
    "wooden cabinet": ("block", 0.80, (0.40, 1.20), (0.30, 0.90)),
    "plant pot": ("drum", 0.30, (0.10, 0.60), (0.15, 0.40)),
    "fan": ("drum", FAN_H, (0.40, 1.20), (0.22, 0.35)),
    "tripod": ("tripod", 1.20, (0.40, 1.80), (0.40, 0.90)),
    "wire rack": ("rack", 0.90, (0.30, 1.80), (0.30, 0.90)),
    "appliance": ("block", 0.45, (0.20, 1.00), (0.20, 0.60)),
    "fire extinguisher": ("drum", 0.45, (0.30, 0.70), (0.12, 0.20)),
    "metal pole": ("pole", 1.00, (0.40, 2.00), (0.02, 0.05)),
    "board": ("block", 0.50, (0.10, 1.00), (0.02, 0.60)),
    "wooden board": ("block", 0.50, (0.10, 1.00), (0.02, 0.60)),
    "checkerboard": ("block", 0.50, (0.10, 1.00), (0.02, 0.60)),
    "wooden block": ("block", 0.10, (0.03, 0.30), (0.05, 0.30)),
    "speaker": ("block", 0.25, (0.10, 0.50), (0.10, 0.35)),
}
CABLE_LABELS = {"cable", "cables", "wire", "cord", "power cord"}
CABLE_R = 0.0035
CABLE_LEN = (0.15, 1.0)
EXCLUDE = {
    "book": "a book: flat on the floor or on a shelf, below the scale of this world",
    "tag": "a paper fiducial tag",
    "adapter": "a small plug adapter",
    "power outlet": "on the wall",
    "envelope": "paper",
    "stack of papers": "paper",
    "laptop": "on a desk, above the floor",
    "monitor": "on a desk, above the floor",
    "cushion": "on a chair",
    "blue mat": "a flat mat",
    "mat": "a flat mat",
    "door": "the door leaf is placed from the doorway record instead",
    "dog": "the dog moves",
    "cat": "a pet moves",
    "person": "a person moves",
    "people": "people move",
    "man": "a person moves",
    "woman": "a person moves",
    "child": "a person moves",
}


# ======================================================================================================== readers
class Grid:
    """An int8 log-odds grid indexed [ix, iy]: cell (ix, iy) covers x in [(x0 + ix) * cell, (x0 + ix + 1) * cell)."""

    def __init__(self, v, x0, y0, cell=CELL):
        self.v = np.asarray(v)
        self.x0, self.y0, self.cell = int(x0), int(y0), float(cell)

    @property
    def shape(self):
        return self.v.shape

    def centers(self):
        ix, iy = np.meshgrid(np.arange(self.v.shape[0]), np.arange(self.v.shape[1]), indexing="ij")
        return (self.x0 + ix + 0.5) * self.cell, (self.y0 + iy + 0.5) * self.cell

    def index(self, x, y):
        ix = np.floor(np.asarray(x) / self.cell).astype(int) - self.x0
        iy = np.floor(np.asarray(y) / self.cell).astype(int) - self.y0
        return ix, iy

    def inside(self, ix, iy):
        return (ix >= 0) & (ix < self.v.shape[0]) & (iy >= 0) & (iy < self.v.shape[1])


RV_MAGIC, RV_END = b"RVMAP\0\0\1", b"RVEND\0\0\0"
RV_HEAD, RV_FOOT = 32, 12


def load_rvmap(path, dtype=np.int8):
    """Tiles of a saved map file (rover-bot pi/slam/map_store.hpp, version 1, little-endian):
    header 32 bytes (magic "RVMAP\\0\\0\\1", u32 version 1, f32 cell_m, u32 tile_side, u32 tile_count, u64 revision),
    tile_count records (i32 tx, i32 ty, u64 revision, side*side cells row-major y then x, u32 crc32 of the record's
    preceding bytes), footer 12 bytes ("RVEND\\0\\0\\0", u32 crc32 of the header).
    Returns ({(tx, ty): array [side(y), side(x)]}, cell_m, side, skipped). A record whose CRC is wrong is skipped
    and counted, as the rover's loader does; a wrong magic, version, size or footer refuses the file (ValueError)."""
    b = pathlib.Path(path).read_bytes()
    if len(b) < RV_HEAD + RV_FOOT or b[:8] != RV_MAGIC:
        raise ValueError("%s: not a saved map" % path)
    version, cell, side, count, _rev = struct.unpack_from("<IfIIQ", b, 8)
    if version != 1:
        raise ValueError("%s: version %d" % (path, version))
    rec = 16 + side * side + 4
    if len(b) != RV_HEAD + count * rec + RV_FOOT:
        raise ValueError("%s: %d bytes, the header promises %d" % (path, len(b), RV_HEAD + count * rec + RV_FOOT))
    foot = RV_HEAD + count * rec
    if b[foot:foot + 8] != RV_END or struct.unpack_from("<I", b, foot + 8)[0] != zlib.crc32(b[:RV_HEAD]):
        raise ValueError("%s: footer is not the header's" % path)
    tiles, skipped = {}, 0
    for k in range(count):
        o = RV_HEAD + k * rec
        if struct.unpack_from("<I", b, o + rec - 4)[0] != zlib.crc32(b[o:o + rec - 4]):
            skipped += 1
            continue
        tx, ty = struct.unpack_from("<ii", b, o)
        if (tx, ty) in tiles:
            skipped += 1
            continue
        tiles[(tx, ty)] = np.frombuffer(b, dtype=dtype, count=side * side, offset=o + 16).reshape(side, side).copy()
    return tiles, float(cell), int(side), skipped


def tiles_to_grid(tiles, side, cell=CELL, dtype=np.int8):
    """One Grid [ix, iy] from {(tx, ty): tile [y, x]}; cells no tile covers are 0 (unknown)."""
    if not tiles:
        return Grid(np.zeros((0, 0), dtype), 0, 0, cell)
    txs = [t[0] for t in tiles]
    tys = [t[1] for t in tiles]
    tx0, ty0 = min(txs), min(tys)
    v = np.zeros(((max(txs) - tx0 + 1) * side, (max(tys) - ty0 + 1) * side), dtype)
    for (tx, ty), t in tiles.items():
        v[(tx - tx0) * side:(tx - tx0 + 1) * side, (ty - ty0) * side:(ty - ty0 + 1) * side] = t.T
    return Grid(v, tx0 * side, ty0 * side, cell)


def _layer(npz, meta, name):
    if name not in npz.files or name not in meta.get("layers", {}):
        return None
    L = meta["layers"][name]
    a = np.asarray(npz[name])
    if list(a.shape) != list(L["shape"]):
        raise ValueError("layer %s: shape %s, the snapshot says %s" % (name, a.shape, L["shape"]))
    return Grid(a.T, L["x0"], L["y0"], meta.get("cell_m", CELL))      # stored [y, x]


def snapshots(map_dir):
    """[(n, path of snap-NNNN.json)] in number order."""
    out = []
    for p in pathlib.Path(map_dir).glob("snap-*.json"):
        m = re.match(r"snap-(\d+)\.json$", p.name)
        if m:
            out.append((int(m.group(1)), p))
    return sorted(out)


def load_archive(map_dir, snap=None, tiles_dir=None):
    """A map archive directory's snapshot: {"meta", "snap", "map", "occ": Grid, "stuck": Grid|None}. Default: the
    snapshot with the highest map revision. tiles_dir: read the occupancy (and stuck) layer from that saved
    revision's tiles.rvmap / stuck.rvmap instead of the snapshot's npz."""
    map_dir = pathlib.Path(map_dir)
    snaps = snapshots(map_dir)
    if not snaps:
        raise ValueError("%s: no snap-NNNN.json" % map_dir)
    metas = {n: json.loads(p.read_text()) for n, p in snaps}
    if snap is None:
        snap = max(metas, key=lambda n: (metas[n].get("revision", 0), n))
    meta = metas[snap]
    mj = map_dir / "map.json"
    mapinfo = json.loads(mj.read_text()) if mj.exists() else {}
    if tiles_dir:
        tiles, cell, side, _ = load_rvmap(pathlib.Path(tiles_dir) / "tiles.rvmap")
        occ = tiles_to_grid(tiles, side, cell)
        sp = pathlib.Path(tiles_dir) / "stuck.rvmap"
        stuck = None
        if sp.exists():
            st, cell2, side2, _ = load_rvmap(sp, np.uint8)
            stuck = tiles_to_grid(st, side2, cell2, np.uint8)
    else:
        with np.load(map_dir / ("snap-%04d.npz" % snap)) as z:
            occ = _layer(z, meta, "occupancy")
            stuck = _layer(z, meta, "stuck")
        if occ is None:
            raise ValueError("%s snap %d: no occupancy layer" % (map_dir, snap))
    trails = archive_trails(map_dir, metas, meta.get("time_ns", 0))
    return dict(meta=meta, snap=snap, map=mapinfo, occ=occ, stuck=stuck, trails=trails, dir=str(map_dir))


def archive_trails(map_dir, metas, until_ns):
    """The rover's driven paths: every snapshot's trail up to until_ns, one per run (the longest copy of each)."""
    runs = {}
    for n, m in metas.items():
        t = m.get("trail") or {}
        if not t.get("x_mm") or m.get("time_ns", 0) > until_ns:
            continue
        key = t.get("first_stamp_ns")
        pts = np.c_[np.asarray(t["x_mm"], float), np.asarray(t["y_mm"], float)] / 1000.0
        if key not in runs or len(pts) > len(runs[key]):
            runs[key] = pts
    return [runs[k] for k in sorted(runs, key=lambda k: k or 0)]


# ======================================================================================================== geometry
def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def simplify(pl, tol):
    """Douglas-Peucker: the polyline's vertices that keep every dropped point within tol of it."""
    pl = np.asarray(pl, float)
    if len(pl) < 3:
        return pl
    keep = np.zeros(len(pl), bool)
    keep[[0, -1]] = True
    stack = [(0, len(pl) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pl[i], pl[j]
        d = b - a
        n = np.hypot(*d)
        q = pl[i + 1:j] - a
        dist = np.abs(q[:, 0] * d[1] - q[:, 1] * d[0]) / n if n > 1e-12 else np.hypot(q[:, 0], q[:, 1])
        k = int(np.argmax(dist))
        if dist[k] > tol:
            keep[i + 1 + k] = True
            stack += [(i, i + 1 + k), (i + 1 + k, j)]
    return pl[keep]


def densify(polylines, step=0.025):
    out = []
    for pl in polylines:
        pl = np.asarray(pl, float)
        if len(pl) == 1:
            out.append(pl)
        for a, b in zip(pl[:-1], pl[1:]):
            n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
            out.append(a + (b - a) * np.linspace(0, 1, n, endpoint=False)[:, None])
        if len(pl) > 1:
            out.append(pl[-1:])
    return np.concatenate(out) if out else np.zeros((0, 2))


def footprint_dist(p, P):
    """Distance from points P [N, 2] to a primitive's footprint on the floor (0 inside)."""
    P = np.atleast_2d(np.asarray(P, float))
    c = np.asarray(p["pos"][:2], float)
    if p["kind"] == "box":
        R = rot(p["yaw"])
        L = (P - c) @ R                                  # local coordinates
        d = np.maximum(np.abs(L) - np.array(p["size"][:2]) / 2, 0)
        return np.hypot(d[:, 0], d[:, 1])
    if p["kind"] == "cylinder":
        return np.maximum(np.linalg.norm(P - c, axis=1) - p["size"][0], 0)
    if p["kind"] == "capsule":
        r, ln = p["size"]
        a = c - 0.5 * ln * np.array([math.cos(p["yaw"]), math.sin(p["yaw"])])
        b = c + 0.5 * ln * np.array([math.cos(p["yaw"]), math.sin(p["yaw"])])
        ab = b - a
        t = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
        return np.maximum(np.linalg.norm(P - (a + t[:, None] * ab), axis=1) - r, 0)
    raise ValueError(p["kind"])


def footprint_polygon(p, n=24):
    c = np.asarray(p["pos"][:2], float)
    if p["kind"] == "box":
        hx, hy = p["size"][0] / 2, p["size"][1] / 2
        q = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
        return c + q @ rot(p["yaw"]).T
    if p["kind"] == "cylinder":
        a = np.linspace(0, 2 * math.pi, n, endpoint=False)
        return c + p["size"][0] * np.c_[np.cos(a), np.sin(a)]
    r, ln = p["size"]
    a = np.linspace(-math.pi / 2, math.pi / 2, n // 2)
    half = np.r_[np.c_[ln / 2 + r * np.cos(a), r * np.sin(a)], np.c_[-ln / 2 - r * np.cos(a), -r * np.sin(a)]]
    return c + half @ rot(p["yaw"]).T


def raster_blocked(prims, x0, y0, nx, ny, res, below=BIPED_TOP):
    """A bool raster [nx, ny] (cell (i, j) centred at x0 + (i + 0.5) res, y0 + (j + 0.5) res) of the footprints of the
    primitives whose bottom is below `below`."""
    B = np.zeros((nx, ny), bool)
    for p in prims:
        if p["bottom"] >= below:
            continue
        poly = footprint_polygon(p)
        lo = np.floor((poly.min(0) - [x0, y0]) / res).astype(int) - 1
        hi = np.ceil((poly.max(0) - [x0, y0]) / res).astype(int) + 1
        lo = np.maximum(lo, 0)
        hi = np.minimum(hi, [nx, ny])
        if (hi <= lo).any():
            continue
        I, J = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]), indexing="ij")
        P = np.c_[(x0 + (I.ravel() + 0.5) * res), (y0 + (J.ravel() + 0.5) * res)]
        hit = footprint_dist(p, P) <= res * 0.5
        B[I.ravel()[hit], J.ravel()[hit]] = True
    return B


# ======================================================================================================== the room
class Room:
    """A rectangle turned by yaw: u = x cos + y sin, v = -x sin + y cos; u in [u0, u1], v in [v0, v1]."""

    SIDES = ("south", "north", "east", "west")         # u1, u0, v1, v0 (+x south, +y east at yaw 0)

    def __init__(self, yaw, u0, u1, v0, v1):
        self.yaw, self.u0, self.u1, self.v0, self.v1 = float(yaw), float(u0), float(u1), float(v0), float(v1)
        self.ext = {s: [] for s in self.SIDES}            # side -> [(lat a, lat b, offset > 0)]: the stepped outline

    def uv(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = np.asarray(x, float), np.asarray(y, float)
        return x * c + y * s, -x * s + y * c

    def xy(self, u, v):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u, v = np.asarray(u, float), np.asarray(v, float)
        return u * c - v * s, u * s + v * c

    def contains(self, x, y, margin=0.0, base_only=False):
        """Inside the rectangle shrunk by margin, or inside one of the outline's steps (shrunk on its own sides)."""
        u, v = self.uv(x, y)
        inside = (u >= self.u0 + margin) & (u <= self.u1 - margin) & (v >= self.v0 + margin) & (v <= self.v1 - margin)
        if base_only:
            return inside
        for side, runs in self.ext.items():
            face, ax, sgn, _ = self.side_frame(side)
            d = ((u if ax == "u" else v) - face) * sgn
            lat = v if ax == "u" else u
            for a, b, off in runs:
                inside = inside | ((d >= -1e-9) & (d <= off - margin) & (lat >= a + margin) & (lat <= b - margin))
        return inside

    def extension_rects(self):
        """[(side, polygon [[x, y] x 4])] of the outline's steps."""
        out = []
        for side, runs in self.ext.items():
            face, ax, sgn, _ = self.side_frame(side)
            for a, b, off in runs:
                q = [(face, a), (face + sgn * off, a), (face + sgn * off, b), (face, b)]
                out.append((side, [list(map(float, self.xy(*(p if ax == "u" else p[::-1])))) for p in q]))
        return out

    def outside(self, x, y):
        """{side: how far beyond that side's inner face (negative inside)}."""
        u, v = self.uv(x, y)
        return {"south": u - self.u1, "north": self.u0 - u, "east": v - self.v1, "west": self.v0 - v}

    def corners(self):
        return [list(map(float, self.xy(u, v))) for u, v in
                ((self.u0, self.v0), (self.u1, self.v0), (self.u1, self.v1), (self.u0, self.v1))]

    def side_frame(self, side):
        """(the inner face's coordinate, the axis across it 'u'|'v', outward sign, lateral range)."""
        return {"south": (self.u1, "u", 1, (self.v0, self.v1)), "north": (self.u0, "u", -1, (self.v0, self.v1)),
                "east": (self.v1, "v", 1, (self.u0, self.u1)), "west": (self.v0, "v", -1, (self.u0, self.u1))}[side]

    def to_dict(self, basis, fit):
        cu, cv = (self.u0 + self.u1) / 2, (self.v0 + self.v1) / 2
        return {"yaw": round(self.yaw, 4), "center": [round(float(a), 3) for a in self.xy(cu, cv)],
                "size": [round(self.u1 - self.u0, 3), round(self.v1 - self.v0, 3)],
                "corners": [[round(a, 3) for a in c] for c in self.corners()],
                "steps": [{"side": s, "lateral": [round(a, 3), round(b, 3)], "offset_m": round(o, 3)}
                          for s, runs in self.ext.items() for a, b, o in runs],
                "basis": basis, "fit": fit}


def reachable_free(g, driven, home=(0.0, 0.0)):
    """Free cells (log-odds <= -8, or on the rover's driven path) 4-connected to the home cell."""
    from scipy import ndimage
    free = (g.v <= FREE) | driven
    lab, _ = ndimage.label(free)
    hx, hy = g.index(home[0], home[1])
    if not g.inside(hx, hy) or lab[hx, hy] == 0:
        # home not on a free cell: the largest component next to it
        win = lab[max(hx - 3, 0):hx + 4, max(hy - 3, 0):hy + 4]
        ids = win[win > 0]
        if len(ids) == 0:
            raise ValueError("no free cell near home")
        k = np.bincount(ids).argmax()
    else:
        k = lab[hx, hy]
    return lab == k


def fit_room(g, mask, q=ROOM_Q, max_deg=0.0, step_deg=0.5, near=0.1):
    """The room's rectangle: each wall stands where the free floor in mask ends along at least (100 - q) % of that
    side: the q-th percentile, over the side's 5 cm lateral bins, of the outermost free cell in each bin. A narrow
    lobe (a doorway) or a deep reach under furniture does not move it; a side lined with furniture does not pull it
    in. With max_deg > 0 the yaw is searched too, and the one whose walls are straightest (most bins within `near` of
    their wall) wins; the straightness at every yaw is in the fit record."""
    X, Y = g.centers()
    X, Y = X[mask], Y[mask]
    tried = []
    for deg in np.arange(-max_deg, max_deg + 1e-9, step_deg) if max_deg > 0 else [0.0]:
        th = math.radians(deg)
        u = X * math.cos(th) + Y * math.sin(th)
        v = -X * math.sin(th) + Y * math.cos(th)
        u0, u1, v0, v1 = np.percentile(u, 1), np.percentile(u, 99), np.percentile(v, 1), np.percentile(v, 99)
        straight = 0
        for _ in range(4):
            straight = 0
            res = {}
            for side, sg in (("south", 1), ("north", -1), ("east", 1), ("west", -1)):
                if side in ("south", "north"):
                    sel = (v >= v0) & (v <= v1)
                    lat, ac = v[sel], u[sel]
                else:
                    sel = (u >= u0) & (u <= u1)
                    lat, ac = u[sel], v[sel]
                bins = np.floor(lat / g.cell).astype(int)
                order = np.argsort(bins)
                bs, vals = bins[order], sg * ac[order]
                starts = np.r_[0, np.nonzero(np.diff(bs))[0] + 1]
                prof = np.maximum.reduceat(vals, starts)
                wall = float(np.percentile(prof, q))
                straight += int((np.abs(prof - wall) <= near).sum())
                res[side] = sg * (wall + g.cell / 2)
            u1, u0, v1, v0 = res["south"], res["north"], res["east"], res["west"]
        tried.append((straight, deg, u0, u1, v0, v1))
    best = max(tried, key=lambda t: (t[0], -abs(t[1])))
    straight, deg, u0, u1, v0, v1 = best
    room = Room(math.radians(deg), u0, u1, v0, v1)
    inside = int(room.contains(X, Y, base_only=True).sum())
    fit = dict(rule="each wall at the %d-th percentile of the free floor's outermost cell per 5 cm along its side" % q,
               q=q, yaw_deg=float(deg), straightness=int(straight), free_inside=inside, free_total=int(mask.sum()))
    if len(tried) > 1:
        fit["straightness_by_yaw_deg"] = {"%.1f" % t[1]: t[0] for t in tried}
    return room, fit


def find_doorways(g, reach, room, hint=None):
    """Reachable free floor beyond the room's sides, as pockets {side, depth, cross (lateral lo, hi), cells, center,
    mask, profile}. Returns (the doorway, the other pockets): the doorway is the pocket on hint["side"] whose crossing
    is nearest hint["lateral"] (within hint["tol"]); with no hint, the deepest pocket."""
    from scipy import ndimage
    X, Y = g.centers()
    out_d = room.outside(X, Y)
    beyond = np.max(np.stack([out_d[s] for s in Room.SIDES]), 0)
    pocket = reach & (beyond > g.cell * 0.5)
    lab, n = ndimage.label(pocket, structure=np.ones((3, 3)))
    found = []
    for k in range(1, n + 1):
        m = lab == k
        ds = {s: out_d[s][m] for s in Room.SIDES}
        side = max(Room.SIDES, key=lambda s: (ds[s] > 0).sum())
        dist = ds[side]
        face, ax, sgn, (lo, hi) = room.side_frame(side)
        u, v = room.uv(X[m], Y[m])
        lat = v if ax == "u" else u
        band = (dist > 0) & (dist <= 0.15 + 1e-9)
        cross = None
        prof = {}
        for b_, d_ in zip(np.floor(lat / g.cell).astype(int), dist):
            prof[b_] = max(prof.get(b_, 0.0), float(d_))
        if band.any():
            bins = np.unique(np.floor(lat[band] / g.cell).astype(int))
            runs = np.split(bins, np.where(np.diff(bins) > 1)[0] + 1)
            r = max(runs, key=len)
            cross = (float(r[0] * g.cell), float((r[-1] + 1) * g.cell))
        cx, cy = X[m].mean(), Y[m].mean()
        if cross is not None:
            mid = (cross[0] + cross[1]) / 2
            cx, cy = room.xy(face, mid) if ax == "u" else room.xy(mid, face)
        found.append(dict(side=side, depth=float(dist.max()), cross=cross, cells=int(m.sum()),
                          center=(float(cx), float(cy)), mask=m, profile=prof))
    cand = [f for f in found if f["cross"] is not None and f["depth"] >= 0.15 and f["cross"][1] - f["cross"][0] >= 0.25]
    door = None
    if cand and hint is not None:
        near = [f for f in cand if f["side"] == hint["side"] and
                abs((f["cross"][0] + f["cross"][1]) / 2 - hint["lateral"]) <= hint["tol"]]
        if near:
            door = min(near, key=lambda f: abs((f["cross"][0] + f["cross"][1]) / 2 - hint["lateral"]))
    elif cand:
        door = max(cand, key=lambda f: f["depth"] * f["cells"])
    return door, [f for f in found if f is not door]


def step_outline(g, room, door, pockets, P):
    """The stepped outline: on each side, the wall moves out over (a) a pocket of free floor at least ALCOVE_W wide
    and ALCOVE_D deep (to the 80th percentile of its depth), (b) the rover's driven path where it comes within its
    half-width of the wall (up to PATH_PUSH_MAX beyond: further is drift, counted, not followed). Sets room.ext;
    returns {"alcoves": [...], "pushed": {...}, "small_pockets": [...], "path_beyond": n}."""
    rep = dict(alcoves=[], pushed={}, small_pockets=[], path_beyond=0)
    if len(P):
        od = room.outside(P[:, 0], P[:, 1])
        Pu, Pv = room.uv(P[:, 0], P[:, 1])
    for side in Room.SIDES:
        face, ax, sgn, (lo, hi) = room.side_frame(side)
        nb = max(int(round((hi - lo) / g.cell)), 1)
        edges = lo + (hi - lo) * np.arange(nb + 1) / nb
        mids = (edges[:-1] + edges[1:]) / 2
        off = np.zeros(nb)
        for f in pockets:
            if f["side"] != side:
                continue
            w = 0.0 if f["cross"] is None else f["cross"][1] - f["cross"][0]
            if f["cross"] is None or w < ALCOVE_W or f["depth"] < ALCOVE_D:
                rep["small_pockets"].append(f)
                continue
            a, b = f["cross"]
            depths = [d for k, d in f["profile"].items() if a <= (k + 0.5) * g.cell <= b]
            o = math.ceil(np.percentile(depths, 80) / g.cell - 1e-6) * g.cell
            sel = (mids >= a) & (mids <= b)
            off[sel] = np.maximum(off[sel], o)
            rep["alcoves"].append(dict(side=side, lateral=[round(a, 3), round(b, 3)], offset_m=round(o, 3),
                                       cells=f["cells"]))
        if len(P):
            d = od[side]
            lat = Pv if ax == "u" else Pu
            sel = (d > -ROVER_HALF_W) & (lat >= lo - ROVER_HALF_W) & (lat <= hi + ROVER_HALF_W)
            if door is not None and door["side"] == side:
                sel &= ~((lat > door["gap"][0]) & (lat < door["gap"][1]))
            rep["path_beyond"] += int((sel & (d >= PATH_PUSH_MAX)).sum())
            sel &= d < PATH_PUSH_MAX
            if sel.any():
                need = d[sel] + ROVER_HALF_W
                o_need = np.ceil(need / g.cell - 1e-6) * g.cell
                pushed = 0.0
                for la, o in zip(lat[sel], o_need):
                    s2 = np.abs(mids - la) <= ROVER_HALF_W + g.cell
                    if not s2.any():
                        s2 = np.abs(mids - la) == np.abs(mids - la).min()
                    off[s2] = np.maximum(off[s2], o)
                    pushed = max(pushed, o)
                rep["pushed"][side] = round(float(pushed), 3)
        if door is not None and door["side"] == side:      # the doorway's own span stays on the wall line
            off[(mids > door["gap"][0]) & (mids < door["gap"][1])] = 0.0
        # merge into runs of one offset; a step narrower than 0.2 m takes its neighbours' larger offset
        runs = []
        for k in range(nb):
            if runs and abs(runs[-1][2] - off[k]) < 1e-9:
                runs[-1][1] = edges[k + 1]
            else:
                runs.append([edges[k], edges[k + 1], float(off[k])])
        changed = True
        while changed:
            changed = False
            for i, r in enumerate(runs):
                if r[2] > 0 and r[1] - r[0] < 0.2 - 1e-9 and len(runs) > 1:
                    nbrs = [j for j in (i - 1, i + 1) if 0 <= j < len(runs)]
                    j = max(nbrs, key=lambda j: runs[j][2])
                    if runs[j][2] >= r[2]:
                        runs[j][0], runs[j][1] = min(runs[j][0], r[0]), max(runs[j][1], r[1])
                    else:
                        runs[j][2] = r[2]
                        runs[j][0], runs[j][1] = min(runs[j][0], r[0]), max(runs[j][1], r[1])
                    del runs[i]
                    changed = True
                    break
            if not changed:
                for i in range(len(runs) - 1):
                    if abs(runs[i][2] - runs[i + 1][2]) < 1e-9:
                        runs[i][1] = runs[i + 1][1]
                        del runs[i + 1]
                        changed = True
                        break
        room.ext[side] = [(float(a), float(b), float(o)) for a, b, o in runs if o > 0]
    return rep


def side_offsets(room, side):
    """[(a, b, offset)] covering the side's whole lateral range (offset 0 between the steps)."""
    face, ax, sgn, (lo, hi) = room.side_frame(side)
    out, at = [], lo
    for a, b, o in sorted(room.ext[side]):
        if a > at + 1e-9:
            out.append((at, a, 0.0))
        out.append((a, b, o))
        at = b
    if at < hi - 1e-9:
        out.append((at, hi, 0.0))
    return out


# ======================================================================================================== primitives
def _r(a, n=4):
    return [round(float(x), n) for x in a]


def make_box(pid, x, y, lx, ly, h, yaw=0.0, z0=0.0, **kw):
    p = dict(id=pid, kind="box", pos=_r([x, y, z0 + h / 2]), size=_r([lx, ly, h]), yaw=round(float(yaw), 4),
             height=round(float(z0 + h), 4), bottom=round(float(z0), 4))
    p.update(kw)
    return p


def make_cyl(pid, x, y, r, h, z0=0.0, **kw):
    p = dict(id=pid, kind="cylinder", pos=_r([x, y, z0 + h / 2]), size=_r([r, h]), yaw=0.0,
             height=round(float(z0 + h), 4), bottom=round(float(z0), 4))
    p.update(kw)
    return p


def make_capsule(pid, x, y, r, length, yaw, **kw):
    p = dict(id=pid, kind="capsule", pos=_r([x, y, r]), size=_r([r, length]), yaw=round(float(yaw), 4),
             height=round(float(2 * r), 4), bottom=0.0)
    p.update(kw)
    return p


def _wall_box(room, side, a, b, off, basis, frac, map_id, note=""):
    """One wall box on `side` from lateral a to b, its inner face `off` beyond the side's base face."""
    face, ax, sgn, _ = room.side_frame(side)
    c_across = face + sgn * (off + WALL_T / 2)
    mid = (a + b) / 2
    if ax == "u":
        x, y = room.xy(c_across, mid)
        lx, ly = WALL_T, b - a
    else:
        x, y = room.xy(mid, c_across)
        lx, ly = b - a, WALL_T
    return make_box("", x, y, lx, ly, WALL_H, room.yaw, label="wall (%s)" % side, group="wall", basis=basis,
                    basis_detail=dict(place=basis, footprint=basis, height="assumed"),
                    confidence=round(0.3 + 0.6 * frac, 2) if basis == "measured" else 0.2,
                    source=dict(side=side, support=round(frac, 2), map=map_id, offset_m=round(off, 3),
                                notes=("occupied cells within %.2f..%.2f m of the inner face" % WALL_BAND) + note))


def wall_pieces(g, room, door, map_id):
    """Boxes along the stepped outline's four sides, in pieces of about WALL_PIECE m (each `measured` where occupied
    cells lie along at least WALL_SUPPORT of it, else `assumed`), a short box across each step, the doorway open."""
    X, Y = g.centers()
    occ = g.v >= OCC
    Uo, Vo = room.uv(X[occ], Y[occ])
    out = []
    corner = {}                                           # the steps' offsets at each side's two ends
    for side in Room.SIDES:
        runs = side_offsets(room, side)
        corner[side] = (runs[0][2], runs[-1][2])
    for side in Room.SIDES:
        face, ax, sgn, (lo, hi) = room.side_frame(side)
        across, lat = (Uo, Vo) if ax == "u" else (Vo, Uo)
        runs = [list(r) for r in side_offsets(room, side)]
        if ax == "u":       # south/north span the corners: out past the west / east walls (and their steps there)
            end_w = corner["west"][1 if side == "south" else 0]
            end_e = corner["east"][1 if side == "south" else 0]
            runs[0][0] -= end_w + WALL_T
            runs[-1][1] += end_e + WALL_T
        else:               # east/west reach the north / south walls' steps
            end_n = corner["north"][1 if side == "east" else 0]
            end_s = corner["south"][1 if side == "east" else 0]
            runs[0][0] -= end_n
            runs[-1][1] += end_s
        for i, (a0, b0, off) in enumerate(runs):
            spans = [(a0, b0)]
            if door is not None and door["side"] == side and off == 0:
                g0, g1 = door["gap"]
                if g0 < b0 and g1 > a0:
                    spans = [(a0, max(a0, g0)), (min(b0, g1), b0)]
            d_out = (across - face) * sgn - off
            sup_lat = lat[(d_out >= WALL_BAND[0]) & (d_out <= WALL_BAND[1])]
            for s0, s1 in spans:
                if s1 - s0 < 0.02:
                    continue
                # support per 0.25 m; a stretch of at least WALL_PIECE m without it is a wall piece of its own,
                # `assumed`; the rest is `measured` (its support share is in its source)
                n = max(1, int(round((s1 - s0) / 0.25)))
                edges = np.linspace(s0, s1, n + 1)
                fr = []
                for e0, e1 in zip(edges[:-1], edges[1:]):
                    nbin = max(int(round((e1 - e0) / g.cell)), 1)
                    have = np.unique(np.floor(sup_lat[(sup_lat >= e0) & (sup_lat < e1)] / g.cell).astype(int))
                    fr.append(min(len(have) / nbin, 1.0))
                fr = np.array(fr)
                unsup = fr < WALL_SUPPORT
                lab_ = np.zeros(n, object)
                lab_[:] = "measured"
                k = 0
                while k < n:
                    if unsup[k]:
                        j = k
                        while j < n and unsup[j]:
                            j += 1
                        if edges[j] - edges[k] >= WALL_PIECE - 1e-9 or (k == 0 and j == n):
                            lab_[k:j] = "assumed"
                        k = j
                    else:
                        k += 1
                if (lab_ == "measured").all() and fr.mean() < WALL_SUPPORT:
                    lab_[:] = "assumed"
                k = 0
                while k < n:
                    j = k
                    while j < n and lab_[j] == lab_[k]:
                        j += 1
                    out.append(_wall_box(room, side, edges[k], edges[j], off, lab_[k], float(fr[k:j].mean()), map_id))
                    k = j
            # a box across the step to the next run
            if i + 1 < len(runs) and abs(runs[i + 1][2] - off) > 1e-9:
                o0, o1 = sorted((off, runs[i + 1][2]))
                at = b0
                x_lo, x_hi = face + sgn * o0, face + sgn * (o1 + WALL_T)
                ac = (x_lo + x_hi) / 2
                ln = abs(x_hi - x_lo)
                # the step's box lies on the shallower run's side of the boundary, behind its wall
                lat_c = at + WALL_T / 2 if runs[i + 1][2] < off else at - WALL_T / 2
                x, y = room.xy(ac, lat_c) if ax == "u" else room.xy(lat_c, ac)
                lx, ly = (ln, WALL_T) if ax == "u" else (WALL_T, ln)
                out.append(make_box("", x, y, lx, ly, WALL_H, room.yaw, label="wall (%s, step)" % side,
                                    group="wall", basis="assumed",
                                    basis_detail=dict(place="measured", footprint="assumed", height="assumed"),
                                    confidence=0.3, source=dict(side=side, support=0.0, map=map_id,
                                                                notes="joins two steps of the outline")))
    return out


def min_area_rect(pts, cell):
    """(cx, cy, lx, ly, yaw) of the smallest rectangle (5 deg steps) holding the cells centred at pts."""
    corners = np.concatenate([pts + [dx, dy] for dx in (-cell / 2, cell / 2) for dy in (-cell / 2, cell / 2)])
    best = None
    for deg in range(0, 90, 5):
        th = math.radians(deg)
        L = corners @ rot(th)
        lo, hi = L.min(0), L.max(0)
        area = np.prod(hi - lo)
        if best is None or area < best[0] - 1e-9:
            c = rot(th) @ ((lo + hi) / 2)
            best = (area, c[0], c[1], hi[0] - lo[0], hi[1] - lo[1], th)
    _, cx, cy, lx, ly, th = best
    if ly > lx:                                           # yaw along the long side
        lx, ly, th = ly, lx, th + math.pi / 2
    return cx, cy, lx, ly, (th + math.pi / 2) % math.pi - math.pi / 2


def split_component(pts, cell, depth=0):
    """[pts] pieces: a component that fills under SPLIT_FILL of its rectangle is cut across its long axis at its
    widest gap (or the middle), up to twice."""
    cx, cy, lx, ly, yaw = min_area_rect(pts, cell)
    fill = len(pts) * cell * cell / (lx * ly)
    if depth >= 2 or fill >= SPLIT_FILL or lx * ly < SPLIT_AREA or len(pts) < 6:
        return [pts]
    a = (pts - [cx, cy]) @ np.array([math.cos(yaw), math.sin(yaw)])
    s = np.sort(a)
    gaps = np.diff(s)
    k = int(gaps.argmax()) if gaps.max() > cell * 1.5 else len(s) // 2 - 1
    cut = (s[k] + s[k + 1]) / 2
    left, right = pts[a <= cut], pts[a > cut]
    if len(left) == 0 or len(right) == 0:
        return [pts]
    return split_component(left, cell, depth + 1) + split_component(right, cell, depth + 1)


def clear_of_path(p, P, r=ROVER_HALF_W, step=0.025, min_side=0.05, keep=0.25):
    """p with no part of its footprint within r of a path point, shrinking a box one side at a time (the side that
    cuts the total intrusion the most), a cylinder's radius; None when nothing is left or less than `keep` of the box's
    area. p itself is not changed."""
    if p["bottom"] >= ROVER_TOP or p["height"] <= 0.02:
        return p
    if len(P) == 0:
        return p
    near = P[np.linalg.norm(P - p["pos"][:2], axis=1) < np.hypot(*p["size"][:2]) + r + 0.1] \
        if p["kind"] == "box" else P
    if not (footprint_dist(p, near) < r).any():
        return p
    q = json.loads(json.dumps(p))
    if q["kind"] == "cylinder":
        d = np.linalg.norm(near - q["pos"][:2], axis=1).min() - r - 0.005
        if d < min_side / 2:
            return None
        q["size"][0] = round(float(d), 4)
        q.setdefault("source", {})["shrunk"] = "radius %.3f -> %.3f (rover path)" % (p["size"][0], d)
        return q
    if q["kind"] != "box":
        return None

    def cut(b, ax, sg, d):                                # b with side (ax, sg) moved in by d
        t = json.loads(json.dumps(b))
        t["size"][ax] = round(t["size"][ax] - d, 4)
        off = np.zeros(2)
        off[ax] = -sg * d / 2
        c = np.asarray(t["pos"][:2]) + rot(t["yaw"]) @ off
        t["pos"][0], t["pos"][1] = round(float(c[0]), 4), round(float(c[1]), 4)
        return t

    def done(t):
        if t["size"][0] * t["size"][1] < keep * p["size"][0] * p["size"][1]:
            return None                                   # mostly on the path: the shape is wrong, not just too big
        t.setdefault("source", {})["shrunk"] = "%.2f x %.2f -> %.2f x %.2f (rover path)" % (
            p["size"][0], p["size"][1], t["size"][0], t["size"][1])
        return t

    # one side moved in, the least cut that clears; else a greedy shrink of the side that cuts the intrusion most
    best = None
    for ax in (0, 1):
        for sg in (1, -1):
            k = 1
            while q["size"][ax] - k * step >= min_side:
                t = cut(q, ax, sg, k * step)
                if not (footprint_dist(t, near) < r).any():
                    if best is None or t["size"][0] * t["size"][1] > best["size"][0] * best["size"][1]:
                        best = t
                    break
                k += 1
    if best is not None:
        return done(best)
    for _ in range(400):
        hit = footprint_dist(q, near) < r
        if not hit.any():
            return done(q)
        best = None
        for ax in (0, 1):
            for sg in (1, -1):
                if q["size"][ax] - step < min_side:
                    continue
                t = json.loads(json.dumps(q))
                t["size"][ax] -= step
                off = np.zeros(2)
                off[ax] = -sg * step / 2
                c = np.asarray(t["pos"][:2]) + rot(t["yaw"]) @ off
                t["pos"][0], t["pos"][1] = float(c[0]), float(c[1])
                n = float(np.clip(r - footprint_dist(t, near), 0, None).sum())   # the total intrusion
                if best is None or n < best[0]:
                    best = (n, t)
        if best is None:
            return None
        q = best[1]
        q["pos"] = _r(q["pos"])
        q["size"] = _r(q["size"])
    return None


def template_shapes(pid, tmpl, cx, cy, lx, ly, yaw, h, common, P=None):
    """The primitives of one object: a block, a drum, or legs (+ a slab). A chair is a solid block to its seat unless
    the rover's path (P) runs under it: then the space under the seat is known open, and it is 4 legs + the seat."""
    common = dict(common)
    if tmpl == "chair":
        block = make_box(pid, cx, cy, lx, ly, h, yaw, **common)
        if P is None or not len(P) or not (footprint_dist(block, P) < ROVER_HALF_W).any():
            block.setdefault("source", {})
            block["source"] = dict(block["source"], form="a block to the seat (nothing says the space under it is open)")
            return [block]
        common["source"] = dict(common.get("source", {}), form="4 legs + the seat: the rover drove under it")
    if tmpl == "block":
        return [make_box(pid, cx, cy, lx, ly, h, yaw, **common)]
    if tmpl == "drum":
        return [make_cyl(pid, cx, cy, math.sqrt(lx * ly) / 2, h, **common)]      # the footprint's area
    if tmpl == "pole":
        return [make_cyl(pid, cx, cy, 0.015, h, **common)]
    R = rot(yaw)
    out = []

    def legs(n_leg, r_leg, h_leg, inset):
        if n_leg == 3:
            ang = [0, 2 * math.pi / 3, 4 * math.pi / 3]
            pts = [(0.5 * max(lx, ly) - inset) * np.array([math.cos(a), math.sin(a)]) for a in ang]
        else:
            pts = [np.array([sx * (lx / 2 - inset), sy * (ly / 2 - inset)]) for sx in (1, -1) for sy in (1, -1)]
        for k, q in enumerate(pts):
            c = np.array([cx, cy]) + R @ q
            out.append(make_cyl("%s_leg%d" % (pid, k + 1), c[0], c[1], r_leg, h_leg, **common))

    if tmpl == "chair":                                   # 4 legs to the seat + the seat slab at h - 0.05 .. h
        legs(4, 0.015, h - 0.05, 0.03)
        out.append(make_box(pid + "_seat", cx, cy, lx, ly, 0.05, yaw, z0=h - 0.05, **common))
    elif tmpl == "office_chair":                          # the star base as a low disc + the seat
        out.append(make_cyl(pid + "_base", cx, cy, max(lx, ly) / 2, 0.10, **common))
        out.append(make_box(pid + "_seat", cx, cy, 0.45, 0.45, 0.06, yaw, z0=h - 0.06, **common))
    elif tmpl == "table":                                 # 4 legs + the top (above the biped)
        legs(4, 0.02, h - 0.03, 0.04)
        out.append(make_box(pid + "_top", cx, cy, lx, ly, 0.03, yaw, z0=h - 0.03, **common))
    elif tmpl == "tripod":
        legs(3, 0.01, h, 0.0)
    elif tmpl == "rack":
        legs(4, 0.01, h, 0.01)
    else:
        raise ValueError(tmpl)
    return out


def height_for(label, vision_h):
    tmpl, h0, (lo, hi), sides = HEIGHTS[label]
    if vision_h is not None and lo <= vision_h <= hi:
        return tmpl, float(vision_h), "labelled", sides
    return tmpl, h0, "assumed", sides


# ======================================================================================================== the hallway
def hallway_shape(arch, home=(0.0, 0.0)):
    """The hallway as the second map draws it, in that map's own frame: its room (fit_room on the free floor reachable
    from home), then the largest patch of free cells more than 0.2 m beyond one of the room's sides (patches within
    0.1 m of each other joined: the camera draws a hallway's floor in strips). Its width is the median over 0.25 m
    slices along the side's normal of the 5..95 % spread across; its length the 98th percentile along; its offset the
    patch's middle against where it meets the wall."""
    from scipy import ndimage
    g = arch["occ"]
    st = np.array([[s["x"], s["y"]] for s in arch["meta"].get("stations", [])]).reshape(-1, 2)
    P = densify(arch["trails"]) if arch["trails"] else np.zeros((0, 2))
    driven = near_mask(g, np.r_[P, st], ROVER_HALF_W)
    reach = reachable_free(g, driven, home)
    room, fit = fit_room(g, reach)
    X, Y = g.centers()
    od = room.outside(X, Y)
    beyond = np.max(np.stack([od[s] for s in Room.SIDES]), 0)
    free_out = (g.v <= FREE) & (beyond > 0.2)
    lab, n = ndimage.label(ndimage.binary_dilation(free_out, np.ones((5, 5))))
    lab = lab * free_out
    if n == 0:
        return None
    sizes = np.bincount(lab.ravel(), minlength=n + 1)
    sizes[0] = 0
    m = lab == sizes.argmax()
    side = max(Room.SIDES, key=lambda s: (od[s][m] > 0).sum())
    face, ax, sgn, _ = room.side_frame(side)
    u, v = room.uv(X[m], Y[m])
    along = ((u if ax == "u" else v) - face) * sgn
    lat = v if ax == "u" else u
    widths, mids = [], []
    for a0 in np.arange(0.0, along.max(), 0.25):
        sl = lat[(along >= a0) & (along < a0 + 0.25)]
        if len(sl) >= 4:
            q = np.percentile(sl, [5, 95])
            widths.append(q[1] - q[0] + g.cell)
            mids.append(q.mean())
    near_wall = lat[along <= np.percentile(along, 10)]
    meet = float(np.median(near_wall))
    cx, cy = room.xy(face, meet) if ax == "u" else room.xy(meet, face)
    return dict(map_id=arch["meta"].get("map_id"), snap=arch["snap"], room=room, fit=fit, side=side,
                length=float(np.percentile(along, 98)), width=float(np.median(widths)) if widths else 1.0,
                offset=float(np.median(mids) - meet) if mids else 0.0, cells=int(m.sum()),
                start_m=round(float(along.min()), 3), door_center=(float(cx), float(cy)), reach=reach, grid=g)


def register(a_grid, b_grid, b_mask, deg=30, step_deg=2, shift=1.5, step=0.1):
    """Rigid fit of the second map's free cells (b_mask) onto the first map: score = share of them on free cells of
    the first - 2 x share on occupied ones; coarse search then a fine one around the best. Returns the best
    (deg, dx, dy, score), the score at the identity, and the share landing on free / occupied."""
    Xb, Yb = b_grid.centers()
    bx, by = Xb[b_mask], Yb[b_mask]
    freeA = a_grid.v <= FREE
    occA = a_grid.v >= OCC

    def score(th, dx, dy):
        c, s = math.cos(th), math.sin(th)
        ix, iy = a_grid.index(c * bx - s * by + dx, s * bx + c * by + dy)
        ok = a_grid.inside(ix, iy)
        f = np.zeros(len(bx), bool)
        o = np.zeros(len(bx), bool)
        f[ok] = freeA[ix[ok], iy[ok]]
        o[ok] = occA[ix[ok], iy[ok]]
        return f.mean() - 2 * o.mean(), f.mean(), o.mean()

    best = None
    for d in np.arange(-deg, deg + 1e-9, step_deg):
        for dx in np.arange(-shift, shift + 1e-9, step):
            for dy in np.arange(-shift, shift + 1e-9, step):
                s = score(math.radians(d), dx, dy)
                if best is None or s[0] > best[0][0]:
                    best = (s, d, dx, dy)
    s0, d0, x0, y0 = best
    for d in np.arange(d0 - step_deg, d0 + step_deg + 1e-9, step_deg / 8):
        for dx in np.arange(x0 - step, x0 + step + 1e-9, step / 4):
            for dy in np.arange(y0 - step, y0 + step + 1e-9, step / 4):
                s = score(math.radians(d), dx, dy)
                if s[0] > best[0][0]:
                    best = (s, d, dx, dy)
    (sc, fr, oc), d, dx, dy = best
    ident = score(0, 0, 0)
    return dict(deg=round(float(d), 2), dx=round(float(dx), 3), dy=round(float(dy), 3), score=round(float(sc), 3),
                free_share=round(float(fr), 3), occupied_share=round(float(oc), 3),
                identity=dict(score=round(float(ident[0]), 3), free_share=round(float(ident[1]), 3),
                              occupied_share=round(float(ident[2]), 3)), cells=int(b_mask.sum()))


def near_mask(g, P, r):
    """Cells whose centre lies within r of any point of P."""
    if len(P) == 0:
        return np.zeros(g.shape, bool)
    from scipy.spatial import cKDTree
    X, Y = g.centers()
    d, _ = cKDTree(np.asarray(P)).query(np.c_[X.ravel(), Y.ravel()], distance_upper_bound=r)
    return (d <= r).reshape(g.shape)


# ======================================================================================================== build
def build_world(arch, hall=None, name="lab_world", date=None, args=None, door_hint=DOOR_HINT):
    """The world description of one map archive (arch: load_archive()), with an optional hallway (hallway_shape() of
    a second map, placed as an assumed extension through this map's doorway)."""
    from scipy import ndimage
    g = arch["occ"]
    meta = arch["meta"]
    map_id = meta.get("map_id") or arch["map"].get("map_id") or os.path.basename(arch["dir"])
    excluded = []
    stats = {}

    # the rover's path: trails (every run) + stations
    trails = [np.asarray(t) for t in arch["trails"]]
    stations = np.array([[s["x"], s["y"]] for s in meta.get("stations", [])]).reshape(-1, 2)
    P = np.r_[densify(trails), stations] if trails else stations
    driven = near_mask(g, P, ROVER_HALF_W)
    reach = reachable_free(g, driven)
    room, fit = fit_room(g, reach)
    door, pockets = find_doorways(g, reach, room, hint=door_hint)

    # the doorway's gap, clamped to the doorway record's range
    if door is not None:
        a, b = door["cross"]
        wm = b - a
        wd = float(np.clip(wm, *DOOR_WIDTH))
        mid = (a + b) / 2
        door["gap"] = (mid - wd / 2, mid + wd / 2)
        door["width"] = wd
        door["measured"] = wm

    # the stepped outline: alcoves of free floor, and the rover's path held inside
    outline = step_outline(g, room, door, pockets, P)
    for f in outline["small_pockets"]:
        excluded.append(dict(source="free cells beyond the %s wall" % f["side"], label="free pocket",
                             pos=_r(f["center"], 3),
                             reason="%d reachable free cells, %.2f m beyond the wall, narrower than %.2f m or shallower "
                                    "than %.2f m: left outside" % (f["cells"], f["depth"], ALCOVE_W, ALCOVE_D)))
    path_outside = int((~room.contains(P[:, 0], P[:, 1])).sum()) if len(P) else 0

    prims = wall_pieces(g, room, door, map_id)

    # the door leaf and the fan beside the doorway (rover-bot docs/2026-12-10-doorway.md), assumed
    door_rec = None
    if door is not None:
        face, ax, sgn, (lo, hi) = room.side_frame(door["side"])
        g0, g1 = door["gap"]
        door_rec = dict(name="lab door", side=door["side"], width_m=round(door["width"], 3),
                        measured_width_m=round(door["measured"], 3), basis="measured",
                        notes="free floor crossing the %s wall in the map, %.2f m wide; the width is held to the "
                              "doorway record's %.2f..%.2f m (rover-bot docs/2026-12-10-doorway.md)" % (
                                  door["side"], door["measured"], *DOOR_WIDTH))
        leaf = fan = None
        if ax == "u":
            cx, cy = room.xy(face, (g0 + g1) / 2)
            door_rec["axis_yaw"] = round(room.yaw + (0 if sgn > 0 else math.pi), 4)
            # the record: the leaf open 90 deg into the lab on the gap's low-y side, a tower fan against its face
            # toward the opening, the free gap between the jamb and the fan. Both go in only where this map leaves
            # room for them beside the gap (the gap's free floor is measured; the record's day may differ).
            room_beside = g0 - lo
            if room_beside >= 2 * FAN_R + 0.02:
                fx, fy = room.xy(face - sgn * 0.40, g0 - FAN_R)
                fan = make_cyl("", fx, fy, FAN_R, FAN_H, label="tower fan")
            if room_beside >= 2 * FAN_R + 0.03 + LEAF["thickness"]:
                lv = g0 - 2 * FAN_R - 0.01 - LEAF["thickness"] / 2
                lx_, ly_ = room.xy(face - sgn * LEAF["length"] / 2, lv)
                leaf = make_box("", lx_, ly_, LEAF["length"], LEAF["thickness"], LEAF["height"], room.yaw,
                                label="door leaf (open)")
            if fan is None or leaf is None:
                door_rec["notes"] += ("; the free floor reaches within %.2f m of the room's corner beside the gap, "
                                      "so the record's %s (%s) is not placed: that day's door and fan stood "
                                      "elsewhere, or this map is off there" % (
                                          room_beside, "open leaf and tower fan" if fan is None else "open leaf",
                                          "the corner's wall stands for the leaf"))
        else:
            cx, cy = room.xy((g0 + g1) / 2, face)
            door_rec["axis_yaw"] = round(room.yaw + (math.pi / 2 if sgn > 0 else -math.pi / 2), 4)
        door_rec["center"] = [round(float(cx), 3), round(float(cy), 3)]
        for p, conf in ((leaf, 0.3), (fan, 0.25)):
            if p is None:
                continue
            p.update(group="door", basis="assumed", confidence=conf,
                     basis_detail=dict(place="assumed", footprint="assumed", height="assumed"),
                     source=dict(notes="rover-bot docs/2026-12-10-doorway.md: the leaf swung 90 deg into the lab "
                                       "beside the opening, a tower fan against it; placed at this map's gap"))
            prims.append(p)

    # ---- furniture and clutter
    X, Y = g.centers()
    objs = [o for o in meta.get("objects", [])]
    occ_in = (g.v >= OCC) & room.contains(X, Y, 0.15) & ~driven
    comp_lab, ncomp = ndimage.label(ndimage.binary_dilation(occ_in, np.ones((3, 3))))
    comp_lab = comp_lab * occ_in
    raw_comps = []
    for k in range(1, ncomp + 1):
        m = comp_lab == k
        n = int(m.sum())
        if n == 0:
            continue
        firm = bool((g.v[m] >= FIRM).any())
        pts = np.c_[X[m], Y[m]]
        if n < MIN_CELLS and not firm:
            excluded.append(dict(source="component %d" % k, label="occupied cells", pos=_r(pts.mean(0), 3),
                                 reason="%d occupied cell(s): below %d, not firmly occupied" % (n, MIN_CELLS)))
            continue
        for piece in split_component(pts, g.cell):
            raw_comps.append(dict(k=k, pts=piece, firm=firm, n=len(piece)))
    stats["occupied_components"] = int(ncomp)
    stats["occupied_cells_in_room"] = int(occ_in.sum())
    stats["occupied_cells_on_path"] = int(((g.v >= OCC) & driven).sum())

    used = set()
    furniture = []

    def known_near(x, y, r=0.3):
        ix, iy = g.index(x, y)
        rr = int(math.ceil(r / g.cell))
        win = g.v[max(ix - rr, 0):ix + rr + 1, max(iy - rr, 0):iy + rr + 1]
        return g.inside(ix, iy) and (win != 0).any()

    for c in sorted(raw_comps, key=lambda c: -c["n"]):
        cx, cy, lx, ly, yaw = min_area_rect(c["pts"], g.cell)
        probe = make_box("", cx, cy, lx, ly, 0.1, yaw)
        best = None
        for o in objs:
            lab = o["label"].strip().lower()
            if o["id"] in used or o["confidence"] < CONF_MATCH or lab not in HEIGHTS:
                continue
            d = float(footprint_dist(probe, [[o["x_m"], o["y_m"]]])[0])
            if d <= MATCH_R:
                s = o["confidence"] / (1 + d)
                if best is None or s > best[0]:
                    best = (s, o, d)
        src = dict(cells=c["n"], component=c["k"], firm=c["firm"], map=map_id)
        if best is None:
            h = 0.30
            furniture.append(make_box("", cx, cy, max(lx, g.cell), max(ly, g.cell), h, yaw,
                                      label="unlabelled", group="clutter", basis="measured",
                                      basis_detail=dict(place="measured", footprint="measured", height="assumed"),
                                      confidence=round(min(0.3 + 0.03 * c["n"], 0.7), 2), source=src))
            continue
        _, o, d = best
        used.add(o["id"])
        lab = o["label"].strip().lower()
        vh = o.get("height_m")
        tmpl, h, hb, (s_lo, s_hi) = height_for(lab, vh)
        size_o = sorted([o["size_x_m"], o["size_y_m"]], reverse=True)
        fl = float(np.clip(max(lx, size_o[0]), s_lo, s_hi))
        fw = float(np.clip(max(ly, size_o[1]), s_lo, s_hi))
        fp_basis = "measured" if (lx >= size_o[0] and ly >= size_o[1]) else "labelled"
        yaw_use = yaw if lx > 1.3 * ly else o["yaw_rad"]
        src.update(objects=[o["id"]], match_m=round(d, 3), vision_height_m=vh)
        common = dict(label=lab, group="furniture", basis="measured",
                      basis_detail=dict(place="measured", footprint=fp_basis, height=hb),
                      confidence=round(float(o["confidence"]) * (0.9 if c["firm"] else 0.75), 2), source=src)
        furniture += template_shapes("", tmpl, cx, cy, fl, fw, yaw_use, h, common, P)

    # labelled objects with no cells: only the confident, many-view ones
    cables = []
    for o in objs:
        lab = o["label"].strip().lower()
        pos = [o["x_m"], o["y_m"]]
        why = None
        if lab in EXCLUDE:
            why = EXCLUDE[lab]
        elif not room.contains(o["x_m"], o["y_m"], 0.05):
            why = "outside the room's walls (the labeller's range put it behind a wall or furniture)"
        elif not known_near(*pos):
            why = "not on mapped floor"
        elif max(o["size_x_m"], o["size_y_m"]) <= 0.0:
            why = "zero size"
        if why is None and lab in CABLE_LABELS:
            if o["confidence"] < CONF_MATCH:
                why = "confidence %.2f < %.2f (a single view)" % (o["confidence"], CONF_MATCH)
            else:
                ln = float(np.clip(max(o["size_x_m"], o["size_y_m"]), *CABLE_LEN))
                cables.append(make_capsule(
                    "", o["x_m"], o["y_m"], CABLE_R, ln, o["yaw_rad"], label=lab, group="cable", basis="labelled",
                    basis_detail=dict(place="labelled", footprint="labelled", height="assumed"),
                    confidence=round(float(o["confidence"]), 2),
                    source=dict(objects=[o["id"]], keyframes=len(o.get("keyframe_ids", [])), map=map_id,
                                notes="a cable on the floor, radius %.1f mm assumed" % (CABLE_R * 1000))))
                continue
        if why is None and o["id"] in used:
            continue
        if why is None and lab not in HEIGHTS:
            why = "label not in the height table"
        if why is None and (o["confidence"] < CONF_ALONE or len(o.get("keyframe_ids", [])) < KF_ALONE):
            why = "no occupied cells within %.1f m, and confidence %.2f / %d views below %.1f / %d" % (
                MATCH_R, o["confidence"], len(o.get("keyframe_ids", [])), CONF_ALONE, KF_ALONE)
        if why is not None:
            excluded.append(dict(source="object %s" % o["id"], label=lab, pos=_r(pos, 3), reason=why))
            continue
        tmpl, h, hb, (s_lo, s_hi) = height_for(lab, o.get("height_m"))
        fl = float(np.clip(max(o["size_x_m"], o["size_y_m"]), s_lo, s_hi))
        fw = float(np.clip(min(o["size_x_m"], o["size_y_m"]), s_lo, s_hi))
        common = dict(label=lab, group="furniture", basis="labelled",
                      basis_detail=dict(place="labelled", footprint="labelled", height=hb),
                      confidence=round(float(o["confidence"]) * 0.6, 2),
                      source=dict(objects=[o["id"]], keyframes=len(o.get("keyframe_ids", [])),
                                  vision_height_m=o.get("height_m"), map=map_id))
        used.add(o["id"])
        furniture += template_shapes("", tmpl, o["x_m"], o["y_m"], fl, fw, o["yaw_rad"], h, common, P)

    # the rover drove there: shrink or drop what covers its path
    kept = []
    n_shrunk = 0
    for p in prims + furniture:
        q = clear_of_path(p, P)
        if q is None:
            excluded.append(dict(source=json.dumps(p.get("source", {}).get("objects") or
                                                   p.get("source", {}).get("component") or p["label"]),
                                 label=p["label"], pos=_r(p["pos"][:2], 3),
                                 reason="covers the rover's driven path (buffered %.2f m) and cannot be shrunk clear"
                                        % ROVER_HALF_W))
            continue
        n_shrunk += q is not p
        kept.append(q)
    for c in cables:
        c["source"]["crosses_rover_path"] = bool((footprint_dist(c, P) < ROVER_HALF_W).any()) if len(P) else False
    prims = kept + cables

    # caps: drop the least confident furniture / clutter first, a template's parts together
    cap = CAP_LAB
    if len(prims) > cap:
        groups = {}
        for p in prims:
            if p["group"] in ("furniture", "clutter"):
                groups.setdefault(json.dumps([p["group"], p["source"].get("objects"), p["source"].get("component"),
                                              p["pos"][:2] if p["group"] == "clutter" else 0]), []).append(p)
        order = sorted(groups.values(), key=lambda ps: (ps[0]["confidence"], -len(ps)))
        drop = set()
        n = len(prims)
        for ps in order:
            if n <= cap:
                break
            for p in ps:
                drop.add(id(p))
            n -= len(ps)
            excluded.append(dict(source=ps[0]["group"], label=ps[0]["label"], pos=_r(ps[0]["pos"][:2], 3),
                                 reason="the primitive cap (%d in the lab): confidence %.2f, the least" % (
                                     cap, ps[0]["confidence"])))
        prims = [p for p in prims if id(p) not in drop]

    # ---- the hallway: an assumed extension through the doorway
    zones = []
    hall_rec = None
    lab_poly = [list(map(float, c)) for c in room.corners()]
    if door is not None and door_rec is not None:
        face, ax, sgn, (lo, hi) = room.side_frame(door["side"])
        g0, g1 = door["gap"]
        # the doorway strip, up to the carpet seam, is lab carpet
        seam = face + sgn * SEAM_BEYOND
        strip = [(face, g0), (seam, g0), (seam, g1), (face, g1)] if ax == "u" else \
            [(g0, face), (g0, seam), (g1, seam), (g1, face)]
        door_strip = [list(map(float, room.xy(*q))) for q in strip]
    if door is not None:
        face, ax, sgn, (lo, hi) = room.side_frame(door["side"])

        def at(a, lat):                                   # (along the doorway's normal, along its side) -> x, y
            return room.xy(a, lat) if ax == "u" else room.xy(lat, a)

        def box(a, lat, la, ll, label):
            x, y = at(a, lat)
            lx, ly = (la, ll) if ax == "u" else (ll, la)
            return make_box("", x, y, lx, ly, WALL_H, room.yaw, label=label, source=dict(hsrc), **common)

        if hall is not None:
            W = float(np.clip(hall["width"], *HALL_WIDTH))
            L = float(np.clip(hall["length"], *HALL_LENGTH))
            hsrc = dict(map=hall["map_id"], snap=hall["snap"], notes="the hallway's width and length as %s draws it "
                        "(%d free cells beyond its doorway); its place is this map's doorway" % (hall["map_id"],
                                                                                                  hall["cells"]))
        else:                                             # no hallway map: a short stub closes the doorway
            W, L = HALL_WIDTH[0], HALL_LENGTH[0]
            hsrc = dict(notes="no hallway map given: an assumed %.1f m stub, %.1f m wide, closes the doorway" % (L, W))
        mid = (door["gap"][0] + door["gap"][1]) / 2
        off = 0.0                                         # centred on the doorway (the other map's offset is not registered)
        c_lat = float(np.clip(mid + off, lo - WALL_T + W / 2, hi + WALL_T - W / 2))
        a0 = face + sgn * WALL_T                          # the hallway starts at the wall's outer face
        a1 = a0 + sgn * L
        hl0, hl1 = c_lat - W / 2, c_lat + W / 2
        common = dict(group="wall", basis="assumed",
                      basis_detail=dict(place="assumed", footprint="assumed", height="assumed"), confidence=0.15)
        names = ("west", "east") if ax == "u" else ("north", "south")
        for lat_c, nm in ((hl0 - WALL_T / 2, names[0]), (hl1 + WALL_T / 2, names[1])):
            prims.append(box((a0 + a1) / 2, lat_c, L, WALL_T, "hallway wall (%s)" % nm))
        prims.append(box(a1 + sgn * WALL_T / 2, c_lat, WALL_T, W + 2 * WALL_T, "hallway wall (end)"))
        s_at = face + sgn * SEAM_BEYOND
        hall_poly = [(s_at, hl0), (a1, hl0), (a1, hl1), (s_at, hl1)]
        hall_rec = dict(width_m=round(W, 3), length_m=round(L, 3), side=door["side"], lateral_offset_m=round(off, 3),
                        measured_width_m=round(hall["width"], 3) if hall is not None else None,
                        measured_length_m=round(hall["length"], 3) if hall is not None else None,
                        stub=hall is None)
        zones.append(dict(name="hallway carpet", polygon=_ccw([list(map(float, at(*q))) for q in hall_poly]),
                          surface="carpet, darker and of a coarser pile than the lab's (doorway record)",
                          friction=dict(slide=[0.4, 0.9], basis="assumed",
                                        notes="not measured; prior for the robot's silicone soles on carpet"),
                          basis="assumed (place: this map's doorway; size: %s)" % (
                              hall["map_id"] if hall is not None else "a stub")))
        # the part of the hallway before the seam is lab carpet too
        pre = [(face, hl0), (s_at, hl0), (s_at, hl1), (face, hl1)]
        door_strip = [list(map(float, at(*q))) for q in pre]
    carpet = dict(slide=[0.4, 0.9], basis="assumed",
                  notes="not measured; prior for the robot's silicone soles on carpet (the sole slid at mu 0.45-0.55 "
                        "on the bench board, 2026-11-04)")
    zones.insert(0, dict(name="lab carpet", polygon=_ccw(lab_poly), surface="beige low-pile carpet",
                         friction=dict(carpet), basis="measured (the room's free floor)"))
    for k, (side, poly) in enumerate(room.extension_rects()):
        zones.insert(1 + k, dict(name="lab carpet", polygon=_ccw(poly), surface="beige low-pile carpet",
                                 friction=dict(carpet), basis="measured (a step of the outline, %s side)" % side))
    if door is not None:
        zones.insert(1, dict(name="lab carpet (doorway, to the seam)", polygon=_ccw(door_strip),
                             surface="beige low-pile carpet",
                             friction=dict(slide=[0.4, 0.9], basis="assumed", notes="as the lab carpet"),
                             basis="assumed: the seam lies %.2f m beyond the jamb line (doorway record)" % SEAM_BEYOND))

    # ---- optional hazards
    optional = [make_box("board_edge", 0.0, 0.0, 0.90, 0.30, 0.03, 0.0, label="board, 3 cm edge", group="hazard",
                         basis="assumed", basis_detail=dict(place="assumed", footprint="assumed", height="labelled"),
                         confidence=0.2,
                         source=dict(notes="rover-bot docs/2026-12-07-surfaces-and-breakaway.md: the rover backed onto "
                                           "a board and sat there; its place in the lab is not recorded (the twin's "
                                           "x -1.57 lies outside this room)"),
                         placement="anywhere on the spawn set, any yaw; a wall for a foot that clears 1-2 cm")]
    stuck = arch.get("stuck")
    if stuck is not None and (stuck.v > 0).any():
        sx, sy = stuck.centers()
        m = stuck.v > 0
        cx, cy, lx, ly, yaw = min_area_rect(np.c_[sx[m], sy[m]], stuck.cell)
        optional.append(make_box("stuck_mark", cx, cy, lx, ly, 0.03, yaw, label="contact obstacle (stuck layer)",
                                 group="hazard", basis="measured",
                                 basis_detail=dict(place="measured", footprint="measured", height="assumed"),
                                 confidence=0.3,
                                 source=dict(cells=int(m.sum()), map=map_id,
                                             notes="the rover got stuck here (wheels driven, no motion): a low "
                                                   "obstacle of unknown height; its path covers it by definition"),
                                 placement="as given; height unknown (3 cm assumed)"))

    # ---- ids
    prefix = {"wall": "w", "door": "d", "furniture": "f", "clutter": "c", "cable": "k"}
    counters = {}
    objn = {}
    for p in prims:
        if p["group"] == "furniture":
            key = json.dumps([p["source"].get("objects"), p["source"].get("component")])
            if key not in objn:
                counters["f"] = counters.get("f", 0) + 1
                objn[key] = counters["f"]
            part = p["id"]
            p["id"] = "f%d%s" % (objn[key], part)
        else:
            pre = prefix[p["group"]]
            counters[pre] = counters.get(pre, 0) + 1
            p["id"] = "%s%d" % (pre, counters[pre])
    for p in prims:
        if p["group"] == "wall" and "hallway" not in p["label"]:
            p["id"] = "w%s%s" % (p["source"]["side"][0], p["id"][1:])

    # ---- spawn: known free, in the room, clear of everything below the biped's top
    spawn_mask = ((g.v <= FREE) | driven) & room.contains(X, Y, 0.0)
    res = 0.01
    xs, ys = X[spawn_mask], Y[spawn_mask]
    if len(xs):
        from scipy import ndimage as ndi
        bx0, by0 = xs.min() - 0.6, ys.min() - 0.6
        nx, ny = int((xs.max() - bx0 + 0.6) / res) + 1, int((ys.max() - by0 + 0.6) / res) + 1
        B = raster_blocked(prims, bx0, by0, nx, ny, res)
        D = ndi.distance_transform_edt(~B) * res
        ii = np.clip(((xs - bx0) / res).astype(int), 0, nx - 1)
        jj = np.clip(((ys - by0) / res).astype(int), 0, ny - 1)
        ok = D[ii, jj] >= SPAWN_CLEARANCE
        sm = np.zeros(g.shape, bool)
        sm[np.nonzero(spawn_mask)[0][ok], np.nonzero(spawn_mask)[1][ok]] = True
    else:
        sm = spawn_mask
    intervals = []
    for ix in range(g.shape[0]):
        iy = np.nonzero(sm[ix])[0]
        if len(iy):
            for run in np.split(iy, np.where(np.diff(iy) > 1)[0] + 1):
                intervals.append([int(ix), int(run[0]), int(run[-1])])

    # ---- the grid, classed
    cls = np.zeros(g.shape, np.uint8)
    cls[g.v <= FREE] = 1
    cls[g.v >= OCC] = 2
    cls[g.v >= FIRM] = 3
    grid = dict(cell_m=g.cell, x0=g.x0, y0=g.y0, shape=list(g.shape),
                encoding="zlib+base64 uint8 [nx, ny] C order",
                classes={"0": "unknown", "1": "free", "2": "occupied", "3": "firmly occupied"},
                data=base64.b64encode(zlib.compress(cls.tobytes(), 9)).decode())

    # ---- stats
    by = {}
    for p in prims:
        by.setdefault(p["kind"], {}).setdefault(p["basis"], 0)
        by[p["kind"]][p["basis"]] += 1
    lab_prims = [p for p in prims if "hallway" not in p["label"]]
    stats.update(
        cells=dict(known=int((g.v != 0).sum()), free=int((g.v <= FREE).sum()), occupied=int((g.v >= OCC).sum()),
                   firm=int((g.v >= FIRM).sum()), reachable_free=int(reach.sum()), driven=int(driven.sum())),
        room_m=[round(room.u1 - room.u0, 3), round(room.v1 - room.v0, 3)], room_yaw_deg=round(math.degrees(room.yaw), 2),
        outline=dict(alcoves=outline["alcoves"], pushed_for_path=outline["pushed"],
                     path_points_beyond_walls=outline["path_beyond"], small_pockets=len(outline["small_pockets"])),
        path_points_outside_room=path_outside,
        primitives=len(prims), primitives_lab=len(lab_prims), by_kind_basis=by,
        by_group={k: sum(p["group"] == k for p in prims) for k in prefix},
        shrunk_for_path=int(n_shrunk), excluded=len(excluded),
        excluded_by_reason=_reason_counts(excluded),
        spawn_cells=int(sm.sum()), spawn_m2=round(float(sm.sum()) * g.cell ** 2, 3),
        smallest=_smallest(prims))
    path_lines = [[_r(q, 3) for q in simplify(t, 0.005)] for t in trails]     # 5 mm: the check densifies again
    world = dict(
        schema=SCHEMA, name=name,
        built=dict(date=(date or datetime.date.today().isoformat()), by="sim/lab_world.py build", args=args or []),
        frame=dict(origin="the map's origin: the home marker (yellow tape triangle), where the rover begins a map",
                   x="south (the triangle's centre line, toward its point)", y="east", z="up",
                   units=dict(length="m", angle="rad"), yaw="about +z, from +x toward +y"),
        sources=[_source(arch, "room")] + ([dict(map_id=hall["map_id"], snap=hall["snap"], role="hallway shape")]
                                          if hall is not None else []),
        home_marker=_home(),
        room=room.to_dict("measured (the reachable free floor)", fit),
        doorways=[door_rec] if door_rec else [],
        hallway=hall_rec,
        floor_zones=zones, primitives=prims, optional_hazards=optional,
        spawn=dict(cell_m=g.cell, x0=g.x0, y0=g.y0, clearance_m=SPAWN_CLEARANCE, intervals=intervals,
                   count=int(sm.sum()), area_m2=round(float(sm.sum()) * g.cell ** 2, 3),
                   basis="the map's free cells and the rover's driven path, inside the room, >= %.2f m from every "
                         "primitive whose bottom is below %.2f m" % (SPAWN_CLEARANCE, BIPED_TOP)),
        rover_path=dict(half_width_m=ROVER_HALF_W, rover_top_m=ROVER_TOP, polylines=path_lines,
                        stations=[_r(s, 3) for s in stations]),
        grid=grid, excluded=excluded, registration=None, stats=stats)
    return world


def _reason_counts(excluded):
    out = {}
    for e in excluded:
        k = e["reason"].split(":")[0].split("(")[0].strip()
        k = re.sub(r"\d+(\.\d+)?", "N", k)[:60]
        out[k] = out.get(k, 0) + 1
    return out


def _smallest(prims):
    if not prims:
        return {}
    def dims(p):
        if p["kind"] == "box":
            return min(p["size"])
        return 2 * p["size"][0]
    p = min(prims, key=dims)
    return dict(id=p["id"], kind=p["kind"], label=p["label"], smallest_dimension_m=round(dims(p), 4))


def _ccw(poly):
    poly = [list(map(lambda a: round(float(a), 3), q)) for q in poly]
    a = 0.0
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        a += x1 * y2 - x2 * y1
    return poly if a > 0 else poly[::-1]


def _home():
    s = HOME_SIDE
    pt = [s / math.sqrt(3), 0.0]
    b0 = [-s / (2 * math.sqrt(3)), -s / 2]
    b1 = [-s / (2 * math.sqrt(3)), s / 2]
    return dict(centroid=[0.0, 0.0], point=_r(pt), side_m=s, polygon=[_r(pt), _r(b1), _r(b0)],
                notes="outline of 2 cm yellow tape plus a centre line (rover-bot docs/2026-12-09-home-marker.md)")


def _source(arch, role):
    m = arch["meta"]
    return dict(map_id=m.get("map_id"), snap=arch["snap"], role=role, time_utc=m.get("time_utc"),
                revision=m.get("revision"), began_at_home=(m.get("home") or {}).get("began_at_home"),
                home_evidence=(m.get("home") or {}).get("evidence"), labeller=m.get("labeller"),
                objects=len(m.get("objects", [])), stations=len(m.get("stations", [])),
                layers=sorted(m.get("layers", {})))


# ======================================================================================================== io
REQUIRED = ("schema", "name", "built", "frame", "sources", "home_marker", "room", "doorways", "floor_zones",
            "primitives", "optional_hazards", "spawn", "rover_path", "grid", "excluded", "stats")
PRIM_KEYS = ("id", "kind", "pos", "size", "yaw", "height", "bottom", "label", "group", "basis", "basis_detail",
             "confidence", "source")


def validate(world):
    """Raise ValueError on a world that does not follow the schema."""
    for k in REQUIRED:
        if k not in world:
            raise ValueError("missing %s" % k)
    if world["schema"] != SCHEMA:
        raise ValueError("schema %r" % world["schema"])
    ids = set()
    for p in world["primitives"] + world["optional_hazards"]:
        for k in PRIM_KEYS:
            if k not in p:
                raise ValueError("%s: missing %s" % (p.get("id"), k))
        if p["id"] in ids:
            raise ValueError("duplicate id %s" % p["id"])
        ids.add(p["id"])
        if p["kind"] not in ("box", "cylinder", "capsule"):
            raise ValueError("%s: kind %s" % (p["id"], p["kind"]))
        if len(p["pos"]) != 3 or len(p["size"]) != {"box": 3, "cylinder": 2, "capsule": 2}[p["kind"]]:
            raise ValueError("%s: pos/size" % p["id"])
        if min(p["size"]) <= 0:
            raise ValueError("%s: size %s" % (p["id"], p["size"]))
        if p["basis"] not in ("measured", "labelled", "assumed"):
            raise ValueError("%s: basis %s" % (p["id"], p["basis"]))
        if not 0 <= p["confidence"] <= 1:
            raise ValueError("%s: confidence" % p["id"])
    for z in world["floor_zones"]:
        if len(z["polygon"]) < 3 or z["friction"]["basis"] != "assumed":
            raise ValueError("zone %s" % z["name"])
    return True


def save(world, path):
    validate(world)
    pathlib.Path(path).parent.mkdir(parents=True, exist_ok=True)
    txt = json.dumps(world, indent=1, sort_keys=False)
    # one primitive / interval / point per line is enough
    txt = re.sub(r"\[\s+([-\d.e, \s]+?)\s+\]", lambda m: "[" + re.sub(r"\s+", " ", m.group(1)) + "]", txt)
    pathlib.Path(path).write_text(txt + "\n")


def load(path):
    w = json.loads(pathlib.Path(path).read_text())
    validate(w)
    return w


HEIGHTS_SCHEMA = "biped-lab-heights/1"


def apply_heights(world, est, file_name=None):
    """Put a heights file's ACCEPTED estimates into the world, in place (the record's "Heights from the rover's
    keyframes"). A heights file (schema "biped-lab-heights/1") is {"objects": {stem: {"accepted": bool,
    "height_m", "views", "stations", "spread_m", "systematic_m", "range_m": [lo, hi], ...}}, "method", "model",
    ...}; an object is the primitives whose ids share the stem before "_", and only a one-primitive object (a
    block or a drum standing on the floor) takes an estimate. Its height, size and centre follow the estimate, its
    `basis_detail.height` becomes "estimated" and `source.height_estimate` says how (the height it had before is
    kept there, so applying a file twice changes nothing). An estimate outside its label's plausible range in
    HEIGHTS is refused: the room variation draws an estimated height from that range, which must cover it. Every
    other primitive is left exactly as it was. Returns the stems changed."""
    if est.get("schema") != HEIGHTS_SCHEMA:
        raise ValueError("heights file: schema is not %s" % HEIGHTS_SCHEMA)
    by = {}
    for p in world["primitives"]:
        by.setdefault(p["id"].split("_")[0], []).append(p)
    done = []
    for stem, e in est["objects"].items():
        if not e.get("accepted"):
            continue
        ps = by.get(stem)
        if not ps:
            raise ValueError("heights file: %s is not in the world" % stem)
        if len(ps) != 1 or ps[0]["kind"] not in ("box", "cylinder") or ps[0]["bottom"] != 0.0:
            raise ValueError("heights file: %s is not one block or drum on the floor" % stem)
        p = ps[0]
        h = round(float(e["height_m"]), 4)
        lo, hi = HEIGHTS[p["label"]][2] if p["label"] in HEIGHTS else (0.10, 0.60)
        r_lo, r_hi = e["range_m"]
        if not (lo <= r_lo <= h <= r_hi <= hi):
            raise ValueError("heights file: %s %.3f m (range %.3f-%.3f) is outside its label's %.2f-%.2f m" % (
                stem, h, r_lo, r_hi, lo, hi))
        prev = p["source"].get("height_estimate", {})
        p["height"] = h
        p["pos"][2] = round(h / 2, 4)
        if p["kind"] == "box":
            p["size"][2] = h
        else:
            p["size"][1] = h
        p["basis_detail"]["height"] = "estimated"
        p["source"]["height_estimate"] = dict(
            method=est.get("method_short", est["method"]), file=file_name, height_m=h, views=e["views"],
            stations=e["stations"],
            spread_m=e["spread_m"], systematic_m=e["systematic_m"], range_m=[r_lo, r_hi],
            previous_height_m=prev.get("previous_height_m", e["previous"]["height_m"]),
            previous_basis=prev.get("previous_basis", e["previous"]["basis"]))
        done.append(stem)
    if done and file_name:
        world["built"]["heights"] = file_name
    return done


def grid_classes(world):
    G = world["grid"]
    a = np.frombuffer(zlib.decompress(base64.b64decode(G["data"])), np.uint8).reshape(G["shape"])
    return a, G["x0"], G["y0"], G["cell_m"]


def spawn_points(world):
    """The spawn cells' centres [N, 2]."""
    s = world["spawn"]
    pts = []
    for ix, a, b in s["intervals"]:
        for iy in range(a, b + 1):
            pts.append(((s["x0"] + ix + 0.5) * s["cell_m"], (s["y0"] + iy + 0.5) * s["cell_m"]))
    return np.array(pts).reshape(-1, 2)


# ======================================================================================================== mjcf
BASIS_RGBA = {"measured": "0.40 0.50 0.72 1", "labelled": "0.36 0.62 0.44 1", "assumed": "0.90 0.58 0.28 1"}
WALL_RGBA = {"measured": "0.74 0.75 0.78 1", "labelled": "0.74 0.75 0.78 1", "assumed": "0.90 0.58 0.28 0.45"}
GROUP_RGBA = {"cable": "0.12 0.12 0.12 1", "door": "0.70 0.52 0.32 1"}
ZONE_RGBA = {"lab carpet": "0.78 0.70 0.55 1", "hallway carpet": "0.52 0.42 0.30 1"}


def to_mjcf(world, floor_size=0.0):
    """A standalone MuJoCo scene: the floor plane, the floor zones as flat coloured rectangles (drawn only), the
    primitives (colliding like the plant's floor), the home marker, lights."""
    prims = world["primitives"]
    allp = np.array([q for p in prims for q in footprint_polygon(p)] + [[0, 0]])
    lo, hi = allp.min(0), allp.max(0)
    ctr = (lo + hi) / 2
    ext = float(np.linalg.norm(hi - lo))                 # the shadow frustum follows it (a smaller one speckles)
    L = []
    a = L.append
    a('<mujoco model="%s">' % world["name"])
    a('  <!-- generated by sim/lab_world.py mjcf from %s (schema %s): frame x south, y east, z up; the home marker at '
      'the origin -->' % (world["name"], world["schema"]))
    a('  <compiler angle="radian"/>')
    a('  <statistic center="%.3f %.3f 0.3" extent="%.3f"/>' % (ctr[0], ctr[1], ext))
    a('  <visual>')
    a('    <headlight ambient="0.22 0.22 0.22" diffuse="0.22 0.22 0.22" specular="0.02 0.02 0.02"/>')
    a('    <quality shadowsize="8192"/>')
    a('    <map znear="0.01" zfar="60"/>')
    a('    <global offwidth="1800" offheight="1200"/>')
    a('  </visual>')
    a('  <asset>')
    a('    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.92 0.93 0.95" rgb2="0.70 0.73 0.78" '
      'width="64" height="64"/>')
    a('    <texture name="floor_tex" type="2d" builtin="checker" rgb1="0.60 0.60 0.60" rgb2="0.55 0.55 0.55" '
      'width="512" height="512"/>')
    a('    <material name="floor_mat" texture="floor_tex" texrepeat="1 1" texuniform="true"/>')
    a('  </asset>')
    a('  <worldbody>')
    a('    <light name="sun" pos="%.2f %.2f 6" dir="0.25 0.2 -1" directional="true" diffuse="0.45 0.45 0.45" '
      'castshadow="true"/>' % (ctr[0], ctr[1]))
    a('    <light name="fill" pos="%.2f %.2f 4" dir="-0.3 -0.2 -1" directional="true" diffuse="0.15 0.15 0.15" '
      'castshadow="false"/>' % (ctr[0], ctr[1]))
    rc = world["room"]["center"]
    # the plane collides everywhere; floor_size > 0 only limits how far it is drawn (a render's far floor)
    a('    <geom name="floor" type="plane" pos="%.3f %.3f 0" size="%g %g 0.05" material="floor_mat" '
      'friction="1 0.02 0.001" condim="4" contype="1" conaffinity="3"/>' % (
          rc[0] if floor_size else 0, rc[1] if floor_size else 0, floor_size, floor_size))
    for k, z in enumerate(world["floor_zones"]):
        poly = np.array(z["polygon"])
        rgba = ZONE_RGBA.get(z["name"], ZONE_RGBA["lab carpet"])
        # a zone is drawn as its bounding rectangle along its own first edge (they are rectangles here)
        e = poly[1] - poly[0]
        yaw = math.atan2(e[1], e[0])
        loc = (poly - poly.mean(0)) @ rot(yaw)
        size = loc.max(0) - loc.min(0)
        c = poly.mean(0) + rot(yaw) @ ((loc.max(0) + loc.min(0)) / 2)
        a('    <geom name="zone%d" type="box" pos="%.4f %.4f 0.0005" size="%.4f %.4f 0.0005" euler="0 0 %.4f" '
          'rgba="%s" contype="0" conaffinity="0" group="1"/>' % (k, c[0], c[1], size[0] / 2, size[1] / 2, yaw, rgba))
    for p in prims:
        rgba = GROUP_RGBA.get(p["group"], BASIS_RGBA[p["basis"]])
        if p["group"] == "wall":
            rgba = WALL_RGBA[p["basis"]]
        elif p["group"] == "clutter":
            rgba = "0.62 0.62 0.64 1"
        x, y, z = p["pos"]
        if p["kind"] == "box":
            lx, ly, lz = p["size"]
            a('    <geom name="%s" type="box" pos="%.4f %.4f %.4f" size="%.4f %.4f %.4f" euler="0 0 %.4f" rgba="%s" '
              'contype="1" conaffinity="3"/>' % (p["id"], x, y, z, lx / 2, ly / 2, lz / 2, p["yaw"], rgba))
        elif p["kind"] == "cylinder":
            r, h = p["size"]
            a('    <geom name="%s" type="cylinder" pos="%.4f %.4f %.4f" size="%.4f %.4f" rgba="%s" contype="1" '
              'conaffinity="3"/>' % (p["id"], x, y, z, r, h / 2, rgba))
        else:
            r, ln = p["size"]
            dx, dy = 0.5 * ln * math.cos(p["yaw"]), 0.5 * ln * math.sin(p["yaw"])
            a('    <geom name="%s" type="capsule" fromto="%.4f %.4f %.4f %.4f %.4f %.4f" size="%.4f" rgba="%s" '
              'contype="1" conaffinity="3"/>' % (p["id"], x - dx, y - dy, z, x + dx, y + dy, z, r, rgba))
    hp = np.array(world["home_marker"]["polygon"])
    for k in range(3):
        p0, p1 = hp[k], hp[(k + 1) % 3]
        c = (p0 + p1) / 2
        yaw = math.atan2(*(p1 - p0)[::-1])
        a('    <geom name="home%d" type="box" pos="%.4f %.4f 0.0015" size="%.4f 0.01 0.0005" euler="0 0 %.4f" '
          'rgba="0.95 0.85 0.15 1" contype="0" conaffinity="0" group="1"/>' % (k, c[0], c[1],
                                                                               np.linalg.norm(p1 - p0) / 2, yaw))
    a('  </worldbody>')
    a('</mujoco>')
    return "\n".join(L) + "\n"


def compile_mjcf(xml):
    import mujoco
    return mujoco.MjModel.from_xml_string(xml)


# ======================================================================================================== render
def use_cpu_egl(environ=os.environ):
    """Mesa's software EGL (llvmpipe) on the CPU, as docs/assembly.md says; before mujoco is imported."""
    environ.setdefault("MUJOCO_GL", "egl")
    if environ["MUJOCO_GL"] == "egl":
        vendor = "/usr/share/glvnd/egl_vendor.d/50_mesa.json"
        if os.path.exists(vendor):
            environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", vendor)
        environ.setdefault("EGL_PLATFORM", "surfaceless")
        environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    environ.setdefault("CUDA_VISIBLE_DEVICES", "")


def render(world, out, width=1600, height=1000, azimuth=200.0, elevation=-50.0, distance=None):
    use_cpu_egl()
    import mujoco
    m = compile_mjcf(to_mjcf(world, floor_size=max(world["room"]["size"]) / 2 + 1.2))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    room = world["room"]
    cam.lookat[:] = [room["center"][0] - 0.2, room["center"][1], 0.0]     # seen from the south: east to the right, as the plot
    cam.distance = distance or 1.55 * max(room["size"])
    cam.azimuth, cam.elevation = azimuth, elevation
    opt = mujoco.MjvOption()
    with mujoco.Renderer(m, height, width) as r:
        r.update_scene(d, cam, opt)
        img = r.render()
        try:
            from OpenGL import GL
            renderer = GL.glGetString(GL.GL_RENDERER)
            renderer = renderer.decode() if renderer else "?"
        except Exception:                                 # pragma: no cover - only a report
            renderer = "?"
    from PIL import Image
    pathlib.Path(out).parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img).save(out, optimize=True)
    return renderer


# ======================================================================================================== plot
def plot(world, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "legend.frameon": False})
    cls, x0, y0, cell = grid_classes(world)
    nx, ny = cls.shape
    # plot east to the right, south down: image rows = x, columns = y
    rgb = np.ones(cls.shape + (3,))
    rgb[cls == 0] = (0.86, 0.86, 0.86)
    rgb[cls == 2] = (0.66, 0.66, 0.66)
    rgb[cls == 3] = (0.45, 0.45, 0.45)
    ext = (y0 * cell, (y0 + ny) * cell, (x0 + nx) * cell, x0 * cell)
    prims = world["primitives"]
    # the view: the room and its steps, and the first 1.4 m of the hallway
    room_pts = np.array([q for p in prims if "hallway" not in p["label"] for q in footprint_polygon(p)] + [[0, 0]])
    lo, hi = room_pts.min(0) - 0.30, room_pts.max(0) + 0.30
    hall_far = None
    if world.get("hallway") and world["doorways"]:
        dx = world["doorways"][0]["center"][0]
        hall_far = max(q[0] for p in prims if "hallway" in p["label"] for q in footprint_polygon(p))
        hi[0] = max(hi[0], dx + 1.4)
    lo[1] -= 0.1
    w_in = 7.4
    fig_h = (w_in - 2.2) * (hi[0] - lo[0]) / (hi[1] - lo[1]) + 1.2
    fig, ax = plt.subplots(figsize=(w_in, fig_h))
    ax.imshow(rgb, extent=ext, interpolation="nearest", zorder=0)
    unk = np.ma.masked_where(cls != 0, np.ones(cls.shape))
    ax.contourf((np.arange(ny) + y0 + 0.5) * cell, (np.arange(nx) + x0 + 0.5) * cell, unk, levels=[0.5, 1.5],
                colors="none", hatches=["////"], zorder=1)
    zone_col = {"lab carpet": "#d9c9a3", "lab carpet (doorway, to the seam)": "#d9c9a3", "hallway carpet": "#a8885e"}
    for z in world["floor_zones"]:
        poly = np.array(z["polygon"])[:, ::-1]
        ax.add_patch(Polygon(poly, closed=True, fc=zone_col.get(z["name"], "#d9c9a3"), ec="none", alpha=0.30,
                             zorder=2))
    styles = {"measured": dict(ec="#1f4e9a", ls="-", lw=1.3), "labelled": dict(ec="#2e8b57", ls="--", lw=1.3),
              "assumed": dict(ec="#d2691e", ls=":", lw=1.6)}
    objs = {}
    for p in prims:
        st = styles[p["basis"]]
        poly = footprint_polygon(p)[:, ::-1]
        if p["group"] == "cable":
            ax.add_patch(Polygon(footprint_polygon(dict(p, size=[0.012, p["size"][1]]))[:, ::-1], closed=True,
                                 fc="#222222", ec="#222222", lw=0.6, zorder=4))
        else:
            fc = "none" if p["bottom"] > BIPED_TOP else "white"
            ax.add_patch(Polygon(poly, closed=True, fc=fc, alpha=0.55, zorder=4, **st))
        if p["bottom"] > BIPED_TOP or p["group"] == "wall":
            continue
        objs.setdefault(p["id"].split("_")[0], []).append(p)
    for key, ps in objs.items():
        if ps[0]["group"] == "cable":
            txt = key
        else:
            txt = "%s %d" % (key, round(max(p["height"] for p in ps) * 100))
            if ps[-1]["basis_detail"].get("height") == "assumed":
                txt += "?"
            elif ps[-1]["basis_detail"].get("height") == "estimated":
                txt += "e"
        c = np.mean([p["pos"][:2] for p in ps], axis=0)
        ax.annotate(txt, (c[1], c[0]), fontsize=5.5, ha="center", va="center", zorder=7, color="#111111",
                    bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.75))
    # wall ids, small
    for p in prims:
        if p["group"] == "wall":
            ax.annotate(p["id"], (p["pos"][1], p["pos"][0]), fontsize=4.5, ha="center", va="center", zorder=7,
                        color="#555555")
    # the rover's path
    rp = world["rover_path"]
    for k, pl in enumerate(rp["polylines"]):
        pl = np.array(pl)
        if len(pl):
            ax.plot(pl[:, 1], pl[:, 0], color="#c2185b", lw=0.6, alpha=0.7, zorder=5,
                    label="rover's driven path" if k == 0 else None)
    if rp["stations"]:
        s = np.array(rp["stations"])
        ax.plot(s[:, 1], s[:, 0], "o", ms=2, color="#c2185b", zorder=5, label="rover's stations")
    # the spawn set as a green tint on its cells
    s_ = world["spawn"]
    sm = np.zeros(cls.shape, bool)
    for ix, a_, b_ in s_["intervals"]:
        sm[ix - (x0 - s_["x0"]), a_ - (y0 - s_["y0"]):b_ - (y0 - s_["y0"]) + 1] = True
    tint = np.zeros(cls.shape + (4,))
    tint[sm] = (0.30, 0.69, 0.31, 0.28)
    ax.imshow(tint, extent=ext, interpolation="nearest", zorder=3)
    ax.add_patch(Rectangle((0, 0), 0, 0, fc=(0.30, 0.69, 0.31, 0.4),
                           label="spawn set (%.1f m2, >= %.2f m clear)" % (s_["area_m2"], s_["clearance_m"])))
    # home marker and axes
    hm = np.array(world["home_marker"]["polygon"])[:, ::-1]
    ax.add_patch(Polygon(hm, closed=True, fc="#ffd400", ec="#7a6500", lw=0.8, zorder=6))
    ax.annotate("", xy=(0, 0.45), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=1.0), zorder=6)
    ax.annotate("", xy=(0.45, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=1.0), zorder=6)
    ax.text(0.02, 0.5, "+x south", fontsize=6.5, zorder=6)
    ax.text(0.48, -0.06, "+y east", fontsize=6.5, zorder=6)
    ax.text(-0.05, -0.12, "home", fontsize=6.5, ha="right", zorder=6)
    # doorway
    for dw in world["doorways"]:
        cx, cy = dw["center"]
        ax.annotate("doorway %.2f m" % dw["width_m"], (cy, cx), xytext=(cy + 0.55, cx + 0.35), fontsize=7,
                    arrowprops=dict(arrowstyle="->", lw=0.8), zorder=8)
    if hall_far is not None:
        hw = [p for p in prims if p["label"] == "hallway wall (end)"]
        hy = hw[0]["pos"][1] if hw else world["doorways"][0]["center"][1]
        ax.text(hy, hi[0] - 0.08, "hallway (assumed) continues\nto x = %.1f m" % hall_far, ha="center",
                va="bottom", fontsize=6.5, zorder=8, bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))
    # scale bar and the biped to scale
    sx, sy = hi[0] - 0.15, hi[1] - 1.25
    ax.plot([sy, sy + 1.0], [sx, sx], color="k", lw=2, zorder=8)
    ax.text(sy + 0.5, sx - 0.06, "1 m", ha="center", fontsize=7, zorder=8)
    bx, by = sx - 0.45, sy + 0.12
    fl, fw = BIPED_FOOT
    for sgn in (-1, 1):
        ax.add_patch(Rectangle((by + sgn * 0.06 - fw / 2, bx - fl / 2), fw, fl, fc="#555555", ec="k", lw=0.5,
                               zorder=8))
    ax.plot([by - 0.10, by + 0.10], [bx, bx], color="k", lw=0.6, zorder=8)
    ax.plot([by - 0.10, by - 0.10], [bx - 0.02, bx + 0.02], color="k", lw=0.6, zorder=8)
    ax.plot([by + 0.10, by + 0.10], [bx - 0.02, bx + 0.02], color="k", lw=0.6, zorder=8)
    ax.text(by + 0.2, bx + 0.02, "biped to scale: feet 130 x 84 mm,\narms at +-0.10 m", fontsize=6, va="center",
            zorder=8)
    # legend
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    hd = [Line2D([], [], color=v["ec"], ls=v["ls"], lw=v["lw"], label="primitive: %s" % k) for k, v in styles.items()]
    hd += [Patch(fc=(1, 1, 1), ec="#999999", label="map: free"), Patch(fc=(0.66, 0.66, 0.66), label="map: occupied"),
           Patch(fc=(0.45, 0.45, 0.45), label="map: firmly occupied"),
           Patch(fc=(0.86, 0.86, 0.86), hatch="////", ec="#999999", label="map: unknown"),
           Patch(fc="#d9c9a3", alpha=0.5, label="lab carpet"), Patch(fc="#a8885e", alpha=0.5, label="hallway carpet")]
    h2, l2 = ax.get_legend_handles_labels()
    ax.legend(hd + h2, [h.get_label() for h in hd] + l2, loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=6.5)
    ax.set_xlim(lo[1], hi[1])
    ax.set_ylim(hi[0], lo[0])
    ax.set_aspect("equal")
    ax.set_xlabel("y, east (m)")
    ax.set_ylabel("x, south (m)")
    st = world["stats"]
    src = world["sources"][0]
    ax.set_title("%s: %d primitives (labels: id, height in cm; ? = height assumed, e = estimated from the "
                 "keyframes)\nroom from %s snap %d; "
                 "hallway assumed" % (world["name"], st["primitives"], src["map_id"], src["snap"]), fontsize=8)
    ax.grid(alpha=0.2, lw=0.4)
    fig.tight_layout()
    pathlib.Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=170, bbox_inches="tight")
    plt.close(fig)


# ======================================================================================================== check
def check(world, compile_model=True):
    """Sanity numbers and pass/fail lines: [(ok, text)], numbers."""
    res = []
    num = {}
    prims = world["primitives"]
    try:
        validate(world)
        res.append((True, "schema %s valid" % world["schema"]))
    except ValueError as e:
        res.append((False, "schema: %s" % e))
    by = {}
    for p in prims:
        by.setdefault(p["kind"], {}).setdefault(p["basis"], 0)
        by[p["kind"]][p["basis"]] += 1
    num["by_kind_basis"] = by
    n_lab = sum("hallway" not in p["label"] for p in prims)
    num["primitives"] = len(prims)
    res.append((n_lab <= CAP_LAB and len(prims) <= CAP_ALL,
                "primitives: %d in the lab (cap %d), %d with the hallway (cap %d)" % (n_lab, CAP_LAB, len(prims),
                                                                                       CAP_ALL)))
    sp = spawn_points(world)
    num["spawn_m2"] = world["spawn"]["area_m2"]
    res.append((len(sp) > 0, "spawn set: %d cells, %.2f m2 (>= %.2f m clear)" % (len(sp), world["spawn"]["area_m2"],
                                                                                 world["spawn"]["clearance_m"])))
    # spawn clearance, recomputed exactly
    low = [p for p in prims if p["bottom"] < BIPED_TOP]
    if len(sp):
        dmin = np.min([footprint_dist(p, sp) for p in low], axis=0)
        bad = int((dmin < world["spawn"]["clearance_m"] - CELL * 0.75).sum())
        res.append((bad == 0, "spawn cells closer than the clearance (less a cell's rounding) to a primitive: %d" % bad))
    # home marker
    hp = np.array(world["home_marker"]["polygon"])
    hs = np.concatenate([hp, (hp + np.roll(hp, 1, 0)) / 2, hp.mean(0, keepdims=True)])
    hit = [p["id"] for p in prims if p["bottom"] < BIPED_TOP and (footprint_dist(p, hs) <= 0).any()]
    res.append((not hit, "primitives on the home marker: %s" % (hit or "none")))
    dh = np.min([footprint_dist(p, hs).min() for p in low]) if low else float("inf")
    num["home_clearance_m"] = round(float(dh), 3)
    res.append((dh >= 0.2, "home marker's clearance to the nearest primitive: %.2f m" % dh))
    # the rover's path
    rp = world["rover_path"]
    P = densify([np.array(pl) for pl in rp["polylines"] if len(pl)])
    if rp["stations"]:
        P = np.r_[P, np.array(rp["stations"])]
    hitp = [p["id"] for p in prims if p["bottom"] < rp.get("rover_top_m", ROVER_TOP) and p["height"] > 0.02 and
            len(P) and (footprint_dist(p, P) < rp["half_width_m"] - 1e-6).any()]
    res.append((not hitp, "primitives (taller than 2 cm, bottom below the rover's top) on the rover's path "
                          "buffered %.2f m: %s" % (rp["half_width_m"], hitp or "none")))
    ncab = sum(1 for p in prims if p["group"] == "cable" and p["source"].get("crosses_rover_path"))
    num["cables_on_path"] = ncab
    # passages: the widest disc that gets from the spawn set to the hallway's far end; the doorway's clear width
    allp = np.array([q for p in prims for q in footprint_polygon(p)])
    res_m = 0.02
    lo = allp.min(0) - 0.1
    nx, ny = (np.ceil((allp.max(0) + 0.1 - lo) / res_m)).astype(int)
    B = raster_blocked(prims, lo[0], lo[1], nx, ny, res_m)
    from scipy import ndimage
    D = ndimage.distance_transform_edt(~B) * res_m
    res.append((not _spawn_leaks(B, sp, lo, res_m), "the walls close the world (no free way from the spawn set to "
                                                     "the edge)"))
    if world["doorways"] and world.get("hallway"):
        far = _hall_far_point(world)
        start = sp[np.argmin(np.linalg.norm(sp - world["doorways"][0]["center"], axis=1))] if len(sp) else None
        wmin = _bottleneck(D, lo, res_m, start, far) if start is not None else 0.0
        num["passage_m"] = round(2 * wmin, 3)
        res.append((2 * wmin >= 0.30, "narrowest passage from the spawn set to the hallway's end: %.2f m wide (the "
                                      "widest disc that passes, diameter)" % (2 * wmin)))
    if world["doorways"]:
        dw = world["doorways"][0]
        cw = _door_clear(B, lo, res_m, dw, world)
        num["door_clear_m"] = round(cw, 3)
        res.append((cw >= 0.40, "doorway's clear width on its line: %.2f m (map gap %.2f m, set to %.2f m)" % (
            cw, dw["measured_width_m"], dw["width_m"])))
    if compile_model:
        try:
            m = compile_mjcf(to_mjcf(world))
            num["ngeom"] = int(m.ngeom)
            res.append((True, "the MJCF compiles: %d geoms (%d primitives, %d zones, 1 floor, 3 home marker)" % (
                m.ngeom, len(prims), len(world["floor_zones"]))))
        except Exception as e:                            # noqa: BLE001 - reported as a failed check
            res.append((False, "the MJCF does not compile: %s" % e))
    return res, num


def _spawn_leaks(B, sp, lo, res_m):
    """True when some spawn cell's free region in the raster reaches the raster's border."""
    from scipy import ndimage
    if not len(sp):
        return False
    lab, _ = ndimage.label(~B)
    ii = np.clip(((sp[:, 0] - lo[0]) / res_m).astype(int), 0, B.shape[0] - 1)
    jj = np.clip(((sp[:, 1] - lo[1]) / res_m).astype(int), 0, B.shape[1] - 1)
    ids = set(np.unique(lab[ii, jj])) - {0}
    border = set(np.unique(np.r_[lab[0], lab[-1], lab[:, 0], lab[:, -1]])) - {0}
    return bool(ids & border)


def _hall_far_point(world):
    walls = [p for p in world["primitives"] if p["label"] == "hallway wall (end)"]
    dw = world["doorways"][0]
    if not walls:
        return None
    e = np.array(walls[0]["pos"][:2])
    c = np.array(dw["center"])
    u = (c - e) / max(np.linalg.norm(c - e), 1e-9)
    return e + u * 0.3


def _bottleneck(D, lo, res_m, a, b):
    """The largest r such that a and b are joined through cells with clearance >= r."""
    from scipy import ndimage
    if b is None:
        return 0.0
    ia = tuple(np.clip(((np.asarray(a) - lo) / res_m).astype(int), 0, np.array(D.shape) - 1))
    ib = tuple(np.clip(((np.asarray(b) - lo) / res_m).astype(int), 0, np.array(D.shape) - 1))
    lo_r, hi_r = 0.0, float(min(D[ia], D[ib]))
    for _ in range(25):
        mid = (lo_r + hi_r) / 2
        lab, _ = ndimage.label(D >= mid)
        if lab[ia] and lab[ia] == lab[ib]:
            lo_r = mid
        else:
            hi_r = mid
    return lo_r


def _door_clear(B, lo, res_m, dw, world):
    """The free run along the doorway's line, through its centre (on the wall's middle line)."""
    yaw = dw["axis_yaw"]
    n = np.array([math.cos(yaw), math.sin(yaw)])
    t = np.array([-n[1], n[0]])
    c = np.array(dw["center"]) + n * WALL_T / 2
    best = None
    for off in (-WALL_T / 3, 0.0, WALL_T / 3):        # inside the wall's thickness: the narrowest of three lines
        s = np.arange(-1.0, 1.0, res_m / 2)
        P = c + off * n + s[:, None] * t
        ii = np.clip(((P[:, 0] - lo[0]) / res_m).astype(int), 0, B.shape[0] - 1)
        jj = np.clip(((P[:, 1] - lo[1]) / res_m).astype(int), 0, B.shape[1] - 1)
        free = ~B[ii, jj]
        k0 = len(s) // 2
        if not free[k0]:
            return 0.0
        a = k0
        while a > 0 and free[a - 1]:
            a -= 1
        b = k0
        while b < len(s) - 1 and free[b + 1]:
            b += 1
        w = (b - a + 1) * res_m / 2
        best = w if best is None else min(best, w)
    return best or 0.0


# ======================================================================================================== cli
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build", help="world description from a map archive")
    b.add_argument("--map", required=True, help="a map archive directory (map.json, snap-NNNN.json/.npz)")
    b.add_argument("--snap", type=int, help="snapshot number (default: the highest map revision)")
    b.add_argument("--tiles", help="read the occupancy from this saved revision's tiles.rvmap instead of the npz")
    b.add_argument("--also", help="a second map archive: the hallway's shape (and a registration report)")
    b.add_argument("--also-snap", type=int)
    b.add_argument("--date", help="the build date to record (default today)")
    b.add_argument("--out", required=True)
    for name in ("plot", "mjcf", "render"):
        s = sub.add_parser(name)
        s.add_argument("--world", required=True)
        s.add_argument("--out", required=True)
    b.add_argument("--heights", help="a heights file whose accepted estimates go into the world (apply_heights)")
    hp = sub.add_parser("heights", help="put a heights file's accepted estimates into a world")
    hp.add_argument("--world", required=True)
    hp.add_argument("--heights", required=True)
    hp.add_argument("--out", required=True)
    c = sub.add_parser("check")
    c.add_argument("--world", required=True)
    a = ap.parse_args(argv)

    def heights_into(world, path):
        est = json.loads(pathlib.Path(path).read_text())
        done = apply_heights(world, est, pathlib.Path(path).name)
        print("heights from %s: %s" % (path, ", ".join("%s %.3f m" % (s, est["objects"][s]["height_m"]) for s in done)
                                        or "none accepted"))

    if a.cmd == "heights":
        world = load(a.world)
        heights_into(world, a.heights)
        save(world, a.out)
        print("wrote", a.out)
        return 0

    if a.cmd == "build":
        arch = load_archive(os.path.expanduser(a.map), a.snap, a.tiles and os.path.expanduser(a.tiles))
        hall = reg = None
        if a.also:
            arch2 = load_archive(os.path.expanduser(a.also), a.also_snap)
            hall = hallway_shape(arch2)
            if hall is not None:
                b_room = hall["room"].contains(*hall["grid"].centers())
                reg = register(arch["occ"], hall["grid"], hall["reach"] & b_room)
        name = pathlib.Path(a.out).stem
        args = [x for x in (argv if argv is not None else sys.argv[1:])]
        world = build_world(arch, hall, name=name, date=a.date, args=args)
        if reg is not None:
            room = world["room"]
            th = math.radians(reg["deg"])
            corners = np.array(room["corners"])
            moved = corners @ rot(th).T + [reg["dx"], reg["dy"]]
            disp = float(np.linalg.norm(moved - corners, axis=1).max())
            hd = np.array(hall["door_center"])
            hd_in_a = rot(th) @ hd + [reg["dx"], reg["dy"]]
            ad = np.array(world["doorways"][0]["center"]) if world["doorways"] else None
            reg.update(max_corner_displacement_m=round(disp, 3),
                       second_map_doorway_in_first_m=_r(hd_in_a, 3),
                       doorway_disagreement_m=round(float(np.linalg.norm(hd_in_a - ad)), 3) if ad is not None else None,
                       decision=("the two maps disagree by more than 0.15 m: the room is the first map's alone; the "
                                 "hallway is an ASSUMED extension through its doorway, with the second map's width and "
                                 "length") if disp > 0.15 else "registered within 0.15 m",
                       first=world["sources"][0]["map_id"], second=hall["map_id"], second_snap=hall["snap"])
            world["registration"] = reg
            world["sources"][1].update(_source(arch2, "hallway shape"))
        if a.heights:
            heights_into(world, a.heights)
        save(world, a.out)
        st = world["stats"]
        print("wrote %s: %d primitives (%d in the lab), by kind/basis %s; spawn %.2f m2; excluded %d" % (
            a.out, st["primitives"], st["primitives_lab"], st["by_kind_basis"], st["spawn_m2"], st["excluded"]))
        print("room %.2f x %.2f m at %.1f deg; doorway %s; outline %s" % (
            st["room_m"][0], st["room_m"][1], st["room_yaw_deg"], json.dumps(world["doorways"]), json.dumps(st["outline"])))
        if world["registration"]:
            print("registration:", json.dumps(world["registration"]))
        return 0
    world = load(a.world)
    if a.cmd == "plot":
        plot(world, a.out)
        print("wrote", a.out)
    elif a.cmd == "mjcf":
        pathlib.Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        xml = to_mjcf(world)
        compile_mjcf(xml)
        pathlib.Path(a.out).write_text(xml)
        print("wrote", a.out)
    elif a.cmd == "render":
        r = render(world, a.out)
        print("wrote %s (GL renderer: %s)" % (a.out, r))
    elif a.cmd == "check":
        res, num = check(world)
        for ok, txt in res:
            print("%s  %s" % ("ok  " if ok else "FAIL", txt))
        print("by kind and basis:", json.dumps(num["by_kind_basis"]))
        return 0 if all(ok for ok, _ in res) else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
