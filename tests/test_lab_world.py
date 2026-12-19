"""sim/lab_world.py (#419): the lab's world description, built from the rover's saved map.

The readers and the extraction run on small synthetic maps made here (never on rover data); the committed world,
sim/worlds/lab_2026_12.json, must pass `check` and compile in MuJoCo.
"""
import copy
import json
import math
import os
import struct
import sys
import zlib

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
os.environ.setdefault("MUJOCO_GL", "disabled")

import lab_world as W  # noqa: E402

WORLD = os.path.join(HERE, "..", "sim", "worlds", "lab_2026_12.json")


# ---------------------------------------------------------------------------------------------------- fixtures
def rvmap_bytes(tiles, cell=0.05, side=64, revision=7, corrupt=None):
    """A saved map file as rover-bot's map_store.hpp writes it (written here from its documented format)."""
    head = b"RVMAP\0\0\1" + struct.pack("<IfIIQ", 1, cell, side, len(tiles), revision)
    recs = b""
    for k, ((tx, ty), t) in enumerate(sorted(tiles.items(), key=lambda kv: (kv[0][1], kv[0][0]))):
        body = struct.pack("<iiQ", tx, ty, revision) + np.asarray(t, np.int8).tobytes()
        crc = zlib.crc32(body)
        if corrupt == k:
            crc ^= 1
        recs += body + struct.pack("<I", crc)
    return head + recs + b"RVEND\0\0\0" + struct.pack("<I", zlib.crc32(head))


def synthetic_room():
    """A 3.0 x 3.0 m room (inner faces x -0.5..2.5, y -1.5..1.5) drawn as the rover's map draws one: free floor,
    walls as occupied cells, a 0.6 m doorway in the south wall (y -1.2..-0.6) with free floor 0.7 m beyond it, and
    two blobs of occupied cells inside. Returns (grid [ix, iy] int8, x0, y0)."""
    x0, y0 = -30, -50                                    # cells: x from -1.5 m, y from -2.5 m
    nx, ny = 110, 100
    v = np.zeros((nx, ny), np.int8)

    def box(xa, xb, ya, yb, val):
        ia, ib = int(round(xa / 0.05)) - x0, int(round(xb / 0.05)) - x0
        ja, jb = int(round(ya / 0.05)) - y0, int(round(yb / 0.05)) - y0
        v[ia:ib, ja:jb] = val

    box(-0.5, 2.5, -1.5, 1.5, -20)                       # the floor
    box(-0.6, -0.5, -1.6, 1.6, 30)                       # north wall
    box(2.5, 2.6, -1.6, 1.6, 30)                         # south wall ...
    box(2.5, 2.6, -1.2, -0.6, -20)                       # ... with the doorway
    box(2.6, 3.2, -1.2, -0.6, -20)                       # floor beyond it
    box(-0.5, 2.5, -1.6, -1.5, 30)                       # west wall
    box(-0.5, 2.5, 1.5, 1.6, 30)                         # east wall
    box(0.9, 1.1, 0.7, 0.9, 12)                          # blob A, 4 x 4 cells at (1.0, 0.8)
    box(0.4, 0.55, -1.0, -0.7, 12)                       # blob B, 3 x 6 cells at (0.475, -0.85)
    return v, x0, y0


def write_archive(d, v, x0, y0, objects=(), stations=((0.0, 0.0),), trail=((0, 0), (0, 0))):
    """A map archive directory (map.json, snap-0001.json, snap-0001.npz) holding grid v [ix, iy]."""
    d.mkdir(parents=True, exist_ok=True)
    nx, ny = v.shape
    (d / "map.json").write_text(json.dumps({"map_id": "map-test", "cell_m": 0.05, "began_at_home": True}))
    meta = {
        "map_id": "map-test", "map_name": "test", "revision": 5, "time_ns": 100, "time_utc": "2026-12-18T00:00:00Z",
        "cell_m": 0.05, "home": {"began_at_home": True, "evidence": "test"}, "labeller": "none",
        "layers": {"occupancy": {"shape": [ny, nx], "x0": x0, "y0": y0, "type": "int8"},
                   "stuck": {"shape": [1, 2], "x0": 10, "y0": 4, "type": "uint8"}},
        "objects": [dict(o) for o in objects],
        "stations": [{"id": k, "x": x, "y": y, "yaw": 0.0} for k, (x, y) in enumerate(stations)],
        "trail": {"first_stamp_ns": 1, "x_mm": [int(p[0] * 1000) for p in trail],
                  "y_mm": [int(p[1] * 1000) for p in trail]},
    }
    (d / "snap-0001.json").write_text(json.dumps(meta))
    np.savez(d / "snap-0001.npz", occupancy=v.T.copy(), stuck=np.array([[1, 0]], np.uint8))
    return d


def obj(i, label, x, y, size=0.3, h=0.25, conf=0.95, yaw=0.0, kf=8):
    return {"id": i, "label": label, "x_m": x, "y_m": y, "size_x_m": size, "size_y_m": size, "height_m": h,
            "yaw_rad": yaw, "confidence": conf, "keyframe_ids": list(range(kf))}


@pytest.fixture(scope="module")
def synth(tmp_path_factory):
    v, x0, y0 = synthetic_room()
    d = write_archive(tmp_path_factory.mktemp("arch") / "map-test", v, x0, y0,
                      objects=[obj(1, "cardboard box", 1.0, 0.8), obj(2, "dog", 1.5, -0.2),
                               obj(3, "cable", 1.6, 0.6, size=0.4, yaw=0.5), obj(4, "book", 0.3, 0.3),
                               obj(5, "chair", 4.5, 0.0)],
                      stations=[(0.0, 0.0), (1.8, 0.0)], trail=[(0.0, 0.0), (1.8, 0.0), (1.8, -0.4)])
    arch = W.load_archive(d)
    world = W.build_world(arch, name="synthetic", date="2026-12-18",
                          door_hint=dict(side="south", lateral=-0.9, tol=0.8))
    return arch, world


# ---------------------------------------------------------------------------------------------------- readers
def test_rvmap_reader(tmp_path):
    a = np.zeros((64, 64), np.int8)
    b = np.zeros((64, 64), np.int8)
    a[5, 3] = 40          # tile (0, 0), row (y) 5, column (x) 3
    b[10, 20] = -30       # tile (-1, 2), row 10, column 20
    p = tmp_path / "tiles.rvmap"
    p.write_bytes(rvmap_bytes({(0, 0): a, (-1, 2): b}))
    tiles, cell, side, skipped = W.load_rvmap(p)
    assert side == 64 and abs(cell - 0.05) < 1e-6 and skipped == 0
    assert set(tiles) == {(0, 0), (-1, 2)}
    g = W.tiles_to_grid(tiles, side, cell)
    # cell (cx, cy) covers [cx * cell, (cx + 1) * cell): tile (0, 0)'s (3, 5) is centred at (0.175, 0.275)
    ix, iy = g.index(0.175, 0.275)
    assert g.v[ix, iy] == 40
    ix, iy = g.index((-64 + 20 + 0.5) * 0.05, (128 + 10 + 0.5) * 0.05)
    assert g.v[ix, iy] == -30
    assert (g.v != 0).sum() == 2


def test_rvmap_reader_refuses_and_skips(tmp_path):
    t = {(0, 0): np.ones((64, 64), np.int8), (1, 0): np.ones((64, 64), np.int8)}
    p = tmp_path / "bad.rvmap"
    p.write_bytes(rvmap_bytes(t, corrupt=1))
    tiles, _, _, skipped = W.load_rvmap(p)
    assert skipped == 1 and len(tiles) == 1
    raw = bytearray(rvmap_bytes(t))
    raw[-1] ^= 0xFF                                       # the footer's CRC of the header
    p.write_bytes(bytes(raw))
    with pytest.raises(ValueError):
        W.load_rvmap(p)
    p.write_bytes(rvmap_bytes(t)[:-5])
    with pytest.raises(ValueError):
        W.load_rvmap(p)


def test_archive_reader(synth):
    arch, _ = synth
    g = arch["occ"]
    assert g.shape == (110, 100) and (g.x0, g.y0) == (-30, -50)
    ix, iy = g.index(1.0, 0.8)                            # inside blob A
    assert g.v[ix, iy] == 12
    ix, iy = g.index(2.55, 0.0)                           # the south wall
    assert g.v[ix, iy] == 30
    assert arch["stuck"].shape == (2, 1) and arch["stuck"].v[0, 0] == 1
    assert len(arch["trails"]) == 1 and np.allclose(arch["trails"][0][-1], [1.8, -0.4])


# ---------------------------------------------------------------------------------------------------- extraction
def test_room_and_doorway(synth):
    _, w = synth
    lx, ly = w["room"]["size"]
    assert abs(lx - 3.0) <= 0.1 and abs(ly - 3.0) <= 0.1, w["room"]
    assert len(w["doorways"]) == 1
    d = w["doorways"][0]
    assert d["side"] == "south" and abs(d["width_m"] - 0.6) <= 0.1
    assert abs(d["center"][1] - (-0.9)) <= 0.1
    south = sorted((p for p in w["primitives"] if p["label"] == "wall (south)"), key=lambda p: p["pos"][1])
    assert len(south) == 2
    gap_lo = south[0]["pos"][1] + south[0]["size"][1] / 2
    gap_hi = south[1]["pos"][1] - south[1]["size"][1] / 2
    assert abs(gap_lo - (-1.2)) <= 0.1 and abs(gap_hi - (-0.6)) <= 0.1
    assert all(p["basis"] == "measured" for p in w["primitives"]
               if p["group"] == "wall" and "hallway" not in p["label"])
    # no hallway map given: an assumed stub closes the doorway (the check's enclosure test passes, below)
    stub = [p for p in w["primitives"] if "hallway" in p["label"]]
    assert len(stub) == 3 and all(p["basis"] == "assumed" for p in stub) and w["hallway"]["stub"]


def test_two_blobs_two_boxes(synth):
    _, w = synth
    things = [p for p in w["primitives"] if p["group"] in ("furniture", "clutter")]
    assert len(things) == 2, [p["label"] for p in things]
    a = min(things, key=lambda p: math.dist(p["pos"][:2], (1.0, 0.8)))
    b = min(things, key=lambda p: math.dist(p["pos"][:2], (0.475, -0.85)))
    assert a is not b
    assert math.dist(a["pos"][:2], (1.0, 0.8)) <= 0.15 and math.dist(b["pos"][:2], (0.475, -0.85)) <= 0.15
    assert a["label"] == "cardboard box" and a["height"] == pytest.approx(0.25)
    assert a["basis_detail"]["height"] == "labelled"
    assert b["label"] == "unlabelled" and b["height"] == pytest.approx(0.30) and b["basis_detail"]["height"] == "assumed"
    cab = [p for p in w["primitives"] if p["group"] == "cable"]
    assert len(cab) == 1 and cab[0]["kind"] == "capsule" and cab[0]["size"][0] < 0.005
    ex = {e["label"]: e["reason"] for e in w["excluded"]}
    assert "dog" in ex and "book" in ex and "outside" in ex["chair"]


def test_nothing_on_the_rover_path(synth):
    _, w = synth
    res, num = W.check(w)
    assert all(ok for ok, _ in res), [t for ok, t in res if not ok]
    assert num["spawn_m2"] > 4.0


def test_clear_of_path_shrinks_or_drops():
    P = np.c_[np.linspace(-1, 1, 81), np.zeros(81)]       # a path along x through y = 0
    box = W.make_box("b", 0.0, 0.2, 0.4, 0.4, 0.3)        # its south half within 0.12 of the path
    q = W.clear_of_path(box, P)
    assert q is not None and q is not box
    assert (W.footprint_dist(q, P) >= W.ROVER_HALF_W - 1e-9).all()
    assert W.clear_of_path(W.make_box("c", 0.0, 0.0, 0.4, 0.4, 0.3), P) is None
    seat = W.make_box("s", 0.0, 0.0, 0.4, 0.4, 0.05, z0=0.40)
    assert W.clear_of_path(seat, P) is seat               # above the rover: it drove under it


# ---------------------------------------------------------------------------------------------------- schema
def test_schema_round_trip(synth, tmp_path):
    _, w = synth
    p = tmp_path / "w.json"
    W.save(w, p)
    back = W.load(p)
    assert back == json.loads(json.dumps(w))
    assert np.allclose(W.spawn_points(back), W.spawn_points(w))
    cls, x0, y0, cell = W.grid_classes(back)
    assert cls.shape == (110, 100) and set(np.unique(cls)) <= {0, 1, 2, 3}
    for breaker in (lambda x: x.pop("frame"),
                    lambda x: x["primitives"][0].update(basis="guessed"),
                    lambda x: x["primitives"][1].update(id=x["primitives"][0]["id"]),
                    lambda x: x["floor_zones"][0]["friction"].update(basis="measured")):
        bad = copy.deepcopy(back)
        breaker(bad)
        with pytest.raises(ValueError):
            W.validate(bad)


# ---------------------------------------------------------------------------------------------------- the committed world
@pytest.fixture(scope="module")
def committed():
    return W.load(WORLD)


def test_committed_world_checks(committed):
    res, num = W.check(committed)
    assert all(ok for ok, _ in res), [t for ok, t in res if not ok]
    assert num["primitives"] <= W.CAP_ALL
    assert committed["frame"]["x"].startswith("south") and committed["frame"]["y"] == "east"
    assert all(z["friction"]["basis"] == "assumed" for z in committed["floor_zones"])


def test_committed_mjcf_compiles(committed):
    m = W.compile_mjcf(W.to_mjcf(committed))
    assert m.ngeom == len(committed["primitives"]) + len(committed["floor_zones"]) + 1 + 3
