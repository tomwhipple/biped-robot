"""Heights estimated from the rover's keyframes (#419): sim/worlds/lab_2026_12_heights.json and
lab_world.apply_heights(). The estimates themselves come from images that never leave the lab's network; here only
their numbers and how they go into the world are checked."""
import copy
import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
os.environ.setdefault("MUJOCO_GL", "disabled")

import lab_world as W  # noqa: E402
import world_geoms as WG  # noqa: E402

WORLD = os.path.join(HERE, "..", "sim", "worlds", "lab_2026_12.json")
HEIGHTS = os.path.join(HERE, "..", "sim", "worlds", "lab_2026_12_heights.json")


@pytest.fixture(scope="module")
def world():
    return W.load(WORLD)


@pytest.fixture(scope="module")
def est():
    with open(HEIGHTS) as f:
        return json.load(f)


def by_stem(world):
    out = {}
    for p in world["primitives"]:
        out.setdefault(p["id"].split("_")[0], []).append(p)
    return out


def test_the_committed_world_carries_the_accepted_estimates(world, est):
    objs = by_stem(world)
    accepted = {s for s, e in est["objects"].items() if e["accepted"]}
    assert accepted, "no estimate accepted: the heights file would not be needed"
    for stem, ps in objs.items():
        estimated = [p for p in ps if p["basis_detail"]["height"] == "estimated"]
        if stem not in accepted:
            assert not estimated
            continue
        e = est["objects"][stem]
        (p,) = ps
        h = e["height_m"]
        assert p["height"] == pytest.approx(h) and p["pos"][2] == pytest.approx(h / 2) and p["bottom"] == 0.0
        assert (p["size"][2] if p["kind"] == "box" else p["size"][1]) == pytest.approx(h)
        he = p["source"]["height_estimate"]
        assert he["views"] == e["views"] >= 4 and he["stations"] == e["stations"] >= 3
        assert he["previous_height_m"] == e["previous"]["height_m"] and he["previous_basis"] == e["previous"]["basis"]
        lo, hi = e["range_m"]
        assert lo < h < hi and hi - lo == pytest.approx(2 * (e["spread_m"] + e["systematic_m"]), abs=2e-3)


def test_applying_again_changes_nothing(world, est):
    w2 = copy.deepcopy(world)
    W.apply_heights(w2, est, world["built"]["heights"])
    assert w2 == world


def test_only_the_estimated_object_changes(world, est):
    w2 = copy.deepcopy(world)
    one = dict(est, objects={"c2": dict(accepted=True, height_m=0.4, views=4, stations=3, spread_m=0.01,
                                        systematic_m=0.03, range_m=[0.36, 0.44],
                                        previous=dict(height_m=0.3, basis="assumed"))})
    assert W.apply_heights(w2, one, "x.json") == ["c2"]
    for a, b in zip(world["primitives"], w2["primitives"]):
        if a["id"] != "c2":
            assert a == b
        else:
            assert b["height"] == 0.4 and b["size"][2] == 0.4 and b["pos"][2] == 0.2 and b["pos"][:2] == a["pos"][:2]
            assert b["basis_detail"] == dict(a["basis_detail"], height="estimated")
            assert b["source"]["height_estimate"]["previous_height_m"] == 0.3
    W.validate(w2)


@pytest.mark.parametrize("bad", [
    {"f4": {"height_m": 0.45}},                       # a chair of legs and a seat: not one block
    {"f2": {"height_m": 0.65, "range_m": [0.6, 0.7]}},  # outside the cardboard box's 0.10-0.60 m
    {"zz": {"height_m": 0.3}},                        # not in the world
])
def test_refusals(world, est, bad):
    (stem, over), = bad.items()
    e = dict(accepted=True, height_m=0.3, views=4, stations=3, spread_m=0.01, systematic_m=0.03, range_m=[0.26, 0.34],
             previous=dict(height_m=0.3, basis="labelled"))
    e.update(over)
    with pytest.raises(ValueError):
        W.apply_heights(copy.deepcopy(world), dict(est, objects={stem: e}))
    with pytest.raises(ValueError):
        W.apply_heights(copy.deepcopy(world), dict(est, schema="other"))


def test_the_room_variation_covers_every_estimate(world, est):
    """The varied room draws an estimated height from its label's range: that range holds the estimate +- its
    spread and systematic error."""
    spec = WG.spec_from("lab_2026_12", room_variation=True)
    names = [s["name"] for s in WG.sim_shapes(world, spec["groups"], spec["cable_as"])]
    rv = WG.RoomVariation(world, spec, {n: i for i, n in enumerate(names)}.__getitem__)
    seen = 0
    for k, name in enumerate(rv.names):
        e = est["objects"].get(name)
        if e and e["accepted"]:
            lo, hi = e["range_m"]
            assert rv.h_lo[k] <= lo and hi <= rv.h_hi[k], (name, rv.h_lo[k], rv.h_hi[k], lo, hi)
            assert rv.h0[k] == pytest.approx(e["height_m"])
            seen += 1
    assert seen == sum(e["accepted"] for e in est["objects"].values())
