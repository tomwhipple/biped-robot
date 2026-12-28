"""Every screw of torso v9 fits the joint it is drawn in (cad/v6/torso_screws_v9.py, #405).

The stacks are measured in the parts' solids, so these fail when a plate, a
boss or a hole changes and its screw does not. One joint of the pelvis has no
seat as drawn (OPEN): a strict expected failure, so the mark has to go when it
is corrected.
"""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "cad", "v6"))
sys.path.insert(0, os.path.join(HERE, "..", "cad"))

pytest.importorskip("build123d")
import torso_screws_v9 as X  # noqa: E402

T, V = X.T, X.V

OPEN = {
    "cell ceilings, up into the frame": "the window for the servo's back-cover platform takes the ceiling the heads seat on",
}
JOINTS = list(dict.fromkeys(s["joint"] for s in X.SCREWS()))


@pytest.fixture(scope="module")
def solids():
    return X.solids()


def screws(joint, **change):
    return [{**s, **change} for s in X.SCREWS() if s["joint"] == joint]


def problems(joint, S, **change):
    return [p for s in screws(joint, **change) for p in X.measure(s, S)["problems"]]


@pytest.mark.parametrize("joint", [pytest.param(j, marks=pytest.mark.xfail(strict=True, reason=OPEN[j])) if j in OPEN else j
                                   for j in JOINTS])
def test_screw_fits(joint, solids):
    assert not problems(joint, solids)


def test_a_rib_through_an_insert_hole_is_found(solids):
    """The pelvis's ribs once filled the holes beside them: half of a foot's, all but 0.5 of a tray screw's."""
    y, z = T.TRAY_P[0]
    x0 = T.PEL_X[0]
    S = {**solids, "pelvis_v9": solids["pelvis_v9"] + T.box(x0 + .5, x0 + 7.4, y - 3.4, y + 3.4, T.TRAY_P[1][1] - 3.4, T.ZC - 1)}
    for joint in ("frame's feet, down into the pelvis", "tray to the pelvis"):
        assert any("blocked" in p for p in problems(joint, S)), joint


@pytest.mark.parametrize("length", [4.0, 8.0])
def test_another_length_does_not_fit(length, solids):
    """An x 4 has too little thread, an x 8 bottoms out: the tray, the deck, the panel, the cover."""
    for joint in ("tray to the bulkhead", "deck to the frame", "switch panel to the frame", "front cover to the frame"):
        assert problems(joint, solids, length=length), joint


def test_a_thicker_plate_is_found(solids):
    """1.5 mm more deck under the heads leaves an x 6 too little thread."""
    sc = screws("deck to the frame")[0]
    (x, y, z) = sc["pos"]
    pad = T.cyl_z(5.0, z - 0.01, z + 1.5, x, y) - T.cyl_z(T.CLR / 2, z - 1, z + 2, x, y) - T.csk_z(x, y, z + 1.5, 1)
    S = {**solids, "roof_v9": solids["roof_v9"] - T.csk_z(x, y, z, 1) + pad}
    bad = X.measure({**sc, "pos": (x, y, z + 1.5)}, S)["problems"]
    assert any("of thread" in p for p in bad), bad


def test_a_shallower_hole_is_found(solids):
    sc = screws("front cover to the frame")[0]
    (x, y, z) = sc["pos"]
    plug = T.cyl_x(T.INS_D / 2, T.XF - T.INS_DEPTH, T.XF - 3.0, y, z)
    bad = X.measure(sc, {**solids, "frame_v9": solids["frame_v9"] + plug})["problems"]
    assert any("deep, the insert" in p for p in bad) and any("the tip is" in p for p in bad), bad


def test_every_insert_has_its_screw():
    """31 M2.5 inserts and one M3 (docs/bom.md, docs/assembly.md section 7)."""
    n = [s["size"] for s in X.SCREWS() if s["thread"] == "insert"]
    assert (n.count("M2.5"), n.count("M3")) == (31, 1)
