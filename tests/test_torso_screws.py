"""Every screw of torso v9 fits the joint it is drawn in (cad/v6/torso_screws_v9.py, #405).

The stacks are measured in the parts' solids, so these fail when a plate, a
boss or a hole changes and its screw does not.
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

JOINTS = list(dict.fromkeys(s["joint"] for s in X.SCREWS()))


@pytest.fixture(scope="module")
def solids():
    return X.solids()


def screws(joint, **change):
    return [{**s, **change} for s in X.SCREWS() if s["joint"] == joint]


def problems(joint, S, **change):
    return [p for s in screws(joint, **change) for p in X.measure(s, S)["problems"]]


@pytest.mark.parametrize("joint", JOINTS)
def test_screw_fits(joint, solids):
    assert not problems(joint, solids)


def test_a_rib_through_a_pilot_is_found(solids):
    """The pelvis's ribs once filled the holes beside them: half of a foot's, all but 0.5 of a tray screw's."""
    y, z = T.TRAY_P[0]
    x0 = T.PEL_X[0]
    S = {**solids, "pelvis_v9": solids["pelvis_v9"] + T.box(x0 + .5, x0 + 7.4, y - 3.4, y + 3.4, T.TRAY_P[1][1] - 3.4, T.ZC - 1)}
    for joint in ("frame's feet, down into the pelvis", "tray to the pelvis"):
        assert any("no pilot" in p or "of thread" in p for p in problems(joint, S)), joint


BODY = ("frame's feet, down into the pelvis", "tray to the pelvis", "tray to the bulkhead", "deck to the frame",
        "switch panel to the frame", "front cover to the frame", "front cover to the pelvis")


def test_the_body_screws_are_the_robots_self_tapper():
    """M2.5 x 8 flat heads, self-tapping (the owner, 2026-12-29): one screw for the whole body."""
    for sc in X.SCREWS():
        if sc["joint"] in BODY or sc["joint"].startswith("bearing housing"):
            assert (sc["size"], sc["head"], sc["length"], sc["thread"]) == ("M2.5", "flat", 8.0, "tap"), sc["name"]


def test_another_length_does_not_fit(solids):
    """An x 4 has too little thread; an x 10 bottoms out wherever the pilot has a floor."""
    for joint in BODY:
        assert problems(joint, solids, length=4.0), joint
        if joint != "switch panel to the frame":                       # its pilot is open below
            assert problems(joint, solids, length=10.0), joint


def test_an_insert_sized_hole_is_found(solids):
    """A self-tapper in a hole drilled for a heat-set insert holds nothing."""
    sc = screws("front cover to the frame")[0]
    (x, y, z) = sc["pos"]
    wide = T.cyl_x(T.INS_D / 2, T.XF - T.PILOT_DEPTH, T.XF + 1, y, z)
    bad = X.measure(sc, {**solids, "frame_v9": solids["frame_v9"] - wide})["problems"]
    assert any("wider than the thread" in p for p in bad), bad


def test_a_shallower_hole_is_found(solids):
    sc = screws("front cover to the frame")[0]
    (x, y, z) = sc["pos"]
    plug = T.cyl_x(T.PILOT_D / 2, T.XF - T.PILOT_DEPTH, T.XF - 3.0, y, z)
    bad = X.measure(sc, {**solids, "frame_v9": solids["frame_v9"] + plug})["problems"]
    assert any("the tip is" in p for p in bad), bad


def test_inserts_hold_the_boards_and_the_door_only():
    """8 M2.5 inserts (the Pi's standoffs, power lite's carrier) and one M3 (the rear door's thumbscrew)."""
    ins = [s for s in X.SCREWS() if s["thread"] == "insert"]
    assert sorted({s["joint"] for s in ins}) == ["Pi to the bulkhead", "power lite and carrier to the frame", "rear door to the switch panel"]
    n = [s["size"] for s in ins]
    assert (n.count("M2.5"), n.count("M3")) == (8, 1)


@pytest.fixture(scope="module")
def reach(solids):
    return X.access(solids)


def test_every_joint_has_its_step(reach):
    assert reach[-1]["step"] == "-" and not reach[-1]["joints"]


def test_a_driver_reaches_every_screw_in_order(reach):
    for r in reach[:-1]:
        assert not r["blocked"], (r["title"], r["blocked"])


def test_what_has_to_wait(reach):
    """The order the guide is written in: these go on only after the screws they would cover."""
    waits = {r["title"]: set(r["waits"]) for r in reach[:-1]}
    assert {"pi4", "general_driver", "roof_v9"} <= waits["the yaw servos up into their cells"]
    assert "roof_v9" in waits["the frame down onto the pelvis"]
    assert "pack" in waits["the battery tray onto the pelvis's aft wall"]
    assert "main_switch" in waits["power lite and the carrier into the back bay"]
    assert "frame_v9" in waits["the protection board in its holder on the carrier"]


def test_a_boss_in_the_drivers_way_is_found(solids):
    """The switch panel's boss once stood behind power lite's upper +y screw."""
    y, z = max(T.PL_HOLES)
    S = {**solids, "frame_v9": solids["frame_v9"] + T.box(T.SWX - 2.5, T.SWX + 4.1, y - 2, y + 4, z - 1, T.TOP - T.W)}
    hit = [r for r in X.access(S) if r.get("blocked")]
    assert [r["title"] for r in hit] == ["power lite and the carrier into the back bay"], hit
