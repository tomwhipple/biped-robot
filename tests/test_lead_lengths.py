"""Pins for cad/v6/lead_lengths.py -- the issue-#77 per-hop lead table.

The numbers the table prints are geometric minima; these tests pin them to
the constants the CAD modules export (so the table cannot rot silently) and
re-check that the script runs. The ASSEMBLY crosscheck (built mocks,
build123d) is run in cad/run_checks.sh / pre-push, not here.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "cad"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "cad", "v6"))

import lead_lengths as LL  # noqa: E402


def test_table_shape():
    rows = LL.rows()
    # 12 leg-branch hops (6 per side, J4 / J6 first) + 5 upper-branch hops
    # (J5 -> neck -> R shoulder -> R elbow, J7 -> L shoulder -> L elbow):
    assert len(rows) == 17
    assert sum(1 for r in rows if r["b"] in ("R elbow", "L elbow")) == 2


# hops longer than a stock lead: the arm's, and three of the four runs from
# power lite's headers through the torso (docs/wiring.md, Servo bus)
LONG = {("R shoulder", "R elbow"), ("L shoulder", "L elbow"), ("J4", "hip yaw"), ("J7", "L shoulder")}


def test_no_hop_exceeds_stock_but_the_known_ones():
    for r in LL.rows():
        need = r["span"] + r["loop"]
        if (r["a"], r["b"]) in LONG:
            assert need > LL.STOCK_LEAD, f"{r['a']} -> {r['b']} is a known long one"
        else:
            assert need <= LL.STOCK_LEAD, f"{r['a']} -> {r['b']} needs {need:.0f} > 150"


def test_torso_hops_fit_a_200_mm_lead():
    """The leads on hand are 200 mm: every run inside the torso fits one, the
    right leg's with 5 mm to spare."""
    for (a, b), span in LL.torso_routes().items():
        assert span <= 200.0, f"{a} -> {b}: {span:.0f}"


def test_arm_hop_is_the_measured_span():
    for r in LL.rows():
        if r["b"] in ("R elbow", "L elbow"):
            assert abs(r["span"] - LL.SHOULDER_ELBOW_SPAN) < 1e-9
            # only the shoulder fold rides this hop: the elbow servo is on
            # the upper arm, so the lead never crosses the elbow
            assert abs(r["loop"] - LL._fold(LL.SHOULDER_FOLD)) < 1e-9


def test_spans_stable():
    # pin a few spans to their current derived values (mm, +-1):
    want = {("hip pitch", "knee"): 110.0, ("knee", "ankle"): 110.0,
            ("J4", "hip yaw"): 195.2, ("J6", "hip yaw"): 122.1, ("J5", "neck"): 147.6,
            ("neck", "R shoulder"): 94.3, ("J7", "L shoulder"): 159.6,
            ("hip yaw", "hip roll"): 68.6, ("hip roll", "hip pitch"): 55.3}
    for r in LL.rows():
        if (r["a"], r["b"]) in want:
            assert abs(r["span"] - want[(r["a"], r["b"])]) < 1.0, \
                f"{r['a']}->{r['b']}: {r['span']}"
