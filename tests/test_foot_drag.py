"""foot_drag.py's swing window and drag / clearance summary, on made-up traces (no rollout)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "experiments", "policy", "foot-drag"))
import foot_drag as F  # noqa: E402

PH = np.linspace(0.0, 4 * math.pi, 4000, endpoint=False)


def _foot(side, peak_mm):
    """A foot that rises peak * sin over its own swing half and carries the body otherwise."""
    s = np.maximum(0.0, np.sin(PH - F.SWING0[side]))
    return 0.02 + 1e-3 * peak_mm * s, np.where(s * peak_mm > 0.0, 0.0, 1.0)


def test_swing_halves_do_not_overlap():
    for p in PH:
        assert not (F.swinging("L", p) and F.swinging("R", p))
    assert F.swinging("L", 0.5 * math.pi) and F.swinging("R", 1.5 * math.pi)


def test_a_clean_swing_has_no_drag_and_reads_its_height():
    for side in "LR":
        z, load = _foot(side, 20.0)
        drag, clear = F.summary(F.profile(PH, z, load, side))
        assert drag == 0.0 and 19.0 < clear <= 20.0


def test_a_shuffle_reads_as_full_drag():
    for side in "LR":
        z, load = _foot(side, 0.0)
        drag, clear = F.summary(F.profile(PH, z, load, side))
        assert drag == 1.0 and abs(clear) < 1e-9
