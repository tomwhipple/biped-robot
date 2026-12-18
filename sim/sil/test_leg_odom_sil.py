"""The leg odometry (link/leg_odom.py, #88) against the truth: track-player walks in the CPU plant.

The odometry reads the links' own angles here, not the encoders': the plant's hips have roll play past the
encoder and the plant gives no servo load to predict it by, so only the arithmetic is on trial. What is left is
the feet's own slip and roll on the floor. The load term is tested on the robot's numbers (tests/test_leg_odom.py).
"""
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "experiments", "leg-odometry"))


@pytest.mark.slow
@pytest.mark.parametrize("direction, mm, deg", [("fwd", 100.0, None), ("turnL", None, 30.0)])
def test_the_pose_follows_the_torso(direction, mm, deg):
    """6 steps of 4 s. Measured 2026-12-18: at most 6.4 mm (fwd) and 5.2 mm (turnL) off at any tick."""
    import sim_walk
    try:
        w = sim_walk.walk(direction)
    except OSError:
        pytest.skip("libctrl_sil.so not built (make sil)")
    est, true = sim_walk.errors(w)
    assert not w["run"]["fell"]
    assert 1e3 * true[-1, 0] > mm if mm else np.degrees(true[-1, 2]) > deg      # it did walk / turn
    assert 1e3 * np.linalg.norm(est[:, :2] - true[:, :2], axis=1).max() < 10.0
    assert np.degrees(np.abs(est[:, 2] - true[:, 2]).max()) < 0.01
