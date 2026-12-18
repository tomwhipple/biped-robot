"""The overhead tracker's pose of the torso, from extract.py's tag corners (#88).

One camera setup = one focal length and one board pose per run. tools/vision's Tracker fits the pose of the
torso box; this file only feeds it the stored corners, finds the clock lag against the flight record (the
tag roll against the IMU roll) and converts to the estimator's frame: metres, x forward / y left of heading 0.
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools", "vision"))
import tag_track as T  # noqa: E402
import vgeom as G  # noqa: E402

KEYS = ("x_mm", "y_mm", "z_mm", "heading_deg", "pitch_deg", "roll_deg")


def detections(path):
    with open(path) as f:
        rows = json.load(f)
    return np.array([r["t"] for r in rows]), [{int(k): np.array(v) for k, v in r["d"].items()} for r in rows]


def poses(path, f_px=None):
    """(t, (N, 6) x y z mm, heading pitch roll deg, calibration report); NaN where no fresh unambiguous pose.
    The fit is kept next to the corners (<run>.pose_<f>.json) and used again while it is the newer file."""
    cache = path.replace(".tags.json", f".pose_{f_px or 'own'}.json")
    if os.path.exists(cache) and os.path.getmtime(cache) > os.path.getmtime(path):
        with open(cache) as f:
            c = json.load(f)
        return np.array(c["t"]), None if c["P"] is None else np.array(c["P"], float), c["cal"]
    t, P, cal = _poses(path, f_px)
    with open(cache, "w") as f:
        json.dump(dict(t=t.tolist(), P=None if P is None else P.tolist(), cal=cal and {
            k: cal[k] for k in ("f_px", "camera_position_board_mm", "board_rms_px_median")}), f)
    return t, P, cal


def _poses(path, f_px):
    t, dets = detections(path)
    cfg = G.load_config()
    if f_px:
        cfg["camera"]["f_px"] = float(f_px)
    tr = T.Tracker(cfg, (1920, 1080))
    cal = tr.calibrate([d for d in dets if 2 in d and 3 in d][:60])
    if cal is None:
        return t, None, None
    P = np.full((len(t), 6), np.nan)
    for k, (tk, d) in enumerate(zip(t, dets)):
        r = tr.process(None, tk, d)
        if r.get("stale") is False and 12 in r["used_tags"] and not r["ambiguous"]:
            P[k] = [r[n] for n in KEYS]
    return t, P, cal


def to_world(P):
    """(N, 3) x, y (m), yaw (rad) in a right-handed frame with yaw 0 along +x: the board's +y is x, its -x is y
    (vgeom: heading 0 = along +y, counter-clockwise positive)."""
    ok = np.isfinite(P[:, 3])
    yaw = np.full(len(P), np.nan)
    yaw[ok] = np.unwrap(np.radians(P[ok, 3]))
    return np.stack([P[:, 1] * 1e-3, -P[:, 0] * 1e-3, yaw], 1)


def lag(t_vid, roll_vid, t_imu, roll_imu, span=1.0, step=0.01):
    """s to add to the video's times for the tag roll to match the IMU's, and the residual RMS (deg) there."""
    ok = np.isfinite(roll_vid)
    best = None
    for d in np.arange(-span, span + step / 2, step):
        e = roll_vid[ok] - np.interp(t_vid[ok] + d, t_imu, roll_imu)
        r = float(np.sqrt(np.mean((e - np.median(e)) ** 2)))
        if best is None or r < best[1]:
            best = (float(d), r)
    return best
