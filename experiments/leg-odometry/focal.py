#!/usr/bin/env python3
"""Pin the overhead camera's focal length from the standing robot, without using the odometry (#88).

    python experiments/leg-odometry/focal.py build/leg-odometry/data

The tracker takes f from the coplanarity of two board tags, a shallow minimum (+-20 %). A wrong f tilts the
board's plane, and then the standing torso's height changes with its place on the board. The encoders know that
height (leg_fk and the IMU's tilt, both feet down), so the right f is the one at which tracker height minus
encoder height does not depend on x or y. Printed per f, over the first and last 1.5 s of every run in which the
torso stands still: that slope, the RMS of the difference after a constant, and the net travel between a run's two
rests relative to the tracker's own f (how much the truth's scale moves with f).
"""
from __future__ import annotations

import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "link"))
import leg_odom as L  # noqa: E402
import truth  # noqa: E402

REST_S, STILL_MM = 1.5, 2.0


def fk_height(q, quat):
    left, right = L.LegOdom(flex=0.0).soles(q, quat, [0.0] * 12)[0]
    return -0.5e3 * (left[2] + right[2])


def rests(path):
    """[(which end, frames' detections, encoder height mm)], and detections for the calibration."""
    D = np.load(path.replace(".tags.json", ".flight.npz"))
    if np.degrees(np.hypot(D["roll"], D["pitch"])).max() > 25.0 or len(D["t_utc"]) < 1000:
        return None
    t, dets = truth.detections(path)
    ti = D["t_utc"] + D["fb_off"]
    both = [d for d in dets if 2 in d and 3 in d][:30]
    out = []
    for lo, hi in ((t[0], t[0] + REST_S), (t[-1] - REST_S, t[-1])):
        k = np.flatnonzero((t >= lo) & (t <= hi))
        i = int(np.argmin(np.abs(ti - 0.5 * (lo + hi))))
        if np.isnan(D["q"][i]).any() or abs(ti[i] - 0.5 * (lo + hi)) > 0.5:
            return None
        out.append(([dets[j] for j in k], fk_height(D["q"][i].tolist(), D["quat"][i].tolist())))
    return (both, out) if both else None


def main():
    runs = {p: rests(p) for p in sorted(glob.glob(os.path.join(sys.argv[1], "*.tags.json")))
            if os.path.exists(p.replace(".tags.json", ".flight.npz"))}
    runs = {p: r for p, r in runs.items() if r}
    base = None
    for f in (None, 900, 950, 1000, 1050, 1100, 1150, 1200, 1300):
        Z, net, fs = [], {}, []
        for p, (both, ends) in runs.items():
            cfg = truth.G.load_config()
            cfg["camera"]["f_px"] = f
            tr = truth.T.Tracker(cfg, (1920, 1080))
            fs.append(tr.calibrate(both)["f_px"])
            e = []
            for dets, h in ends:
                rows = [tr.process(None, 0.0, d) for d in dets if 12 in d and 11 in d]
                P = np.array([[r[k] for k in truth.KEYS[:3]] for r in rows if r.get("x_mm") is not None])
                if len(P) < 2 or P[:, :2].std(0).max() > STILL_MM:
                    break
                e.append((*np.median(P, 0), h))
            if len(e) == 2:
                Z += e
                net[p] = np.array(e[1][:2]) - np.array(e[0][:2])
        Z = np.array(Z)
        e = Z[:, 2] - Z[:, 3]
        A = np.stack([np.ones(len(Z)), (Z[:, 0] - 400) / 1e2, (Z[:, 1] - 500) / 1e2], 1)
        c, *_ = np.linalg.lstsq(A, e, rcond=None)
        if f is None:
            base = net
            print(f"{len(net)} runs; the tracker's own f: median {np.median(fs):.0f}, {min(fs):.0f}..{max(fs):.0f} px; "
                  f"the rests span x {np.ptp(Z[:, 0]):.0f}, y {np.ptp(Z[:, 1]):.0f} mm")
        k = [n for n in net if n in base]
        a, b = np.concatenate([net[n] for n in k]), np.concatenate([base[n] for n in k])
        print(f"f {str(f or 'own'):>5s}: height error {c[0]:6.1f} mm, slope {c[1]:6.2f} (x) {c[2]:6.2f} (y) mm per 100 mm, RMS "
              f"after a constant {e.std():5.2f} mm, after the plane {np.std(e - A @ c):5.2f}; net travel x {a @ b / (b @ b):.3f}",
              flush=True)


if __name__ == "__main__":
    main()
