"""The get-up guard's rule replayed over collect.py's episodes (#454; the rule: getup/getup.h).

    .venv/bin/python experiments/policy/getup-guard/analyse.py build/getup-guard [--dev 45] [--hold 1.0] [--late 2.0]

Per condition: episodes that stood / that did not; for those that stood, the largest angle between the
torso's gravity direction and the reference's, and the longest time past the limit; for those that did not, how
many the rule stops and when. The rule judges the episode while it has not stood:
  off-reference   the angle past --dev deg continuously for --hold s
  no stand        --late s after the reference's last frame, still not standing
"""
import argparse
import glob
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
DT = 0.02


def gravity(q):
    """The world's up axis in the body frame, from (n, 4) wxyz quaternions: independent of the heading."""
    w, x, y, z = q.T
    return np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)


def longest(mask):
    best = run = 0
    for m in mask:
        run = run + 1 if m else 0
        best = max(best, run)
    return best * DT


_REF = {}


def reference(z):
    """The gravity track of the recording episode file z played (a file from before collect.py kept its name:
    the v6ar profile's)."""
    npz = str(z["ref"]) if "ref" in z.files else "getup_ref_v6ar_fwd_supine.npz"
    if npz not in _REF:
        _REF[npz] = gravity(np.load(os.path.join(ROOT, "sim", npz))["qpos"][:, 3:7])
    return _REF[npz]


def judge(r, R, dev=45.0, hold=1.0, late=2.0):
    """An episode's rows against the reference's gravity R: (ticks until it stands, angle per tick,
    the trip (which, seconds) or None)"""
    k, rec = r[:, 0].astype(int), r[:, 12] > 0.5
    ang = np.degrees(np.arccos(np.clip((gravity(r[:, 8:12]) * R[k]).sum(1), -1, 1)))
    n = int(np.argmax(rec)) if rec.any() else len(r)        # judged ticks: until it stands
    last, run = len(R) - 1, 0
    for i in range(n):
        run = run + 1 if ang[i] > dev else 0
        if run * DT >= hold:
            return n, ang, ("off", i * DT)
        if k[i] == last and i - int(np.argmax(k == last)) >= late / DT:
            return n, ang, ("late", i * DT)
    return n, ang, None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dir")
    ap.add_argument("--dev", type=float, default=45.0)
    ap.add_argument("--hold", type=float, default=1.0)
    ap.add_argument("--late", type=float, default=2.0)
    a = ap.parse_args()
    groups = {}
    for p in sorted(glob.glob(os.path.join(a.dir, "*.npz"))):
        c, scene, seed = os.path.basename(p)[:-4].split("__")
        groups.setdefault((c, scene), []).append((seed, np.load(p)))
    print(f"rule: > {a.dev:g} deg for {a.hold:g} s, or not standing {a.late:g} s after the last frame")
    for (c, scene), eps in groups.items():
        good, bad = [], []
        for seed, z in eps:
            r = z["rows"]
            if r.shape[1] < 13:
                continue
            n, ang, trip = judge(r, reference(z), a.dev, a.hold, a.late)
            ang_j = ang[:n]
            row = (seed, ang_j.max(), longest(ang_j > a.dev), longest(ang_j > 30), trip, n * DT,
                   float(r[-1, 7]))
            (good if bool(z["success"]) else bad).append(row)
        s = f"{c:20s} {scene[8:14]} stood {len(good)}/{len(eps)}"
        if good:
            s += (f" | stood: max {max(g[1] for g in good):.0f} deg, past limit {max(g[2] for g in good):.2f} s,"
                  f" past 30 deg {max(g[3] for g in good):.2f} s, tripped {sum(g[4] is not None for g in good)}")
        if bad:
            s += " | failed: " + " ".join(
                (f"{b[4][0]}@{b[4][1]:.0f}" if b[4] else f"NONE(max {b[1]:.0f}, stood@{b[5]:.0f}, end z {b[6]:.2f})")
                for b in bad)
        print(s)


if __name__ == "__main__":
    main()
