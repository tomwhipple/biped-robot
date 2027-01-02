"""What makes a cable trip a fall (#417, docs/design-v6/2027-01-01-walk-correction-scale.md): the foot logs of
sim/walk_room_falls.py run --scen lab_cables --feet DIR, one foot's step at the cable at a time.

  .venv/bin/python sim/walk_cable_feet.py DIR [--like TEXT]      a table per controller (the REF in the file's name)

A STEP AT THE CABLE is one swing of the controller with the stance after it, if the foot's front edge (FRONT ahead of its
toe pads) starts behind the cable or over it and the foot meets or passes the cable. What the cable did to it, first
that fits:
  blocked   in the swing (or the 0.1 s the servos lag behind it) the cable touches the foot ahead of its toe pads and
            the foot travels less than half of what the same foot's last free swing did
  stood on  the cable carries at least a fifth of that foot's load over the stance that follows, or touches it for
            0.2 s of it
  brushed   touched, neither of the above
  clean     not touched
A fall belongs to the last step at the cable that was blocked or stood on and ended at most 1.5 s before the tip
(walk_room_falls.py's tip), so the other two have none by definition. Also printed, for the steps that stood on the cable, where it lay under the foot (0 the
heel pads, 1 the toe pads) against the falls, and the torso's lean over the other foot's next swing.
"""
import argparse
import collections
import glob
import math
import os

import numpy as np

FRONT = 0.035             # m: the sole plate reaches this far ahead of the toe pads' centres (from the contacts seen)
KINDS = ("blocked", "stood on", "brushed", "clean")


def runs_of(mask):
    d = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    return list(zip(d[::2], d[1::2]))


def episode(path):
    z = {k: v for k, v in np.load(path).items()}
    dt, n = float(z["dt"]), len(z["tilt"])
    o = dict(fell=bool(z["fell"]), angle=abs(int(z["angle"])), top=float(z["top"]), steps=[], tip=math.inf, way=None)
    tip = n
    if o["fell"]:
        tip = n - 1
        while tip > 0 and z["tilt"][tip - 1] > 0.25:
            tip -= 1
        o["tip"] = tip * dt
        up = (z["z_toe"][-1] - z["z_heel"][-1]).mean()               # toes up at the end: on its back
        o["way"] = "back" if up > 0.01 else "forward" if up < -0.01 else "side"
    lag = int(round(0.1 / dt))
    for s in (0, 1):
        sw, free = runs_of(z["swing"][:, s] > 0.5), None
        for k, (a, b) in enumerate(sw):
            if b - a < 5 or a >= tip:
                continue
            e = sw[k + 1][0] if k + 1 < len(sw) else min(n, b + int(0.7 / dt))
            b2 = min(b + lag, n)
            go = float(z["d_front"][b2 - 1, s] - z["d_front"][a, s])
            f0, f1 = z["d_front"][a, s] + FRONT, z["d_front"][b2 - 1, s] + FRONT
            cab, st = z["cab"][a:b2, s], slice(min(b2, n - 1), max(min(e, tip + 1), min(b2, n - 1) + 1))
            if not (z["d_rear"][a, s] < 0.0 and f1 > 0.0):
                if cab.max() == 0.0:
                    free = go
                continue
            on, share = float((z["cab"][st, s] > 0).sum() * dt), float(z["cab"][st, s].sum()
                                                                       / max(z["cab"][st, s].sum() + z["floor"][st, s].sum(), 1e-6))
            ahead = (cab > 0) & (z["cab_d"][a:b2, s] > 1.05)
            if ahead.any() and free is not None and go < 0.5 * free:
                kind = "blocked"
            elif share >= 0.2 or on >= 0.2:
                kind = "stood on"
            else:
                kind = "brushed" if cab.max() > 0 or on > 0 else "clean"
            low = np.minimum(z["z_heel"][a:b, s], z["z_toe"][a:b, s])
            over = (z["d_rear"][a:b, s] < 0) & (z["d_front"][a:b, s] + FRONT > 0)
            o["steps"].append(dict(s=s, t=b2 * dt, kind=kind, go=go, free=free or math.nan, share=share, on=on,
                                   apex=float(low.max()), over=float(low[over].max()) if over.any() else math.nan,
                                   front0=f0, toe=float(z["z_toe"][a:b, s].max()), past=float(z["d_rear"][b2 - 1, s] > 0),
                                   where=float(np.median(z["cab_d"][st, s][z["cab"][st, s] > 0])) if on else math.nan,
                                   drag=float(z["floor"][a + lag:b, s].mean()) if b - a > lag else math.nan))
    for x in o["steps"]:                                             # the torso's lean over the other foot's next swing
        i = int(round(x["t"] / dt)) - lag
        nx = [(a, b) for a, b in runs_of(z["swing"][:, 1 - x["s"]] > 0.5) if b > i + 5 and a >= i - 12]
        x["lean"] = [math.degrees(z["tilt"][min(j, n - 1)]) for j in (nx[0][0], nx[0][1] - 1)] if nx else [math.nan] * 2
    o["steps"].sort(key=lambda x: x["t"])
    o["why"] = next((x for x in reversed(o["steps"]) if x["kind"] in KINDS[:2] and x["t"] <= o["tip"] + 0.1
                     and o["tip"] - x["t"] <= 1.5), None) if o["fell"] else None
    return o


def med(v, f=1.0):
    v = [x for x in v if np.isfinite(x)]
    return f"{f * np.median(v):.1f} [{f * np.percentile(v, 25):.1f}, {f * np.percentile(v, 75):.1f}]" if v else "-"


def table(E, name):
    F = [e for e in E if e["fell"]]
    print(f"## {name}: {len(E)} episodes, {len(F)} falls "
          + ", ".join(f"{sum(e['fell'] for e in E if e['angle'] == k)}/{sum(e['angle'] == k for e in E)} at {k} deg" for k in (90, 45))
          + f"; way {dict(collections.Counter(e['way'] for e in F))}")
    print(f"  falls by their step: {dict(collections.Counter(e['why']['kind'] if e['why'] else 'neither' for e in F))}")
    for k in KINDS:
        q = [(e, x) for e in E for x in e["steps"] if x["kind"] == k]
        f = sum(e["why"] is x for e, x in q)
        if q:
            x = [x for _, x in q]
            print(f"  {k:9s} {len(q):4d} steps, {f:3d} falls ({100 * f / len(q):4.1f} %)  apex {med([v['apex'] for v in x], 1000)} mm, over the cable "
                  f"{med([v['over'] for v in x], 1000)} mm, travel {med([v['go'] for v in x], 1000)} of {med([v['free'] for v in x], 1000)} mm, "
                  f"front edge starts at {med([v['front0'] for v in x], 1000)} mm, cable's share of the load {med([v['share'] for v in x])}, "
                  f"under {med([v['where'] for v in x])}, floor in the swing {med([v['drag'] for v in x])} N")
    # steps that fell against steps of the same kind that did not
    for k in KINDS[:2]:
        for lab, sel in (("fell", True), ("held", False)):
            x = [x for e in E for x in e["steps"] if x["kind"] == k and (e["why"] is x) == sel]
            if x:
                print(f"    {k} and {lab}: n {len(x)}, apex {med([v['apex'] for v in x], 1000)} mm, load share {med([v['share'] for v in x])}, under "
                      f"{med([v['where'] for v in x])}, on it {med([v['on'] for v in x])} s, floor in the swing {med([v['drag'] for v in x])} N")
    on = [(x["where"], e["why"] is x, x["lean"]) for e in E for x in e["steps"] if x["kind"] == "stood on"]
    for lo, hi in ((-9, 0), (0, 0.25), (0.25, 0.5), (0.5, 0.75), (0.75, 9)):
        q = [f for w, f, _ in on if lo <= w < hi]
        if q:
            print(f"    stood on, cable at {max(lo, -1):g} to {min(hi, 2):g} of the foot: {len(q):4d} steps, {sum(q)} falls ({100 * np.mean(q):.1f} %)")
    for lab, sel in (("fell", True), ("held", False)):
        q = [v for _, f, v in on if f == sel]
        print(f"    stood on and {lab}: lean over the next step {med([v[0] for v in q])} -> {med([v[1] for v in q])} deg")
    for lo, hi in ((0, 4), (4, 7), (7, 10), (10, 14), (14, 99)):
        x = [(x["kind"], e["why"] is x) for e in E for x in e["steps"] if lo <= 1000 * x["apex"] < hi]
        if x:
            print(f"    apex {lo:2d}-{hi:2d} mm: {len(x):4d} steps, blocked {np.mean([k == 'blocked' for k, _ in x]):.2f}, stood on "
                  f"{np.mean([k == 'stood on' for k, _ in x]):.2f}, falls {np.mean([f for _, f in x]):.3f}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dir", nargs="+")
    p.add_argument("--like", default="")
    p.add_argument("--pool", action="store_true", help="the students together, a table per controller")
    a = p.parse_args()
    G = collections.defaultdict(list)
    for f in sorted(f for d in a.dir for f in glob.glob(os.path.join(d, "*.npz"))):
        run, ref, _ = os.path.basename(f).split("__")
        if a.like in f:
            G["" if a.pool else run.removeprefix("robot_v9_walk_"), ref].append(episode(f))
    for k, E in G.items():
        table(E, " ".join(k))


if __name__ == "__main__":
    main()
