"""The get-up guard's joint-tracking rule replayed over collect.py's episodes (#454; the rule: getup/getup.h).

    .venv/bin/python experiments/policy/getup-guard/joints.py build/getup-guard [--deg 30] [--count 4] [--hold 1.0]
    .venv/bin/python experiments/policy/getup-guard/joints.py build/getup-guard --sweep

The rule, until the robot stands: at least --count policy joints more than --deg from the goal written on the
tick before, for --hold s without a break.

Its LEVEL on a get-up is the --deg that would just have tripped it: the largest value the count-th largest error
keeps for --hold s. A get-up that stands must have a level well below --deg; the ratio is the margin.
Printed per condition:
  stood    the highest level before standing, the longest time the rule's condition held, and how many get-ups
           the rule would stop (must be 0)
  failed   when each is stopped, first - last of the seeds: by this rule, and by the attitude rules (analyse.py).
           Seconds after the torque went for the conditions that take it from every joint, else from the start.
--sweep prints, for a grid of counts and holds, the highest level of the get-ups that stood and the slowest catch
of lost torque at a limit of --margin times that level. wrong_phase is left out of it: the firmware picks the
start itself.
"""
import argparse
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyse   # noqa: E402

DT = analyse.DT


class Episode:
    def __init__(self, z, R):
        self.stood = bool(z["success"])
        n, _, trip = analyse.judge(z["rows"], R)
        self.up_s = n * DT                              # when it stood, or the episode's end
        self.attitude_s = None if trip is None else trip[1]
        e = np.degrees(np.abs(z["q"].astype(float) - z["goal"]))[:n]
        self.err = -np.sort(-e, axis=1)                 # deg per tick until it stands, the largest joint first


def load(d):
    """{(condition, start): [Episode]}"""
    R, out = analyse.reference(), {}
    for p in sorted(glob.glob(os.path.join(d, "*.npz"))):
        c, scene, _ = os.path.basename(p)[:-4].split("__")
        out.setdefault((c, scene.split("_")[1]), []).append(Episode(np.load(p), R))
    return out


def level(x, w):
    """per tick t >= w - 1: the least of x over the w ticks that end at t"""
    if len(x) < w:
        return np.zeros(0)
    return np.lib.stride_tricks.sliding_window_view(x, w).min(axis=1)


def trip(ep, deg, count, w):
    """seconds from the start to the trip, or None"""
    hit = np.flatnonzero(level(ep.err[:, count - 1], w) > deg)
    return (int(hit[0]) + w - 1) * DT if len(hit) else None


def lost_at(cond):
    """seconds from the start at which the condition takes the torque of every joint, else None"""
    fixed = dict(release_early=5.0, release_mid=25.0, release_rise=40.0)
    if cond in fixed:
        return fixed[cond]
    return float(cond.split("_")[1]) if cond.startswith("release_") else None


def span(times, t0):
    """'first - last' of the trips that happened, with the count when some did not"""
    hit = [t - t0 for t in times if t is not None]
    if not hit:
        return "none"
    return f"{min(hit):.1f} - {max(hit):.1f}" + ("" if len(hit) == len(times) else f" ({len(hit)}/{len(times)})")


def table(data, deg, count, hold):
    w = round(hold / DT)
    print(f"rule: {count} joints > {deg:g} deg from their goals for {hold:g} s")
    for (c, start), eps in data.items():
        good, bad = [x for x in eps if x.stood], [x for x in eps if not x.stood]
        s = f"{c:20s} {start:6s} stood {len(good)}/{len(eps)}"
        if good:
            s += (f" | stood: level {max(level(x.err[:, count - 1], w).max(initial=0.0) for x in good):4.1f} deg,"
                  f" held {max(analyse.longest(x.err[:, count - 1] > deg) for x in good):.2f} s,"
                  f" tripped {sum(trip(x, deg, count, w) is not None for x in good)}")
        if bad:
            t0 = lost_at(c) or 0.0
            s += (f" | failed: joints {span([trip(x, deg, count, w) for x in bad], t0)},"
                  f" attitude {span([x.attitude_s for x in bad], t0)}")
        print(s)


def sweep(data, margin):
    print(f"limit = {margin:g} x the highest level of a get-up that stood; the catch is the slowest one after all "
          "torque is lost (s), missed / all")
    for count in (2, 3, 4, 5, 6):
        for hold in (0.5, 1.0, 1.5, 2.0):
            w = round(hold / DT)
            best = max((level(x.err[:, count - 1], w).max(initial=0.0), c, s)
                       for (c, s), eps in data.items() for x in eps if x.stood and c != "wrong_phase")
            at = [(trip(x, margin * best[0], count, w), lost_at(c)) for (c, _), eps in data.items()
                  if lost_at(c) is not None for x in eps if x.up_s > lost_at(c)]    # not those that stood before
            hit = [t - t0 for t, t0 in at if t is not None]
            print(f"count {count} hold {hold:g}: level {best[0]:5.1f} ({best[1]} {best[2]}) -> limit "
                  f"{margin * best[0]:5.1f}: slowest {max(hit, default=0.0):5.1f} s, missed {len(at) - len(hit)}/{len(at)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dir")
    ap.add_argument("--deg", type=float, default=30.0)
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--hold", type=float, default=1.0)
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--margin", type=float, default=1.2)
    a = ap.parse_args()
    data = load(a.dir)
    if a.sweep:
        sweep(data, a.margin)
    else:
        table(data, a.deg, a.count, a.hold)


if __name__ == "__main__":
    main()
