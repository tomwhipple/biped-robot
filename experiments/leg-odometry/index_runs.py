#!/usr/bin/env python3
"""Which track-player runs have a flight record AND overhead video (#88).

    python experiments/leg-odometry/index_runs.py --logs '~/code/robot*/experiments/roll-balance/results' \\
        --cam ~/code/robot/hw_sessions/2026-11-16/vision/cam --frec ~/code/robot/hw_sessions/2026-11-09 -o runs.json

One entry per run log (`track_<local time>.jsonl`, the same file in two worktrees counted once): its UTC
window, the host's arguments, how many steps were decided, the eMeet segments that cover the window and
the flight record open at its start.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools", "vision"))
import implausible as IM  # noqa: E402


def segments(cam):
    """[(t0, t1, mp4)] of the eMeet segments, from their .pts frame times."""
    out = []
    for p in sorted(glob.glob(os.path.join(cam, "emeet_*.pts"))):
        with open(p) as f:
            ts = [float(x) / 1e3 for x in f if x.strip() and not x.startswith("#")]
        if ts and os.path.exists(p[:-4] + ".mp4"):
            out.append((ts[0], ts[-1], p[:-4] + ".mp4"))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", required=True, help="glob of directories that hold track_*.jsonl")
    ap.add_argument("--cam", required=True)
    ap.add_argument("--frec", required=True)
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args(argv)
    segs = segments(os.path.expanduser(a.cam))
    logs = {}
    for d in glob.glob(os.path.expanduser(a.logs)):
        for p in glob.glob(os.path.join(d, "track_*.jsonl")):
            if re.fullmatch(r"track_\d{8}T\d{6}\.jsonl", os.path.basename(p)):
                logs.setdefault(os.path.basename(p), p)
    runs = []
    for name, p in sorted(logs.items()):
        t0, t1 = IM.run_window(p)
        summ = None
        with open(p) as f:
            for line in f:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("summary"):
                    summ = r
        t0, t1 = t0 - 2.0, t1 + 3.0
        vid = [s[2] for s in segs if s[0] <= t1 and s[1] >= t0]
        cover = sum(max(0.0, min(s[1], t1) - max(s[0], t0)) for s in segs) / (t1 - t0)
        runs.append(dict(run=name[:-6], log=p, t0=t0, t1=t1, video=vid, video_cover=round(cover, 3),
                         frec=IM.find_frec(os.path.expanduser(a.frec), t0, t1),
                         note=(summ or {}).get("note"), args=(summ or {}).get("args"),
                         steps=len((summ or {}).get("steps") or [])))
    with open(a.out, "w") as f:
        json.dump(runs, f, indent=1)
    ok = [r for r in runs if r["video_cover"] > 0.9 and r["frec"]]
    print(f"{len(runs)} run logs; {len(ok)} with video over > 90 % of the run and a flight record, "
          f"{sum(r['steps'] for r in ok)} steps")
    return 0


if __name__ == "__main__":
    sys.exit(main())
