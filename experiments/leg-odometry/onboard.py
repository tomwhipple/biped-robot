#!/usr/bin/env python3
"""The pose the robot computed on board against link/leg_odom.py on the same flight record (#88).

    python experiments/leg-odometry/onboard.py SESSION.frec

A LEG_ODOM=1 image writes its pose into the flight record as `odom` events, 10 a second, each just before the tick
it was computed on (firmware/main/leg_odom.h). This runs Python's odometry over the recorded ticks and compares the
motion since the first event after each reset: one line per reset. The two read the same numbers, so they should
agree to well under a millimetre; more than that is a fault on board, or ticks the recording lost. How good the pose
itself is takes the overhead tracker: evaluate.py, which works from the ticks and so for any image.
"""
from __future__ import annotations

import argparse
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
for d in ("link", "tools"):
    sys.path.insert(0, os.path.join(ROOT, d))
import flight_reader as R  # noqa: E402
import flightrec as F  # noqa: E402
import leg_odom as L  # noqa: E402

IMU_STALE_US = 100000       # leg_odom_feed.h kImuStaleUs
NAN = float("nan")


def inputs(p, cal):
    """One recorded tick as the firmware's loop saw it: (q, quat, load); what it could not use is not a number."""
    q, load = [NAN] * 12, [NAN] * 12
    for j in p["joints"]:
        b = j["bus"]
        if b < 12 and j["flags"] & F.JF_FB_OK:
            zero, direction = cal[b][:2]
            q[b] = F.steps_to_rad(j["pos"], zero, direction)
            load[b] = 1e-3 * j["load"] * direction
    good = p["flags"] & F.TF_IMU_VALID and p["imu_age_us"] < IMU_STALE_US
    return q, (p["quat"] if good else [NAN] * 4), load


def since(a, b):
    """Pose b in pose a's frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]


def compare(s):
    """One dict per reset seen in the session: n events, the on-board and the Python motion since its first one, the
    largest difference on the way (mm, deg), and the firmware's own tick and held counts at its last one."""
    cals, out = R.calibration(s), []
    for boot in {p["boot_id"] for p in s.packets}:
        if boot not in cals:
            continue                    # no HELLO: the steps mean nothing
        o, ev, seg = L.LegOdom(), None, None
        for p in sorted((p for p in s.packets if p["boot_id"] == boot), key=lambda p: p["seq"]):
            if p["type"] == F.T_EVENT and p["code"] == F.EV_ODOM:
                m = re.fullmatch(r"yaw_urad (-?\d+) share_pm -?\d+ ticks (\d+) held (\d+)", p["text"])
                ev = ((1e-6 * p["a"], 1e-6 * p["b"], 1e-6 * int(m[1])), int(m[2]), int(m[3])) if m else None
            if p["type"] != F.T_TICK or not p["flags"] & F.TF_FB_READ:
                continue
            py = o.step(*inputs(p, cals[boot]))
            if ev is None:
                continue
            fw, ticks, held = ev
            ev = None
            if seg is None or ticks < seg["ticks"]:
                seg = dict(boot=boot, n=0, fw0=fw, py0=py, off_mm=0.0, off_deg=0.0)
                out.append(seg)
            a, b = since(seg["fw0"], fw), since(seg["py0"], py)
            seg.update(n=seg["n"] + 1, ticks=ticks, held=held, fw=a, py=b,
                       off_mm=max(seg["off_mm"], 1e3 * math.hypot(a[0] - b[0], a[1] - b[1])),
                       off_deg=max(seg["off_deg"], math.degrees(abs(a[2] - b[2]))))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    s = R.load(ap.parse_args(argv).session)
    rows = compare(s)
    if not rows:
        print("no `odom` events with their ticks: not a LEG_ODOM=1 image, or `rec` was off")
        return 1
    for r in rows:
        x, y, yaw = r["fw"]
        print(f"boot {r['boot']:08x}: {r['n']} poses, net {1e3 * x:.1f} {1e3 * y:.1f} mm {math.degrees(yaw):.2f} deg; "
              f"at most {r['off_mm']:.2f} mm and {r['off_deg']:.3f} deg off Python; "
              f"held {r['held']} of {r['ticks']} ticks")
    return 0


if __name__ == "__main__":
    sys.exit(main())
