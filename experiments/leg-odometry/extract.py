#!/usr/bin/env python3
"""The data of every run in runs.json (index_runs.py), as small numeric files in one directory (#88).

    python experiments/leg-odometry/extract.py flight runs.json OUT      # OUT/<run>.flight.npz
    python experiments/leg-odometry/extract.py tags   runs.json OUT -j 6 # OUT/<run>.tags.json

flight: the 50 Hz ticks of the run's window: joint angles (rad, the joint frame, bus order), loads, IMU,
the trim block, and the events. One pass over the session file, seeking past everything else.
tags:   the AprilTag corner pixels of every overhead frame of the window. Numbers only: no frame is kept,
shown or written. The poses are computed from these corners later (truth.py), so the geometry can be
changed without decoding the video again.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "tools", "vision"))
import flight_reader as R  # noqa: E402
import flightrec as F  # noqa: E402

NJ = 12
MIN_COVER = 0.9
STRIDE = 3          # every 3rd frame of 15 Hz: 5 Hz is plenty for a 3-4 s step, and the detector costs 0.2 s a frame


def usable(runs):
    return [r for r in runs if r["video_cover"] > MIN_COVER and r["frec"]]


def flight(runs, out):
    by = {}
    for r in runs:
        by.setdefault(r["frec"], []).append(r)
    for frec, rs in by.items():
        rs.sort(key=lambda r: r["t0"])
        got = {r["run"]: ([], []) for r in rs}
        zero, direction = None, None
        lo, hi = rs[0]["t0"], rs[-1]["t1"]
        with open(frec, "rb") as f:
            assert f.read(len(R.FILE_MAGIC)) == R.FILE_MAGIC
            f.readline()
            while True:
                h = f.read(R.REC.size)
                if len(h) < R.REC.size:
                    break
                n, rx = R.REC.unpack(h)
                t = rx * 1e-6
                if t < lo - 5.0 or t > hi:
                    f.seek(n, 1)
                    continue
                data = f.read(n)
                try:
                    p = F.decode(data)
                except F.DecodeError:
                    continue
                if p["type"] == F.T_HELLO:
                    zero, direction = p["zero"], p["dir"]
                    continue
                for r in rs:
                    if r["t0"] <= t <= r["t1"]:
                        got[r["run"]][0 if p["type"] == F.T_TICK else 1].append((t, p))
        for r in rs:
            ticks, ev = got[r["run"]]
            ticks = [(t, p) for t, p in ticks if p["flags"] & F.TF_FB_READ]
            if len(ticks) < 100:
                print(f"{r['run']}: {len(ticks)} ticks, skipped")
                continue
            ticks.sort(key=lambda x: x[1]["seq"])
            q = np.full((len(ticks), NJ), np.nan)
            goal, load = q.copy(), q.copy()
            for k, (_, p) in enumerate(ticks):
                for j in p["joints"]:
                    b = j["bus"]
                    if b < NJ and j["flags"] & F.JF_FB_OK:
                        q[k, b] = F.steps_to_rad(j["pos"], zero[b], direction[b])
                        load[k, b] = j["load"] * direction[b]
                    if b < NJ and j["flags"] & F.JF_GOAL_VALID:
                        goal[k, b] = F.steps_to_rad(j["goal"], zero[b], direction[b])
            P = [p for _, p in ticks]
            g = lambda fn: np.array([fn(p) for p in P], float)
            np.savez_compressed(
                os.path.join(out, r["run"] + ".flight.npz"), q=q, goal=goal, load=load,
                t_rx=np.array([t for t, _ in ticks]), t_utc=g(lambda p: p["t_utc_us"] * 1e-6),
                t_boot=g(lambda p: p["t_boot_us"] * 1e-6), fb_off=g(lambda p: p["fb_off_us"] * 1e-6),
                imu_age=g(lambda p: p["imu_age_us"] * 1e-6), source=g(lambda p: p["source"]),
                flags=g(lambda p: p["flags"]), gyro=g(lambda p: p["gyro"]), accel=g(lambda p: p["accel"]),
                quat=g(lambda p: p["quat"]), roll=g(lambda p: p["roll"]), pitch=g(lambda p: p["pitch"]),
                bal_state=g(lambda p: p["bal"]["state"]), bal_side=g(lambda p: p["bal"]["side"]),
                ev=np.array([json.dumps(dict(t=t, code=p["code"], a=p["a"], b=p["b"], text=p["text"]))
                             for t, p in ev if p["type"] == F.T_EVENT]))
            print(f"{r['run']}: {len(ticks)} ticks, {len(ev)} events", flush=True)


def tags_one(run, out):
    import cv2
    cv2.setNumThreads(1)
    import tag_track as T
    det = T.make_detector()
    rows = []
    for v in run["video"]:
        for _, t, bgr in T.frames(v, stride=STRIDE, start=run["t0"], end=run["t1"]):
            d = T.detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), det)
            rows.append(dict(t=t, d={str(k): np.round(c, 3).tolist() for k, c in d.items()}))
    with open(os.path.join(out, run["run"] + ".tags.json"), "w") as f:
        json.dump(rows, f)
    n = sum("12" in r["d"] for r in rows)
    return f"{run['run']}: {len(rows)} frames, top tag in {n}"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["flight", "tags"])
    ap.add_argument("runs")
    ap.add_argument("out")
    ap.add_argument("-j", type=int, default=6)
    ap.add_argument("--only", help="comma-separated run names")
    a = ap.parse_args(argv)
    with open(a.runs) as f:
        runs = usable(json.load(f))
    if a.only:
        runs = [r for r in runs if r["run"] in a.only.split(",")]
    os.makedirs(a.out, exist_ok=True)
    if a.what == "flight":
        flight(runs, a.out)
        return 0
    runs = [r for r in runs if not os.path.exists(os.path.join(a.out, r["run"] + ".tags.json"))]
    with ProcessPoolExecutor(a.j) as ex:
        for f in as_completed([ex.submit(tags_one, r, a.out) for r in runs]):
            print(f.result(), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
