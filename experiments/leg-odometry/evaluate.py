#!/usr/bin/env python3
"""The leg odometry (link/leg_odom.py) against the overhead tag tracker, run by run (#88).

    python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --scan
    python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --split held
        [--table out.csv] [--rows] [--flex F] [--f PX]
    python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --sensitivity
    python experiments/leg-odometry/evaluate.py ... --extract track_20261116T174820 experiments/leg-odometry/data/r4_varM_fwd20.json

Each run: the odometry runs over the flight record's ticks from the first one on, the tracker's pose is taken
at its own frame times (shifted by the measured clock lag), and both are put into the frame of the first rest.
Scored on the NET motion between the two rests (the torso sways 80 mm a step, so the ends are where position
means something) and on the path between (the torso relative to the first rest, every tracked frame).

Against, on the same runs:
  no flex  the odometry with the hip servos' load left out (flex 0)
  cmd      the commanded strides summed, in the commanded heading
  cmd+imu  the commanded strides, each turned by the IMU's yaw at that step
  zero     no motion at all
and for the yaw: the IMU's, and the legs' own (the loaded sole taken as not turning).
Held-out split: by run, every other one in time order; --scan picks the flex on "tune" only.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "link"))
import leg_odom as L  # noqa: E402
import truth  # noqa: E402

F_PX = 1025.0           # the overhead camera, from focal.py
REST_S = 1.5            # the window at each end that counts as rest
STILL_MM, STILL_DEG = 2.0, 0.5      # the spread (standard deviation) a standing torso stays under there
FALL_DEG = 25.0


def body_frame(W, ref):
    """(N, 3) poses expressed in the frame of pose `ref`."""
    c, s = np.cos(ref[2]), np.sin(ref[2])
    d = W[:, :2] - ref[:2]
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], W[:, 2] - ref[2]], 1)


def commanded(log):
    """Per step: (dx, dy mm in the robot's frame, commanded turn deg), or None when the log does not say. A
    sideways command moves the feet only on the steps whose swing foot leads that way; the other foot then closes
    up (roll-balance/dwell.py, `out`), so dy counts on every other step."""
    s = _steps(log)
    return s and [(dx, dy if dy * (1 if first == "L" else -1) * (-1) ** k > 0 else 0.0, turn)
                  for first, steps in [s] for k, (dx, dy, turn) in enumerate(steps)]


def _steps(log):
    """(the foot that swings first, the steps as the host logged them)."""
    summ = None
    with open(log) as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue
            if r.get("summary"):
                summ = r
    if not summ or not summ.get("args"):
        return None
    first, cw = summ["args"]["first"], summ.get("cmd_walk")
    if cw:
        return first, [tuple(s["step_mm_deg"]) for s in cw["steps"]]
    d, n = summ["args"]["dir"], summ["args"]["steps"]
    if d == "march":
        return first, [(0.0, 0.0, 0.0)] * n
    mm = float(d.split()[-2]) if "mm)" in d else (15.0 if d.startswith("side") else 20.0)
    v = {"fwd": (mm, 0.0), "back": (-mm, 0.0), "sideL": (0.0, mm), "sideR": (0.0, -mm)}.get(d.split()[0])
    return None if v is None else (first, [(v[0], v[1], 0.0)] * n)


def fill(v, t):
    """NaN joints (a servo that did not answer that tick) by interpolation."""
    v = v.copy()
    for j in range(v.shape[1]):
        n = np.isnan(v[:, j])
        if n.any():
            v[n, j] = np.interp(t[n], t[~n], v[~n, j])
    return v


def load(run, data, f_px=F_PX):
    """One run's arrays, or (None, why)."""
    fp, tp = (os.path.join(data, run["run"] + e) for e in (".flight.npz", ".tags.json"))
    if not (os.path.exists(fp) and os.path.exists(tp)):
        return None, "no data"
    if run["steps"] < 3:
        return None, "under 3 steps"
    D = dict(np.load(fp))
    if (D["flags"].astype(int) & 128).any() or np.degrees(np.hypot(D["roll"], D["pitch"])).max() > FALL_DEG:
        return None, "fell"
    t, P, cal = truth.poses(tp, f_px)
    if P is None:
        return None, "board tags not seen"
    ti = D["t_utc"] + D["fb_off"]
    ok = np.isfinite(P).all(1)
    if ok.mean() < 0.5:
        return None, "torso not tracked in half of the frames"
    dt, rms_roll = truth.lag(t, P[:, 5], ti, np.degrees(D["roll"]))
    t = t + dt
    W = truth.to_world(P)
    ok &= (t > ti[0]) & (t < ti[-1])
    r = dict(run=run["run"], note=run["note"], steps=run["steps"], t=t[ok], W=W[ok], ti=ti, q=fill(D["q"], ti),
             load=fill(D["load"], ti) * 1e-3, quat=D["quat"], lag=dt, roll_rms=rms_roll, cal=cal,
             cmd=commanded(run["log"]))
    for name, sel in (("start", r["t"] <= r["t"][0] + REST_S), ("end", r["t"] >= r["t"][-1] - REST_S)):
        w = r["W"][sel]
        if len(w) < 2 or w[:, :2].std(0).max() * 1e3 > STILL_MM or np.degrees(w[:, 2].std()) > STILL_DEG:
            return None, f"not at rest at the {name}"
        r[name] = np.median(w, 0)
    return r, ""


def load_all(runs_json, data, which="all", f_px=F_PX):
    """The scored runs of a split. The split is fixed by the run's place among the runs with video and a flight
    record (even = tune, odd = held), before any is left out."""
    with open(runs_json) as f:
        runs = [r for r in json.load(f) if r["video_cover"] > 0.9 and r["frec"]]
    good, why = [], {}
    for k, run in enumerate(runs):
        if which != "all" and (k % 2 == 0) != (which == "tune"):
            continue
        r, w = load(run, data, f_px)
        if r is None:
            why.setdefault(w, []).append(run["run"])
        else:
            good.append(r)
    print(f"{len(good)} runs scored; left out: " + "; ".join(f"{k}: {len(v)}" for k, v in why.items()))
    return good


def odometry(r, flex=L.HIP_ROLL_FLEX, lift=L.LIFT):
    """(N, 4) x, y, yaw, share at every tick. flex: one value, or (left, right)."""
    load = r["load"]
    if isinstance(flex, tuple):
        load, (left, right), flex = load.copy(), flex, 1.0
        load[:, L._IL[1]] *= left
        load[:, L._IR[1]] *= right
    o = L.LegOdom(flex=flex, lift=lift)
    return np.array([(*o.step(a, b, c), o.share)
                     for a, b, c in zip(r["q"].tolist(), r["quat"].tolist(), load.tolist())])


def leg_yaw(r, share):
    """The yaw the legs alone give: the loaded sole does not turn, so the torso turns by minus what the sole's
    heading does as seen from the torso (by the joints and the IMU's tilt)."""
    h = np.zeros((len(share), 2))
    for k, (q, quat) in enumerate(zip(r["q"].tolist(), r["quat"].tolist())):
        yaw = L.yaw_of(quat)
        for i, ix in enumerate((L._IL, L._IR)):
            a = [q[j] for j in ix]
            v = L._ry(a[2] - a[3] + a[4], (1.0, 0.0, 0.0))      # the sole's toe direction (ankle roll does not move it)
            v = L.to_heading(quat, yaw, L._rz(a[0], L._rx(a[1], v)))
            h[k, i] = np.arctan2(v[1], v[0])
    h = np.unwrap(h, axis=0)
    w = 0.5 * (share[1:] + share[:-1])
    return np.concatenate([[0.0], -np.cumsum(w * np.diff(h[:, 0]) + (1 - w) * np.diff(h[:, 1]))])


def against(r, E):
    """(estimate, truth) in the first rest's frame at the tracker's frames, and the net motion of both."""
    e = np.stack([np.interp(r["t"], r["ti"], E[:, k]) for k in range(3)], 1)
    a = np.median(e[r["t"] <= r["t"][0] + REST_S], 0)
    b = np.median(e[r["t"] >= r["t"][-1] - REST_S], 0)
    return (body_frame(e, a), body_frame(r["W"], r["start"]), body_frame(b[None], a)[0],
            body_frame(r["end"][None], r["start"])[0])


def cmd_net(steps, yaw=None):
    """Net (x mm, y mm, yaw deg) of the commanded strides; yaw: rad at each step instead of the commanded turn."""
    x = y = psi = 0.0
    for k, (dx, dy, dpsi) in enumerate(steps):
        a = np.radians(psi) if yaw is None else yaw[k]
        x += np.cos(a) * dx - np.sin(a) * dy
        y += np.sin(a) * dx + np.cos(a) * dy
        psi += dpsi
    return x, y, psi


def score(r, flex=L.HIP_ROLL_FLEX):
    E = odometry(r, flex)
    est, tru, ne, nt = against(r, E)
    mm = np.array([1e3, 1e3, 180.0 / np.pi])
    ne, nt = ne * mm, nt * mm
    path = np.linalg.norm(est[:, :2] - tru[:, :2], axis=1) * 1e3
    out = dict(run=r["run"], note=r["note"], steps=r["steps"], frames=len(r["t"]), lag=r["lag"],
               tx=nt[0], ty=nt[1], tyaw=nt[2], ex=ne[0] - nt[0], ey=ne[1] - nt[1], eyaw=ne[2] - nt[2],
               err=np.hypot(*(ne - nt)[:2]), path_rms=np.sqrt(np.mean(path ** 2)), path_max=path.max())
    n0 = against(r, odometry(r, 0.0))[2] * mm
    out.update(noflex_ex=n0[0] - nt[0], noflex_ey=n0[1] - nt[1], noflex_err=np.hypot(*(n0 - nt)[:2]))
    Y = np.stack([E[:, 0], E[:, 1], leg_yaw(r, E[:, 3])], 1)
    out["legyaw_eyaw"] = against(r, Y)[2][2] * mm[2] - nt[2]
    if r["cmd"]:
        c = cmd_net(r["cmd"])
        # the steps are spread evenly between the lead-in and the rest: good enough to turn a stride by the yaw
        ts = np.linspace(r["t"][0] + 2.5, r["t"][-1] - 2.0, len(r["cmd"]))
        i = cmd_net(r["cmd"], np.interp(ts, r["ti"], E[:, 2] - E[0, 2]))
        out.update(cmd_len=sum(np.hypot(s[0], s[1]) for s in r["cmd"]), cmd_ex=c[0] - nt[0], cmd_ey=c[1] - nt[1],
                   cmd_eyaw=c[2] - nt[2], cmd_err=np.hypot(c[0] - nt[0], c[1] - nt[1]),
                   cmdimu_err=np.hypot(i[0] - nt[0], i[1] - nt[1]), zero_err=np.hypot(nt[0], nt[1]))
    return {k: float(v) if isinstance(v, np.floating) else v for k, v in out.items()}


def rms(v):
    return float(np.sqrt(np.mean(np.asarray(v, float) ** 2)))


def summary(S, label):
    """The table: every method on the same runs."""
    C = [s for s in S if "cmd_err" in s]
    g = lambda k, T=C: np.array([s[k] for s in T], float)
    steps, metres = g("steps").sum(), g("cmd_len").sum() * 1e-3
    print(f"{label}: {len(S)} runs, of them {len(C)} with a logged command: {steps:.0f} steps, {metres:.2f} m commanded, "
          f"true net travel median {np.median(g('zero_err')):.0f} mm, max {g('zero_err').max():.0f} mm")
    print("  method     net error mm: RMS  median   p90    max |  x RMS  y RMS | mean per step | yaw RMS deg")
    for name, e, x, y, w in (("odometry", "err", "ex", "ey", "eyaw"), ("no flex", "noflex_err", "noflex_ex", "noflex_ey", "eyaw"),
                             ("cmd", "cmd_err", "cmd_ex", "cmd_ey", "cmd_eyaw"), ("cmd+imu", "cmdimu_err", None, None, "eyaw"),
                             ("zero", "zero_err", "tx", "ty", "tyaw")):
        v = g(e)
        xy = f"{rms(g(x)):6.1f} {rms(g(y)):6.1f}" if x else " " * 13
        print(f"  {name:9s} {rms(v):17.1f} {np.median(v):7.1f} {np.percentile(v, 90):6.1f} {v.max():6.1f} | {xy} | "
              f"{v.sum() / steps:13.2f} | {rms(g(w)):.2f}")
    print(f"  along the walk: odometry RMS {rms(g('path_rms')):.1f} mm, worst frame {g('path_max').max():.1f} mm; "
          f"yaw from the legs alone: RMS {rms(g('legyaw_eyaw')):.2f} deg")
    far = [s for s in C if abs(s["tx"]) > 150]
    if far:
        tx, ty = g("tx", far), g("ty", far)
        d = np.hypot(tx, ty).sum() * 1e-3
        line = ", ".join(f"{n} {g(k, far).sum() / d:.0f}" for n, k in (("odometry", "err"), ("no flex", "noflex_err"), ("cmd", "cmd_err")))
        print(f"  the {len(far)} walks of more than 150 mm fore-aft ({d:.1f} m of net travel): error mm per metre: {line}; "
              f"fore-aft over-read {100 * (g('ex', far) @ tx) / (tx @ tx):.1f} % (cmd {100 * (g('cmd_ex', far) @ tx) / (tx @ tx):.1f} %)")


def scan(R):
    print("flex rad | net RMS mm (x, y) | along the walk RMS mm")
    for flex in (0.0, 0.3, 0.5, 0.6, 0.65, 0.7, 0.75, 0.8, 0.9, 1.1):
        n, p = [], []
        for r in R:
            e, t, a, b = against(r, odometry(r, flex))
            n.append((a - b)[:2] * 1e3)
            p.append(rms(np.linalg.norm(e[:, :2] - t[:, :2], axis=1)) * 1e3)
        n = np.array(n)
        print(f"{flex:8.2f} | {rms(np.linalg.norm(n, axis=1)):5.1f} ({rms(n[:, 0]):.1f}, {rms(n[:, 1]):.1f}) | {rms(p):.1f}")


def net_errors(R, **kw):
    """(N, 2) net error, mm, of every run; kw as odometry()."""
    out = []
    for r in R:
        _, _, a, b = against(r, odometry(r, **kw))
        out.append((a - b)[:2] * 1e3)
    return np.array(out)


def sensitivity(T, H):
    """What the chosen numbers hang on: the two hips' flex apart, the lift heights, and how far the commanded strides
    get with a calibration of their own. T, H: the tune and the held-out runs; every fit is on T."""
    net = lambda R, **kw: rms(np.linalg.norm(net_errors(R, **kw), axis=1))
    print("flex left, right | net RMS mm: tune, held")
    for s in ((0.67, 0.67), (0.76, 0.72), (0.77, 0.57), (0.57, 0.77), (0.80, 0.50), (0.90, 0.45), (0.45, 0.90)):
        print(f"      {s[0]:.2f}, {s[1]:.2f} | {net(T, flex=s):5.1f} {net(H, flex=s):5.1f}", flush=True)
    # The net error is close to linear in the two values: one least-squares step from the chosen one.
    f0, d = L.HIP_ROLL_FLEX, 0.1
    e0 = net_errors(T, flex=(f0, f0)).ravel()
    A = np.stack([(net_errors(T, flex=s).ravel() - e0) / d for s in ((f0 + d, f0), (f0, f0 + d))], 1)
    two = f0 + np.linalg.lstsq(A, -e0, rcond=None)[0]
    print(f"fitted on tune, per side: left {two[0]:.2f}, right {two[1]:.2f}: {net(T, flex=tuple(two)):.1f} {net(H, flex=tuple(two)):.1f}")
    print("lift mm | net RMS mm: tune, held")
    for lift in ((3, 6), (4, 8), (5, 10), (6, 12), (8, 14), (12, 24)):
        m = tuple(1e-3 * v for v in lift)
        print(f"{lift[0]:3d}-{lift[1]:<3d} | {net(T, lift=m):5.1f} {net(H, lift=m):5.1f}", flush=True)
    # The commanded strides, per axis: a scale and a drift per step.
    X, Y = [], []
    for R in (T, H):
        R = [r for r in R if r["cmd"]]
        X.append(np.array([[*cmd_net(r["cmd"])[:2], r["steps"]] for r in R]))
        Y.append(np.array([body_frame(r["end"][None], r["start"])[0][:2] * 1e3 for r in R]))
    e = []
    for ax, name in enumerate("xy"):
        w = np.linalg.lstsq(X[0][:, [ax, 2]], Y[0][:, ax], rcond=None)[0]
        e.append(X[1][:, [ax, 2]] @ w - Y[1][:, ax])
        print(f"commanded strides fitted on tune, {name}: {w[0]:.3f} x commanded {w[1]:+.2f} mm per step; held RMS {rms(e[-1]):.1f} mm")
    e = np.hypot(*e)
    print(f"  held net error mm: RMS {rms(e):.1f}, median {np.median(e):.1f}, p90 {np.percentile(e, 90):.1f}, max {e.max():.1f}")


def extract(r, path, every=4):
    """One run as numbers for tests/test_leg_odom.py: what the odometry reads (every 4th tick, 10 Hz) and the
    tracker's net motion between the rests."""
    k = np.flatnonzero((r["ti"] >= r["t"][0]) & (r["ti"] <= r["t"][-1]))[::every]
    net = body_frame(r["end"][None], r["start"])[0] * [1e3, 1e3, 180 / np.pi]
    d = dict(run=r["run"], note=r["note"], steps=r["steps"], joints=L.LEG, rest_s=REST_S,
             tracker_net_mm_mm_deg=net.round(1).tolist(), t_ms=(1e3 * (r["ti"][k] - r["ti"][k[0]])).round().astype(int).tolist(),
             q_mrad=(1e3 * r["q"][k]).round().astype(int).tolist(),
             load_permille=(1e3 * r["load"][k]).round().astype(int).tolist(),
             quat_1e4=(1e4 * r["quat"][k]).round().astype(int).tolist())
    with open(path, "w") as f:
        f.write("{\n" + ",\n".join(f' "{n}": ' + json.dumps(v, separators=(",", ":")) for n, v in d.items()) + "\n}\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs")
    ap.add_argument("data")
    ap.add_argument("--split", default="held", choices=["all", "tune", "held"])
    ap.add_argument("--scan", action="store_true", help="score a range of flex values on the tune split")
    ap.add_argument("--sensitivity", action="store_true",
                    help="both splits: the two hips' flex apart, the lift heights, the commanded strides calibrated")
    ap.add_argument("--flex", type=float, default=L.HIP_ROLL_FLEX)
    ap.add_argument("--f", type=float, default=F_PX, help="the camera's focal length, px")
    ap.add_argument("--table", help="CSV, one row per run")
    ap.add_argument("--rows", action="store_true")
    ap.add_argument("--extract", nargs=2, metavar=("RUN", "JSON"), help="write one run's numbers for the test")
    a = ap.parse_args(argv)
    if a.extract:
        with open(a.runs) as f:
            r, why = load(next(r for r in json.load(f) if r["run"] == a.extract[0]), a.data, a.f)
        assert r, why
        extract(r, a.extract[1])
        return 0
    if a.scan:
        scan(load_all(a.runs, a.data, "tune", a.f))
        return 0
    if a.sensitivity:
        sensitivity(*(load_all(a.runs, a.data, s, a.f) for s in ("tune", "held")))
        return 0
    S = [score(r, a.flex) for r in load_all(a.runs, a.data, a.split, a.f)]
    if a.rows:
        for s in S:
            print(f"{s['run'][6:]} {s['note'] or '':22s} n{s['steps']:3d} truth {s['tx']:6.0f} {s['ty']:6.0f} {s['tyaw']:6.1f}  odo err "
                  f"{s['ex']:6.1f} {s['ey']:6.1f} {s['eyaw']:5.1f}  path {s['path_rms']:5.1f}  no flex {s['noflex_err']:5.1f}  cmd err "
                  f"{s.get('cmd_ex', np.nan):6.0f} {s.get('cmd_ey', np.nan):6.0f}")
    summary(S, a.split)
    if a.table:
        keys = list(dict.fromkeys(k for s in S for k in s))
        with open(a.table, "w", newline="") as f:
            w = csv.DictWriter(f, keys)
            w.writeheader()
            w.writerows({k: round(v, 2) if isinstance(v, float) else v for k, v in s.items()} for s in S)
    return 0


if __name__ == "__main__":
    sys.exit(main())
