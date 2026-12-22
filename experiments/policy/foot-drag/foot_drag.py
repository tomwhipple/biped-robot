#!/usr/bin/env python3
"""Does the swing foot clear the floor, and does its drag turn the body? (planner 2026-12-22, #137)

`steps5 0.24 robot` (grade.py's steps5 at the speed the firmware clamps to) on the plant GRADE_PLANT_TERMS sets.
Per foot, over its own swing half cycle: how much of the middle half it still carries weight (drag), and how far its
LOWEST pad rises (clear). grade.py's lift_cm is the sole's centre: a foot that hangs tilted reads 1-2 cm there while
its edge is on the floor.

    RUNS=<run,run,...> SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= WORKERS=12 \
    GRADE_PLANT_TERMS="play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0,sole_in_L=8,sole_in_R=-12" \
    python experiments/policy/foot-drag/foot_drag.py 3 out.json

NOSCUFF=R (or L, LR) is the counterfactual: that foot's pads are frictionless during its swing half.
"""
import json
import math
import os
import statistics as st
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shaper-train"))
import grade  # noqa: E402

VX = 0.24            # m/s: the prec recipes' trained top speed, and the firmware's clamp for them
BINS = 8             # of a swing half cycle
SWING0 = {"L": 0.0, "R": math.pi}     # the left foot swings while sin(phase) > 0 (walker_env)
PROBE = dict(grade.PROBES["steps5 0.3 robot"], cmd_schedule=grade.stride(VX, cycles=2.5))
TOUCH = 0.01         # a foot with more than this share of the body weight on it touches


def swinging(side, phase, margin=0.25):
    """True in the middle of `side`'s swing half cycle, `margin` rad in from both ends."""
    return margin < (phase - SWING0[side]) % (2 * math.pi) < math.pi - margin


def profile(phase, height, load, side):
    """[(median lowest-pad height above its stance-half median, mm; share of the time touching)] per swing bin.
    `load` is the foot's vertical force over the body weight."""
    x = (phase - SWING0[side]) % (2 * math.pi)
    z0 = np.median(height[x > math.pi])
    out = []
    for k in range(BINS):
        h = (x >= k * math.pi / BINS) & (x < (k + 1) * math.pi / BINS)
        out.append((float(1e3 * np.median(height[h] - z0)), float((load[h] > TOUCH).mean())))
    return out


def summary(prof):
    """(drag, clear mm): the touching share over the middle half of the swing, the highest bin's lowest-pad height."""
    return st.mean(t for _, t in prof[BINS // 4:3 * BINS // 4]), max(h for h, _ in prof)


def _foot_geoms(m):
    pads = {"L": [], "R": []}
    for g in range(m.ngeom):
        b, side = m.geom_bodyid[g], None
        while b > 0:
            n = m.body(b).name or ""
            if n[:2] in ("L_", "R_"):
                side = n[0]
                break
            b = m.body_parentid[b]
        if side and (m.geom_contype[g] or m.geom_conaffinity[g]):
            pads[side].append(g)
    return pads


def trace(env, loop, mode, args, kw):
    """grade._episode_loop with every physics substep recorded: (result, [t, phase, load L/R N, lowest pad L/R m])."""
    import mujoco
    m, pads = env.model, _foot_geoms(env.model)
    side = {g: s for s, gs in pads.items() for g in gs}
    pr0, fr0, step, f, rows = m.geom_priority.copy(), m.geom_friction.copy(), mujoco.mj_step, np.zeros(6), []

    def rec(m_, d):
        for s in mode:
            on = env._cmd[0] > 0.01 and swinging(s, env._gait_phase)
            for g in pads[s]:
                m.geom_priority[g] = 5 if on else pr0[g]
                m.geom_friction[g] = (0.005, 1e-4, 1e-5) if on else fr0[g]
        step(m_, d)
        load = dict(L=0.0, R=0.0)
        for c in range(d.ncon):
            con = d.contact[c]
            a, b = side.get(con.geom1), side.get(con.geom2)
            if (a is None) == (b is None):
                continue
            mujoco.mj_contactForce(m_, d, c, f)
            load[a or b] += abs(float((con.frame.reshape(3, 3).T @ f[:3])[2]))
        low = [min(float(d.geom_xpos[g][2]) for g in pads[s]) for s in "LR"]
        rows.append((d.time, env._gait_phase, load["L"], load["R"], *low))
    mujoco.mj_step = rec
    try:
        return loop(env, *args, **kw), np.array(rows)
    finally:
        mujoco.mj_step = step
        m.geom_priority[:], m.geom_friction[:] = pr0, fr0


def job(a):
    run, seed, hz, mode = a
    loop, box = grade._episode_loop, {}

    def patched(env, *args, **kw):
        res, box["rows"] = trace(env, loop, mode, args, kw)
        box["weight"] = float(env.model.body_mass.sum()) * 9.81
        return res
    grade._episode_loop = patched
    try:
        spec = dict(run=run, shaper_hz=hz, stand_phase=grade.P2, clock="coast", **PROBE)
        spec.pop("run_s")
        m = grade.episode(spec, seed=seed, run_s=PROBE["run_s"])
    finally:
        grade._episode_loop = loop
    r = box["rows"]
    t = r[:, 0] - r[0, 0]
    r = r[(t > 2.4) & (t < 2.0 + 2.5 / m["gait_hz"])]       # from the first full swing to the stop command
    prof = {s: profile(r[:, 1], r[:, 4 + i], r[:, 2 + i] / box["weight"], s) for i, s in enumerate("LR")}
    return dict(run=run, seed=seed, rate=bool((m.get("trips_by") or {}).get("rate")), fell=bool(m["fell"]),
                peak_rate=m["peak_rate"], dx=m["dx"], prof=prof)


def main():
    seeds, out, hz = int(sys.argv[1]), sys.argv[2], float(os.environ.get("SHAPE_HZ", "8"))
    runs = [r for r in os.environ["RUNS"].split(",") if r]
    jobs = [(r, s, hz, os.environ.get("NOSCUFF", "")) for r in runs for s in range(seeds)]
    with ProcessPoolExecutor(int(os.environ.get("WORKERS", "12"))) as ex:
        res = list(ex.map(job, jobs))
    with open(out, "w") as f:
        json.dump(res, f, indent=1)
    print("| run | R drag | R clear mm | L drag | L clear mm | rate trips | falls | dx m |\n|---|---|---|---|---|---|---|---|")
    for run in [*runs, "all"]:
        x = [r for r in res if run in (r["run"], "all")]
        c = {s: [summary(r["prof"][s]) for r in x] for s in "LR"}
        cells = [f(v) for s in "RL" for f, v in ((lambda v: f"{st.mean(a for a, _ in v):.2f}", c[s]),
                                                (lambda v: f"{st.median(b for _, b in v):.1f}", c[s]))]
        print(f"| {run} | " + " | ".join(cells) + f" | {sum(r['rate'] for r in x)}/{len(x)} | "
              f"{sum(r['fell'] for r in x)} | {st.median(r['dx'] for r in x):.2f} |")


if __name__ == "__main__":
    main()
