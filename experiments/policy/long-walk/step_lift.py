"""Peak lift of every step of every foot on walks INSIDE the trained speed band (planner 2026-12-26).

Tom's rule (#137, 2026-11-10): every step of every foot peaks >= 3 cm. The family card's "swings >= 3 cm / median peak"
pools scenarios that command up to 0.7 m/s, outside the 0.05-0.24 recipes' band, so it does not say how such a student
steps where it was trained. Here: 10 s forward at 0.10, 0.18 and 0.24 m/s on the robot's servo speed (grade.py
`* robot`). A step = one gait cycle of one foot; its peak = the sole CENTRE's highest point above the stand (the
referee's measure) and, beside it, the lowest corner of the sole (what clears the floor). The first cycle is left out
(the start step is reported by walk_steps_L/R on the card). Joint speeds are the control-tick values of the same walks.

    RUNS=<students> SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml GRADE_PLANT_TERMS="sag_L=6.4,sag_R=2.9" \
    JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= WORKERS=12 python experiments/policy/long-walk/step_lift.py 2 out.json
"""
import json
import os
import sys
from multiprocessing import get_context

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shaper-train"))
import grade as G  # noqa: E402

SPEEDS = (0.10, 0.18, 0.24)
_cap = {}
_loop, _metrics = G._episode_loop, G._episode_metrics


def _corner_z(env):
    """Height of the lowest corner of each sole box (L, R)."""
    out = []
    for g in env._sole_gids:
        R, h = env.data.geom_xmat[g].reshape(3, 3), env.model.geom_size[g]
        out.append(float(env.data.geom_xpos[g][2] - np.abs(R[2] * h).sum()))
    return out


def _spy(env, *a, **k):
    rows, step = [], env.step

    def rec(act):
        r = step(act)
        rows.append(_corner_z(env))
        return r
    env.step = rec
    try:
        r = _loop(env, *a, **k)
    finally:
        env.step = step
    _cap.update(QD=np.degrees(np.abs(np.array(r[7]["QD"]))), FT=np.array(r[7]["FT"]), CZ=np.array(rows), hz=G.S.trained_hz(env))
    return r


G._episode_loop = _spy


def job(a):
    run, vx, seed = a
    hz_s = float(os.environ.get("SHAPE_HZ", "8"))
    v = dict(run=run, shaper_hz=hz_s, clock="coast", stand_phase=G.P2,
             cmd_schedule=[(0.0, G.STAND_CMD), (2.0, G._dir(vx=vx)), (12.0, G.STAND_CMD)], **G._RS)
    m = G.episode(v, seed=seed, run_s=12.0)
    z, c = _cap["FT"][:, :2], _cap["CZ"]
    n = int(round(1.0 / _cap["hz"] / G.DT))
    i0, i1 = int(2.0 / G.DT) + n, min(len(z), int(12.0 / G.DT))
    z, c = (z - np.median(z[:50], axis=0))[i0:i1], (c - np.median(c[:50], axis=0))[i0:i1]
    qd = _cap["QD"][i0:i1]
    pk = [[float(x[j:j + n, k].max()) * 100 for j in range(0, len(x) - n + 1, n)] for x in (z, c) for k in (0, 1)]
    return dict(run=run, vx=vx, seed=seed, fell=bool(m["fell"]), dx=m["dx"], centre=pk[:2], corner=pk[2:],
                over180=float((qd.max(1) > 180).mean()), peak_dps=float(np.percentile(qd.max(1), 99)), mean_dps=qd.mean(0).tolist())


def main():
    seeds, out = int(sys.argv[1]), sys.argv[2]
    runs = [r for r in os.environ["RUNS"].split(",") if r]
    with get_context("forkserver").Pool(int(os.environ.get("WORKERS", "12"))) as p:
        R = p.map(job, [(r, v, s) for r in runs for v in SPEEDS for s in range(seeds)], chunksize=1)
    json.dump(R, open(out, "w"))
    print("| run | median peak L / R cm | lowest step | steps >= 3 cm | >= 2 cm | lowest corner L / R cm | ticks with a joint > 180 deg/s | p99 joint speed | falls |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in runs:
        E = [e for e in R if e["run"] == r]
        L, Rr = [sum((e["centre"][k] for e in E), []) for k in (0, 1)]
        cl, cr = [sum((e["corner"][k] for e in E), []) for k in (0, 1)]
        a = np.array(L + Rr)
        print(f"| {r} | {np.median(L):.1f} / {np.median(Rr):.1f} | {a.min():.1f} | {np.mean(a >= 3):.2f} | {np.mean(a >= 2):.2f} "
              f"| {np.median(cl):.1f} / {np.median(cr):.1f} "
              f"| {np.mean([e['over180'] for e in E]):.2f} | {np.mean([e['peak_dps'] for e in E]):.0f} | {sum(e['fell'] for e in E)} |")


if __name__ == "__main__":
    main()
