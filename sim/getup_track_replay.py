"""Open-loop CPU replay of the get-up as the firmware's track plays it (#84 step 1).

tools/getup_track.py turns the supine reference (sim/getup_ref_v6ar_ik.npz) into `track add` frames
and plays them through the firmware's own gaitplay::Track (libctrl_sil). This replays what came out
on the plant the get-up ledger verified the reference on (sim/getup_ref_analytic.py make_env:
bimo_biped_v6ar.xml, the deploy servo model, the 216-condition robustness grid), side by side with
the reference itself, and counts the conditions that stand:

  ref         the reference's recorded targets, all 17 joints (the ledger's 216/216)
  track+arms  the legs as the firmware's track played them, the arms (and neck) from the reference;
              for an arm program (`tools/getup_track.py --arms`, #84 step 2) the arms as played too
  track       the legs as played, the arms HELD at the robot's home fold (firmware/main/home_pose.h:
              shoulder -15, elbow -100): what the legs-only track does on a robot whose arms hold
              home -- the seat push without its push

Workers: SIM_WORKERS, else 6 (mira shares its cores with the night trainer). CPU only.
"""
from __future__ import annotations

import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
os.environ.setdefault("MUJOCO_GL", "disabled")

import getup_ref_analytic as R  # noqa: E402
import getup_v6 as G  # noqa: E402
import mujoco  # noqa: E402
import bus_cal as BC  # noqa: E402

MODES = ("ref", "track+arms", "track")
# the servo set: "design" = getup_v6.PJ_DEFAULT (STS3250 rolls and knees: the set the ledger's 216/216 is on);
# "asbuilt" = the robot's (STS3250 at the hip rolls only, STS3215 knees: the ledger's #147 verify, 144/216 on prone_ikc)
SERVOS = {"design": dict(G.PJ_DEFAULT), "asbuilt": {"L_hip_roll": "sts3250", "R_hip_roll": "sts3250"}}


def conds(n):
    """n conditions of the 216 grid, spread evenly over it (all of it for n >= 216)"""
    g = R.grid_conds()
    if n >= len(g):
        return g
    idx = np.unique(np.linspace(0, len(g) - 1, n).round().astype(int))
    return [g[i] for i in idx]


def _targets(mode, ref_path, legs, start, end):
    z = np.load(ref_path)
    names = [str(n) for n in z["joint_names"]]
    q = np.asarray(z["q"], float)[start:end + 1].copy()
    if mode == "ref":
        return names, q
    for nm, v in legs.items():
        q[:, names.index(nm)] = v
    if mode == "track":
        for nm in ("R_shoulder", "R_elbow", "L_shoulder", "L_elbow", "neck_yaw"):
            q[:, names.index(nm)] = np.radians(BC.HOME_DEG[nm])
    return names, q


def run_one(job):
    mode, cond, ref_path, legs, start, end, servos = job
    try:
        G.PJ_DEFAULT.clear()
        G.PJ_DEFAULT.update(SERVOS[servos])
        names, q_ref = _targets(mode, ref_path, legs, start, end)
        env, p = R.make_env(cond)
        act = [env.model.actuator(i).name for i in range(env._nq_act)]
        q = q_ref[:, [names.index(n) for n in act]]
        inv, d = R._inv(env), env.data
        G.settle_fallen(env, p, "supine", q[0])
        if cond["tilt"]:        # as getup_ref_analytic.run: roll the settled body about its long axis, re-settle
            a = math.radians(cond["tilt"])
            out = np.zeros(4)
            mujoco.mju_mulQuat(out, np.array([math.cos(a / 2), math.sin(a / 2), 0, 0]), d.qpos[3:7].copy())
            d.qpos[3:7] = out
            d.qpos[2] += 0.01
            for _ in range(int(0.8 / env.control_dt)):
                env.step(inv(q[0]))
        stood_t = None
        for k in range(len(q)):
            env.step(inv(q[k]))
            if stood_t is None:
                up, _ = R.torso_axes(env)
                if up > 0.9 and d.qpos[2] > 0.8 * p.z_yaw_above_sole:
                    stood_t = round((k + 1) * env.control_dt, 2)
        for _ in range(int(2.0 / env.control_dt)):        # 2 s more at the last target: still up?
            env.step(inv(q[-1]))
        up, _ = R.torso_axes(env)
        ok = bool(up > 0.9 and d.qpos[2] > 0.8 * p.z_yaw_above_sole)
        return dict(mode=mode, servos=servos, cond=cond, ok=ok, up=round(float(up), 3), z=round(float(d.qpos[2]), 3),
                    stood_t=stood_t)
    except Exception as e:        # an unstable rollout is a failure, never kills a sweep
        return dict(mode=mode, servos=servos, cond=cond, ok=False, up=-1.0, z=0.0, stood_t=None, err=repr(e))


def grid(legs, n, start=0, end=None, ref_path=None, modes=MODES, workers=None, servos=("design", "asbuilt")):
    """legs {leg joint: rad array on the reference's samples start..end}; the counts per servo set and mode,
    by joint friction too (the as-built set's misses are at 0.05)"""
    ref_path = ref_path or os.path.join(HERE, "getup_ref_v6ar_ik.npz")
    if end is None:
        end = len(next(iter(legs.values()))) - 1 + start
    if start != 0:
        return dict(summary="skipped: the plant replay starts supine (the whole get-up only)")
    cs = conds(n)
    jobs = [(m, c, ref_path, legs, start, end, sv) for sv in servos for m in modes for c in cs]
    w = int(workers or os.environ.get("SIM_WORKERS", "6"))
    with Pool(min(w, len(jobs))) as pool:
        res = pool.map(run_one, jobs)
    summary = {}
    for sv in servos:
        for m in modes:
            rs = [r for r in res if r["mode"] == m and r["servos"] == sv]
            st = [r["stood_t"] for r in rs if r["ok"] and r["stood_t"] is not None]
            fr = sorted({r["cond"]["fric"] for r in rs})
            summary[f"{sv}/{m}"] = dict(
                stood=sum(r["ok"] for r in rs), of=len(rs),
                by_fric={str(f): f"{sum(r['ok'] for r in rs if r['cond']['fric'] == f)}/"
                                 f"{sum(1 for r in rs if r['cond']['fric'] == f)}" for f in fr},
                stood_t_median=round(float(np.median(st)), 2) if st else None)
    # where the track (with the arms) and the reference disagree, condition by condition
    by = {(r["servos"], r["mode"], tuple(sorted(r["cond"].items()))): r for r in res}
    diff = [dict(servos=k[0], cond=r["cond"], ref=by[(k[0], "ref", k[2])]["ok"], track_arms=r["ok"])
            for k, r in by.items() if k[1] == "track+arms" and (k[0], "ref", k[2]) in by
            and r["ok"] != by[(k[0], "ref", k[2])]["ok"]]
    return dict(summary=summary, disagree=diff, n_conds=len(cs))
