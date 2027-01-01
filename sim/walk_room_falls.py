"""Falls of a walking-reference student in the furnished room, by cause (#263, docs/design-v6/2027-01-01-walk-v10r-range.md).

Runs the referee's own scenarios (eval_precision: make_env, run_one) on a run's config.json with `walk_ref` replaced, so
the counts are the scorecard's, and logs what the scorecard does not: what the robot touched before it tipped, where that
was on the robot, what the forward range ray read, and which wall reaction ran.

  run      OUT.jsonl --runs R[,R] --refs REF[,REF] [--chain measured] [--scen ...] [--seeds A:B] [--workers 8]
           REF: a walk_ref name or npz, with overrides of the controller or the sensor after '@':
           analytic11@rg_x=0.35+tilt_deg=30. Episode i has seed 100 i + 7. Appends, and skips the episodes OUT already has.
  compare  OUT.jsonl [...] --base REF   falls per cell, by cause; saved / lost against REF with a sign test

A fall is the referee's. The TIP is the last time the torso leans past 0.25 rad for good. The CAUSE is the world group
(wall, furniture, clutter, cable) touched last in the 1.5 s up to the tip; 'none' if nothing was. Controllers without the
sensor get it too: they ignore it and walk bit for bit the same (range_sensor.py), and its readings are logged.
"""
import argparse
import collections
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import numpy as np  # noqa: E402

SCEN = ("lab_route", "lab_wander", "lab_cables", "push_gauntlet", "line_1m")
RUN_ROOT = os.environ.get("RUN_ROOT", "/home/claw/code/robot-mjx/sim/runs")
TIP, LOOK = 0.25, 1.5        # rad; s before the tip in which a contact is its cause
_ENV = {}


def split_ref(ref):
    name, _, over = ref.partition("@")
    return name, {k: float(v) for k, v in (kv.split("=") for kv in over.split("+") if kv)}


def build(run, ref, chain, sc):
    import eval_precision as EP
    import paths
    key = (run, ref, chain, sc)
    if key not in _ENV:
        _ENV.clear()                                        # one env a worker: the jobs come cell by cell
        cfg = json.load(open(os.path.join(RUN_ROOT, run, "config.json")))
        cfg["walk_ref"], over = split_ref(ref)
        import range_sensor
        cfg["range_sensor"] = {**range_sensor.DEFAULTS, **(cfg.get("range_sensor") or {}),
                               **{k: over.pop(k) for k in list(over) if k in range_sensor.DEFAULTS}}
        reg = EP._registry(EP.deploy_gait_hz(cfg))
        env = EP.make_env(cfg, reg[sc][0], False, paths.resolve_plant(cfg["xml_path"]), extra=EP.ENV_EXTRA.get(sc),
                          servo_chain=chain)
        for k in over:
            if k not in env._wr_K:
                raise SystemExit(f"{ref}: the controller has no {k!r}")
        env._wr_K.update(over)
        act = EP.load_policy(os.path.join(RUN_ROOT, run), env.observation_space.shape[0], env.action_space.shape[0])
        watch(env)
        _ENV[key] = env, act, reg[sc][1]
    return _ENV[key]


def watch(env):
    """wrap env.step: env.log gets one row a tick (time, tilt, position, command, reaction, reading, world contacts)"""
    import walk_ref_analytic as WRA
    m, step, N = env.model, env.step, WRA.WREF_N
    grp = {}
    if env.world:
        import world_geoms
        by = {p["id"]: p["group"] for p in world_geoms.load(env.world["world"])["primitives"]}
        for g in range(m.ngeom):
            n = m.geom(g).name or ""
            if n.startswith("world_"):
                grp[g] = by.get(n[len("world_"):], "clutter")
    env.log = []

    def stepped(a):
        out = step(a)
        d = env.data
        R = np.array(d.xmat[m.body("torso").id]).reshape(3, 3)
        x, y = float(d.qpos[0]), float(d.qpos[1])
        yaw = math.atan2(R[1, 0], R[0, 0])
        hits = []
        for c in d.contact[:d.ncon]:
            for w, r in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if w in grp and r not in grp and r != 0:
                    dx, dy = c.pos[0] - x, c.pos[1] - y
                    hits.append((grp[w], m.body(m.geom_bodyid[r]).name,
                                 round(float(math.cos(yaw) * dx + math.sin(yaw) * dy), 3),
                                 round(float(-math.sin(yaw) * dx + math.cos(yaw) * dy), 3), round(float(c.pos[2]), 3)))
        s = env._wref
        env.log.append(dict(tilt=math.acos(max(-1.0, min(1.0, R[2, 2]))), x=x, y=y, cmd=[float(v) for v in env._cmd[:3]],
                            tmr=float(s[N + 1]), kind=float(s[-1]) if env._wr_K.get("v9") else 0.0,
                            rd=float(np.min(env._rs_deliv)), hits=hits))
        return out
    env.step = stepped


def summary(L, fell, dt):
    """what the log says about one episode"""
    fires = collections.Counter("range" if b["kind"] > 0.5 else "arm" for a, b in zip(L, L[1:]) if b["tmr"] > a["tmr"] + 1e-9)
    o = dict(t=len(L) * dt, path=float(sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(L, L[1:]))),
             react=float(np.mean([r["tmr"] > 0 for r in L])), fires=dict(fires), rd_min=min(r["rd"] for r in L))
    if not fell:
        return o
    i = len(L) - 1
    while i > 0 and L[i - 1]["tilt"] > TIP:
        i -= 1
    w0 = max(0, i - int(round(LOOK / dt)))
    hit = [j for j in range(w0, i + 1) if L[j]["hits"]]
    o.update(tip=i * dt, cmd=L[i]["cmd"], groups=sorted({h[0] for j in hit for h in L[j]["hits"]}),
             tmr=L[i]["tmr"], kind=L[i]["kind"], reacted=bool(any(r["tmr"] > 0 for r in L[w0:i + 1])))
    if not hit:
        return dict(o, cause="none")
    order = ("wall", "furniture", "clutter", "cable")       # two groups on one tick: the solid one
    cause = min((h[0] for h in L[hit[-1]]["hits"]), key=order.index)
    # the start of this contact: back to a second without one
    j = last = hit[-1]
    while j >= 0 and last - j < 1.0 / dt:
        if any(h[0] == cause for h in L[j]["hits"]):
            last = j
        j -= 1
    h = [h for h in L[last]["hits"] if h[0] == cause][0]
    back = L[max(0, last - int(round(1.0 / dt))):last + 1]
    o.update(cause=cause, body=h[1], fore=h[2], left=h[3], z=h[4], bearing=math.degrees(math.atan2(h[3], h[2])),
             touch=last * dt, rd_before=min(r["rd"] for r in back), react_before=bool(any(r["tmr"] > 0 for r in back)),
             cmd_touch=L[last]["cmd"])
    return o


def job(j):
    import eval_precision as EP
    run, ref, chain, sc, i = j
    env, act, factory = build(run, ref, chain, sc)
    env.log.clear()
    r = EP.run_one(env, act, factory, 100 * i + 7, False, float(env._nominal_h), float(env.model.body_mass.sum()))
    return dict(run=run, ref=ref, chain=chain, sc=sc, i=i, fell=bool(r["fell"]), ok=bool(r["success"]),
                **summary(env.log, bool(r["fell"]), float(env.control_dt)))


def load(paths):
    R = {}
    for p in paths:
        for ln in open(p) if os.path.exists(p) else ():
            r = json.loads(ln)
            R[r["run"], r["ref"], r["chain"], r["sc"], r["i"]] = r
    return R


def sign_p(a, b):
    n, k = a + b, min(a, b)
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, j) for j in range(k + 1)) / 2 ** n)


def compare(paths, base):
    R = load(paths)
    refs = list(dict.fromkeys(k[1] for k in R))
    for run, chain in sorted({(k[0], k[2]) for k in R}):
        for ref in refs:
            q = [r for k, r in R.items() if k[:3] == (run, ref, chain)]
            if not q:
                continue
            f = [r for r in q if r["fell"]]
            sc = {s: [r for r in q if r["sc"] == s] for s in SCEN}
            cause = collections.Counter(r.get("cause") for r in f)
            wl = [(R[run, base, chain, r["sc"], r["i"]]["fell"], r["fell"]) for r in q if (run, base, chain, r["sc"], r["i"]) in R]
            s, lo = sum(a and not b for a, b in wl), sum(b and not a for a, b in wl)
            w = sc["lab_wander"] or [dict(path=math.nan, react=math.nan, fires={})]
            print(f"{run.removeprefix('robot_v9_walk_')} {ref} {chain}: falls {len(f)}/{len(q)}  "
                  + " ".join(f"{n.removeprefix('lab_')} {sum(r['fell'] for r in v)}/{len(v)} (ok {sum(r['ok'] for r in v)})"
                             for n, v in sc.items() if v)
                  + f" | {dict(cause)} | against {base} on {len(wl)}: saved {s}, lost {lo}, net {lo - s:+d} +- "
                  f"{1.96 * math.sqrt(max(s + lo - (s - lo) ** 2 / max(len(wl), 1), 0)):.0f}, p {sign_p(s, lo):.3g}"
                  + f" | wander path {np.mean([r['path'] for r in w]):.2f} m, reacting {np.mean([r['react'] for r in w]):.2f}, "
                  f"fires range {np.mean([r['fires'].get('range', 0) for r in w]):.2f} arm "
                  f"{np.mean([r['fires'].get('arm', 0) for r in w]):.2f}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)
    p = sub.add_parser("run")
    p.add_argument("out")
    p.add_argument("--runs", required=True)
    p.add_argument("--refs", required=True)
    p.add_argument("--chain", default="measured")
    p.add_argument("--scen", default=",".join(SCEN))
    p.add_argument("--seeds", default="0:128")
    p.add_argument("--workers", type=int, default=8)
    p = sub.add_parser("compare")
    p.add_argument("files", nargs="+")
    p.add_argument("--base", default="analytic7")
    a = ap.parse_args(argv)
    if a.what == "compare":
        return compare(a.files, a.base)
    from multiprocessing import get_context
    lo, hi = (int(v) for v in a.seeds.split(":"))
    have = load([a.out])
    J = [(r, f, a.chain, s, i) for r in a.runs.split(",") for f in a.refs.split(",") for s in a.scen.split(",")
         for i in range(lo, hi) if (r, f, a.chain, s, i) not in have]
    with get_context("spawn").Pool(a.workers) as pool, open(a.out, "a") as out:
        for r in pool.imap_unordered(job, J, chunksize=8):
            out.write(json.dumps(r) + "\n")
            out.flush()
    print(f"{len(J)} episodes -> {a.out}")


if __name__ == "__main__":
    main()
