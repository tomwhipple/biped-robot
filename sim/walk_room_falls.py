"""Falls of a walking-reference student in the furnished room, by cause (#263, docs/design-v6/2027-01-01-walk-v10r-range.md).

Runs the referee's own scenarios (eval_precision: make_env, run_one) on a run's config.json with `walk_ref` replaced, so
the counts are the scorecard's, and logs what the scorecard does not: what the robot touched before it tipped, where that
was on the robot, what the forward range ray read, and which wall reaction ran.

  run      OUT.jsonl --runs R[,R] --refs REF[,REF] [--chain measured] [--scen ...] [--seeds A:B] [--workers 8]
           REF: a walk_ref name or npz, with overrides of the controller or the sensor after '@':
           analytic11@rg_x=0.35+tilt_deg=30. Episode i has seed 100 i + 7. Appends, and skips the episodes OUT already has.
           ...@scale=0.5 multiplies the policy's action (#417, 2027-01-01-walk-correction-scale.md).
           --scen also takes the kick probes (KICKS). --seeds @FILE: a JSON list of episodes.
           --feet DIR: an npz per lab_cables episode, each foot against the cable it crosses (foot_log).
  draws    OUT.json --runs R --refs REF --seeds A:B --min 2.5 --n 192   the first n episodes of A:B whose body draw
           splays the feet by more than --min deg (splay_of): picked by the draw, before any episode is run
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
# (lowest, highest m/s, chance a tick (None: one kick at 4 s), walking speed): the kick probes of the walking record
KICKS = {"kicks": (0.03, 0.3, 0.02, 0.12), "kick1_02": (0.2, 0.3, None, 0.12), "kick1_03": (0.3, 0.4, None, 0.12)}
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
        scale = over.pop("scale", 1.0)
        reg = EP._registry(EP.deploy_gait_hz(cfg))
        if sc in KICKS:
            import walk_speed_probe as WSP
            secs, factory, extra = WSP.SECS, kick_factory(*KICKS[sc]), None
        else:
            (secs, factory, _), extra = reg[sc], EP.ENV_EXTRA.get(sc)
        env = EP.make_env(cfg, secs, False, paths.resolve_plant(cfg["xml_path"]), extra=extra, servo_chain=chain)
        if sc in KICKS:                                     # kicks instead of the referee's 5 N shoves
            lo, hi, p, _ = KICKS[sc]
            env.push_kick, env.kick_range, env.push_prob = True, (lo, hi), p or 0.0
        for k in over:
            if k not in env._wr_K:
                raise SystemExit(f"{ref}: the controller has no {k!r}")
        env._wr_K.update(over)
        act = EP.load_policy(os.path.join(RUN_ROOT, run), env.observation_space.shape[0], env.action_space.shape[0])
        if scale != 1.0:
            policy = act

            def act(obs):
                return np.asarray(scale * policy(obs), np.float32)
        watch(env)
        _ENV[key] = env, act, factory
    return _ENV[key]


def kick_factory(lo, hi, p, v):
    """walk_speed_probe's start -> walk at v; p None: one kick of lo..hi m/s at t = 4 s, its direction and size
    drawn from the episode's seed"""
    import walk_speed_probe as WSP
    build0, evaluate = WSP.factory(v)
    if p is not None:
        return build0, evaluate

    def build():
        walk, ev = build0()
        ev["_setup"] = lambda env, drv: ev.update(rng=np.random.default_rng([417, drv.seed]))

        def ctrl(t, gt, ev):
            if t >= 4.0 and "kick" not in ev:
                ang, mag = ev["rng"].uniform(0, 2 * math.pi), ev["rng"].uniform(lo, hi)
                ev["kick"] = (mag * math.cos(ang), mag * math.sin(ang))
                ev["_env"].data.qvel[:2] += ev["kick"]
            return walk(t, gt, ev)
        return ctrl, ev
    return build, evaluate


def splay_of(env):
    """(left - right) hip-roll zero + (left - right) ankle-roll zero, deg (2027-01-01-open-floor-falls.md)"""
    z = {n: math.degrees(env._zero_off[i]) for i, n in enumerate(env._servo_names)}
    return sum(z[f"L_{j}"] - z[f"R_{j}"] for j in ("hip_roll", "ankle_roll"))


def draw_job(j):
    """the splay of these episodes' draws, no episode run"""
    run, ref, chain, sc, idx = j
    env = build(run, ref, chain, sc)[0]
    out = []
    for i in idx:
        env.reset(seed=100 * i + 7)
        out.append((i, splay_of(env)))
    return out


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
        if env.feet:
            env.feet[2].append(env.feet[0]())
        return out
    env.step, env.feet = stepped, None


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


def foot_log(env, i):
    """(per-tick row function, static facts) for lab_cables episode i: per foot (L, R) against the cable it crosses.
    d_rear, d_front: its pads' signed distance past the cable's axis along the walk, m; z_heel, z_toe: the lowest point
    of its rear and front pads, m; floor: the floor's vertical force, N; cab: the normal force of any cable on any part
    of that leg, N; cab_drag: that contact's force along the walk, N (the leg's push on the cable, unsigned); cab_d: where
    the contact is along the foot, 0 heel pads, 1 toe pads; v: the pads' speed along the walk; swing: the controller's."""
    import eval_precision as EP
    import mujoco
    import walk_ref_analytic as WRA
    m, d = env.model, env.data
    xs = EP.lab_crossings(EP._lab_world(env))
    cid, ang, _, yaw = xs[i % len(xs)]
    gc = m.geom(f"world_{cid}").id
    cables = {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("world_")
              and m.geom_conaffinity[g] & 1}
    u = np.array([math.cos(yaw), math.sin(yaw)])
    pads = [np.array(p) for p in env._pad_gids]
    r = float(m.geom_size[pads[0][0], 0])
    leg = {}
    for g in range(m.ngeom):
        n = m.body(int(m.geom_bodyid[g])).name
        if n[:2] in ("L_", "R_") and "arm" not in n:
            leg[g] = "LR".index(n[0])
    f6, prev = np.zeros(6), [None, None]

    def row():
        ax = d.geom_xmat[gc].reshape(3, 3)[:2, 2]
        nrm = np.array([-ax[1], ax[0]])
        nrm = nrm * (1.0 if nrm @ u >= 0 else -1.0) / max(np.linalg.norm(nrm), 1e-9)
        o = {k: [0.0, 0.0] for k in ("d_rear", "d_front", "z_heel", "z_toe", "floor", "cab", "cab_drag", "cab_d", "v")}
        fore = []
        for s in (0, 1):
            P = d.geom_xpos[pads[s]]
            a = P[:, :2] @ u
            dist = (P[:, :2] - d.geom_xpos[gc][:2]) @ nrm
            front = a >= 0.5 * (a.min() + a.max())
            o["d_rear"][s], o["d_front"][s] = dist.min(), dist.max()
            o["z_heel"][s], o["z_toe"][s] = P[~front, 2].min() - r, P[front, 2].min() - r
            o["v"][s] = 0.0 if prev[s] is None else (a.mean() - prev[s]) / env.control_dt
            prev[s] = a.mean()
            fore.append((a[~front].mean(), a[front].mean()))
        for k in range(d.ncon):
            c = d.contact[k]
            for w, g in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if g in leg and (w in cables or w == env._floor_gid):
                    s = leg[g]
                    mujoco.mj_contactForce(m, d, k, f6)
                    F = c.frame.reshape(3, 3).T @ f6[:3]
                    if w == env._floor_gid:
                        o["floor"][s] += abs(F[2])
                    elif f6[0] >= 0.0:
                        o["cab"][s] += f6[0]
                        o["cab_drag"][s] += abs(F[:2] @ u)
                        h, t = fore[s]
                        o["cab_d"][s] = (c.pos[:2] @ u - h) / (t - h)
        o["swing"] = [bool(v) for v in WRA.swing_u(env._wr_K, float(env._gait_phase))[0]]
        R = d.xmat[env._torso_bid].reshape(3, 3)
        o["tilt"] = math.acos(max(-1.0, min(1.0, R[2, 2])))
        return o
    return row, dict(cable=cid, angle=ang, radius=float(m.geom_size[gc, 0]), top=float(d.geom_xpos[gc][2] + m.geom_size[gc, 0]))


def job(j):
    import eval_precision as EP
    run, ref, chain, sc, i, *feet = j
    env, act, factory = build(run, ref, chain, sc)
    env.log.clear()
    env.feet = None
    if feet and sc == "lab_cables":
        env.feet = (*foot_log(env, i), [])
    r = EP.run_one(env, act, factory, 100 * i + 7, False, float(env._nominal_h), float(env.model.body_mass.sum()))
    if env.feet:
        _, facts, rows = env.feet
        np.savez_compressed(os.path.join(feet[0], f"{run}__{ref}__{i}.npz"), fell=bool(r["fell"]), dt=env.control_dt,
                            **facts, **{k: np.array([q[k] for q in rows], np.float32) for k in rows[0]})
    return dict(run=run, ref=ref, chain=chain, sc=sc, i=i, fell=bool(r["fell"]), ok=bool(r["success"]),
                splay=round(splay_of(env), 3), **summary(env.log, bool(r["fell"]), float(env.control_dt)))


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
            sc = {s: [r for r in q if r["sc"] == s] for s in (*SCEN, *KICKS)}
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
    p.add_argument("--feet", help="directory for the foot logs of lab_cables")
    p = sub.add_parser("draws")
    p.add_argument("out")
    p.add_argument("--runs", required=True)
    p.add_argument("--refs", default="analytic7")
    p.add_argument("--chain", default="measured")
    p.add_argument("--seeds", default="256:2000")
    p.add_argument("--min", type=float, default=2.5)
    p.add_argument("--n", type=int, default=192)
    p.add_argument("--workers", type=int, default=8)
    p = sub.add_parser("compare")
    p.add_argument("files", nargs="+")
    p.add_argument("--base", default="analytic7")
    a = ap.parse_args(argv)
    if a.what == "compare":
        return compare(a.files, a.base)
    from multiprocessing import get_context
    if a.seeds.startswith("@"):
        idx = json.load(open(a.seeds[1:]))
    else:
        idx = list(range(*(int(v) for v in a.seeds.split(":"))))
    if a.what == "draws":
        J = [(a.runs, a.refs, a.chain, "push_gauntlet", idx[k::a.workers]) for k in range(a.workers)]
        with get_context("spawn").Pool(a.workers) as pool:
            got = sorted(x for part in pool.imap_unordered(draw_job, J) for x in part)
        pick = [i for i, s in got if s > a.min][:a.n]
        json.dump(pick, open(a.out, "w"))
        print(f"{len(pick)} of {len(got)} draws above {a.min} deg, episodes {pick[0]}-{pick[-1]} -> {a.out}")
        return
    have = load([a.out])
    tail = (os.path.abspath(a.feet),) if a.feet else ()
    if a.feet:
        os.makedirs(a.feet, exist_ok=True)
    J = [(r, f, a.chain, s, i, *tail) for r in a.runs.split(",") for f in a.refs.split(",") for s in a.scen.split(",")
         for i in idx if (r, f, a.chain, s, i) not in have]
    with get_context("spawn").Pool(a.workers) as pool, open(a.out, "a") as out:
        for r in pool.imap_unordered(job, J, chunksize=8):
            out.write(json.dumps(r) + "\n")
            out.flush()
    print(f"{len(J)} episodes -> {a.out}")


if __name__ == "__main__":
    main()
