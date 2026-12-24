"""#417 The walk-onset backward fall (docs/design-v6/2026-12-22-walk-ref-analytic.md section 23): referee
episodes instrumented at the walking reference (its engagement, filtered command, feedback state and outputs,
the wall reaction), the body (pitch, pitch rate, roll, CoM over the feet), world contact and the fall; one draw
changed at a time (sim/walk_v9_yaw707.py's --set) or one reference constant changed (--k); seed samples.
CPU referee env only (eval_precision.make_env, as the grade builds it).

Subjects (RUN, a run dir in sim/runs):
  --ref REF       grade RUN's policy with its walk_ref swapped to REF (the counterfactual; config otherwise verbatim)
  --zero          the zero action: RUN's config through eval_precision.apply_walk_ref_replay(REF or RUN's own
                  walk_ref, feedback on) -- the referee's "zero-action reference" (as --walk-ref-replay REF
                  --walk-ref-feedback)
Scenarios: a referee scenario (lab_wander, line_1m, ...) or probe:V -- walk_speed_probe's start -> walk (1 s stand,
then vx V straight for 10 s, no world).

usage (worktree root; CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl):
  .venv/bin/python sim/walk_v9_onset.py ep RUN SCEN SEED [--chain measured] [--ref REF] [--zero] [--set k=v ...]
                                          [--k key=val ...] [--out NPZ] [--print T0:T1]
  .venv/bin/python sim/walk_v9_onset.py batch JOBS.json OUT.jsonl [--workers 8]
  .venv/bin/python sim/walk_v9_onset.py cmds RUN SCEN --seeds 7,107,...    (the scenario's command sequence per seed)
  .venv/bin/python sim/walk_v9_onset.py mkjobs cf|sample OUT.json [--subjects z4,r7d1,...] [--scen a,probe:0.18]
                    [--chain measured,off] [--i0 64 --n 64] [--sets "rock=4;rock=-4"] [--k on_t=3,on_ka=0.5]
                    (job lists for batch: cf = section 23.2's one-at-a-time arms on one seed, sample = seeds
                    100 i + 7; the subjects are SUBJECTS below; summaries: sim/walk_v9_onset_report.py)
"""
import argparse
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "sim"), ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)
import numpy as np  # noqa: E402

_CACHE = {}
ONSET_T = 5.0          # s: a fall before this (the first 4 s after the walk command at 1 s) is an onset fall


def build(run, scen, chain="measured", ref=None, zero=False):
    key = (run, scen, chain, ref, zero)
    if key in _CACHE:
        return _CACHE[key]
    os.chdir(os.path.join(ROOT, "sim", "mjx"))
    import paths
    import eval_precision as EP
    import walk_speed_probe as WSP
    from walker_env import deploy_gait_hz
    rd = os.path.join(ROOT, "sim", "runs", run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    if zero:
        EP.apply_walk_ref_replay(cfg, ref or cfg["walk_ref"], True)
    elif ref:
        cfg["walk_ref"] = ref
    if scen.startswith("probe:"):
        secs, factory, extra = WSP.SECS, WSP.factory(float(scen[6:])), None
    else:
        reg = EP._registry(gait_hz=deploy_gait_hz(cfg))
        secs, factory, _ = reg[scen]
        extra = EP.ENV_EXTRA.get(scen)
    env = EP.make_env(cfg, secs, False, paths.resolve_plant(cfg["xml_path"]), extra=extra, servo_chain=chain)
    na = env.action_space.shape[0]
    if zero:
        def act(obs):
            return np.zeros(na, dtype=np.float32)
    else:
        pk = ("pol", run)
        if pk not in _CACHE:
            _CACHE[pk] = EP.load_policy(rd, env.observation_space.shape[0], na)
        act = _CACHE[pk]
    out = dict(EP=EP, cfg=cfg, env=env, factory=factory, act=act, K0=dict(env._wr_K) if env._wr_K else None,
               fric0=env.model.geom_friction.copy(),
               opt0=(int(env.model.opt.noslip_iterations), float(env.model.opt.impratio), int(env.model.opt.cone)))
    _CACHE[key] = out
    return out


def _heading_frame(R):
    psi = math.atan2(R[1, 0], R[0, 0])
    c, s = math.cos(-psi), math.sin(-psi)
    return psi, np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def episode(run, scen, seed, chain="measured", ref=None, zero=False, sets=(), kset=(), scale=1.0, out=None,
            tag=None, amask=(), cmdover=None, anoise=0.0, nseed=0):
    """one referee episode, instrumented per control tick. Returns the summary (and the per-tick npz to out).
    cmdover: {vx, vy, wz, t1}: the scenario's command replaced by these components from 1 s to t1 (default 4 s)"""
    import walk_ref_analytic as WRA
    import walk_v9_yaw707 as Y
    B = build(run, scen, chain, ref, zero)
    EP, env, act0 = B["EP"], B["env"], B["act"]
    env.model.geom_friction[:] = B["fric0"]
    env.model.opt.noslip_iterations, env.model.opt.impratio, env.model.opt.cone = B["opt0"]
    if B["K0"] is not None:                      # undo an earlier episode's --k, then apply this one's
        env._wr_K.clear()
        env._wr_K.update(B["K0"])
        for s in kset:
            k, _, v = s.partition("=")
            if k not in env._wr_K:
                raise SystemExit(f"--k {s}: {k} not in the reference's constants")
            env._wr_K[k] = float(v)
    am = [env._act_names.index(n) for n in amask]
    ticks = []
    info = {}
    ids = EP._world_ids(env)
    m = env.model
    feet = [m.body("L_foot").id, m.body("R_foot").id]
    nw = WRA.WREF_N

    rng = np.random.default_rng(1000 + int(nseed))

    def act(obs):
        a = scale * np.asarray(act0(obs), float)
        if am:
            a[am] = 0.0
        if anoise > 0.0:
            a = a + rng.normal(0.0, anoise, a.shape)
        info["a"] = a
        return a.astype(np.float32)

    orig_reset = env.reset

    def reset(*args, **kw):
        r = orig_reset(*args, **kw)
        info["draw_as_drawn"] = Y.draw_of(env)
        rest = []
        for s in sets:                           # this script's own sets, then walk_v9_yaw707's
            k, _, v = s.partition("=")
            if k == "gait_hz":
                env._gait_freq = float(v)
            elif k == "rock":
                # rock=X: the pitch-chain offsets moved so that the per-leg torso tilt's half difference
                # (walk_v9_onset_report.sag_tilt: L leans forward by X, R back by X, about their mean) is X deg;
                # the change is spread over hip pitch, knee and ankle (a third each), the lean kept
                nm = env._servo_names
                zd = {n: math.degrees(env._zero_off[i]) for i, n in enumerate(nm)}
                tl = [-(zd[f"{s_}_ankle"] - zd[f"{s_}_knee"] + zd[f"{s_}_hip_pitch"]) for s_ in "LR"]
                dl = float(v) - 0.5 * (tl[0] - tl[1])          # tilt change: L + dl, R - dl
                for s_, sg in (("L", 1.0), ("R", -1.0)):
                    for j, js in (("ankle", -1.0), ("knee", 1.0), ("hip_pitch", -1.0)):
                        env._zero_off[nm.index(f"{s_}_{j}")] += math.radians(sg * js * dl / 3.0)
            elif k == "zero_deg":                # zero_deg=J:deg[+J:deg..]: set those servos' offsets
                for item in v.split("+"):
                    nm, _, dv = item.partition(":")
                    for i, n in enumerate(env._servo_names):
                        if n == nm or n[2:] == nm:
                            env._zero_off[i] = math.radians(float(dv))
            else:
                rest.append(s)
        Y.apply_sets(env, rest, B["fric0"])
        info["draw"] = Y.draw_of(env)
        return r
    env.reset = reset
    orig_step = EP.Driver.step

    def step(self, cmd):
        if cmdover and 1.0 <= len(self.rows) * self.dt < cmdover.get("t1", 4.0):
            cmd = tuple(float(cmdover.get(k, cmd[i])) for i, k in enumerate(("vx", "vy", "wz"))) + tuple(cmd[3:])
        r = orig_step(self, cmd)
        d = env.data
        R = d.xmat[1].reshape(3, 3)
        psi, Rh = _heading_frame(R)
        Rb = Rh @ R
        pitch = math.degrees(math.asin(max(-1, min(1, Rb[0, 2]))))
        roll = math.degrees(math.asin(max(-1, min(1, -Rb[1, 2]))))
        c = d.subtree_com[1]
        fx = [float((Rh @ (d.xpos[b] - c))[0]) for b in feet]     # each foot origin ahead (+) of the CoM, heading frame
        vh = Rh @ d.qvel[0:3]
        touch = False
        for i in range(d.ncon):
            cc = d.contact[i]
            if (cc.geom1 in ids) != (cc.geom2 in ids) and cc.geom1 != 0 and cc.geom2 != 0:
                touch = True
                break
        s = np.asarray(env._wref, float) if env._wref is not None else np.zeros(nw)
        ticks.append(dict(
            t=len(self.rows) * self.dt, pitch=pitch, roll=roll, psi=psi,
            wy=float(d.qvel[4]), wx=float(d.qvel[3]), vx=float(vh[0]), com_z=float(c[2]),
            feet_dx=np.array(fx), con=np.array(env._foot_contacts(), bool), touch=touch,
            cmd=np.asarray(env._cmd[:3], float).copy(), eng=s[0:2].copy(), cmdf=s[2:5].copy(),
            fb_base=s[5:7].copy(), fb_cap=s[11:13].copy(), h=float(s[nw]) if len(s) > nw else 0.0,
            phase=float(env._gait_phase), freq=float(env._gait_freq),
            wr=(np.asarray(env._wr_q, float).copy() if env._wr_q is not None else np.zeros(12)),
            a=np.asarray(info.get("a", np.zeros(12)), float).copy()))
        return r
    EP.Driver.step = step
    try:
        res = EP.run_one(env, act, B["factory"], int(seed), False, float(env._nominal_h),
                         float(env.model.body_mass.sum()))
    finally:
        EP.Driver.step = orig_step
        env.reset = orig_reset
    summ = summarise(ticks, env.control_dt, res)
    summ.update(run=run, scen=scen, seed=int(seed), chain=chain, ref=ref, zero=bool(zero), sets=list(sets),
                kset=list(kset), scale=scale, amask=list(amask), tag=tag, cmdover=cmdover, anoise=anoise,
                nseed=int(nseed),
                verdict="PASS" if res["success"] else "FAIL", draw=info.get("draw"),
                metrics={k: float(v) for k, v in (res.get("metrics") or {}).items()})
    if out:
        arr = {k: np.array([x[k] for x in ticks]) for k in ticks[0]} if ticks else {}
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        np.savez_compressed(out, dt=env.control_dt, summary=np.array(json.dumps(summ, default=float)), **arr)
    return summ


def summarise(T, dt, res):
    if not T:
        return {}
    t = np.array([x["t"] for x in T])
    p = np.array([x["pitch"] for x in T])
    r = np.array([x["roll"] for x in T])
    touch = np.array([x["touch"] for x in T])
    cmd = np.array([x["cmd"] for x in T])
    fell = bool(res["fell"])
    walk = np.flatnonzero(np.abs(cmd).sum(1) > 0.05)
    t_walk = float(t[walk[0]]) if len(walk) else None
    out = dict(fell=fell, t_end=float(t[-1]), t_walk=t_walk,
               cmd0=[float(x) for x in cmd[walk[0]]] if len(walk) else None,
               t_touch=float(t[np.argmax(touch)]) if touch.any() else None)
    # the onset window: the first 4 s after the walk command
    if t_walk is not None:
        w = (t >= t_walk) & (t < t_walk + 4.0)
        if w.any():
            pw = p[w]
            out.update(onset_pmax=float(pw.max()), onset_t_pmax=float(t[w][np.argmax(pw)]),
                       onset_pmin=float(pw.min()), onset_t_pmin=float(t[w][np.argmin(pw)]),
                       onset_rmax=float(np.abs(r[w]).max()))
    if fell:
        k0 = max(0, len(T) - 1 - int(round(0.4 / dt)))
        pe, re_ = p[-1], r[-1]
        out["fall_dir"] = ("back" if pe < 0 else "fwd") if abs(pe) >= abs(re_) else "side"
        out["fall_pitch"], out["fall_roll"] = float(pe), float(re_)
        out["onset_fall"] = bool(t[-1] < ONSET_T and not touch.any())
        out["contact_before_fall"] = bool(touch[:].any())
        out["dp_last04"] = float(p[-1] - p[k0])
    else:
        out["onset_fall"] = False
    return out


def _job(spec):
    os.environ.update(CUDA_VISIBLE_DEVICES="", JAX_PLATFORMS="cpu", MUJOCO_GL="egl")
    try:
        return episode(**spec)
    except Exception as e:  # pragma: no cover
        import traceback
        return dict(spec, error=repr(e), tb=traceback.format_exc())


def _init_worker():
    os.environ.update(CUDA_VISIBLE_DEVICES="", JAX_PLATFORMS="cpu", MUJOCO_GL="egl", OMP_NUM_THREADS="1",
                      OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1",
                      XLA_FLAGS="--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1")


def cmd_batch(a):
    import multiprocessing as mp
    jobs = [j for p in a.jobs.split(",") for j in json.load(open(p))]      # one or several job files
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            try:
                done.add(json.loads(line).get("tag"))
            except json.JSONDecodeError:
                pass
    jobs = [j for j in jobs if j.get("tag") not in done]
    print(f"{len(jobs)} jobs ({len(done)} already in {a.out})", flush=True)
    if not jobs:
        return
    ctx = mp.get_context("spawn")
    with ctx.Pool(a.workers, initializer=_init_worker, maxtasksperchild=200) as pool, open(a.out, "a") as f:
        for i, r in enumerate(pool.imap_unordered(_job, jobs, chunksize=1)):
            f.write(json.dumps(r, default=float) + "\n")
            f.flush()
            if (i + 1) % 50 == 0 or "error" in r:
                print(i + 1, r.get("tag"), r.get("error", ""), flush=True)


B1 = "robot_v9_walk_b1_labc"
# name -> (run, ref, zero)
SUBJECTS = {
    "z3": (B1, "analytic3", True), "z4": (B1, "analytic4", True), "z5": (B1, "analytic5", True),
    "r7d1": ("robot_v9_walk_r7_labc_s128r24d1", None, False),
    "r7s1d2": ("robot_v9_walk_r7_labc_s1_s128r24d2", None, False),
    "r7s2d0": ("robot_v9_walk_r7_labc_s2_s128r24", None, False),
}
for _n in ("r7d1", "r7s1d2", "r7s2d0"):         # the R7 students graded with v4 / v5 (trained on v3)
    SUBJECTS[_n + "v4"] = (SUBJECTS[_n][0], "analytic4", False)
    SUBJECTS[_n + "v5"] = (SUBJECTS[_n][0], "analytic5", False)
CF_SETS = [
    ("base", []), ("zero0", ["zero=0"]), ("pitchchain0", ["zero_j=hip_pitch+knee+ankle"]),
    ("hip_pitch0", ["zero_j=hip_pitch"]), ("knee0", ["zero_j=knee"]), ("ankle0", ["ankle0"]),
    ("L_hip_pitch0", ["zero_j=L_hip_pitch"]), ("R_hip_pitch0", ["zero_j=R_hip_pitch"]),
    ("L_ankle0", ["zero_j=L_ankle"]), ("R_ankle0", ["zero_j=R_ankle"]), ("R_knee0", ["zero_j=R_knee"]),
    ("hip_yaw0", ["zero_j=hip_yaw"]), ("rolls0", ["zero_j=hip_roll+ankle_roll"]),
    ("arms0", ["zero_j=shoulder+elbow+neck_yaw"]),
    ("torso_mass_nom", ["torso_mass=nom"]), ("com_nom", ["com=nom"]), ("mass_nom", ["mass=nom"]),
    ("kp_nom", ["kp=nom"]), ("servo_nom", ["servo=nom"]), ("imu_nom", ["imu=nom"]), ("sag_nom", ["sag=nom"]),
    ("floor_mu_nom", ["floor_mu=nom"]), ("gait_0.75", ["gait_hz=0.75"]), ("gait_0.70", ["gait_hz=0.70"]),
    ("gait_0.80", ["gait_hz=0.80"]),
]
CF_CMDS = [
    ("cmd_vx0.12", {"vx": 0.12}), ("cmd_vx0.15", {"vx": 0.15}), ("cmd_vx0.18", {"vx": 0.18}),
    ("cmd_vywz0", {"vy": 0.0, "wz": 0.0}), ("cmd_0.15_0_0", {"vx": 0.15, "vy": 0.0, "wz": 0.0}),
    ("cmd_0.22_0_0", {"vx": 0.22, "vy": 0.0, "wz": 0.0}), ("cmd_wz0", {"wz": 0.0}), ("cmd_vy0", {"vy": 0.0}),
]
CF_K = [
    ("k_sway1.4", ["t_sway_on=1.4"]), ("k_step1.0", ["t_step_on=1.0"]), ("k_step2.0", ["t_step_on=2.0"]),
    ("k_cmd0.5", ["t_cmd=0.5"]), ("k_cmd1.0", ["t_cmd=1.0"]), ("k_ka0", ["fb_ka=0"]), ("k_kh0", ["fb_kh=0"]),
    ("k_fb0", ["fb_ka=0", "fb_kh=0", "fb_kr=0"]), ("k_ka0.5", ["fb_ka=0.5"]), ("k_kh0.5", ["fb_kh=0.5"]),
    ("k_tau_frozen", ["fb_tau=1000"]), ("k_drop0", ["drop=0"]), ("k_vxmax0.10", ["vx_max=0.10"]),
]


def cmd_mkjobs(a):
    jobs = []
    subs = a.subjects.split(",")
    if a.kind == "cf":
        arms = [(n, s, None, []) for n, s in CF_SETS] + [(n, [], c, []) for n, c in CF_CMDS] + \
               [(n, [], None, k) for n, k in CF_K]
        for who in subs:
            run, ref, zero = SUBJECTS[who]
            for name, sets, cmdo, kset in arms:
                for ns in range(a.repeats + 1):
                    jobs.append(dict(run=run, scen=a.scen, seed=a.seed, chain=a.chain, ref=ref, zero=zero, sets=sets,
                                     kset=kset, cmdover=cmdo, anoise=(a.anoise if ns else 0.0), nseed=ns,
                                     tag=f"{who}|{a.scen}|{a.seed}|{a.chain}|{name}|n{ns}"))
    elif a.kind == "sample":
        for who in subs:
            run, ref, zero = SUBJECTS[who]
            for scen in a.scen.split(","):
                for ch in a.chain.split(","):
                    for sets in (a.sets.split(";") if a.sets else [""]):
                        for i in range(a.i0, a.i0 + a.n):
                            s = 100 * i + 7
                            jobs.append(dict(run=run, scen=scen, seed=s, chain=ch, ref=ref, zero=zero,
                                             kset=[x for x in a.k.split(",") if x],
                                             sets=[x for x in sets.split(",") if x],
                                             tag=f"{who}|{scen}{'@' + sets if sets else ''}|{s}|{ch}|{a.k}"))
    json.dump(jobs, open(a.out, "w"), indent=0)
    print(len(jobs), "jobs ->", a.out)


def cmd_ep(a):
    s = episode(a.run, a.scen, a.seed, chain=a.chain, ref=a.ref, zero=a.zero, sets=a.set or (), kset=a.k or (),
                scale=a.scale, out=os.path.abspath(a.out) if a.out else None,
                cmdover=json.loads(a.cmd_over) if a.cmd_over else None)
    draw = s.pop("draw", None)
    print(json.dumps(s, indent=1, default=float))
    if a.draw and draw:
        print(json.dumps(draw, indent=1, default=float))
    if a.print and a.out:
        z = np.load(os.path.abspath(a.out))
        t0, t1 = (float(x) for x in a.print.split(":"))
        print("   t  pitch  roll  wy(dps) vx    cmd(vx,vy,wz)       cmdf vx  eng(s,l)   base_p cap_p  h   "
              "feetdx L/R(mm)  con  a_pitch(L hp,kn,an)")
        for i in range(len(z["t"])):
            if t0 <= z["t"][i] <= t1 and i % 3 == 0:
                c, cf, e, a_ = z["cmd"][i], z["cmdf"][i], z["eng"][i], z["a"][i]
                print(f"{z['t'][i]:5.2f} {z['pitch'][i]:+6.1f} {z['roll'][i]:+5.1f} {math.degrees(z['wy'][i]):+7.1f} "
                      f"{z['vx'][i]:+.3f} ({c[0]:.2f},{c[1]:+.2f},{c[2]:+.2f}) {cf[0]:.3f} ({e[0]:.2f},{e[1]:.2f}) "
                      f"{math.degrees(z['fb_base'][i][0]):+5.1f} {math.degrees(z['fb_cap'][i][0]):+5.1f} "
                      f"{z['h'][i]:.1f} {1000 * z['feet_dx'][i][0]:+5.0f}/{1000 * z['feet_dx'][i][1]:+5.0f} "
                      f"{int(z['con'][i][0])}{int(z['con'][i][1])} {a_[2]:+.2f},{a_[3]:+.2f},{a_[4]:+.2f}")


def cmd_cmds(a):
    """the scenario's command sequence for each seed (the first 3 commands), from a zero-action episode's ticks"""
    for s in [int(x) for x in a.seeds.split(",")]:
        r = episode(a.run, a.scen, s, chain=a.chain, zero=True, out=None)
        print(s, r.get("cmd0"))


def main():
    p = argparse.ArgumentParser()
    sp = p.add_subparsers(dest="cmd", required=True)
    e = sp.add_parser("ep")
    e.add_argument("run")
    e.add_argument("scen")
    e.add_argument("seed", type=int)
    e.add_argument("--chain", default="measured")
    e.add_argument("--ref")
    e.add_argument("--zero", action="store_true")
    e.add_argument("--set", action="append")
    e.add_argument("--k", action="append")
    e.add_argument("--scale", type=float, default=1.0)
    e.add_argument("--out")
    e.add_argument("--print")
    e.add_argument("--draw", action="store_true")
    e.add_argument("--cmd-over", help='JSON, e.g. {"vx": 0.12, "vy": 0, "wz": 0}')
    b = sp.add_parser("batch")
    b.add_argument("jobs")
    b.add_argument("out")
    b.add_argument("--workers", type=int, default=8)
    c = sp.add_parser("cmds")
    c.add_argument("run")
    c.add_argument("scen")
    c.add_argument("--seeds", required=True)
    c.add_argument("--chain", default="measured")
    j = sp.add_parser("mkjobs")
    j.add_argument("kind", choices=("cf", "sample"))
    j.add_argument("out")
    j.add_argument("--subjects", default="z3,z4,r7d1,r7s1d2,r7s2d0")
    j.add_argument("--scen", default="lab_wander")
    j.add_argument("--seed", type=int, default=707)
    j.add_argument("--chain", default="measured")
    j.add_argument("--repeats", type=int, default=3)
    j.add_argument("--anoise", type=float, default=0.05)
    j.add_argument("--i0", type=int, default=0)
    j.add_argument("--n", type=int, default=64)
    j.add_argument("--k", default="", help="reference constants for every job, comma list key=val")
    j.add_argument("--sets", default="", help="sample: draw changes, ';' between variants, ',' within one")
    a = p.parse_args()
    for k in ("jobs", "out"):
        if getattr(a, k, None):
            setattr(a, k, ",".join(os.path.abspath(x) for x in getattr(a, k).split(",")))
    {"ep": cmd_ep, "batch": cmd_batch, "cmds": cmd_cmds, "mkjobs": cmd_mkjobs}[a.cmd](a)


if __name__ == "__main__":
    main()
