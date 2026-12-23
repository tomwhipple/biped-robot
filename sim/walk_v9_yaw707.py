"""#417 Seed 707's yaw spin (docs/design-v6/2026-12-23-v9-seed707-yaw.md): the referee seeds' draws, instrumented
referee episodes (contact forces per sole pad, the floor's yaw torque about the CoM, angular momentum by body
group, foot yaw slip), counterfactuals on one draw at a time, and seed samples. CPU referee env only
(eval_precision.make_env, as the grade builds it; --servo-chain measured by default).

usage (worktree root; CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl):
  .venv/bin/python sim/walk_v9_yaw707.py draws RUN SCENARIO --seeds 7,107,...  [--json OUT]
  .venv/bin/python sim/walk_v9_yaw707.py ep RUN SCENARIO SEED [--set k=v ...] [--scale S] [--anoise A --nseed K]
                                           [--detail T0:T1] [--out NPZ]
  .venv/bin/python sim/walk_v9_yaw707.py batch JOBS.json OUT.jsonl [--workers 6]

--set (applied after the reset, so every other draw and the push sequence keep their streams):
  floor_mu=nom|X     the floor's sliding friction (the plant's pads have priority: expected not to reach the feet)
  pad_mu=X           the sole pads' sliding friction (the foot contact's mu on this plant)
  torsion=X          the sole pads' torsional friction (m; the plant has 0)
  zero=0             every joint zero offset off;  ankle0: the ankle pitch offsets off;  ankleall0: pitch + roll
  zero_j=J[+J2..]    those servos' offsets off (a full name, R_hip_yaw, or a role on both sides, hip_yaw)
  opt_noslip=N, opt_impratio=X, opt_cone=elliptic   the contact solver (the plant: 0, 1, pyramidal)
  kp=nom             servo kp at nominal;  servo=nom: kp, kd, stall, no-load at nominal
  torso_mass=nom     the torso's mass and inertia at nominal;  com=nom: the torso CoM at nominal
  mass=nom           every body mass / inertia and the torso CoM at nominal
  imu=nom            no IMU mount error, no gyro bias
  sag=nom            foot-off sag preload at the middle of its range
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

PAD_NAMES = ("hl", "hr", "hil", "hir", "til", "tir", "tl", "tr")
_CACHE = {}


def _wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def _yaw_of(R):
    """heading of a body's x axis projected on the floor"""
    return math.atan2(R[1, 0], R[0, 0])


def build(run, scenario, chain="measured", xml="bimo_biped_v6ar_meas_sole.xml"):
    key = (run, scenario, chain, xml)
    if key in _CACHE:
        return _CACHE[key]
    os.chdir(os.path.join(ROOT, "sim", "mjx"))
    import paths
    import eval_precision as EP
    from walker_env import deploy_gait_hz
    rd = os.path.join(ROOT, "sim", "runs", run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    reg = EP._registry(gait_hz=deploy_gait_hz(cfg))
    secs, factory, _ = reg[scenario]
    env = EP.make_env(cfg, secs, False, paths.resolve_plant(xml), extra=EP.ENV_EXTRA.get(scenario),
                      servo_chain=chain)
    pol = ("pol", run)
    if pol not in _CACHE:
        _CACHE[pol] = EP.load_policy(rd, env.observation_space.shape[0], env.action_space.shape[0])
    out = dict(EP=EP, cfg=cfg, env=env, factory=factory, act=_CACHE[pol],
               fric0=env.model.geom_friction.copy(),
               opt0=(int(env.model.opt.noslip_iterations), float(env.model.opt.impratio), int(env.model.opt.cone)))
    _CACHE[key] = out
    return out


def draw_of(env):
    """every quantity the reset drew (the referee env), read back from the env right after reset"""
    m, tb = env.model, env._torso_bid
    nom = env._nom_mass
    mf = np.where(nom > 0, m.body_mass / np.where(nom > 0, nom, 1.0), 1.0)
    names = [m.body(i).name for i in range(m.nbody)]
    zo = np.degrees(env._zero_off) if env._zero_off is not None else np.zeros(env._n_servo)
    R = env._imu_R
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))
    sv = env._servo / env._nom_servo
    pad_g = env._pad_gids[0][0]
    d = dict(
        floor_mu=float(m.geom_friction[env._floor_gid, 0]),
        pad_mu=float(m.geom_friction[pad_g, 0]), pad_torsion=float(m.geom_friction[pad_g, 1]),
        torso_kg=float(m.body_mass[tb]), torso_f=float(mf[tb]),
        com_dx_mm=float(1000 * (m.body_ipos[tb, 0] - env._nom_ipos[tb, 0])),
        com_dy_mm=float(1000 * (m.body_ipos[tb, 1] - env._nom_ipos[tb, 1])),
        com_dz_mm=float(1000 * (m.body_ipos[tb, 2] - env._nom_ipos[tb, 2])),
        total_kg=float(m.body_mass.sum()),
        mass_f={names[i]: round(float(mf[i]), 4) for i in range(1, m.nbody) if nom[i] > 0},
        kp=float(env._servo[0]), kp_f=float(sv[0]), kd_f=float(sv[1]), stall_f=float(sv[2]), noload_f=float(sv[3]),
        zero_deg={n: round(float(zo[i]), 3) for i, n in enumerate(env._servo_names)},
        imu_mount_deg=ang, imu_pitch_deg=float(np.degrees(R[0, 2])), imu_roll_deg=float(np.degrees(R[1, 2])),
        gyro_bias_dps=[round(float(x), 3) for x in np.degrees(env._imu_gyro_bias)],
        gait_hz=float(getattr(env, "_gait_freq", float("nan"))),
        gait_phase=float(getattr(env, "_gait_phase", float("nan"))),
        dq_win=int(getattr(env, "_dq_win", -1) or -1),
        lash_deg=float(np.degrees(env._lash_rad)), latency_ms=float(env._lat_ms_ep),
        joint_frictionloss=float(env.model.dof_frictionloss[env._sqvel].mean()),
        init_q_rms_deg=float(np.degrees(np.sqrt(np.mean(
            (env.data.qpos[env._sqpos] - env.model.qpos0[env._sqpos]) ** 2)))),
    )
    if getattr(env, "_fs_theta", None) is not None:
        g = np.asarray(env._fs_gain, dtype=float)
        d["footoff_sag_deg"] = [round(float(x), 3) for x in np.degrees(np.asarray(env._fs_theta) / np.where(g != 0, g, 1.0)).ravel()]
    return d


def apply_sets(env, sets, fric0):
    m = env.model
    pads = [g for side in env._pad_gids for g in side]
    for s in sets:
        k, _, v = s.partition("=")
        if k == "floor_mu":
            m.geom_friction[env._floor_gid, 0] = env._nom_friction[env._floor_gid, 0] if v == "nom" else float(v)
        elif k == "pad_mu":
            m.geom_friction[pads, 0] = float(v)
        elif k == "torsion":
            m.geom_friction[pads, 1] = float(v)
        elif k == "zero":
            if env._zero_off is not None:
                env._zero_off = np.zeros_like(env._zero_off)
        elif k in ("ankle0", "ankleall0"):
            want = ("ankle",) if k == "ankle0" else ("ankle", "ankle_roll")
            if env._zero_off is not None:
                for i, nm in enumerate(env._servo_names):
                    if nm[2:] in want:
                        env._zero_off[i] = 0.0
        elif k == "zero_j":
            # zero_j=R_hip_yaw (one servo) or zero_j=hip_yaw (both sides); '+' joins several
            if env._zero_off is not None:
                for want in v.split("+"):
                    for i, nm in enumerate(env._servo_names):
                        if nm == want or nm[2:] == want:
                            env._zero_off[i] = 0.0
        elif k == "opt_noslip":
            m.opt.noslip_iterations = int(v)
        elif k == "opt_impratio":
            m.opt.impratio = float(v)
        elif k == "opt_cone":
            m.opt.cone = {"pyramidal": 0, "elliptic": 1}[v]
        elif k == "kp":
            env._servo[0] = env._nom_servo[0]
        elif k == "servo":
            env._servo = env._nom_servo.copy()
        elif k == "torso_mass":
            tb = env._torso_bid
            m.body_mass[tb], m.body_inertia[tb] = env._nom_mass[tb], env._nom_inertia[tb]
        elif k == "com":
            tb = env._torso_bid
            m.body_ipos[tb] = env._nom_ipos[tb]
        elif k == "mass":
            m.body_mass[:], m.body_inertia[:], m.body_ipos[:] = env._nom_mass, env._nom_inertia, env._nom_ipos
        elif k == "imu":
            env._imu_R, env._imu_gyro_bias = np.eye(3), np.zeros(3)
        elif k == "sag":
            if getattr(env, "_fs_theta", None) is not None:
                cfg_fs = env.footoff_sag
                th = np.array([0.5 * sum(cfg_fs.get(s_, (0.0, 0.0))) for s_ in "LR"])
                env._fs_theta = env._fs_gain * np.deg2rad(th)
        else:
            raise SystemExit(f"--set {s}: unknown")
    from walker_env import refresh_subtree_mass
    refresh_subtree_mass(m)


class Probe:
    """per control tick (whole episode) and per physics substep (detail window): the sole pads' floor contacts,
    the floor's yaw torque about the whole-body CoM, angular momentum by body group, servo torques"""

    def __init__(self, env, detail=None):
        import mujoco
        self.mj, self.env, m = mujoco, env, env.model
        self.floor = env._floor_gid
        self.pad = {}
        for f in (0, 1):
            for g in env._pad_gids[f]:
                nm = m.geom(g).name.split("_pad_")[1]
                self.pad[g] = (f, PAD_NAMES.index(nm))
        self.foot_bid = [int(m.geom_bodyid[env._pad_gids[f][0]]) for f in (0, 1)]
        self.sole = env._sole_gids
        grp = np.zeros(m.nbody, int)          # 0 upper body (torso, head, arms), 1 L leg, 2 R leg
        for b in range(1, m.nbody):
            nm = m.body(b).name
            grp[b] = 1 if nm.startswith("L_") and not nm.startswith("L_arm") and not nm.startswith("L_fore") else \
                2 if nm.startswith("R_") and not nm.startswith("R_arm") and not nm.startswith("R_fore") else 0
        self.grp = grp
        self.ihy = [env._servo_names.index("L_hip_yaw"), env._servo_names.index("R_hip_yaw")]
        self.dhy = [int(np.arange(m.nv)[env._sqvel][i]) for i in self.ihy]
        self.qhy = [int(np.arange(m.nq)[env._sqpos][i]) for i in self.ihy]
        self.detail = detail
        self.t_tick = 0.0
        self.sub_i = 0
        self.reset_tick()
        self.ticks = []
        self.subs = []
        self.f6 = np.zeros(6)
        self.vel = np.zeros(6)

    def reset_tick(self):
        self.N = np.zeros((2, 8))
        self.Ft = np.zeros((2, 8))
        self.V = np.zeros((2, 8))
        self.tau_c = 0.0            # floor yaw torque about the CoM, mean over substeps
        self.tau_f = np.zeros(2)    # each foot's contacts' yaw moment about that foot's sole centre
        self.tau_tors = 0.0
        self.other = 0              # floor contacts that are not sole pads (a fall collider, a servo box)
        self.ff_n = 0               # leg-on-leg contacts (summed over substeps) and their normal force
        self.ff_N = 0.0
        self.n = 0
        self.sub_i = 0

    def sub(self, m, d):
        mj = self.mj
        c = d.subtree_com[1].copy()
        N = np.zeros((2, 8))
        F = np.zeros((2, 8, 3))
        P = np.zeros((2, 8, 3))
        V = np.zeros((2, 8, 2))
        tau_c = tau_tors = 0.0
        tau_f = np.zeros(2)
        sole_c = [d.geom_xpos[g].copy() for g in self.sole]
        for i in range(d.ncon):
            con = d.contact[i]
            g1, g2 = int(con.geom1), int(con.geom2)
            if self.floor not in (g1, g2):
                b1, b2 = self.grp[m.geom_bodyid[g1]], self.grp[m.geom_bodyid[g2]]
                if {b1, b2} == {1, 2}:      # leg on leg (the feet touching each other)
                    mj.mj_contactForce(m, d, i, self.f6)
                    self.ff_n += 1
                    self.ff_N += abs(self.f6[0])
                continue
            other = g2 if g1 == self.floor else g1
            mj.mj_contactForce(m, d, i, self.f6)
            fr = con.frame.reshape(3, 3)
            Fw = fr.T @ self.f6[:3]
            tors = self.f6[3] * fr[0] if con.dim >= 4 else np.zeros(3)
            if g2 == self.floor:          # the force on the robot geom
                Fw, tors = -Fw, -tors
            r = con.pos - c
            tz = r[0] * Fw[1] - r[1] * Fw[0] + tors[2]
            tau_c += tz
            tau_tors += tors[2]
            if other not in self.pad:
                self.other += 1
                continue
            f, k = self.pad[other]
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_GEOM, other, self.vel, 0)
            N[f, k] += max(Fw[2], 0.0)
            F[f, k] += Fw
            P[f, k] = con.pos
            V[f, k] = self.vel[3:5]
            rs = con.pos - sole_c[f]
            tau_f[f] += rs[0] * Fw[1] - rs[1] * Fw[0] + tors[2]
        self.N += N
        self.Ft += np.linalg.norm(F[:, :, :2], axis=2)
        self.V += np.linalg.norm(V, axis=2)
        self.tau_c += tau_c
        self.tau_f += tau_f
        self.tau_tors += tau_tors
        self.n += 1
        t = self.t_tick + self.sub_i * float(m.opt.timestep)
        self.sub_i += 1
        if self.detail and self.detail[0] <= t <= self.detail[1]:
            mj.mj_subtreeVel(m, d)
            Lz = np.zeros(3)
            for b in range(1, m.nbody):
                w = d.cvel[b, :3]
                v = d.cvel[b, 3:] + np.cross(w, d.xipos[b] - c)
                R = d.ximat[b].reshape(3, 3)
                Lb = R @ (m.body_inertia[b] * (R.T @ w)) + m.body_mass[b] * np.cross(d.xipos[b] - c, v)
                Lz[self.grp[b]] += Lb[2]
            env = self.env
            self.subs.append(dict(
                t=t, c=c, L=d.subtree_angmom[1].copy(), Lz_grp=Lz, N=N, F=F, P=P, V=V, tau_c=tau_c, tau_f=tau_f,
                sole_c=np.array(sole_c),
                foot_wz=np.array([d.cvel[b, 2] for b in self.foot_bid]), torso_wz=float(d.cvel[1, 2]),
                foot_yaw=np.array([_yaw_of(d.xmat[b].reshape(3, 3)) for b in self.foot_bid]),
                torso_yaw=_yaw_of(d.xmat[1].reshape(3, 3)),
                hy_servo=np.array([env._servo_tau[i] for i in self.ihy]),
                hy_passive=np.array([d.qfrc_passive[j] for j in self.dhy]),
                hy_constr=np.array([d.qfrc_constraint[j] for j in self.dhy]),
                hy_q=np.array([d.qpos[j] for j in self.qhy]),
                push=d.xfrc_applied[1, :3].copy()))

    def tick_end(self, env, a, cmd):
        d = env.data
        n = max(self.n, 1)
        R = d.xmat[1].reshape(3, 3)
        psi = _yaw_of(R)
        c, s = math.cos(-psi), math.sin(-psi)
        Rh = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R
        fy = [_yaw_of(d.xmat[b].reshape(3, 3)) for b in self.foot_bid]
        fR = [d.xmat[b].reshape(3, 3) for b in self.foot_bid]
        self.ticks.append(dict(
            t=self.t_tick + env.control_dt, base=d.qpos[:7].copy(), yaw=psi,
            pitch=math.degrees(math.asin(max(-1, min(1, Rh[0, 2])))),
            roll=math.degrees(math.asin(max(-1, min(1, -Rh[1, 2])))),
            foot_yaw=np.array(fy),
            foot_tilt=np.array([[math.degrees(math.asin(max(-1, min(1, -r[2, 0])))),
                                 math.degrees(math.asin(max(-1, min(1, r[2, 1]))))] for r in fR]),
            con=np.array(env._foot_contacts(), bool), N=self.N / n, Ft=self.Ft / n, V=self.V / n,
            tau_c=self.tau_c / n, tau_f=self.tau_f / n, tau_tors=self.tau_tors / n, other=self.other,
            ff_n=self.ff_n / n, ff_N=self.ff_N / n,
            com=d.subtree_com[1].copy(),
            hy_q=np.array([d.qpos[j] for j in self.qhy]),
            a=np.asarray(a, float).copy(),
            wr=(np.asarray(env._wr_q, float).copy() if getattr(env, "_wr_q", None) is not None else np.zeros(12)),
            cmd=np.asarray(cmd, float), push=float(np.linalg.norm(d.xfrc_applied[1, :3]))))
        self.reset_tick()


_HOOK = {"probe": None}


def _install_hook():
    import mujoco
    if getattr(mujoco, "_yaw707_hooked", False):
        return
    orig = mujoco.mj_step

    def hooked(m, d, *a, **k):
        orig(m, d, *a, **k)
        p = _HOOK["probe"]
        if p is not None:
            p.sub(m, d)
    mujoco.mj_step = hooked
    mujoco._yaw707_hooked = True


def episode(run, scenario, seed, sets=(), scale=1.0, anoise=0.0, nseed=0, detail=None, chain="measured",
            out=None, tag=None, amask=()):
    """one referee episode, instrumented. Returns the summary dict (and writes the per-tick npz to out).
    amask: policy action channels (env._act_names order) held at 0 -- e.g. the residual's hip yaw only"""
    _install_hook()
    B = build(run, scenario, chain)
    EP, env, act0 = B["EP"], B["env"], B["act"]
    am = [env._act_names.index(n) if isinstance(n, str) else int(n) for n in amask]
    env.model.geom_friction[:] = B["fric0"]       # undo an earlier episode's pad edits (the reset redraws the rest)
    env.model.opt.noslip_iterations, env.model.opt.impratio, env.model.opt.cone = B["opt0"]
    rng = np.random.default_rng(1000 + int(nseed))
    probe = Probe(env, detail)
    info = {}

    def act(obs):
        a = scale * np.asarray(act0(obs), float)
        if am:
            a[am] = 0.0
        if anoise > 0.0:
            a = a + rng.normal(0.0, anoise, a.shape)
        probe._a = a
        return a

    orig_reset = env.reset

    def reset(*args, **kw):
        r = orig_reset(*args, **kw)
        info["draw_as_drawn"] = draw_of(env)
        apply_sets(env, sets, B["fric0"])
        info["draw"] = draw_of(env)
        return r
    env.reset = reset
    orig_step = EP.Driver.step

    def step(self, cmd):
        probe.t_tick = len(self.rows) * self.dt
        _HOOK["probe"] = probe
        try:
            r = orig_step(self, cmd)
        finally:
            _HOOK["probe"] = None
        probe.tick_end(env, getattr(probe, "_a", np.zeros(12)), cmd)
        return r
    EP.Driver.step = step
    try:
        res = EP.run_one(env, act, B["factory"], int(seed), False, float(env._nominal_h),
                         float(env.model.body_mass.sum()))
    finally:
        EP.Driver.step = orig_step
        env.reset = orig_reset
    T = probe.ticks
    summ = summarise(T, env.control_dt, res)
    summ.update(run=run, scenario=scenario, seed=int(seed), sets=list(sets), scale=scale, anoise=anoise, amask=list(amask),
                nseed=int(nseed), tag=tag, verdict="PASS" if res["success"] else "FAIL",
                headline=res.get("headline") or "", draw=info.get("draw"),
                metrics={k: float(v) for k, v in (res.get("metrics") or {}).items()})
    if out:
        arr = {k: np.array([x[k] for x in T]) for k in T[0]} if T else {}
        sub = {("s_" + k): np.array([x[k] for x in probe.subs]) for k in probe.subs[0]} if probe.subs else {}
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        np.savez_compressed(out, dt=env.control_dt, sim_dt=float(env.model.opt.timestep),
                            summary=np.array(json.dumps(summ, default=float)), **arr, **sub)
    return summ


def summarise(T, dt, res):
    """the episode's yaw story: drift while walking, after the stop, the largest 0.4 s swing, the last 1.5 s before
    a fall, and how much of the heading change happened with the supporting foot turning on the floor"""
    if not T:
        return {}
    t = np.array([x["t"] for x in T])
    yaw = np.unwrap(np.array([x["yaw"] for x in T]))
    fy = np.unwrap(np.array([x["foot_yaw"] for x in T]), axis=0)
    con = np.array([x["con"] for x in T])
    cmdv = np.array([x["cmd"][0] for x in T])
    xy = np.array([x["base"][:2] for x in T])
    pitch = np.array([x["pitch"] for x in T])
    fell = bool(res["fell"])
    n = len(T)
    out = dict(fell=fell, t_end=float(t[-1]))
    # supporting-foot slip: per tick the mean yaw change of the feet in contact at both ends of the tick
    dfy = np.diff(fy, axis=0)
    both = con[1:] & con[:-1]
    k = both.sum(1)
    slip = np.where(k > 0, (dfy * both).sum(1) / np.maximum(k, 1), 0.0)
    dyaw = np.diff(yaw)
    air = k == 0
    walk = np.flatnonzero(cmdv > 0.05)
    if len(walk):
        i0, i1 = int(walk[0]), int(walk[-1])
        dist = float(np.sum(np.linalg.norm(np.diff(xy[i0:i1 + 1], axis=0), axis=1)))
        out.update(walk_t0=float(t[i0]), walk_t1=float(t[i1]), walk_dist_m=dist,
                   walk_dyaw_deg=float(np.degrees(yaw[i1] - yaw[i0])),
                   walk_slip_deg=float(np.degrees(slip[i0:i1].sum())),
                   walk_air_deg=float(np.degrees(dyaw[i0:i1][air[i0:i1]].sum())),
                   walk_dyaw_per_m=float(np.degrees(yaw[i1] - yaw[i0]) / dist) if dist > 0.05 else None)
        hy = np.array([x["hy_q"] for x in T])[i0:i1 + 1]
        a = np.array([x["a"] for x in T])[i0:i1 + 1]
        wr = np.array([x["wr"] for x in T])[i0:i1 + 1]
        Nw = np.array([x["N"] for x in T])[i0:i1 + 1]
        loaded = Nw.sum(2) > 1.0                                  # (ticks, foot): the foot carries > 1 N
        npad = (Nw > 0.05).sum(2)
        ffw = np.array([x["ff_n"] for x in T])[i0:i1 + 1]
        out.update(walk_singlepad_share=float((npad[loaded] == 1).mean()) if loaded.any() else None,
                   walk_pads_mean=float(npad[loaded].mean()) if loaded.any() else None,
                   walk_ff_share=float((ffw > 0).mean()))
        out.update(walk_hipyaw_mean_deg=[float(v) for v in np.degrees(hy.mean(0))],
                   walk_hipyaw_ref_mean_deg=[float(np.degrees(wr[:, 0].mean())), float(np.degrees(wr[:, 6].mean()))],
                   walk_hipyaw_act_mean=[float(a[:, 0].mean()), float(a[:, 6].mean())])
        if i1 < n - 1 and cmdv[-1] <= 0.05:
            j1 = min(n - 1, i1 + int(round(2.0 / dt)))
            out.update(stop_dyaw_2s_deg=float(np.degrees(yaw[j1] - yaw[i1])),
                       stop_slip_2s_deg=float(np.degrees(slip[i1:j1].sum())),
                       stop_air_2s_deg=float(np.degrees(dyaw[i1:j1][air[i1:j1]].sum())))
    w = int(round(0.4 / dt))
    if n > w:
        sw = yaw[w:] - yaw[:-w]
        j = int(np.argmax(np.abs(sw)))
        out.update(spin04_deg=float(np.degrees(sw[j])), spin04_t0=float(t[j]),
                   spin04_slip_deg=float(np.degrees(slip[j:j + w].sum())),
                   spin04_air_deg=float(np.degrees(dyaw[j:j + w][air[j:j + w]].sum())))
        seg = slice(j, j + w + 1)
        N = np.array([x["N"] for x in T])[seg]
        cs = con[seg]
        stance = int(np.argmax(cs.sum(0)))
        npads = (N[:, stance] > 0.05).sum(1)
        out.update(spin04_stance="LR"[stance], spin04_stance_share=float(cs[:, stance].mean()),
                   spin04_pads_median=float(np.median(npads)), spin04_pads_min=int(npads.min()),
                   spin04_N_stance_mean=float(N[:, stance].sum(1).mean()),
                   spin04_N_other_mean=float(N[:, 1 - stance].sum(1).mean()),
                   spin04_pads_used=[PAD_NAMES[i] for i in range(8) if (N[:, stance, i] > 0.05).mean() > 0.3],
                   spin04_ff_share=float((np.array([x["ff_n"] for x in T])[seg] > 0).mean()),
                   spin04_ff_N=float(np.array([x["ff_N"] for x in T])[seg].mean()))
    if fell:
        k0 = max(0, n - 1 - int(round(1.5 / dt)))
        ex = yaw[k0:] - yaw[k0]
        out.update(t_fall=float(t[-1]), yaw_exc_last15_deg=float(np.degrees(np.max(np.abs(ex)))),
                   yaw_range_last15_deg=float(np.degrees(ex.max() - ex.min())))
    j0 = int(round(1.4 / dt))
    j1 = int(round(1.6 / dt))
    if n > j1:
        out["lean_14_16_deg"] = float(np.median(pitch[j0:j1 + 1]))
    out["yaw_end_deg"] = float(np.degrees(yaw[-1] - yaw[0]))
    return out


def cmd_draws(a):
    seeds = [int(s) for s in a.seeds.split(",")]
    B = build(a.run, a.scenario, a.chain)
    env = B["env"]
    rows = {}
    for s in seeds:
        env.reset(seed=s)
        rows[s] = draw_of(env)
    txt = json.dumps(rows, indent=1)
    if a.json:
        open(a.json, "w").write(txt)
    else:
        print(txt)


def _job(spec):
    for k, v in (("CUDA_VISIBLE_DEVICES", ""), ("JAX_PLATFORMS", "cpu"), ("MUJOCO_GL", "egl")):
        os.environ[k] = v
    try:
        return episode(**spec)
    except Exception as e:  # pragma: no cover
        import traceback
        return dict(spec, error=repr(e), tb=traceback.format_exc())


def _init_worker():
    os.environ.update(CUDA_VISIBLE_DEVICES="", JAX_PLATFORMS="cpu", MUJOCO_GL="egl", OMP_NUM_THREADS="1",
                      XLA_FLAGS="--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1")


def cmd_batch(a):
    import multiprocessing as mp
    jobs = json.load(open(a.jobs))
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            try:
                done.add(json.loads(line).get("tag"))
            except json.JSONDecodeError:
                pass
    jobs = [j for j in jobs if j.get("tag") not in done]
    print(f"{len(jobs)} jobs ({len(done)} already in {a.out})", flush=True)
    ctx = mp.get_context("spawn")
    with ctx.Pool(a.workers, initializer=_init_worker, maxtasksperchild=40) as pool, open(a.out, "a") as f:
        for i, r in enumerate(pool.imap_unordered(_job, jobs)):
            f.write(json.dumps(r, default=float) + "\n")
            f.flush()
            if (i + 1) % 10 == 0 or "error" in r:
                print(i + 1, r.get("tag"), r.get("error", ""), flush=True)


STUDENTS = ("robot_v9_walk_r6_labc_s128r24d1", "robot_v9_walk_r6_labc_s1_s128r24d2")
CF_ARMS = (
    ("base", (), 1.0), ("floor_mu_nom", ("floor_mu=nom",), 1.0), ("ankle0", ("ankle0",), 1.0),
    ("ankleall0", ("ankleall0",), 1.0), ("zero0", ("zero=0",), 1.0), ("kp_nom", ("kp=nom",), 1.0),
    ("servo_nom", ("servo=nom",), 1.0), ("torso_mass_nom", ("torso_mass=nom",), 1.0), ("com_nom", ("com=nom",), 1.0),
    ("mass_nom", ("mass=nom",), 1.0), ("imu_nom", ("imu=nom",), 1.0), ("sag_nom", ("sag=nom",), 1.0),
    ("torsion0.003", ("torsion=0.003",), 1.0), ("torsion0.01", ("torsion=0.01",), 1.0),
    ("torsion0.02", ("torsion=0.02",), 1.0), ("pad_mu0.7", ("pad_mu=0.7",), 1.0), ("pad_mu0.3", ("pad_mu=0.3",), 1.0),
    ("scale0.5", (), 0.5), ("scale0", (), 0.0),
)


def cmd_mkjobs(a):
    """the job lists: cf (seed 707's counterfactuals, two students, line + push, 1 clean + 3 action-noise repeats),
    sample (seeds 100 i + 7, i < 64, line_1m: the R6 student and the zero action)"""
    jobs = []
    if a.kind == "cf":
        # --extra 'zero_j=hip_yaw,torsion=0.05': only these arms (one --set each), else the standard list
        extra = [x for x in (a.extra or "").split(",") if x]
        arms = [(x, (x,), 1.0) for x in extra] if extra else list(CF_ARMS)
        for run in STUDENTS:
            for scen in a.scen.split(","):
                for name, sets, scale in arms:
                    for ns in range(a.repeats + 1):
                        jobs.append(dict(run=run, scenario=scen, seed=707, sets=list(sets), scale=scale,
                                         anoise=(a.anoise if ns else 0.0), nseed=ns,
                                         tag=f"{run}|{scen}|707|{name}|n{ns}"))
    elif a.kind == "sample":
        for run, scale, who in ((STUDENTS[0], 1.0, "r6"), (STUDENTS[0], 0.0, "v3")):
            for i in range(64):
                s = 100 * i + 7
                jobs.append(dict(run=run, scenario="line_1m", seed=s, sets=[], scale=scale, tag=f"{who}|line_1m|{s}",
                                 out=os.path.join(ROOT, "build", "v9_seed707_yaw", "sample", f"{who}_line_{s}.npz")))
    elif a.kind == "solver":
        # the stiffer contact solvers: heading drift on 16 seeds (R6 d1 and the zero action), and seed 707
        arms = (("noslip10", ["opt_noslip=10"]), ("ell_imp10", ["opt_cone=elliptic", "opt_impratio=10"]))
        for name, sets in arms:
            for run, scale, who in ((STUDENTS[0], 1.0, "r6"), (STUDENTS[0], 0.0, "v3")):
                for i in range(16):
                    s = 100 * i + 7
                    jobs.append(dict(run=run, scenario="line_1m", seed=s, sets=sets, scale=scale,
                                     tag=f"{who}|line_1m|{s}|{name}",
                                     out=os.path.join(ROOT, "build", "v9_seed707_yaw", "sample_" + name,
                                                      f"{who}_line_{s}.npz")))
            for run in STUDENTS:
                for ns in range(a.repeats + 1):
                    jobs.append(dict(run=run, scenario="line_1m", seed=707, sets=sets, scale=1.0,
                                     anoise=(a.anoise if ns else 0.0), nseed=ns,
                                     tag=f"{run}|line_1m|707|{name}|n{ns}"))
    elif a.kind == "mask":
        # the residual with some channels held at 0: heading drift on 16 seeds (R6 d1), and seed 707 (both students)
        roles = {"hy": ("hip_yaw",), "roll": ("hip_roll", "ankle_roll"), "pitch": ("hip_pitch", "knee", "ankle")}
        for name, rl in roles.items():
            mask = [s_ + "_" + r for s_ in "LR" for r in rl]
            for i in range(16):
                s = 100 * i + 7
                jobs.append(dict(run=STUDENTS[0], scenario="line_1m", seed=s, amask=mask,
                                 tag=f"r6|line_1m|{s}|mask_{name}",
                                 out=os.path.join(ROOT, "build", "v9_seed707_yaw", "sample_mask_" + name,
                                                  f"r6_line_{s}.npz")))
            for run in STUDENTS:
                for ns in range(a.repeats + 1):
                    jobs.append(dict(run=run, scenario="line_1m", seed=707, amask=mask,
                                     anoise=(a.anoise if ns else 0.0), nseed=ns,
                                     tag=f"{run}|line_1m|707|mask_{name}|n{ns}"))
    json.dump(jobs, open(a.out, "w"), indent=0)
    print(len(jobs), "jobs ->", a.out)


SOLVERS = (("plant (pyramidal, impratio 1, no noslip)", {}),
           ("noslip 10", dict(noslip_iterations=10)),
           ("elliptic, impratio 10", dict(cone=1, impratio=10.0)))


def cmd_bench(a):
    """the 2026-11-04 bench yaw test (sim/sole_friction.py, the measured-sole legs plant) and a creep test, under the
    plant's contact solver and two stiffer ones. Creep: the legs plant standing on both feet, its position actuators
    holding the stand; a constant yaw torque on the torso for 3 s; the feet's yaw change. A sole whose friction holds
    (torque below its Coulomb grip) does not turn at all."""
    os.environ.setdefault("MUJOCO_GL", "disabled")
    import mujoco
    import sole_friction as SF
    orig_load = SF.load
    rows = []
    for label, opt in SOLVERS:
        def load(*args, _opt=opt, **kw):
            m = orig_load(*args, **kw)
            for k, v in _opt.items():
                setattr(m.opt, k, v)
            return m
        SF.load = load
        r = SF.run(SF.SOLE)
        m = load(SF.SOLE)
        d = mujoco.MjData(m)
        tb = m.body("torso").id
        feet = [m.body("L_foot").id, m.body("R_foot").id]
        creep = {}
        for tau in (0.05, 0.1, 0.2, 0.4):
            mujoco.mj_resetData(m, d)
            for _ in range(int(1.5 / m.opt.timestep)):
                mujoco.mj_step(m, d)
            y0 = [_yaw_of(d.xmat[b].reshape(3, 3)) for b in feet]
            ty0 = _yaw_of(d.xmat[tb].reshape(3, 3))
            d.xfrc_applied[tb, 5] = tau
            for _ in range(int(3.0 / m.opt.timestep)):
                mujoco.mj_step(m, d)
            d.xfrc_applied[tb, 5] = 0.0
            dy = [math.degrees(_wrap(_yaw_of(d.xmat[b].reshape(3, 3)) - y)) for b, y in zip(feet, y0)]
            creep[tau] = dict(feet_deg_per_s=[round(x / 3.0, 3) for x in dy],
                              torso_deg=round(math.degrees(_wrap(_yaw_of(d.xmat[tb].reshape(3, 3)) - ty0)), 2))
        rows.append(dict(solver=label, yaw_tau_7p5=r["yaw_tau_7p5"], yaw_coulomb_7p5=r["yaw_coulomb_7p5"],
                         slide_ft_fn=r["slide_ft_fn"], creep=creep))
        print(json.dumps(rows[-1]), flush=True)
    SF.load = orig_load
    if a.json:
        json.dump(rows, open(a.json, "w"), indent=1)


def cmd_ep(a):
    det = tuple(float(x) for x in a.detail.split(":")) if a.detail else None
    s = episode(a.run, a.scenario, a.seed, sets=a.set or (), scale=a.scale, anoise=a.anoise, nseed=a.nseed,
                detail=det, chain=a.chain, out=os.path.abspath(a.out) if a.out else None)
    s.pop("draw", None)
    print(json.dumps(s, indent=1, default=float))


def main():
    p = argparse.ArgumentParser()
    sp = p.add_subparsers(dest="cmd", required=True)
    d = sp.add_parser("draws")
    d.add_argument("run")
    d.add_argument("scenario")
    d.add_argument("--seeds", required=True)
    d.add_argument("--json")
    d.add_argument("--chain", default="measured")
    e = sp.add_parser("ep")
    e.add_argument("run")
    e.add_argument("scenario")
    e.add_argument("seed", type=int)
    e.add_argument("--set", action="append")
    e.add_argument("--scale", type=float, default=1.0)
    e.add_argument("--anoise", type=float, default=0.0)
    e.add_argument("--nseed", type=int, default=0)
    e.add_argument("--detail")
    e.add_argument("--out")
    e.add_argument("--chain", default="measured")
    b = sp.add_parser("batch")
    b.add_argument("jobs")
    b.add_argument("out")
    b.add_argument("--workers", type=int, default=6)
    j = sp.add_parser("mkjobs")
    j.add_argument("kind", choices=("cf", "sample", "solver", "mask"))
    j.add_argument("out")
    j.add_argument("--repeats", type=int, default=3)
    j.add_argument("--anoise", type=float, default=0.05)
    j.add_argument("--extra", default="")
    j.add_argument("--scen", default="line_1m,push_gauntlet")
    bb = sp.add_parser("bench")
    bb.add_argument("--json")
    a = p.parse_args()
    for k in ("json", "jobs", "out"):
        if getattr(a, k, None):
            setattr(a, k, os.path.abspath(getattr(a, k)))
    {"draws": cmd_draws, "ep": cmd_ep, "batch": cmd_batch, "mkjobs": cmd_mkjobs, "bench": cmd_bench}[a.cmd](a)


if __name__ == "__main__":
    main()
