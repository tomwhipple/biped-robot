"""Why the v9 walk topples forward (#417): the catch-step analysis and the probe that tests it.

The record is docs/design-v6/2026-12-22-v9-catch-step.md. Four subcommands, CPU only:

  capture              static: pendulum time, support edges, the kick a flat-footed stand can hold, and
                       how far past the toe the capture point may be when a step starts and still be
                       caught (no simulation)
  reward RUN           static: what the recipe pays for swing height, against what the same swing costs,
                       and what it pays for leaning forward (weights from the run's config.json)
  traces RUN[,RUN..]   stored referee traces: forward lean, left-foot landing point and falls per seed
  probe                ROLLOUTS: which draw makes the body fall, and whether a caught step saves it.
                       Daytime only (no simulator batches 21:45-07:00); --one runs a single episode.

    E="JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1"
    env $E nice -n 10 .venv/bin/python sim/catch_step_v9.py probe --runs-dir DIR --run RUN,RUN,RUN \
        --seeds 64 --workers 4 --out build/catch_step/probe.json

Whole-robot CoM: summed here from body_mass and xipos. data.subtree_com divides by the compiled
body_subtreemass, which the envs' mass randomisation does not update, so with a drawn torso mass it is
scaled about the world origin (whole_com's test pins this).
"""
from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
for _p in (os.path.join(HERE, "mjx"), HERE, ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)

G = 9.81
TOE = 0.061                 # m: sole centre to the toe pads' centre (heel the same); measured on the plant
PLANTS = {"legs": "bimo_biped_v6legs_meas_sole.xml", "v9": "bimo_biped_v6ar_meas_sole.xml"}
LEAN_WINDOW = (1.4, 1.6)    # s: 0.4-0.6 s after the referee's walk command, before the first touchdown


# ------------------------------------------------------------------ mechanics
def whole_com(model, data):
    """Whole-robot CoM from the masses as they are now (see the module docstring)."""
    w = model.body_mass
    return (w[:, None] * data.xipos).sum(axis=0) / w.sum()


def time_constant(com_height):
    return math.sqrt(com_height / G)


def capture_point(com_x, vel_x, com_height):
    """Where the foot must be for the linear inverted pendulum to come to rest over it."""
    return com_x + vel_x * time_constant(com_height)


def latest_start(tc, swing_s, reach):
    """How far (m) past the front toe the capture point may be when a catch step starts.

    Until the foot lands the centre of pressure is at the toe at best, so the overshoot grows by
    exp(T / Tc). The step catches when the overshoot at touchdown is inside the new foot's toe, `reach`
    ahead of the old toe."""
    return reach * math.exp(-swing_s / tc)


def swing_time(angle_rad, speed, dead_s):
    """Least time (s) to move the hip through angle_rad: a cosine profile peaking at `speed`, + dead time."""
    return dead_s + 0.5 * math.pi * angle_rad / speed


def kick_survival(p_fall, kicks_per_s, seconds):
    """The chance that one kick fells the robot, if a share p_fall of episodes falls and only kicks do it."""
    return -math.log(1.0 - p_fall) / (kicks_per_s * seconds)


def uniform_share_above(lo, hi, x):
    return min(1.0, max(0.0, (hi - x) / (hi - lo)))


# ------------------------------------------------------------------ static reward ledger
def feet_phase_mean(peak, ref_peak, s2, n=400):
    """Mean of w_feet_phase's kernel over a cycle when the swing foot follows peak * sin and the target is
    ref_peak * sin (the stance foot on the floor)."""
    s = np.abs(np.sin(np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)))
    return float(np.mean(np.exp(-((peak - ref_peak) * s) ** 2 / s2)))


def lean_cost(deg, cfg):
    """Reward per step lost to a steady forward lean (the w_upright and w_orientation terms)."""
    th = math.radians(deg)
    hinge = max(0.0, th - math.radians(cfg.get("pitch_deadband_deg", 5.0)))
    return (cfg["w_upright"] * (1.0 - math.cos(th)) + cfg["w_orientation"] * math.sin(th) ** 2
            + cfg.get("w_pitch_hinge", 0.0) * hinge ** 2)


def speed_pay(cmd_v, cfg):
    """Reward per step for each m/s of forward speed below the command (the cmd_dense term)."""
    return cfg["w_track_v"] / cmd_v


def lift_ledger(ref, cfg, freq, peaks, dt=0.02):
    """Per-step mean reward of tracking the gait `ref(lift, phase)` (policy joint angles, rad) with the swing
    foot raised to each peak (m), graded against the recipe's own reference: what the height kernel and the
    joint reference pay, and what joint speed and joint acceleration cost. Kinematic: exact tracking assumed."""
    n = int(round(1.0 / (freq * dt)))
    ph = 2.0 * np.pi * np.arange(n) / n

    def joints(h):
        return np.stack([ref(h, p) for p in ph])

    goal = joints(cfg["mimic_lift"])
    soft = math.radians(cfg["joint_speed_soft_dps"])
    out = []
    for h in peaks:
        q = joints(h)
        qd = (q - np.roll(q, 1, axis=0)) / dt
        qdd = (qd - np.roll(qd, 1, axis=0)) / dt
        r = dict(peak=h, peak_dps=math.degrees(np.abs(qd).max()),
                 height=cfg["w_feet_phase"] * feet_phase_mean(h, cfg["swing_height"], cfg["feet_phase_s2"]),
                 mimic=cfg["w_mimic"] * float(np.mean(np.exp(-((q - goal) ** 2).sum(axis=1) / 0.72))),
                 speed=-cfg["w_joint_speed"] * float(np.mean((np.maximum(np.abs(qd) - soft, 0.0) ** 2).sum(axis=1))),
                 qacc=-cfg["w_qacc"] * float(np.mean((qdd ** 2).sum(axis=1))))
        r["net"] = sum(r[k] for k in ("height", "mimic", "speed", "qacc"))
        out.append(r)
    return out


# ------------------------------------------------------------------ stored traces
def trace_row(t, tc=0.186):
    """One referee trace -> the lean before the first step, and the left foot's landings."""
    n = len(t["t"])
    fell = bool(t["meta"]["fell"])
    c, s = np.cos(t["yaw"]), np.sin(t["yaw"])
    vx = np.gradient(t["x"], t["t"]) * c + np.gradient(t["y"], t["t"]) * s
    vx = np.convolve(vx, np.ones(5) / 5.0, "same")
    tilt = np.degrees(np.arccos(np.clip(t["up_z"], -1.0, 1.0)))
    con, dx = t["con_l"].astype(bool), t["foot_dx"]
    w = (t["t"] >= LEAN_WINDOW[0]) & (t["t"] <= LEAN_WINDOW[1])
    lands, k = [], 50
    while k < n - 1:
        if con[k]:
            k += 1
            continue
        j = k
        while j < n - 1 and not con[j]:
            j += 1
        if j - k >= 4 and con[j]:
            lands.append((float(t["t"][j]), float(dx[j]), float(dx[j] + TOE - vx[j] * tc)))
        k = j + 1
    return dict(seed=int(t["meta"]["seed"]), fell=fell, t_end=float(t["t"][-1]),
                lean=float(np.median(tilt[w])) if w.any() else float("nan"), landings=lands)


# ------------------------------------------------------------------ the probe (rollouts)
ABLATIONS = {
    "base": (),
    "ankle0": ("ankle_zero",),              # the ankle pitch zero offsets off
    "zero0": ("zero",),                     # every joint's zero offset off
    "mass0": ("mass",),                     # torso mass and CoM at nominal
    "kp0": ("servo",),                      # servo gains and envelope at nominal
    "imu0": ("imu",),                       # IMU mount and gyro bias off
    "clock": (),                            # phase reset: the trailing leg's swing starts at the trigger
    "step60": (), "step100": (), "step140": (),   # scripted catch step, the foot this many mm ahead of the CoM
}
STEP_S = 0.24                               # s: the scripted swing


def _nominal(env, what):
    m = env.model
    if "mass" in what:
        m.body_mass[:], m.body_inertia[:], m.body_ipos[:] = env._nom_mass, env._nom_inertia, env._nom_ipos
    if "servo" in what:
        env._servo = env._nom_servo.copy()
    if "imu" in what:
        env._imu_R, env._imu_gyro_bias = np.eye(3), np.zeros(3)
    if env._zero_off is not None:
        if "zero" in what:
            env._zero_off = np.zeros_like(env._zero_off)
        elif "ankle_zero" in what:
            for i, nm in enumerate(env._servo_names):
                if nm[2:] == "ankle":
                    env._zero_off[i] = 0.0


def draws(env):
    """The draws the probe correlates with falling. Joint zero offsets in deg, the mean of the two legs, in
    the joint's own sign (the servo serves its target plus the offset)."""
    m, tb = env.model, env._torso_bid
    off = np.degrees(env._zero_off) if env._zero_off is not None else np.zeros(env._n_servo)
    pick = {nm: float(off[i]) for i, nm in enumerate(env._servo_names)}
    return dict(torso_kg=float(m.body_mass[tb]), com_x_mm=float(1000 * m.body_ipos[tb, 0]),
                com_z_mm=float(1000 * m.body_ipos[tb, 2]), kp=float(env._servo[0]),
                noload=float(env._servo[3]), mu=float(m.geom_friction[env._floor_gid, 0]),
                imu_pitch=float(np.degrees(env._imu_R[0, 2])),
                **{j: 0.5 * (pick["L_" + j] + pick["R_" + j]) for j in ("hip_pitch", "knee", "ankle")})


class ScriptedStep:
    """Drives one leg's pitch chain through a swing that lands `ahead` m in front of the CoM."""

    def __init__(self, env, leg, ahead):
        import mujoco
        self.env, self.leg, self.ahead, self.k, self.x = env, leg, ahead, 0, None
        self.n = int(round(STEP_S / env.control_dt))
        self.idx = [env._servo_names.index("LR"[leg] + "_" + j) for j in ("hip_pitch", "knee", "ankle")]
        self.d = mujoco.MjData(env.model)
        self.gid = env._sole_gids[leg]
        self.start = env.data.geom_xpos[self.gid].copy()

    def targets(self):
        """Joint targets this tick: inverse kinematics with the torso where it is now, the sole level."""
        import mujoco
        env, d = self.env, self.d
        self.k += 1
        u = min(1.0, self.k / self.n)
        s = u * u * (3.0 - 2.0 * u)
        yaw = 2.0 * math.atan2(env.data.qpos[6], env.data.qpos[3])
        fwd = np.array([math.cos(yaw), math.sin(yaw)])
        x0 = float(self.start[:2] @ fwd)
        x1 = float(whole_com(env.model, env.data)[:2] @ fwd) + self.ahead
        goal = np.array([x0 + s * (x1 - x0), env._sole_z0 + 0.03 * math.sin(math.pi * u), 0.0])
        d.qpos[:] = env.data.qpos
        a = [env.model.jnt_qposadr[env.model.joint(env._servo_names[i]).id] for i in self.idx]
        if d.qpos[a[1]] > -0.25:
            d.qpos[a[0]] -= 0.15                         # the flexion branch
            d.qpos[a[1]] = -0.3

        def err(x):
            d.qpos[a] = x
            mujoco.mj_kinematics(env.model, d)
            p = d.geom_xpos[self.gid]
            r = d.geom_xmat[self.gid].reshape(3, 3)
            # the sole's long axis (its first) level. Height counts least: a straight leg cannot reach the
            # floor 10 cm ahead until the body has come down, and then the placement is what matters
            e = np.array([p[:2] @ fwd, p[2], 0.1 * r[2, 0]]) - goal
            return e * np.array([1.0, 0.2, 1.0])

        # damped Gauss-Newton from the last tick's answer, only ever downhill; the knee stays flexed
        x = d.qpos[a].copy() if self.x is None else self.x
        e, lam = err(x), 1e-4
        for _ in range(25):
            J = np.stack([(err(x + 1e-5 * np.eye(3)[i]) - e) / 1e-5 for i in range(3)], axis=1)
            x2 = x - np.clip(np.linalg.solve(J.T @ J + lam * np.eye(3), J.T @ e), -0.3, 0.3)
            x2[1] = min(x2[1], -0.05)
            e2 = err(x2)
            if e2 @ e2 < e @ e:
                x, e, lam = x2, e2, 0.3 * lam
            else:
                lam *= 10.0
        self.x = x
        return x.copy()


def _to_action(env, q):
    d, lo, hi = env._default, env._lo, env._hi
    return np.clip(np.where(q >= d, (q - d) / np.maximum(hi - d, 1e-9), (q - d) / np.maximum(d - lo, 1e-9)), -1.0, 1.0)


def episode(env, act, seed, arm, vx, seconds, trigger_mm=0.0):
    """One walk at vx after a 1 s stand, seed and draws as the referee's. Returns a dict."""
    import eval_precision as EP
    drv = EP.Driver(env, act, seed, False)
    _nominal(env, ABLATIONS[arm])
    dr = draws(env)
    dt = env.control_dt
    lean, prev, script, trig_t, ov = [], None, None, None, {}

    def wrapped(obs):
        a = act(obs)
        if script is not None and script.k < script.n + 3:
            q = script.targets()
            pol = {i: k for k, i in enumerate(env._pi)} if not env._all_pol else None
            full = _to_action_joint(env, script.idx if pol is None else [pol[i] for i in script.idx], q)
            a = a.copy()
            for i, v in full.items():
                a[i] = v
        return a

    drv.act = wrapped
    term = False
    for k in range(int(round(seconds / dt))):
        t = k * dt
        _, term = drv.step((0, 0, 0, 1, 0) if t < 1.0 else (vx, 0, 0, 1, 0))
        com = whole_com(env.model, env.data)
        yaw = EP._yaw(env.data.qpos)
        f = np.array([math.cos(yaw), math.sin(yaw)])
        v = 0.0 if prev is None else float((com - prev)[:2] @ f) / dt
        ov["v"] = v if "v" not in ov else 0.6 * ov["v"] + 0.4 * v
        prev = com
        up = env.data.sensordata[env._up_id:env._up_id + 3]
        if LEAN_WINDOW[0] <= t <= LEAN_WINDOW[1]:
            lean.append(math.degrees(math.asin(np.clip(-up[0], -1, 1))))
        if t >= 1.0 and trig_t is None:
            feet = [float((env.data.geom_xpos[g] - com)[:2] @ f) for g in env._sole_gids]
            con = env._foot_contacts()
            over = ov["v"] * time_constant(com[2]) - (max(feet) + TOE)
            if con[0] and con[1] and 1000.0 * over > trigger_mm:
                trig_t = t + dt
                leg = int(np.argmin(feet))
                if arm == "clock":
                    env._gait_phase = 0.0 if leg == 0 else -math.pi
                elif arm.startswith("step"):
                    script = ScriptedStep(env, leg, float(arm[4:]) / 1000.0)
        if term:
            break
    return dict(seed=seed, arm=arm, fell=bool(term), t_end=len(drv.rows) * dt, trigger=trig_t,
                lean=-float(np.median(lean)) if lean else float("nan"), dx=float(drv.rows[-1]["x"] - drv.rows[0]["x"]),
                draws=dr)


def _to_action_joint(env, pol_idx, q):
    full = env._default.copy()
    full[pol_idx] = q
    a = _to_action(env, full)
    return {i: float(a[i]) for i in pol_idx}


def _job(args):
    runs_dir, run, seeds, arms, vx, seconds = args
    import eval_precision as EP
    env, _, rd = _env(runs_dir, run, seconds + 1.0)
    act = EP.load_policy(rd, env.observation_space.shape[0], env.action_space.shape[0])
    out = []
    for s in seeds:
        base = episode(env, act, s, "base", vx, seconds)
        out.append(dict(run=run, **base))
        if base["fell"]:                              # the other arms only where there is a fall to explain
            out += [dict(run=run, **episode(env, act, s, a, vx, seconds)) for a in arms if a != "base"]
    return out


def night(now=None):
    """Tom's rule: no simulator batches between 21:45 and 07:00."""
    t = (now or datetime.datetime.now()).time()
    return t >= datetime.time(21, 45) or t < datetime.time(7, 0)


def rank_corr(a, b):
    r = [np.argsort(np.argsort(np.asarray(x, float))) for x in (a, b)]
    return float(np.corrcoef(r[0], r[1])[0, 1])


def summarise(rows):
    """Falls per arm over the paired falling draws, and the rank correlations over all base episodes."""
    base = [r for r in rows if r["arm"] == "base"]
    falls = [r for r in base if r["fell"]]
    lines = [f"base: {len(falls)} of {len(base)} fall ({len(falls) / max(1, len(base)):.0%})"]
    for arm in ABLATIONS:
        a = [r for r in rows if r["arm"] == arm]
        if arm != "base" and a:
            saved = sum(not r["fell"] for r in a)
            lines.append(f"{arm:8s} saves {saved} of {len(a)} falling draws ({saved / len(a):.0%})")
    base = [r for r in base if math.isfinite(r["lean"])]      # an episode over before the window has no lean
    falls = [r for r in base if r["fell"]]
    if len(base) > 4:
        fell =[float(r["fell"]) for r in base]
        lines.append(f"lean 0.5 s after the command, fallers {np.median([r['lean'] for r in falls] or [np.nan]):.1f} "
                     f"deg, the rest {np.median([r['lean'] for r in base if not r['fell']] or [np.nan]):.1f}")
        for k in base[0]["draws"]:
            x = [r["draws"][k] for r in base]
            lines.append(f"  {k:10s} rank corr with lean {rank_corr(x, [r['lean'] for r in base]):+.2f}, "
                         f"with falling {float(np.corrcoef(x, fell)[0, 1]) if 0 < sum(fell) < len(fell) else 0:+.2f}")
    return "\n".join(lines)


# ------------------------------------------------------------------ commands
def cmd_capture(_):
    import mujoco
    import paths
    print("plant | mass kg | CoM z mm | Tc s | toe / heel from CoM mm | flat-foot kick limit fwd / back m/s | "
          "latest start, mm past the toe, for a step landing 60 / 100 / 140 mm past the old toe")
    for name, xml in PLANTS.items():
        m = mujoco.MjModel.from_xml_path(paths.resolve_plant(xml))
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        c = whole_com(m, d)
        tc = time_constant(c[2])
        x = float(d.geom_xpos[m.geom("L_sole").id][0] - c[0])
        late = []
        for reach in (0.06, 0.10, 0.14):
            ang = (reach + 0.05) / 0.2964               # the foot starts 50 mm behind; hip height 296 mm
            T = swing_time(ang, 0.87 * 4.04, 0.10)
            late.append(f"{1000 * latest_start(tc, T, reach):.0f} ({T:.2f} s)")
        print(f"{name} | {m.body_mass.sum():.3f} | {1000 * c[2]:.0f} | {tc:.3f} | {1000 * (x + TOE):.0f} / "
              f"{1000 * (TOE - x):.0f} | {(x + TOE) / tc:.2f} / {(TOE - x) / tc:.2f} | " + " / ".join(late))


def _env(runs_dir, run, seconds):
    import eval_precision as EP
    import paths
    rd = os.path.join(runs_dir, run)
    with open(os.path.join(rd, "config.json")) as f:
        cfg = json.load(f)
    return EP.make_env(cfg, seconds, False, paths.resolve_plant(cfg["xml_path"])), cfg, rd


def cmd_reward(a):
    env, cfg, _ = _env(a.runs_dir, a.run, 10.0)
    peaks = [0.001, 0.005, 0.010, 0.014, 0.020, 0.025, 0.030, 0.035]

    def ref(h, phase):
        env.mimic_lift = h
        return env._mimic_ref(np.array([a.vx, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]), phase, 0.75)

    print(f"{a.run}: swing_height {cfg['swing_height']}, mimic_lift {cfg['mimic_lift']}, walk {a.vx} m/s, 0.75 Hz")
    print("peak mm | height kernel | joint reference | joint speed | joint acceleration | sum | peak joint speed deg/s")
    for r in lift_ledger(ref, cfg, 0.75, peaks):
        print(f"{1000 * r['peak']:.0f} | " + " | ".join(f"{r[k]:+.3f}" for k in ("height", "mimic", "speed", "qacc", "net"))
              + f" | {r['peak_dps']:.0f}")
    v = 0.5 * sum(cfg["cmd_v_range"])
    print(f"forward speed below the command pays {0.01 * speed_pay(v, cfg):.3f} per step per 0.01 m/s (cmd {v:.3f})")
    for deg in (5, 10, 15, 20):
        print(f"a steady {deg} deg lean costs {lean_cost(deg, cfg):.3f} per step")
    g = cfg["train"]["discounting"]
    print(f"discount {g}: horizon {0.02 / (1 - g):.2f} s; a fall 0.5 / 1.0 / 1.5 s ahead weighs "
          + " / ".join(f"{g ** (T / 0.02):.2f}" for T in (0.5, 1.0, 1.5)))


def cmd_traces(a):
    import glob

    import referee_trace as R
    rows = []
    for run in a.run.split(","):
        for p in sorted(glob.glob(os.path.join(a.runs_dir, run, "traces", f"{a.scenario}_s*.npz"))):
            rows.append(dict(run=run, **trace_row(R.load(p))))
    print("seed | falls | lean 0.5 s after the command, deg (median over runs) | left landing, mm ahead of the "
          "torso | capture margin to the toe at landing, mm")
    for s in sorted({r["seed"] for r in rows}):
        q = [r for r in rows if r["seed"] == s]
        ld = [x for r in q for x in r["landings"] if x[0] < 7.0]
        print(f"{s} | {sum(r['fell'] for r in q)}/{len(q)} | {np.median([r['lean'] for r in q]):.1f} | "
              + (f"{1000 * np.median([x[1] for x in ld]):+.0f} | {1000 * np.median([x[2] for x in ld]):+.0f}" if ld else "- | -"))
    f = [r["lean"] for r in rows if r["fell"]]
    u = [r["lean"] for r in rows if not r["fell"]]
    print(f"lean: fallers {np.median(f):.1f} deg (n {len(f)}, {min(f):.1f}-{max(f):.1f}), the rest {np.median(u):.1f} "
          f"(n {len(u)}, {min(u):.1f}-{max(u):.1f})" if f and u else "one class only")


def cmd_probe(a):
    runs, seeds = a.run.split(","), [100 * i + 7 for i in range(a.seeds)]
    arms = list(ABLATIONS) if a.arms == "all" else a.arms.split(",")
    if a.one is not None:
        import eval_precision as EP
        env, _, rd = _env(a.runs_dir, runs[0], a.seconds + 1.0)
        act = EP.load_policy(rd, env.observation_space.shape[0], env.action_space.shape[0])
        print(json.dumps(episode(env, act, a.one, arms[0], a.vx, a.seconds)))
        return
    if night():
        raise SystemExit("probe: no simulator batches between 21:45 and 07:00 (Tom, 2026-12-09); --one runs one episode")
    from multiprocessing import get_context
    chunks = [(a.runs_dir, r, seeds[i::4], arms, a.vx, a.seconds) for r in runs for i in range(4)]
    with get_context("spawn").Pool(min(4, a.workers)) as pool:
        rows = [r for c in pool.imap_unordered(_job, chunks) for r in c]
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as f:
            json.dump(rows, f)
    for r in runs:
        print(f"== {r}\n" + summarise([x for x in rows if x["run"] == r]))
    print("== pooled\n" + summarise(rows))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("capture").set_defaults(fn=cmd_capture)
    for name, fn in (("reward", cmd_reward), ("traces", cmd_traces), ("probe", cmd_probe)):
        q = sub.add_parser(name)
        q.add_argument("--runs-dir", default=os.path.join(ROOT, "sim", "runs"))
        q.add_argument("--run", required=True)
        q.set_defaults(fn=fn)
        if name == "reward":
            q.add_argument("--vx", type=float, default=0.145)
        if name == "traces":
            q.add_argument("--scenario", default="line_1m")
        if name == "probe":
            q.add_argument("--seeds", type=int, default=64)
            q.add_argument("--arms", default="all")
            q.add_argument("--vx", type=float, default=0.24)
            q.add_argument("--seconds", type=float, default=9.0)
            q.add_argument("--workers", type=int, default=4)
            q.add_argument("--one", type=int, default=None, metavar="SEED", help="a single episode of arms[0]")
            q.add_argument("--out", default=None)
    a = p.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
