"""Walk v9 study (#417, 2026-12-18): the open-loop walk studies of the no-STS3250 campaign
(sim/gate_no3250.py, sim/static_gait.py, sim/design_gates.py) re-run on the torso-v9 armed body
with the arms HELD at the folded rest (shoulder -15 / elbow -95, neck 0 -- dimensions_v6.ARM_REST,
mjx/robot_plant.HOLD_DEG), plus the analytic body-sensitivity numbers. Nothing in the existing
studies is edited: this driver wraps them.

Why a wrapper: static_gait.run_walk pads every actuator after the 12 leg joints with an ABSOLUTE 0
target (static_gait.py run_walk inv(), "neck (and any extra joints) held at 0"), so in every
gate_no3250 walk / sweep / envelope on an armed plant the arms go from the plant's folded qpos0 to
HANGING (0 = straight down) at the first tick. Here run_walk's own `hook` returns the 17-joint target
with the arms at the rest pose (HOLD), and the same hook counts, per joint and per control tick
(50 Hz, the torque of the last physics substep of the previous tick -- what run_walk's own
track_torque reads), the time the servo torque sits at >= 80 % of that joint's stall.
`gate_no3250.py arms` (mode_arms / _arms_job) builds the LUMPED getup_v6_shoulder r6_asdrawn plant
and holds the arms at shoulder +15 / elbow 0 (gate_no3250.py:338-363), so it cannot measure v9;
`arms` here is the uncommitted 2026-10-06 driver of no3250_arms_walk_rest_folded.txt rebuilt:
walk_with_arm_contacts at ARM_REST on BI.plant_xml(BI.asdrawn(DesignParams(self_collide=True)), g).

    E="CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl SIM_WORKERS=3"
    env $E .venv/bin/python sim/walk_v9_study.py body       # -> walk_v9_2026-12-18_body.txt
    env $E .venv/bin/python sim/walk_v9_study.py walk       # -> _walk.txt and _envelope.txt
    env $E .venv/bin/python sim/walk_v9_study.py arms       # -> _arms_walk_rest_folded.txt
    env $E .venv/bin/python sim/walk_v9_study.py sweep      # -> _sweep.txt
    env $E .venv/bin/python sim/walk_v9_study.py analytic   # -> _sensitivity.txt (sway, pendulum, Gate A)
    env $E .venv/bin/python sim/walk_v9_study.py grid       # -> _arm_walk_grid.txt (CAD, one process)

Plants:
  v9 study plants   gate_no3250.cad_plant(74.5 / 55.0): BI.plant_xml(DesignParams(), g, arms=True)
                    -> asdrawn() -> design_torso() -> _torso_v9 (the CAD-inertial v9 body, generator
                    collision primitives), and the robot's servo masses: BI.plant_xml(DesignParams(),
                    None, arms=True, plan="hips") (74.5 g at the hip rolls only)
  v9 deploy plant   build/v6/sim/bimo_biped_v6ar_meas.xml (this worktree, built by make plant-data)
  v8 deploy plant   /home/claw/code/robot/build/v6/sim/bimo_biped_v6ar_meas.xml (main 875df9d6, built
                    2026-11-30, before 337180e8 "Torso v9"; read only)
  legs plant        build/v6/sim/bimo_biped_v6legs_meas_sole.xml
"""
from __future__ import annotations

import dataclasses
import datetime
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
os.environ.setdefault("MUJOCO_GL", "egl")

import gate_no3250 as GN  # noqa: E402  (registers the study servo entries and SETS, also in pool workers)
import design_gates as DG  # noqa: E402
import static_gait as SG  # noqa: E402
from gen_plant_v6 import DesignParams  # noqa: E402

OUT = os.path.join(ROOT, "docs", "design-v6")
TAG = "walk_v9_2026-12-18"
TMP = os.environ.get("TMPDIR", "/tmp")
HOLD_DEG = {"neck_yaw": 0.0, "shoulder": -15.0, "elbow": -95.0}     # mjx/robot_plant.HOLD_DEG = ARM_REST
ROBOT_SET = GN._mix_name("2.8x", GN.HIP_ROLLS)   # mix_2.8x_2_L_hip_roll-R_hip_roll: the robot's servo set
V9_DEPLOY = os.path.join(ROOT, "build", "v6", "sim", "bimo_biped_v6ar_meas.xml")
V8_DEPLOY = "/home/claw/code/robot/build/v6/sim/bimo_biped_v6ar_meas.xml"
LEGS_XML = os.path.join(ROOT, "build", "v6", "sim", "bimo_biped_v6legs_meas_sole.xml")
STALL = {"sts3215": DG.SERVOS["sts3215"]["stall"], "sts3250": DG.SERVOS["sts3250"]["stall"]}


# ------------------------------------------------------------------ bookkeeping
def git_head():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return "?"


def header(lines):
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    h = [f"# {now}, branch sim/walk-v9 at {git_head()} + working tree (worktree robot-walk-v9, mira, CPU only,",
         f"# SIM_WORKERS={os.environ.get('SIM_WORKERS', '?')}). Driver: sim/walk_v9_study.py {' '.join(sys.argv[1:])}"]
    return "\n".join(h + [f"# {x}" if x else "#" for x in lines]) + "\n"


class Out:
    """print to stdout (the /tmp log) and collect for the docs file."""
    def __init__(self, name):
        self.path = os.path.join(OUT, f"{TAG}_{name}.txt")
        self.buf = []

    def __call__(self, s=""):
        print(s, flush=True)
        self.buf.append(s)

    def write(self, head):
        with open(self.path, "w") as f:
            f.write(head + "\n".join(self.buf) + "\n")
        print(f"wrote {self.path}", flush=True)


def write_tmp(src, tag):
    path = os.path.join(TMP, f"walkv9_{tag}_{os.getpid()}.xml")
    with open(path, "w") as f:
        f.write(src)
    return path


def robot_plant():
    """the v9 CAD-inertial study plant with the robot's servo masses (STS3250 at the hip rolls)."""
    import build_v6_inertia as BI
    src, _ = BI.plant_xml(DesignParams(), None, arms=True, plan="hips")
    return write_tmp(src, "hips")


# ------------------------------------------------------------------ the arm hold + >80 % stall hook
class Hold:
    """run_walk hook: hold the non-leg actuators at HOLD_DEG (hold=True) and count time at >= 80 % stall."""

    def __init__(self, hold=True, frac=0.8):
        self.hold, self.frac = hold, frac
        self.pad = None

    def _init(self, env):
        names = env._act_names
        self.na = env._nq_act
        self.names = names
        self.pad = np.array([math.radians(HOLD_DEG.get(n[2:] if n[:2] in ("L_", "R_") else n, 0.0)) for n in names[12:]])
        self.stall = np.array(env._servo[2], dtype=float)
        self.ticks = 0
        self.n_hi = np.zeros(self.na)
        self.run = np.zeros(self.na)
        self.longest = np.zeros(self.na)
        self.dt = env.control_dt

    def __call__(self, t, env, qc):
        if self.pad is None:
            self._init(env)
        else:   # the torque the previous control tick ended on
            hi = np.abs(np.asarray(env._servo_tau, dtype=float)) >= self.frac * self.stall
            self.n_hi += hi
            self.run = np.where(hi, self.run + 1, 0)
            self.longest = np.maximum(self.longest, self.run)
        self.ticks += 1
        if self.hold and len(qc) < self.na:
            return np.concatenate([qc, self.pad[:self.na - len(qc)]])
        return qc

    def summary(self):
        if self.pad is None:
            return None
        return dict(names=self.names, frac_hi=(self.n_hi / max(1, self.ticks)).tolist(),
                    t_hi=(self.n_hi * self.dt).tolist(), longest_hi=(self.longest * self.dt).tolist(),
                    ticks=self.ticks, dt=self.dt)


def run_one(p, xml, set_name, gait=None, run=None, tl_kw=None, seed=0, hold=True, track=True):
    g = dict(GN.GAIT, **(gait or {}), **(tl_kw or {}))
    tl, w = SG.walk_timeline(p, **g)
    h = Hold(hold=hold)
    r = SG.run_walk(p, xml, tl, w, seed=seed, per_joint=GN.SETS[set_name] or None,
                    track_torque=track, track_speed=track, hook=h, **(run or {}))
    r["hi80"] = h.summary()
    return r


def _job(args):
    label, p, xml, set_name, gait, run, tl_kw, hold, track = args
    run = dict(run)
    seed = run.pop("seed", 0)
    t0 = time.time()
    r = run_one(p, xml, set_name, gait, run, tl_kw, seed=seed, hold=hold, track=track)
    r["wall_s"] = time.time() - t0
    return label, r


def plant_mass(xml):
    import mujoco
    return float(sum(mujoco.MjModel.from_xml_path(xml).body_mass))


# ------------------------------------------------------------------ walk (+ envelope)
def _seed_table(o, res):
    """rows: variant -> per case: up / OK of the seeds, worst CoM margin and clearance over the seeds."""
    by = {}
    for label, r in res:
        v, cl, _ = label.split("|")
        by.setdefault(v, {}).setdefault(cl, []).append(r)
    for v, cases in by.items():
        parts, tu, tk, mm = [], 0, 0, []
        for cl, rs in cases.items():
            up = sum((not r["fell"]) and r["steps_completed"] == r["n_steps"] for r in rs)
            ok = sum(bool(r["ok"]) for r in rs)
            tu += up; tk += ok
            mm += [r["min_margin"] for r in rs if r["steps_completed"] > 0 and not r["fell"]]
            parts.append(f"{cl.strip()[:15]} {up}/{len(rs)}")
        n = sum(len(rs) for rs in cases.values())
        o(f"   {v[:62]:62s} up {tu:2d}/{n}  OK {tk:2d}/{n}   [{'; '.join(parts)}]   "
          f"CoM margin (runs that stayed up) >= {1e3 * min(mm) if mm else float('nan'):5.1f} mm")


def mode_walk():
    p = DesignParams()
    t0 = time.time()
    x50, x15, xh = GN.cad_plant(74.5), GN.cad_plant(55.0), robot_plant()
    print(f"plants built in {time.time() - t0:.0f} s", flush=True)
    V = [  # (label, xml, set, hold the arms at rest)
        ("A  design: STS3250 rolls+knees [74.5 g]", x50, "3250", True),
        ("B  STS3215 everywhere [55 g]", x15, "3215", True),
        ("C7 3215, P coef x3 rolls + knees [55 g]", x15, "3215_p3rk", True),
        ("C8 3215, P coef x4 rolls + knees [55 g]", x15, "3215_p4rk", True),
        ("R  robot: 3250 hip rolls, 2.8x [plan hips]", xh, ROBOT_SET, True),
        ("R0 robot set, arms HANGING (old pad)", xh, ROBOT_SET, False),
        ("Rv9 robot set, v9 deploy plant (meas)", V9_DEPLOY, ROBOT_SET, True),
        ("Rv8 robot set, v8 deploy plant (main)", V8_DEPLOY, ROBOT_SET, True),
    ]
    masses = {vl: plant_mass(x) for vl, x, _, _ in V}
    jobs = []
    for vl, xml, sn, hold in V:
        for cl, ckw, tkw in GN.CASES4:
            jobs.append((f"{vl:44s} | {cl}", p, xml, sn, {}, dict(ckw), tkw, hold, True))
    t0 = time.time()
    res = GN.pmap(_job, jobs)
    wall = time.time() - t0
    o = Out("walk")
    o("== Gate D, 4 cases (8 steps, step 6 cm, lift 4 cm, shift 1.6 s/60 mm, swing 1.6 s, land 0.5 s), deploy servo model,")
    o("   arms HELD at the folded rest (shoulder -15 / elbow -95, neck 0) unless the row says HANGING")
    o("   plant masses: " + ", ".join(f"{vl.split('[')[0].split(':')[0].strip()} {m:.3f} kg" for vl, m in masses.items()))
    last, n_ok, n_up = None, 0, 0
    summ = {}
    for label, r in res:
        v = label.split("|")[0].strip()
        if last is not None and v != last:
            o(f"   -> {n_up}/4 stayed up 8/8, {n_ok}/4 OK (clearance rule too)\n")
            n_ok = n_up = 0
        last = v
        n_ok += bool(r["ok"])
        n_up += (not r["fell"]) and r["steps_completed"] == r["n_steps"]
        summ.setdefault(v, []).append(r)
        o(SG.fmt_row(label, r))
    o(f"   -> {n_up}/4 stayed up 8/8, {n_ok}/4 OK (clearance rule too)")
    o("\n== summary (min CoM margin = static_gait's K.com_margin, the CoM's distance inside the stance sole outline,")
    o("   minimum over every swing window of the done steps; worst case of the 4)")
    for v, rs in summ.items():
        up = sum((not r["fell"]) and r["steps_completed"] == r["n_steps"] for r in rs)
        ok = sum(bool(r["ok"]) for r in rs)
        mm = min((r["min_margin"] for r in rs if r["steps_completed"] > 0), default=float("nan"))
        cl = min((r["min_clear_peak"] for r in rs if r["steps_completed"] > 0), default=0.0)
        tilt = max(r["tilt_max"] for r in rs)
        o(f"   {v:46s} up {up}/4  OK {ok}/4   CoM margin >= {1e3 * mm:5.1f} mm   clear >= {1e3 * cl:4.0f} mm   tilt <= {tilt:5.1f} deg")
    o(f"\n   ({len(jobs)} walks, {wall:.0f} s wall on {GN.n_workers()} workers)")
    # ---- seed robustness of the same 4 cases (roll play, backlash and the env's draws follow the seed)
    o("\n== seed robustness: the 4 Gate D cases x seeds 0-4 (the rows above are seed 0), stayed up 8/8 / OK of 20")
    SV = [v for v in V if v[0].split()[0] in ("A", "C8", "R", "R0", "Rv9", "Rv8")]
    SV.append(("Rv8h robot set, v8 deploy plant, arms HANGING", V8_DEPLOY, ROBOT_SET, False))
    sjobs = [(f"{vl}|{cl}|{s}", p, xml, sn, {}, dict(ckw, seed=s), tkw, hold, False)
             for vl, xml, sn, hold in SV for cl, ckw, tkw in GN.CASES4 for s in range(5)]
    t0 = time.time()
    sres = GN.pmap(_job, sjobs)
    _seed_table(o, sres)
    o(f"   ({len(sjobs)} walks, {time.time() - t0:.0f} s wall)")
    # ---- gait levers on the v9 robot set (sway reference, cadence, lift), same 4 cases x 5 seeds
    o("\n== gait levers on the v9 body, the robot's set (plan hips), arms held at rest: 4 cases x seeds 0-4")
    LV = [("L0 default (bias_y -5 mm, shift 1.6 / swing 1.6 / land 0.5, lift 40)", {}),
          ("L1 CoM aim on the centreline (bias_y 0)", dict(bias_y=0.0)),
          ("L2 CoM aim 10 mm inboard (bias_y -10 mm)", dict(bias_y=-0.010)),
          ("L3 CoM aim 15 mm inboard (bias_y -15 mm)", dict(bias_y=-0.015)),
          ("L4 faster: shift 1.2 swing 1.2 land 0.4", dict(t_shift=1.2, t_swing=1.2, t_land=0.4)),
          ("L5 slower: shift 2.0 swing 2.0 land 0.6", dict(t_shift=2.0, t_swing=2.0, t_land=0.6)),
          ("L6 lift 30 mm", dict(lift_h=0.03)),
          ("L7 step 40 mm", dict(step=0.04)),
          ("L8 land_out 20 mm, swing_out 15 mm", dict(land_out=0.020, swing_out=0.015))]
    ljobs = [(f"{vl}|{cl}|{s}", p, xh, ROBOT_SET, gkw, dict(ckw, seed=s), tkw, True, False)
             for vl, gkw in LV for cl, ckw, tkw in GN.CASES4 for s in range(5)]
    t0 = time.time()
    lres = GN.pmap(_job, ljobs)
    _seed_table(o, lres)
    o(f"   ({len(ljobs)} walks, {time.time() - t0:.0f} s wall)")
    head = header([
        "Gate D walk (gate_no3250 mode_walk's rows that matter) on the torso-v9 armed body, the arms HELD at the",
        "folded rest through run_walk's hook. Old: docs/design-v6/no3250_walk_bearingA.txt (2026-10-06, the latest",
        "armed no3250_walk log, arms HANGING -- the 0 pad) and no3250_mixed28_arms.txt (2026-10-02) for the robot's",
        "set. Differences from those: the v9 torso (deck 50.6 mm higher, turned yaw servos, pack/boards moved),",
        "the arms held at rest (R0 repeats the robot's set with the old hanging pad as the control), the robot's",
        "set on its own servo masses (plan hips), and Rv9/Rv8: the same driver on the dressed deploy plants",
        "(CAD-fitted collision, measured stops) of this worktree (v9) and of main 875df9d6 (v8, built 2026-11-30).",
        "The walk timeline's pelvis shift is solved on the generator's own DesignParams() body (static_gait",
        "walk_timeline -> v6_kin.load), as in every old log -- the same commanded shift for every plant.",
        "Added (not in the old logs): the 4 cases over seeds 0-4 (seed robustness; Rv8h = the v8 deploy plant with the",
        "old hanging pad) and gait levers on the v9 robot set (CoM aim / sway reference, cadence, lift, step, landing)."])
    o.write(head)
    # ---- envelope from the same runs
    e = Out("envelope")
    JN = DG.JN
    e("== peak demand in the deploy-model walk, max over the 4 Gate D cases (the walk file's runs), arms held at rest")
    e("   torque x = stall / peak |tau|, speed x = no-load speed / peak |qd| (design-stage rule: torque >= 1.5x, speed >= 2x);")
    e("   >80% = time fraction of control ticks (50 Hz) with |tau| >= 0.8 stall, worst case and side; longest = the")
    e("   longest continuous stretch at >= 80 % stall (s). Falls stop the run: B's peaks are up to the fall.")
    for v, rs in summ.items():
        if v.startswith("R0"):
            continue
        sn = [j for j in jobs if j[0].split("|")[0].strip() == v][0][3]
        na = len(rs[0]["peak_tau"])
        tq, qd, fr, lg = np.zeros(na), np.zeros(na), np.zeros(na), np.zeros(na)
        for r in rs:
            tq = np.maximum(tq, r["peak_tau"]); qd = np.maximum(qd, r["peak_qd"])
            fr = np.maximum(fr, r["hi80"]["frac_hi"]); lg = np.maximum(lg, r["hi80"]["longest_hi"])
        stall, w0 = np.array(rs[0]["stall"]), np.array(rs[0]["w0"])
        names = rs[0]["hi80"]["names"]
        e(f"-- {v}: {sum(r['ok'] for r in rs)}/4 cases OK, {sum((not r['fell']) for r in rs)}/4 up")
        e(f"     {'joint':12s} {'servo':>12s} {'tau_pk':>7s} {'stall':>6s} {'%stall':>6s} {'torque x':>8s} {'qd_pk':>6s} {'w0':>5s} {'speed x':>8s} {'>80%':>6s} {'longest':>8s}")
        for i, n in enumerate(names):
            if n.startswith("R_"):
                continue
            j = names.index("R_" + n[2:]) if n.startswith("L_") else i
            tqi, qdi = max(tq[i], tq[j]), max(qd[i], qd[j])
            fri, lgi = max(fr[i], fr[j]), max(lg[i], lg[j])
            sv = GN.SETS[sn].get(n, "sts3215") if n in JN else "sts3215"
            flag = "  <--" if (stall[i] / max(tqi, 1e-9) < 1.5 or w0[i] / max(qdi, 1e-9) < 2.0) else ""
            e(f"     {n[2:] if n[:2] in ('L_', 'R_') else n:12s} {sv:>12s} {tqi:7.2f} {stall[i]:6.2f} {100 * tqi / stall[i]:5.0f}% "
              f"{stall[i] / max(tqi, 1e-9):8.1f} {qdi:6.2f} {w0[i]:5.2f} {w0[i] / max(qdi, 1e-9):8.1f} {100 * fri:5.1f}% {lgi:7.2f}s{flag}")
    head = header([
        "Envelope (gate_no3250 mode_envelope part 1) on the torso-v9 armed body, arms held at the folded rest, with",
        "the time at >= 80 % stall added (Hold hook: per control tick, run_walk's own torque signal). Old:",
        "docs/design-v6/no3250_envelope.txt (2026-09-26, ARMLESS 1.79/1.67 kg CAD plant, no time-above measure).",
        "Part 2 of the old file (Gate B's one-step test, design_gates.run_servo) is not re-run here."])
    e.write(head)


# ------------------------------------------------------------------ sweep
SWEEP_CASES = [("nominal (mu 0.7, play 3, lash 1, lag 2 Hz + 80 ms)", {})]
SWEEP_CASES += [(f"friction mu {mu}", dict(mu=mu)) for mu in (0.3, 0.5, 1.0)]
SWEEP_CASES += [("no play, no backlash (best case chains)", dict(play_deg=0.0, backlash_deg=0.0)),
                ("play 1 deg on rolls", dict(play_deg=1.0)),
                ("play 5 deg on rolls", dict(play_deg=5.0)),
                ("backlash 2 deg", dict(backlash_deg=2.0)),
                ("mass x0.85", dict(mass_scale=0.85)), ("mass x1.15", dict(mass_scale=1.15)),
                ("payload 60 g on the deck front", dict(payload=0.06)),
                ("payload 120 g on the deck front", dict(payload=0.12)),
                ("servos -15 % (stall and speed)", dict(servo_scale=0.85)),
                ("servos -30 %", dict(servo_scale=0.70)),
                ("floor tilt +2 deg (fore-aft)", dict(floor_tilt_deg=2.0)),
                ("floor tilt -2 deg (fore-aft)", dict(floor_tilt_deg=-2.0)),
                ("no lag / no dead time (ideal chain)", dict(lag_hz=0.0, delay_ticks=0)),
                ("mu 0.3 + play 5 + servos -15 %", dict(mu=0.3, play_deg=5.0, servo_scale=0.85))]


def mode_sweep():
    p = DesignParams()
    only = os.environ.get("SWEEP_ONLY")
    x50, xh = GN.cad_plant(74.5), robot_plant()
    variants = [("M7 robot: 2 STS3250 at the hip rolls, others 2.8x [plan hips]", xh, ROBOT_SET, True),
                ("A  design: 6 STS3250 [74.5 g]", x50, "3250", True),
                ("M7h control: the robot's set on the same v9 plant, arms HANGING (the old 0 pad)", xh, ROBOT_SET, False),
                ("M7v8 control: the robot's set on main's v8 deploy plant (v6ar_meas), arms held", V8_DEPLOY, ROBOT_SET, True)]
    if only:
        variants = [v for v in variants if v[0].split()[0] in only.split(",")]
    o = Out("sweep")
    t_all = time.time()
    for vl, xml, sn, hold in variants:
        o(f"== {vl}  (plant {plant_mass(xml):.3f} kg, arms {'held at rest' if hold else 'HANGING'}, 8 steps, lift 4 cm, worst of 3 seeds)")
        jobs = [(f"{cl}#{s}", p, xml, sn, {}, dict(ckw, seed=s), {}, hold, False) for cl, ckw in SWEEP_CASES for s in range(3)]
        t0 = time.time()
        res = GN.pmap(_job, jobs)
        by = {}
        for label, r in res:
            by.setdefault(label.split("#")[0], []).append(r)
        n = 0
        for cl, _ in SWEEP_CASES:
            rs = by[cl]
            worst = min(rs, key=lambda r: (r["ok"], r["steps_completed"], r["min_clear_peak"]))
            n += all(r["ok"] for r in rs)
            o(SG.fmt_row(cl, worst) + f"   ({sum(r['ok'] for r in rs)}/3 seeds ok)")
        o(f"   -> {n}/{len(SWEEP_CASES)} cases OK on every seed   ({time.time() - t0:.0f} s wall)\n")
    o(f"   (total {time.time() - t_all:.0f} s wall on {GN.n_workers()} workers)")
    head = header([
        "gate_no3250 mode_sweep (static_gait's Gate C/D adversity matrix, worst of 3 seeds) on the torso-v9 armed",
        "body, arms HELD at the folded rest. Old: docs/design-v6/no3250_mixsweep28rolls_arms_bearingA.txt (M7, the",
        "robot's set, 2026-10-06, arms hanging, its 55 g plant) and no3250_mixsweep28_arms_bearingA.txt (A with arms,",
        "arms hanging); no3250_sweep.txt (2026-09-26) is the ARMLESS 1.79 kg plant. M7 here runs on the robot's own",
        "servo masses (plan hips: 74.5 g at the hip rolls) instead of the old 55 g plant. Two controls run with the",
        "same driver: M7h (v9, arms hanging as in the old logs) and M7v8 (main's v8 deploy plant, arms held)."])
    o.write(head)


# ------------------------------------------------------------------ arms walk with contacts
ARM_CASES = GN.CASES4 + (("turn -15 mu 0.7 play 3", {}, dict(turn_deg=-15.0)),)


def _arms_job(args):
    import getup_v6_shoulder as S
    sn, cl, pp, xml, ckw, tkw = args
    arm_rest = (HOLD_DEG["shoulder"], HOLD_DEG["elbow"])     # dimensions_v6.ARM_REST
    return S.walk_with_arm_contacts(pp, xml, per_joint=GN.SETS[sn] or None, arm_pose=arm_rest, **ckw, **tkw)


def mode_arms():
    import build_v6_inertia as BI
    pp = BI.asdrawn(DesignParams(self_collide=True))
    t0 = time.time()
    x15 = write_tmp(BI.plant_xml(pp, 55.0)[0], "sc55")
    x50 = write_tmp(BI.plant_xml(pp, 74.5)[0], "sc745")
    xh = write_tmp(BI.plant_xml(pp, None, plan="hips")[0], "schips")
    print(f"plants built in {time.time() - t0:.0f} s", flush=True)
    sets = (("3250", x50), ("3215", x15), ("3215_p3rk", x15), ("3215_p4rk", x15), (ROBOT_SET, xh))
    jobs = [(sn, cl, pp, xml, ckw, tkw) for sn, xml in sets for cl, ckw, tkw in ARM_CASES]
    # the same walks with the timeline solved on DesignParams() (no arms) as gate_no3250 walk / this driver's
    # walk mode do: the armed asdrawn() generator body commands a ~4 mm smaller first pelvis shift
    p0 = DesignParams()
    jobs += [(sn, cl, p0, xml, ckw, tkw) for sn, xml in sets for cl, ckw, tkw in ARM_CASES]
    t0 = time.time()
    res = GN.pmap(_arms_job, jobs)
    o = Out("arms_walk_rest_folded")
    o(f"== Gate D, 4 cases + the -15 turn at mu 0.7 x arm contacts, CAD-inertial plant with the as-drawn arms "
      f"(build_v6_inertia, torso v9, self-collision on), arms held at the folded rest pose shoulder -15 / elbow -95: "
      f"55 g servos {plant_mass(x15):.3f} kg, 74.5 g at the six roll + knee joints {plant_mass(x50):.3f} kg, "
      f"the robot's set (STS3250 at the hip rolls) {plant_mass(xh):.3f} kg")
    import static_gait as _SG
    for k, ((sn, cl, ppx, *_), r) in enumerate(zip(jobs, res)):
        if k == len(jobs) // 2:
            sh = [1e3 * _SG.walk_timeline(q, n_steps=8, step=0.06, lift_h=0.04)[0].keys[4].pelvis[1] for q in (pp, p0)]
            o(f"\n== the same, the walk timeline solved on DesignParams() (no arms; as gate_no3250 walk and the walk file)"
              f" instead of the asdrawn p: first pelvis shift {sh[1]:.1f} mm instead of {sh[0]:.1f} mm")
        o(f"{sn[:28]:28s} {cl}  {'FELL' if r['fell'] else 'up  '} tilt_max {r['tilt_max']:5.1f} deg  "
          f"arm-vs-leg contacts {r['arm_leg_contacts']:6d}  pairs {r['pairs']}")
    o(f"\n   ({len(jobs)} walks, {time.time() - t0:.0f} s wall on {GN.n_workers()} workers)")
    head = header([
        "The arms walk at the folded rest pose: gate_no3250's four Gate D cases + the -15 turn at mu 0.7, arm-vs-leg",
        "contacts, through getup_v6_shoulder.walk_with_arm_contacts with arm_pose = ARM_REST (shoulder -15 / elbow -95),",
        "on the torso-v9 body. Plant: BI.plant_xml(BI.asdrawn(DesignParams(self_collide=True)), servo_g) -- 55 g at the",
        "six roll + knee places for the 3215 sets, 74.5 g for the 3250 set -- and plan=\"hips\" for the robot's set",
        f"({ROBOT_SET}). The same construction as no3250_arms_walk_rest_folded.txt (2026-10-06,",
        "uncommitted driver, rebuilt here); what differs is the body (torso v9: the deck, girdle and shoulders 50.6 mm",
        "higher, the turned yaw servos, the pack and boards moved; the shoulder range -20..270 since 4de59428).",
        "walk_with_arm_contacts runs the whole timeline even after a fall (FELL = torso up-z < 0.5 at some tick).",
        "Block 2 (added): the same walks with walk_timeline solved on DesignParams() (no arms) as in the walk file;",
        "the old driver passed the asdrawn p, whose generator body (arms hanging, the torso NOT raised for v9 --",
        "plant_xml raises batt_layer_h only for the inertial plant) commands a smaller pelvis shift. Self-collision",
        "on/off was checked separately and changes nothing here (the robot's set, nominal case, identical rows)."])
    o.write(head)


# ------------------------------------------------------------------ body numbers
LEG_PARTS = ("hip_yaw", "hip", "thigh", "shin", "ankle_blk", "foot")


def _is_leg(name):
    return name[:2] in ("L_", "R_") and name[2:] in LEG_PARTS


def pose_rest(m, d, q12, torso_pos, torso_quat=(1, 0, 0, 0)):
    """v6_kin.set_pose, but every joint after the 12 leg joints stays at qpos0 (the arms' folded rest,
    neck 0) -- K.set_pose zeroes them, which HANGS the arms (joint 0 = hanging, qpos0 = ref = rest)."""
    import mujoco
    d.qpos[:] = m.qpos0
    d.qpos[0:3] = torso_pos
    d.qpos[3:7] = torso_quat
    d.qpos[7:19] = q12
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)


def sole_z(m, d):
    """lowest point of the foot bodies' collision geoms (spheres / boxes / capsules exactly, others by rbound)."""
    import mujoco
    lo = 1e9
    for g in range(m.ngeom):
        b = m.body(int(m.geom_bodyid[g])).name
        if b not in ("L_foot", "R_foot") or m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        t, s = m.geom_type[g], m.geom_size[g]
        z = d.geom_xpos[g][2]
        R = d.geom_xmat[g].reshape(3, 3)
        if t == mujoco.mjtGeom.mjGEOM_SPHERE:
            z -= s[0]
        elif t == mujoco.mjtGeom.mjGEOM_BOX:
            z -= float(np.abs(R[2, :]) @ s)
        elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
            z -= s[0] + abs(R[2, 2]) * s[1]
        else:
            z -= m.geom_rbound[g]
        lo = min(lo, z)
    return lo


def body_numbers(xml, p=None, drop=0.0):
    """measured on the MuJoCo model at the stand pose (legs straight, drop 0; or the walk's crouch, drop 0.02),
    the arms at their folded rest (qpos0)."""
    import mujoco
    p = p or DesignParams()
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    k = DG.standing_key(p, drop)
    q12 = DG.q_of(p, k) if drop else np.zeros(12)
    pose_rest(m, d, q12, torso_pos=k.pelvis)
    z0 = sole_z(m, d)
    jl = lambda n: d.xanchor[m.joint(n).id].copy()   # noqa: E731
    hip = 0.5 * (jl("L_hip_pitch") + jl("R_hip_pitch"))
    hroll = 0.5 * (jl("L_hip_roll") + jl("R_hip_roll"))
    names = [m.body(i).name for i in range(m.nbody)]
    up = [i for i in range(1, m.nbody) if not _is_leg(names[i])]
    above_yaw = up
    above_pitch = up + [i for i in range(1, m.nbody) if names[i][2:] in ("hip_yaw", "hip")]

    def group(ids, about):
        M = float(sum(m.body_mass[i] for i in ids))
        c = sum(m.body_mass[i] * d.xipos[i] for i in ids) / M
        Iyy = 0.0
        for i in ids:
            R = d.ximat[i].reshape(3, 3)
            Iw = R @ np.diag(m.body_inertia[i]) @ R.T
            r = d.xipos[i] - about
            Iyy += Iw[1, 1] + m.body_mass[i] * (r[0] ** 2 + r[2] ** 2)
        return M, c, Iyy
    Mu, cu, Iu = group(above_yaw, hip)
    yaw = d.xpos[m.body("torso").id].copy()          # the torso origin: the hip-yaw axis on the centreline
    _, _, Iu_yaw = group(above_yaw, yaw)
    _, _, Iu_c = group(above_yaw, cu)
    Mp, cp, Ip = group(above_pitch, hip)
    allb = list(range(1, m.nbody))
    Mt, ct, _ = group(allb, hip)
    _, _, Ic = group(allb, ct)       # whole body about its own CoM
    sh = 0.5 * (jl("L_shoulder") + jl("R_shoulder")) if "L_shoulder" in [m.joint(j).name for j in range(m.njnt)] else None
    return dict(xml=xml, mass=Mt, com_h=ct[2] - z0, com_x=ct[0] - hip[0], hip_h=hip[2] - z0, hroll_h=hroll[2] - z0,
                upper_mass=Mu, upper_com_above_hip=cu[2] - hip[2], upper_com_x=cu[0] - hip[0], upper_Iyy_hip=Iu,
                upper_com_above_yaw=cu[2] - yaw[2], yaw_above_hip=yaw[2] - hip[2], upper_Iyy_yaw=Iu_yaw, upper_Iyy_com=Iu_c,
                upperP_mass=Mp, upperP_com_above_hip=cp[2] - hip[2], upperP_Iyy_hip=Ip, Iyy_com=Ic,
                shoulder_above_hip=None if sh is None else sh[2] - hip[2],
                shoulder_above_sole=None if sh is None else sh[2] - z0, sole_z=z0,
                torso_mass=float(m.body_mass[m.body("torso").id]))


def plants_for_body():
    import build_v6_inertia as BI
    out = [("legs (v6legs_meas_sole, torso v8 as built)", LEGS_XML, BI.asbuilt_legs()),
           ("v8 armed (main's v6ar_meas, 2026-11-30)", V8_DEPLOY, DesignParams()),
           ("v9 armed (v6ar_meas, this worktree)", V9_DEPLOY, DesignParams())]
    return out


def mode_body():
    import build_v6_inertia as BI
    o = Out("body")
    rows = plants_for_body()
    t0 = time.time()
    rows += [("v9 study plant cad_plant(74.5)", GN.cad_plant(74.5), DesignParams()),
             ("v9 study plant cad_plant(55)", GN.cad_plant(55.0), DesignParams()),
             ("v9 study plant plan hips", robot_plant(), DesignParams()),
             ("v9 arms-walk plant (self_collide, hips)",
              write_tmp(BI.plant_xml(BI.asdrawn(DesignParams(self_collide=True)), None, plan="hips")[0], "bsch"), DesignParams())]
    print(f"plants built in {time.time() - t0:.0f} s", flush=True)
    o("== body numbers, measured on the MuJoCo models (mj_forward), stand pose = legs straight (qpos 0) with the")
    o("   arms at their folded rest (qpos0: shoulder -15 / elbow -95), torso at static_gait's standing height.")
    o("   upper body = every body that is not a leg link (torso + pi_bay + head + arms + forearms: above the hip YAW);")
    o("   upper(P) = that + both hip_yaw carriers + both hip yokes (everything above the hip PITCH axis).")
    o("   heights are above the hip-pitch axis (mean of L/R joint anchors) or the sole (lowest foot collision point);")
    o("   Iyy_hip = inertia about the y axis through the hip-pitch axis; Iyy_com = whole body about its own CoM.")
    o(f"   {'plant':44s} {'mass':>6s} {'torso':>6s} {'upper':>6s} {'up CoM':>7s} {'up x':>6s} {'Iyy_hip':>9s} "
      f"{'upP':>6s} {'upP CoM':>7s} {'IyyP_hip':>9s} {'CoM h':>6s} {'CoM x':>6s} {'hip h':>6s} {'sh/hip':>7s} {'sh/sole':>7s} {'Iyy_com':>9s}")
    o(f"   {'':44s} {'kg':>6s} {'kg':>6s} {'kg':>6s} {'mm':>7s} {'mm':>6s} {'g m2':>9s} {'kg':>6s} {'mm':>7s} {'g m2':>9s} "
      f"{'mm':>6s} {'mm':>6s} {'mm':>6s} {'mm':>7s} {'mm':>7s} {'g m2':>9s}")
    res = {}
    for lab, xml, p in rows:
        for drop in (0.0, 0.02):
            b = body_numbers(xml, p, drop)
            res[(lab, drop)] = b
            sh = "    -  " if b["shoulder_above_hip"] is None else f"{1e3 * b['shoulder_above_hip']:7.1f}"
            ss = "    -  " if b["shoulder_above_sole"] is None else f"{1e3 * b['shoulder_above_sole']:7.1f}"
            o(f"   {(lab + (' crouch 20' if drop else '')):44s} {b['mass']:6.3f} {b['torso_mass']:6.3f} {b['upper_mass']:6.3f} "
              f"{1e3 * b['upper_com_above_hip']:7.1f} {1e3 * b['upper_com_x']:+6.1f} {1e3 * b['upper_Iyy_hip']:9.2f} "
              f"{b['upperP_mass']:6.3f} {1e3 * b['upperP_com_above_hip']:7.1f} {1e3 * b['upperP_Iyy_hip']:9.2f} "
              f"{1e3 * b['com_h']:6.1f} {1e3 * b['com_x']:+6.1f} {1e3 * b['hip_h']:6.1f} {sh} {ss} {1e3 * b['Iyy_com']:9.2f}")
    v8, v9 = res[(rows[1][0], 0.0)], res[(rows[2][0], 0.0)]
    o("\n== v9 vs v8 armed (deploy plants, stand pose)")
    o(f"   upper-body mass {v8['upper_mass']:.3f} -> {v9['upper_mass']:.3f} kg ({1e3 * (v9['upper_mass'] - v8['upper_mass']):+.0f} g); "
      f"upper CoM above the hip-pitch axis {1e3 * v8['upper_com_above_hip']:.1f} -> {1e3 * v9['upper_com_above_hip']:.1f} mm "
      f"({1e3 * (v9['upper_com_above_hip'] - v8['upper_com_above_hip']):+.1f} mm)")
    o(f"   upper Iyy about the hips {1e3 * v8['upper_Iyy_hip']:.2f} -> {1e3 * v9['upper_Iyy_hip']:.2f} g m2 "
      f"({100 * (v9['upper_Iyy_hip'] / v8['upper_Iyy_hip'] - 1):+.0f} %); shoulders above the hip axis "
      f"{1e3 * v8['shoulder_above_hip']:.1f} -> {1e3 * v9['shoulder_above_hip']:.1f} mm "
      f"({1e3 * (v9['shoulder_above_hip'] - v8['shoulder_above_hip']):+.1f} mm)")
    o(f"   whole-body CoM over the sole {1e3 * v8['com_h']:.1f} -> {1e3 * v9['com_h']:.1f} mm; total {v8['mass']:.3f} -> {v9['mass']:.3f} kg")
    o(f"   the hip-yaw axis (torso origin) is {1e3 * v9['yaw_above_hip']:.1f} mm above the hip-pitch axis: upper CoM above the YAW axis "
      f"{1e3 * v8['upper_com_above_yaw']:.1f} -> {1e3 * v9['upper_com_above_yaw']:.1f} mm")
    o(f"   upper Iyy about the yaw axis {1e3 * v8['upper_Iyy_yaw']:.2f} -> {1e3 * v9['upper_Iyy_yaw']:.2f} g m2 "
      f"({100 * (v9['upper_Iyy_yaw'] / v8['upper_Iyy_yaw'] - 1):+.0f} %); about the upper body's own CoM "
      f"{1e3 * v8['upper_Iyy_com']:.2f} -> {1e3 * v9['upper_Iyy_com']:.2f} g m2 ({100 * (v9['upper_Iyy_com'] / v8['upper_Iyy_com'] - 1):+.0f} %)")
    st = res[(rows[5][0], 0.0)]
    o("\n== does build_v6_inertia.plant_xml / asdrawn (the study plants) produce the v9 upper body?")
    o(f"   study plan-hips vs v9 deploy: mass {st['mass']:.4f} vs {v9['mass']:.4f} kg, upper {st['upper_mass']:.4f} vs "
      f"{v9['upper_mass']:.4f} kg, upper CoM {1e3 * st['upper_com_above_hip']:.2f} vs {1e3 * v9['upper_com_above_hip']:.2f} mm, "
      f"Iyy_hip {1e3 * st['upper_Iyy_hip']:.3f} vs {1e3 * v9['upper_Iyy_hip']:.3f} g m2, shoulders "
      f"{1e3 * st['shoulder_above_hip']:.1f} vs {1e3 * v9['shoulder_above_hip']:.1f} mm")
    head = header([
        "Body numbers for the walk-v9 study: legs-only / v8 armed / v9 armed plants and the v9 study plants the",
        "walk drivers build (gate_no3250.cad_plant -> build_v6_inertia.plant_xml(DesignParams(), g, arms=True)).",
        f"v8 armed = {V8_DEPLOY} (main 875df9d6 lacks 337180e8 / a467b86d,",
        "the torso-v9 commits; the generated plants are not in git, this is the one built there on 2026-11-30)."])
    o.write(head)


# ------------------------------------------------------------------ analytic: sway, statics, pendulum, Gate A
def _subtree(m, b):
    out = [b]
    for i in range(m.nbody):
        if i != b and m.body_parentid[i] in out and i not in out:
            out.append(i)
    # parents precede children in MuJoCo's body order, so one pass is complete
    return out


def static_torques(m, d, stance="L"):
    """single-support statics (zero velocity, the stance foot the only support): each stance-leg joint carries
    gravity's moment of every body on the far side from the foot; each swing-leg joint that of its own subtree."""
    g = np.array([0.0, 0.0, -9.81])
    out = {}
    swing = "R" if stance == "L" else "L"
    allb = set(range(1, m.nbody))
    for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll"):
        for side in (stance, swing):
            jid = m.joint(f"{side}_{j}").id
            child = int(m.jnt_bodyid[jid])
            sub = set(_subtree(m, child))
            ids = (allb - sub) if side == stance else sub
            a, ax = d.xanchor[jid], d.xaxis[jid]
            mom = sum(np.cross(d.xipos[i] - a, m.body_mass[i] * g) for i in ids)
            out[f"{'st' if side == stance else 'sw'}_{j}"] = float(mom @ ax)
    return out


def above_hiproll(m, d, stance="L"):
    """mass and CoM height above the stance hip-roll axis of everything the stance hip roll carries."""
    jid = m.joint(f"{stance}_hip_roll").id
    sub = set(_subtree(m, int(m.jnt_bodyid[jid])))
    ids = [i for i in range(1, m.nbody) if i not in sub]
    M = float(sum(m.body_mass[i] for i in ids))
    c = sum(m.body_mass[i] * d.xipos[i] for i in ids) / M
    return M, c[2] - d.xanchor[jid][2]


def sway_case(xml, p, own_shift, lift=0.04, step=0.06, drop=0.02, bias_y=-0.005):
    """the first step of static_gait.walk_timeline (stance L, R at mid-swing) on the plant `xml`.
    own_shift: solve the pelvis on this plant (arms at rest); else the walk's commanded shift (generator body)."""
    import mujoco
    import v6_kin as K
    k = DG.standing_key(p, drop)
    feet = {"L": k.footL.copy(), "R": k.footR.copy()}
    target = feet["L"] + np.array([step / 2, -p.hip_sep, 0.0])
    target[2] = p.roll_h
    mid = 0.5 * (feet["R"] + target) + np.array([0, 0, lift])
    if own_shift:
        m = mujoco.MjModel.from_xml_path(xml)
        d = mujoco.MjData(m)
        orig = K.set_pose
        K.set_pose = lambda mm, dd, q, torso_pos=(0, 0, 1.0), torso_quat=(1, 0, 0, 0): pose_rest(mm, dd, q, torso_pos, torso_quat)
        try:
            pel = SG.solve_pelvis(m, d, p, k.pelvis, feet, "L", mid, bias=(0.0, bias_y))
        finally:
            K.set_pose = orig
    else:
        mg, dg = K.load(DesignParams())
        pel = SG.solve_pelvis(mg, dg, DesignParams(), k.pelvis, feet, "L", mid, bias=(0.0, bias_y))
    pel[2] = k.pelvis[2]
    key = DG.Key(pel, feet["L"], mid)
    q = DG.q_of(p, key)
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    pose_rest(m, d, q, torso_pos=pel)
    mg_, c = K.com_margin(m, d, p, "L")
    cy = p.foot_y_off
    inner = c[1] - (cy - p.foot_w / 2)
    outer = (cy + p.foot_w / 2) - c[1]
    tq = static_torques(m, d, "L")
    Ma, ha = above_hiproll(m, d, "L")
    return dict(shift=pel[1], hip_roll_deg=math.degrees(q[1]), com_y=c[1] - cy, inner=inner, outer=outer, margin=mg_,
                tq=tq, M_above=Ma, h_above=ha)


def mode_analytic():
    import build_v6_inertia as BI
    import v6_kin as K
    o = Out("sensitivity")
    plants = [("legs", LEGS_XML, BI.asbuilt_legs()), ("v8 armed", V8_DEPLOY, DesignParams()),
              ("v9 armed", V9_DEPLOY, DesignParams())]
    hs = DesignParams()
    o("== (a) lateral sway and single-support statics: the first step of static_gait.walk_timeline (stance L, the R foot")
    o(f"   at mid-swing: lift 40 mm, step 60 mm, crouch 20 mm, bias_y -5 mm: solve_pelvis aims the CoM 5 mm inboard of the")
    o("   stance ANKLE-ROLL line, y = 0 of the foot frame -- i.e. 23.5 mm inboard of the sole centreline);")
    o("   'own' = pelvis shift solved on that plant (arms at rest), 'cmd' = the shift the walk commands (solved on the")
    o("   generator's DesignParams() body, the same for every plant). CoM y from the sole centreline (+ outboard), and its")
    o(f"   distance to the sole's inner / outer edge (sole {1e3 * hs.foot_w:.0f} mm wide, centreline {1e3 * hs.foot_y_off:+.1f} mm"
      f" outboard of the ankle); torques = gravity statics, |N*m|.")
    o(f"   {'plant':10s} {'shift':5s} {'y mm':>6s} {'hroll':>6s} {'CoM y':>6s} {'inner':>6s} {'outer':>6s} {'margin':>7s} "
      f"{'st hroll':>8s} {'%3250':>6s} {'%3215':>6s} {'st aroll':>8s} {'st hpitch':>9s} {'st knee':>8s} {'st ankle':>8s} {'sw hroll':>8s} "
      f"{'M_above':>7s} {'h_above':>7s} {'+3deg':>6s}")
    sway = {}
    for lab, xml, p in plants:
        for own in (True, False):
            r = sway_case(xml, p, own)
            sway[(lab, own)] = r
            t = r["tq"]
            extra = r["M_above"] * 9.81 * r["h_above"] * math.sin(math.radians(3.0))
            o(f"   {lab:10s} {'own' if own else 'cmd':5s} {1e3 * r['shift']:6.1f} {r['hip_roll_deg']:6.1f} {1e3 * r['com_y']:+6.1f} "
              f"{1e3 * r['inner']:6.1f} {1e3 * r['outer']:6.1f} {1e3 * r['margin']:7.1f} {abs(t['st_hip_roll']):8.3f} "
              f"{100 * abs(t['st_hip_roll']) / STALL['sts3250']:5.0f}% {100 * abs(t['st_hip_roll']) / STALL['sts3215']:5.0f}% "
              f"{abs(t['st_ankle_roll']):8.3f} {abs(t['st_hip_pitch']):9.3f} {abs(t['st_knee']):8.3f} {abs(t['st_ankle']):8.3f} "
              f"{abs(t['sw_hip_roll']):8.3f} {r['M_above']:7.3f} {1e3 * r['h_above']:7.1f} {extra:6.3f}")
    o(f"   stall at 11.1 V: STS3250 {STALL['sts3250']:.2f} N*m (the robot's hip rolls), STS3215 {STALL['sts3215']:.2f} N*m.")
    o("   +3deg = the extra stance hip-roll torque if the carried mass leans 3 deg (the roll play) about the hip-roll axis:")
    o("   M_above * g * h_above * sin 3 deg -- where the CoM HEIGHT enters the hip-roll load (the static load at a level")
    o("   torso is M_above * g * lever and does not depend on height).")
    # ---- (b) pendulum
    o("\n== (b) single-support inverted pendulum and the torso pitch mode")
    o("   T_c = sqrt(h/g) (point mass at the CoM height over the sole); f_c = 1/(2 pi T_c); physical pendulum about the")
    o("   sole: T_p = sqrt((Iyy_com + m h^2)/(m g h)). Gait clock 0.7-0.8 Hz: one step (half a cycle) 0.714-0.625 s;")
    o("   e-folds per step = half-period / T_c (how far an uncorrected lean grows over one step: e^(that)).")
    o("   torso pitch mode: the upper body (above the hip-pitch axis) on the hip-pitch servos' P stiffness, kp 12 N*m/rad")
    o("   per STS3215 (walker_env, kp_scale 1 on the hip pitch in every set): f = sqrt((n kp - M g h)/I_hip) / 2 pi,")
    o("   n = 2 servos (double support) or 1 (single support).")
    o(f"   {'plant':10s} {'pose':8s} {'m kg':>6s} {'h mm':>6s} {'T_c s':>6s} {'f_c Hz':>6s} {'T_p s':>6s} {'e/0.714':>8s} {'e/0.625':>8s} "
      f"{'upP kg':>6s} {'hP mm':>6s} {'IP g m2':>8s} {'f2 Hz':>6s} {'f1 Hz':>6s}")
    for lab, xml, p in plants:
        for drop in (0.0, 0.02):
            b = body_numbers(xml, p, drop)
            h = b["com_h"]
            Tc = math.sqrt(h / 9.81)
            Tp = math.sqrt((b["Iyy_com"] + b["mass"] * h * h) / (b["mass"] * 9.81 * h))
            M, hp, I = b["upperP_mass"], b["upperP_com_above_hip"], b["upperP_Iyy_hip"]
            fs = []
            for n in (2, 1):
                k = n * 12.0 - M * 9.81 * hp
                fs.append(math.sqrt(k / I) / (2 * math.pi) if k > 0 else float("nan"))
            o(f"   {lab:10s} {'crouch20' if drop else 'straight':8s} {b['mass']:6.3f} {1e3 * h:6.1f} {Tc:6.3f} {1 / (2 * math.pi * Tc):6.2f} "
              f"{Tp:6.3f} {0.714 / Tc:8.2f} {0.625 / Tc:8.2f} {M:6.3f} {1e3 * hp:6.1f} {1e3 * I:8.2f} {fs[0]:6.2f} {fs[1]:6.2f}")
    # ---- (c) Gate A on the CAD plants
    o("\n== (c) design_gates Gate A evaluated on the plant XMLs (v6_kin.load swapped for the XML and v6_kin.set_pose for")
    o("   pose_rest, which keeps the arms at their folded rest; design_gates itself and its pinned DesignParams() default")
    o("   are untouched -- the first block is the pinned default exactly as `design_gates.py` runs it, for reference)")
    import contextlib
    import io
    orig_load, orig_set = K.load, K.set_pose
    for lab, xml, p in [("generator default DesignParams() (the pinned gate)", None, DesignParams())] + plants:
        buf = io.StringIO()
        try:
            if xml:
                import mujoco
                K.load = lambda pp, _x=xml: (lambda mm: (mm, mujoco.MjData(mm)))(mujoco.MjModel.from_xml_path(_x))
                K.set_pose = lambda mm, dd, q, torso_pos=(0, 0, 1.0), torso_quat=(1, 0, 0, 0): pose_rest(mm, dd, q, torso_pos, torso_quat)
            with contextlib.redirect_stdout(buf):
                r = DG.gate_a(p, verbose=True)
        finally:
            K.load, K.set_pose = orig_load, orig_set
        o(f"-- {lab}" + (f": {xml}" if xml else ""))
        for line in buf.getvalue().splitlines():
            o("   " + line)
        a2 = r["A2"]["poses"]["mid_swing"]
        o(f"   [summary] mass {r['mass']:.3f} kg, CoM z {1e3 * r['com_z_stand']:.1f} mm, A1 y* {1e3 * r['A1']['y_star']:.1f} mm "
          f"hip roll {r['A1']['hip_roll_deg']:.1f} deg, A2 y_lift {1e3 * r['A2']['y_lift']:.1f} mm mid-swing margin "
          f"{1e3 * a2.get('margin', float('nan')):.1f} mm, A3 best {1e3 * (r['A3'] or {}).get('margin', float('nan')):.1f} mm, "
          f"A5 crouch {1e3 * r['A5']['crouch_depth']:.0f} mm, A {'PASS' if r['A_pass'] else 'FAIL'}")
    head = header([
        "Body sensitivity of the open-loop walk, analytic (no dynamics): (a) the lateral sway and single-support",
        "statics at the walk's first step, (b) the inverted-pendulum and torso-pitch time scales vs the RL recipe's",
        "gait clock (0.7-0.8 Hz), (c) design_gates Gate A on the plant XMLs instead of the generator body.",
        f"Plants: legs {LEGS_XML}; v8 armed {V8_DEPLOY} (main, 2026-11-30); v9 armed {V9_DEPLOY}."])
    o.write(head)


# ------------------------------------------------------------------ CAD: arm walking-grid clearance
SCREEN = 40.0      # mm: bounding-box screen (the old file used 12)


def mode_grid():
    sys.path.insert(0, os.path.join(ROOT, "cad", "v6"))
    sys.path.insert(0, os.path.join(ROOT, "cad"))
    import assembly_v6 as A
    import dimensions_v6 as Vd
    t0 = time.time()
    legs, ljoints = A.leg_chain("L")
    arms, ajoints = A.arm_chain("L")
    print(f"chains built in {time.time() - t0:.0f} s", flush=True)
    Ta = A.pose_transforms(ajoints, [Vd.ARM_REST_SHOULDER, Vd.ARM_REST_ELBOW])
    arm_p = [(lab, Ta[idx] * s) for idx, lab, _, s in arms if idx >= 1]
    arm_bb = [(lab, s, s.bounding_box()) for lab, s in arm_p]

    def bbgap(a, b):
        dx = max(0.0, a.min.X - b.max.X, b.min.X - a.max.X)
        dy = max(0.0, a.min.Y - b.max.Y, b.min.Y - a.max.Y)
        dz = max(0.0, a.min.Z - b.max.Z, b.min.Z - a.max.Z)
        return math.sqrt(dx * dx + dy * dy + dz * dz)
    o = Out("arm_walk_grid")
    rows = []
    grid = [(r, pt, kn) for r in (-15.0, 0.0, 15.0) for pt in (-45.0, -20.0, 0.0, 15.0, 30.0) for kn in (0.0, 35.0, 70.0)]
    grid += [(55.0, 0.0, 0.0)]      # the cross-check row (the CAD gate's binding hip-roll rest row)
    t0 = time.time()
    for roll, pitch, knee in grid:
        T = A.pose_transforms(ljoints, [0.0, roll, pitch, knee, 0.0, 0.0])
        best, bmov = (1e9, None, None), (1e9, None, None)
        for idx, lab, _, s in legs:
            ls = T[idx] * s
            lbb = ls.bounding_box()
            for alab, a, abb in arm_bb:
                if bbgap(abb, lbb) > SCREEN:
                    continue
                dist = a.distance_to(ls)
                if dist < best[0]:
                    best = (dist, alab, lab)
                if idx >= 1 and dist < bmov[0]:
                    bmov = (dist, alab, lab)
        rows.append((roll, pitch, knee, best, bmov))
        tag = "  (cross-check)" if roll == 55.0 else ""
        f = lambda b: f"{b[0]:6.2f}  {b[1]} vs {b[2]}" if b[1] else f"  >{SCREEN:.0f} (none within the screen)"   # noqa: E731
        o(f"roll {roll:+5.1f} pitch {pitch:+5.1f} knee {knee:+5.1f}  min {f(best)}   | moving leg pieces: min {f(bmov)}{tag}")
    walk = [r for r in rows if r[0] != 55.0]
    for k, what in ((3, "any left-leg piece (incl. the torso-fixed bearing_outer_L / servo_hip_yaw_L)"),
                    (4, "the MOVING left-leg pieces (link >= 1)")):
        mn = min(walk, key=lambda r: r[k][0])
        o(f"== MIN over {what}: {mn[k][0]:.2f} mm at roll/pitch/knee ({mn[0]}, {mn[1]}, {mn[2]}): {mn[k][1]} vs {mn[k][2]}"
          if mn[k][1] else f"== MIN over {what}: > {SCREEN:.0f} mm everywhere on the grid")
    o(f"   ({len(grid)} poses, {time.time() - t0:.0f} s)")
    head = header([
        "Arm walking-grid clearance at the folded rest pose on the torso-v9 CAD (the same measurement as",
        "arm_walk_grid_2026-10-07.txt, whose driver was not committed, rebuilt around assembly_v6.leg_chain /",
        "arm_chain / pose_transforms): the LEFT arm's moving pieces (upper arm, its glued head insert, elbow servo,",
        "forearm) at ARM_REST (shoulder -15 / elbow -95) against every left-leg piece (assembly_v6.leg_chain), over",
        "hip roll -15/0/15 x hip pitch -45/-20/0/15/30 x knee 0/35/70, the other leg joints 0, exact distance",
        "(build123d distance_to). Pairs whose bounding boxes are more than 40 mm apart (old: 12) are skipped (their distance",
        "is at least that). Each pose's closest pair is listed, overall and over the moving leg pieces only. Old (v8 armed, 2026-10-07): MIN 17.85 mm at roll 15,",
        "arm_upper_L vs hip_yoke_L (its 'AFTER' block). The extra roll-55 row is the old file's cross-check pose."])
    o.write(head)


def mode_checkasm():
    """wrap a captured `cad/v6/check_assembly_v6.py` log (argv[2]) into the docs file with a header; the ARM
    rows (every row naming an arm piece) are repeated in a block at the top."""
    log = sys.argv[2]
    lines = [ln.rstrip("\n") for ln in open(log) if "Fontconfig" not in ln and not ln.startswith(("real", "user", "sys"))]
    lines = [ln for ln in lines if ln.strip()]
    o = Out("check_assembly")
    o("== ARM rows (rows naming arm_upper / arm_fore / arm_head_insert / servo_elbow / servo_shoulder / shoulder_cheek)")
    for ln in lines:
        if any(k in ln for k in ("arm_upper", "arm_fore", "arm_head_insert", "servo_elbow", "servo_shoulder",
                                 "shoulder_cheek", "arm_v6")):
            o(ln)
    o("\n== the full output")
    for ln in lines:
        o(ln)
    head = header([
        "cad/v6/check_assembly_v6.py (the v6 ROM interference gate, arms on -- the default build), run unchanged on this",
        "worktree's CAD (torso v9): `.venv/bin/python cad/v6/check_assembly_v6.py`, one process, 333 s, captured to",
        f"{log} and wrapped here by `sim/walk_v9_study.py checkasm {log}`. Old: docs/design-v6/arm_check_assembly.txt",
        "(2026-09-19, the torso-v7 pelvis and the first arm, hanging-arm rows only: the REST rows did not exist then)."])
    o.write(head)


if __name__ == "__main__":
    {"walk": mode_walk, "checkasm": mode_checkasm, "sweep": mode_sweep, "arms": mode_arms, "body": mode_body,
     "analytic": mode_analytic, "grid": mode_grid}[sys.argv[1]]()
