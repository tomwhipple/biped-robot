"""The flail guard's `pose` criterion during the closing step of a stop (#266).

    python stop_guard.py sim OUT.pkl [seeds]      stops of the 15 IL students, with and without the slew
    python stop_guard.py faults OUT.pkl [seeds]   the same stop with the policy broken at the stop
    python stop_guard.py judge OUT.pkl            the firmware's guard on those ticks, by stop grace
    python stop_guard.py real FREC [FREC ...]     the same on flight records of the robot's walks

sim / faults run grade.py's own episodes (RUNS=, WORKERS=, GRADE_XML= and GRADE_PLANT_TERMS= as there) and keep
what the guard reads on every tick; judge and real replay `flailguard::Detector` and `WalkRecovery` over them,
wired as in ctrl_task.cpp. The replay is open loop: a recovery only takes the command to the stand, which after a
stop it already is, so it changes nothing in the ticks; a hold would, so judging ends there.

    JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= MUJOCO_GL=disabled WORKERS=5 GRADE_XML=bimo_biped_v6legs_meas_sole.xml \
    GRADE_PLANT_TERMS="sag_L=6.4,sag_R=2.9" python stop_guard.py sim /tmp/stops.pkl 8
"""
import collections
import math
import os
import pickle
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..", "..")
DT_MS = 20
GRACES = (0, 400, 600, 800, 1000)
STUDENTS = ["robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c%d_s128r24%s" % (c, d)
            for c in range(136, 141) for d in ("", "d1", "d2")]
SLEW = "0.5,0.4,1.5"
FAULTS = ([dict(kind="stuck", t0=t) for t in (226, 232, 238, 244, 262)]          # the action freezes at tick t0
          + [dict(kind="gain", t0=226, g=g) for g in (2.0, 3.0)]                 # loop gain about its 0.5 s mean
          + [dict(kind="flail", t0=226, g=g) for g in (0.15, 0.3)])              # a 2 Hz swing on every joint


# -- the firmware's guard --------------------------------------------------------------------------------------
class Detector:
    """flailguard::Detector (kLimits), 20 ms ticks; tilt_only: kGraceLimits. A trace is a dict of arrays: raw
    (rad), dev (written target - stand, rad), w (|gyro|), tilt (deg), stand, armed, ph (the gait clock)."""

    def __init__(self, grace_ms=0, tilt_only=False):
        self.grace_ms, self.tilt_only = grace_ms, tilt_only
        self.reset()

    def reset(self):
        self.rate = self.chat = 0.0
        self.prev = None
        self.n_tilt = self.n_pose = self.stop_ms = 0
        self.stopping = self.deferred = False

    def step(self, r, i, walking):
        hit = None
        self.n_tilt = self.n_tilt + 1 if r["tilt"][i] > 20.0 else 0
        if self.n_tilt > 200 // DT_MS:                       # the first tick past a limit counts 0 ms
            hit = "tilt"
        self.rate += (1 - math.exp(-0.02 / 0.2)) * (r["w"][i] - self.rate)
        if not hit and self.rate > (3.0 if walking else 1.5):
            hit = "rate"
        if self.prev is not None:
            self.chat += (1 - math.exp(-0.02 / 0.1)) * (float(np.mean(np.abs(r["raw"][i] - self.prev))) / 0.02
                                                        - self.chat)
            if not hit and self.chat > 7.0:
                hit = "chatter"
        self.prev = r["raw"][i]
        if not r["stand"][i]:
            self.stopping, self.stop_ms = self.grace_ms > 0, max(0, self.stop_ms - DT_MS)
        elif self.stopping:
            if i > 0 and r["ph"][i] != r["ph"][i - 1] and self.stop_ms < self.grace_ms:
                self.stop_ms += DT_MS
            else:
                self.stopping, self.n_pose = False, 0
        over = r["stand"][i] and r["armed"][i] and np.nanmax(np.abs(r["dev"][i])) > math.radians(15.0)
        self.n_pose = self.n_pose + 1 if over else 0
        if self.n_pose > 300 // DT_MS:
            if self.stopping:
                self.deferred = True
            elif not hit:
                hit = "pose"
        return hit if not self.tilt_only or hit == "tilt" else None


def judge(r, grace_ms=0):
    """[(tick, criterion, "recover" | "HOLD")]: ctrl_task.cpp's flail block over a trace."""
    det, in_grace = Detector(grace_ms), Detector(tilt_only=True)
    quiet = rec = None
    out = []
    for i in range(len(r["w"])):
        quiet = 0 if not r["stand"][i] else (None if quiet is None else quiet + DT_MS)
        recent = quiet is not None and quiet <= 2000
        since = None if rec is None else (i - rec) * DT_MS
        full = rec is None or since >= 2000
        if since == 2000:
            det.reset()
        hit = (det if full else in_grace).step(r, i, rec is None and recent)
        if not hit:
            continue
        if full and rec is None and recent and not (hit == "tilt" and det.deferred):
            rec = i
            in_grace.reset()
            out.append((i, hit, "recover"))
        else:
            out.append((i, hit, "HOLD"))
            break
    return out


def gate(r):
    """The first stand tick after the last walk command."""
    return int(np.nonzero(~np.asarray(r["stand"]))[0][-1]) + 1


def runs_over(r, start):
    """[(first, last + 1)] ticks from `start` with a written target over 15 deg off the stand."""
    over = np.append(np.nanmax(np.abs(r["dev"]), axis=1) > math.radians(15.0), False)
    out, a = [], None
    for i in range(start, len(over)):
        if over[i] and a is None:
            a = i
        elif not over[i] and a is not None:
            out.append((a, i))
            a = None
    return out


# -- sim ------------------------------------------------------------------------------------------------------
CUR = {}


def _patched_grade():
    sys.path.insert(0, os.path.join(HERE, "..", "shaper-train"))
    import grade as G
    if "guard" in CUR:
        return G
    CUR["guard"], build0 = G.FlailGuard, G.simh.build

    class Rec(G.FlailGuard):
        def __init__(self, stand):
            super().__init__(stand)
            CUR["rows"] = []

        def __call__(self, i, raw, target, gyro, tilt, stand_cmd, armed, coasting=False):
            super().__call__(i, raw, target, gyro, tilt, stand_cmd, armed, coasting)
            CUR["rows"].append((np.float32(raw), np.float32(target - self.stand), float(np.linalg.norm(gyro)),
                                float(tilt), bool(stand_cmd), bool(armed), float(CUR["env"]._gait_phase)))

    def build(*a, **k):
        env, act, zoff = build0(*a, **k)
        CUR["env"], f, st = env, CUR["fault"], dict(i=-1)
        if not f:
            return env, act, zoff

        def broken(obs):
            st["i"] += 1
            x, i = np.array(act(obs)), st["i"]
            st["ema"] = x if i == 0 else st["ema"] + 0.04 * (x - st["ema"])
            if i <= f["t0"]:
                st["last"] = x
            if i < f["t0"]:
                return x
            if f["kind"] == "stuck":
                return st["last"]
            if f["kind"] == "gain":
                return st["ema"] + f["g"] * (x - st["ema"])
            return x + f["g"] * np.sin(2 * np.pi * 2.0 * (i - f["t0"]) * 0.02 + np.arange(len(x)) * 1.7)
        return env, broken, zoff
    G.FlailGuard, G.simh.build = Rec, build
    return G


def job(a):
    run, probe, seed, slew, fault = a
    G = _patched_grade()
    CUR["fault"] = fault
    G.slew_rates = lambda _run: G.ck.parse_slew(SLEW) if slew else None
    p = {k: x for k, x in G.PROBES[probe].items() if k not in ("run_s", "hold_s")}
    m = G.episode(dict(run=run, shaper_hz=8.0, stand_phase=G.P2, clock="coast", **p), seed=seed, run_s=8.0)
    cols = [np.array(c) for c in zip(*CUR["rows"])]
    return dict(zip(("raw", "dev", "w", "tilt", "stand", "armed", "ph"), cols), run=run, seed=seed,
                group="%s, slew %s%s" % (probe, "on" if slew else "off", ", %s" % fault if fault else ""),
                fell=bool(m["fell"]), grade_pose="pose" in m["trips_by"])


def record(which, out, seeds):
    runs = [x for x in os.environ.get("RUNS", "").split(",") if x] or STUDENTS
    walk = "walk 0.3 -> stop robot"
    if which == "sim":
        jobs = [(r, p, s, sl, None) for p in ("stride1 0.3 robot", walk) for sl in (False, True)
                for r in runs for s in range(seeds)]
    else:
        jobs = [(r, walk, s, True, f) for f in FAULTS for r in runs[::3] for s in range(seeds)]
    with ProcessPoolExecutor(int(os.environ.get("WORKERS", "5"))) as ex:
        res = list(ex.map(job, jobs, chunksize=4))
    with open(out, "wb") as f:
        pickle.dump(res, f)
    print(len(res), "episodes ->", out)


def table(path):
    with open(path, "rb") as f:
        groups = collections.defaultdict(list)
        for r in pickle.load(f):
            groups[r["group"]].append(r)
    for name, E in groups.items():
        first, last = [], []
        for r in E:
            g = gate(r)
            over = runs_over(r, g)
            first.append(max([b - a for a, b in over], default=0) * 0.02)
            last.append((over[-1][1] - g) * 0.02 if over else 0.0)
        print("%s: %d stops, %d falls; longest run over 15 deg median %.2f max %.2f s, over until +%.2f s; "
              "grade.py counts %d pose trips" % (name, len(E), sum(r["fell"] for r in E), np.median(first),
                                                 max(first), max(last), sum(r["grade_pose"] for r in E)))
        base = [judge(r) for r in E]
        for g in GRACES:
            J = [judge(r, g) for r in E]
            kinds = collections.Counter("%s->%s" % j[0][1:] if j else "none" for j in J)
            late = [(j[-1][0] - b[-1][0]) * 0.02 for b, j in zip(base, J)
                    if b and j and b[-1][2] == j[-1][2] == "HOLD"]
            print("  grace %4d ms: first trip %s; holds %d; latest hold %+.2f s against no grace"
                  % (g, dict(kinds), sum(bool(j) and j[-1][2] == "HOLD" for j in J), max(late, default=0.0)))


# -- the robot's flight records ---------------------------------------------------------------------------------
def real_runs(path):
    """The armed runs of a .frec that hold a walk command followed by the stand, as traces."""
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    import flight_reader as FR
    import flightrec as F
    legs = ["%s_%s" % (s, j) for s in "LR" for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle",
                                                      "ankle_roll")]
    bus = [F.BUS_JOINT_NAMES.index(n) for n in legs]
    s = FR.load(path)
    cal = FR.calibration(s)
    runs = []
    for p in s.ticks:
        if F.SOURCE_NAMES.get(p["source"]) != "ctrl":
            continue
        if not runs or p["boot_id"] != runs[-1][-1]["boot_id"] or p["tick"] != runs[-1][-1]["tick"] + 1:
            runs.append([])
        runs[-1].append(p)
    for ps in runs:
        c = np.array([p["ctrl"]["cmd"] for p in ps])
        stand = (np.abs(c[:, :3]) <= 0.05).all(1) & (np.abs(c[:, 4]) < 0.5)
        if stand.all() or not stand[-1]:
            continue

        def rad(key, flag, ps=ps):
            a = np.full((len(ps), 12), np.nan)
            for i, p in enumerate(ps):
                for j in p["joints"]:
                    if j["bus"] in bus and j["flags"] & flag:
                        z, d = cal[p["boot_id"]][j["bus"]][:2]
                        a[i, bus.index(j["bus"])] = F.steps_to_rad(j[key], z, d)
            return a
        yield dict(raw=rad("nominal", F.JF_NOM_VALID), dev=rad("goal", F.JF_GOAL_VALID), stand=stand,
                   w=np.array([np.linalg.norm(p["gyro"]) for p in ps]), armed=np.arange(len(ps)) >= 49,
                   tilt=np.degrees(np.arccos(np.clip([p["up"][2] for p in ps], -1, 1))),
                   ph=np.array([p["ctrl"]["phase"] for p in ps]), legs=legs)


def real(paths):
    """The runs' policies stand at joint zero (obs::kJointDefault), so the written goal is the deviation. The recorded
    command is the one the policy saw. `pose alone` is the criterion with every other one off: on the robot a rate trip
    during the walk had already paused the guard for most of these stops."""
    for path in paths:
        for r in real_runs(path):
            g = gate(r)
            moved = np.nonzero(np.diff(r["ph"][g - 1:]) != 0)[0]
            print("%s: walk %.2f s, clock at the stand phase +%.2f s, max tilt %.0f deg" % (
                os.path.basename(path)[:-5], (~r["stand"]).sum() * 0.02,
                (moved[-1] + 1) * 0.02 if len(moved) else 0.0, r["tilt"].max()))
            for a, b in runs_over(r, g):
                d = np.nanmax(np.abs(r["dev"][a:b]), axis=0)
                print("    over 15 deg +%.2f .. +%.2f s (%d ticks), %s %.0f deg" % (
                    (a - g) * 0.02, (b - g) * 0.02, b - a, r["legs"][int(np.nanargmax(d))],
                    math.degrees(np.nanmax(d))))
            quiet = dict(r, w=np.zeros(len(r["w"])), tilt=np.zeros(len(r["w"])), raw=np.zeros_like(r["raw"]))
            for ms in (0, 600, 1000):
                alone = [(round((i - g) * 0.02, 2), what) for i, _, what in judge(quiet, ms)]
                allc = [(round((i - g) * 0.02, 2), c, what) for i, c, what in judge(r, ms)]
                print("    grace %4d ms: pose alone %s; all criteria %s" % (ms, alone or "none", allc or "none"))


if __name__ == "__main__":   # the pool may spawn: keep this behind the guard
    if len(sys.argv) < 3 or sys.argv[1] not in ("sim", "faults", "judge", "real"):
        raise SystemExit(__doc__)
    if sys.argv[1] == "judge":
        table(sys.argv[2])
    elif sys.argv[1] == "real":
        real(sys.argv[2:])
    else:
        record(sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 8)
