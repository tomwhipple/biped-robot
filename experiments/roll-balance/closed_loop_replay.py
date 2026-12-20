#!/usr/bin/env python3
"""The 11-16 walks with the firmware's stance trim IN THE LOOP (#259, #297): does a plant give the robot's right-stance
slope on the previous left hike when the trim answers the plant's own lean?

    python closed_loop_replay.py check --day 20261116 --from 1415 --to 2010     # the kernel on the robot's own roll
    python closed_loop_replay.py frozen CSV [CSV ...] [--plants grade,E]     # the frozen arms, paired (B - A)
    python closed_loop_replay.py run --day 20261116 --from 1415 --to 2010 --side LR \\
        [--plants 'NAME=SPEC;...'] [--modes cl,cl_fill,cl_c0.5@L,frzA,frzB] [--workers 8] [--name NAME]

snap_replay.py (Round 7/8) replays the robot's written goals open loop: the trim's hike is the robot's, whatever the
plant does. Here only the track player's part is replayed and the trim is the firmware's own code, run on the
plant's roll:
- The track's goals are the record's `nominal` (the pose stream before the trim), held over the record's ticks
  (zero-order, so the ~115 ms control-loop stalls stay where they were). The 11-16 track timeline is open loop
  (the lift gate held on no step of the evening set; `check` counts the gated holds), so the nominal is what the
  firmware's track player would have played on any plant.
- The trim is firmware/components/balance (StanceTrim + TrimDriver), through libctrl_sil's `sil_trim_*`
  (firmware/host/sil_gait.cpp; `make -C firmware/host sil`). It ticks on every record row with the firmware's dt
  (cli.cpp trimDt: the row spacing, clamped to 10-100 ms), on the support state the track's phase gave the robot:
  the stance from the record's chains (CLOSED at the lift-off, HOLD at the lowering, FADE at the touchdown) and the
  raise progress fitted per chain from the record (the ramp of T, hike = r T + kp s e). sil_trim_step takes a phase,
  so phase_for() writes the phase that gaitplay::supportFromPhase maps back to that support state.
- The kernel runs from the first row of the run on the robot's own trim roll (ref + err), with the run's
  `trim T L/R` seeds, so at the placement its state (a fading correction, its residual, the learned T of both sides)
  is the robot's. From the placement on it gets the plant's roll, one tick old (sil_gait.py's convention), and its
  hip roll corrections go into the plant on top of the nominal, rounded to bus steps as cli.cpp's balTicks does.
- `check` drives the kernel on the robot's roll alone and compares its hike, T and hip-roll goals with the record's.

Each step is placed and read as in snap_replay.py (window(), splice(), rows_for(): tip_causes.run_rows on the
spliced record). On top of snap_replay's splice the trim's columns are the plant's own: err (the trim's e), T, hike
(u), the two hip-roll goals; the trim's state column keeps the record's chains (so the steps are read at the same
ticks) and abort_sim counts the plant's own trim aborts. So prev_hike_td, prev_e_td, T_lift, T_other and lean_sim on
a plant row are the closed loop's.

--modes (the `delay` column of the CSV):
  cl          closed loop, the record's ticks (the stalls as recorded).
  cl_fill     closed loop, every tick gap > 50 ms filled with 20 ms ticks (the nominal interpolated; the trim
              ticks on them): the stall off.
  cl_c<F>@L   closed loop, the left hip's live correction reaching the joint at F of its size (the right's whole):
              snap_replay's c<F>@L_hip_roll, in the loop. The trim still computes the hike from the plant's roll.
  frzA, frzB  the frozen-trim walk of the #297 list: from the placement on ki = 0 and T held at A = (L 5.2, R 3.4)
              or B = (L 6.8, R 1.2), stalls as recorded.
  <mode>_lag<N>   the trim sees the plant's roll N control ticks old instead of ROLL_LAG (1): the loop's delay.
  olk         the plumbing control: the kernel on the ROBOT's trim roll all through (open loop again); it must give
              snap_replay.py's delay-0 rows to within the kernel's own error (`check`).
Results: results/closed_loop/<name>.csv (snap_replay.py's columns plus abort_sim, gate_rate_sim; not committed).
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
GATE = os.path.join(ROOT, "experiments", "policy", "weight-transfer-gate")
for p in (HERE, GATE, os.path.join(ROOT, "tools")):
    if p not in sys.path:
        sys.path.insert(0, p)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")
import snap_replay as SR  # noqa: E402
import stance_tips as ST  # noqa: E402
import tip_causes as TC  # noqa: E402

OUT = os.path.join(HERE, "results", "closed_loop")
LIB = os.path.join(ROOT, "firmware", "host", "build", "libctrl_sil.so")
# the firmware's TrimConfig defaults (balance/stance_trim.h); 11-16 ran them (`trim` prints them, `check` verifies)
KP, KI, LIM_DEG, TLIM_DEG, FADE_S, ABORT_DEG = 0.25, 1.0, 15.0, 14.0, 0.6, 15.0
RAD_PER_STEP = np.float32(2.0 * math.pi / 4096.0)
FROZEN = {"frzA": (5.2, 3.4), "frzB": (6.8, 1.2)}
PLANTS = {"grade": "grade", "E": "grade+x_ser_L_hip=10.3,x_ser_L_ank=11.3"}
HIPS = ("L_hip_roll", "R_hip_roll")
ROLL_LAG = 1            # ticks: the trim sees the plant's roll one control tick old (sil_gait.py)
D2R = math.pi / 180.0


# ------------------------------------------------------------------------------------------------
# pure parts (tests/test_closed_loop_replay.py)
# ------------------------------------------------------------------------------------------------
def fw_dt(t):
    """cli.cpp trimDt per row: the spacing to the row before in whole ms, clamped to 10-100 ms (the first row 20)."""
    ms = np.round(np.diff(np.asarray(t, float), prepend=t[0] - 0.02) * 1000.0)
    return np.clip(ms, 10.0, 100.0) / 1000.0


def bal_ticks(rad, direction):
    """cli.cpp balTicks: a joint-frame correction (rad) as bus steps, lrintf(rad / kRadPerStep * dir)."""
    x = np.float32(rad) / RAD_PER_STEP * np.float32(direction)
    return int(np.rint(x))          # lrintf: round half to even, as np.rint


def phase_for(stance, progress, lowering):
    """A phase that gaitplay::supportFromPhase(phase, lift=true) maps to (stance 'L'/'R'/0, progress, lowering):
    w = progress * 0.35 in the raise (at least 1e-5), 0.5 after it, 0.7 in the lowering; u = 0.25 + w / 2 of the half cycle in
    which the OTHER leg swings (left swings in [0, pi) -> R stance)."""
    if not stance:
        return 0.05
    # w is kept off the u = 0.25 boundary (a float32 phase there can read as double support): progress >= 3e-5
    w = 0.7 if lowering else (0.5 if progress >= 1.0 else max(1e-5, float(progress) * 0.35))
    u = 0.25 + 0.5 * w
    return (u * math.pi) if stance == "R" else (math.pi + u * math.pi)


def fit_progress(t, i0, r, lo=0.05, hi=0.95):
    """The raise progress of a chain as a line in time from its lift-off row i0, fitted on the record's recovered
    ramp r = (hike - kp s e) / T where it is in (lo, hi). Returns (offset, rate /s) or None."""
    t = np.asarray(t, float)
    r = np.asarray(r, float)
    m = np.isfinite(r) & (r > lo) & (r < hi)
    if m.sum() < 4:
        return None
    x = t[m] - t[i0]
    b = np.polyfit(x, r[m], 1)
    return float(b[1]), float(b[0])


def support_of(a, kp=KP):
    """Per record row the support state the robot's trim got: (stance 'L'/'R'/0 list, progress, lowering), from the
    record's chains (stance_tips.chains on the trim state) and the per-chain progress line. A chain with no
    touchdown (an abort) keeps its stance to the median chain length. Also returns the chains."""
    t = a[:, 0]
    st = a[:, 1]
    n = len(a)
    stance = [0] * n
    prog = np.ones(n)
    low = np.zeros(n, bool)
    ch = ST.chains(st)
    lens = [itd - i0 for i0, _, itd in ch if itd is not None]
    med = int(np.median(lens)) if lens else 100
    for i0, ih, itd in ch:
        side = chr(int(a[i0, 2])) if a[i0, 2] else "L"
        s = 1.0 if side == "L" else -1.0
        i1 = itd if itd is not None else min(n, i0 + med)
        seg = np.arange(i0, i1)
        T, u, e = np.radians(a[seg, 5]), np.radians(a[seg, 6]), np.radians(a[seg, 4])
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(np.abs(T) > math.radians(0.5), (u - kp * s * e) / T, np.nan)
        lim = (ih - i0) if ih is not None else len(seg)
        r[lim:] = np.nan
        fit = fit_progress(t[seg], 0, r)
        if fit is None:            # a chain without a usable T: the line of the typical chain (1.13 s raise)
            fit = (0.0, 1.0 / 1.13)
        for k, j in enumerate(seg):
            stance[j] = side
            line = min(1.0, max(0.0, fit[0] + fit[1] * (t[j] - t[i0])))
            # the record's own ramp where it is readable (the phase is the track's clock, open loop), else the line
            rk = r[k]
            ok = np.isfinite(rk) and -0.02 <= rk <= 1.02 and abs(rk - line) < 0.1
            prog[j] = min(1.0, max(0.0, rk)) if ok else line
            if prog[j] > 0.999:
                prog[j] = 1.0
            low[j] = ih is not None and j >= ih
    return stance, prog, low, ch


def trim_roll(a):
    """The roll the robot's trim saw (rad): its ref + err while engaged (the record's own roll column is a different
    sample), the record's roll otherwise."""
    eng = np.isin(a[:, 1], (5, 6, 7, 8, 9))
    return np.radians(np.where(eng, a[:, 3] + a[:, 4], a[:, 7]))


CLIP_RE = re.compile(r"clipped to \+-([\d.]+)")


def seeds_of(track_rows):
    """The run's `trim T L/R` seeds (deg) and the T limit its replies name (`(clipped to +-X)`; a run with
    --trim-tlim sets it below the default 14): (L, R, tlim); None where not sent."""
    out = {"L": None, "R": None}
    tlim = None
    for r in track_rows:
        c = r.get("cmd") or ""
        if c.startswith("trim T ") and len(c.split()) == 4:
            out[c.split()[2]] = float(c.split()[3])
            m = CLIP_RE.search(r.get("text") or "")
            if m:
                tlim = float(m.group(1))
    return out["L"], out["R"], tlim


def fill_ticks(a, max_dt=0.05, dt=0.02):
    """snap_replay.fill_gaps with 20 ms rows (a tick the stall-free loop would have run)."""
    return SR.fill_gaps(a, max_dt=max_dt, dt=dt)


# ------------------------------------------------------------------------------------------------
# the firmware's trim (libctrl_sil)
# ------------------------------------------------------------------------------------------------
class FwTrim:
    """balance::TrimDriver + StanceTrim through sil_trim_*; err tracked here (the ABI does not return it: e = roll -
    ref, ref = the roll at the chain's begin, float32 as the firmware)."""

    def __init__(self, T_L=0.0, T_R=0.0, tlim=None, ki=KI, lib=LIB):
        if not os.path.exists(lib):
            raise FileNotFoundError(f"{lib}: make -C firmware/host sil")
        L = ctypes.CDLL(lib)
        L.sil_trim_new.restype = ctypes.c_void_p
        L.sil_trim_new.argtypes = [ctypes.c_float] * 6
        L.sil_trim_free.argtypes = [ctypes.c_void_p]
        L.sil_trim_set_learned.argtypes = [ctypes.c_void_p, ctypes.c_char, ctypes.c_float]
        L.sil_trim_step.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_int, ctypes.c_float, ctypes.c_float,
                                    ctypes.POINTER(ctypes.c_float)]
        self.L = L
        self.tlim = TLIM_DEG if tlim is None else tlim
        self.h = L.sil_trim_new(KP, ki, LIM_DEG, self.tlim, FADE_S, ABORT_DEG)
        if not self.h:
            raise ValueError("trim config refused")
        self.set_T(T_L, T_R)
        self.out = (ctypes.c_float * 6)()
        self.cur = 0
        self.ref = np.float32(0.0)
        self.err = np.float32(0.0)
        self.aborts = 0

    def set_T(self, T_L, T_R):
        self.L.sil_trim_set_learned(self.h, b"L", math.radians(T_L))
        self.L.sil_trim_set_learned(self.h, b"R", math.radians(T_R))

    def set_ki(self, ki):
        """A new kernel with ki (the frozen arm), carrying this one's learned T; only between chains."""
        T_L, T_R = self.T
        self.L.sil_trim_free(self.h)
        self.h = self.L.sil_trim_new(KP, ki, LIM_DEG, self.tlim, FADE_S, ABORT_DEG)
        self.set_T(T_L, T_R)

    @property
    def T(self):
        return math.degrees(self.out[3]), math.degrees(self.out[4])

    def step(self, roll, stance, progress, lowering, dt):
        """-> (hip_L, hip_R joint rad, hike rad, T_L, T_R rad, state)."""
        roll32 = np.float32(roll)
        st_prev = int(self.out[5])
        if stance and stance != self.cur and math.isfinite(roll):
            self.ref = roll32
        self.cur = stance if (stance and math.isfinite(roll)) else (self.cur if stance else 0)
        self.L.sil_trim_step(self.h, phase_for(stance, progress, lowering), 1, float(roll32), float(dt), self.out)
        state = int(round(self.out[5]))
        if state in (5, 6, 7, 8, 9) and math.isfinite(roll):
            self.err = np.float32(roll32 - self.ref)
        if state == 8 and st_prev != 8:
            self.aborts += 1
        return tuple(float(x) for x in self.out[:5]) + (state,)

    def close(self):
        if self.h:
            self.L.sil_trim_free(self.h)
            self.h = None


def drive_robot(a, seeds, trim=None, upto=None):
    """Run the kernel over the record's rows [0, upto) on the robot's own trim roll. Returns (trim, per-row outputs
    [(hip_L, hip_R, hike, T_L, T_R, state, err)])."""
    stance, prog, low, _ = support_of(a)
    roll = trim_roll(a)
    dt = fw_dt(a[:, 0])
    trim = trim or FwTrim(seeds[0] or 0.0, seeds[1] or 0.0, seeds[2])
    rows = []
    for i in range(len(a) if upto is None else upto):
        o = trim.step(roll[i], stance[i], prog[i], low[i], dt[i])
        rows.append(o + (float(trim.err),))
    return trim, rows


def check_run(st):
    """The kernel on the robot's own roll against the record: max |hike - u|, |T - integral| (deg) on the engaged
    rows, the hip-roll goal steps that differ, the gated holds. -> dict."""
    a, zero, dir_ = TC.load(st)
    track = [json.loads(line) for line in open(ST.track_path(st)) if line.strip()]
    seeds = seeds_of(track)
    trim, rows = drive_robot(a, seeds)
    trim.close()
    o = np.array([r[:7] for r in rows], float)
    # from this run's first chain on (the cache starts 3 s early: the last run's fade can still be in it)
    ch = ST.chains(a[:, 1])
    first = np.arange(len(a)) >= (ch[0][0] if ch else len(a))
    eng = np.isin(a[:, 1], (5, 6, 7)) & first
    side = np.array([chr(int(x)) if x else "" for x in a[:, 2]])
    T_side = np.where(side == "R", o[:, 4], o[:, 3])
    dh = np.abs(np.degrees(o[:, 2]) - a[:, 6])[eng]
    dT = np.abs(np.degrees(T_side) - a[:, 5])[eng]
    ds = np.abs(o[:, 5] - a[:, 1])[first]
    bad_goal, n_goal = 0, 0
    for k, n in enumerate(TC.LEG):
        if n not in HIPS:
            continue
        g, nm = a[:, TC.col(n, "goal")], a[:, TC.col(n, "nominal")]
        ok = (g != 0) & (nm != 0) & np.isfinite(g) & np.isfinite(nm) & first
        hip = o[:, 0] if n == "L_hip_roll" else o[:, 1]
        pred = np.array([bal_ticks(h, dir_[k]) for h in hip])
        # the goal written at row i carries the correction computed at row i
        bad_goal += int(np.sum(ok & (g - nm != pred)))
        n_goal += int(ok.sum())
    ts, _ = ST.parse_ts(track)
    gated = sum(1 for x in ts.values() if (x.get("gate") or 0) > 0)
    return dict(stamp=st, rows=len(a), seeds=seeds, hike_max=float(dh.max()) if len(dh) else 0.0,
                hike_p99=float(np.percentile(dh, 99)) if len(dh) else 0.0, T_max=float(dT.max()) if len(dT) else 0.0,
                state_bad=int(np.sum(ds > 0)), goal_bad=bad_goal, goal_n=n_goal, gated=gated, steps=len(ts))


# ------------------------------------------------------------------------------------------------
# the closed-loop replay of one step
# ------------------------------------------------------------------------------------------------
def split_lag(mode):
    """'<mode>_lag<N>' -> (mode, N ticks of roll delay); no suffix -> (mode, ROLL_LAG)."""
    head, sep, n = mode.rpartition("_lag")
    if sep and n.isdigit():
        return head, int(n)
    return mode, ROLL_LAG


def mode_parts(mode):
    """mode -> (fill, left-hip factor, frozen (T_L, T_R) or None, the kernel on the robot's roll (olk)); a
    `_lag<N>` suffix (split_lag) is ignored here."""
    mode = split_lag(mode)[0]
    if mode == "cl":
        return False, 1.0, None, False
    if mode == "olk":
        return False, 1.0, None, True
    if mode == "cl_fill":
        return True, 1.0, None, False
    if mode.startswith("cl_c") and mode.endswith("@L"):
        return False, float(mode[4:-2]), None, False
    if mode in FROZEN:
        return False, 1.0, FROZEN[mode], False
    raise ValueError(f"unknown mode {mode!r}")


def sim_window_cl(spec, b, zero, dir_, seeds, t_place, t_end, mode):
    """snap_replay.sim_window with the trim in the loop. b: the record (or its filled copy). Returns (T, roll deg,
    rate deg/s, enc deg (n, 12), load (n, 12), fell, trim columns per row of b {i: (err deg, T deg, hike deg,
    goal L hip steps, goal R hip steps, state)}, aborts) or None."""
    import footoff_sag as FS
    import gate_common as GC
    import rec
    import simh
    import stepper_replay as SRP
    fill, f_left, frozen, open_k = mode_parts(mode)
    lag = split_lag(mode)[1]
    base, study = FS.split_study(spec)
    base, chain = SR.split_chain(base)
    pol = list(rec.POL)
    t = b[:, 0]
    nomc = SR.goal_cols(b, "nominal")          # (n, 12) LEG order, steps
    goalc = SR.goal_cols(b, "goal")
    pos = np.stack([TC.joint_deg(b[:, TC.col(n, "pos")], zero[k], dir_[k]) for k, n in enumerate(TC.LEG)], 1)
    pos = np.radians(pos)[:, [TC.LEG.index(n) for n in pol]]
    i0 = int(np.searchsorted(t, t_place))
    ok = np.where(np.all(np.isfinite(pos), 1))[0]
    if not len(ok):
        return None
    q0 = pos[ok[np.argmin(np.abs(ok - i0))]]
    # the kernel up to the placement on the robot's roll: its state there is the robot's
    stance, prog, low, _ = support_of(b)
    roll_rob = trim_roll(b)
    dt_fw = fw_dt(t)
    trim = FwTrim(seeds[0] or 0.0, seeds[1] or 0.0, seeds[2])
    for i in range(i0):
        trim.step(roll_rob[i], stance[i], prog[i], low[i], dt_fw[i])
    if frozen is not None:
        trim.set_ki(0.0)
        trim.set_T(*frozen)
    hl_k, hr_k = TC.LEG.index("L_hip_roll"), TC.LEG.index("R_hip_roll")

    def goal_steps(i, hl, hr):
        g = goalc[i].copy()
        for k in range(12):
            g[k] = nomc[i, k]
        g[hl_k] = nomc[i, hl_k] + bal_ticks(hl * f_left, dir_[hl_k])
        g[hr_k] = nomc[i, hr_k] + bal_ticks(hr, dir_[hr_k])
        return g

    def to_pol(g):
        deg = np.array([TC.joint_deg(g[k], zero[k], dir_[k]) for k in range(12)])
        return np.radians(deg)[[TC.LEG.index(n) for n in pol]]

    _, env = SRP.build(base, (t_end - t_place) + SR.HOLD_S + 5.0)
    FS.apply_study(env, study)
    SR.apply_chain(env, chain)
    simh.place_and_hold(env, np.clip(q0, env._lo, env._hi), SR.HOLD_S)
    d = env.data
    # the goal at the placement: the nominal there plus the kernel's correction (the robot's state)
    o = trim.out
    g_now = goal_steps(max(i0 - 1, 0), float(o[0]), float(o[1]))
    cur = {"t": to_pol(g_now)}
    env._action_to_ctrl = lambda a_: cur["t"]
    a0 = np.zeros(env.action_space.shape[0], np.float32)
    names = list(env._servo_names)
    sidx = [names.index(n) for n in TC.LEG]
    stall = np.asarray(env._servo[2] * env._stall_prof, float) * np.ones(len(names))
    n = int(round((t_end - t_place) / env.control_dt))
    T, R, Q, Lo = [], [], [], []
    rolls = [-math.asin(max(-1.0, min(1.0, GC.up_of(d.qpos[3:7])[1])))] * (lag + 1)
    cols = {}
    fell = False
    i_last = i0 - 1
    for j in range(n):
        tk = t_place + (j + 1) * env.control_dt
        i = max(int(np.searchsorted(t, tk, side="right")) - 1, 0)
        roll_in = rolls[-1 - lag]
        while i_last < i:                       # every record tick since the last control step
            i_last += 1
            hl, hr, hike, tl_, tr_, state = trim.step(roll_rob[i_last] if open_k else roll_in, stance[i_last], prog[i_last], low[i_last],
                                                      dt_fw[i_last])
            g_now = goal_steps(i_last, hl, hr)
            side = stance[i_last] or (chr(int(b[i_last, 2])) if b[i_last, 2] else "")
            cols[i_last] = (math.degrees(float(trim.err)), math.degrees(tr_ if side == "R" else tl_),
                            math.degrees(hike), g_now[hl_k], g_now[hr_k], state)
        cur["t"] = to_pol(g_now)
        obs = env.step(a0)[0]
        up = GC.up_of(d.qpos[3:7])
        roll = -math.asin(max(-1.0, min(1.0, up[1])))
        rolls.append(roll)
        if len(rolls) > lag + 2:
            rolls.pop(0)
        T.append(tk)
        R.append(math.degrees(roll))
        q = obs[:env._nq_act].astype(float)
        Q.append(np.degrees([q[pol.index(nm)] for nm in TC.LEG]))
        tau = np.asarray(env._servo_tau, float)
        Lo.append((-tau / stall * 1000.0)[sidx])
        if math.degrees(math.acos(max(-1.0, min(1.0, up[2])))) > 35.0:
            fell = True
            break
    aborts = trim.aborts
    trim.close()
    T, R, Q, Lo = map(np.array, (T, R, Q, Lo))
    rate = np.gradient(R, T) if len(T) > 2 else np.zeros_like(R)
    return T, R, rate, Q, Lo, fell, cols, aborts


def splice_cl(b, zero, dir_, sim, own_err=True):
    """snap_replay.splice, then the trim's columns from the loop: err (own_err; else snap_replay's record offset plus
    the plant's roll), T, hike (engaged rows), the hip-roll goals. The state column stays the record's (the chains are
    read at the robot's ticks)."""
    T, R, rate, Q, Lo, fell, cols, _ = sim
    c = SR.splice(b, zero, dir_, (T, R, rate, Q, Lo, fell))
    hl, hr = TC.col("L_hip_roll", "goal"), TC.col("R_hip_roll", "goal")
    for i, (err, Tv, hike, gl, gr, state) in cols.items():
        if not (T[0] <= c[i, 0] <= T[-1]):
            continue
        c[i, hl], c[i, hr] = gl, gr
        if state in (5, 6, 7, 8, 9):
            c[i, 5], c[i, 6] = Tv, hike
            if own_err:
                c[i, 4] = err
    return c


def job(args):
    """(stamp, label, spec, mode, sides) -> rows (robot rows when label == 'robot', the record as is)."""
    st, label, spec, mode, sides = args
    a, zero, dir_ = TC.load(st)
    if not len(a):
        return []
    track = [json.loads(line) for line in open(ST.track_path(st)) if line.strip()]
    seeds = seeds_of(track)
    ts, _ = ST.parse_ts(track)
    fill = label != "robot" and mode_parts(mode)[0]
    b = fill_ticks(a) if fill else a
    ch = ST.chains(b[:, 1])
    out = []
    count = {"L": 0, "R": 0}
    for n in sorted(ts):
        side = ts[n]["side"]
        count[side] += 1
        if side not in sides or count[side] < 2 or n - 1 >= len(ch) or n < 2 or ch[n - 2][2] is None:
            continue
        i0, _, i_td = ch[n - 1]
        sign = 1.0 if side == "L" else -1.0
        aborts = 0
        if label == "robot":
            c, fell = b, False
        else:
            t_place, t_end = SR.window(b[:, 0], ch, n)
            sim = sim_window_cl(spec, b, zero, dir_, seeds, t_place, t_end, mode)
            if sim is None:
                continue
            c, fell, aborts = splice_cl(b, zero, dir_, sim, own_err=not mode_parts(mode)[3]), sim[5], sim[7]
        try:
            r = SR.rows_for(c, zero, dir_, st, n)
        except ValueError as ex:
            print(f"{st} n {n} {label} {mode}: skipped ({ex})", file=sys.stderr)
            continue
        if r is None:
            continue
        tb = c[:, 0]
        td = tb[i_td] if i_td is not None else tb[i0] + 2.5
        tl = tb[i0]
        m = (tb >= tl - 0.15) & (tb <= tl) & np.isfinite(c[:, 8])
        r.update(plant=label, spec=spec, delay=mode if label != "robot" else "0", fell=int(fell), abort_sim=aborts,
                 lean_sim=SR.lean_in(tb, c[:, 4], tl, td, sign),
                 gate_rate_sim=float(np.max(np.abs(c[m, 8]))) if m.any() else float("nan"))
        r["tip_sim"] = int(r["lean_sim"] >= ST.TIP_DEG or fell)
        out.append(r)
    return out


def write_csv(rows, name):
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, f"{name}.csv")
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows([{k: round(v, 4) if isinstance(v, float) else v for k, v in r.items()} for r in rows])
    print(f"{len(rows)} rows -> {os.path.relpath(path, ROOT)}")
    return path


BAD_T_DEG, BAD_HIKE_DEG = 0.3, 0.5


def good_runs(stamps):
    """The runs whose record the kernel reproduces on the robot's own roll (|T| <= BAD_T_DEG, |hike| <= BAD_HIKE_DEG
    on every engaged row): elsewhere its state at a placement would not be the robot's."""
    keep = []
    for st in stamps:
        r = check_run(st)
        if r["T_max"] <= BAD_T_DEG and r["hike_max"] <= BAD_HIKE_DEG:
            keep.append(st)
        else:
            print(f"  {st}: left out (kernel off the record by |T| {r['T_max']:.2f}, |hike| {r['hike_max']:.2f} deg)")
    return keep


def run(stamps, plants, modes, sides, workers, name):
    stamps = good_runs(stamps)
    jobs = [(st, "robot", "", "0", sides) for st in stamps]
    jobs += [(st, lab, spec, md, sides) for st in stamps for lab, spec in plants.items() for md in modes]
    rows = []
    import multiprocessing as mp
    with mp.get_context("spawn").Pool(workers, maxtasksperchild=3) as pool:
        for res in pool.imap_unordered(job, jobs, chunksize=1):
            rows += res
    return write_csv(rows, name)


def check(stamps):
    res = [check_run(st) for st in stamps]
    ok = [r for r in res if r["hike_max"] < 0.05 and r["T_max"] < 0.05 and r["state_bad"] == 0]
    for r in res:
        print(f"  {r['stamp']}: rows {r['rows']}, seeds {r['seeds']}, |hike| max {r['hike_max']:.4f} "
              f"(p99 {r['hike_p99']:.4f}) deg, |T| max {r['T_max']:.4f}, state mismatches {r['state_bad']}, "
              f"hip goal steps off {r['goal_bad']} / {r['goal_n']}, gated holds {r['gated']} / {r['steps']}")
    print(f"{len(ok)} / {len(res)} runs reproduced (|hike|, |T| < 0.05 deg everywhere, every state)")
    return res


def frozen_pairs(rows, plant, a="frzA", b="frzB", d_TL=None):
    """The frozen-trim walk read from two arms of the same steps: per degree of held T L (B - A), the change of the
    left touchdown's error toward the right foot (prev_e_td) and of the right double support's roll (ds_roll_peak) on
    the right stances (all / with the stall on the fast part, from the robot row's stall_fast), and of the left
    stances' lean (lean_sim). Means of the per-step differences, with a walk-resampled 95 % interval. -> dict."""
    import stall_split as SS
    d_TL = d_TL or (FROZEN[b][0] - FROZEN[a][0])
    rob = {(r["stamp"], int(r["n"])): r for r in rows if r["plant"] == "robot"}
    arm = {}
    for r in rows:
        if r["plant"] == plant and str(r["delay"]) in (a, b):
            arm[(str(r["delay"]), r["stamp"], int(r["n"]))] = r
    out = {}
    for side, keys in (("R", ("prev_e_td", "ds_roll_peak")), ("L", ("lean_sim",))):
        for k in keys:
            for only_fast in ((False, True) if k == "ds_roll_peak" else (False,)):
                diffs, walks = [], []
                for (v, st, n), ra in arm.items():
                    if v != a:
                        continue
                    rb, ro = arm.get((b, st, n)), rob.get((st, n))
                    if rb is None or ro is None or ro["side"] != side or ro["timing"] != "normal" or ro["k"] < 2:
                        continue
                    if not SS.early(ro):
                        continue
                    if only_fast and not SS.add_stall(ro)["stall_fast"]:
                        continue
                    x = float(rb.get(k, np.nan)) - float(ra.get(k, np.nan))
                    if np.isfinite(x):
                        diffs.append(x / d_TL)
                        walks.append(st)
                diffs, walks = np.array(diffs), np.array(walks)
                lab = f"{side} {k}" + (" (stall steps)" if only_fast else "")
                if not len(diffs):
                    out[lab] = dict(n=0, mean=np.nan, lo=np.nan, hi=np.nan)
                    continue
                rng = np.random.default_rng(0)
                uw = np.unique(walks)
                bs = []
                for _ in range(2000):
                    pick = rng.choice(uw, len(uw))
                    bs.append(np.mean(np.concatenate([diffs[walks == w] for w in pick])))
                out[lab] = dict(n=len(diffs), mean=float(diffs.mean()), lo=float(np.percentile(bs, 2.5)),
                                hi=float(np.percentile(bs, 97.5)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    fz = sub.add_parser("frozen")
    fz.add_argument("csv", nargs="+")
    fz.add_argument("--plants", default="grade,E")
    for nm in ("run", "check"):
        p = sub.add_parser(nm)
        p.add_argument("stamps", nargs="*")
        p.add_argument("--day", action="append", default=[])
        p.add_argument("--from", dest="t_from", default="0000")
        p.add_argument("--to", dest="t_to", default="2359")
        if nm == "run":
            p.add_argument("--plants", default=None, help="'name=SPEC;...' (default: grade, E)")
            p.add_argument("--modes", default="cl", help="comma list: cl, cl_fill, cl_c<F>@L, frzA, frzB")
            p.add_argument("--side", default="LR")
            p.add_argument("--workers", type=int, default=6)
            p.add_argument("--name", default="closed_loop")
    a = ap.parse_args(argv)
    if a.cmd == "frozen":
        rows = []
        for p in a.csv:
            rows += TC.read_csv(p)
        for pl in a.plants.split(","):
            print(f"{pl}: per deg of held T L (frzB - frzA), mean [95 % walk interval]")
            for lab, m in frozen_pairs(rows, pl).items():
                print(f"  {lab:<34} n {m['n']:>4}  {m['mean']:+.2f} [{m['lo']:+.2f}, {m['hi']:+.2f}]")
        return 0
    stamps = list(a.stamps)
    for d in a.day:
        stamps += SR.stamps_for(d, a.t_from, a.t_to)
    if not stamps:
        ap.error("no runs (tip_causes.py extract first)")
    if a.cmd == "check":
        check(stamps)
        return 0
    plants = PLANTS if a.plants is None else dict(
        (kv.split("=", 1)[0].strip(), kv.split("=", 1)[1].strip()) for kv in a.plants.split(";") if kv.strip())
    modes = [m.strip() for m in a.modes.split(",") if m.strip()]
    for m in modes:
        mode_parts(m)
    run(stamps, plants, modes, a.side, a.workers, a.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
