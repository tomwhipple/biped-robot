"""The get-up reference as a program for the firmware's track player (#84 step 1).

The supine seat push (`sim/getup_ref_v6ar_ik.npz`, the reference the get-up ledger
docs/design-v6/getup-campaign-2026-10.md names for the robot's supine get-up) is a 50 Hz recording of
min-jerk moves between hand-placed keys. The robot already plays host-uploaded keyframes on its own
clock: the gait track (`track add` / `track play`, firmware/components/gaitplay/track.h, #297 B2),
Catmull-Rom between keyframes at the 50 Hz pose tick. This turns the reference into that program:

  joints     the track's 12 leg joints (gaitplay::kLegJoints). The track has NO arm or neck channel,
             so the arms' part of the seat push (shoulder 180 -> 60 -> 0 -> 60, elbow -60 -> 0) is
             not played: `--arms` is refused, with the reason (the arms are NOT FITTED until #368's
             calibration, and the track cannot carry them anyway). The legs alone are what the
             bench hip-tuck check (step 2) needs.
  keyframes  the motions' end samples and four frames per hold (hold_knots: holds play flat), then
             greedily the sample where the firmware's own Catmull-Rom (replayed here exactly, in
             integer ticks) is furthest from the reference, until every joint is within --tol-deg at
             every 20 ms tick, then every greedy frame the fit does not need is dropped; a frame at
             least every 4 s (the frame's 12-bit ms field). The whole get-up (122 frames at 0.5 deg)
             fits the 128-frame queue, so it is uploaded before `track play` and plays with no link.
  flags      kStepEnd on each motion's last frame and no kRest frame: `track stop` finishes the
             motion in progress and HOLDS its end pose (gaitplay: a stop at a step end with no rest
             pose sent is kDone, the joints holding that frame); the queue's last frame ends the
             same way. Phase 0 and no kLift: the stance trim never engages (and the session plays
             `notrim`, open loop).
  envelope   every goal is clamped, in the angle domain, to firmware/main/mech_envelope.h before it
             becomes ticks (the firmware clamps each tick too; it then never has to). The report
             lists every clamped frame. The tuck's hip -120 / knee -130 sit exactly on the leg rows'
             limits.
  ticks      the robot's calibration: `--cal-show FILE` (a saved `cal show` reply,
             tools/bus_cal.parse_cal_show); without it the 2026-11-11 leg rows of
             experiments/roll-balance/sil_gait.py (a dry run: only the round trip matters).

A program for ONE motion (`--motion push`, or a range `--motion tuck..push`) starts at that motion's
first sample (the previous motion's end pose) on its own timeline: one motion per go (step 3).

    .venv/bin/python tools/getup_track.py                          # the session, legs, dry-run calibration
    .venv/bin/python tools/getup_track.py --motion tuck --cal-show cal.txt --out tuck.trk
    .venv/bin/python tools/getup_track.py --validate               # + play it through the firmware's Track
    .venv/bin/python tools/getup_track.py --validate --plant 216   # + the open-loop plant grid (CPU)

Nothing here opens a port: the output is the CLI lines, for the operator (or a sender) to send.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import bus_cal as BC  # noqa: E402

REF = os.path.join(ROOT, "sim", "getup_ref_v6ar_ik.npz")
ENVELOPE_H = os.path.join(ROOT, "firmware", "main", "mech_envelope.h")
SIL_LIB = os.path.join(ROOT, "firmware", "host", "build", "libctrl_sil.so")
# gaitplay::kLegJoints: the order of the 12 goals in a frame
LEGS = ("L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle", "L_ankle_roll",
        "R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "R_ankle_roll")
ARMS = ("R_shoulder", "R_elbow", "L_shoulder", "L_elbow")
STEP_END = 2                   # gaitplay::kStepEnd
CAP = 128                      # gaitplay::kCap: the queue
MAX_DT_MS = 4000               # a frame's ddd is 12 bits (<= 4095 ms)
PER_LINE = 4                   # frames per `track add` (the CLI's limit)
TICK_MS = 20                   # the pose tick
TOL_DEG = 0.5
LEAD_MS = 2000                 # `track play` lead-in: min-jerk from where the joints are to the first frame
# The dry-run calibration: the robot's leg rows of 2026-11-11 (experiments/roll-balance/sil_gait.py CAL,
# which test_getup_track.py keeps equal); the neck and the arms NOT FITTED at the default, as #368 leaves them.
DRY_LEGS = {"R_hip_roll": (2082, -1), "R_hip_pitch": (1997, 1), "R_knee": (2125, -1), "R_ankle": (2045, 1),
            "L_hip_roll": (1991, -1), "L_hip_pitch": (2058, 1), "L_knee": (1977, -1), "L_ankle": (2091, 1),
            "R_hip_yaw": (2184, 1), "L_hip_yaw": (2153, 1), "R_ankle_roll": (2108, 1), "L_ankle_roll": (1997, 1)}
RAD_PER_STEP = np.float32(2.0 * math.pi / 4096.0)


class Refused(RuntimeError):
    """The program cannot be built as asked (an unfitted servo, a joint the track cannot carry)."""


# ------------------------------------------------------------------ inputs
def read_envelope(path=ENVELOPE_H):
    """mech_envelope.h's kMechLo / kMechHi, {bus joint name: (lo_deg, hi_deg)}"""
    text = open(path).read()
    rows = {}
    for nm in ("kMechLo", "kMechHi"):
        m = re.search(nm + r"\[obs::kNumBusJoints\]\s*=\s*\{(.*?)\};", text, re.S)
        if not m:
            raise RuntimeError(f"{nm} not found in {path}")
        body = re.sub(r"//[^\n]*", "", m.group(1))
        vals = [float(v) for v in re.findall(r"(-?\d+(?:\.\d*)?)f\s*\*\s*kDeg", body)]
        if len(vals) != BC.N_BUS:
            raise RuntimeError(f"{path}: {len(vals)} {nm} rows for {BC.N_BUS} bus joints")
        rows[nm] = vals
    return {n: (lo, hi) for n, lo, hi in zip(BC.BUS_NAMES, rows["kMechLo"], rows["kMechHi"])}


def dry_cal():
    """the dry-run BusCal: DRY_LEGS fitted, the neck and the arms NOT FITTED (zero 2048, dir +1)"""
    js = []
    for b, (name, sid, port) in enumerate(BC.BUS):
        z, d = DRY_LEGS.get(name, (2048, 1))
        js.append(BC.BusJoint(name=name, bus_index=b, servo_id=sid, port=port, zero_steps=z, direction=d,
                              fitted=name in DRY_LEGS))
    return BC.BusCal(joints=js, source="dry-run")


def load_ref(path=REF):
    """the reference: t_ms (int, the 20 ms grid), q {joint: rad array}, and its motions
    [(label, first sample, last sample)] (the label runs; a motion starts at the previous one's end)"""
    z = np.load(path, allow_pickle=False)
    t_ms = np.rint(np.asarray(z["t"], float) * 1000.0).astype(np.int64)
    if np.any(np.diff(t_ms) != TICK_MS):
        raise ValueError(f"{path}: not on the {TICK_MS} ms grid")
    names = [str(n) for n in z["joint_names"]]
    q = {n: np.asarray(z["q"][:, i], float) for i, n in enumerate(names)}
    lab = [str(x) for x in z["label"]]
    motions, i0 = [], 0
    for i in range(1, len(lab) + 1):
        if i == len(lab) or lab[i] != lab[i0]:
            motions.append((lab[i0], max(i0 - 1, 0), i - 1))
            i0 = i
    return dict(t_ms=t_ms, q=q, motions=motions, path=path, source=str(z["source"]) if "source" in z else "")


def motion_range(motions, spec):
    """'push' or 'tuck..push' -> (first sample, last sample, [labels]); None -> the whole reference"""
    labels = [m[0] for m in motions]
    if spec is None:
        return motions[0][1], motions[-1][2], labels
    a, _, b = spec.partition("..")
    b = b or a
    for x in (a, b):
        if x not in labels:
            raise Refused(f"no motion {x!r} in the reference (motions: {', '.join(labels)})")
    ia, ib = labels.index(a), labels.index(b)
    if ib < ia:
        raise Refused(f"motion range {spec!r} runs backwards")
    return motions[ia][1], motions[ib][2], labels[ia:ib + 1]


# ------------------------------------------------------------------ the firmware's arithmetic
def to_ticks(rad, joint):
    """obs::busAngleToStepsRaw: zero + lrintf(rad / kRadPerStep * dir), float32, clamped to 0..4095"""
    r = np.asarray(rad, np.float32) / RAD_PER_STEP * np.float32(joint.direction)
    return np.clip(joint.zero_steps + np.rint(r).astype(np.int64), 0, 4095)


def envelope_ticks(joint, env):
    """the tick bounds cli.cpp clampTicks clamps a bench goal to"""
    lo_deg, hi_deg = env[joint.name]
    kdeg = np.float32(0.0174532925)
    a = int(to_ticks(np.float32(lo_deg) * kdeg, joint))
    c = int(to_ticks(np.float32(hi_deg) * kdeg, joint))
    return min(a, c), max(a, c)


def catmull_play(t_k, v_k, t_ms):
    """gaitplay::Track::sample at times t_ms (on the frames' timeline) of frames (t_k, v_k[k, j]):
    Catmull-Rom between the bracketing frames, the outer neighbours clamped at the ends, rounded to
    ticks; past the last frame, the last frame (a step end with no rest pose: kDone holds it)."""
    t_k = np.asarray(t_k, np.int64)
    v = np.asarray(v_k, np.float32)
    t = np.asarray(t_ms, np.int64)
    i = np.clip(np.searchsorted(t_k, t, side="right") - 1, 0, len(t_k) - 2)
    p0, p1, p2 = v[np.maximum(i - 1, 0)], v[i], v[i + 1]
    p3 = v[np.minimum(i + 2, len(t_k) - 1)]
    span = (t_k[i + 1] - t_k[i]).astype(np.float32)
    u = np.clip((t - t_k[i]).astype(np.float32) / span, 0.0, 1.0)[:, None].astype(np.float32)
    u2 = u * u
    u3 = u2 * u
    h = np.float32(0.5)
    out = h * ((np.float32(2) * p1) + (-p0 + p2) * u + (np.float32(2) * p0 - np.float32(5) * p1 + np.float32(4) * p2 - p3) * u2
               + (-p0 + np.float32(3) * p1 - np.float32(3) * p2 + p3) * u3)
    return (np.sign(out) * np.floor(np.abs(out) + np.float32(0.5))).astype(np.int64)     # lroundf: half away from 0


def encoder_reach(joint):
    """the plant angles (deg) the encoder's 0..4095 spans under this joint's row, low first"""
    a, b = [(t - joint.zero_steps) * joint.direction * 360.0 / 4096.0 for t in (0, 4095)]
    return min(a, b), max(a, b)


def arm_row(cal, name):
    """the arm's row: the calibration's when fitted, else the one docs/servo-map.md 3.2 has typed in at #368
    (home = tick 2048, the servo `middle`d at the home pose: zero = 2048 - dir x home angle)"""
    j = cal.by_name(name)
    if j.fitted:
        return j
    z = int(round(2048 - j.direction * BC.HOME_DEG[name] * 4096.0 / 360.0))
    return BC.BusJoint(**dict(vars(j), zero_steps=z))


# ------------------------------------------------------------------ the program
def select_knots(t_ms, ticks, tol_ticks, fixed, max_dt_ms=MAX_DT_MS, cap=CAP):
    """keyframe sample indices: `fixed` (always), then greedily the worst-fit sample, until the
    firmware's Catmull-Rom through them is within tol_ticks of `ticks` at every sample; no two
    consecutive frames further apart than max_dt_ms. Returns (indices, max error ticks)."""
    n = len(t_ms)
    ks = set(int(k) for k in fixed) | {0, n - 1}

    def gaps(ks):
        s = sorted(ks)
        add = []
        for a, b in zip(s, s[1:]):
            while t_ms[b] - t_ms[a] > max_dt_ms:
                a = int(np.searchsorted(t_ms, t_ms[a] + max_dt_ms, side="right") - 1)
                add.append(a)
        return add
    ks |= set(gaps(ks))
    def worst(s):
        err = np.abs(catmull_play(t_ms[s], ticks[s], t_ms) - ticks).max(axis=1)
        w = int(np.argmax(err))
        return w, int(err[w])
    while True:
        s = sorted(ks)
        w, e = worst(s)
        if e <= tol_ticks or len(s) >= 4 * cap:
            break
        ks.add(w)
    # then drop every greedy frame the fit does not need (earliest first), keeping the gaps
    must = set(int(k) for k in fixed) | {0, n - 1}
    for k in sorted(ks - must):
        trial = sorted(ks - {k})
        i = trial.index(next(x for x in trial if x > k))
        if t_ms[trial[i]] - t_ms[trial[i - 1]] > max_dt_ms:
            continue
        if worst(trial)[1] <= max(tol_ticks, e):
            ks.discard(k)
    s = sorted(ks)
    return s, worst(s)[1]


def hold_knots(ticks, min_len=4):
    """frames that make every hold exact: a run of >= min_len samples where no leg goal moves gets frames at its
    first two and last two samples, so the Catmull-Rom across it has four equal points (zero tangents) and plays
    it flat. Within the tolerance alone, a hold's end frames take their tangents from the moves on either side
    and the goals swing through the hold: in the crouch hold, the get-up's balance-critical pose (CoM 48 mm behind
    the sole centre), that sub-degree swing tipped 24 of the 144 grid conditions the reference stands."""
    same = np.all(ticks[1:] == ticks[:-1], axis=1)
    out, i, n = [], 0, len(ticks)
    while i < n - 1:
        if not same[i]:
            i += 1
            continue
        j = i
        while j < n - 1 and same[j]:
            j += 1
        if j - i + 1 >= min_len:            # samples i..j are equal
            out += [i, i + 1, j - 1, j]
        i = j
    return out


def build(ref, cal, env=None, motion=None, tol_deg=TOL_DEG, arms=False):
    """the track program for the reference (or one motion range of it):
    dict(frames=[(t_ms, flags, [12 ticks])], knots, clamps, ...). Refused: --arms; any leg not fitted."""
    env = env or read_envelope()
    if arms:
        unfitted = [a for a in ARMS if not cal.by_name(a).fitted]
        why = (f"{', '.join(unfitted)} NOT FITTED in the calibration (#368: `cal set` the arms' plant-frame rows "
               "first); and " if unfitted else "")
        raise Refused(why + "the firmware's track carries the 12 leg joints only (gaitplay::kJoints) -- "
                      "the seat push's arm motion needs an arm channel in the track first")
    for n in LEGS:
        if not cal.by_name(n).fitted:
            raise Refused(f"{n} is NOT FITTED in the calibration -- `track play` needs all 12 leg joints")
    i0, i1, labels = motion_range(ref["motions"], motion)
    t_ms = ref["t_ms"][i0:i1 + 1] - ref["t_ms"][i0]
    clamps = []
    cols, raw_cols = [], []
    for n in LEGS:
        lo, hi = env[n]
        deg = np.degrees(ref["q"][n][i0:i1 + 1])
        clipped = np.clip(deg, lo, hi)
        j = cal.by_name(n)
        cols.append(to_ticks(np.radians(clipped), j))
        raw_cols.append(to_ticks(np.radians(deg), j))
        reach = encoder_reach(j)
        if clipped.min() < reach[0] - 0.05 or clipped.max() > reach[1] + 0.05:
            raise Refused(f"{n}: the reference's {clipped.min():.1f} .. {clipped.max():.1f} deg runs off the encoder "
                          f"(0..4095 reaches {reach[0]:.1f} .. {reach[1]:.1f} deg under this calibration)")
        over = np.abs(clipped - deg)
        if over.max() > 0:
            k = int(np.argmax(over))
            clamps.append(dict(joint=n, samples=int((over > 0).sum()), worst_deg=round(float(over[k]), 4),
                               ref_deg=round(float(deg[k]), 3), limit_deg=lo if deg[k] < lo else hi,
                               t_ms=int(t_ms[k])))
    ticks = np.stack(cols, axis=1)
    raw = np.stack(raw_cols, axis=1)
    # each motion's end sample is a frame, flagged kStepEnd
    ends = [m[2] - i0 for m in ref["motions"] if m[0] in labels]
    knots, err = select_knots(t_ms, ticks, tol_deg * 4096.0 / 360.0, ends + hold_knots(ticks))
    if len(knots) > CAP:
        raise Refused(f"{len(knots)} frames at --tol-deg {tol_deg}: more than the queue's {CAP} -- loosen the "
                      "tolerance or play it one motion at a time (--motion)")
    frames = [(int(t_ms[k]), STEP_END if k in ends else 0, [int(x) for x in ticks[k]]) for k in knots]
    # the envelope in ticks, as the firmware clamps each tick: frames must already be inside
    tb = [envelope_ticks(cal.by_name(n), env) for n in LEGS]
    fw_clamped = [(f[0], LEGS[j]) for f in frames for j, x in enumerate(f[2]) if not tb[j][0] <= x <= tb[j][1]]
    return dict(frames=frames, knots=knots, t_ms=t_ms, ticks=ticks, raw_ticks=raw, labels=labels,
                ends=ends, fit_err_ticks=err, clamps=clamps, fw_clamped=fw_clamped, tick_bounds=tb,
                arms_ref={a: (round(float(np.degrees(ref["q"][a][i0:i1 + 1]).min()), 1),
                              round(float(np.degrees(ref["q"][a][i0:i1 + 1]).max()), 1)) for a in ARMS},
                arms_reach={a: tuple(round(x, 1) for x in encoder_reach(arm_row(cal, a))) for a in ARMS},
                start=i0, end=i1, cal_source=cal.source)


def hex_frame(dt_ms, flags, q12, phi_byte=0):
    """gaitplay::formatFrame: ddd pp f + 12 x qqq (42 hex digits)"""
    if not 0 <= dt_ms <= 0xFFF:
        raise ValueError(f"frame gap {dt_ms} ms does not fit 12 bits")
    return f"{dt_ms:03x}{phi_byte & 0xFF:02x}{flags & 0xF:01x}" + "".join(f"{max(0, min(4095, q)):03x}" for q in q12)


def frame_hexes(prog):
    out, prev = [], 0
    for i, (t, fl, q) in enumerate(prog["frames"]):
        out.append(hex_frame(t - prev if i else t, fl, q))
        prev = t
    return out


def session(prog, lead_ms=LEAD_MS):
    """the CLI lines, in order. Upload all of it, then play: the get-up never waits on the link."""
    hx = frame_hexes(prog)
    lines = ["track clear"]
    lines += ["track add " + " ".join(hx[i:i + PER_LINE]) for i in range(0, len(hx), PER_LINE)]
    lines += [f"track play {int(lead_ms)} notrim"]
    return lines


# ------------------------------------------------------------------ validation
def sil_lib(path=SIL_LIB):
    L = ctypes.CDLL(path)
    L.sil_gait_new.restype = ctypes.c_void_p
    L.sil_gait_new.argtypes = [ctypes.c_float] * 6
    for f in ("sil_gait_free", "sil_gait_start", "sil_gait_stop", "sil_gait_queued"):
        getattr(L, f).argtypes = [ctypes.c_void_p]
    L.sil_gait_add.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    L.sil_gait_tick.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_float),
                                ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_int),
                                ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float),
                                ctypes.POINTER(ctypes.c_float)]
    return L


def play_firmware(prog, lib=None, stop_at_ms=None, extra_ms=1000):
    """the program through the firmware's own gaitplay::Track (libctrl_sil's sil_gait_*, the `track add`
    parser included), sampled every 20 ms from its start: (t_ms, ticks[n, 12], states). stop_at_ms: a
    `track stop` at that track time."""
    L = lib or sil_lib()
    g = L.sil_gait_new(0.25, 1.0, 15.0, 14.0, 0.6, 15.0)    # sil_gait.py's trim; phase 0, no kLift: it never engages
    if not g:
        raise RuntimeError("sil_gait_new refused the trim gains")
    try:
        for i, h in enumerate(frame_hexes(prog)):
            rc = L.sil_gait_add(g, h.encode())
            if rc != 0:
                raise RuntimeError(f"the firmware refused frame {i} ({rc})")
        if L.sil_gait_start(g) != 0:
            raise RuntimeError("the firmware's track did not start")
        q12 = (ctypes.c_int32 * 12)()
        phi, hipj = ctypes.c_float(), (ctypes.c_float * 2)()
        stance, tstate = ctypes.c_int(), ctypes.c_int()
        rep, gate4 = (ctypes.c_float * 8)(), (ctypes.c_float * 4)()
        ts, qs, done = [], [], []
        t_end = prog["frames"][-1][0] + extra_ms
        for t in range(0, t_end + 1, TICK_MS):
            if stop_at_ms is not None and t == stop_at_ms:
                L.sil_gait_stop(g)
            r = L.sil_gait_tick(g, t, float("nan"), 0.0, 0.02, q12, ctypes.byref(phi), hipj, ctypes.byref(stance),
                                ctypes.byref(tstate), rep, gate4)
            ts.append(t)
            qs.append(list(q12))
            done.append(bool(r & 1))
        return np.array(ts), np.array(qs, np.int64), np.array(done)
    finally:
        L.sil_gait_free(g)


def compare(prog, t_fw, q_fw, cal):
    """the firmware's played goals vs the reference (as clamped to the envelope, and as recorded), deg"""
    n = len(prog["t_ms"])
    q = q_fw[:n]
    assert np.array_equal(t_fw[:n], prog["t_ms"]), "the firmware's ticks are not the reference's grid"
    dpt = 360.0 / 4096.0
    err = np.abs(q - prog["ticks"]) * dpt
    err_raw = np.abs(q - prog["raw_ticks"]) * dpt
    per = {}
    for j, nm in enumerate(LEGS):
        if np.ptp(prog["ticks"][:, j]) == 0 and err[:, j].max() == 0:
            continue
        k = int(np.argmax(err[:, j]))
        per[nm] = dict(max_deg=round(float(err[k, j]), 3), at_ms=int(prog["t_ms"][k]),
                       rms_deg=round(float(np.sqrt((err[:, j] ** 2).mean())), 3),
                       max_vs_unclamped_deg=round(float(err_raw[:, j].max()), 3))
    # timing: each reference motion end (a frame) is played at the same track time, exactly
    end_err = [round(float(np.abs(q[e] - prog["ticks"][e]).max() * dpt), 3) for e in prog["ends"]]
    # a lag of the played trajectory against the reference, by cross-correlation of the hip pitch rate
    j = LEGS.index("L_hip_pitch")
    a = np.diff(q[:, j].astype(float))
    b = np.diff(prog["ticks"][:, j].astype(float))
    lags = range(-10, 11)
    lag = max(lags, key=lambda s: float(np.dot(np.roll(a, s), b)))
    return dict(max_deg=round(float(err.max()), 3), rms_deg=round(float(np.sqrt((err ** 2).mean())), 3),
                max_vs_unclamped_deg=round(float(err_raw.max()), 3), per_joint=per,
                motion_end_err_deg=end_err, lag_ms=int(lag * TICK_MS),
                after_end_holds=bool(np.all(q_fw[n:] == q_fw[n - 1])))


def played_angles(prog, q_fw, cal):
    """{leg joint: rad array} of the played ticks on the reference's samples"""
    n = len(prog["t_ms"])
    out = {}
    for j, nm in enumerate(LEGS):
        jt = cal.by_name(nm)
        out[nm] = (q_fw[:n, j] - jt.zero_steps) * jt.direction * (2 * math.pi / 4096.0)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ref", default=REF)
    ap.add_argument("--cal-show", help="a saved `cal show` reply (default: the dry-run leg rows)")
    ap.add_argument("--motion", help="one motion, or a range a..b (default: the whole get-up)")
    ap.add_argument("--tol-deg", type=float, default=TOL_DEG)
    ap.add_argument("--lead", type=int, default=LEAD_MS, help="`track play` lead-in, ms (300-10000)")
    ap.add_argument("--arms", action="store_true", help="include the arms (refused: see the module doc)")
    ap.add_argument("--out", help="write the session's CLI lines here (default: stdout)")
    ap.add_argument("--validate", action="store_true", help="play it through the firmware's Track (libctrl_sil)")
    ap.add_argument("--plant", type=int, default=0,
                    help="with --validate: replay the played legs open loop on the CPU plant over this many "
                         "conditions of the 216 grid (sim/getup_track_replay.py)")
    ap.add_argument("--json", help="write the report here")
    a = ap.parse_args(argv)
    if not 300 <= a.lead <= 10000:
        ap.error("--lead must be 300-10000 ms (the firmware refuses others)")
    cal = BC.parse_cal_show(open(a.cal_show).read()) if a.cal_show else dry_cal()
    ref = load_ref(a.ref)
    try:
        prog = build(ref, cal, motion=a.motion, tol_deg=a.tol_deg, arms=a.arms)
    except Refused as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 2
    lines = session(prog, a.lead)
    rep = dict(ref=os.path.relpath(a.ref, ROOT), cal=prog["cal_source"], motions=prog["labels"],
               duration_s=prog["frames"][-1][0] / 1000.0, frames=len(prog["frames"]), lines=len(lines),
               tol_deg=a.tol_deg, fit_err_deg=round(prog["fit_err_ticks"] * 360.0 / 4096.0, 3),
               envelope_clamps=prog["clamps"], firmware_clamps=len(prog["fw_clamped"]),
               arms_not_played=prog["arms_ref"], arms_encoder_reach=prog["arms_reach"])
    print(f"# {rep['ref']}: {', '.join(prog['labels'])}", file=sys.stderr)
    print(f"# {rep['frames']} frames over {rep['duration_s']:.2f} s ({rep['lines']} lines; queue {CAP}), "
          f"fit within {rep['fit_err_deg']} deg; calibration: {rep['cal']}", file=sys.stderr)
    for c in prog["clamps"]:
        print(f"# envelope clamp {c['joint']}: {c['samples']} samples, worst {c['worst_deg']} deg "
              f"(ref {c['ref_deg']} vs limit {c['limit_deg']}) at {c['t_ms']} ms", file=sys.stderr)
    print("# NOT played (no arm channel in the track; arms NOT FITTED, #368): "
          + ", ".join(f"{k} {lo}..{hi}" for k, (lo, hi) in prog["arms_ref"].items()), file=sys.stderr)
    for k, (lo, hi) in prog["arms_ref"].items():
        r = prog["arms_reach"][k]
        if lo < r[0] or hi > r[1]:
            print(f"#   {k}: {lo}..{hi} deg is past its encoder's reach {r[0]}..{r[1]} deg "
                  "(servo-map.md 3.2: re-centre the shoulder before the arms play it)", file=sys.stderr)
    if a.validate:
        t_fw, q_fw, _ = play_firmware(prog)
        rep["firmware_play"] = compare(prog, t_fw, q_fw, cal)
        print(f"# firmware Track replay: max {rep['firmware_play']['max_deg']} deg, rms "
              f"{rep['firmware_play']['rms_deg']} deg, lag {rep['firmware_play']['lag_ms']} ms", file=sys.stderr)
        if a.plant:
            sys.path.insert(0, os.path.join(ROOT, "sim"))
            import getup_track_replay as GR
            rep["plant"] = GR.grid(played_angles(prog, q_fw, cal), a.plant, start=prog["start"], end=prog["end"],
                                   ref_path=a.ref)
            print(f"# open-loop plant: {json.dumps(rep['plant']['summary'])}", file=sys.stderr)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=1)
    text = "\n".join(lines) + "\n"
    if a.out:
        with open(a.out, "w") as f:
            f.write(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
