"""The sway gait through the FIRMWARE's own track player and stance trim (#297 B2, software in the loop).

Host side (`gait()`): the sway gait (sway.py with the stepper's IK) as the keyframes the robot is sent,
in the CLI's hex form (`track add`), with the gait phase, kLift while stepping, a kStepEnd frame at every
mid double support and, right after it, that step end's kRest frame (the centred stand on those feet).
The timeline ends at the last step end: the queue runs dry there and the firmware rests (as `track stop`).
The host appends ROLLING, `lead_steps` steps ahead of the play head (the robot's 256-frame queue never
holds a whole walk).

Robot side (`run()`): firmware/host/build/libctrl_sil.so (sil_gait.cpp -> gaitplay/track +
balance/stance_trim, the code the robot runs) samples the track every 20 ms, derives the support state from
the phase and drives the trim; the goals (ticks -> joint rad through the calibration) plus the trim on the
stance hip roll go into the sim plant (testbed's: grade.py's servo chain + the per-side roll play), the
torso roll comes back one tick old (+ --delays). Per step the firmware's own report (peak lean each way,
e / T / hike at mid single support, abort) is collected: the numbers the robot should print.

    python sil_gait.py --T 4,3,2.5,2      # all six directions x plants fit/lo/hi/hard x delay 0/60 ms

This grid is the legs-only robot's. run(body="v9") is the full v9 body with its arms folded; its settings are swept by
track_gait_v9.py.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import sway as W  # noqa: E402
import testbed as TB  # noqa: E402

LIB = os.path.join(ROOT, "firmware", "host", "build", "libctrl_sil.so")
LEG = ["L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle", "L_ankle_roll",
       "R_hip_yaw", "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "R_ankle_roll"]
# joint -> (zero ticks, dir): the robot's `cal show` in the 2026-11-11 stepper start rows. Only the round trip
# matters here (rad -> ticks -> rad); the host generator for the robot reads the live calibration.
CAL = {"R_hip_roll": (2082, -1), "R_hip_pitch": (1997, 1), "R_knee": (2125, -1), "R_ankle": (2045, 1),
       "L_hip_roll": (1991, -1), "L_hip_pitch": (2058, 1), "L_knee": (1977, -1), "L_ankle": (2091, 1),
       "R_hip_yaw": (2184, 1), "L_hip_yaw": (2153, 1), "R_ankle_roll": (2108, 1), "L_ankle_roll": (1997, 1)}
LIFT, STEP_END, REST, GATE = 1, 2, 4, 8
PLANTS = {"fit": TB.BOARD,
          "lo": "grade+play_L_hip=4,play_R_hip=6,play_L_ankle=2,play_R_ankle=0",
          "hi": "grade+play_L_hip=10,play_R_hip=10,play_L_ankle=3,play_R_ankle=2",
          "hard": TB.BOARD + ",floor_tc=0.01"}
# The body under the gait: (plant file, terms put in front of the plant's). "legs": the run's own legs-only plant, as
# always. "v9": the full robot (torso v9, head, arms) on the measured stops and sole. Its neck and arms are held at
# robot_plant.HOLD_DEG (shoulders -15, elbows -95 deg: the bench session's fold); grade's fitted torso terms do not apply
# to it (eval_stand_arm.apply_fitted_plant), and neither does the old left ankle-roll zero error (it is calibrated anew).
BODIES = {"legs": (None, ""), "v9": ("bimo_biped_v6ar_meas_sole.xml", "zoff_La=0")}
# turn / turnL / turnR: the dwell gait's turn about the planted foot (yaw_trim, deg of heading per step asked;
# + = left; ~1.4x that in the sim). "splay" is the old alternating swing-hip yaw, which does not turn (robot
# +2.9, sim +2.4 deg over 6 steps); the sine sway only knows that one.
DIRS = {"march": {}, "fwd": dict(dx=0.02), "back": dict(dx=-0.02), "sideL": dict(dy=0.015),
        "sideR": dict(dy=-0.015), "turn": dict(yaw_trim=4.0), "turnL": dict(yaw_trim=4.0),
        "turnR": dict(yaw_trim=-4.0), "splay": dict(yaw=0.15)}
SEED = (8.0, 3.0)          # `trim T L 8`, `trim T R 3` (hike deg; A2's seeds)
KF_S = 0.1                 # keyframe spacing, s


def to_ticks(name, rad, cal=None):
    zero, d = (cal or CAL)[name]
    return int(round(zero + d * rad * 4096 / (2 * math.pi)))


def from_ticks(name, ticks, cal=None):
    zero, d = (cal or CAL)[name]
    return (ticks - zero) * d * 2 * math.pi / 4096


def hex_frame(dt_ms, phi, flags, q, cal=None):
    """One `track add` frame (gaitplay/track.h): ddd pp f + 12 x qqq, joint goals q {name: rad}."""
    ph = int(round((phi % (2 * math.pi)) * 256 / (2 * math.pi))) & 0xFF
    s = f"{max(0, min(0xFFF, dt_ms)):03x}{ph:02x}{flags & 0xF:01x}"
    return s + "".join(f"{max(0, min(4095, to_ticks(n, q[n], cal))):03x}" for n in LEG)


def gait(T_step=2.0, n_steps=8, kf_s=KF_S, first="L", cal=None, model="sway", lift_gate=False, **kw):
    """A gait and its keyframes: (gait, [(t_ms, hex, kind)]), kind 'kf' | 'rest'. Track time 0 = the first
    keyframe (the crouched, centred stand after the crouch and settle).
    model 'sway': A2's sine sway (+ the width-aware amplitude), kw kL / kR its amplitudes.
    model 'dwell': dwell.Dwell, the robot's static shift as a hard constraint (kw kL / kR = k_static, ds, h).
    lift_gate (dwell only): kGate on the last frame at or before each lift-off (gaitplay/lift_gate.h: the firmware
    checks the body there and parks the clock while it is off level or moving); off = frames as before."""
    if model == "dwell":
        import dwell as DW
        sw = DW.Dwell(T=T_step, n_steps=n_steps, dt=kf_s, first=first, **kw)
        ends = list(sw.step_ends)
        # kLift from the first lift-off on: the phase before it sits at u <= 0.25 of the first half cycle,
        # but the very first frame is u = 0.75 of the one before (the boundary), and with kLift on there it
        # read as a one-tick single support (the spurious TS 1 on the robot, 2026-11-12)
        t_lift0 = sw.phases[0]["t0"]
        phi_of = sw.phi
    else:
        kw.setdefault("kL", 1.35)
        kw.setdefault("kR", 1.1)
        if kw.pop("yaw_trim", 0.0):
            raise ValueError("the sine sway has no turn about the planted foot: use model dwell (or dir splay)")
        sw = W.Sway(T=T_step, n_steps=n_steps, dt=kf_s, k=1.2, ss=0.5, h=0.04, wide=True, first=first, **kw)
        c0 = sw.phases[0]["t0"] + 0.25 * T_step              # the first single support's centre
        ends = [p["t1"] + 0.25 * T_step for p in sw.phases]   # mid double support after each step
        t_lift0 = c0 - 0.5 * T_step
        # the policy convention: L swings while sin(phi) > 0; single support = the middle half of each half cycle
        phi_of = (lambda t: math.pi * (t - c0) / T_step + math.pi / 2 + (0.0 if first == "L" else math.pi))
    K = W.S.kin(kw.get("drop", 0.02))
    t_last = ends[-1]
    t_first = sw.segs[1]["t"]
    gate_ts = set()
    if lift_gate and model == "dwell":
        seg_t = [sg["t"] for sg in sw.segs[1:]]
        for p_ in sw.phases:
            below = [t for t in seg_t if t <= p_["t0"] + 1e-9]
            if below:
                gate_ts.add(max(below))
    out, prev, end_i = [], 0, 0
    for seg in sw.segs[1:]:
        t = seg["t"]
        if t > t_last + 0.5 * kf_s:
            break
        tm = int(round(1e3 * (t - t_first)))
        phi = phi_of(t)
        flags = LIFT if t_lift0 - 0.5 * kf_s <= t <= t_last + 0.5 * kf_s else 0
        if t in gate_ts:
            flags |= GATE
        is_end = end_i < len(ends) and t >= ends[end_i] - 0.5 * kf_s
        if is_end:
            flags |= STEP_END
        out.append((tm, hex_frame(tm - prev, phi, flags, seg["q"], cal), "kf"))
        prev = tm
        if is_end:
            pa = seg["pa"]
            mid = 0.5 * (pa["feet"]["L"][1] + pa["feet"]["R"][1])
            rq = K.pose(shift=mid, fwd=pa["fwd"], footL=(pa["feet"]["L"][0], pa["feet"]["L"][1], 0.0),
                        footR=(pa["feet"]["R"][0], pa["feet"]["R"][1], 0.0))
            rq["L_hip_yaw"] += pa["yaw"]["L"]
            rq["R_hip_yaw"] += pa["yaw"]["R"]
            out.append((tm, hex_frame(0, 0.0, REST, rq, cal), "rest"))
            end_i += 1
    sw.t_first = t_first
    return sw, out


def _lib(path=LIB):
    L = ctypes.CDLL(path)
    L.sil_gait_new.restype = ctypes.c_void_p
    L.sil_gait_new.argtypes = [ctypes.c_float] * 6
    for f in ("sil_gait_free", "sil_gait_start", "sil_gait_stop", "sil_gait_queued"):
        getattr(L, f).argtypes = [ctypes.c_void_p]
    L.sil_gait_set_learned.argtypes = [ctypes.c_void_p, ctypes.c_char, ctypes.c_float]
    L.sil_gait_learned.argtypes = [ctypes.c_void_p, ctypes.c_char]
    L.sil_gait_learned.restype = ctypes.c_float
    L.sil_gait_add.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    L.sil_gait_tick.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                                ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_float),
                                ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_int),
                                ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_float),
                                ctypes.POINTER(ctypes.c_float)]
    L.sil_gait_gate_cfg.argtypes = [ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_int, ctypes.c_int,
                                    ctypes.c_int]
    L.sil_gait_gate_stats.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint32)]
    return L


def build_plant(plant, ep_s, body="legs"):
    """The sim env of a PLANTS name, or of a spec as it is (`grade+<gate_common terms>`), on a BODIES body."""
    spec = PLANTS.get(plant, plant)
    xml, terms = BODIES[body]
    if xml is None:
        return TB.SR.build(spec, ep_s)[1]
    import paths                    # the repo root is on the path through gate_common
    name, _, rest = spec.partition("+")
    return TB.SR.build(name + "+" + ",".join(x for x in (terms, rest) if x), ep_s, xml=paths.v6_plant(xml))[1]


class Margins:
    """How far the body is from tipping over its stance sole, per single support, in degrees.

    At every tick the CoM (and the capture point: CoM + velocity / omega, omega = sqrt(g / CoM height)) is measured
    against the edges of the stance sole's pads, in the sole's own axes: `out` past the outer edge (the topple nothing
    catches), `in` past the inner edge (toward the lifted foot), `fore` / `aft` past the toe and heel pads. A distance d
    counts as atan(d / CoM height): the angle the body could still roll about that edge before its weight is over it.
    in, fore, aft: the minimum over the planned single support; out: from the end of the shift on (2026-11-12 18:09: the
    robot went over outward with both feet still down). `tau`: the largest |torque| of each stance-leg servo role in that
    time, N m."""

    def __init__(self, env, sw, pads):
        self.env, self.sw, self.pads = env, sw, pads
        self.rows = [dict(stance=p["stance"], swing=p["swing"]) for p in sw.phases]
        self.start = [s["b"] for s in sw._steps] if hasattr(sw, "_steps") else [p["t0"] for p in sw.phases]

    def tick(self, ts):
        i = next((k for k, p in enumerate(self.sw.phases) if self.start[k] <= ts <= p["t1"]), None)
        if i is None:
            return
        import mujoco
        env, p, row = self.env, self.sw.phases[i], self.rows[i]
        m, d = env.model, env.data
        st = p["stance"]
        mujoco.mj_subtreeVel(m, d)
        com, vel = d.subtree_com[env._torso_bid], d.subtree_linvel[env._torso_bid]
        gids = self.pads[st]
        pos = np.array([d.geom_xpos[g] for g in gids])
        h = max(float(com[2] - pos[:, 2].min()), 0.05)
        w = math.sqrt(9.81 / h)
        sole = d.geom_xmat[env._sole_gids[0 if st == "L" else 1]].reshape(3, 3)
        up = {}
        for name, ax, sg in (("y", sole[:2, 1], 1.0 if st == "L" else -1.0), ("x", sole[:2, 0], 1.0)):
            a = sg * ax / max(np.linalg.norm(ax), 1e-9)           # + = outboard / forward
            e = pos[:, :2] @ a
            c = float(com[:2] @ a)
            xi = c + float(vel[:2] @ a) / w
            far, near = ("out", "in") if name == "y" else ("fore", "aft")
            for key, dist, dist_s in ((far, e.max() - xi, e.max() - c), (near, xi - e.min(), c - e.min())):
                up[key], up[key + "_static"] = float(dist), float(dist_s)
        ss = ts >= p["t0"]
        for key, dist in up.items():
            if ss or key.startswith("out"):
                v = math.degrees(math.atan2(dist, h))
                row[key] = min(row.get(key, 90.0), v)
        if ss:
            tau = row.setdefault("tau", {})
            for j, n in enumerate(env._servo_names):
                if n.startswith(st + "_") and n[2:] in ("hip_roll", "ankle_roll", "hip_pitch", "knee", "ankle"):
                    tau[n[2:]] = max(tau.get(n[2:], 0.0), abs(float(env._servo_tau[j])))


def run(T_step=2.0, direction="march", plant="fit", extra_ms=0.0, n_steps=8, seed=SEED, gains=(0.25, 1.0),
        lead_steps=2.0, first="L", amp=None, fade=0.6, drop_residual=False, trace=False, model="sway", gkw=None,
        step_kw=None, lift_gate=False, gate_cfg=None, dist=None, probe=None, body="legs", track=None, stall=None,
        margins=False):
    """One sway gait through the firmware's track + trim in the sim plant: metrics + the per-step reports.
    step_kw: gait() kwargs replacing the direction's preset (track_host's per-step commands: dx_steps / dy_steps /
    yaw_trim lists, step_meta), so a stride or a --seq plan can be run; direction is then only the label.
    lift_gate: the gait carries kGate frames (dwell); the firmware's gate acts on them. gate_cfg = (lvl deg,
    rate deg/s, dwell ms, timeout ms, enabled 0/1) overrides the defaults (sil_gait_gate_cfg).
    dist = (t0 s, t1 s, deg/s, period s): from t0 to t1 (seconds of the run's own clock, which a hold does not stop) the
    torso's roll rate gets a kick of deg/s every period, alternating in sign: a body rocking in double support, to
    test the gate against a body the ungated run lifts a foot on.
    probe(t s, env): called after every 20 ms tick (read-only; the leg odometry's test reads the encoders there).
    body: a BODIES name ("v9" = the full robot); plant may also be a spec of its own (build_plant).
    track = (gait, frames): these frames instead of gait()'s: a track_host.plan()'s "sway" and "frames".
    stall = (s after each planned touchdown, ms): the control loop stands still that long, as the host's per-step `imu`
    makes main's firmware do (README, "The control-loop stall"): no tick runs, the goals stay, the track's clock goes on.
    margins: add "margins", a Margins row per single support."""
    import gate_common as GC
    import rec
    import simh
    L = _lib()
    if track is not None:
        sw, fr = track
    else:
        sw, fr = gait(T_step, n_steps, first=first, model=model, lift_gate=lift_gate,
                      **(DIRS[direction] if step_kw is None else step_kw),
                      **(dict(kL=amp[0], kR=amp[1]) if amp else {}), **(gkw or {}))
    g = L.sil_gait_new(gains[0], gains[1], 15.0, 14.0, fade, 15.0)
    L.sil_gait_set_learned(g, b"L", seed[0])
    L.sil_gait_set_learned(g, b"R", seed[1])
    if gate_cfg is not None:
        assert L.sil_gait_gate_cfg(g, *gate_cfg) == 0, "gate config refused"
    lead_ms = 1e3 * min(lead_steps * T_step, 8.0)       # the 128-frame queue: <= 8 s ahead
    pend = deque(fr)
    max_q = 0
    timed_out = False

    def feed(t_ms):
        """Upload up to lead_ms ahead of the PLAY head (the host reads it from `track`: it stops while parked)."""
        nonlocal max_q
        if timed_out:                                   # the track ended at a gate timeout: the host stops uploading
            pend.clear()
        while pend and pend[0][0] <= t_ms + lead_ms:
            tm, hx, _ = pend.popleft()
            rc = L.sil_gait_add(g, hx.encode())
            if rc != 0:
                raise RuntimeError(f"track add refused ({rc}) at {tm} ms")
        max_q = max(max_q, L.sil_gait_queued(g))

    feed(0)
    assert L.sil_gait_start(g) == 0
    t_track_end = fr[-1][0] / 1e3 + 3.0
    env = build_plant(plant, t_track_end + 15, body)
    pol = list(rec.POL)
    q0 = np.array([sw.q_start[n] for n in pol])
    simh.place_and_hold(env, np.clip(q0, env._lo, env._hi), 1.0)
    q12 = (ctypes.c_int32 * 12)()
    phi, hipj = ctypes.c_float(), (ctypes.c_float * 2)()
    stance, tstate = ctypes.c_int(), ctypes.c_int()
    rep = (ctypes.c_float * 8)()
    cur = {"t": q0.copy()}
    env._action_to_ctrl = lambda a_: cur["t"]
    a0 = np.zeros(env.action_space.shape[0], np.float32)
    d = env.data
    pads = GC.pad_gids(env)
    # the crouch (a 2 s pose move to the first keyframe) and 1 s settle: the stepper's start, before `track play`
    gate4 = (ctypes.c_float * 4)()
    L.sil_gait_tick(g, 0, float("nan"), 0.0, 0.02, q12, ctypes.byref(phi), hipj, ctypes.byref(stance),
                    ctypes.byref(tstate), rep, gate4)
    q_first = {n: from_ticks(n, q12[i]) for i, n in enumerate(LEG)}
    for k in range(150):
        u = TB._minjerk(min(1.0, (k + 1) / 100))
        cur["t"] = np.clip(np.array([q0[i] + u * (q_first[n] - q0[i]) for i, n in enumerate(pol)]), env._lo, env._hi)
        env.step(a0)
    lag = 1 + int(round(extra_ms / 20.0))
    buf = deque(maxlen=lag + 1)
    rbuf = deque(maxlen=lag + 1)
    head_ms, gate_ev, kick = 0.0, [], 0
    reports, fell, fall_dir, t_fall, peak_tilt = [], False, None, None, 0.0
    ph_up = {i: [0, 0, -1.0] for i in range(len(sw.phases))}      # n_hold, n_up, max clearance
    com_at = {}                                                   # (phase, 'lo'|'mid') -> CoM inboard of the stance sole, m

    def com_inboard(stance):
        """The CoM's lateral distance from the stance sole's centre TOWARD the swing foot (m; + = inboard)."""
        com = d.subtree_com[env._torso_bid]
        ps = np.array([d.geom_xpos[gid] for gid in pads[stance]])
        sole = d.geom_xmat[env._sole_gids[0 if stance == "L" else 1]].reshape(3, 3)
        ylat = sole[:2, 1] / max(np.linalg.norm(sole[:2, 1]), 1e-9)
        yc = float(np.dot(com[:2], ylat))
        ys = float(np.mean(ps[:, :2] @ ylat))
        return (ys - yc) if stance == "L" else (yc - ys)
    done_at = None
    tr_rows = []
    mg = Margins(env, sw, pads) if margins else None
    r = 0
    for k in range(int((t_track_end + (8.0 if lift_gate else 0.0)) * 50)):
        t_ms = 20 * k
        feed(head_ms)
        up = GC.up_of(d.qpos[3:7])
        roll = -math.asin(max(-1.0, min(1.0, up[1])))
        buf.append(roll)
        rbuf.append(float(d.qvel[3]))             # the gyro about the body x axis, rad/s (the same delay as the roll)
        stalled = False
        if stall:                             # the planned time now, had the loop run: the head stands still in a stall
            now = sw.t_first + (head_ms + t_ms - t_live) / 1e3 if k else -1.0
            stalled = any(p["t1"] + stall[0] <= now < p["t1"] + stall[0] + stall[1] / 1e3 for p in sw.phases[:-1])
        if not stalled:
            r = L.sil_gait_tick(g, t_ms, buf[0], rbuf[0], 0.02, q12, ctypes.byref(phi), hipj, ctypes.byref(stance),
                                ctypes.byref(tstate), rep, gate4)
            head_ms, t_live = float(gate4[0]), t_ms
        else:
            r &= ~2                           # no tick, no new report
        if not stalled and int(gate4[2]):
            gate_ev.append((t_ms / 1e3, int(gate4[2]), float(gate4[3])))
            timed_out = timed_out or int(gate4[2]) == 4      # gaitplay::GateEvt::kTimeout
        if r & 2:
            reports.append(dict(stance=chr(int(rep[0])), t=t_ms / 1e3, lean_in=math.degrees(rep[1]),
                                lean_out=math.degrees(rep[2]), e_mid=math.degrees(rep[3]), T_mid=math.degrees(rep[4]),
                                hike_mid=math.degrees(rep[5]), aborted=bool(rep[6]), reverted=bool(rep[7])))
        tgt = {n: from_ticks(n, q12[i]) for i, n in enumerate(LEG)}
        if drop_residual:                     # the pre-residual behaviour: only the live chain's hip
            if stance.value:
                tgt[f"{chr(stance.value)}_hip_roll"] += hipj[0 if chr(stance.value) == "L" else 1]
        else:
            tgt["L_hip_roll"] += hipj[0]      # the trim's and the driver residual's corrections
            tgt["R_hip_roll"] += hipj[1]
        if trace:
            tr_rows.append((t_ms / 1e3, math.degrees(roll), math.degrees(float(d.qvel[3])), stance.value,
                            math.degrees(tgt["L_hip_roll"] - from_ticks("L_hip_roll", q12[1])),
                            math.degrees(tgt["R_hip_roll"] - from_ticks("R_hip_roll", q12[7]))))
        if dist and dist[0] <= t_ms / 1e3 < dist[1] and int(round((t_ms / 1e3 - dist[0]) * 50)) % max(1, int(round(dist[3] * 50))) == 0:
            kick += 1                         # a roll-rate kick, alternating in sign: the body rocks
            d.qvel[3] += math.radians(dist[2]) * (1.0 if kick % 2 else -1.0)
        cur["t"] = np.clip(np.array([tgt[n] for n in pol]), env._lo, env._hi)
        env.step(a0)
        if probe is not None:
            probe(t_ms / 1e3, env)
        # the lift, as testbed/A2: the swing sole's lowest pad > 5 mm over the hold (raise end -> lower start)
        ts = sw.t_first + head_ms / 1e3
        if mg is not None:
            mg.tick(ts)
        for i, p in enumerate(sw.phases):
            for key, tk in (("lo", p["t0"]), ("mid", 0.5 * (p["t0"] + p["t1"]))):
                if (i, key) not in com_at and ts >= tk:
                    com_at[(i, key)] = com_inboard(p["stance"])
            if p["hold_from"] <= ts <= p["lower_start"]:
                c = GC.clearance(env, pads)[p["swing"]]
                s = ph_up[i]
                s[0] += 1
                s[1] += c > TB.UP_M
                s[2] = max(s[2], c)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))
        peak_tilt = max(peak_tilt, tilt)
        if tilt > TB.FALL_DEG:
            fell, t_fall = True, t_ms / 1e3
            p = sw.phase_at(ts) or sw.phases[min(len(sw.phases) - 1, sum(ts > q["t1"] for q in sw.phases))]
            fall_dir = "OUT" if roll * (-1.0 if p["stance"] == "L" else 1.0) > 0 else "IN"
            break
        if r & 1:
            done_at = done_at if done_at is not None else t_ms
            if t_ms - done_at >= 1000:          # 1 s standing at rest after the track is done
                break
    learned = (L.sil_gait_learned(g, b"L"), L.sil_gait_learned(g, b"R"))
    w, x, y, z = (float(v) for v in d.qpos[3:7])
    yaw_end = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    xy_end = (float(d.qpos[0]), float(d.qpos[1]))
    gst = (ctypes.c_uint32 * 4)()
    L.sil_gait_gate_stats(g, gst)
    L.sil_gait_free(g)
    phs = [dict(stance=p["stance"], up_frac=ph_up[i][1] / max(ph_up[i][0], 1), clr_max_mm=1e3 * ph_up[i][2],
                com_in_lo_mm=1e3 * com_at[(i, "lo")] if (i, "lo") in com_at else None,
                com_in_mid_mm=1e3 * com_at[(i, "mid")] if (i, "mid") in com_at else None)
           for i, p in enumerate(sw.phases) if ph_up[i][0]]
    return dict(T=T_step, dir=direction, plant=plant, delay=extra_ms, fell=fell, fall_dir=fall_dir, t_fall=t_fall,
                done=done_at is not None, n_steps=n_steps, lifts=sum(p["up_frac"] >= 0.5 for p in phs),
                phases=phs, peak_tilt=round(peak_tilt, 1), reports=reports, aborts=sum(x["aborted"] for x in reports),
                learned=learned, max_queued=max_q, gate=dict(gates=gst[0], holds=gst[1], held_ms=gst[2], timeouts=gst[3],
                                                                events=gate_ev),
                frames=len([f for f in fr if f[2] == "kf"]), yaw_end=yaw_end, xy_end=xy_end,
                **(dict(trace=tr_rows) if trace else {}), **(dict(margins=mg.rows) if mg is not None else {}))


def _job(a):
    try:
        return run(*a)
    except Exception as e:  # noqa: BLE001
        return dict(args=list(a), error=repr(e)[:300])


def summary(rows):
    ok = [r for r in rows if "error" not in r]
    lines = []
    for Ts in sorted({r["T"] for r in ok}, reverse=True):
        rs = [r for r in ok if r["T"] == Ts]
        reps = [x for r in rs for x in r["reports"]]
        li = [x["lean_in"] for x in reps] or [0.0]
        lo = [x["lean_out"] for x in reps] or [0.0]
        n_ph = sum(r["n_steps"] for r in rs)
        tm = {s: [x["T_mid"] for x in reps if x["stance"] == s] or [float("nan")] for s in "LR"}
        hk = {s: [x["hike_mid"] for x in reps if x["stance"] == s] or [float("nan")] for s in "LR"}
        clr = [p["clr_max_mm"] for r in rs for p in r["phases"]] or [0.0]
        lines.append(
            f"T {Ts:g} s: {len(rs)} runs, falls {sum(r['fell'] for r in rs)}, aborts {sum(r['aborts'] for r in rs)}, "
            f"lifts {sum(r['lifts'] for r in rs)}/{n_ph} ({100 * sum(r['lifts'] for r in rs) / max(n_ph, 1):.0f}%), "
            f"swing sole peak clearance median {np.median(clr):.0f} mm (10th pct {np.percentile(clr, 10):.0f}); "
            f"lean toward swing median {np.median(li):.1f} max {max(li):.1f} deg, outward median {np.median(lo):.1f} "
            f"max {max(lo):.1f}; at mid support T L {np.median(tm['L']):.1f} R {np.median(tm['R']):.1f} deg, "
            f"hike L {np.median(hk['L']):.1f} R {np.median(hk['R']):.1f} deg; queue max {max(r['max_queued'] for r in rs)}")
        for dn in sorted({r["dir"] for r in rs}):
            rd = [r for r in rs if r["dir"] == dn]
            nd = sum(r["n_steps"] for r in rd)
            lines.append(f"    {dn:6s} falls {sum(r['fell'] for r in rd)} lifts {sum(r['lifts'] for r in rd)}/{nd} "
                         f"peak tilt max {max(r['peak_tilt'] for r in rd):.1f} deg")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--T", default="4,3,2.5,2")
    ap.add_argument("--dirs", default=",".join(DIRS))
    ap.add_argument("--plants", default=",".join(PLANTS))
    ap.add_argument("--delays", default="0,60")
    ap.add_argument("--steps", type=int, default=8)
    ap.add_argument("--amp", default="1.3,1.25", help="sway amplitude over L,R (x 62 mm); A2 used 1.35,1.1")
    ap.add_argument("--seed", default="5.2,3.4", help="trim T L,R (hike deg); A2 used 8,3")
    ap.add_argument("--workers", type=int, default=14)
    ap.add_argument("--out", default=os.path.join(HERE, "results", "sil_gait.json"))
    a = ap.parse_args(argv)
    amp = tuple(float(x) for x in a.amp.split(","))
    seed = tuple(float(x) for x in a.seed.split(","))
    jobs = [(float(t), dn, p, float(dl), a.steps, seed, (0.25, 1.0), 2.0, "L", amp) for t in a.T.split(",")
            for dn in a.dirs.split(",") for p in a.plants.split(",") for dl in a.delays.split(",")]
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(_job, jobs))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(rows, f, indent=0)
    errs = [r for r in rows if "error" in r]
    print(f"{len(rows) - len(errs)} runs, {len(errs)} errors")
    print(summary(rows))
    if errs:
        print("e.g.", errs[0])
    return 0


if __name__ == "__main__":
    sys.exit(main())
