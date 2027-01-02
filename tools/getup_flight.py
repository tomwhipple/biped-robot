#!/usr/bin/env python3
"""What happened in a get-up on the robot, from its flight record, and whether the next one may be tried (#370).

    tools/getup_flight.py                       # the newest .frec under hw_sessions/ with a get-up, its last one
    tools/getup_flight.py S.frec [--run 2]      # a file (or a directory, as above); --list: every get-up in it
    tools/getup_flight.py S.frec --csv ticks.csv --json report.json

Exit status: 0 clean, 1 not clean (the reasons are printed), 2 no get-up in the record, or no readable record.
Clean means that everything it needs was seen and was good. What is unknown or unexplained is not clean.

Close the file first (tools/flight_session.sh rotate): the collector's last packets may still be in its buffer.

THE GUARD, REPLAYED. The armed loop records every 50 Hz tick with the attitude and the joint positions it judged and
the goals it wrote, so the get-up guard (firmware/components/getup) is run again here on the same numbers, with the
firmware's own limits (read from getup.h) and recording (build/policy/<profile>/obs/rise_ref.h):

  the torso      the angle between gravity in the torso and gravity in the recording at this tick's frame
  the joints     |goal written on the tick before - position read on this one|, per policy joint; a joint that has
                 not answered for 200 ms counts as off
  standing       upright for 25 ticks at a frame whose pelvis is up; from there this guard is silent

The frame is the record's own: the phase the policy saw (command channel 5) times the number of frames. Each profile's
recording has another length, so the phase also says which profile flew. A tick counts 20 ms, as in the firmware.
A tick missing from the record is given the values of the tick before it, and the report says how many there were.
The replay's verdict is held against what the robot said ("GET-UP: ..." event); a disagreement is reported.

"Level" is the margin that matters: the largest angle kept for the guard's whole hold (1 s). The guard trips when
the level passes its limit.

TIME. The record's work_us ends before the recorder's own push, so a tick's true time comes from the 1 Hz HELLO: the
robot's count of late ticks (over 20 ms) and its worst tick since boot.

CURRENT. Register 69 of every servo, read in the tick's one bus read, 6.5 mA steps, summed over the bus. It does not
see the servos' idle current (30 mA each), so that is added before it is compared. Two comparisons with the upper
(motor current) and lower (lossless bridge) model of docs/design-v6/2027-01-01-kneel-getup-current.md:
  simulated      the record's peak, 100 ms and 1 s figures against that record's table for this motion and start
                 (sim/getup_current.py, the student on body C)
  same ticks     both models priced on this record's own duty (register 60), speed and voltage, as
                 experiments/supply-r/supply_r.py does; noisy while joints move fast
0 = on the lower model, 1 = on the upper.

NOT IN ANY RECORD: the INA219's pack voltage (the pack guard takes the lower of it and the servos'), the current of
the logic and the Pi, anything faster than a tick, and whether a servo still has its torque on.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import re
import struct
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SIM = os.path.join(ROOT, "sim")
sys.path.insert(0, HERE)

import flight_reader as R  # noqa: E402
import policy_profile  # noqa: E402

F = R.F
TICK_MS = 20
TICK_LIMIT_US, RELEASE_US = 20000, 40000     # ctrl_task kTickUs, kOverrunUs
PHASE_CMD = 5                                # getup::kPhaseCmd
REG69_A = 0.0065                             # A per count of register 69
STEP_DEG = 360.0 / F.STEPS_PER_REV
HOLE_TICKS = 25                              # a longer hole in the record hides too much to call it clean
LOST_SHARE = 0.02                            # and so does more than this share of its ticks, in however many holes
IMU_OLD_US = 100_000                         # a dead sensor leaves its last sample marked valid and only its age grows
NEAR_TRIP_S = 0.5                            # over a rule's angle for half its 1 s hold is not clean
LOOK_BACK = 12                               # how many files of a directory are searched for the latest get-up
# linkproto::ArmResult as EV_MODE's b: why the loop was benched. 1 is the ordinary `bench` or disarm.
ACCEPTED = 1
ARM_RESULTS = {0: "no arm result", 3: "a fall", 4: "a home request", 12: "the flail guard", 13: "a soft stop",
               14: "the servo rail went down"}
RAIL_FINE = ("rail: ON", "rail: OFF (disarm)")     # cli.cpp railTickImpl, railguard::dropName
LINK_STATES = ("live", "stand", "relax", "estop", "low_batt_land", "low_batt_safe", "fallen", "bench")
LINK_FINE = (0, 1)                           # commanded, or standing because nothing commands it (the tethered `run`)
LINK_RELAX, LINK_ESTOP, LINK_LAND, LINK_SAFE, LINK_FALLEN = 2, 3, 4, 5, 6

# The farthest a get-up that stood was from the recording in simulation, deg: profile -> start -> angle
# (docs/design-v6/2026-12-31-kneel-getup-firmware.md and 2026-12-29-getup-firmware.md, "The guard")
SIM_ANGLE = {"v6arkneel": {"front": 27.0, "back": 46.2}, "v6ar": {"front": 25.0, "back": 54.0}}
# The joint rule's level (2026-12-29-getup-firmware.md, "Before the robot"): a clean get-up stays under the
# first; at the second, find out why before going on.
JOINT_CLEAN_DEG, JOINT_STOP_DEG = 13.0, 20.0
# Bus current in simulation, A: profile -> start -> figure -> (lower, upper). The medians of body C, the student
# (docs/design-v6/2027-01-01-kneel-getup-current.md, "Figures").
SIM_AMPS = {
    "v6arkneel": {"back": {"peak": (10.0, 15.6), "100 ms": (9.5, 15.0), "1 s": (4.9, 10.2)},
                  "front": {"peak": (7.6, 13.7), "100 ms": (7.5, 13.6), "1 s": (5.4, 11.0)}},
    "v6ar": {"back": {"peak": (12.3, 16.5), "100 ms": (11.5, 15.9), "1 s": (5.6, 10.6)},
             "front": {"peak": (8.1, 13.7), "100 ms": (7.9, 13.4), "1 s": (5.7, 11.2)}}}
MODEL_MIN_A = 1.0                            # "same ticks" looks only at ticks whose lower model is above this
WORKING_LOAD = 300                           # 30 % duty: a servo that reached it drew a current register 69 should show

RULES = {"off_reference": "off the reference", "not_up": "not up at the end of the reference",
         "not_following": "joints not following their goals"}        # getup::eventName


# -- the firmware's numbers ----------------------------------------------------------------------------------------
def _read(*parts):
    with open(os.path.join(ROOT, *parts)) as f:
        return f.read()


def guard_limits():
    """getup.h's kGuard and standing rule, battguard's landing line: read from the headers, so they cannot drift."""
    h = _read("firmware", "components", "getup", "include", "getup", "getup.h")
    names = re.search(r"struct GuardLimits \{(.*?)\};", h, re.S).group(1)
    names = re.findall(r"(\w+);", names)
    vals = re.search(r"GuardLimits kGuard = \{(.*?)\};", h).group(1).split(",")
    g = {n: float(v.strip().rstrip("fu")) for n, v in zip(names, vals, strict=True)}
    g["stand_up_z"] = float(re.search(r"kStandUpZ = ([\d.]+)f", h).group(1))
    g["stand_ticks"] = int(re.search(r"kStandTicks = (\d+)", h).group(1))
    g["lying_gx"] = float(re.search(r"kLyingGx = ([\d.]+)f", h).group(1))
    b = _read("firmware", "components", "battguard", "include", "battguard", "guard.h")
    g["land_dv"] = int(re.search(r"kLand3S = (\d+)", b).group(1))
    g["land_ticks"] = int(re.search(r"kConfirmTicks = (\d+)", b).group(1))
    return g


class Reference:
    """A profile's recording as its image carries it (build/policy/<profile>/obs/rise_ref.h)."""

    def __init__(self, profile, path=None):
        self.profile = profile
        path = path or policy_profile.files(profile)["rise_ref_h"]
        with open(path) as f:
            text = f.read()

        def number(name):
            return float(re.search(name + r" = ([-\d.e+]+)f?;", text).group(1))
        self.recording = re.search(r"\((\S+\.npz)\)", text).group(1)
        self.frames, self.prone_start = int(number("kRiseFrames")), int(number("kRiseProneStart"))
        self.stand_from = int(number("kRiseStandFrom"))
        body = re.search(r"kRiseGravity\[[^=]*= \{(.*?)\};", text, re.S).group(1)
        self.gravity = np.array([float(x) for x in re.findall(r"-?\d[\d.e+-]*", body)],
                                dtype=np.float32).reshape(-1, 3)
        if len(self.gravity) != self.frames:
            raise SystemExit(f"getup_flight: {path}: {len(self.gravity)} gravity rows, {self.frames} frames")
        try:
            self.labels = [str(x) for x in np.load(os.path.join(ROOT, self.recording))["label"]]
        except (OSError, KeyError):
            self.labels = []

    def label(self, k):
        return self.labels[k] if 0 <= k < len(self.labels) else f"frame {k}"


def getup_profiles():
    """The policy sets that play a recorded get-up."""
    out = []
    for p in policy_profile.list_profiles():
        run = policy_profile.read_manifest()[p][0]
        with open(os.path.join(policy_profile.run_inputs(run), "config.json")) as f:
            c = json.load(f)
        if float(c.get("rise_ref_residual") or 0.0) > 0.0:
            out.append(p)
    return out


def references(profiles=None):
    out = []
    for p in profiles or getup_profiles():
        path = policy_profile.files(p)["rise_ref_h"]
        if os.path.exists(path):
            out.append(Reference(p, path))
        else:
            print(f"getup_flight: no {p} in build/policy: a get-up of that image is not recognised (`make policy`)",
                  file=sys.stderr)
    if not out:
        raise SystemExit(f"getup_flight: no get-up recording is built: `make policy` in {ROOT}")
    return out


# -- finding the get-ups -------------------------------------------------------------------------------------------
def frame_of(p, ref):
    """This tick's frame from the phase it recorded; None once standing (phase 1), False if it is not a frame of ref."""
    x = p["ctrl"]["cmd"][PHASE_CMD]
    if x == 1.0:
        return None
    k = round(x * ref.frames)
    return k if 0 <= k < ref.frames and abs(x * ref.frames - k) < 0.01 else False


def armed_stretches(s, refs):
    """(get-ups, strangers), each [{ref, ticks (the driven ones), limp (the next tick without torque, or None)}] in
    time order; a stranger's ref is None.

    A get-up: armed ticks with torque whose phase runs along one profile's recording, one frame a tick. A phase that
    does not go on where it was, or a `bench` in between, starts the next stretch. A stretch that fits no recording
    (a walk, a hold, a get-up cut off after two ticks) is a stranger. The limp tick is the next of the same boot however
    late it comes, unless the robot said `bench` before it."""
    boots = {}
    for p in s.ticks:
        if p["source"] == F.SRC_CTRL:
            boots.setdefault(p["boot_id"], {})[p["tick"]] = p
    getups, strangers = [], []
    for boot, by_tick in boots.items():
        benched = np.array(sorted(e["t_boot_us"] for e in s.events if e["boot_id"] == boot
                                  and e["code"] == F.EV_MODE and e["text"] == "bench"), dtype=np.int64)

        def parted(a, b, benched=benched):
            return b["tick"] - a["tick"] > 1 and np.searchsorted(benched, a["t_boot_us"], "right") < np.searchsorted(
                benched, b["t_boot_us"], "right")
        group, limp_of = [], []
        prev = None
        for k in sorted(by_tick):
            p = by_tick[k]
            if not p["flags"] & F.TF_TORQUE:
                if group and limp_of[-1] is None and not parted(group[-1][-1], p):
                    limp_of[-1] = p
                prev = None
                continue
            if prev is None or parted(prev, p) or not _goes_on(prev, p, refs):
                group.append([])
                limp_of.append(None)
            group[-1].append(p)
            prev = p
        for g, limp in zip(group, limp_of, strict=True):
            fit = [r for r in refs if _fits(g, r)]
            if len(fit) == 1:
                getups.append(dict(ref=fit[0], ticks=g, limp=limp))
            else:
                strangers.append(dict(ref=None, ticks=g, limp=limp))
    for x in (getups, strangers):
        x.sort(key=lambda r: r["ticks"][0]["utc_us"])
    return getups, strangers


def find_getups(s, refs):
    """The get-ups of armed_stretches()"""
    return armed_stretches(s, refs)[0]


def unexplained(s, strangers, run=None):
    """What the robot did armed after `run` (None: in the whole record) that is no get-up this tool can read."""
    last = run["ticks"][-1]["utc_us"] if run else -1
    out = [f"armed with torque at {R._iso(g['ticks'][0]['utc_us'])} for {len(g['ticks'])} recorded ticks: "
           "not recognised as a get-up" for g in strangers if g["ticks"][0]["utc_us"] > last]
    ctrl = [p for p in s.ticks if p["source"] == F.SRC_CTRL]
    for e in s.events:                             # armed, and not one tick of it on record
        if e["code"] == F.EV_MODE and e["text"] == "run" and e["utc_us"] > last:
            end = min((b["utc_us"] for b in s.events if b["code"] == F.EV_MODE and b["text"] == "bench"
                       and b["utc_us"] > e["utc_us"]), default=math.inf)
            if not any(e["utc_us"] - 1_000_000 <= p["utc_us"] <= end and p["utc_us"] > last for p in ctrl):
                out.append(f"armed at {R._iso(e['utc_us'])}: no tick of it is on record")
    return out


def _goes_on(a, b, refs):
    d = b["tick"] - a["tick"]
    xa, xb = a["ctrl"]["cmd"][PHASE_CMD], b["ctrl"]["cmd"][PHASE_CMD]
    if xa == 1.0 or xb == 1.0:
        return xb == 1.0
    return any(frame_of(a, r) is not False and frame_of(b, r) is not False
               and frame_of(b, r) == min(frame_of(a, r) + d, r.frames - 1) for r in refs) or (d == 1 and xa == xb)


def _fits(ticks, ref):
    ks = [frame_of(p, ref) for p in ticks]
    return len(ks) > 2 and all(k is not False for k in ks) and len({k for k in ks if k is not None}) > 2


def refusals(s, limits):
    """The arms the robot refused because it did not lie flat: [{t_utc, off_flat_deg (None: no attitude)}]"""
    out = []
    ctrl = [p for p in s.ticks if p["source"] == F.SRC_CTRL]
    for e in s.events:
        if e["code"] == F.EV_FALL and e["text"].startswith("GET-UP refused"):
            near = [p for p in ctrl if p["boot_id"] == e["boot_id"] and 0 <= e["t_boot_us"] - p["t_boot_us"] < 1_000_000]
            off = None
            if near and near[-1]["flags"] & F.TF_IMU_VALID:
                off = math.degrees(math.acos(min(1.0, abs(float(gravity(np.array([near[-1]["quat"]]))[0, 0])))))
            out.append(dict(t_utc=R._iso(e["utc_us"]), off_flat_deg=off,
                            limit_deg=math.degrees(math.acos(limits["lying_gx"]))))
    return out


# -- the replay ------------------------------------------------------------------------------------------------------
def gravity(quat):
    """imu::projectedGravityFromQuaternion, float32, (n, 3)"""
    w, x, y, z = np.asarray(quat, dtype=np.float32).T
    two, one = np.float32(2), np.float32(1)
    return np.stack([two * (x * z - w * y), two * (y * z + w * x), one - two * (x * x + y * y)], axis=1)


def angle_deg(a, b):
    """getup.cpp angleDeg: degrees between two directions, 180 for a zero vector"""
    n = np.sqrt((a * a).sum(axis=1) * (b * b).sum(axis=1))
    with np.errstate(divide="ignore", invalid="ignore"):
        c = np.clip((a * b).sum(axis=1) / n, -1.0, 1.0)
        return np.where(n > 0, np.arccos(c) * np.float32(57.2957795), np.float32(180.0))


def longest(mask):
    """(samples, first sample) of the longest unbroken run of True"""
    best, at, run = 0, None, 0
    for i, m in enumerate(mask):
        run = run + 1 if m else 0
        if run > best:
            best, at = run, i - run + 1
    return best, at


def held(a, n):
    """the largest value `a` stays at or above for n samples in a row; None if it is shorter. NaN breaks a run; inf (a
    silent joint) is a value."""
    a = np.where(np.isnan(a), -np.inf, a)
    if len(a) < n:
        return None
    v = float(np.lib.stride_tricks.sliding_window_view(a, n).min(axis=1).max())
    return v if v > -np.inf else None


def grid(run):
    """The get-up on the firmware's tick count: arrays with one row per tick from the first driven one, the limp tick
    after the last included (the guard ran on it). A tick missing from the record repeats the one before."""
    ticks = run["ticks"] + ([run["limp"]] if run["limp"] else [])
    k0 = ticks[0]["tick"]
    n = ticks[-1]["tick"] - k0 + 1
    buses = sorted({j["bus"] for p in run["ticks"] for j in p["joints"] if j["flags"] & F.JF_DRIVEN})
    fitted = sorted({j["bus"] for p in run["ticks"] for j in p["joints"]})
    got = np.zeros(n, dtype=bool)
    src = [None] * n
    for p in ticks:
        got[p["tick"] - k0] = True
        src[p["tick"] - k0] = p
    for i in range(1, n):
        src[i] = src[i] or src[i - 1]
    at = {b: c for c, b in enumerate(fitted)}
    J = {f: np.zeros((n, len(fitted))) for f in ("pos", "goal", "current", "load", "speed", "voltage_dv", "status")}
    fl = np.zeros((n, len(fitted)), dtype=int)
    for i, p in enumerate(src):
        for j in p["joints"]:
            c = at[j["bus"]]
            fl[i, c] = j["flags"]
            for f in J:
                J[f][i, c] = j[f]
    goal_ok = (fl & F.JF_GOAL_VALID) != 0
    for i in range(1, n):                         # a goal stands until the next one is written
        J["goal"][i] = np.where(goal_ok[i], J["goal"][i], J["goal"][i - 1])
    return dict(n=n, got=got, src=src, buses=buses, fitted=fitted, flags=fl, ok=(fl & F.JF_FB_OK) != 0, **J,
                quat=np.array([p["quat"] for p in src], dtype=np.float32),
                imu=np.array([bool(p["flags"] & F.TF_IMU_VALID) for p in src]),
                driven=np.array([bool(p["flags"] & F.TF_TORQUE) for p in src]),
                work=np.array([p["work_us"] for p in src], dtype=float))


def replay(run, limits):
    """The get-up guard on the record: getup::Player's sense() and track(), tick by tick.

    Per tick: frame, off (deg, NaN where nothing was judged), err (deg, per policy joint), joints_off. And stood, trip
    (the tick, or None), rule, frames_agree (the recorded phase went where the player's would)."""
    ref, g = run["ref"], grid(run)
    n = g["n"]
    cols = [g["fitted"].index(b) for b in g["buses"]]
    grav = gravity(g["quat"])
    frame = np.zeros(n, dtype=int)
    agree = True
    k = frame_of(run["ticks"][0], ref)
    frame[0] = k = ref.frames - 1 if k is None else k
    phase_stood = None
    for i in range(1, n):
        k = min(k + 1, ref.frames - 1)
        if g["got"][i] and g["driven"][i]:
            rec = frame_of(g["src"][i], ref)
            if rec is None:
                phase_stood = i if phase_stood is None else phase_stood
            else:
                agree, k = agree and rec == k, rec
        frame[i] = k
    off_all = angle_deg(grav, ref.gravity[frame])
    off = np.full(n, np.nan)
    err = np.full((n, len(cols)), np.nan)
    njoints = np.full(n, -1)
    mute = np.zeros((n, len(cols)), dtype=bool)
    up_ticks = off_ms = late_ms = joints_ms = 0
    silent = np.zeros(len(cols))
    stood = trip = rule = None
    for i in range(1, n):
        late = frame[i] >= ref.frames - 1
        late_ms += TICK_MS if late else 0
        if g["imu"][i] and np.isfinite(g["quat"][i]).all():
            up_ticks = up_ticks + 1 if frame[i] >= ref.stand_from and grav[i, 2] > limits["stand_up_z"] else 0
            if up_ticks >= limits["stand_ticks"]:
                stood = i
                break
            off[i] = off_all[i]
            off_ms = off_ms + TICK_MS if off[i] > limits["off_deg"] else 0
            if off_ms >= limits["off_ms"]:
                trip, rule = i, "off_reference"
        else:
            up_ticks = off_ms = 0
        if trip is None and late and late_ms >= limits["late_ms"]:
            trip, rule = i, "not_up"
        # the joints are judged only while the attitude has not ended it, but their errors are worth reporting
        err[i] = np.abs(g["goal"][i - 1, cols] - g["pos"][i, cols]) * STEP_DEG
        silent = np.where(g["ok"][i, cols], 0, silent + TICK_MS)
        mute[i] = silent >= limits["silent_ms"]
        njoints[i] = int(((err[i] > limits["joint_deg"]) | mute[i]).sum())
        if trip is None:
            joints_ms = joints_ms + TICK_MS if njoints[i] >= limits["joints"] else 0
            if joints_ms >= limits["joints_ms"]:
                trip, rule = i, "not_following"
        if trip is not None:
            break
    return dict(grid=g, frame=frame, off=off, err=err, mute=mute, joints_off=njoints, stood=stood, trip=trip, rule=rule,
                frames_agree=agree, phase_stood=phase_stood)


# -- what the robot said about it -------------------------------------------------------------------------------------
def robot_said(s, run, next_start_us):
    """The events from this get-up's first tick to the next one's (or 3 s after its end)."""
    t0 = run["ticks"][0]["t_boot_us"]
    end = (run["limp"] or run["ticks"][-1])["t_boot_us"] + 3_000_000
    end = min(end, next_start_us) if next_start_us else end
    ev = [e for e in s.events if e["boot_id"] == run["ticks"][0]["boot_id"] and t0 <= e["t_boot_us"] < end]
    notes = [e["text"] for e in ev if e["code"] == F.EV_FALL and e["text"].startswith("GET-UP")]
    rule = next((r for r, name in RULES.items() for x in notes if name in x), None)
    # one disarm is two "bench" events (requested, then the bus handed back); a `home` may already stand in the second
    bench = next((e for e in ev if e["code"] == F.EV_MODE and e["text"] == "bench"), None)
    return dict(any=bool(ev), notes=notes, rule=rule, stood=any("GET-UP: standing" in x for x in notes),
                unknown=[x for x in notes if "GET-UP: standing" not in x and not any(n in x for n in RULES.values())],
                flail=[e["text"] for e in ev if e["code"] == F.EV_FLAIL],
                stop=[e["text"] for e in ev if e["code"] == F.EV_STOP],
                fell=[e["text"] for e in ev if e["code"] == F.EV_FALL and e["b"] == 1],
                rail=[e["text"] for e in ev if e["code"] == F.EV_RAIL
                      and (e["b"] != 0 or not e["text"].startswith(RAIL_FINE))],
                bench=None if bench is None else bench["b"],
                bench_ticks=None if bench is None else
                (bench["t_boot_us"] - (run["limp"] or run["ticks"][-1])["t_boot_us"]) / (TICK_MS * 1000))


def ending(run, rp, said):
    """(key, sentence): what ended the get-up"""
    limp, stood = run["limp"], rp["stood"] is not None or said["stood"]
    when = "after it stood" if stood else "before it stood"
    silent = next((x for x in said["fell"] if x.startswith("IMU LOST")), None)
    if silent:                          # first: every rule after this judged an attitude that had stopped
        return "imu", f"the IMU stopped answering, {when}: {silent}"
    rule = rp["rule"] or said["rule"]
    if rule:
        return "guard", f"the get-up guard stopped it: {RULES[rule]}"
    if said["stop"]:
        return "operator", f"an operator stop, {when}: {said['stop'][0]}"
    if said["flail"]:
        return "flail", f"the flail guard, {when}: {said['flail'][0]}"
    if said["rail"]:
        return "rail", f"the servo rail, {when}: {said['rail'][0]}"
    if said["fell"]:
        return "fell", f"it fell {when}: {said['fell'][0]}"
    if limp:
        st = limp["link_state"]
        if st == LINK_FALLEN:
            return "fell", f"it fell {when} (the fall guard, 45 deg from upright for 200 ms)"
        if st in (LINK_LAND, LINK_SAFE):
            return "pack", f"the pack guard cut the torque, {when}"
        if st in (LINK_RELAX, LINK_ESTOP):
            return "link", f"the link said {LINK_STATES[st]}, {when}"
        return "limp", f"the torque went off, {when}; the record does not say why"
    if said["bench"] == ACCEPTED:
        return "bench", f"`bench` (or a disarm), {when}"
    if said["bench"] is not None:
        why = ARM_RESULTS.get(said["bench"], "unknown to this tool")
        return "disarmed", f"the robot disarmed itself, {when}; its reason (arm result {said['bench']}): {why}"
    return "open", f"the record stops with the robot still armed, {when}: how it ended is not known"


# -- the figures -----------------------------------------------------------------------------------------------------
def torso(rp, run, limits):
    off, ref = rp["off"], run["ref"]
    if not np.isfinite(off).any():
        return None
    k = int(np.nanargmax(off))
    n, at = longest(off > limits["off_deg"])
    return dict(max_deg=float(off[k]), max_s=k * TICK_MS / 1000, max_label=ref.label(int(rp["frame"][k])),
                limit_deg=limits["off_deg"], over_s=n * TICK_MS / 1000,
                over_at_s=None if at is None else at * TICK_MS / 1000, trip_s=limits["off_ms"] / 1000,
                margin_s=(limits["off_ms"] - n * TICK_MS) / 1000,
                level_deg=held(off, int(limits["off_ms"] // TICK_MS)),
                judged=int(np.isfinite(off).sum()), no_attitude=int((~rp["grid"]["imu"][1:]).sum()))


def joints(rp, limits):
    err, g, need = rp["err"], rp["grid"], int(limits["joints"])
    seen = np.isfinite(err).all(axis=1)
    if not seen.any() or err.shape[1] < need:
        return None
    far = np.where(rp["mute"], np.inf, np.where(np.isfinite(err), err, -1.0))      # silent: as far off as can be
    level = held(np.where(seen, np.sort(far, axis=1)[:, -need], np.nan), int(limits["joints_ms"] // TICK_MS))
    n, at = longest(rp["joints_off"] >= need)
    names = [F.BUS_JOINT_NAMES[b] for b in g["buses"]]
    worst = []
    for c in np.argsort(-np.nanmax(err, axis=0)):
        k = int(np.nanargmax(err[:, c]))
        worst.append(dict(joint=names[c], max_deg=float(err[k, c]), max_s=k * TICK_MS / 1000,
                          over_s=longest(err[:, c] > limits["joint_deg"])[0] * TICK_MS / 1000))
    cols = [g["fitted"].index(b) for b in g["buses"]]
    judged = np.flatnonzero(rp["joints_off"] >= 0)
    k = int(np.argmax(rp["joints_off"]))
    silent = []                                    # every fitted servo, over the stand too
    for c, b in enumerate(g["fitted"]):
        n_mute, first = longest(~g["ok"][:, c] & g["driven"])
        if n_mute * TICK_MS >= limits["silent_ms"]:
            silent.append(dict(joint=F.BUS_JOINT_NAMES[b], s=n_mute * TICK_MS / 1000, at_s=first * TICK_MS / 1000))
    return dict(silent=silent, level_silent=level == np.inf,
                limit_deg=limits["joint_deg"], limit_joints=need, trip_s=limits["joints_ms"] / 1000,
                most_off=int(rp["joints_off"][k]), most_off_s=k * TICK_MS / 1000, over_s=n * TICK_MS / 1000,
                over_at_s=None if at is None else at * TICK_MS / 1000,
                margin_s=(limits["joints_ms"] - n * TICK_MS) / 1000,
                level_deg=None if level == np.inf else level, worst=worst,
                unanswered=int((~g["ok"][np.ix_(judged, cols)]).sum()), replies=len(judged) * len(cols))


def tick_time(s, run, rp):
    """Late ticks and the worst tick. late / worst are the robot's own (HELLO), None where the record lacks them."""
    g = rp["grid"]
    w = np.where(g["got"] & g["driven"], g["work"], 0.0)
    out = dict(work_max_us=int(w.max()) if w.any() else None, work_over_limit=int((w > TICK_LIMIT_US).sum()),
               released=int((w > RELEASE_US).sum()), late=None, worst_us=None, worst_is_bound=False, read_max_us=None)
    reads = [p["fb_read_us"] for p in run["ticks"] if p["flags"] & F.TF_FB_READ]
    out["read_max_us"] = max(reads) if reads else None
    t0, t1 = run["ticks"][0]["t_boot_us"], (run["limp"] or run["ticks"][-1])["t_boot_us"]
    h = sorted((x for x in s.hellos if x["boot_id"] == run["ticks"][0]["boot_id"]), key=lambda x: x["t_boot_us"])
    before = [x for x in h if x["t_boot_us"] <= t0]
    after = [x for x in h if x["t_boot_us"] >= t1]
    if after:
        out["worst_us"] = after[0]["ctrl_worst_us"]
        if before:
            out["late"] = after[0]["ctrl_late"] - before[-1]["ctrl_late"]
            # unchanged: the worst since boot is older than this get-up, which was no worse
            out["worst_is_bound"] = after[0]["ctrl_worst_us"] == before[-1]["ctrl_worst_us"]
    return out


def model_amps(names, load, speed, volts):
    """{"lower", "upper"}: each servo's current (A, idle included) by the two models of sim/current_budget.py, from
    its own registers: experiments/supply-r/supply_r.py currents(). The duty in the speed's sign is -load."""
    sys.path[:0] = [p for p in (ROOT, SIM, os.path.join(SIM, "mjx")) if p not in sys.path]
    os.environ.setdefault("MUJOCO_GL", "disabled")
    import current_budget as CB
    import sts_servo_model as SM
    import walker_env as W
    typ = [W.SERVO_TYPES[CB.servo_type(n)] for n in names]
    v = np.asarray(volts, dtype=float)
    stall = SM.STALL_NM_12V * np.array([t[0] for t in typ]) * v / 12.0
    w0 = W._STS_NOLOAD_12V * np.array([t[1] for t in typ]) * v / 12.0
    w = np.asarray(speed) * math.radians(STEP_DEG)
    tau = stall * (np.clip(-np.asarray(load) / 1000.0, -1.0, 1.0) - w / w0)
    cap = np.array([CB.SERVO_ELEC[CB.servo_type(n)][0] for n in names]) * v / 12.0
    return dict(lower=np.minimum(CB.servo_amps(names, tau, w, w0, v, "bridge"), cap),
                upper=CB.servo_amps(names, tau, w, w0, v, "motor"))


def idle_amps(n):
    sys.path[:0] = [p for p in (ROOT, SIM) if p not in sys.path]
    import sts_servo_model as SM
    return n * SM.I_IDLE


def window(a, n):
    """the largest mean over n samples in a row, none of them NaN; None if there is no such window"""
    if len(a) < n:
        return None
    m = np.lib.stride_tricks.sliding_window_view(a, n).mean(axis=1)
    return float(np.nanmax(m)) if np.isfinite(m).any() else None


def power(run, rp):
    """Bus current and servo voltage over every driven tick, the stand included."""
    g = rp["grid"]
    names = [F.BUS_JOINT_NAMES[b] for b in g["fitted"]]
    use = g["got"] & g["driven"]
    full = use & g["ok"].all(axis=1)               # a sum needs every servo's answer
    out = dict(servos=len(names), ticks=int(use.sum()), full_ticks=int(full.sum()), current=None, voltage=None,
               faults=sorted({names[c] for c in np.flatnonzero(((g["status"] != 0) & g["ok"] & use[:, None]).any(axis=0))}))
    amps = np.abs(g["current"]) * REG69_A
    ever = (g["current"] != 0)[use].any(axis=0)
    worked = (np.abs(g["load"])[use] >= WORKING_LOAD).any(axis=0)
    if full.any() and ever.any():
        bus = np.where(full, amps.sum(axis=1), np.nan)
        k = int(np.nanargmax(bus))
        idle = idle_amps(len(names))
        top = sorted(zip(amps[k], names), reverse=True)[:4]
        fig = {"peak": float(bus[k]), "100 ms": window(bus, 5), "1 s": window(bus, 50)}
        c = dict(figures=fig, idle=idle, peak_s=k * TICK_MS / 1000, peak_label=run["ref"].label(int(rp["frame"][k])),
                 mean=float(np.nanmean(bus)), top=[(n, float(a)) for a, n in top],
                 silent=[n for n, e, w in zip(names, ever, worked) if w and not e], simulated=None, same_ticks=None)
        if rp["stood"] is not None:                # a get-up cut short has not been through the press
            sim = SIM_AMPS.get(run["ref"].profile, {}).get(rp["start"])
            if sim:
                pos = {f: (v + idle - sim[f][0]) / (sim[f][1] - sim[f][0]) for f, v in fig.items() if v is not None}
                c["simulated"] = dict(table=sim, place={f: float(x) for f, x in pos.items()},
                                      mean=float(np.mean(list(pos.values()))))
        if (g["load"][full] != 0).any() and (g["voltage_dv"][full] != 0).all():
            m = model_amps(names, g["load"][full], g["speed"][full], g["voltage_dv"][full] / 10.0)
            lo, up = m["lower"].sum(axis=1), m["upper"].sum(axis=1)
            busy = lo > MODEL_MIN_A
            if busy.sum() >= 50:
                have = bus[full][busy].sum() + idle * busy.sum()
                c["same_ticks"] = dict(ticks=int(busy.sum()), of_lower=float(have / lo[busy].sum()),
                                       of_upper=float(have / up[busy].sum()),
                                       place=float((have - lo[busy].sum()) / (up[busy].sum() - lo[busy].sum())))
        out["current"] = c
    return out


def voltage(rp, limits):
    """Register 62. What the pack guard takes from the servos is the first one that answers, in bus order."""
    g = rp["grid"]
    use = g["got"] & g["driven"]
    v = np.where(g["ok"] & (g["voltage_dv"] > 0), g["voltage_dv"], np.nan)
    v[~use] = np.nan
    if not np.isfinite(v).any():
        return None
    first = np.array([next((x for x in row if np.isfinite(x)), np.nan) for row in v])
    k = np.unravel_index(int(np.nanargmin(v)), v.shape)
    n = longest(first <= limits["land_dv"])[0]
    return dict(start=float(np.nanmedian(first[:25]) / 10), guard_min=float(np.nanmin(first) / 10),
                guard_min_s=int(np.nanargmin(first)) * TICK_MS / 1000, land=limits["land_dv"] / 10,
                margin=float(np.nanmin(first) - limits["land_dv"]) / 10, at_line_s=n * TICK_MS / 1000,
                trip_s=limits["land_ticks"] * TICK_MS / 1000, lowest=float(v[k] / 10),
                lowest_joint=F.BUS_JOINT_NAMES[g["fitted"][k[1]]], lowest_s=int(k[0]) * TICK_MS / 1000)


def by_motion(run, rp, pw):
    """One row per motion of the recording: when, the largest angle, the largest 4th joint error, the peak current."""
    ref, g = run["ref"], rp["grid"]
    bus = np.where(g["got"] & g["driven"] & g["ok"].all(axis=1), np.abs(g["current"]).sum(axis=1) * REG69_A, np.nan)
    end = rp["stood"] if rp["stood"] is not None else g["n"] - 1
    rows = []
    for i in range(end + 1):
        lab = ref.label(int(rp["frame"][i]))
        if not ref.labels:
            lab = f"{i // 250 * 5} s"
        if not rows or rows[-1]["label"] != lab:
            rows.append(dict(label=lab, first=i))
        rows[-1]["last"] = i
    for r in rows:
        s = slice(r["first"], r["last"] + 1)

        def top(a, s=s):
            a = a[s]
            return float(np.nanmax(a)) if np.isfinite(a).any() else None
        fourth = np.sort(np.nan_to_num(rp["err"], nan=-1.0), axis=1)[:, -4] if rp["err"].shape[1] >= 4 else rp["off"]
        r.update(from_s=r.pop("first") * TICK_MS / 1000, to_s=r.pop("last") * TICK_MS / 1000, torso_deg=top(rp["off"]),
                 fourth_joint_deg=top(np.where(fourth >= 0, fourth, np.nan)),
                 bus_a=top(bus) if pw["current"] else None)
    return rows


# -- the report -----------------------------------------------------------------------------------------------------
def analyse(s, run, limits, next_start_us=None):
    """The whole report of one get-up, as a dict (what --json writes)."""
    rp = replay(run, limits)
    g, ref = rp["grid"], run["ref"]
    rp["start"] = "front" if gravity(g["quat"][:1])[0, 0] < 0 else "back"
    said = robot_said(s, run, next_start_us)
    key, text = ending(run, rp, said)
    holes, _ = longest(~g["got"])
    pw = power(run, rp)
    pw["voltage"] = voltage(rp, limits)
    hello = [h for h in s.hellos if h["boot_id"] == run["ticks"][0]["boot_id"]]
    first = frame_of(run["ticks"][0], ref)
    rep = dict(file=s.path, start_utc=R._iso(run["ticks"][0]["utc_us"]), firmware=hello[-1]["fw"] if hello else None,
               profile=ref.profile, run=policy_profile.read_manifest()[ref.profile][0], recording=ref.recording,
               start=rp["start"], seconds=g["n"] * TICK_MS / 1000,
               lost_ticks=int((~g["got"]).sum()), longest_hole=holes, ticks=g["n"], end_gap_ticks=said["bench_ticks"],
               batt=max(p["ctrl"]["batt"] for p in g["src"]),
               links=sorted({LINK_STATES[p["link_state"]] if p["link_state"] < len(LINK_STATES) else
                             f"state {p['link_state']}" for p in run["ticks"] if p["link_state"] not in LINK_FINE}),
               imu_age_us=max((p["imu_age_us"] for p in run["ticks"] if p["flags"] & F.TF_IMU_VALID), default=None),
               said={k: said[k] for k in ("fell", "stop", "flail", "rail", "unknown", "bench")},
               starts_late=first not in (0, ref.prone_start),
               stood_s=None if rp["stood"] is None else rp["stood"] * TICK_MS / 1000,
               end=dict(how=key, text=text, rule=rp["rule"] or said["rule"],
                        at_s=(rp["trip"] if rp["trip"] is not None else g["n"] - 1) * TICK_MS / 1000,
                        label=ref.label(int(rp["frame"][-1]))),
               robot_said=said["notes"] + said["flail"] + said["stop"] + said["fell"] + said["rail"],
               torso=torso(rp, run, limits), joints=joints(rp, limits), time=tick_time(s, run, rp), power=pw,
               by_motion=by_motion(run, rp, pw))
    rep["disagree"] = disagreements(rp, said, key)
    rep["not_clean"], rep["missing"] = verdict(rep)
    return rep, rp


def disagreements(rp, said, key):
    """Where the replay and the robot differ. Each means the figures here are not the guard's: do not use them."""
    out = []
    if not rp["frames_agree"]:
        out.append("the recorded phase does not run along the recording one frame a tick")
    if said["rule"] != rp["rule"] and (said["any"] or rp["rule"]):
        if said["rule"] or said["any"]:
            out.append(f"the robot said {RULES.get(said['rule'], 'nothing of a guard stop')}, the replay says "
                       f"{RULES.get(rp['rule'], 'no stop')}")
    if (rp["phase_stood"] is None) != (rp["stood"] is None) or (
            rp["stood"] is not None and abs(rp["phase_stood"] - rp["stood"]) > int((~rp["grid"]["got"]).sum())):
        def at(i):
            return "never" if i is None else f"at {i * TICK_MS / 1000:.2f} s"
        out.append(f"the robot counted itself standing {at(rp['phase_stood'])}, the replay {at(rp['stood'])}")
    return out


def verdict(rep):
    """(why it is not clean, what the record could not say). Clean: everything it needs was seen and was good; what is
    unknown or unexplained is not clean (docs/flight-recorder.md, "After a get-up")."""
    bad, missing = [], []
    t, j, c, pw = rep["torso"], rep["joints"], rep["time"], rep["power"]
    bad += [f"the replay and the robot disagree: {d}" for d in rep["disagree"]]
    if rep["stood_s"] is None:
        bad.append("it did not stand")
    if rep["end"]["how"] != "bench":
        bad.append(rep["end"]["text"])
    said = rep["said"]
    for what in ("stop", "flail", "rail", "fell", "unknown"):     # whatever the end was put down to
        bad += [f"the robot said: {x}" for x in said[what] if x not in rep["end"]["text"]]
    if said["bench"] is not None and said["bench"] != ACCEPTED and rep["end"]["how"] != "disarmed":
        bad.append(f"the robot's reason to disarm (arm result {said['bench']}): "
                   f"{ARM_RESULTS.get(said['bench'], 'unknown to this tool')}")
    if rep["starts_late"]:
        bad.append("the record does not hold the start of the get-up")
    if rep["longest_hole"] > HOLE_TICKS:
        bad.append(f"{rep['longest_hole'] * TICK_MS} ms of the record are missing in one piece")
    if rep["lost_ticks"] > LOST_SHARE * rep["ticks"]:
        bad.append(f"{100 * rep['lost_ticks'] / rep['ticks']:.1f} % of the ticks are missing (at most {LOST_SHARE:.0%})")
    if rep["end_gap_ticks"] is not None and rep["end_gap_ticks"] > HOLE_TICKS:
        bad.append(f"the last {rep['end_gap_ticks'] * TICK_MS:.0f} ms before the disarm are missing")
    if rep["imu_age_us"] is not None and rep["imu_age_us"] > IMU_OLD_US:
        bad.append(f"the attitude was up to {rep['imu_age_us'] / 1000:.0f} ms old (at most {IMU_OLD_US // 1000}): "
                   "the IMU stopped, and the torso's angle is not known from there on")
    if rep["batt"]:
        bad.append("the pack guard had tripped")
    if rep["links"]:
        bad.append("the link state was " + ", ".join(rep["links"]) + " while it was driven")
    if t is None:
        bad.append("no attitude in the record: the torso's angle is not known")
    else:
        sim = SIM_ANGLE.get(rep["profile"], {}).get(rep["start"])
        if sim is not None and t["max_deg"] > sim:
            bad.append(f"the torso was {t['max_deg']:.1f} deg from the recording; the most in simulation was {sim:g}")
        if t["no_attitude"]:
            bad.append(f"no attitude in {t['no_attitude']} ticks")
        if t["over_s"] > NEAR_TRIP_S:
            bad.append(f"the torso was over {t['limit_deg']:g} deg from the recording for {t['over_s']:.2f} s: "
                       f"the guard trips at {t['trip_s']:g} s")
    if j is not None:
        bad += [f"{x['joint']} did not answer for {x['s']:.2f} s, from {x['at_s']:.2f} s" for x in j["silent"]]
        if j["over_s"] > NEAR_TRIP_S:
            bad.append(f"{j['limit_joints']} or more joints were over {j['limit_deg']:g} deg off or silent for "
                       f"{j['over_s']:.2f} s: the guard trips at {j['trip_s']:g} s")
    if j is None:
        bad.append("no joint goals or positions in the record: the joint rule is not known")
    elif j["level_silent"]:
        bad.append(f"{j['limit_joints']} joints were silent for 1 s")
    elif j["level_deg"] is not None and j["level_deg"] >= JOINT_STOP_DEG:
        bad.append(f"4 joints were {j['level_deg']:.1f} deg off their goals for 1 s: find out why at {JOINT_STOP_DEG:g}")
    elif j["level_deg"] is not None and j["level_deg"] >= JOINT_CLEAN_DEG:
        bad.append(f"4 joints were {j['level_deg']:.1f} deg off their goals for 1 s; "
                   f"a clean get-up stays under {JOINT_CLEAN_DEG:g}")
    late = max(c["late"] or 0, c["work_over_limit"])
    if late:
        bad.append(f"{late} late ticks")
    elif c["worst_us"] is not None and c["worst_us"] >= TICK_LIMIT_US and not c["worst_is_bound"]:
        bad.append(f"the worst tick took {c['worst_us'] / 1000:.1f} ms")
    if c["late"] is None:
        bad.append("the robot's count of late ticks is missing (no HELLO before and after it): read `stat`")
    if pw["faults"]:
        bad.append("servo fault flags: " + ", ".join(pw["faults"]))
    v = pw["voltage"]
    if v is None:
        missing.append("servo voltage: every reading is 0 or absent")
    elif v["margin"] <= 0:
        bad.append(f"the servo voltage was at the pack guard's {v['land']:.1f} V for {v['at_line_s']:.2f} s "
                   f"(it trips at {v['trip_s']:.1f} s)")
    if pw["current"] is None:
        missing.append("bus current: register 69 reads 0 or is absent in every tick")
    elif pw["current"]["silent"]:
        missing.append("current of " + ", ".join(pw["current"]["silent"])
                       + ": register 69 stayed 0 though the servo worked, so the sum is too low")
    return bad, missing


def near(x):
    """where a figure lies between the models, in words"""
    if x < -0.5:
        return "below both models"
    if x > 1.5:
        return "above both models"
    return "nearer the lower model" if x < 0.5 else "nearer the upper model"


def num(x, unit, fmt=".1f"):
    return "missing" if x is None else f"{x:{fmt}} {unit}"


def show(rep, limits):
    t, j, c, pw, v = rep["torso"], rep["joints"], rep["time"], rep["power"], rep["power"]["voltage"]
    L = [f"get-up {rep['start_utc']}  {os.path.basename(rep['file'])}",
         f"  {rep['profile']} ({rep['run']}), from the {rep['start']}, {rep['seconds']:.1f} s on record; "
         f"firmware {rep['firmware'] or 'missing (no HELLO)'}",
         "  ticks: every one recorded" if not rep["lost_ticks"] else
         f"  ticks: {rep['lost_ticks']} missing, longest hole {rep['longest_hole'] * TICK_MS} ms; "
         "each given the tick before it", ""]
    L.append(f"RESULT   {'stood at %.2f s' % rep['stood_s'] if rep['stood_s'] is not None else 'did not stand'}. "
             f"Ended at {rep['end']['at_s']:.2f} s: {rep['end']['text']}"
             + (f", in \"{rep['end']['label']}\"" if rep["stood_s"] is None else ""))
    L += [f"         the robot said: {x}" for x in rep["robot_said"]] or ["         the robot said: no event on record"]
    L += [f"         DISAGREES: {x}" for x in rep["disagree"]]
    if t is None:
        L.append("TORSO    missing: no valid attitude")
    else:
        over = "never above 45 deg" if not t["over_s"] else (
            f"longest above {t['limit_deg']:g} deg {t['over_s']:.2f} s (from {t['over_at_s']:.2f} s)")
        sim = SIM_ANGLE.get(rep["profile"], {}).get(rep["start"])
        L.append(f"TORSO    largest angle from the recording {t['max_deg']:.1f} deg at {t['max_s']:.2f} s, in "
                 f"\"{t['max_label']}\"" + (f" (simulation: at most {sim:g})" if sim else ""))
        L.append(f"         {over}; the guard trips at {t['trip_s']:g} s: margin {t['margin_s']:.2f} s. "
                 f"Kept for 1 s: {num(t['level_deg'], 'deg')}")
        if t["no_attitude"]:
            L.append(f"         no attitude in {t['no_attitude']} ticks: the guard judged nothing there")
        if rep["imu_age_us"] is not None and rep["imu_age_us"] > IMU_OLD_US:
            L.append(f"         THE IMU STOPPED: its sample was up to {rep['imu_age_us'] / 1000:.0f} ms old")
    if j is None:
        L.append("JOINTS   missing: no goals or positions")
    else:
        L.append(f"JOINTS   at most {j['most_off']} of {len(j['worst'])} over {j['limit_deg']:g} deg at once"
                 + (f" (at {j['most_off_s']:.2f} s)" if j["most_off"] else "")
                 + f"; {j['limit_joints']} or more for {j['over_s']:.2f} s: margin {j['margin_s']:.2f} s to the trip at "
                 f"{j['trip_s']:g} s")
        L.append(f"         the {j['limit_joints']}th worst joint, kept for 1 s: "
                 f"{'silent' if j['level_silent'] else num(j['level_deg'], 'deg')} "
                 f"(clean under {JOINT_CLEAN_DEG:g}, the guard at {j['limit_deg']:g})")
        L.append("         worst: " + ", ".join(f"{w['joint']} {w['max_deg']:.1f} at {w['max_s']:.1f} s"
                                                for w in j["worst"][:5]))
        if j["unanswered"]:
            L.append(f"         {j['unanswered']} of {j['replies']} replies missing (judged on the last reading)")
    late = "missing (no HELLO before and after)" if c["late"] is None else str(c["late"])
    worst = "missing (no HELLO after)" if c["worst_us"] is None else (
        f"{'no worse than ' if c['worst_is_bound'] else ''}{c['worst_us'] / 1000:.1f} ms")
    L.append(f"TIME     late ticks {late}; worst tick {worst}. Per tick, without the recorder's push: at most "
             f"{num(c['work_max_us'] and c['work_max_us'] / 1000, 'ms')}, {c['work_over_limit']} over 20 ms; "
             f"bus read at most {num(c['read_max_us'] and c['read_max_us'] / 1000, 'ms')}")
    if c["released"]:
        L.append(f"         {c['released']} ticks over 40 ms: the torque dropped for a tick each time")
    a = pw["current"]
    if a is None:
        L.append("CURRENT  missing: register 69 reads 0 or is absent in every tick")
    else:
        f = a["figures"]
        L.append(f"CURRENT  sum of {pw['servos']} servos: peak {f['peak']:.1f} A at {a['peak_s']:.2f} s in "
                 f"\"{a['peak_label']}\", 100 ms {num(f['100 ms'], 'A')}, 1 s {num(f['1 s'], 'A')}, "
                 f"mean {a['mean']:.1f} A; {pw['full_ticks']} of {pw['ticks']} ticks")
        L.append("         at the peak: " + ", ".join(f"{n} {x:.1f}" for n, x in a["top"]))
        if a["simulated"]:
            m = a["simulated"]
            L.append(f"         against the simulated get-up (with {a['idle']:.2f} A idle added; lower / upper): " + ", ".join(
                f"{k} {f[k] + a['idle']:.1f} ({lo:g} / {up:g})" for k, (lo, up) in m["table"].items() if f[k] is not None)
                + f": {near(m['mean'])} ({m['mean']:.2f}; 0 lower, 1 upper)")
        else:
            L.append("         against the simulated get-up: not compared, it did not run to the stand")
        if a["same_ticks"]:
            m = a["same_ticks"]
            L.append(f"         against the models on its own duty, {m['ticks']} busy ticks: {m['of_lower']:.2f} x the lower, "
                     f"{m['of_upper']:.2f} x the upper: {near(m['place'])} ({m['place']:.2f})")
        else:
            L.append("         against the models on its own duty: missing (no load or voltage, or too few busy ticks)")
    if v is None:
        L.append("VOLTAGE  missing: register 62 reads 0 or is absent in every tick")
    else:
        L.append(f"VOLTAGE  what the pack guard takes from the servos: {v['start']:.1f} V at the start, lowest "
                 f"{v['guard_min']:.1f} V at {v['guard_min_s']:.2f} s; margin {v['margin']:.1f} V to {v['land']:.1f} V "
                 f"(at it for {v['at_line_s']:.2f} s; trips at {v['trip_s']:.1f} s)")
        L.append(f"         lowest servo {v['lowest_joint']} {v['lowest']:.1f} V at {v['lowest_s']:.2f} s. "
                 "Not on record: the INA219, which the guard also takes")
    if pw["faults"]:
        L.append("FAULTS   servo fault flags: " + ", ".join(pw["faults"]))
    L += ["", "  motion                     from    to s   torso   4th joint   bus peak"]
    for r in rep["by_motion"]:
        L.append(f"  {r['label']:<24} {r['from_s']:6.1f}  {r['to_s']:6.1f}  {num(r['torso_deg'], 'deg'):>9} "
                 f"{num(r['fourth_joint_deg'], 'deg'):>9}  {num(r['bus_a'], 'A'):>8}")
    L.append("")
    L += [f"MISSING  {m}" for m in rep["missing"]]
    if rep["not_clean"]:
        L.append("NOT CLEAN. Before the next get-up, settle:")
        L += [f"  - {b}" for b in rep["not_clean"]]
    else:
        L.append("CLEAN. Nothing in the record speaks against the next get-up. Look at the film and the robot first.")
    return "\n".join(L)


def write_ticks(rp, path):
    g = rp["grid"]
    names = [F.BUS_JOINT_NAMES[b] for b in g["buses"]]
    nan = float("nan")
    rows = []
    for i in range(g["n"]):
        v = g["voltage_dv"][i][g["ok"][i] & (g["voltage_dv"][i] > 0)]
        rows.append(dict(t_s=i * TICK_MS / 1000, recorded=int(g["got"][i]), frame=int(rp["frame"][i]),
                         torso_deg=rp["off"][i], joints_off=rp["joints_off"][i] if rp["joints_off"][i] >= 0 else nan,
                         bus_reg69_a=np.abs(g["current"][i]).sum() * REG69_A if g["ok"][i].all() else nan,
                         servo_v_min=v.min() / 10 if len(v) else nan, work_us=g["work"][i] if g["got"][i] else nan,
                         **{f"{n}.err_deg": e for n, e in zip(names, rp["err"][i])}))
    R.write_csv(rows, path)


def read(path):
    """(the session, None) or (None, why it cannot be read)"""
    try:
        return R.load(path), None
    except (ValueError, KeyError, struct.error, OSError) as e:        # a header not written yet is a ValueError too
        return None, str(e) or type(e).__name__


def age(path):
    s = max(0.0, time.time() - os.path.getmtime(path))
    return f"{s:.0f} s" if s < 120 else f"{s / 60:.0f} min" if s < 7200 else f"{s / 3600:.1f} h"


def latest(path, refs):
    """(session or None, get-ups, strangers, notes, doubts): the newest .frec below `path` that holds a get-up.

    The collector opens a file at the robot's next packet, so after `rotate` the newest one holds a benched robot, or
    nothing yet (the packets are still in the collector's buffer). notes say what was passed over; a doubt is a newer
    file that may hold a get-up: it was armed, or has content that cannot be read."""
    files = sorted(glob.glob(os.path.join(path, "**", "*.frec"), recursive=True), key=os.path.getmtime, reverse=True)
    notes, doubts = [], []
    for p in files[:LOOK_BACK]:
        s, why = read(p)
        if s is None:
            notes.append(f"passed over {p} ({age(p)} old): not readable ({why})")
            if os.path.getsize(p):
                doubts.append(f"the newer file {p} cannot be read: `rotate`, or look at it")
            continue
        runs, strangers = armed_stretches(s, refs)
        if runs:
            return s, runs, strangers, notes, doubts
        notes.append(f"passed over {p} ({age(p)} old): no get-up in it")
        doubts += [f"the newer file {p}: {x}" for x in unexplained(s, strangers)]
    if len(files) > LOOK_BACK:
        notes.append(f"looked at the newest {LOOK_BACK} of {len(files)} files only")
    return None, [], [], notes or [f"no .frec under {path}"], doubts


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                epilog="Exit status: 0 clean, 1 not clean, 2 no get-up in the record.")
    p.add_argument("session", nargs="?", help="a .frec, or a directory: its newest with a get-up (default: hw_sessions/)")
    p.add_argument("--run", type=int, default=-1, help="which get-up of the file, from 1 (default: the last)")
    p.add_argument("--list", action="store_true", help="one line per get-up in the file")
    p.add_argument("--json", help="write the whole report here")
    p.add_argument("--csv", help="write the per-tick figures here")
    a = p.parse_args(argv)
    if a.session is None:
        import flight_collector
        a.session = os.path.join(flight_collector.repo_root(), "hw_sessions")
    limits, refs = guard_limits(), references()
    doubts = []
    if os.path.isdir(a.session):
        s, runs, strangers, notes, doubts = latest(a.session, refs)
        for x in notes:
            print(x)
        if s is None:
            for x in doubts:
                print(f"NOT CLEAN: {x}")
            print(f"{a.session}: no get-up found")
            return 2
    else:
        s, why = read(a.session)
        if s is None:
            print(f"{a.session}: not readable ({why})")
            return 2
        runs, strangers = armed_stretches(s, refs)
    print(f"file {s.path}, last written {age(s.path)} ago")
    for r in refusals(s, limits):
        print(f"refused {r['t_utc']}: " + ("no attitude" if r["off_flat_deg"] is None else
              f"the torso was {r['off_flat_deg']:.0f} deg from flat (at most {r['limit_deg']:.0f})"))
    if not runs:
        n = sum(x["source"] == F.SRC_CTRL for x in s.ticks)
        print(f"{s.path}: no get-up in this record ({len(s.ticks)} ticks, {n} of them armed)")
        for x in unexplained(s, strangers):
            print(f"  {x}")
        return 2
    starts = [r["ticks"][0]["t_boot_us"] if r["ticks"][0]["boot_id"] == q["ticks"][0]["boot_id"] else None
              for q, r in zip(runs, runs[1:])] + [None]
    if a.list:
        for i, (r, nx) in enumerate(zip(runs, starts), 1):
            rep, _ = analyse(s, r, limits, nx)
            print(f"{i}  {rep['start_utc']}  {rep['profile']} from the {rep['start']}: "
                  + ("clean" if not rep["not_clean"] else "NOT CLEAN: " + rep["not_clean"][0]))
        doubts += unexplained(s, strangers, runs[-1])
        for x in doubts:
            print(f"after the last of them: {x}")
        return 1 if doubts else 0
    i = a.run - 1 if a.run > 0 else len(runs) - 1
    if i >= len(runs):
        p.error(f"--run {a.run}: the file holds {len(runs)}")
    rep, rp = analyse(s, runs[i], limits, starts[i])
    rep["not_clean"] += [f"after this get-up, {x}" for x in unexplained(s, strangers, runs[i])] + doubts
    if len(runs) > 1:
        print(f"get-up {i + 1} of {len(runs)} in this file (--run, --list)")
    print(show(rep, limits))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=1)
    if a.csv:
        write_ticks(rp, a.csv)
    return 1 if rep["not_clean"] else 0


if __name__ == "__main__":
    sys.exit(main())
