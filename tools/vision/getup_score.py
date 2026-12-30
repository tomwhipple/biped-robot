#!/usr/bin/env python3
"""Score a get-up (or walk) attempt from the robot's tag pose over time.

    tools/vision/getup_score.py SESSION_DIR [--from video|pose] [--camera emeet]   # a lab logger session
    tools/vision/getup_score.py track.jsonl                                        # a tag_track.py log
        [--start S] [--end S] (seconds from the first frame: one attempt of a longer session)
        [--body v9] [--config vision.json] [--stand-height MM] [--json out.json]

From a session, `--from video` (default when the session has that camera's video) re-tracks the
recorded frames with this repo's tag mounts; `--from pose` takes the published
`lab/pose/biped` stream, which is solved with robo-control's mounts and leans toward upright
when one tag is ambiguous. Nothing is shown or saved from the video.

Reports: start posture, whether and when it stood (torso tilt <= 15 deg at >= 90 % of the
standing height), whether it held that 3 s, peak and final tilt, final torso height, the last
get-up phase seen and the one it did not reach, falls, a walk summary for an upright start,
and what the camera did NOT see. Where the data cannot say, the answer is "unknown".
Exit 0 = stood, held and did not fall afterwards, 1 = not, 3 = cannot tell, 2 = no usable data.
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import posedata as PD  # noqa: E402
import vgeom as G  # noqa: E402
from run_report import still_position  # noqa: E402

STAND_TILT_DEG, STAND_HEIGHT_FRAC = 15.0, 0.90
HOLD_S = 3.0
STAND_MIN_S = 0.5        # shorter than this is not "stood" (one bad pose)
GAP_S = 0.5              # standing is continuous across dropouts no longer than this
FALL_TILT_DEG = 60.0
FELL_SEEN_DEG, FELL_SEEN_HEIGHT = 45.0, 0.6     # after standing: past this, it is on its way down
MOVE_DEG, MOVE_Z_MM, MOVE_XY_MM = 15.0, 30.0, 60.0
SMOOTH_S = 0.25          # half window of the median filter on height and attitude
# The forward get-up's phases, as the torso shows them: up = height component of the torso's up
# axis (1 standing, -1 upside down), front = of its forward axis (+1 face up, -1 face down), z =
# torso origin height (mm). Thresholds from sim/getup_ref_v6ar_fwd_{supine,prone}.npz.
PHASES = [
    ("roll_to_prone", "rolled onto its front", lambda up, front, z: front < -0.7 and abs(up) < 0.35 and z < 130),
    ("pike", "piked (hips up, head down)", lambda up, front, z: up < -0.4 and 110 <= z < 230),
    ("down_dog", "down-dog (hips high)", lambda up, front, z: up < -0.35 and z >= 230),
    ("rock_back", "rocked back over the feet", lambda up, front, z: -0.35 <= up < 0.35 and front < -0.75 and z >= 230),
    ("rise", "rising", lambda up, front, z: up >= 0.5 and z >= 320),
]


def _angle(a, b):
    return float(np.degrees(np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1))))


def _r(v, n=2):
    return None if v is None else round(float(v), n)


def _smooth(t, v):
    lo = np.searchsorted(t, t - SMOOTH_S, "left")
    hi = np.searchsorted(t, t + SMOOTH_S, "right")
    return np.array([np.median(v[a:b]) for a, b in zip(lo, hi)])


def posture(up, front, z, height):
    tilt = np.degrees(np.arccos(np.clip(up, -1, 1)))
    if tilt < 30 and z >= 0.8 * height:
        return "standing"
    if 60 <= tilt <= 120:
        return "supine" if front > 0.7 else "prone" if front < -0.7 else "other (on its side)"
    return "other"


def dropouts(frames, samples, t0):
    ts = np.array([s["t"] for s in samples])
    fr = np.array(frames)
    posed = int(sum(np.min(np.abs(ts - f)) < 1e-3 for f in fr)) if len(ts) else 0
    edges = np.concatenate([[fr[0]], ts, [fr[-1]]])
    gaps = [(a, b) for a, b in zip(edges, edges[1:]) if b - a > 1.0]
    tags = {}
    for s in samples:
        for i in s["tags"]:
            tags[str(i)] = tags.get(str(i), 0) + 1
    return dict(frames=len(fr), frames_with_pose=posed, coverage=_r(posed / len(fr)),
                longest_gap_s=_r(max([b - a for a, b in zip(edges, edges[1:])], default=0.0)),
                gaps_over_1s=[[_r(a - t0, 1), _r(b - t0, 1)] for a, b in gaps],
                tag_sightings=dict(sorted(tags.items(), key=lambda kv: int(kv[0]))))


def _runs(t, ok):
    """Stretches of `ok` samples with no gap over GAP_S -> [(i0, i1, why it ended)]."""
    out, i, n = [], 0, len(t)
    while i < n:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and ok[j + 1] and t[j + 1] - t[j] <= GAP_S:
            j += 1
        why = "end of data" if j + 1 >= n else "dropout" if t[j + 1] - t[j] > GAP_S else "left standing"
        out.append((i, j, why))
        i = j + 1
    return out


def _walk(samples, t, up):
    """Distance, heading drift and falls of an upright series."""
    upright = up > np.cos(np.radians(30))
    if upright.sum() < 2:
        return None
    rows = [dict(t=s["t"], x_mm=s["pos"][0], y_mm=s["pos"][1]) for s, u in zip(samples, upright) if u]
    start, how0 = still_position(rows, False)
    end, how1 = still_position(rows, True)
    bins = {}                                   # 1 s medians: the torso sways +-80 mm with every step
    for r in rows:
        bins.setdefault(int(r["t"] - rows[0]["t"]), []).append((r["x_mm"], r["y_mm"]))
    pts = [np.array(start)] + [np.median(bins[k], axis=0) for k in sorted(bins)][1:-1] + [np.array(end)]
    head = np.unwrap([np.arctan2(s["R"][1, 0], s["R"][0, 0]) for s, u in zip(samples, upright) if u])
    n = max(1, min(len(head) // 4, 10))
    falls, down = 0, False
    for u in up:
        if not down and u < np.cos(np.radians(FALL_TILT_DEG)):
            falls, down = falls + 1, True
        elif down and u > np.cos(np.radians(30)):
            down = False
    return dict(distance_mm=_r(np.linalg.norm(np.subtract(end, start)), 0),
                path_mm=_r(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])), 0),
                heading_drift_deg=_r(np.degrees(np.median(head[-n:]) - np.median(head[:n])), 1),
                falls=falls, position_method=dict(start=how0["method"], end=how1["method"]))


def score(samples, frames, stand_height=391.5, start=None, end=None):
    """-> report dict. start / end: seconds from the first frame."""
    frames = sorted(frames) or sorted(s["t"] for s in samples)
    if not frames:
        return dict(error="no camera frames")
    t0 = frames[0]
    lo = t0 + (start or 0.0)
    hi = t0 + end if end is not None else max(frames)
    frames = [f for f in frames if lo <= f <= hi]
    samples = sorted((s for s in samples if lo <= s["t"] <= hi), key=lambda s: s["t"])
    if not frames or not samples:
        return dict(error="no robot pose in this time span: no robot tag was seen", frames=len(frames))
    drop = dropouts(frames, samples, t0)
    sure = [s for s in samples if not s["ambiguous"]]
    notes = []
    if len(sure) >= max(5, len(samples) // 4):
        drop["ambiguous_poses_left_out"] = len(samples) - len(sure)
    else:
        sure = samples
        notes.append("most poses are ambiguous (one small tag): attitude, and everything from it, is doubtful")
        drop["ambiguous_poses_left_out"] = 0
    t = np.array([s["t"] for s in sure])
    up = _smooth(t, np.array([s["R"][2, 2] for s in sure]))
    front = _smooth(t, np.array([s["R"][2, 0] for s in sure]))
    z = _smooth(t, np.array([s["pos"][2] for s in sure]))
    tilt = np.degrees(np.arccos(np.clip(up, -1, 1)))
    rel = t - t0

    # start posture and onset of motion
    first = t <= t[0] + 1.0
    late = t[0] - lo
    start_posture = posture(np.median(up[first]), np.median(front[first]), np.median(z[first]), stand_height)
    if late > 2.0:
        notes.append(f"no pose for the first {late:.1f} s: the start posture is the first one SEEN")
        start_posture = f"unknown (first seen: {start_posture})"
    R0, p0 = sure[0]["R"], np.median([s["pos"] for s, f in zip(sure, first) if f], axis=0)
    moved = [_angle(R0, s["R"]) > MOVE_DEG or abs(z[i] - p0[2]) > MOVE_Z_MM
             or np.linalg.norm(s["pos"][:2] - p0[:2]) > MOVE_XY_MM for i, s in enumerate(sure)]
    onset = next((i for i in range(len(sure) - 1) if moved[i] and moved[i + 1]), None)

    # standing and the 3 s hold
    standing = (tilt <= STAND_TILT_DEG) & (z >= STAND_HEIGHT_FRAC * stand_height)
    runs = [(a, b, why) for a, b, why in _runs(t, standing) if t[b] - t[a] >= STAND_MIN_S]
    held_run = next((r for r in runs if t[r[1]] - t[r[0]] >= HOLD_S), None)
    reached = held_run or (runs[0] if runs else None)
    seen_after = t[-1] - frames[0]
    lost_end = frames[-1] - t[-1]
    if held_run:
        stood, held = True, True
    elif runs:
        stood = True
        # a run cut off by the camera (dropout / end of data) cannot say whether it would have held
        cut = [why for _, _, why in runs if why != "left standing"]
        held = None if cut else False
    else:
        stood, held = False, False
        if lost_end > 2.0 or any(b - a > HOLD_S for a, b in _gaps(frames, samples)):
            stood, held = None, None       # it may have stood where the camera did not see it
    hold_s = max((t[b] - t[a] for a, b, _ in runs), default=0.0)
    began = rel[onset] if onset is not None else None
    time_to_stand = None
    if reached is not None and start_posture != "standing":
        time_to_stand = dict(from_motion_onset_s=_r(rel[reached[0]] - began, 1) if began is not None else None,
                             from_start_s=_r(rel[reached[0]] - (lo - t0), 1), stood_at_s=_r(rel[reached[0]], 1))

    # phases reached, in order
    phases, k, after = [], 0, 0
    fell_at = None
    for name, text, cond in PHASES:
        if start_posture == "standing":
            break
        if name == "roll_to_prone" and start_posture == "prone":
            phases.append(dict(phase=name, text=text, status="not needed (started prone)", at_s=None))
            continue
        hit = np.array([cond(up[i], front[i], z[i]) for i in range(len(t))])
        idx = next((i for i in range(after, len(t)) if hit[i] and hit[max(0, i - 2):i + 3].sum() >= 2), None)
        if idx is None:
            phases.append(dict(phase=name, text=text, status="not seen", at_s=None))
        else:
            phases.append(dict(phase=name, text=text, status="seen", at_s=_r(rel[idx], 1)))
            after = idx
    last = max((i for i, p in enumerate(phases) if p["status"] == "seen"), default=None)
    for p in phases[:last or 0]:
        if p["status"] == "not seen":
            p["status"] = "passed, not seen"       # a later phase was: hidden from the camera, or skipped
    for name, text, run in (("stand", "standing", reached), ("hold", f"standing for {HOLD_S:g} s", held_run)):
        if start_posture != "standing":
            phases.append(dict(phase=name, text=text, status="seen" if run else "not seen",
                               at_s=_r(rel[run[0]], 1) if run else None))
    done = [i for i, p in enumerate(phases) if p["status"] == "seen"]
    last_phase = phases[done[-1]]["phase"] if done else None
    failed_at = None
    if start_posture != "standing" and held is not True:
        nxt = next((p for p in phases[(done[-1] + 1 if done else 0):] if not p["status"].startswith("not needed")), None)
        failed_at = dict(last_phase=last_phase, did_not_reach=nxt["phase"] if nxt else None,
                         certain=bool(held is False and lost_end <= 2.0))
    if reached is not None:
        # raw poses here: a fall that hides the tags leaves only a sample or two on the way down, which the
        # median filter would swallow. Two bad poses together, or one that is the last pose seen, are a fall.
        bad = [s["R"][2, 2] < np.cos(np.radians(FELL_SEEN_DEG)) or s["pos"][2] < FELL_SEEN_HEIGHT * stand_height
               for s in sure]
        down = next((i for i in range(reached[0] + 1, len(t)) if bad[i]
                     and (i + 1 == len(t) or (bad[i + 1] and t[i + 1] - t[i] <= GAP_S))), None)
        fell_at = None if down is None else _r(rel[down], 1)

    tail = t >= t[-1] - 1.0
    ipk = int(np.argmax(tilt))
    final = dict(at_s=_r(rel[-1], 1), tilt_deg=_r(np.median(tilt[tail]), 1), height_mm=_r(np.median(z[tail]), 0),
                 height_of_standing=_r(np.median(z[tail]) / stand_height), expected_standing_height_mm=stand_height,
                 posture=posture(np.median(up[tail]), np.median(front[tail]), np.median(z[tail]), stand_height))
    if fell_at is not None and bad[-1]:        # down when last seen: the median would still show it standing
        last_R, last_z = sure[-1]["R"], float(sure[-1]["pos"][2])
        final.update(tilt_deg=_r(np.degrees(np.arccos(np.clip(last_R[2, 2], -1, 1))), 1), height_mm=_r(last_z, 0),
                     height_of_standing=_r(last_z / stand_height), posture="fallen")
    if lost_end > 1.0:
        notes.append(f"the robot was not seen for the last {lost_end:.1f} s: 'final' is the last pose seen, at {rel[-1]:.1f} s")
    if len(drop["gaps_over_1s"]):
        notes.append(f"{len(drop['gaps_over_1s'])} gap(s) over 1 s without a pose: what happened in them is unknown")
    after_stand = tilt[reached[0]:reached[1] + 1] if reached else None
    rep = dict(start_posture=start_posture, motion_onset_s=_r(began, 1), stood=stood, held_3s=held,
               longest_stand_s=_r(hold_s, 1), time_to_stand=time_to_stand, fell_at_s=fell_at,
               peak_tilt_deg=_r(tilt[ipk], 1), peak_tilt_at_s=_r(rel[ipk], 1),
               peak_tilt_while_standing_deg=_r(after_stand.max(), 1) if reached else None,
               final=final, phases=phases, failed_at=failed_at, dropouts=drop, notes=notes,
               walk=_walk(sure, t, up) if start_posture == "standing" else None, span_s=_r(seen_after, 1))
    return rep


def _gaps(frames, samples):
    edges = [frames[0]] + [s["t"] for s in samples] + [frames[-1]]
    return list(zip(edges, edges[1:]))


def text(rep):
    if "error" in rep:
        return f"cannot score: {rep['error']}"
    yn = {True: "yes", False: "no", None: "unknown"}
    f, d = rep["final"], rep["dropouts"]
    out = [f"start posture: {rep['start_posture']}; motion from {rep['motion_onset_s']} s",
           f"stood: {yn[rep['stood']]}; held 3 s: {yn[rep['held_3s']]} (longest stand {rep['longest_stand_s']} s)"]
    if rep["time_to_stand"]:
        ts = rep["time_to_stand"]
        out.append(f"time to stand: {ts['from_motion_onset_s']} s after motion began (at {ts['stood_at_s']} s)")
    if rep["fell_at_s"] is not None:
        out.append(f"fell after standing, at {rep['fell_at_s']} s")
    out.append(f"torso tilt: peak {rep['peak_tilt_deg']} deg at {rep['peak_tilt_at_s']} s, final {f['tilt_deg']} deg")
    out.append(f"final torso height: {f['height_mm']:.0f} mm = {100 * f['height_of_standing']:.0f} % of standing "
               f"({f['expected_standing_height_mm']:.0f}); final posture {f['posture']}")
    if rep["phases"]:
        out.append("phases: " + ", ".join(f"{p['phase']} {p['at_s']} s" if p["status"] == "seen"
                                          else f"{p['phase']} ({p['status']})" for p in rep["phases"]))
    if rep["failed_at"]:
        fa = rep["failed_at"]
        out.append(f"failed: last phase seen {fa['last_phase']}, did not reach {fa['did_not_reach']}"
                   + ("" if fa["certain"] else " -- NOT CERTAIN, see the notes"))
    if rep["walk"]:
        w = rep["walk"]
        out.append(f"walk: {w['distance_mm']:.0f} mm net ({w['path_mm']:.0f} mm path), heading drift "
                   f"{w['heading_drift_deg']} deg, {w['falls']} fall(s)")
    out.append(f"camera: a pose in {d['frames_with_pose']} of {d['frames']} frames ({100 * d['coverage']:.0f} %), longest gap "
               f"{d['longest_gap_s']} s, {d['ambiguous_poses_left_out']} ambiguous left out, tags {d['tag_sightings']}")
    out += [f"note: {n}" for n in rep["notes"]]
    return "\n".join(out)


def load(path, a):
    cfg = G.load_config(a.config, a.body)
    height = a.stand_height or cfg.get("stand_height_mm")
    if height is None:
        raise RuntimeError("no standing height for this body: give --stand-height (mm)")
    info = dict(input=path, body=cfg["body"], stand_height_mm=height)
    if not os.path.isdir(path):
        samples, frames = PD.load_jsonl(path, a.camera)
        return samples, frames, height, info
    source = a.source or ("video" if PD.video_files(path, a.camera or "emeet") else "pose")
    info["source"] = source
    if source == "video":
        samples, frames, cal = PD.track_session_video(path, cfg, a.camera or "emeet")
        info.update(camera=a.camera or "emeet", camera_located_by=cal["located_by"], f_px=cal["f_px"])
    else:
        samples, frames = PD.lab_pose_stream(path, a.robot, a.camera)
        info["mounts"] = "robo-control's (lab/tags.json + ~/.config/robo-control/lab-tags.json), not this repo's"
    return samples, frames, height, info


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", help="lab session directory, or a tag_track / lab_pose_export .jsonl")
    ap.add_argument("--from", dest="source", choices=("video", "pose"))
    ap.add_argument("--camera")
    ap.add_argument("--robot", default="biped")
    ap.add_argument("--body", default="v9", choices=sorted(G.BODIES))
    ap.add_argument("--config")
    ap.add_argument("--stand-height", type=float)
    ap.add_argument("--start", type=float, help="seconds from the first frame")
    ap.add_argument("--end", type=float)
    ap.add_argument("--json", help="also write the report here")
    a = ap.parse_args(argv)
    try:
        samples, frames, height, info = load(a.input, a)
    except (OSError, RuntimeError, ValueError) as e:
        print(f"getup_score: {e}", file=sys.stderr)
        return 2
    rep = dict(info, **score(samples, frames, height, a.start, a.end))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=1)
    for k in ("source", "camera_located_by", "mounts"):
        if k in info:
            print(f"{k}: {info[k]}")
    print(text(rep))
    if "error" in rep:
        return 2
    if rep["held_3s"] is None:
        return 3
    return 0 if rep["held_3s"] and rep["fell_at_s"] is None else 1


if __name__ == "__main__":
    sys.exit(main())
