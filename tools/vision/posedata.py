"""Robot pose time series for the scorer, from a tracker log or a recorded lab session.

A series is (samples, frames): frames are the times (s) of every processed camera frame, and
samples the poses of those that gave one -- dict(t, pos (x, y, z mm; z above the floor),
R (3x3 body -> floor, z up), tags, ambiguous). A frame without a sample is a dropout.
"""
import csv
import glob
import json
import os
import subprocess
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tag_track as T  # noqa: E402
import vgeom as G  # noqa: E402
from tagdefs import detect  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))


def robo_control_dir():
    env = os.environ.get("ROBO_CONTROL")
    if env:
        return env
    for p in (os.path.join(ROOT, "..", "robo-control"), os.path.expanduser("~/code/robo-control")):
        if os.path.isdir(p):
            return os.path.abspath(p)
    return None


def quat_R(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def from_track_rows(rows, roll_sign=1.0):
    """tag_track.py rows. A row with no fresh pose (stale or none) is a dropout."""
    samples, frames = [], []
    for i, r in enumerate(rows):
        t = r.get("t")
        t = float(i) if t is None else float(t)
        frames.append(t)
        if r.get("stale") is not False or r.get("x_mm") is None:
            continue
        R = np.array(r["R"], float) if "R" in r else G.board_R_from_euler(
            r["heading_deg"], r["pitch_deg"], r["roll_deg"] / roll_sign)
        samples.append(dict(t=t, pos=np.array([r["x_mm"], r["y_mm"], r["z_mm"]], float), R=R,
                            tags=list(r.get("used_tags", [])),
                            ambiguous=bool(r.get("ambiguous")) and not r.get("ambiguity_resolved_by_continuity")))
    return samples, frames


def from_lab_records(records, camera=None):
    """lab_pose_export.py lines -> series of ONE camera (default: the one with the most poses)."""
    poses = [r for r in records if r["kind"] == "pose"]
    if camera is None and poses:
        names = [r["camera"] for r in poses]
        camera = max(sorted(set(names)), key=names.count)
    samples = [dict(t=r["t"], pos=np.array([r["x_mm"], r["y_mm"], r["z_mm"]], float), R=quat_R(r["q"]),
                    tags=list(r["tag_ids"]), ambiguous=bool(r["ambiguous"]))
               for r in poses if r["camera"] == camera]
    frames = [r["t"] for r in records if r["kind"] == "frame" and r["camera"] == camera]
    samples.sort(key=lambda s: s["t"])
    return samples, sorted(frames or [s["t"] for s in samples])


def load_jsonl(path, camera=None):
    """A tag_track .jsonl or a lab_pose_export .jsonl, told apart by their fields."""
    with open(path) as f:
        rows = [json.loads(line) for line in f if line.strip()]
    if rows and "kind" in rows[0]:
        return from_lab_records(rows, camera)
    return from_track_rows(rows)


def lab_pose_stream(session, robot="biped", camera=None):
    """The session's `lab/pose/<robot>` stream, as published (robo-control's tag mounts, not this repo's)."""
    rc = robo_control_dir()
    if rc is None:
        raise RuntimeError("no robo-control checkout to read bus.mcap with (set ROBO_CONTROL)")
    py = os.path.join(rc, ".venv", "bin", "python")
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    out = subprocess.run([py, os.path.join(HERE, "lab_pose_export.py"), session, rc, "--robot", robot],
                         capture_output=True, text=True, env=env, check=False)
    if out.returncode:
        raise RuntimeError(f"reading the session's bus.mcap failed: {out.stderr.strip()[-500:]}")
    return from_lab_records([json.loads(x) for x in out.stdout.splitlines()], camera)


# ---- the session's lab video, re-tracked with this repo's mounts -----------------------------
def video_files(session, camera="emeet"):
    return sorted(glob.glob(os.path.join(session, "video", f"lab-{camera}-*.mjpg")),
                  key=lambda p: (len(p), p))


def video_frames(session, camera="emeet"):
    """(t_utc_s, grayscale) of every recorded frame of one lab camera."""
    for path in video_files(session, camera):
        index = path[:-len(".mjpg")] + ".frames.csv"
        if not os.path.exists(index):
            continue
        with open(index, newline="") as f, open(path, "rb") as v:
            for row in csv.DictReader(f):
                try:
                    v.seek(int(row["offset"]))
                    data = v.read(int(row["length"]))
                    t = int(row["capture_ns"] or row["rx_ns"]) / 1e9
                except (TypeError, ValueError):
                    break                                        # a row cut off by a crash ends the file
                gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
                if gray is not None:
                    yield t, gray


def lab_calibration(camera, size):
    """robo-control's intrinsics for this camera (make lab-calibrate), scaled to frames of `size`:
    (K, distortion), or None without a file of the same aspect."""
    p = os.path.expanduser(os.path.join("~", ".config", "robo-control", "lab-cameras", f"{camera}.json"))
    try:
        with open(p) as f:
            c = json.load(f)
        (w, h), K = c["image_size"], np.array(c["K"], float)
        if abs(w / h - size[0] / size[1]) > 1e-3:
            return None
        K[:2] *= size[0] / w
        return K, np.array(c.get("dist", [0.0] * 5), float)
    except (OSError, ValueError, TypeError, KeyError):
        return None


REFERENCE_TAG = {"20": {"center": [0.0, 0.0], "size": 150.0}}     # the lab's origin tag (robo-control lab/tags.json)


def camera_config(cfg, camera, size, seen_board, seen_reference):
    """How the camera is located and what its lens is -> (cfg, note, undistort or None). Located by the
    biped board's tags (two or more), else by the lab reference tag 20 alone. The focal length: the config's,
    else the lab camera calibration (frames are then undistorted), else fitted to the board tags or, for tag
    20 alone, the eMeet's nominal 90 deg diagonal."""
    cfg = dict(cfg, camera=dict(cfg["camera"]))
    how = "board tags"
    if seen_board < 2 and seen_reference:
        cfg.update(min_board_tags=1, board=dict(cfg["board"], tags=REFERENCE_TAG, layout="config", measured=True))
        how = "lab tag 20"
    if cfg["camera"].get("f_px"):
        return cfg, how + ", configured f", None
    cal = lab_calibration(camera, size)
    if cal:
        K, dist = cal
        cfg["camera"].update(f_px=float(K[0, 0] + K[1, 1]) / 2, cx=float(K[0, 2]), cy=float(K[1, 2]))
        return cfg, how + ", calibrated camera", lambda g: cv2.undistort(g, K, dist)
    if how == "board tags":
        return cfg, how + ", f fitted to them", None
    cfg["camera"]["f_px"] = float(np.hypot(*size) / 2.0)
    return cfg, how + ", NOMINAL focal length: distances carry a scale error of a few percent or more", None


def track_session_video(session, cfg, camera="emeet", calib_frames=40):
    """-> (samples, frames, calibration report)."""
    board_ids = set(cfg["board"]["tags"])
    det = T.make_detector()
    dets, size, best_board, seen_ref = [], None, 0, False
    for n, (_, gray) in enumerate(video_frames(session, camera)):
        size = (gray.shape[1], gray.shape[0])
        if n % 5 == 0:
            d = detect(gray, det)
            nb = len([i for i in d if str(i) in board_ids])
            best_board, seen_ref = max(best_board, nb), seen_ref or 20 in d
            if nb >= 2 or 20 in d:
                dets.append(d)
        if len(dets) >= calib_frames or n > 1500:
            break
    if size is None:
        raise RuntimeError(f"no video frames from camera '{camera}' in {session}")
    cfg, how, undistort = camera_config(cfg, camera, size, best_board, seen_ref)
    tr = T.Tracker(cfg, size)
    if undistort:
        dets = [detect(undistort(g), det) for n, (_, g) in zip(range(200), video_frames(session, camera)) if n % 5 == 0]
    cal = tr.calibrate(dets)
    if cal is None:
        raise RuntimeError("no frame shows the board tags or lab tag 20: the camera cannot be located")
    cal["located_by"] = how
    rows = [tr.process(undistort(gray) if undistort else gray, t) for t, gray in video_frames(session, camera)]
    samples, frames = from_track_rows(rows, cfg["roll_sign"])
    return samples, frames, cal
