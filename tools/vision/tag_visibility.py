#!/usr/bin/env python3
"""Which torso / head tags a camera sees during a recorded get-up reference (no images).

    tools/vision/tag_visibility.py [--ref sim/getup_ref_v6ar_fwd_supine.npz] [--f-px 1000] [--all]

Poses the v9 plant at every recorded qpos (kinematics only, no stepping) and, for each tag
mount and camera, counts the tag as visible when
  * its face is within MAX_INCIDENCE_DEG of the line to the camera,
  * its shorter projected side (f * size / distance * cos) is >= MIN_PX, and
  * rays from 9 points over the tag and its white border reach the camera without hitting the
    robot's visual meshes or the floor (mujoco.mj_ray).
Prints the fraction of each get-up phase with each tag visible, and with ANY of a set visible.

Cameras are ASSUMED (nothing is measured yet); `azimuth` is measured around the robot from
the direction it faces once standing: 0 = in front of the standing robot, 90 = on its left.
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, ROOT]
import vgeom as G  # noqa: E402

MAX_INCIDENCE_DEG = 65.0
MIN_PX = 16.0
# name -> (height mm above the floor, horizontal distance mm from the robot)
CAMERAS = {"emeet_high": (650.0, 800.0),   # the eMeet on its high mount at the end of the board
           "side_low": (475.0, 900.0),     # a tripod beside the robot (where the Sony stood)
           "rover": (114.0, 700.0)}        # the rover's camera on its pan head
PHASES = ("lie", "roll", "pike", "down_dog", "rock_back", "rise")


def phase_of(label):
    """Recorder's step label (sim/getup_ref_analytic.py) -> get-up phase."""
    label = str(label)
    if label.startswith("lie"):
        return "lie"
    if label.startswith("roll") or label in ("flatten", "arms up"):
        return "roll"
    if label.startswith("headpike"):
        return "pike"
    if label in ("plant", "press", "flat"):
        return "down_dog"
    if label.startswith("rise") or label == "straight":
        return "rise"
    return "rock_back"


def load_ref(path):
    z = np.load(path)
    return z["t"], z["qpos"], np.array([phase_of(x) for x in z["label"]])


class Poser:
    """The plant posed from a qpos: tag corner points and ray casts, in the world frame (mm)."""

    def __init__(self, xml=None):
        import mujoco

        import paths
        self.mj = mujoco
        self.m = mujoco.MjModel.from_xml_path(str(xml or paths.v6_plant("bimo_biped_v6ar_meas.xml")))
        self.d = mujoco.MjData(self.m)
        self.bid = {n: self.m.body(n).id for n in ("torso", "head")}
        self.group = np.array([1, 0, 1, 0, 0, 0], dtype=np.uint8)     # floor (0) and visual meshes (2)

    def pose(self, qpos):
        self.d.qpos[:] = qpos
        self.mj.mj_forward(self.m, self.d)

    def torso(self):
        """(R body -> world, origin mm) of the torso."""
        b = self.bid["torso"]
        return self.d.xmat[b].reshape(3, 3).copy(), self.d.xpos[b] * 1000.0

    def tag_world(self, entry):
        """(R tag -> world, centre mm) of a mount entry; "body": "head" mounts ride the neck."""
        R, t = G.robot_tag_pose(entry)
        b = self.bid[entry.get("body", "torso")]
        Rb = self.d.xmat[b].reshape(3, 3)
        t = t - np.array(entry.get("body_origin", (0.0, 0.0, 0.0)), float)     # entry centres are torso-frame
        return Rb @ R, Rb @ t + self.d.xpos[b] * 1000.0

    def visible(self, entry, cam, f_px):
        R, c = self.tag_world(entry)
        n = R[:, 2]
        v = cam - c
        dist = np.linalg.norm(v)
        cos = float(n @ v) / dist
        if cos < np.cos(np.radians(MAX_INCIDENCE_DEG)) or f_px * entry["size"] / dist * cos < MIN_PX:
            return False
        h = entry["size"] / 2.0 * 10.0 / 8.0                       # to the outside of the one-module border
        geomid = np.zeros(1, dtype=np.int32)
        for u in (-h, 0.0, h):
            for w in (-h, 0.0, h):
                p = c + R[:, 0] * u + R[:, 1] * w + n * 1.5
                if p[2] < 1.0:
                    return False                                   # in (or under) the floor
                ray = cam - p
                length = np.linalg.norm(ray)
                hit = self.mj.mj_ray(self.m, self.d, p / 1000.0, ray / length, self.group, 1, -1, geomid)
                if 0.0 <= hit * 1000.0 < length:
                    return False
        return True


def camera_position(name, azimuth_deg, centre_xy, forward_xy):
    h, r = CAMERAS[name]
    a = np.radians(azimuth_deg) + np.arctan2(forward_xy[1], forward_xy[0])
    return np.array([centre_xy[0] + r * np.cos(a), centre_xy[1] + r * np.sin(a), h])


def visibility(tags, ref, cameras=tuple(CAMERAS), azimuths=range(0, 360, 45), f_px=1000.0, stride=10, poser=None):
    """-> {(camera, azimuth): (phase array, {tag id: bool array})} over every stride-th recorded step."""
    t, qpos, phase = load_ref(ref)
    p = poser or Poser()
    p.pose(qpos[-1])
    R_end, _ = p.torso()
    fwd = R_end[:2, 0]
    centre = np.mean(qpos[::stride, :2], axis=0) * 1000.0
    cams = {(c, a): camera_position(c, a, centre, fwd) for c in cameras for a in azimuths}
    out = {k: {i: [] for i in tags} for k in cams}
    for q in qpos[::stride]:
        p.pose(q)
        for k, cam in cams.items():
            for i, e in tags.items():
                out[k][i].append(p.visible(e, cam, f_px))
    return {k: (phase[::stride], {i: np.array(v) for i, v in d.items()}) for k, d in out.items()}


def coverage(phases, seen, ids):
    """Fraction of each phase (and of all) with any of `ids` visible."""
    any_ = np.zeros(len(phases), bool)
    for i in ids:
        any_ |= seen[i]
    out = {ph: float(any_[phases == ph].mean()) for ph in PHASES if (phases == ph).any()}
    out["all"] = float(any_.mean())
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", default=os.path.join(ROOT, "sim", "getup_ref_v6ar_fwd_supine.npz"))
    ap.add_argument("--f-px", type=float, default=1000.0)
    ap.add_argument("--all", action="store_true", help="every camera azimuth (default: the best per camera)")
    a = ap.parse_args(argv)
    tags = G.load_config(body="v9")["robot"]["tags"]
    ids = sorted(tags)
    res = visibility(tags, a.ref, f_px=a.f_px)
    phases = [ph for ph in PHASES if (next(iter(res.values()))[0] == ph).any()]
    print("fraction of each phase with at least one tag visible:", " ".join(f"{p:>9s}" for p in phases + ["all"]))
    for cam in CAMERAS:
        rows = [(k, coverage(*res[k], ids)) for k in res if k[0] == cam]
        rows.sort(key=lambda r: -r[1]["all"])
        for (c, az), cov in (rows if a.all else rows[:2]):
            print(f"{c:10s} az {az:3d}  any tag " + " ".join(f"{cov[p]:9.2f}" for p in phases + ["all"]))
        (c, az), _ = rows[0]
        for i in ids:
            cov = coverage(*res[(c, az)], [i])
            print(f"            tag {i:>2s}      " + " ".join(f"{cov[p]:9.2f}" for p in phases + ["all"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
