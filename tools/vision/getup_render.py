"""A simulated get-up as TAG IMAGES, for the end-to-end test: rollout -> drawn AprilTags (board tags
and the robot tags that tag_visibility says are in view) -> the real detector and tracker.
Synthetic pictures only (vsynth); only the tracker's numbers are looked at.
"""
import numpy as np

import tag_track as T
import tag_visibility as V
import vgeom as G
import vsynth
from tagdefs import detect

SIZE, F = (1920, 1080), 1000.0
CAM = np.array([406.0, 1500.0, 700.0])       # board frame: the high camera beyond the end of the board
ROBOT_XY = np.array([406.0, 650.0])          # where the get-up happens on it
AZIMUTH = 45.0                               # the camera from the standing robot's front-left


def config():
    cfg = G.load_config(body="v9")
    cfg["camera"]["f_px"] = F
    return cfg


def track(t, qpos, fps=4.0, seed=0, poser=None, ref_start="supine"):
    """-> (rows of tag_track, truth [(t, pos in board mm, R body -> board)])."""
    from getup_synth import REF
    cfg = config()
    p = poser or V.Poser()
    p.pose(np.load(REF.format(ref_start))["qpos"][-1])
    fwd = p.torso()[0][:2, 0]
    # world -> board: turn the world so the camera direction is board +y, AZIMUTH from the robot's standing forward
    a = np.pi / 2 - (np.arctan2(fwd[1], fwd[0]) + np.radians(AZIMUTH))
    W = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
    shift = np.array([*ROBOT_XY, 0.0]) - W @ np.array([*(np.mean(qpos[:, :2], axis=0) * 1000), 0.0])
    cam_world = W.T @ (CAM - shift)
    R_cb, t_cb = vsynth.look_at(CAM, [406, 620, 100])
    K = G.make_K(F, SIZE)
    board = vsynth.scene_tags(cfg, np.eye(3), [0, 0, 0], robot_ids=())
    tr = T.Tracker(cfg, SIZE)
    tags = cfg["robot"]["tags"]
    rows, truth = [], []
    step = max(1, int(round(1.0 / fps / (t[1] - t[0]))))
    for n, i in enumerate(range(0, len(t), step)):
        p.pose(qpos[i])
        scene = list(board)
        for k, e in tags.items():
            if p.visible(e, cam_world, F):
                R, c = p.tag_world(e)
                scene.append((int(k), e["size"], W @ R, W @ c + shift))
        img = vsynth.render(scene, K, R_cb, t_cb, SIZE, blur=0.8, noise=3, seed=seed + n, floor=170, ss=2)
        d = detect(img, tr.det)
        if tr.pose is None and tr.calibrate([d]) is None:
            raise RuntimeError("the drawn board tags do not calibrate the camera")
        rows.append(tr.process(img, float(t[i]), d))
        R, o = p.torso()
        truth.append((float(t[i]), W @ o + shift, W @ R))
    return rows, truth
