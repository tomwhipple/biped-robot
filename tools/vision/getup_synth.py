"""Synthetic get-up attempts for testing the scorer: MuJoCo (CPU) rollouts of the recorded get-up
reference on the v9 plant, turned into the tag-pose series a camera would give.

rollout() replays the reference's servo targets in the simulator (optionally cut short, or pushed);
observe() keeps a camera frame only when tag_visibility says a tag is in view, adds pose noise,
random dropouts and the flips of an ambiguous single tag.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, ROOT]
import tag_visibility as V  # noqa: E402
import vgeom as G  # noqa: E402
from posedata import quat_R  # noqa: E402

REF = os.path.join(ROOT, "sim", "getup_ref_v6ar_fwd_{}.npz")


def rollout(start="supine", cut_s=None, push=None, tail_s=6.0, xml=None):
    """-> (t, qpos) at the control rate, simulated from the reference's first state.
    cut_s: freeze the servo targets from that time (a get-up that stops half way; the run then
    goes on for tail_s). push: (time_s, (vx, vy, vz) m/s, (wx, wy, wz) rad/s) added to the torso's velocity: one shove."""
    import mujoco

    import paths
    sys.path.insert(0, os.path.join(ROOT, "sim"))
    cwd = os.getcwd()
    os.chdir(os.path.join(ROOT, "sim"))
    try:
        import getup_v6 as GU
        import getup_v6_shoulder as S
        z = np.load(REF.format(start))
        P, _ = S.plant("r6_asdrawn_rom120")
        env = GU.make_env(P, str(xml or paths.v6_plant("bimo_biped_v6ar.xml")), mu=0.7, play_deg=3.0)
    finally:
        os.chdir(cwd)
    env.reset(seed=0)
    GU.EXTRA[:] = [env.model.actuator(i).name for i in range(12, env.model.nu)]
    kp, kd, stall, w0 = env._servo
    na = env._nq_act
    stall, w0 = np.full(na, stall), np.full(na, w0)
    kpa, kda = np.full(na, float(kp)), np.full(na, float(kd))
    for i, n in enumerate(GU.JN):
        s = GU.SERVOS[GU.PJ_DEFAULT[n]] if n in GU.PJ_DEFAULT else None
        if s:
            stall[i], w0[i] = s["stall"], s["w0"]
            kpa[i] *= s["kp_scale"]
            kda[i] *= s["kp_scale"]
    env._servo = np.array([kpa, kda, stall, w0], dtype=object)
    env.fall_up_z, env.fall_height = -2.0, -1.0
    d0, hi, lo = env._default, env._hi, env._lo

    def inv(q):
        q = q[:na]
        return np.clip(np.where(q >= d0, (q - d0) / np.maximum(hi - d0, 1e-6), (q - d0) / np.maximum(d0 - lo, 1e-6)), -1, 1)

    GU.settle_fallen(env, P, start, z["q"][0])
    dt = env.control_dt
    n = len(z["t"]) if cut_s is None else int((cut_s + tail_s) / dt)
    hold = len(z["t"]) - 1 if cut_s is None else int(cut_s / dt)
    T, Q = [], []
    for i in range(n + int(tail_s / dt) * (cut_s is None)):
        t = i * dt
        if push and i == int(push[0] / dt):
            env.data.qvel[0:3] += push[1]
            env.data.qvel[3:6] += push[2]
        T.append(t)
        Q.append(env.data.qpos.copy())
        env.step(inv(z["q"][min(i, hold)]))
    mujoco.mj_forward(env.model, env.data)
    return np.array(T), np.array(Q)


def _rot(rv):
    import cv2
    return cv2.Rodrigues(np.asarray(rv, float))[0]


def observe(t, qpos, camera="emeet_high", azimuth=45.0, fps=10.0, noise_mm=8.0, noise_deg=3.0,
            drop=0.1, flip=0.03, seed=0, tags=None, poser=None, f_px=1000.0, start="supine"):
    """-> (samples, frames) as posedata gives them: what `camera` would report of this rollout."""
    rng = np.random.default_rng(seed)
    tags = G.load_config(body="v9")["robot"]["tags"] if tags is None else tags
    p = poser or V.Poser()
    p.pose(np.load(REF.format(start))["qpos"][-1])        # the camera stands by the heading a whole get-up ends on,
    R_end, _ = p.torso()                                  # wherever this attempt ends
    fwd = R_end[:2, 0]
    cam = V.camera_position(camera, azimuth, np.mean(qpos[:, :2], axis=0) * 1000, fwd)
    samples, frames = [], []
    step = max(1, int(round(1.0 / fps / (t[1] - t[0]))))
    for i in range(0, len(t), step):
        q = qpos[i]
        frames.append(float(t[i]))
        p.pose(q)
        seen = [int(k) for k, e in tags.items() if p.visible(e, cam, f_px)]
        if not seen or rng.random() < drop:
            continue
        R = _rot(np.radians(rng.normal(0, noise_deg, 3))) @ quat_R(q[3:7])
        pos = q[:3] * 1000 + rng.normal(0, noise_mm, 3)
        ambiguous = len(seen) == 1 and rng.random() < flip
        if ambiguous:
            R = _rot([np.radians(70), 0, 0]) @ R
        samples.append(dict(t=float(t[i]), pos=pos, R=R, tags=seen, ambiguous=ambiguous))
    return samples, frames
