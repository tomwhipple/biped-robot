"""A track-player walk in the CPU plant, recorded as the odometry would see it, with the true pose (#88).

    python experiments/leg-odometry/sim_walk.py [--plant fit] [--dir fwd] [--steps 6]

experiments/roll-balance/sil_gait.py plays the firmware's own track and stance trim into the plant; every
20 ms tick this reads the joints twice (the encoder at the servo shaft, upstream of the plant's roll play, as on
the robot; and the link itself), the torso's attitude, and where the torso really is. The plant gives no servo
load, so the odometry runs without its flex term here: the links' angles test the arithmetic, the encoders'
show what the plant's play costs when nothing accounts for it.
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
for d in ("link", os.path.join("experiments", "roll-balance")):
    sys.path.insert(0, os.path.join(ROOT, d))
import leg_odom as L  # noqa: E402

GAIT = dict(model="dwell", seed=(5.2, 3.4), amp=(1.3, 1.3), gkw=dict(pelvis_x="stance", ankle_ff=(2.0, 2.0)))


def walk(direction="fwd", plant="fit", n_steps=6, T=4.0, step_kw=None):
    """dict(enc, link (N, 12) rad in LEG order, quat (N, 4), true (N, 3) x y yaw, run = sil_gait's report)."""
    import sil_gait as G                # first: it puts rec's directory on the path
    import rec
    order = [list(rec.POL).index(n) for n in L.LEG]
    enc, link, quat, true = [], [], [], []

    def probe(_t, env):
        d = env.data
        enc.append(np.asarray(env._dq_q(), float)[order])
        link.append([d.joint(n).qpos[0] for n in L.LEG])
        quat.append(np.array(d.qpos[3:7]))
        true.append((d.qpos[0], d.qpos[1], L.yaw_of(quat[-1].tolist())))
    r = G.run(T, direction, plant, 0.0, n_steps=n_steps, probe=probe, step_kw=step_kw, **GAIT)
    return dict(enc=np.array(enc), link=np.array(link), quat=np.array(quat), true=np.array(true), run=r)


def errors(w, joints="link"):
    """(estimate, truth), both (N, 3) relative to the first tick's pose, in its frame."""
    o = L.LegOdom(flex=0.0)
    est = np.array([o.step(a, b, [0.0] * 12) for a, b in zip(w[joints].tolist(), w["quat"].tolist())])
    t = w["true"].copy()
    t[:, 2] = np.unwrap(t[:, 2])
    d, a = t[:, :2] - t[0, :2], t[0, 2]
    c, s = np.cos(a), np.sin(a)
    return est, np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], t[:, 2] - a], 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plant", default="fit")
    ap.add_argument("--dir", default="fwd")
    ap.add_argument("--steps", type=int, default=6)
    a = ap.parse_args()
    w = walk(a.dir, a.plant, a.steps)
    for joints in ("link", "enc"):
        e, t = errors(w, joints)
        d = 1e3 * (e - t)
        print(f"{a.dir} {a.plant} {joints:4s}: fell {w['run']['fell']}, true net {1e3 * t[-1, 0]:.1f} "
              f"{1e3 * t[-1, 1]:.1f} mm {np.degrees(t[-1, 2]):.1f} deg; odometry error {d[-1, 0]:.1f} {d[-1, 1]:.1f} "
              f"mm; along the walk max {np.hypot(d[:, 0], d[:, 1]).max():.1f} mm", flush=True)


if __name__ == "__main__":
    main()
