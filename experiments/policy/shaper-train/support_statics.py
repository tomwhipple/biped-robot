"""What grade.py's roll-chain plants (B to E) amount to under a body's own weight (#417): the static
give beyond the stance encoders in single support, on the legs-only and on an armed plant.

  python support_statics.py [out.json]        RUN=, ARMED_RUN=, ARMED_XML= pick the runs and the armed plant
  (CPU: JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES=)

Posture: the policy's stand pose, both feet flat and the torso level, the pelvis shifted sideways (both
hip rolls +a, both ankle rolls -a) until the whole body's CoM is `offset` mm outboard of the stance
ankle-roll axis. One foot carries everything; the other leg hangs in that pose. Rigid bodies, no friction,
no backlash: a statement about the plant terms and the masses, not about a policy.

  tau_hip, tau_ankle  N m, what the stance roll servos must hold (gravity; + = the body falling toward
                      the lifted foot)
  give                deg, the roll beyond the encoders toward the lifted foot in that posture, what
                      experiments/gear-compliance `body` measured on the robot (IMU minus stance
                      encoders): spring tau/k, the sag's rest shift + tau/k, half the play band
  k_grav              N m/rad, how fast gravity's torque about the ankle-roll axis grows with a roll of
                      the whole body (m g h)
  margin              the smallest eigenvalue (N m/rad) of the roll chain's stiffness less gravity's, the
                      servos holding their goals: at or below 0 the stance leg cannot hold the body on
                      stiffness alone, whatever the goal. Play has no stiffness inside its band, so its
                      margin is the one at the band's edge."""
from __future__ import annotations
import json, math, os, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import grade as G  # noqa: E402

G9 = 9.81


def build(run, terms=None, series=None):
    """The env grade.episode() builds for `run`, with the plant terms on it. No terms: rigid beyond
    the encoders (the run's own trained sag, spring or play taken off)."""
    for k, v in (("GRADE_PLANT_TERMS", terms), ("GRADE_ROLL_SERIES", series)):
        os.environ.pop(k, None)
        if v:
            os.environ[k] = v
    env = G.simh.build("fit", run=run, ep_s=2.0)[0]
    env.domain_rand = False
    env.footoff_sag = env.roll_series_k = env.roll_play_deg = None
    env.reset(seed=0)
    G.simh.apply_model(env, G.simh.JF_PLANT)
    G.roll_plant(env)
    return env


def _support(env, side, a, dq):
    """Mass (kg), CoM less the ankle-roll anchor, and per roll joint (the body's CoM on its torso side
    less its anchor, that mass), all in the stance foot's frame (x fwd, y left, z up): the foot is flat
    whatever the joints do. a: the pelvis shift angle; dq: extra (ankle, hip) link roll."""
    import mujoco
    m, d = env.model, env.data
    q = np.array(env._default, float)
    for s in "LR":
        q[env._jname2i[s + "_hip_roll"]] += a
        q[env._jname2i[s + "_ankle_roll"]] -= a
    q[env._jname2i[side + "_ankle_roll"]] += dq[0]
    q[env._jname2i[side + "_hip_roll"]] += dq[1]
    d.qpos[:] = m.qpos0
    for n, i in env._jname2i.items():
        d.qpos[env._jq0 + env._sname2i[n]] = q[i]
    for n, deg in (env.held_joints or {}).items():
        d.qpos[env._jq0 + env._sname2i[n]] = math.radians(deg)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    foot = m.body(f"{side}_foot").id
    R = d.xmat[foot].reshape(3, 3)
    out = []
    for jn in (side + "_ankle_roll", side + "_hip_roll"):
        j = m.joint(jn)
        b = int(m.jnt_bodyid[j.id])
        far = np.zeros(m.nbody, bool)          # the joint's child side: down the leg, to the foot
        far[b] = True
        for i in range(b + 1, m.nbody):
            far[i] = far[m.body_parentid[i]]
        up = ~far
        up[0] = False
        M = float(m.body_mass[up].sum())
        c = (m.body_mass[up, None] * d.xipos[up]).sum(0) / M
        out.append((M, R.T @ (c - d.xanchor[j.id])))
    M = float(m.body_mass[1:].sum())
    c = (m.body_mass[1:, None] * d.xipos[1:]).sum(0) / M
    ank = d.xanchor[m.joint(side + "_ankle_roll").id]
    return M, R.T @ (c - ank), out


def statics(env, side, offset_mm=0.0):
    """The module doc's numbers for a stance on `side`."""
    inb = -1.0 if side == "L" else 1.0          # + y is left: inboard of the left foot is -y
    f = lambda a: inb * _support(env, side, a, (0, 0))[1][1] * 1e3 + offset_mm
    lo, hi = -0.6, 0.6
    flo = f(lo)
    if flo * f(hi) > 0:
        raise ValueError("no pelvis shift puts the CoM there")
    for _ in range(50):
        a = 0.5 * (lo + hi)
        lo, hi = (a, hi) if flo * f(a) > 0 else (lo, a)
    # gravity's torque about each roll axis, + = toward the lifted foot
    tau = lambda dq: np.array([M * G9 * inb * c[1] for M, c in _support(env, side, a, dq)[2]])
    t0 = tau((0, 0))
    M, com, _ = _support(env, side, a, (0, 0))
    # link angle that rolls the body toward the lifted foot: walker_env.footoff_sag_layout's sign
    sg = -1.0 if side == "L" else 1.0
    e = 1e-4
    Gr = np.array([(tau((sg * e, 0)) - tau((-sg * e, 0))) / (2 * e),
                   (tau((0, sg * e)) - tau((0, -sg * e))) / (2 * e)]).T
    idx = [env._sname2i[side + "_ankle_roll"], env._sname2i[side + "_hip_roll"]]
    kp = float(env._servo[0]) * np.asarray(env._kp_prof, float)[idx]    # a series spring is in it
    give = np.zeros(2)
    al = np.asarray(getattr(env, "_gate_alpha", np.zeros(env._n_servo)), float)[idx]
    for i in range(2):
        if al[i] > 0:                           # E: kp here = k_s kp0 / (k_s + kp0), al = kp0 / (..)
            give[i] = t0[i] / (kp[i] / al[i])
    if env._fs_theta is not None:
        s = 0 if side == "L" else 1
        give += t0 / env._fs_k + np.asarray(env._fs_part)[idx] * env._fs_theta[s]
        kp = kp * env._fs_k / (kp + env._fs_k)
    if env._rp_h is not None:
        give += np.asarray(env._rp_h)[idx] * np.sign(t0)
    return dict(side=side, offset_mm=offset_mm, mass_kg=M, com_h_mm=float(com[2] * 1e3),
                shift_deg=math.degrees(a), tau_ankle=float(t0[0]), tau_hip=float(t0[1]),
                give_ankle_deg=math.degrees(give[0]), give_hip_deg=math.degrees(give[1]),
                give_deg=math.degrees(give.sum()), k_grav=float(Gr[0, 0]),
                margin=float(np.linalg.eigvalsh(np.diag(kp) - 0.5 * (Gr + Gr.T))[0]))


PLAY = "play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0"
PLANTS = {"rigid": {}, "B": dict(terms=PLAY), "D": dict(terms="sag_L=6.4,sag_R=2.9"),
          "E": dict(series="L_hip=10.3,L_ankle=11.3")}


def main():
    legs = "bimo_biped_v6legs_meas_sole.xml"
    bodies = [("legs", os.environ.get("RUN", "robot_legs_prec16_f075_js20_s128r24"), legs),
              ("armed", os.environ.get("ARMED_RUN", "robot_v9_walk_b1_labc_s128r24"),
               os.environ.get("ARMED_XML", "bimo_biped_v6ar_meas.xml"))]
    import paths
    rows = []
    print("| body | plant | stance | CoM outboard mm | kg | CoM h mm | tau ankle / hip N m | give ankle + hip = total deg "
          "| k_grav | margin N m/rad |\n|---|---|---|---|---|---|---|---|---|---|")
    for name, run, xml in bodies:
        G.simh.ESA._xml = lambda cfg, x=paths.resolve_plant(xml): x
        for pn, p in PLANTS.items():
            env = build(run, **p)
            for side in "LR":
                for off in (0.0, 9.0):
                    r = dict(body=name, plant=pn, **statics(env, side, off))
                    rows.append(r)
                    print(f"| {name} | {pn} | {side} | {off:g} | {r['mass_kg']:.3f} | {r['com_h_mm']:.0f} | "
                          f"{r['tau_ankle']:+.2f} / {r['tau_hip']:+.2f} | {r['give_ankle_deg']:+.2f} "
                          f"{r['give_hip_deg']:+.2f} = {r['give_deg']:+.2f} | {r['k_grav']:.1f} | {r['margin']:+.1f} |")
    if len(sys.argv) > 1:
        json.dump(rows, open(sys.argv[1], "w"), indent=1)


if __name__ == "__main__":
    main()
