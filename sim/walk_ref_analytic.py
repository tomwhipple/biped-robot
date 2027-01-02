"""Analytic walking reference for the torso-v9 armed body (#417, 2026-12-22).

The get-up on this body was solved as "an analytic sequence that stands open loop, recorded,
then a residual policy on top" (getup_ref_analytic.py, train_mjx --rise-ref-residual). This is
the same structure for walking: a parametric gait generator, planned in task space and turned
into the 12 leg-joint targets by the leg's analytic IK (the math of v6_kin.leg_ik /
pose_from_feet, written once for numpy and jax: `xp`), indexed by the env's own gait clock
(phase, gait frequency) and command (vx, vy, wz).

The gait (all lengths in m, the ankle-roll points relative to the torso origin, level heading
frame; the policy's phase convention: the LEFT foot swings while sin(phase) > 0):

  timing     each half cycle is a step: double support (DS) for `ds` of it, centred on phase 0
             (R lands at -ds pi/2, L lifts at +ds pi/2) and on phase pi (L lands, R lifts); the
             swing in between, (1 - ds) / (2 f) s.
  lateral    the zero-moment point (ZMP) sits `zmp_in` inboard of the stance sole's centre in
             single support and moves across in DS: a trapezoid. The centre of mass (CoM) is the
             periodic linear-inverted-pendulum (LIPM) answer to it, harmonic by harmonic:
             com_k = zmp_k / (1 + (k w Tc)^2), w = 2 pi f, Tc = sqrt(z_com / g); the pelvis
             carries com / kappa_y (the legs move less than the trunk). `sway_gain` scales it,
             `sway_lead` advances it (the servo chain's delay).
  sagittal   the stance foot sweeps back under the body at the commanded speed (uniform), plus
             `zmp_x_beta` times the LIPM correction that holds the ZMP on the stance sole's centre
             in single support (the same harmonic filter on the step's sawtooth). The swing foot
             returns on a minimum-jerk profile. The CoM sits `com_x` ahead of the sole centre at
             stand (solved on the plant's kinematics: the trunk offset), the torso pitched
             forward by `pitch`.
  lift       sin^2 of the swing's progress, apex `lift_slow` for a slow command down to `lift` at
             the largest (the knee's 180 deg/s budget is shared by the lift and the stride). The
             swing ankle is capped at +-38 deg (`ankle_max`: the +-40 policy range less 2): in the
             air that tips the toe down a few degrees; a stance foot never needs it (limits()).
  sag        the foot-off sag (walker_env footoff_sag, measured on the robot): the stance leg's
             roll joints pushed back by `sag_L` / `sag_R` deg x its load share (feed-forward).
  sidestep   the stance foot sweeps sideways, offset outward by half the sweep (the leading foot
             steps out, the trailing one closes to the nominal width, never across).
  turn       each sole yaws about the body centre (hip yaw), toe-out by half the sweep.
  crouch     the pelvis `drop` below straight legs while walking, `stand_drop` at stand.
  arms       not part of the reference: the env holds them at the folded rest (held_joints).

Transitions: an engagement state e = (sway, step), both 0..1. A walk command first brings the
sway (and the crouch) in over `t_sway_on` s, then the step (stride, lift) over `t_step_on` s; a
stop takes the step out over `t_step_off`, then the sway over `t_sway_off`. The command the
generator uses is first-order filtered (`t_cmd`). Saturation: one scale on (vx, vy, wz) so each
stays within its max (`vx_max`, `vx_back`, `vy_max`, `wz_max`), the command's direction kept.

Feedback (optional, `--feedback`; fb_step): what a firmware could run on the IMU. The tilt (pitch,
roll from the up vector) relative to a baseline that adapts while standing and freezes while
stepping (the mount error and the stand's own lean drop out), plus Tc x the gyro rate, low-passed
or not ("capture tilt"); it drives the stance ankles' pitch (fb_ka) and roll (fb_kr) and the torso
pitch (fb_kh, against the lean). Foot placement from it (fb_kx / fb_ky) is implemented but off:
it made every grid worse (docs/design-v6/2026-12-22-walk-ref-analytic.md).

Evaluated the same way in numpy (the CPU env, this module's runs) and jax (env_mjx): ref_q(K,
phase, freq, cmd3, eng2, xp). K is a dict of constants made once from the parameters and the
plant (make_consts) and stored in the reference npz (load_consts), so the envs never re-derive
physics.

    E="CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl"
    env $E .venv/bin/python sim/walk_ref_analytic.py nominal [--feedback]   # one walk, clean plant
    env $E .venv/bin/python sim/walk_ref_analytic.py limits                 # joint demands per command
    env $E .venv/bin/python sim/walk_ref_analytic.py grid --s0 3000 [--feedback]   # 64 referee draws
        [--chain sts2026:8]   # + the measured servo dead time and lag the default referee leaves out
        [--chain measured]    # ... or eval_precision's --servo-chain (measured, factory, train-slow, ...)
        [--via-env]           # the env's own walk_ref (the recorded npz) at a zero action
    env $E .venv/bin/python sim/walk_ref_analytic.py lean | audit
    env $E .venv/bin/python sim/walk_ref_analytic.py film --out F.png --view side|front
    env $E .venv/bin/python sim/walk_ref_analytic.py record --out sim/walk_ref_v6ar.npz
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, ROOT)

G = 9.81
# the arms' folded rest (mjx/robot_plant.HOLD_DEG): the reference's statics are solved with it
HOLD_DEG = {"neck_yaw": 0.0, "L_shoulder": -15.0, "L_elbow": -95.0, "R_shoulder": -15.0, "R_elbow": -95.0}
JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll")
LEG_JOINTS = tuple(f"{s}_{j}" for s in "LR" for j in JOINTS)
N_HARM = 7          # odd harmonics kept in the lateral sway (1, 3, ..., 13); sagittal: 1..N_HARM

# The gait's parameters (see the module docstring). The defaults are the chosen gait
# (docs/design-v6/2026-12-22-walk-ref-analytic.md section 2 gives the reason for each).
PARAMS = dict(
    ds=0.1,              # double-support fraction of each step
    drop=0.0225,         # pelvis below straight legs while walking, m
    stand_drop=0.0,      # ... at stand (straight legs: the policy's default pose)
    pitch=0.0,           # torso forward pitch while walking, rad
    com_x=0.0,           # CoM ahead of the sole centre at stand (walking crouch), m
    y_foot=0.0,          # ankle points this much wider than the hips (each side), m
    zmp_in=0.012,        # single-support ZMP this far inboard of the stance sole centre, m
    sway_gain=0.85,      # x the LIPM sway
    sway_lead=0.0,       # rad of phase the sway leads the step timing
    zmp_x_beta=0.5,      # 0: uniform trunk speed; 1: ZMP held on the sole centre in single support
    lift=0.02,           # swing apex at the largest command, m (ankle point above its stance height)
    lift_slow=0.03,      # ... at a slow one (the cube of the command's fraction of its max between)
    sag_L=3.0, sag_R=0.0,  # foot-off sag feed-forward per STANCE side, deg (walker_env footoff_sag)
    sag_ankle_share=0.3,    # ... its share at the ankle roll (the rest at the hip roll)
    swing_match=0.0,     # 1: the swing foot leaves / lands at the stance sweep's speed; 0: min-jerk at rest
    ankle_max=0.6632,    # |ankle pitch| cap, rad (38 deg: the +-40 policy range less 2 deg). In swing
                         # the cap tips the toe down (the foot is in the air); stance must not need it
                         # (limits() reports the stance demand unclipped)
    vx_max=0.15,         # m/s forward: the knee's 180 deg/s at f 0.7-0.8 (`limits`); a faster command
                         # walks at this (saturate)
    vx_back=0.10,        # m/s backward
    vy_max=0.10,         # m/s sideways (reach: 0.107)
    wz_max=0.70,         # rad/s (hip yaw speed: 1.37)
    t_sway_on=0.7, t_step_on=0.5, t_step_off=0.3, t_sway_off=0.6,   # engagement ramps, s
    t_cmd=0.25,          # command filter time constant, s
    # -- the optional feedback (--feedback; fb_step): the IMU's tilt relative to its stand value
    # (the baseline adapts while the step is off, frozen while stepping: the mount error and the
    # stand's own lean drop out) and the gyro's rate, combined capture-point style
    # (dev + Tc rate), drive the swing foot's landing spot, the stance ankles and the torso pitch
    fb_kx=0.0,           # sagittal foot placement, x z_com (m per rad of capture tilt); 0: it hurt
    fb_ky=0.0,           # lateral foot placement, same
    # the three gains: 0.5 (tuned on the referee's env, which has no servo dead time) went unstable
    # with the measured 60 ms dead time + lag (walk-ref record section 5.1); 0.25 holds on every chain
    fb_ka=0.25,          # stance ankle pitch, rad per rad (toe down when falling forward)
    fb_kr=0.25,          # stance ankle roll, rad per rad
    fb_kh=0.25,          # torso pitch, rad per rad of tilt (the hip strategy, against the lean)
    fb_tau=1.0,          # baseline time constant at stand, s
    fb_tau_walk=0.0,     # ... while stepping (0: frozen)
    fb_lp=0.0,           # low-pass on the capture tilt, s (0: none)
    fb_dx_max=0.04, fb_dy_max=0.03, fb_a_max=0.15,   # clips: m, m, rad
    stand_band=0.05,     # |cmd| above this is "moving" (the env's cmd_stand_band: its clock's gate)
)


def smoothstep(x, xp=np):
    x = xp.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def min_jerk(u, xp=np):
    u = xp.clip(u, 0.0, 1.0)
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


# --------------------------------------------------------------------------- constants
def _trapezoid_coefs(ds, n=N_HARM):
    """odd sine coefficients of the unit trapezoid wave: +1 on [ds pi/2, pi - ds pi/2], linear
    across the DS windows centred on 0 and pi, odd and half-wave symmetric"""
    a = 0.5 * math.pi * ds
    ks = np.arange(1, 2 * n, 2, dtype=float)
    if a <= 0.0:
        return ks, 4.0 / (math.pi * ks)
    return ks, 4.0 / (math.pi * ks) * np.sin(ks * a) / (ks * a)


def _sawtooth_coefs(ds, n=N_HARM, m=4096):
    """the step's sagittal ZMP relative to uniform body motion, for a stride of 1 per step, as a
    Fourier series in theta = 2 phase (DS centred on theta 0): in single support the ZMP stays on
    the stance sole while the body passes it at constant speed (the body is over the sole at
    mid-stance, theta +-pi); in DS it moves to the next sole, 1 ahead. Odd, zero mean.
    Returns (k, a_k, b_k): rel(theta) = sum a_k cos(k theta) + b_k sin(k theta) (a_k ~ 0)."""
    th = (np.arange(m) + 0.5) / m * 2 * np.pi - np.pi
    a = math.pi * ds                                            # DS half-width in theta
    if a > 0:
        zmp = np.clip((th + a) / (2 * a), 0.0, 1.0)             # old sole 0 -> new sole 1 across the DS
    else:
        zmp = (th > 0).astype(float)
    body = th / (2 * np.pi) + 0.5                               # over the old sole at -pi, the new at +pi
    rel = zmp - body
    rel = rel - rel.mean()
    ks = np.arange(1, n + 1, dtype=float)
    ak = np.array([2.0 * np.mean(rel * np.cos(k * th)) for k in ks])
    bk = np.array([2.0 * np.mean(rel * np.sin(k * th)) for k in ks])
    return ks, ak, bk


def plant_statics(P, xml=None):
    """the plant's numbers the gait needs, from its kinematics with the arms at the folded rest:
    CoM height at the walking crouch, kappa (CoM shift per pelvis shift, feet planted), and the
    trunk x offset that puts the stand CoM `com_x` ahead of the sole centre"""
    import mujoco
    import paths
    xml = xml or paths.resolve_plant("bimo_biped_v6ar_meas_sole.xml")
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    geo = geometry()
    names = [m.joint(j).name for j in range(m.njnt)]

    def com_rel(pel_x, pel_y, drop, pitch):
        """CoM relative to the midpoint of the two sole centres, feet at nominal stance"""
        fz = geo["z_ankle0"] + drop
        feet = [np.array([-pel_x, s * (geo["hip_sep"] / 2 + P["y_foot"]) - pel_y, fz]) for s in (1.0, -1.0)]
        q = np.zeros(12)
        for i, (s, f) in enumerate(zip((1.0, -1.0), feet)):
            q[6 * i:6 * i + 6] = _ik_np(geo, f, s, 0.0, pitch)
        d.qpos[:] = 0.0
        d.qpos[2] = 1.0
        d.qpos[3:7] = [math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]
        for j, nm in enumerate(LEG_JOINTS):
            d.qpos[m.joint(nm).qposadr[0]] = q[j]
        for nm, v in HOLD_DEG.items():
            if nm in names:
                d.qpos[m.joint(nm).qposadr[0]] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        com = d.subtree_com[0].copy()
        gl, gr = m.geom("L_sole").id, m.geom("R_sole").id
        sole = 0.5 * (d.geom_xpos[gl] + d.geom_xpos[gr])
        sole[2] -= m.geom_size[gl][2]                       # the sole's bottom face
        return com - sole

    drop, pitch = P["drop"], P["pitch"]
    # trunk offset for com_x (fixed point on x)
    xt = 0.0
    for _ in range(30):
        c = com_rel(xt, 0.0, drop, pitch)
        err = P["com_x"] - c[0]
        xt += err
        if abs(err) < 1e-7:
            break
    c0 = com_rel(xt, 0.0, drop, pitch)
    eps = 0.005
    kx = (com_rel(xt + eps, 0.0, drop, pitch)[0] - com_rel(xt - eps, 0.0, drop, pitch)[0]) / (2 * eps)
    ky = (com_rel(xt, eps, drop, pitch)[1] - com_rel(xt, -eps, drop, pitch)[1]) / (2 * eps)
    # the same at the stand crouch (no pitch): its own trunk offset, so stand and walk both hold com_x
    xs = 0.0
    for _ in range(30):
        c = com_rel(xs, 0.0, P["stand_drop"], 0.0)
        err = P["com_x"] - c[0]
        xs += err
        if abs(err) < 1e-7:
            break
    z_com = float(c0[2])
    return dict(x_trunk=float(xt), x_trunk_stand=float(xs), kappa_x=float(kx), kappa_y=float(ky),
                z_com=z_com, mass=float(m.body_subtreemass[0]))


def geometry():
    """leg geometry of the v6 body (gen_plant_v6.DesignParams; == the v9 armed plant: the test
    checks it by forward kinematics on bimo_biped_v6ar_meas_sole.xml)"""
    from gen_plant_v6 import DesignParams
    p = DesignParams()
    return dict(hip_sep=p.hip_sep, hip_z=p.hip_z, d_yaw_roll=p.d_yaw_roll, d_roll_pitch=p.d_roll_pitch,
                thigh=p.thigh, shank=p.shank, d_ankle=p.d_ankle, roll_h=p.roll_h,
                foot_y_off=p.foot_y_off, foot_len=p.foot_len, foot_w=p.foot_w,
                foot_cx=p.foot_toe - p.foot_len / 2,
                # ankle-roll point below the torso origin with straight legs
                z_ankle0=-(p.hip_z * 0 + p.d_yaw_roll + p.d_roll_pitch + p.thigh + p.shank + p.d_ankle))


def make_consts(P=None, xml=None):
    """everything ref_q needs, as plain floats / small float64 arrays"""
    P = dict(PARAMS, **(P or {}))
    geo = geometry()
    st = plant_statics(P, xml)
    Tc = math.sqrt(st["z_com"] / G)
    ks, bk = _trapezoid_coefs(P["ds"])
    kx, ax, bx = _sawtooth_coefs(P["ds"])
    # the lateral ZMP target in single support: the stance sole centre, `zmp_in` inboard
    zmp_y = geo["hip_sep"] / 2 + P["y_foot"] + geo["foot_y_off"] - P["zmp_in"]
    K = dict(P)
    K.update(geo)
    K.update(st)
    K.update(Tc=Tc, zmp_y=zmp_y, ky_h=ks, by_h=bk, kx_h=kx, ax_h=ax, bx_h=bx)
    return K


# --------------------------------------------------------------------------- IK (xp-generic)
def leg_ik(K, v, side, yaw, sole_pitch, xp=np):
    """v6_kin.leg_ik + pose_from_feet for one leg, vectorised over leading dims: v (..., 3) is the
    ankle-roll point in the PELVIS frame (torso origin), side +1 L / -1 R, yaw the foot's yaw
    relative to the pelvis (the hip yaw joint), sole_pitch the sole's pitch relative to the
    pelvis (+ toe down). The forward knee. Out of reach is clipped to the straight leg."""
    hx, hy, hz = 0.0, side * K["hip_sep"] / 2, K["hip_z"]
    rx, ry, rz = v[..., 0] - hx, v[..., 1] - hy, v[..., 2] - hz
    c, s = xp.cos(yaw), xp.sin(yaw)
    dx = c * rx + s * ry                    # Rz(-yaw) into the yawed leg frame
    dy = -s * rx + c * ry
    dz = rz + K["d_yaw_roll"]               # from the hip roll axis point
    phi = xp.arctan2(dy, -dz)
    rho = xp.sqrt(dy * dy + dz * dz)
    px = dx
    pz = -rho + K["d_ankle"] + K["d_roll_pitch"]
    L1, L2 = K["thigh"], K["shank"]
    D = xp.sqrt(px * px + pz * pz)
    D = xp.clip(D, abs(L1 - L2) + 1e-6, L1 + L2 - 1e-9)
    alpha = xp.arctan2(px, -pz)
    gamma = xp.arccos(xp.clip((L1 * L1 + D * D - L2 * L2) / (2 * L1 * D), -1.0, 1.0))
    beta = math.pi - xp.arccos(xp.clip((L1 * L1 + L2 * L2 - D * D) / (2 * L1 * L2), -1.0, 1.0))
    q_hip = -(alpha + gamma)
    q_knee = -beta
    q_ankle = sole_pitch + q_knee - q_hip
    yaw = yaw + 0.0 * phi
    return xp.stack([yaw, phi, q_hip, q_knee, q_ankle, -phi], axis=-1)


def _ik_np(geo, foot, side, yaw, pitch):
    """one leg, numpy, level heading frame foot point -> joints with the pelvis pitched by `pitch`"""
    c, s = math.cos(pitch), math.sin(pitch)
    f = np.asarray(foot, float)
    vp = np.array([c * f[0] - s * f[2], f[1], s * f[0] + c * f[2]])    # Ry(-pitch) f
    return np.asarray(leg_ik(geo, vp, side, yaw, -pitch, np))


# --------------------------------------------------------------------------- the reference
def eng_step(K, eng, moving, dt, xp=np):
    """the engagement state's update for one control tick: sway in first, then the step; out in
    the reverse order. eng (..., 2), moving (...) bool / 0-1"""
    s, l = eng[..., 0], eng[..., 1]
    s_up = xp.minimum(s + dt / K["t_sway_on"], 1.0)
    l_up = xp.where(s >= 1.0, xp.minimum(l + dt / K["t_step_on"], 1.0), l)
    l_dn = xp.maximum(l - dt / K["t_step_off"], 0.0)
    s_dn = xp.where(l <= 0.0, xp.maximum(s - dt / K["t_sway_off"], 0.0), s)
    mv = moving > 0.5 if not isinstance(moving, bool) else moving
    return xp.stack([xp.where(mv, s_up, s_dn), xp.where(mv, l_up, l_dn)], axis=-1)


def cmd_step(K, cmdf, cmd3, dt, xp=np):
    """first-order filter on the command the generator walks to"""
    k = 1.0 - math.exp(-dt / K["t_cmd"]) if K["t_cmd"] > 0 else 1.0
    if K.get("v10"):                                    # v10: the sideways speed comes in slower
        k = xp.array([k, 1.0 - math.exp(-dt / K["t_cmd_y"]), k])
    return cmdf + k * (cmd3 - cmdf)


def is_moving(K, cmd3, xp=np):
    b = K["stand_band"]
    return (xp.abs(cmd3[..., 0]) > b) | (xp.abs(cmd3[..., 1]) > b) | (xp.abs(cmd3[..., 2]) > b)


def saturate(K, cmd3, xp=np):
    """one scale on (vx, vy, wz) keeps the sum of their fractions of each max within 1 (a
    combined command shares the legs' reach and speed: each axis' limit was found alone); the
    direction is kept"""
    vx, vy, wz = cmd3[..., 0], cmd3[..., 1], cmd3[..., 2]
    vxm = xp.where(vx >= 0.0, K["vx_max"], K["vx_back"])
    if K.get("v10"):
        r = reach10(K, vx, vy, wz, xp)
    else:
        r = xp.abs(vx) / vxm + xp.abs(vy) / K["vy_max"] + xp.abs(wz) / K["wz_max"]
    sc = 1.0 / xp.maximum(r, 1.0)
    return vx * sc, vy * sc, wz * sc


def reach10(K, vx, vy, wz, xp=np):
    """v10's use of the reach by a combined command, 1 at the limit: the sat_p-norm of the fractions of each axis's
    max (1: the sum, v1-v9's rule and v10's; 2: an ellipsoid, v10r), the turn's weighted by wz_share, and at least
    the turn's own fraction. Forward alone and a turn in place give v7's value exactly"""
    vxm = xp.where(vx >= 0.0, K["vx_max"], K["vx_back"])
    a, b, c = xp.abs(vx) / vxm, xp.abs(vy) / K["vy_max"], xp.abs(wz) / K["wz_max"]
    p, d = K["sat_p"], K["wz_share"] * c
    if p == 1.0:
        r = a + b + d
    elif p == 2.0:
        r = xp.sqrt(a * a + b * b + d * d)
    else:
        r = (a ** p + b ** p + d ** p) ** (1.0 / p)
    return xp.maximum(r, c)


def _wrap(a, xp=np):
    return xp.mod(a + math.pi, 2 * math.pi) - math.pi


def trap_wave(K, phase, xp=np):
    """the unit trapezoid of the step timing: +1 while L swings (R alone on the floor), -1 while R
    swings, linear across the double supports"""
    a = 0.5 * math.pi * K["ds"]
    p = _wrap(phase, xp)
    s = xp.where(p >= 0.0, 1.0, -1.0)
    ap = xp.abs(p)
    m = xp.minimum(ap, math.pi - ap)                # distance to the nearest DS centre (0 or pi)
    return s * (xp.clip(m / a, 0.0, 1.0) if a > 0 else 1.0 + 0.0 * m)


def sway_profile(K, phase, freq, xp=np):
    """the pelvis' lateral offset at phase (before the engagement gain): toward the stance foot"""
    w = 2 * math.pi * xp.maximum(freq, 0.3)
    ph = phase + K["sway_lead"]
    tot = 0.0
    for i in range(len(K["ky_h"])):
        k = float(K["ky_h"][i])
        tot = tot + float(K["by_h"][i]) * xp.sin(k * ph) / (1.0 + (k * w * K["Tc"]) ** 2)
    # L swings for sin(phase) > 0: the CoM goes over the right sole (-y)
    return -K["sway_gain"] * K["zmp_y"] * tot / K["kappa_y"]


def surge_profile(K, phase, freq, stride, xp=np):
    """the pelvis' fore-aft offset from uniform motion (LIPM share zmp_x_beta) for a step of
    `stride` m: periodic per step (theta = 2 phase)"""
    w2 = 4 * math.pi * xp.maximum(freq, 0.3)
    th = 2.0 * phase
    tot = 0.0
    for i in range(len(K["kx_h"])):
        k = float(K["kx_h"][i])
        g = 1.0 / (1.0 + (k * w2 * K["Tc"]) ** 2)
        # the CoM's deviation = the ZMP's harmonic x the LIPM gain, minus the ZMP itself is the
        # pendulum's lead: com_k = zmp_k g_k (the body path relative to uniform motion)
        tot = tot + g * (float(K["ax_h"][i]) * xp.cos(k * th) + float(K["bx_h"][i]) * xp.sin(k * th))
    return K["zmp_x_beta"] * stride * tot / K["kappa_x"]


def swing_u(K, phase, xp=np):
    """per leg (L, R): (swinging (..., 2) bool, swing progress u (..., 2) 0..1)"""
    ds = K["ds"]
    a0 = 0.5 * math.pi * ds
    sw, us = [], []
    for off in (0.0, math.pi):
        psi = _wrap(phase + off, xp)
        sw.append((psi >= a0) & (psi <= math.pi - a0))
        us.append(xp.clip((psi - a0) / (math.pi * (1.0 - ds)), 0.0, 1.0))
    return xp.stack(sw, axis=-1), xp.stack(us, axis=-1)


def ref_feet(K, phase, freq, cmd3, eng, xp=np, fb=None):
    """task space: per leg (L, R) the ankle-roll point (level heading frame, torso origin) and
    the foot yaw; plus the pelvis pitch. Returns (pos (..., 2, 3), yaw (..., 2), pitch (...)).
    fb: the feedback's outputs (fb_out), or None"""
    gs = smoothstep(eng[..., 0], xp)
    gl = smoothstep(eng[..., 1], xp)
    vx, vy, wz = saturate(K, cmd3, xp)
    # the swing apex: `lift_slow` for a slow command, down to `lift` at the largest (the knee's speed
    # budget is shared between the lift and the stride): r = the command's fraction of its max
    vxm = xp.where(vx >= 0.0, K["vx_max"], K["vx_back"])
    if K.get("v10"):
        r = reach10(K, vx, vy, wz, xp)
    else:
        r = xp.abs(vx) / vxm + xp.abs(vy) / K["vy_max"] + xp.abs(wz) / K["wz_max"]   # as saturate: <= 1
    lift_amp = K["lift_slow"] - (K["lift_slow"] - K["lift"]) * xp.clip(r, 0.0, 1.0) ** 3
    f = xp.maximum(freq, 0.3)
    ds = K["ds"]
    a0 = 0.5 * math.pi * ds
    t_st = (1.0 + ds) / (2.0 * f)                     # stance duration
    Sx, Sy, Sw = vx * t_st * gl, vy * t_st * gl, wz * t_st * gl
    stride = vx / (2.0 * f) * gl                       # body travel per step
    drop = K["stand_drop"] + (K["drop"] - K["stand_drop"]) * gs
    xt = K["x_trunk_stand"] + (K["x_trunk"] - K["x_trunk_stand"]) * gs
    pitch = K["pitch"] * gs
    if fb is not None:
        pitch = pitch + fb["pitch"]
    oy = sway_profile(K, phase, f, xp) * gs
    ox = surge_profile(K, phase, f, stride, xp)
    if K.get("v10"):
        # v10: the crouch deepens with the sideways speed (a wide stance straightens the knee), the trunk offset
        # with it (linear in the crouch, from the stand's to the walk's)
        dv = K["drop_vy"] * xp.clip(xp.abs(vy) / K["vy_max"], 0.0, 1.0) * gl
        drop = drop + dv
        xt = xt + (K["x_trunk"] - K["x_trunk_stand"]) * dv / (K["drop"] - K["stand_drop"])
        # v10: the weight shift follows the feet a sidestep moves: the stance sole sits |Sy| / 2 further out on
        # average (a wider trapezoid) and passes the body sideways (the sagittal surge's law, with vy's stride)
        oy = oy * (1.0 + K["sw_vy"] * 0.5 * xp.abs(Sy) / K["zmp_y"])
        oy = oy + (surge_profile(dict(K, zmp_x_beta=K["zmp_y_beta"], kappa_x=K["kappa_y"]), phase, f,
                                 vy / (2.0 * f) * gl, xp))
    pos, yaws = [], []
    for i, (side, off) in enumerate(((1.0, 0.0), (-1.0, math.pi))):
        psi = _wrap(phase + off, xp)
        swing = (psi >= a0) & (psi <= math.pi - a0)
        u = xp.clip((psi - a0) / (math.pi * (1.0 - ds)), 0.0, 1.0)
        w = xp.mod(psi - (math.pi - a0), 2 * math.pi) / (math.pi * (1.0 + ds))
        # the swing foot leaves and lands at the stance sweep's speed (zero speed over the ground),
        # accelerations zero at both ends: a quintic, -1/2 -> +1/2
        r = K["swing_match"] * (1.0 - ds) / (1.0 + ds)
        xi =xp.where(swing, -0.5 - r * u + (1.0 + r) * min_jerk(u, xp), 0.5 - xp.clip(w, 0.0, 1.0))
        lift = xp.where(swing, lift_amp * gl * xp.sin(math.pi * u) ** 2, 0.0)
        if fb is not None and "lift" in fb:             # v2: the halt's brace scales the lift
            lift = lift * fb["lift"]
        yaw = Sw * xi + side * 0.5 * xp.abs(Sw)
        y0 = side * (K["hip_sep"] / 2 + K["y_foot"])
        cy, sy = xp.cos(yaw), xp.sin(yaw)
        bx, by = -sy * y0, cy * y0                     # Rz(yaw) (0, y0): the sole yaws about the body centre
        x = bx - xt + Sx * xi - ox
        y = by + Sy * xi + side * 0.5 * xp.abs(Sy) - oy
        if fb is not None:
            x = x + fb["foot"][..., i, 0]
            y = y + fb["foot"][..., i, 1]
        z = K["z_ankle0"] + drop + lift + 0.0 * x
        pos.append(xp.stack([x, y, z], axis=-1))
        yaws.append(yaw)
    return xp.stack(pos, axis=-2), xp.stack(yaws, axis=-1), pitch


def ref_q(K, phase, freq, cmd3, eng, xp=np, clip=True, fb=None):
    """the 12 leg-joint targets (L hip_yaw .. ankle_roll, then R), rad. clip: the ankle pitch
    capped at +-ankle_max (in swing that tips the toe down). fb: fb_out(...) or None"""
    pos, yaws, pitch = ref_feet(K, phase, freq, cmd3, eng, xp, fb)
    c, s = xp.cos(pitch), xp.sin(pitch)
    if fb is not None:
        sw, _ = swing_u(K, phase, xp)
    out = []
    for i, side in enumerate((1.0, -1.0)):
        f = pos[..., i, :]
        vp = xp.stack([c * f[..., 0] - s * f[..., 2], f[..., 1], s * f[..., 0] + c * f[..., 2]], axis=-1)
        q = leg_ik(K, vp, side, yaws[..., i], -pitch, xp)
        sag = K["sag_L"] if side > 0 else K["sag_R"]
        if sag != 0.0:
            # the foot-off sag's feed-forward: this leg's rolls pushed back by the sag expected at
            # its load share (the step's trapezoid: 1 alone on the floor, 0 in the air)
            sh = 0.5 - side * 0.5 * trap_wave(K, phase, xp) * smoothstep(eng[..., 1], xp)
            a = K["sag_ankle_share"]
            r = math.radians(sag) * sh * side
            q = xp.concatenate([q[..., :1], q[..., 1:2] + ((1.0 - a) * r)[..., None], q[..., 2:5],
                                q[..., 5:6] + (a * r)[..., None]], axis=-1)
        if fb is not None:
            st = xp.where(sw[..., i], 0.0, 1.0)
            q = xp.concatenate([q[..., :4], q[..., 4:5] + (st * fb["ankle"])[..., None], q[..., 5:6]
                                + (st * fb["ankle_roll"])[..., None]], axis=-1)
            if "ankle_leg" in fb:                       # v5: this leg's own stance-ankle trim
                q = xp.concatenate([q[..., :4], q[..., 4:5] + (st * fb["ankle_leg"][..., i])[..., None],
                                    q[..., 5:]], axis=-1)
        if clip:
            am = K["ankle_max"]
            q = xp.concatenate([q[..., :4], xp.clip(q[..., 4:5], -am, am), q[..., 5:]], axis=-1)
        out.append(q)
    return xp.concatenate(out, axis=-1)


def stance_mask(K, phase):
    """(..., 2) True where the leg (L, R) is in stance (DS included)"""
    a0 = 0.5 * math.pi * K["ds"]
    out = []
    for off in (0.0, math.pi):
        psi = _wrap(np.asarray(phase) + off, np)
        out.append(~((psi >= a0) & (psi <= math.pi - a0)))
    return np.stack(out, axis=-1)


# --------------------------------------------------------------------------- the feedback
def fb_init(shape=(), xp=np):
    """the feedback's state: tilt baseline (pitch, roll), per-foot placement offsets (x, y), and
    whether the baseline has been seeded"""
    z = xp.zeros(shape)
    return dict(base=xp.zeros(tuple(shape) + (2,)), foot=xp.zeros(tuple(shape) + (2, 2)),
                cap=xp.zeros(tuple(shape) + (2,)), seeded=z)


def tilt_of_up(up, xp=np):
    """(pitch forward +, roll right +) from the IMU's up vector (the torso z axis in a level,
    yaw-free frame: trim_kernel.up_from_quat, x forward, y left)"""
    return xp.arcsin(xp.clip(up[..., 0], -1.0, 1.0)), -xp.arcsin(xp.clip(up[..., 1], -1.0, 1.0))


def fb_step(K, s, up, gyro, phase, freq, eng, dt, xp=np):
    """one control tick of the feedback: s the state (fb_init), up the IMU up vector, gyro the
    body rates (rad/s; x roll right +, y pitch forward +), eng the engagement state.
    Returns (new state, outputs for ref_q's fb)"""
    pitch, roll = tilt_of_up(up, xp)
    tilt = xp.stack([pitch, roll], axis=-1)
    seeded = s["seeded"] > 0.5
    base = xp.where(seeded[..., None], s["base"], tilt)
    stepping = eng[..., 1] > 0.0
    tau = xp.where(stepping, K["fb_tau_walk"], K["fb_tau"])
    k = xp.where(tau > 0.0, dt / xp.maximum(tau, dt), 0.0)
    base = base + k[..., None] * (tilt - base)
    dev = tilt - base
    rate = xp.stack([gyro[..., 1], gyro[..., 0]], axis=-1)
    cap_now = dev + K["Tc"] * rate                     # capture-point tilt (rad): (pitch, roll)
    # low-passed: the gait's own per-step rocking (+-2-3 deg at the step rate) is not a fall
    kl = dt / max(K["fb_lp"], dt) if K["fb_lp"] > 0 else 1.0
    cap = xp.where(seeded[..., None], s["cap"] + kl * (cap_now - s["cap"]), cap_now * 0.0)
    gl = smoothstep(eng[..., 1], xp)
    z = K["z_com"]
    dx = xp.clip(K["fb_kx"] * z * cap[..., 0], -K["fb_dx_max"], K["fb_dx_max"]) * gl
    dy = xp.clip(-K["fb_ky"] * z * cap[..., 1], -K["fb_dy_max"], K["fb_dy_max"]) * gl
    tgt = xp.stack([dx, dy], axis=-1)                  # where the next foot should land
    sw, u = swing_u(K, phase, xp)
    # the swing foot closes the gap to the target along the min-jerk profile; a stance foot holds
    u0 = xp.clip(u - (dt * xp.maximum(freq, 0.3) * 2.0 / (1.0 - K["ds"]))[..., None], 0.0, 1.0)
    m1, m0 = min_jerk(u, xp), min_jerk(u0, xp)
    a = xp.clip((m1 - m0) / xp.maximum(1.0 - m0, 1e-6), 0.0, 1.0)
    a = xp.where(sw, a, 0.0)
    foot = s["foot"] + a[..., None] * (tgt[..., None, :] - s["foot"])
    am = K["fb_a_max"]
    out = dict(foot=foot,
               ankle=xp.clip(K["fb_ka"] * cap[..., 0], -am, am) * gl,
               ankle_roll=xp.clip(K["fb_kr"] * cap[..., 1], -am, am) * gl,
               pitch=xp.clip(-K["fb_kh"] * dev[..., 0], -am, am) * gl)
    return dict(base=base, foot=foot, cap=cap, seeded=xp.ones_like(s["seeded"])), out


def cycle(K, cmd3, freq=0.75, n=None, dt=0.02, clip=True):
    """one steady gait cycle (engagement 1) sampled every dt: (phase (n,), q (n, 12))"""
    n = n or int(round(1.0 / (freq * dt)))
    ph = _wrap(np.arange(n) * 2 * math.pi / n, np)
    q = ref_q(K, ph, freq, np.broadcast_to(np.asarray(cmd3, float), (n, 3)), np.ones((n, 2)), clip=clip)
    return ph, q


def limits(K, cmd3, freq=0.75, lo=None, hi=None, dt=0.005):
    """the reference's demands over one steady cycle (the clipped targets the robot gets):
    peak joint speed per joint (deg/s), the range used per joint (deg), the knee's least flexion
    (deg; the leg's reach), the stance ankle's demand unclipped (deg, the largest |ankle pitch|
    a stance foot needs to stay flat), the swing toe's tip-down from the ankle cap (deg) and,
    given the policy range (lo, hi rad), the least margin to it (deg)"""
    n = int(round(1.0 / (freq * dt)))
    ph, q = cycle(K, cmd3, freq, n=n, dt=dt)
    _, qu = cycle(K, cmd3, freq, n=n, dt=dt, clip=False)
    st = stance_mask(K, ph)
    dq = np.diff(np.concatenate([q, q[:1]]), axis=0) / dt
    ank_u = qu[:, [4, 10]]
    out = dict(speed=np.degrees(np.abs(dq).max(0)), qmin=np.degrees(q.min(0)), qmax=np.degrees(q.max(0)),
               knee_min_flex=float(np.degrees(-q[:, [3, 9]].max())),
               stance_ankle=float(np.degrees(np.abs(np.where(st, ank_u, 0.0)).max())),
               toe_tip=float(np.degrees(np.abs(np.where(~st, ank_u - q[:, [4, 10]], 0.0)).max())))
    if lo is not None:
        out["margin"] = float(np.degrees(min((q - lo).min(), (hi - q).min())))
    return out


# --------------------------------------------------------------------------- the envs' entry point
# The training envs (walker_env, env_mjx: --walk-ref) carry the reference's state as ONE flat
# vector per env and call wref_step once per control tick, before the action is mapped; the same
# function under numpy and jax.numpy, so the two envs cannot drift apart.
WREF_N = 14     # eng (2), cmdf (3), feedback: base (2), foot (2 x 2), cap (2), seeded (1)
WALK_REF_DEFAULT = os.path.join(HERE, "walk_ref_v6ar.npz")


def resolve_walk_ref(spec):
    """--walk-ref's value -> the npz path: 'analytic' = this module's recorded reference
    (sim/walk_ref_v6ar.npz); else a path, absolute or relative to sim/"""
    if spec in (None, "", False):
        return None
    if spec == "analytic":
        return WALK_REF_DEFAULT
    if spec == "analytic2":
        return WALK_REF_V2
    if spec == "analytic3":
        return WALK_REF_V3
    if spec == "analytic4":
        return WALK_REF_V4
    if spec == "analytic5":
        return WALK_REF_V5
    if spec == "analytic6":
        return WALK_REF_V6
    if spec == "analytic7":
        return WALK_REF_V7
    if spec == "analytic8":
        return WALK_REF_V8
    if spec == "analytic9":
        return WALK_REF_V9
    if spec == "analytic10":
        return WALK_REF_V10
    if spec == "analytic11":
        return WALK_REF_V11
    return spec if os.path.isabs(spec) else os.path.join(HERE, spec)


def env_setup(spec, act_names, gait_clock, stand_band):
    """the envs' walk_ref: (K from the npz with the env's stand band, the index of each policy
    joint in LEG_JOINTS). The policy joints must be the 12 leg joints"""
    if not gait_clock:
        raise ValueError("walk_ref needs the gait clock (its phase indexes the reference)")
    path = resolve_walk_ref(spec)
    if not os.path.exists(path):
        raise ValueError(f"walk_ref {spec!r}: no {path}")
    K = load_consts(path)
    K["stand_band"] = float(stand_band)
    names = list(act_names)
    if sorted(names) != sorted(LEG_JOINTS):
        raise ValueError(f"walk_ref needs the 12 leg joints as the policy joints, got {names}")
    return K, np.array([LEG_JOINTS.index(n) for n in names])


# the sagittal chain of each leg: the joints walk_ref_residual_pitch scales (R7, #417 section 19)
RESIDUAL_PITCH_JOINTS = ("hip_pitch", "knee", "ankle")


def residual_scale(act_names, residual, pitch=None):
    """the residual map's per-joint scale (rad per action unit) for the policy joints act_names, both envs.
    pitch None (off): the scalar residual itself, so the map is the parent's bit for bit. pitch S >= 0: an
    array, S for each leg's hip pitch, knee and ankle pitch and residual for every other joint (S 0: those
    channels do nothing). The policy's action count and order are unchanged"""
    residual = float(residual)
    if pitch is None:
        return residual
    pitch = float(pitch)
    if not residual > 0.0:
        raise ValueError("walk_ref_residual_pitch needs walk_ref_residual > 0 (the residual map)")
    if not pitch >= 0.0:
        raise ValueError("walk_ref_residual_pitch must be >= 0")
    return np.array([pitch if (n[:2] in ("L_", "R_") and n[2:] in RESIDUAL_PITCH_JOINTS) else residual
                     for n in act_names], dtype=np.float64)


# the reaction-gated pitch authority (R8, #417 section 21): the sagittal chain's residual scale is
# walk_ref_residual_pitch (S1) while walking and walk_ref_residual_pitch_react (S2) while v3's wall
# reaction is engaged, blended by the reaction's own level h: S1 + (S2 - S1) h. h is the state's
# WREF_N-th float (react_step: ramps in over rx_rise 0.2 s at a trigger, 1 for the timer's 2.5 s, out
# over rx_fall 0.5 s), as the reference uses it to blend its own command.
def residual_react_delta(act_names, residual, pitch, react):
    """the per-joint scale's increment at a full gate (rad per action unit, float64, policy order):
    react - pitch on each leg's hip pitch, knee and ankle pitch, 0 on every other joint. The scale in
    force is residual_scale(act_names, residual, pitch) + g x this (residual_react_scale)"""
    if pitch is None:
        raise ValueError("walk_ref_residual_pitch_react needs walk_ref_residual_pitch (the base pitch scale)")
    react = float(react)
    if not react >= 0.0:
        raise ValueError("walk_ref_residual_pitch_react must be >= 0")
    base = residual_scale(act_names, residual, pitch)          # validates residual and pitch
    return np.array([react - float(pitch) if (n[:2] in ("L_", "R_") and n[2:] in RESIDUAL_PITCH_JOINTS)
                     else 0.0 for n in act_names], dtype=base.dtype)


def react_gate(s):
    """the gate of the reaction-gated pitch authority, from the reference state s (..., n) after this
    tick's step: v3's reaction level h (0 walking, 1 reacting), numpy or jax"""
    return s[..., WREF_N]


def residual_react_scale(base, delta, g):
    """the residual map's per-joint scale with one env's gate g (a scalar): base + g x delta. g 0 gives
    base exactly (the R7 map); delta 0 (react == pitch) gives base for any g"""
    return base + g * delta


def wref_n(K):
    """the state size of the reference K describes: WREF_N for v1, WREF_N + WREF_V2_EXTRA for v2,
    WREF_N + WREF_V3_EXTRA for v3"""
    if K.get("v9"):
        return WREF_N + WREF_V3_EXTRA + WREF_V5_EXTRA + WREF_V6_EXTRA + WREF_V9_EXTRA
    if K.get("v6"):
        return WREF_N + WREF_V3_EXTRA + WREF_V5_EXTRA + WREF_V6_EXTRA
    if K.get("v5"):
        return WREF_N + WREF_V3_EXTRA + WREF_V5_EXTRA
    if K.get("v3"):
        return WREF_N + WREF_V3_EXTRA
    return WREF_N + (WREF_V2_EXTRA if K.get("v2") else 0)


def wref_init(shape=(), xp=np, n=None):
    return xp.zeros(tuple(shape) + (WREF_N if n is None else n,))


def wref_step(K, s, cmd3, phase, freq, up, gyro, dt, feedback=False, xp=np, arm=None, legerr=None, rng=None):
    """one control tick of the reference for an env: s (..., WREF_N) its state, cmd3 the
    command the policy sees (vx, vy, wz), phase / freq the env's gait clock (before this tick's
    advance), up / gyro the IMU (feedback only). Returns (new s, the 12 leg targets in
    LEG_JOINTS order). A version-2 K (K['v2']) runs wref_step2, a version-3 K (K['v3']) wref_step3
    (their state is wref_n(K) long); arm (..., 4): the arm servos' encoder angles (L shoulder, R
    shoulder, L elbow, R elbow; rad, as read), v3 only (v1 and v2 ignore it); legerr (..., 6): the
    pitch-chain servos' goal - reading (CAL_LEG_JOINTS order, rad), v6 only (the rest ignore it); rng (..., R):
    the forward range sensor's delivered readings (m; sim/range_sensor.py), v8 only (the rest ignore it)"""
    if K.get("v3"):
        return wref_step3(K, s, cmd3, phase, freq, up, gyro, dt, feedback, xp, arm, legerr, rng)
    if K.get("v2"):
        return wref_step2(K, s, cmd3, phase, freq, up, gyro, dt, feedback, xp)
    eng, cmdf = s[..., 0:2], s[..., 2:5]
    mv = is_moving(K, cmd3, xp)
    cmdf = cmd_step(K, cmdf, cmd3, dt, xp)
    eng = eng_step(K, eng, mv, dt, xp)
    rest = s[..., 5:]
    fb = None
    if feedback:
        lead = s.shape[:-1]
        fbs = dict(base=s[..., 5:7], foot=xp.reshape(s[..., 7:11], lead + (2, 2)), cap=s[..., 11:13],
                   seeded=s[..., 13])
        fbs, fb = fb_step(K, fbs, up, gyro, phase, freq, eng, dt, xp)
        rest = xp.concatenate([fbs["base"], xp.reshape(fbs["foot"], lead + (4,)), fbs["cap"],
                               fbs["seeded"][..., None]], axis=-1)
    q = ref_q(K, phase, freq, cmdf, eng, xp, fb=fb)
    return xp.concatenate([eng, cmdf, rest], axis=-1), q


# --------------------------------------------------------------------------- version 2
# The analytic controller v2 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 15): v1's gait
# and feedback plus reactions that use only what the robot senses (the IMU's up vector and gyro).
# A new name and npz (`analytic2`, sim/walk_ref_v6ar_v2.npz); v1 (`analytic`) is untouched: its K
# has no 'v2' key, so wref_step runs v1's code.
#   halt         walking forward, a sustained backward pitch (the tilt from the stand baseline, low-
#                passed at hb_lp, optionally + hb_kg Tc x the pitch rate) past hb_on = the forward
#                progress is blocked (a wall or furniture pushing back): the forward command is
#                ramped out and replaced by a back-off at hb_ret, the swing lift cut by hb_lift (a
#                brace), turning and sidestep kept, for hb_t s, then ramped back in (a retry); a
#                command change releases it at once; armed only after hb_arm s of stepping (the
#                walk's onset lean is not a wall)
#   catch step   (off: cs_kx 0) the capture tilt beyond a dead band moves the swing foot's landing
#                spot; measured, it made the wander and the grids worse (section 15)
#   tracking     the generator walks k x the command on the axes it under-delivers (k_vy; k_back,
#                k_wz measured and left at 1)
V2_PARAMS = dict(
    v2=1.0,
    hb_on=-1.0,          # rad: the detector under this while walking forward -> halt. -1 (57 deg): OFF, the
                         # default: measured it moved falls from the walls to the cables (section 15.2);
                         # -0.052 (-3.0 deg) is the tested setting
    hb_lp=0.3,           # s: the detector's low-pass on the pitch deviation (+ hb_kg Tc pitch rate)
    hb_kg=0.0,           # the gyro's weight in it (1: the capture tilt; 0: the tilt alone, measured best)
    hb_vmin=0.02,        # m/s: "walking forward" = the command's vx above this
    hb_arm=3.0,          # s: stepping this long (since the stand) before the halt may trigger
    hb_t=1.0,            # s: the halt's hold before a retry (re-triggered while the lean lasts)
    hb_rise=0.2,         # s: ramp in
    hb_fall=0.5,         # s: ramp out (the retry)
    hb_ret=0.05,         # m/s: back-off while halted
    hb_lift=0.7,         # 0..1: the share of the swing lift taken out while halted (1: feet stay down)
    hb_cmd_band=0.03,    # a command change (|d vx| + |d vy| + |d wz| / 5) beyond this releases the halt
    cs_kx=0.0,           # x z_com: catch-step landing offset per rad of capture tilt beyond the band (0: off)
    cs_ky=0.0,           # ... lateral
    cs_dead_x=0.10,      # rad: capture tilt dead band, sagittal
    cs_dead_y=0.10,      # rad: ... lateral
    cs_dx_max=0.06,      # m: the catch step's largest offset, sagittal
    cs_dy_max=0.03,      # m: ... lateral
    cs_halt=0.0,         # 1: the catch step only while the halt is on (scaled by h)
    k_vy=1.3,            # tracking gains: vy, backward vx, wz walked = k x the (filtered) command
    k_back=1.0,
    k_wz=1.0,
)
WREF_V2_EXTRA = 7       # the halt: level h, timer, the command at the trigger (3), the detector's low-pass, arming time
WALK_REF_V2 = os.path.join(HERE, "walk_ref_v6ar_v2.npz")


def _deadzone(c, d, xp=np):
    return xp.where(c > d, c - d, xp.where(c < -d, c + d, 0.0 * c))


def fb_step2(K, s, up, gyro, phase, freq, eng, dt, xp=np, hprev=None):
    """v2's feedback tick: v1's fb_step (baseline, capture tilt, stance ankles, torso pitch) with the
    landing spot from the dead-banded capture tilt (the catch step). Returns (state, outputs,
    the capture tilt (..., 2), the tilt deviation (..., 2))"""
    pitch, roll = tilt_of_up(up, xp)
    tilt = xp.stack([pitch, roll], axis=-1)
    seeded = s["seeded"] > 0.5
    base = xp.where(seeded[..., None], s["base"], tilt)
    stepping = eng[..., 1] > 0.0
    tau = xp.where(stepping, K["fb_tau_walk"], K["fb_tau"])
    k = xp.where(tau > 0.0, dt / xp.maximum(tau, dt), 0.0)
    base = base + k[..., None] * (tilt - base)
    dev = tilt - base
    rate = xp.stack([gyro[..., 1], gyro[..., 0]], axis=-1)
    cap_now = dev + K["Tc"] * rate
    kl = dt / max(K["fb_lp"], dt) if K["fb_lp"] > 0 else 1.0
    cap = xp.where(seeded[..., None], s["cap"] + kl * (cap_now - s["cap"]), cap_now * 0.0)
    gl = smoothstep(eng[..., 1], xp)
    z = K["z_com"]
    dx = xp.clip(K["cs_kx"] * z * _deadzone(cap[..., 0], K["cs_dead_x"], xp),
                 -K["cs_dx_max"], K["cs_dx_max"]) * gl
    dy = xp.clip(-K["cs_ky"] * z * _deadzone(cap[..., 1], K["cs_dead_y"], xp),
                 -K["cs_dy_max"], K["cs_dy_max"]) * gl
    if K["cs_halt"] > 0 and hprev is not None:         # the catch step only while halted
        dx, dy = dx * hprev, dy * hprev
    tgt = xp.stack([dx, dy], axis=-1)
    sw, u = swing_u(K, phase, xp)
    u0 = xp.clip(u - (dt * xp.maximum(freq, 0.3) * 2.0 / (1.0 - K["ds"]))[..., None], 0.0, 1.0)
    m1, m0 = min_jerk(u, xp), min_jerk(u0, xp)
    a = xp.clip((m1 - m0) / xp.maximum(1.0 - m0, 1e-6), 0.0, 1.0)
    a = xp.where(sw, a, 0.0)
    foot = s["foot"] + a[..., None] * (tgt[..., None, :] - s["foot"])
    am = K["fb_a_max"]
    out = dict(foot=foot,
               ankle=xp.clip(K["fb_ka"] * cap[..., 0], -am, am) * gl,
               ankle_roll=xp.clip(K["fb_kr"] * cap[..., 1], -am, am) * gl,
               pitch=xp.clip(-K["fb_kh"] * dev[..., 0], -am, am) * gl)
    return dict(base=base, foot=foot, cap=cap, seeded=xp.ones_like(s["seeded"])), out, cap, dev


def halt_step(K, h, tmr, ctr, xl, arm, x, cmd3, eng, dt, xp=np):
    """the halt's tick: (level h, timer, the command at the trigger (..., 3), the detector's low-pass,
    the arming time) -> their new values. x: the detector's input, the pitch deviation from the
    stand baseline (+ hb_kg Tc x the pitch rate), rad, + forward"""
    xl = xl + dt / max(K["hb_lp"], dt) * (x - xl)
    walking = eng[..., 1] > 0.5
    arm = xp.where(walking, xp.minimum(arm + dt, K["hb_arm"]), 0.0)
    trig = (xl < K["hb_on"]) & (cmd3[..., 0] > K["hb_vmin"]) & walking & (arm >= K["hb_arm"] - 0.5 * dt)
    dc = (xp.abs(cmd3[..., 0] - ctr[..., 0]) + xp.abs(cmd3[..., 1] - ctr[..., 1])
          + xp.abs(cmd3[..., 2] - ctr[..., 2]) / 5.0)
    tmr = xp.where(trig, K["hb_t"], xp.where(dc > K["hb_cmd_band"], 0.0, xp.maximum(tmr - dt, 0.0)))
    ctr = xp.where(trig[..., None], cmd3, ctr)
    h = xp.where(tmr > 0.0, xp.minimum(h + dt / K["hb_rise"], 1.0), xp.maximum(h - dt / K["hb_fall"], 0.0))
    return h, tmr, ctr, xl, arm


def wref_step2(K, s, cmd3, phase, freq, up, gyro, dt, feedback=False, xp=np):
    """v2's tick (wref_step's signature). State: v1's (WREF_N) then the halt's (WREF_V2_EXTRA): its
    level h, timer, the command at the trigger (3), the detector's low-pass, the arming time.
    Without the feedback v2 is v1's open loop with the tracking gains (the halt needs the IMU)"""
    eng, cmdf = s[..., 0:2], s[..., 2:5]
    mv = is_moving(K, cmd3, xp)
    cmdf = cmd_step(K, cmdf, cmd3, dt, xp)
    eng = eng_step(K, eng, mv, dt, xp)
    rest = s[..., 5:WREF_N]
    ext = s[..., WREF_N:WREF_N + WREF_V2_EXTRA]
    fb = None
    cmdw = cmdf
    if feedback:
        lead = s.shape[:-1]
        fbs = dict(base=s[..., 5:7], foot=xp.reshape(s[..., 7:11], lead + (2, 2)), cap=s[..., 11:13],
                   seeded=s[..., 13])
        fbs, fb, cap, dev = fb_step2(K, fbs, up, gyro, phase, freq, eng, dt, xp, hprev=ext[..., 0])
        rest = xp.concatenate([fbs["base"], xp.reshape(fbs["foot"], lead + (4,)), fbs["cap"],
                               fbs["seeded"][..., None]], axis=-1)
        x = dev[..., 0] + K["hb_kg"] * K["Tc"] * gyro[..., 1]
        h, tmr, ctr, xl, arm = halt_step(K, ext[..., 0], ext[..., 1], ext[..., 2:5], ext[..., 5], ext[..., 6], x,
                                         cmd3, eng, dt, xp)
        ext = xp.concatenate([h[..., None], tmr[..., None], ctr, xl[..., None], arm[..., None]], axis=-1)
        # the halt takes the forward command out and backs off at hb_ret (turn and sidestep kept)
        vx = cmdf[..., 0]
        vx = vx - h * (xp.maximum(vx, 0.0) + K["hb_ret"])
        cmdw = xp.concatenate([vx[..., None], cmdf[..., 1:]], axis=-1)
        fb = dict(fb, lift=1.0 - K["hb_lift"] * h)
    # the tracking gains (item D): the generator walks k x the command on the axes it under-delivers;
    # saturate() still caps the sum of the fractions
    g = xp.stack([xp.where(cmdw[..., 0] < 0.0, K["k_back"], 1.0), cmdw[..., 1] * 0.0 + K["k_vy"],
                  cmdw[..., 2] * 0.0 + K["k_wz"]], axis=-1)
    q = ref_q(K, phase, freq, cmdw * g, eng, xp, fb=fb)
    return xp.concatenate([eng, cmdf, rest, ext], axis=-1), q


# --------------------------------------------------------------------------- version 3
# The analytic controller v3 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 16): v2 (its
# feedback and tracking gains; its IMU halt stays off) with the ARM SERVOS as the wall sensor. The
# folded forearms reach furthest forward and touch a wall or furniture first; the shoulder servo,
# position-held at the rest pose, is pushed back against its hold, and its encoder (read every tick
# with the legs', the same SYNC READ) shows it. A new name and npz (`analytic3`,
# sim/walk_ref_v6ar_v3.npz); v1 and v2 untouched (their K has no 'v3' key).
#   detector     each arm servo's angle as read minus a slow baseline (EMA ad_tau, frozen while
#                reacting); a shoulder pushed BACK (ad_abs: either way; ad_el: or an elbow either way)
#                past ad_thr while stepping with a forward command, ad_arm s after the start (the
#                arms settle after power-up) -> a wall
#   reaction     back off at rx_ret for rx_back s, then turn in place at rx_wz for rx_turn s away from
#                the side whose shoulder was pushed further (right pushed -> turn left), then the
#                operator's command again (a wall still there triggers it again). Blended in and out
#                by a level h (rx_rise, rx_fall) and, back -> turn, over the back phase's last
#                rx_blend s, so no target jumps. A command without forward speed ends it at once.
V3_PARAMS = dict(
    v3=1.0,
    ad_thr=0.0061,       # rad (0.35 deg, 4 encoder ticks): an arm servo deflected this far past its baseline
    ad_abs=1.0,          # 1: a shoulder deflected either way counts (0: pushed back only)
    ad_el=0.0,           # 1: the elbows count too (either way). 0: on the robot the folded elbow rests on its
                         # fold hard stop (firmware home_pose.h: -100 deg; the plant holds -95), where a push
                         # from the front loads the stop, not the servo; measured, the elbows add nothing
    ad_tau=1.0,          # s: the arm servos' baselines (EMA of the reading), frozen while reacting
    ad_arm=4.0,          # s from the start before the detector may fire (the arms settle after a reset)
    rx_vmin=0.02,        # m/s: "walking forward" = the command's vx above this; at or below it ends the reaction
    rx_back=1.0,         # s: the back-off
    rx_turn=1.5,         # s: the turn in place after it
    rx_ret=0.05,         # m/s: back-off speed
    rx_wz=0.5,           # rad/s: the turn command (away from the pushed side)
    rx_lift=0.5,         # 0..1: the share of the swing lift taken out in the back-off (a brace)
    rx_rise=0.2,         # s: h's ramp in
    rx_fall=0.5,         # s: h's ramp out (back to the operator's command)
    rx_blend=0.2,        # s: back-off -> turn cross-fade (the back phase's last rx_blend s)
)
WREF_ARM_SERVOS = ("L_shoulder", "R_shoulder", "L_elbow", "R_elbow")    # the arm input's order
WREF_V3_EXTRA = 9       # the reaction: level h, timer, turn side; the arm servos' baselines (4); time since start; seeded
WALK_REF_V3 = os.path.join(HERE, "walk_ref_v6ar_v3.npz")

# --------------------------------------------------------------------------- version 4
# The analytic controller v4 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 22): v3 with a
# posture response at the wall. A wall contact bounces the robot backward; within 0.3 s of the touch the
# body's centre of mass is 30-50 mm behind the rear ankle, mostly because the step under way at the
# touch still lands AHEAD (v3's reaction ramps in over rx_rise 0.2 s, so that step is planned on the
# forward command). v4 commits to the back-off on the trigger tick (rx_rise one tick) and carries the
# shaping terms the section measured, all closed form from the reaction's timer (the time since the
# trigger = the reaction's full length less the timer):
#   lean     the pelvis pitched forward by pz_pitch (the hip strategy) and the trunk moved forward over
#            the feet by pz_x (both feet's targets pz_x back), x h x a window: full for the first pz_t s
#            after the (latest) trigger, out over pz_fade s. MEASURED: the lean raises the torso's pitch
#            reading but moves the centre of mass back, the shift makes falls more frequent; both 0
#   pause    the back-off starts rx_pause s after the trigger (stepping in place until then) ... MEASURED
#            worse; 0
#   ramp     ... and its speed ramps 0 -> rx_ret over rx_ramp s. MEASURED no better; 0
# No added state (v3's 23 floats); 6 parameters, the flag and v3's rx_rise overridden. A v4 K carries
# v3's keys too (the envs read the arm for any K with 'v3'); v1-v3 untouched (their K has no 'v4' key).
V4_PARAMS = dict(
    v4=1.0,
    rx_rise=0.02,        # s: h's ramp in -- one tick (v3: 0.2 s): the step under way lands on the back-off's plan
    pz_pitch=0.0,        # rad: the pelvis pitched forward while leaning (added to the feedback's pitch); 0 (measured)
    pz_x=0.0,            # m: the trunk forward over the feet while leaning (both feet's targets moved back); 0
    pz_t=1.0,            # s after the trigger: the lean's window (the back-off's length)
    pz_fade=0.3,         # s: the lean's ramp out at the window's end
    rx_pause=0.0,        # s: stepping in place after the trigger before the back-off; 0 (measured)
    rx_ramp=0.0,         # s: the back-off speed's ramp 0 -> rx_ret (0: a step, as v3); 0 (measured)
)
WALK_REF_V4 = os.path.join(HERE, "walk_ref_v6ar_v4.npz")

# --------------------------------------------------------------------------- version 5
# The analytic controller v5 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 23): v4 with the wall
# reaction's ramp-in at 0.08 s (rx_rise; v4 one tick, a 22 deg leg-target step: too harsh for the servos) and
# terms for the walk onset, all off at 0 unless the committed values below say otherwise. State: v3's 23 floats
# + WREF_V5_EXTRA (4): the time since the move began (the sway engagement left 0), the time since the step
# engagement left 0, and the two stance trims (L, R).
#   gate       (on_gate) the step engagement waits, after the sway, until the capture pitch is within on_gate
#              (the body settled over the feet), at most on_gate_t s past the sway's ramp: a state-based start
#   onset      an acceleration limit on the forward speed walked from the first step (on_a, m/s^2); over the
#              first on_t s of stepping (a window fading 1 -> 0): extra stance-ankle gain on the capture pitch
#              (on_ka) and on the pitch rate (on_kd, rad per rad/s), the trunk on_dx m forward over the feet
# Section 23 measured every term on seeds 6407-12707 and committed them all at 0: none removes the walk-onset
# fall (a per-leg pitch-chain calibration asymmetry), and each one that delays it costs falls on the training
# chain (train-slow). v5 as committed is v4 with the 0.08 s ramp-in.
#   trim       (st_k) each leg's mean torso-pitch deviation while it alone carries the body (low-pass st_tau s,
#              held otherwise) fed back on that leg's stance ankle: the per-leg sagittal error a calibration
#              offset leaves (one leg leans the body forward, the other back) is trimmed out step by step
V5_PARAMS = dict(
    v5=1.0,
    rx_rise=0.08,        # s: h's ramp in (v4: one tick; v3: 0.2 s); 0.08: the leg targets step over 4 ticks
    on_gate=0.0,         # rad: |capture pitch| under this before the first step (0: off, the timed start)
    on_gate_t=1.0,       # s: ... the longest wait past the sway's ramp
    on_t=0.0,            # s: the onset window (0: off)
    on_a=0.0,            # m/s^2: the forward speed walked <= on_a x the time since the first step (0: off)
    on_ka=0.0,           # extra stance-ankle gain on the capture pitch in the window (rad per rad)
    on_kd=0.0,           # extra stance-ankle gain on the pitch rate in the window (rad per rad/s)
    on_dx=0.0,           # m: the trunk forward over the feet in the window (both feet's targets back)
    st_k=0.0,            # the stance trim's gain on the stance ankle (rad per rad of mean deviation; 0: off)
    st_tau=1.0,          # s: the trim's low-pass while that leg is in single support
    st_max=0.06,         # rad: the trim's clip
)
WREF_V5_EXTRA = 4       # time since the move began, time since the first step, stance trims (L, R)
WALK_REF_V5 = os.path.join(HERE, "walk_ref_v6ar_v5.npz")


# --------------------------------------------------------------------------- version 6
# The analytic controller v6 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 24): v5 plus a per-leg
# calibration estimate at the stand, from the leg servos' own position error. With both soles flat the two legs'
# antisymmetric sagittal calibration error (the "rock": half the difference of the torso tilt each leg alone would
# give) cannot show as a torso tilt -- the legs fight, and each leg's servo error e = goal - encoder reading (both in
# the firmware's frame) carries it: tilt(e) = -(e_ankle - e_knee + e_hip_pitch) is that leg's goal tilt less the
# body's actual tilt, so rock = (tilt(e_L) - tilt(e_R)) / 2 whatever the lean. While the robot stands still (no
# command, sway and step engagement 0) for at least cal_t0 s, an integrator (time constant cal_tau) drives the
# estimate rock_hat to the measured residual; the leg targets carry -rock_hat x CAL_W always (the left leg's tilt
# -rock_hat, the right's +rock_hat, in thirds over hip pitch, knee and ankle pitch: a re-zero of the per-leg tilt,
# the sim's zero_offset_rock pattern reversed). Walking it holds. The envs pass the six pitch-chain errors
# (CAL_LEG_JOINTS order) as `legerr`; without them (None) the estimate holds at its value.
V6_PARAMS = dict(
    v6=1.0,
    cal_tau=0.2,         # s: the stand integrator's time constant
    cal_t0=0.3,          # s: standing still this long before it integrates (the body settled)
    cal_max=0.105,       # rad: |rock_hat| clip (6 deg)
)
WREF_V6_EXTRA = 2       # rock_hat (rad), the time standing still (s)
WALK_REF_V6 = os.path.join(HERE, "walk_ref_v6ar_v6.npz")

# --------------------------------------------------------------------------- version 7
# The analytic controller v7 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 26): v6 with the turn rate
# capped lower. No new term and no new state: a v7 K is v6's (every v3-v6 key; the envs feed it the arm and the leg
# errors; its state is v6's 29 floats) with the 'v7' marker and the overrides in V7_PARAMS_SET. v1-v6 are untouched
# (no code reads 'v7' but the name, the record and this table).
#   wz_max 0.70 -> 0.50 rad/s   section 26.3: the open-floor falls in lab_route are turns in place at the 0.6 rad/s
#                               the route steers with (2-5 s, forward pitch +15 deg); saturated at 0.5 they go
#                               8 -> 1 for R7's three students on both chains and 11 -> 4 at action 0, 64 seeds
V7_PARAMS = dict(
    v7=1.0,
)
# the committed values of earlier versions' keys that v7 changes (record --v7 applies them; --set still wins)
V7_PARAMS_SET = dict(
    wz_max=0.50,
)
WALK_REF_V7 = os.path.join(HERE, "walk_ref_v6ar_v7.npz")

# --------------------------------------------------------------------------- version 8
# The analytic controller v8 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 28): v7 plus a forward range
# sensor (sim/range_sensor.py: a VL53-class time-of-flight reading from the torso front, 50 Hz, delivered one tick
# late) as a second trigger of the existing wall reaction. No new state (v7's 29 floats); one new input, `rng`
# (..., n_rays): the readings the env delivers this tick (one ray, or a fan's left / centre / right).
#   trigger    the nearest reading below rg_x while v3's detector would listen (stepping with a forward command
#              above rx_vmin) and at least rg_arm s after the start (the arms' 4 s settling does not concern a
#              range sensor); with rg_idle 1 only while no reaction runs (a reading still under rg_x in the
#              back-off does not restart it). It sets the same timer as an arm trigger: the same back-off and turn.
#              An arm trigger on the same tick wins the side.
#   side       which way the turn goes on a range trigger: rg_side 0 = the operator's turn command's sign (left when
#              straight; section 26.4's rule), 1 = the last reaction's side (away from the last arm touch; the command's
#              sign before any reaction), 2 = alternate from the last reaction's side, 3 = the fan's longer side ray
#              (towards open space; ties and a single ray fall back to 0)
# v1-v7 are untouched: their K has no 'v8' key, and the envs pass `rng` only to a v8 K.
V8_PARAMS = dict(
    v8=1.0,
    rg_x=0.35,           # m: a reading below this is a wall ahead (section 26.4's analysis value; tuned in 28)
    rg_arm=0.0,          # s from the start before a range trigger may fire
    rg_idle=1.0,         # 1: only while no reaction runs; 0: a reading under rg_x restarts a running reaction
    rg_side=0.0,         # 0 command sign, 1 last side, 2 alternate, 3 the fan's longer side ray
)
V8_PARAMS_SET = dict()
WALK_REF_V8 = os.path.join(HERE, "walk_ref_v6ar_v8.npz")

# --------------------------------------------------------------------------- version 9
# The analytic controller v9 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 29): v8 with its own reaction for
# a RANGE trigger. v8 answers a reading under rg_x with the arm touch's reaction (back off rx_ret for rx_back s, turn
# rx_turn s); section 28 found it costs cable falls. Section 29's census: the trigger fires while the robot straddles
# a cable 0.4-0.6 m in front of a wall, and any manoeuvre there (back-off, turn, stop) steps on the cable. The lever
# is WHERE it fires, so v9 fires later (rg_x 0.25 m via V9_PARAMS_SET, v8 0.35 m: the torso is then a median 0.26 m
# past the cable, v8 0.10 m) with a short back-off (rg_back 0.3 s, v8's reaction 1 s). One new state float: the running
# reaction's source (0 an arm touch or none, 1 the range). A v9 K carries every v3-v8 key (the envs feed it the arm,
# the leg errors and the readings as v8's); v1-v8 are untouched (their K has no 'v9' key).
#   range reaction   back off rg_ret for rg_back s (0: none), then turn in place at rx_wz for rg_turn s (the same
#                    timer, blend and turn side as v8; the arm touch keeps rx_back / rx_turn / rx_ret)
#   clear            (rg_clear > 0) the range reaction's turn ends once the reading is above rg_clear (hysteresis
#                    over rg_x), after at least rg_tmin s of turning; rg_turn is then the cap
#   brace            the swing-lift cut in a range back-off is rg_lift (the arm's rx_lift); rg_tlift raises the lift
#                    in a range reaction's turn (1 + rg_tlift x h)
#   slow / steer     (rg_slow > rg_x) outside the reaction the forward command is scaled by (reading - rg_x) /
#                    (rg_slow - rg_x) clipped to [0, 1], and rg_steer x (1 - that) rad/s of turn is added the
#                    command's way (left when straight): steer before the trigger
V9_PARAMS = dict(
    v9=1.0,
    rg_back=0.3,         # s: a range reaction's back-off (v8: rx_back 1.0); 0: none, it turns in place at once
    rg_ret=0.05,         # m/s: its back-off speed (v8: rx_ret)
    rg_turn=1.5,         # s: its turn in place (v8: rx_turn); with rg_clear the longest turn
    rg_clear=0.0,        # m: > 0: the range turn ends once the reading is above this (0: the full rg_turn)
    rg_tmin=0.3,         # s: ... but not before it has turned this long
    rg_lift=0.5,         # 0..1: the swing lift's cut in a range back-off (v8: rx_lift)
    rg_tlift=0.0,        # the swing lift x (1 + rg_tlift h) in a range reaction's turn (0: as walking)
    rg_slow=0.0,         # m: > rg_x: the forward command scaled down from this reading to rg_x (0: off)
    rg_steer=0.0,        # rad/s: the turn added while slowing, x (1 - the scale)
)
V9_PARAMS_SET = dict(
    rg_x=0.25,           # m: the range trigger (v8 0.35): fire once the robot is past a cable laid before a wall
)
WREF_V9_EXTRA = 1       # the running reaction's source: 0 arm (or none), 1 range
WALK_REF_V9 = os.path.join(HERE, "walk_ref_v6ar_v9.npz")

# --------------------------------------------------------------------------- version 10
# The analytic controller v10 (docs/design-v6/2026-12-31-walk-v10-reach.md): v7 (no range sensor: a v10 K has no
# 'v8' / 'v9' key) with sideways and combined commands put right. No new state (v7's 29 floats). A command with
# vy 0 and wz 0, forward, is v7's bit for bit.
#   weight shift  v1-v9 size the lateral weight shift for the nominal stance. A sidestep moves the stance foot up to
#                 a whole sweep further out, so the body stayed inboard of it, the closing foot came down early and
#                 was dragged: sidesteps lost over half their speed and, with a forward speed, each closing step
#                 turned the robot. sw_vy widens the shift by that share of the stance foot's mean extra offset
#                 (|Sy| / 2); zmp_y_beta adds the sagittal surge's law to the sideways sweep
#   onset / stop  the filtered vy stays 0 until the first step and comes in over t_cmd_y (v7: t_cmd, saturated
#                 before the first step): the wider shift tipped the robot in the first two steps without it. A stop
#                 out of a sidestep ramps the step out over t_off_y longer: v7's 0.3 s dropped the wide stance's
#                 feet back at once, its known fall ("F, then L" and stop)
#   crouch        drop_vy m deeper at vy_max: the wider reach would straighten the knee and take it past 180 deg/s
#   reach         backward goes to 0.125. A combined command keeps v7's sum rule; V10_REACH_SET (its own npz, v10r)
#                 limits it on an ellipsoid instead, about 180 deg/s at the knee at every heading
V10_PARAMS = dict(
    v10=1.0,
    sw_vy=0.5,           # the weight shift widened by this x |Sy| / 2 (0: v7; 1: full, tips over the leading foot)
    zmp_y_beta=0.5,      # the LIPM share of the sideways sweep (zmp_x_beta's counterpart)
    t_cmd_y=0.6,         # s: the vy command's filter, from the first step on
    t_off_y=0.4,         # s: the step engagement's ramp out is this much longer out of a sidestep at vy_max
    drop_vy=0.009,       # m: extra crouch at vy_max
    sat_p=1.0,           # the norm of the axes' fractions that limits a combined command (1: the sum, as v7)
    wz_share=1.0,        # the turn's weight in it; wz alone stops at wz_max whatever it is
)
V10_PARAMS_SET = dict(
    vx_back=0.125,       # m/s (v1-v9 0.10): the knee allows 0.15; there the controller alone falls backward
    k_vy=1.0,            # (v2-v9 1.3): the gain made up for the dragged foot
)
WALK_REF_V10 = os.path.join(HERE, "walk_ref_v6ar_v10.npz")
# v10 with the wide reach, by path (--walk-ref walk_ref_v6ar_v10r.npz; record --v10 --set sat_p=2 wz_share=0.6): the
# compass bar needs it and the joints allow it, but the students of 12-31 fall twice as often against furniture with
# it, so it is for training, not for the candidate
V10_REACH_SET = dict(sat_p=2.0, wz_share=0.6)
WALK_REF_V10R = os.path.join(HERE, "walk_ref_v6ar_v10r.npz")

# --------------------------------------------------------------------------- version 11
# The analytic controller v11 (docs/design-v6/2027-01-01-walk-v10r-range.md): v10r's gait and reach with v9's range
# reaction (the forward range sensor, rg_x 0.25 m, a 0.3 s back-off). No new term: its K carries the 'v8', 'v9' and
# 'v10' keys, and each block of wref_step3 reads its own. v9's 30 state floats. With no return (2.0 m) it is v10r bit
# for bit, and v1-v10 are untouched.
V11_PARAMS = dict(
    v11=1.0,
)
WALK_REF_V11 = os.path.join(HERE, "walk_ref_v6ar_v11.npz")
CAL_LEG_JOINTS = ("L_hip_pitch", "L_knee", "L_ankle", "R_hip_pitch", "R_knee", "R_ankle")
# per LEG_JOINTS: the target change per rad of per-leg tilt (left +, right -): walker_env.rock_layout's pattern
CAL_W = np.array([{"hip_pitch": -1.0, "knee": 1.0, "ankle": -1.0}.get(n[2:], 0.0) / 3.0 * (1.0 if n[0] == "L" else -1.0)
                  for n in LEG_JOINTS])


def cal_step6(K, rk, ts, eng, mv, legerr, dt, xp=np):
    """v6's stand calibration tick: (rock_hat, time standing still) -> their new values. legerr (..., 6): the
    pitch-chain servo errors goal - reading (CAL_LEG_JOINTS order, rad) or None (hold)"""
    standing = (eng[..., 0] <= 0.0) & (eng[..., 1] <= 0.0) & ~mv
    ts = xp.where(standing, ts + dt, 0.0 * ts)
    if legerr is None:
        return rk, ts
    tl = -(legerr[..., 2] - legerr[..., 1] + legerr[..., 0])
    tr = -(legerr[..., 5] - legerr[..., 4] + legerr[..., 3])
    meas = 0.5 * (tl - tr)
    gate = standing & (ts >= K["cal_t0"] - 0.5 * dt)
    rk = xp.clip(rk + xp.where(gate, dt / max(K["cal_tau"], dt) * meas, 0.0 * meas), -K["cal_max"], K["cal_max"])
    return rk, ts


def onset_step5(K, eng_old, eng, mv, t_mv, t_st, cap_p, dt, xp=np):
    """v5's onset timers and the state-based step start: (engagement, time since the move began, time since
    the first step). cap_p: the capture pitch of the previous tick (rad, the feedback state)"""
    if K["on_gate"] > 0.0:
        wait = ((eng_old[..., 1] <= 0.0) & (xp.abs(cap_p) >= K["on_gate"])
                & (t_mv < K["t_sway_on"] + K["on_gate_t"]) & mv)
        eng = xp.stack([eng[..., 0], xp.where(wait, eng_old[..., 1], eng[..., 1])], axis=-1)
    t_mv = xp.where(eng[..., 0] > 0.0, t_mv + dt, 0.0 * t_mv)
    t_st = xp.where(eng[..., 1] > 0.0, t_st + dt, 0.0 * t_st)
    return eng, t_mv, t_st


def trim_step5(K, tr, dev_p, phase, eng, dt, xp=np):
    """v5's stance trims (..., 2): each leg's low-passed torso-pitch deviation while it alone is on the floor
    (the other leg swinging) and the gait stepping; held otherwise"""
    sw, _ = swing_u(K, phase, xp)
    single = xp.stack([sw[..., 1], sw[..., 0]], axis=-1) & (eng[..., 1] >= 1.0)[..., None]
    k = dt / max(K["st_tau"], dt)
    return xp.where(single, tr + k * (dev_p[..., None] - tr), tr)


def react_len(K):
    """the reaction's full length from a trigger, s: v3 rx_back + rx_turn, v4 plus rx_pause"""
    if K.get("v4"):
        return K["rx_pause"] + K["rx_back"] + K["rx_turn"]
    return K["rx_back"] + K["rx_turn"]


def posture4(K, h, tmr, dt, xp=np):
    """v4's reaction shaping from the reaction's level h and timer (..., each): (sb, lean) -- the
    back-off speed's share (0 in the pause, ramping to 1 over rx_ramp) and the lean's level in
    [0, 1] (h x the window: 1 for the first pz_t s after the trigger, out over pz_fade s)"""
    tau = react_len(K) - tmr                              # time since the latest trigger (>= the length when idle)
    if K["rx_ramp"] > 0.0:
        sb = xp.clip((tau - K["rx_pause"]) / K["rx_ramp"], 0.0, 1.0)
    else:
        sb = xp.where(tau >= K["rx_pause"] - 0.5 * dt, 1.0, 0.0)
    wp = xp.clip((K["pz_t"] - tau) / max(K["pz_fade"], dt), 0.0, 1.0)
    return sb, h * wp


def range_trigger8(K, rng, tmr, side, walking, fwd, t_on, cmd3, dt, xp=np):
    """v8's range trigger (section 28): (fires, the side its turn goes). rng (..., R): the delivered readings
    (R 1: one ray; 3: left, centre, right)"""
    near = xp.min(rng, axis=-1)
    trig = (near < K["rg_x"]) & walking & fwd & (t_on >= K["rg_arm"] - 0.5 * dt)
    if K["rg_idle"] > 0:
        trig = trig & (tmr <= 0.0)
    cs = xp.where(cmd3[..., 2] >= 0.0, 1.0, -1.0)
    mode = int(round(K["rg_side"]))
    if mode == 1:
        rs = xp.where(side != 0.0, side, cs)
    elif mode == 2:
        rs = xp.where(side != 0.0, -side, cs)
    elif mode == 3 and rng.shape[-1] == 3:
        rs = xp.where(rng[..., 0] > rng[..., 2], 1.0, xp.where(rng[..., 2] > rng[..., 0], -1.0, cs))
    else:
        rs = cs
    return trig, rs


def react_step(K, h, tmr, side, b, t_on, seeded, arm, cmd3, eng, dt, xp=np, rng=None):
    """v3's wall reaction tick: (level h, timer, turn side, the arm servos' baselines (..., 4), the time
    since the start, seeded) -> their new values. arm (..., 4): the arm servos' angles as read (L
    shoulder, R shoulder, L elbow, R elbow), rad; a shoulder pushed back reads +. The deflection is the
    shoulders' (signed: back; ad_abs 1: either way) and, with ad_el 1, the elbows' either way. The
    timer runs rx_back + rx_turn s down from a trigger: back-off while it is above rx_turn, the turn
    below. rng (..., R): v8's range readings (range_trigger8), a v8 K only"""
    b = xp.where((seeded > 0.5)[..., None], b, arm)
    d = arm - b
    sh = xp.abs(d[..., 0:2]) if K["ad_abs"] > 0 else d[..., 0:2]
    dl, dr = sh[..., 0], sh[..., 1]
    if K["ad_el"] > 0:
        dl = xp.maximum(dl, xp.abs(d[..., 2]))
        dr = xp.maximum(dr, xp.abs(d[..., 3]))
    x = xp.maximum(dl, dr)
    t_on = xp.minimum(t_on + dt, K["ad_arm"])
    walking = eng[..., 1] > 0.5
    fwd = cmd3[..., 0] > K["rx_vmin"]
    trig = (x >= K["ad_thr"]) & walking & fwd & (t_on >= K["ad_arm"] - 0.5 * dt)
    if rng is not None and K.get("v8"):
        # v8: the range trigger (section 28); an arm trigger on the same tick sets the side
        trig_r, side_r = range_trigger8(K, rng, tmr, side, walking, fwd, t_on, cmd3, dt, xp)
        side = xp.where(trig, xp.where(dr >= dl, 1.0, -1.0), xp.where(trig_r, side_r, side))
        trig = trig | trig_r
    else:
        side = xp.where(trig, xp.where(dr >= dl, 1.0, -1.0), side)
    tmr = xp.where(trig, react_len(K), xp.where(fwd, xp.maximum(tmr - dt, 0.0), 0.0))
    h = xp.where(tmr > 0.0, xp.minimum(h + dt / K["rx_rise"], 1.0), xp.maximum(h - dt / K["rx_fall"], 0.0))
    kb = dt / max(K["ad_tau"], dt)
    b = xp.where((tmr > 0.0)[..., None], b, b + kb * (arm - b))
    return h, tmr, side, b, t_on, xp.ones_like(seeded)


def react_step9(K, h, tmr, side, b, t_on, seeded, kind, arm, cmd3, eng, dt, xp=np, rng=None):
    """v9's wall reaction tick (section 29): react_step's with the running reaction's source `kind` (0 arm or none,
    1 range) in and out. An arm trigger starts v3's reaction (rx_back + rx_turn) and wins the side, as in v8; a range
    trigger alone starts the range reaction: the timer at rg_back + rg_turn (back-off while above rg_turn), and with
    rg_clear > 0 its turn ends once the reading is above rg_clear after rg_tmin s of turning. rng None: no range"""
    b = xp.where((seeded > 0.5)[..., None], b, arm)
    d = arm - b
    sh = xp.abs(d[..., 0:2]) if K["ad_abs"] > 0 else d[..., 0:2]
    dl, dr = sh[..., 0], sh[..., 1]
    if K["ad_el"] > 0:
        dl = xp.maximum(dl, xp.abs(d[..., 2]))
        dr = xp.maximum(dr, xp.abs(d[..., 3]))
    x = xp.maximum(dl, dr)
    t_on = xp.minimum(t_on + dt, K["ad_arm"])
    walking = eng[..., 1] > 0.5
    fwd = cmd3[..., 0] > K["rx_vmin"]
    trig = (x >= K["ad_thr"]) & walking & fwd & (t_on >= K["ad_arm"] - 0.5 * dt)
    if rng is not None:
        trig_r, side_r = range_trigger8(K, rng, tmr, side, walking, fwd, t_on, cmd3, dt, xp)
        trig_r = trig_r & ~trig
    else:
        trig_r, side_r = trig & False, side
    side = xp.where(trig, xp.where(dr >= dl, 1.0, -1.0), xp.where(trig_r, side_r, side))
    kind = xp.where(trig, 0.0 * kind, xp.where(trig_r, 0.0 * kind + 1.0, kind))
    tmr = xp.where(trig, react_len(K), xp.where(trig_r, K["rg_back"] + K["rg_turn"],
                                                 xp.where(fwd, xp.maximum(tmr - dt, 0.0), 0.0)))
    if K["rg_clear"] > 0.0 and rng is not None:
        near = xp.min(rng, axis=-1)
        clear = ((kind > 0.5) & ~trig & ~trig_r & (tmr <= K["rg_turn"] - K["rg_tmin"] + 0.5 * dt)
                 & (near > K["rg_clear"]))
        tmr = xp.where(clear, 0.0 * tmr, tmr)
    h = xp.where(tmr > 0.0, xp.minimum(h + dt / K["rx_rise"], 1.0), xp.maximum(h - dt / K["rx_fall"], 0.0))
    kb = dt / max(K["ad_tau"], dt)
    b = xp.where((tmr > 0.0)[..., None], b, b + kb * (arm - b))
    return h, tmr, side, b, t_on, xp.ones_like(seeded), kind


def slow9(K, cmdf, rng, xp=np):
    """v9's slow-and-steer (rg_slow > rg_x): the filtered command with its forward speed scaled by the reading's
    margin (reading - rg_x) / (rg_slow - rg_x) in [0, 1] and rg_steer x (1 - that) rad/s of turn added the command's
    way (left when straight)"""
    if not K["rg_slow"] > K["rg_x"] or rng is None:
        return cmdf
    near = xp.min(rng, axis=-1)
    sc = xp.clip((near - K["rg_x"]) / (K["rg_slow"] - K["rg_x"]), 0.0, 1.0)
    vx = cmdf[..., 0]
    fw = vx > K["rx_vmin"]
    cs = xp.where(cmdf[..., 2] >= 0.0, 1.0, -1.0)
    wz = cmdf[..., 2] + xp.where(fw, cs * K["rg_steer"] * (1.0 - sc), 0.0)
    vx = xp.where(vx > 0.0, vx * sc, vx)
    return xp.stack([vx, cmdf[..., 1], wz], axis=-1)


def wref_step3(K, s, cmd3, phase, freq, up, gyro, dt, feedback=False, xp=np, arm=None, legerr=None, rng=None):
    """v3's tick (wref_step's signature + arm, the arm servos' angles as read (..., 4): L shoulder,
    R shoulder, L elbow, R elbow). State: v1's
    (WREF_N) then the reaction's (WREF_V3_EXTRA). Without the feedback or the arm reading v3 is v2's
    open loop (the reaction needs both: it runs in the feedback controller). legerr: v6's stand
    calibration input (cal_step6; v3-v5 ignore it)"""
    eng, cmdf = s[..., 0:2], s[..., 2:5]
    mv = is_moving(K, cmd3, xp)
    if K.get("v10"):                                    # v10: the sideways speed starts with the first step
        on = xp.where(eng[..., 1] > 0.0, 1.0, 0.0)
        cmdf = cmd_step(K, cmdf, xp.stack([cmd3[..., 0], cmd3[..., 1] * on, cmd3[..., 2]], axis=-1), dt, xp)
        # and a stop out of a sidestep takes the step out slower
        eng = eng_step(dict(K, t_step_off=K["t_step_off"] + K["t_off_y"]
                            * xp.clip(xp.abs(cmdf[..., 1]) / K["vy_max"], 0.0, 1.0)), eng, mv, dt, xp)
    else:
        cmdf = cmd_step(K, cmdf, cmd3, dt, xp)
        eng = eng_step(K, eng, mv, dt, xp)
    v5 = bool(K.get("v5"))
    v9 = bool(K.get("v9"))
    if v9:                                              # v9: the running reaction's source (section 29)
        kind = s[..., WREF_N + WREF_V3_EXTRA + WREF_V5_EXTRA + WREF_V6_EXTRA]
    if v5:                                              # v5: the onset timers and the step start's gate
        n3 = WREF_N + WREF_V3_EXTRA
        x5 = s[..., n3:n3 + WREF_V5_EXTRA]
        eng, t_mv, t_st = onset_step5(K, s[..., 0:2], eng, mv, x5[..., 0], x5[..., 1], s[..., 11], dt, xp)
        tr = x5[..., 2:4]
    rest = s[..., 5:WREF_N]
    ext = s[..., WREF_N:WREF_N + WREF_V3_EXTRA]
    fb = None
    cmdw = cmdf
    if feedback:
        lead = s.shape[:-1]
        fbs = dict(base=s[..., 5:7], foot=xp.reshape(s[..., 7:11], lead + (2, 2)), cap=s[..., 11:13],
                   seeded=s[..., 13])
        fbs, fb, cap, dev = fb_step2(K, fbs, up, gyro, phase, freq, eng, dt, xp, hprev=ext[..., 0])
        rest = xp.concatenate([fbs["base"], xp.reshape(fbs["foot"], lead + (4,)), fbs["cap"],
                               fbs["seeded"][..., None]], axis=-1)
        if arm is not None and v9:
            # v9 (section 29): the range trigger's own reaction, the running reaction's source in the state
            h, tmr, side, b, t_on, sd, kind = react_step9(K, ext[..., 0], ext[..., 1], ext[..., 2], ext[..., 3:7],
                                                          ext[..., 7], ext[..., 8], kind, arm, cmd3, eng, dt, xp,
                                                          rng=rng)
            ext = xp.concatenate([h[..., None], tmr[..., None], side[..., None], b, t_on[..., None],
                                  sd[..., None]], axis=-1)
            rsrc = kind > 0.5
            wb = xp.clip((tmr - xp.where(rsrc, K["rg_turn"], K["rx_turn"])) / max(K["rx_blend"], dt), 0.0, 1.0)
            sb, lean = posture4(K, h, tmr, dt, xp)
            sb = xp.where(rsrc, 1.0, sb)
            ret = xp.where(rsrc, K["rg_ret"], K["rx_ret"])
            rx = xp.stack([-ret * wb * sb, 0.0 * wb, side * K["rx_wz"] * (1.0 - wb)], axis=-1)
            dxf = K["pz_x"] * lean
            fb = dict(fb, pitch=fb["pitch"] + K["pz_pitch"] * lean,
                      foot=fb["foot"] - xp.stack([dxf, 0.0 * dxf], axis=-1)[..., None, :])
            cmdw = (1.0 - h)[..., None] * slow9(K, cmdf, rng, xp) + h[..., None] * rx
            lift = 1.0 - xp.where(rsrc, K["rg_lift"], K["rx_lift"]) * h * wb
            if K["rg_tlift"] != 0.0:
                lift = lift + xp.where(rsrc, K["rg_tlift"], 0.0) * h * (1.0 - wb)
            fb = dict(fb, lift=lift)
        elif arm is not None:
            if rng is not None and K.get("v8"):
                h, tmr, side, b, t_on, sd = react_step(K, ext[..., 0], ext[..., 1], ext[..., 2], ext[..., 3:7],
                                                       ext[..., 7], ext[..., 8], arm, cmd3, eng, dt, xp, rng=rng)
            else:
                h, tmr, side, b, t_on, sd = react_step(K, ext[..., 0], ext[..., 1], ext[..., 2], ext[..., 3:7],
                                                       ext[..., 7], ext[..., 8], arm, cmd3, eng, dt, xp)
            ext = xp.concatenate([h[..., None], tmr[..., None], side[..., None], b, t_on[..., None],
                                  sd[..., None]], axis=-1)
            # the reaction's command: back off, cross-fade to the turn in place; blended in by h
            wb = xp.clip((tmr - K["rx_turn"]) / max(K["rx_blend"], dt), 0.0, 1.0)
            if K.get("v4"):
                # v4: the pause and the back-off ramp, and the forward lean (section 22)
                sb, lean = posture4(K, h, tmr, dt, xp)
                rx = xp.stack([-K["rx_ret"] * wb * sb, 0.0 * wb, side * K["rx_wz"] * (1.0 - wb)], axis=-1)
                dxf = K["pz_x"] * lean
                fb = dict(fb, pitch=fb["pitch"] + K["pz_pitch"] * lean,
                          foot=fb["foot"] - xp.stack([dxf, 0.0 * dxf], axis=-1)[..., None, :])
            else:
                rx = xp.stack([-K["rx_ret"] * wb, 0.0 * wb, side * K["rx_wz"] * (1.0 - wb)], axis=-1)
            cmdw = (1.0 - h)[..., None] * cmdf + h[..., None] * rx
            fb = dict(fb, lift=1.0 - K["rx_lift"] * h * wb)
        if v5:
            # v5's onset window and stance trims (section 23)
            # (each term is skipped outright at 0, so the committed v5 -- all of them 0 -- is v4 with rx_rise
            # 0.08 bit for bit in the targets and the first 23 floats of the state)
            gl = smoothstep(eng[..., 1], xp)
            tr = trim_step5(K, tr, dev[..., 0], phase, eng, dt, xp)
            if K["on_t"] > 0.0:
                w = xp.clip(1.0 - t_st / K["on_t"], 0.0, 1.0) * gl
                am = K["fb_a_max"]
                ank = (K["on_ka"] * cap[..., 0] + K["on_kd"] * gyro[..., 1]) * w
                dxo = K["on_dx"] * w
                fb = dict(fb, ankle=xp.clip(fb["ankle"] + ank, -am, am),
                          foot=fb["foot"] - xp.stack([dxo, 0.0 * dxo], axis=-1)[..., None, :])
            if K["st_k"] > 0.0:
                fb = dict(fb, ankle_leg=K["st_k"] * xp.clip(tr, -K["st_max"], K["st_max"]) * gl[..., None])
            if K["on_a"] > 0.0:                         # the forward speed's acceleration limit from the first step
                vx = cmdw[..., 0]
                vx = xp.where(vx > 0.0, xp.minimum(vx, K["on_a"] * t_st), vx)
                cmdw = xp.concatenate([vx[..., None], cmdw[..., 1:]], axis=-1)
    g = xp.stack([xp.where(cmdw[..., 0] < 0.0, K["k_back"], 1.0), cmdw[..., 1] * 0.0 + K["k_vy"],
                  cmdw[..., 2] * 0.0 + K["k_wz"]], axis=-1)
    q = ref_q(K, phase, freq, cmdw * g, eng, xp, fb=fb)
    if v5:
        x5n = xp.concatenate([t_mv[..., None], t_st[..., None], tr], axis=-1)
        if K.get("v6"):
            # v6: the stand's per-leg calibration estimate and its re-zero of the leg targets (section 24)
            n5 = WREF_N + WREF_V3_EXTRA + WREF_V5_EXTRA
            rk, ts = cal_step6(K, s[..., n5], s[..., n5 + 1], eng, mv, legerr, dt, xp)
            q = q - rk[..., None] * CAL_W
            if v9:
                return xp.concatenate([eng, cmdf, rest, ext, x5n, rk[..., None], ts[..., None], kind[..., None]],
                                      axis=-1), q
            return xp.concatenate([eng, cmdf, rest, ext, x5n, rk[..., None], ts[..., None]], axis=-1), q
        return xp.concatenate([eng, cmdf, rest, ext, x5n], axis=-1), q
    return xp.concatenate([eng, cmdf, rest, ext], axis=-1), q


class WalkRef:
    """the reference's state machine for one env (numpy): call step(cmd3, phase, freq) once per
    control tick, before the action is applied; returns the joint targets"""

    def __init__(self, K, dt=0.02, feedback=False):
        self.K, self.dt, self.feedback = K, dt, bool(feedback)
        self.reset()

    def reset(self):
        self.s = wref_init(n=wref_n(self.K))

    def step(self, cmd3, phase, freq, up=None, gyro=None, arm=None, legerr=None, rng=None):
        """up / gyro: the IMU (feedback mode only); arm: the shoulders' angles as read (v3); legerr: the
        pitch-chain servo errors (v6); rng: the range readings (v8). The envs' wref_step, so a rollout here is
        the env's --walk-ref with a zero action"""
        z = np.zeros(3)
        self.s, q = wref_step(self.K, self.s, np.asarray(cmd3, float)[:3], phase, freq,
                              z if up is None else np.asarray(up, float),
                              z if gyro is None else np.asarray(gyro, float), self.dt, self.feedback,
                              arm=None if arm is None else np.asarray(arm, float),
                              legerr=None if legerr is None else np.asarray(legerr, float),
                              rng=None if rng is None else np.asarray(rng, float))
        return q


# --------------------------------------------------------------------------- record / load
SCALAR_KEYS = None      # set by record: the float constants in K, in a fixed order
ARRAY_KEYS = ("ky_h", "by_h", "kx_h", "ax_h", "bx_h")
PHASE_CONVENTION = ("phase = the env's gait clock (walker_env _gait_phase / env_mjx gait_phase), rad in "
                    "[-pi, pi), advancing 2 pi f dt per control tick after the action; the LEFT foot "
                    "swings while sin(phase) > 0, the right while sin(phase) < 0; double support is "
                    "centred on phase 0 (R lands, L lifts) and pi (L lands, R lifts), ds/2 of a half "
                    "cycle each side. Stand: the clock coasts to clock_stand_coast and holds.")
BINS = ((0.0, 0.0, 0.0), (0.08, 0.0, 0.0), (0.12, 0.0, 0.0), (0.15, 0.0, 0.0), (-0.08, 0.0, 0.0),
        (0.0, 0.08, 0.0), (0.0, -0.08, 0.0), (0.0, 0.0, 0.5), (0.0, 0.0, -0.5))


def consts_to_arrays(K):
    keys = sorted(k for k, v in K.items() if isinstance(v, (int, float)) and not isinstance(v, bool))
    return keys, np.array([float(K[k]) for k in keys])


def record(path, K, freq=0.75, n_phase=64):
    """the reference as an npz: the constants (all ref_q needs; load_consts rebuilds K) and, for
    inspection and tests, one steady cycle per command bin at `freq` (n_phase samples)"""
    import json
    keys, vals = consts_to_arrays(K)
    ph = _wrap(np.arange(n_phase) * 2 * math.pi / n_phase, np)
    cyc = np.stack([ref_q(K, ph, freq, np.broadcast_to(np.asarray(b, float), (n_phase, 3)),
                          np.ones((n_phase, 2))) for b in BINS])
    if K.get("v11"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS,
                                    **V7_PARAMS, **V8_PARAMS, **V9_PARAMS, **V10_PARAMS, **V11_PARAMS}}
    elif K.get("v10"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS,
                                    **V7_PARAMS, **V10_PARAMS}}
    elif K.get("v9"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS,
                                    **V7_PARAMS, **V8_PARAMS, **V9_PARAMS}}
    elif K.get("v8"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS,
                                    **V7_PARAMS, **V8_PARAMS}}
    elif K.get("v7"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS,
                                    **V7_PARAMS}}
    elif K.get("v6"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS}}
    elif K.get("v5"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS}}
    elif K.get("v4"):
        params = {k: K[k] for k in {**PARAMS, **V2_PARAMS, **V3_PARAMS, **V4_PARAMS}}
    elif K.get("v3"):
        params = {k: K[k] for k in dict(PARAMS, **V2_PARAMS, **V3_PARAMS)}
    else:
        params = {k: K[k] for k in (dict(PARAMS, **V2_PARAMS) if K.get("v2") else PARAMS)}
    np.savez(path, consts_keys=np.array(keys), consts_vals=vals,
             **{k: np.asarray(K[k], float) for k in ARRAY_KEYS},
             params_json=np.array(json.dumps(params, sort_keys=True)),
             joint_names=np.array(LEG_JOINTS), phase_convention=np.array(PHASE_CONVENTION),
             bins=np.array(BINS, float), bin_freq=np.array(freq), cycle_phase=ph, cycle_q=cyc,
             version=np.array("walk_ref_analytic v11 2027-01-01" if K.get("v11") else
                              "walk_ref_analytic v10 2026-12-31" if K.get("v10") else
                              "walk_ref_analytic v9 2026-12-25" if K.get("v9") else
                              "walk_ref_analytic v8 2026-12-25" if K.get("v8") else
                              "walk_ref_analytic v7 2026-12-24" if K.get("v7") else
                              "walk_ref_analytic v6 2026-12-24" if K.get("v6") else
                              "walk_ref_analytic v5 2026-12-24" if K.get("v5") else
                              "walk_ref_analytic v4 2026-12-23" if K.get("v4") else
                              "walk_ref_analytic v3 2026-12-23" if K.get("v3") else
                              "walk_ref_analytic v2 2026-12-23" if K.get("v2") else "walk_ref_analytic 2026-12-22"))
    return path


def load_consts(path):
    """K from a recorded npz (the envs' entry point: no plant, no mujoco)"""
    z = np.load(path, allow_pickle=False)
    K = {str(k): float(v) for k, v in zip(z["consts_keys"], z["consts_vals"])}
    for k in ARRAY_KEYS:
        K[k] = np.asarray(z[k], float)
    return K


# --------------------------------------------------------------------------- evaluation
# The referee's CPU env, built as eval_precision.make_env builds it for the b1 runs (the run's
# config.json: as-built gains, quantised ticks, the firmware shaper and goal speed, the sole
# pads, backlash, joint friction, the domain randomisation incl. +-2 deg zero offsets, torso
# mass +-25 %, CoM shifts). One addition (pad_mu): the CPU env's floor-friction draw does not
# reach the sole pads (their own friction wins the contact), so each draw sets the pads' and
# soles' sliding friction to U(0.3, 0.7) -- the referee's contact_mu range.
# a verbatim copy of robot-mjx sim/runs/robot_v9_walk_b1_labc/config.json (the b1 runs' env; the
# referee builds its env from it), kept here so the grids and the tests run anywhere
DEFAULT_CFG = os.path.join(HERE, "walk_ref_referee_b1_config.json")
_ENV_CACHE = {}

# name: (schedule [(t_end s, (vx, vy, wz))], ok rule); a 1 s stand first everywhere
SCENARIOS = {
    "stand": ([(10.0, (0, 0, 0))], "stand"),
    "fwd_0.12": ([(1.0, (0, 0, 0)), (11.0, (0.12, 0, 0))], "fwd"),
    "fwd_0.18": ([(1.0, (0, 0, 0)), (11.0, (0.18, 0, 0))], "fwd"),
    "fwd_0.24": ([(1.0, (0, 0, 0)), (11.0, (0.24, 0, 0))], "fwd"),
    "start_stop": ([(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0)), (10.0, (0, 0, 0))], "stop"),
    "back_0.08": ([(1.0, (0, 0, 0)), (11.0, (-0.08, 0, 0))], "back"),
    "side_L": ([(1.0, (0, 0, 0)), (11.0, (0, 0.08, 0))], "side"),
    "side_R": ([(1.0, (0, 0, 0)), (11.0, (0, -0.08, 0))], "side"),
    "turn_L": ([(1.0, (0, 0, 0)), (11.0, (0, 0, 0.5))], "turn"),
    "turn_R": ([(1.0, (0, 0, 0)), (11.0, (0, 0, -0.5))], "turn"),
}


def referee_env(secs, nominal=False, cfg_path=None, cfg_extra=None, chain=None):
    """the referee's CPU env (eval_precision.make_env) for the b1 run's config; cfg_extra: config
    fields to add (e.g. the env's own walk_ref). chain: the measured servo response the default
    referee leaves out (make_env pins the act-lag pole to 0 and the CPU env has no per-type dead
    time): (dead-time preset, act-lag pole Hz), e.g. ('sts2026', 8.0) = 60 ms dead time on every
    STS3215 (walker_env ACT_DELAY_EXTRA_PRESETS) + the CPU env's 3-stage lag cascade at 8 Hz with
    the hip rolls x4 (~ the training's first-order 2.65 Hz in group delay). The record's grids used
    that approximation; a chain given as a string is eval_precision's --servo-chain (the CPU env's
    own per-type dead time, first-order lag and goal speed, env_mjx's law), e.g. 'measured'"""
    import json
    sys.path.insert(0, os.path.join(HERE, "mjx"))
    import eval_precision as EP
    import paths
    cfg_path = cfg_path or DEFAULT_CFG
    key = (round(secs, 3), bool(nominal), cfg_path, tuple(sorted((cfg_extra or {}).items())), chain)
    if key not in _ENV_CACHE:
        cfg = json.load(open(cfg_path))
        cfg.update(cfg_extra or {})
        lag = 0.0
        if isinstance(chain, str):
            _ENV_CACHE[key] = EP.make_env(cfg, secs, nominal, paths.resolve_plant(cfg["xml_path"]),
                                          servo_chain=chain)
            return _ENV_CACHE[key]
        if chain:
            if chain[0]:
                cfg["act_delay_extra"] = chain[0]
            lag = float(chain[1] or 0.0)
            if lag:
                cfg["act_lag_scale"] = "sts2026"
        _ENV_CACHE[key] = EP.make_env(cfg, secs, nominal, paths.resolve_plant(cfg["xml_path"]),
                                      act_lag_hz=lag)
    return _ENV_CACHE[key]


def imu_signals(env):
    """what the firmware's IMU gives (walker_env's IMU model: the per-episode mount misalignment
    and gyro bias; no per-tick noise): (up, gyro)"""
    import trim_kernel as TK
    up = TK.up_from_quat(env.data.qpos[3:7])
    gyro = np.array(env.data.qvel[3:6], float)
    if getattr(env, "imu_obs", False):
        up = env._imu_R @ up
        gyro = gyro + env._imu_gyro_bias
    return up, gyro


def arm_signals(env):
    """the arm servos' encoder angles (L shoulder, R shoulder, L elbow, R elbow) as the firmware reads
    them (walker_env._wref_arm: the calibration offset, the tick quantisation): v3's wall signal"""
    return env._wref_arm(env._wref_arm_idx())


def inv_full(env, q):
    """the full action map's inverse: the action whose target is q (clipped to the policy range)"""
    d0, hi, lo = env._default, env._hi, env._lo
    return np.clip(np.where(q >= d0, (q - d0) / np.maximum(hi - d0, 1e-9),
                            (q - d0) / np.maximum(d0 - lo, 1e-9)), -1, 1).astype(np.float32)


def set_pad_mu(env, mu):
    for g in [g for pads in env._pad_gids for g in pads] + list(env._sole_gids):
        env.model.geom_friction[g, 0] = mu


def draw_mu(seed):
    return float(np.random.default_rng(seed + 77777).uniform(0.3, 0.7))


def _yaw(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


def rollout(K, seed, sched, feedback=False, nominal=False, mu=True, zero_off=None, overload=False,
            film=False, cfg_path=None, via_env=False, chain=None, act_fn=None):
    """one episode on the referee's env: the reference's targets through the full action map.
    sched [(t_end, cmd3)]. Returns the outcome (fell, its time and direction, the travel in the
    start heading's frame, the yaw change, the end speed) and optionally the overload report
    and the qpos film. via_env: the env's own walk_ref (the recorded npz, residual 0.15) with a
    zero action instead -- the residual policy's action-0 baseline (K unused). act_fn(obs): with
    via_env, the residual action from the env's latest observation instead of the zero action
    (sim/mjx/policy_init_probe.py --cpu: a fresh policy's exploration on the reference)"""
    secs = sched[-1][0]
    extra = (dict(walk_ref="analytic11" if K.get("v11") else "analytic10" if K.get("v10") else "analytic9" if K.get("v9") else "analytic8" if K.get("v8") else
                  "analytic7" if K.get("v7") else
                  "analytic6" if K.get("v6") else
                  "analytic5" if K.get("v5") else
                  "analytic4" if K.get("v4") else "analytic3" if K.get("v3") else
                  "analytic2" if K.get("v2") else "analytic",
                  walk_ref_residual=0.15,
                  walk_ref_feedback=bool(feedback))
             if via_env else None)
    env = referee_env(secs, nominal, cfg_path, extra, chain)
    obs, _ = env.reset(seed=seed)
    if zero_off is not None:
        env._zero_off = np.asarray(zero_off, float)
    if mu and not nominal:
        set_pad_mu(env, draw_mu(seed))
    meter = view = None
    if overload:
        import eval_precision as EP
        meter, view = EP.overload_meter(env)
    wr = WalkRef(K, env.control_dt, feedback=feedback)
    dt = env.control_dt
    n = int(round(secs / dt))
    p0 = env.data.qpos[:2].copy()
    psi0 = _yaw(env.data.qpos[3:7])
    yaw_acc, yaw_prev = 0.0, psi0
    fell, t, frames, vel = False, 0.0, [], []
    for i in range(n):
        t = i * dt
        cmd = next(c for te, c in sched if t < te - 1e-9)
        env.set_command(float(cmd[0]), float(cmd[1]), float(cmd[2]), 1.0, 0.0)
        if via_env:
            act = (np.zeros(len(env._act_names), np.float32) if act_fn is None
                   else np.asarray(act_fn(obs), np.float32))
        else:
            le = env._wref_legerr() if K.get("v6") else None     # v6: the stand calibration's input
            if feedback:
                up, gyro = imu_signals(env)
                q = wr.step(env._cmd[:3], env._gait_phase, env._gait_freq, up, gyro,
                            arm_signals(env) if K.get("v3") else None, legerr=le)
            else:
                q = wr.step(env._cmd[:3], env._gait_phase, env._gait_freq, legerr=le)
            act = inv_full(env, q)
        if film:
            frames.append(env.data.qpos.copy())
        obs, _, term, _, info = env.step(act)
        if meter is not None:
            import eval_precision as EP
            EP.overload_tick(meter, view, dt)
        y = _yaw(env.data.qpos[3:7])
        yaw_acc += (y - yaw_prev + math.pi) % (2 * math.pi) - math.pi
        yaw_prev = y
        vel.append(np.array(env.data.qvel[:2]))
        if term:
            fell = True
            break
    d = env.data.qpos[:2] - p0
    c, s = math.cos(psi0), math.sin(psi0)
    R = env.data.xmat[env._torso_bid].reshape(3, 3)
    pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0]))))
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    dirn = ""
    if fell:
        dirn = ("F" if pitch > 0 else "B") if abs(pitch) >= abs(roll) else ("R" if roll > 0 else "L")
    v_end = float(np.mean([np.hypot(*v) for v in vel[-int(1.0 / dt):]])) if vel else 0.0
    out = dict(seed=seed, fell=fell, t=round(t + dt, 2), dir=dirn, fwd=float(c * d[0] + s * d[1]),
               lat=float(-s * d[0] + c * d[1]), dist=float(np.hypot(*d)), yaw=math.degrees(yaw_acc),
               v_end=v_end)
    if meter is not None:
        out["overload"] = meter.report()
    if film:
        frames.append(env.data.qpos.copy())
        out["film"] = (env, frames)
    return out


def ok_of(r, sched, rule, K):
    """the grid's pass rule per scenario kind (no fall in every one)"""
    if r["fell"]:
        return False
    walk = [(te, c) for te, c in sched if any(abs(x) > 0 for x in c)]
    if rule == "stand":
        return True
    if rule == "fwd":                      # the brief's: >= 0.8 m in the 10 s
        return r["dist"] >= 0.8
    if rule == "stop":
        return r["v_end"] < 0.02 and r["fwd"] >= 0.25
    te, c = walk[0]
    t0 = sched[0][0]
    vx, vy, wz = saturate(K, np.asarray(c, float))
    want = 2.0 / 3.0 * (te - t0)
    if rule == "back":
        return -r["fwd"] >= want * abs(float(vx))
    if rule == "side":
        return math.copysign(1.0, c[1]) * r["lat"] >= want * abs(float(vy))
    if rule == "turn":
        return math.copysign(1.0, c[2]) * math.radians(r["yaw"]) >= want * abs(float(wz))
    raise ValueError(rule)


_POOL_K = {}


def _chain(spec):
    """--chain PRESET[:LAG_HZ] -> (preset or None, lag); an eval_precision SERVO_CHAINS name
    (measured, factory, train-fast, ...) stays a string (referee_env)"""
    if not spec:
        return None
    if ":" not in spec and spec not in ("sts2026",):
        return spec
    a, _, b = spec.partition(":")
    return (a or None, float(b) if b else 0.0)


def _grid_job(a):
    Pkey, seed, scen, feedback, overload, via_env, chain = a
    if Pkey not in _POOL_K:
        _POOL_K[Pkey] = make_consts(dict(Pkey))
    K = _POOL_K[Pkey]
    sched, rule = SCENARIOS[scen]
    r = rollout(K, seed, sched, feedback=feedback, overload=overload, via_env=via_env, chain=chain)
    r["ok"] = ok_of(r, sched, rule, K)
    if overload:
        rep = r.pop("overload")
        r["load"] = {j: (v["peak_torque"], v["cont_max_duty"]) for j, v in rep.items()}
    return r


def grid(P, scens, n=64, s0=1000, feedback=False, workers=12, overload=True, via_env=False, chain=None):
    """robustness grid: per scenario, n randomised draws (seeds s0..s0+n-1); via_env: the env's
    own walk_ref at a zero action (rollout)"""
    from multiprocessing import Pool
    Pkey = tuple(sorted((P or {}).items()))
    out = {}
    with Pool(workers) as pool:
        for sc in scens:
            rs = pool.map(_grid_job, [(Pkey, s, sc, feedback, overload, via_env, chain) for s in range(s0, s0 + n)])
            out[sc] = rs
    return out


def grid_lines(res, title):
    lines = [title, "",
             f"{'scenario':<11} {'falls':>6} {'ok':>6}  {'fwd m':>6} {'lat m':>6} {'yaw deg':>7} {'|yaw| med':>9}"
             f"  {'hip roll %':>10} {'ank roll %':>10} {'any %':>7} {'>80% s':>6}  fall dirs / seeds",
             "(ok: no fall and fwd: >= 0.8 m; stop: still (< 0.02 m/s over the last s) after >= 0.25 m; back / side / "
             "turn: >= 2/3 of the commanded (saturated) travel or yaw. Load: |torque| / stall per draw's peak, "
             "median / max over the draws; >80% s: the longest continuous time any servo's duty load is above 80 %)"]
    for sc, rs in res.items():
        n = len(rs)
        falls = [r for r in rs if r["fell"]]
        ok = sum(r["ok"] for r in rs)
        fwd = np.mean([r["fwd"] for r in rs]); lat = np.mean([r["lat"] for r in rs])
        yaw = np.mean([r["yaw"] for r in rs]); ayaw = np.median([abs(r["yaw"]) for r in rs])
        hr = ar = mx = c80 = "-"
        if "load" in rs[0]:
            def mm(sel):
                per = [100 * max(v[0] for j, v in r["load"].items() if sel(j)) for r in rs]
                return f"{np.median(per):.0f}/{max(per):.0f}"
            hr = mm(lambda j: j.endswith("hip_roll"))
            ar = mm(lambda j: j.endswith("ankle_roll"))
            mx = mm(lambda j: True)
            c80 = f"{max(v[1] for r in rs for v in r['load'].values()):.2f}"
        dirs = "".join(sorted(r["dir"] for r in falls))
        lines.append(f"{sc:<11} {len(falls):>3}/{n:<2} {ok:>3}/{n:<2}  {fwd:>6.2f} {lat:>6.2f} {yaw:>7.0f} {ayaw:>9.0f}"
                     f"  {hr:>10} {ar:>10} {mx:>7} {c80:>6}  {dirs} {[r['seed'] for r in falls][:12]}")
    return lines


def limits_lines(K, lo, hi):
    """the reference's demands per command bin and gait frequency"""
    lines = [f"{'command (vx, vy, wz)':<22} {'f':>4}  {'peak deg/s (joint)':>20} {'stance ankle':>12} {'toe tip':>7} "
             f"{'knee flex':>9} {'margin':>6}  ranges used, deg (L leg: yaw roll pitch knee ankle aroll)"]
    for b in BINS:
        for f in (0.7, 0.75, 0.8):
            L = limits(K, b, f, lo, hi)
            j = int(np.argmax(L["speed"]))
            rng = " ".join(f"{a:+.0f}..{c:+.0f}" for a, c in zip(L["qmin"][:6], L["qmax"][:6]))
            lines.append(f"{str(tuple(b)):<22} {f:>4.2f}  {L['speed'].max():>12.0f} ({LEG_JOINTS[j][2:]:<9}) "
                         f"{L['stance_ankle']:>12.1f} {L['toe_tip']:>7.1f} {L['knee_min_flex']:>9.1f} {L['margin']:>6.1f}  {rng}")
    return lines


def command_max(K, lo, hi, spd=180.0, ankle=38.0, flex=15.0, tip=8.0):
    """per axis, the largest command whose steady cycle keeps every joint below `spd` deg/s, the
    stance ankle within `ankle`, the knee bent >= `flex` and the swing toe tipped <= `tip` deg
    at every gait frequency of the env's range; with the binding limit just past it"""
    K = dict(K, vx_max=1.0, vx_back=1.0, vy_max=1.0, wz_max=5.0, lift_slow=K["lift"])   # at the fast lift
    out = []
    for name, ax, top in (("vx forward", 0, 0.4), ("vx backward", 0, -0.4), ("vy", 1, 0.3), ("wz", 2, 2.5)):
        def chk(v):
            c = [0.0, 0.0, 0.0]
            c[ax] = v
            Ls = [limits(K, c, f, lo, hi) for f in (0.7, 0.75, 0.8)]
            why = []
            if max(L["speed"].max() for L in Ls) > spd:
                why.append("joint speed")
            if max(L["stance_ankle"] for L in Ls) > ankle:
                why.append("stance ankle")
            if min(L["knee_min_flex"] for L in Ls) < flex:
                why.append("reach (knee straight)")
            if max(L["toe_tip"] for L in Ls) > tip:
                why.append("toe tip")
            return why, Ls
        a, b = 0.0, top
        for _ in range(14):
            mid = 0.5 * (a + b)
            if not chk(mid)[0]:
                a = mid
            else:
                b = mid
        why, Ls = chk(b)
        out.append((name, a, why, max(L["speed"].max() for L in chk(a)[1])))
    return out


def lean_study(K, feedback=False, secs=11.0):
    """the zero-offset lean, one joint group at a time on the clean plant: both ankles (or hip
    pitches, knees) offset by -2 / +2 deg; the static CoM shift at stand and the 0.12 m/s walk"""
    import mujoco
    env = referee_env(secs, True)
    names = list(env._servo_names)
    rows = []
    for grp in ("ankle", "hip_pitch", "knee", "all pitch"):
        for off in (-2.0, 2.0):
            z = np.zeros(len(names))
            for i, nm in enumerate(names):
                if (grp == "all pitch" and nm[2:] in ("ankle", "hip_pitch", "knee")) or nm[2:] == grp:
                    z[i] = math.radians(off)
            # static: the physical pose (reference + offset, arms folded) with the soles flat; the
            # CoM in the L sole's frame (the body turns rigidly onto the flat soles)
            m = env.model
            d = mujoco.MjData(m)
            st = []
            for eng in ((0.0, 0.0), (1.0, 0.0)):              # the stand, the walking crouch (DS)
                q = ref_q(K, 0.0, 0.75, np.zeros(3), np.array(eng))
                d.qpos[:] = 0.0
                d.qpos[3] = 1.0
                for nm, v in zip(LEG_JOINTS, q):
                    d.qpos[m.joint(nm).qposadr[0]] = v + z[names.index(nm)]
                for nm, v in HOLD_DEG.items():
                    d.qpos[m.joint(nm).qposadr[0]] = math.radians(v)
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                g = env._sole_gids[0]
                Rs = d.geom_xmat[g].reshape(3, 3)
                st.append(float((Rs.T @ (d.subtree_com[0] - d.geom_xpos[g]))[0]))
            r1 = rollout(K, 0, SCENARIOS["fwd_0.12"][0], feedback=feedback, nominal=True, zero_off=z)
            rows.append((grp, off, st[0], st[1], r1["fell"], r1["t"], r1["dir"], r1["dist"]))
    return rows


# --------------------------------------------------------------------------- film / audit
def film(K, out, cmd=(0.12, 0.0, 0.0), view="side", cycles=2, n=16, feedback=False):
    """a contact sheet of `cycles` steady gait cycles on the bare floor (clean plant), rendered on
    the CPU (getup_v9_study.render_film: Mesa llvmpipe through EGL)"""
    import getup_v9_study as GS
    GS.FILM_VIEWS.setdefault("front", 180.0)
    t_settle = 1.0 + K["t_sway_on"] + K["t_step_on"] + 1.5
    f = 0.75
    secs = t_settle + cycles / f
    sched = [(1.0, (0, 0, 0)), (secs, tuple(cmd))]
    r = rollout(K, 0, sched, feedback=feedback, nominal=True, film=True)
    env, frames = r["film"]
    k0 = int(round(t_settle / env.control_dt))
    fl = GS.Film()
    fl.env, fl.qpos = env, frames[k0:]
    fl.label = [f"cmd {cmd[0]:+.2f},{cmd[1]:+.2f},{cmd[2]:+.2f}"] * len(fl.qpos)
    title = (f"walk_ref_analytic {'feedback' if feedback else 'open loop'}: {cycles} cycles at f = {env._gait_freq:.2f} Hz, "
             f"cmd {tuple(cmd)}, view {view}, clean plant, bare floor")
    GS.render_film(fl, out, n=n, view=view, title=title)
    return r, frames[k0:], env


def foot_clearance(env, frames):
    """per swing: the lowest sole-pad point's apex above the floor and the lowest pad height while
    the foot moves forward (scuff check), from the rollout's qpos; and the soles' pitch at
    touchdown (deg)"""
    import mujoco
    m = env.model
    d = mujoco.MjData(m)
    pads = env._pad_gids
    zs, pit = [], []
    for qp in frames:
        d.qpos[:] = qp
        mujoco.mj_kinematics(m, d)
        row = []
        for s in range(2):
            pz = min(d.geom_xpos[g][2] - m.geom_size[g][0] for g in pads[s])
            row.append(pz)
        zs.append(row)
        pit.append([math.degrees(math.asin(-d.geom_xmat[env._sole_gids[s]].reshape(3, 3)[2, 0])) for s in range(2)])
    zs, pit = np.array(zs), np.array(pit)
    out = []
    for s in range(2):
        z = zs[:, s]
        up = z > 0.002
        # swings: maximal runs of `up`
        i = 0
        while i < len(z):
            if up[i]:
                j = i
                while j < len(z) and up[j]:
                    j += 1
                if j < len(z) and i > 0:
                    out.append(dict(side="LR"[s], apex_mm=1000 * float(z[i:j].max()), frames=j - i,
                                    td_pitch_deg=float(pit[j, s])))
                i = j
            else:
                i += 1
    return out


def audit(K, frames_by_cmd, xml=None):
    """the proxy self-collision audit (getup_v9_study.Plant: every proxy pair on different links,
    beyond the zero pose's design overlap) over the reference's steady cycles per command bin
    and the simulated frames; plus the least arm-to-leg proxy clearance"""
    import getup_v9_study as GS
    import paths
    P = GS.Plant(xml or paths.resolve_plant("bimo_biped_v6ar_meas_sole.xml"))
    m = P.m
    arm = P.arm_mask(P.pairs)
    legs = {b for b in range(m.nbody) if P.bname[b][:2] in ("L_", "R_") and b not in P.arm_set}
    al = np.array([(a in P.arm_set and b in legs) or (b in P.arm_set and a in legs) for a, b in P.pairs[:, 2:4]])
    rows = []

    import mujoco
    ft = np.zeros(6)
    alp = P.pairs[al]

    def one(q):
        ex = P.self_pen(q, P.pairs, P.base)
        P.set_q(q)
        # the true distance (Plant._dist caps it at 1 mm: it only looks for penetration)
        dist = np.array([mujoco.mj_geomDistance(m, P.d, int(g1), int(g2), 0.3, ft) for g1, g2 in alp[:, :2]]) \
            if len(alp) else np.array([np.inf])
        i = int(np.argmax(ex))
        return float(ex.max()), GS._pair_str(P, P.pairs[i], ex[i]) if ex.max() > 0 else "", float(dist.min())

    for b in BINS:
        ph = _wrap(np.arange(64) * 2 * math.pi / 64, np)
        qs = ref_q(K, ph, 0.75, np.broadcast_to(np.asarray(b, float), (64, 3)), np.ones((64, 2)))
        worst = (0.0, "", np.inf)
        for q in qs:
            qd = {nm: math.degrees(v) for nm, v in zip(LEG_JOINTS, q)}
            qd.update(HOLD_DEG)
            e = one(qd)
            worst = (max(worst[0], e[0]), e[1] if e[0] >= worst[0] and e[1] else worst[1], min(worst[2], e[2]))
        rows.append(("reference " + str(tuple(b)), *worst))
    for name, (env, frames) in frames_by_cmd.items():
        names = [env.model.joint(j).name for j in range(env.model.njnt)]
        adr = [int(env.model.jnt_qposadr[j]) for j in range(env.model.njnt)]
        worst = (0.0, "", np.inf)
        for qp in frames:
            qd = {nm: math.degrees(qp[a]) for nm, a in zip(names, adr) if nm in P.qadr}
            e = one(qd)
            worst = (max(worst[0], e[0]), e[1] if e[0] >= worst[0] and e[1] else worst[1], min(worst[2], e[2]))
        rows.append(("simulated " + name, *worst))
    return rows


# --------------------------------------------------------------------------- CLI
def _params(items, v2=False, v3=False, v4=False, v5=False, v6=False, v7=False, v8=False, v9=False, v10=False,
            v11=False):
    P = ({**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS, **V7_PARAMS, **V7_PARAMS_SET,
          **V8_PARAMS, **V8_PARAMS_SET, **V9_PARAMS, **V9_PARAMS_SET, **V10_PARAMS, **V10_PARAMS_SET,
          **V10_REACH_SET, **V11_PARAMS} if v11 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS, **V7_PARAMS, **V7_PARAMS_SET,
          **V10_PARAMS, **V10_PARAMS_SET} if v10 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS, **V7_PARAMS, **V7_PARAMS_SET,
          **V8_PARAMS, **V8_PARAMS_SET, **V9_PARAMS, **V9_PARAMS_SET} if v9 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS, **V7_PARAMS, **V7_PARAMS_SET,
          **V8_PARAMS, **V8_PARAMS_SET} if v8 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS, **V7_PARAMS, **V7_PARAMS_SET} if v7 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS, **V6_PARAMS} if v6 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS, **V5_PARAMS} if v5 else
         {**V2_PARAMS, **V3_PARAMS, **V4_PARAMS} if v4 else dict(V2_PARAMS, **V3_PARAMS) if v3
         else dict(V2_PARAMS) if v2 else {})
    v10 = v10 or v11
    v9 = v9 or v11
    v8 = v8 or v9
    v7 = v7 or v8 or v10
    v6 = v6 or v7
    v5 = v5 or v6
    v4 = v4 or v5
    v3 = v3 or v4
    v2 = v2 or v3
    for it in items or []:
        k, _, v = it.partition("=")
        if k not in PARAMS and not (v2 and k in V2_PARAMS) and not (v3 and k in V3_PARAMS) \
                and not (v4 and k in V4_PARAMS) and not (v5 and k in V5_PARAMS) and not (v6 and k in V6_PARAMS) \
                and not (v7 and k in V7_PARAMS) and not (v8 and k in V8_PARAMS) and not (v9 and k in V9_PARAMS) \
                and not (v10 and k in V10_PARAMS):
            raise SystemExit(f"unknown parameter {k!r}")
        P[k] = float(v)
    return P


def main(argv=None):
    import argparse
    import time
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("nominal", "limits", "grid", "lean", "record", "film", "audit"):
        p = sub.add_parser(name)
        p.add_argument("--set", nargs="*", default=[], help="parameter overrides k=v")
        p.add_argument("--feedback", action="store_true")
        p.add_argument("--v2", action="store_true", help="the analytic controller v2 (V2_PARAMS; section 15)")
        p.add_argument("--v3", action="store_true",
                       help="the analytic controller v3 (V2_PARAMS + V3_PARAMS: the arm wall signal; section 16)")
        p.add_argument("--v4", action="store_true",
                       help="the analytic controller v4 (v3 + V4_PARAMS: the posture response at the wall; "
                            "section 22)")
        p.add_argument("--v5", action="store_true",
                       help="the analytic controller v5 (v4 + V5_PARAMS: the 0.08 s ramp-in, the walk-onset "
                            "terms and the stance trim; section 23)")
        p.add_argument("--v6", action="store_true",
                       help="the analytic controller v6 (v5 + V6_PARAMS: the stand's per-leg calibration "
                            "estimate from the leg servos' error and its re-zero of the leg targets; section 24)")
        p.add_argument("--v7", action="store_true",
                       help="the analytic controller v7 (v6 + V7_PARAMS and the committed overrides "
                            "V7_PARAMS_SET; section 26)")
        p.add_argument("--v8", action="store_true",
                       help="the analytic controller v8 (v7 + V8_PARAMS: the forward range sensor as a second "
                            "wall trigger; section 28)")
        p.add_argument("--v9", action="store_true",
                       help="the analytic controller v9 (v8 + V9_PARAMS: the range trigger's own reaction, a turn "
                            "without v8's back-off; section 29)")
        p.add_argument("--v10", action="store_true",
                       help="the analytic controller v10 (v7 + V10_PARAMS and V10_PARAMS_SET: the weight shift of a "
                            "sidestep; docs/design-v6/2026-12-31-walk-v10-reach.md). With --set sat_p=2 "
                            "wz_share=0.6: v10r, the wide reach for combined commands")
        p.add_argument("--v11", action="store_true",
                       help="the analytic controller v11 (v10r + v9's range reaction; docs/design-v6/"
                            "2027-01-01-walk-v10r-range.md)")
        if name == "grid":
            p.add_argument("--scen", default=",".join(SCENARIOS))
            p.add_argument("--n", type=int, default=64)
            p.add_argument("--s0", type=int, default=1000)
            p.add_argument("--workers", type=int, default=12)
            p.add_argument("--via-env", action="store_true",
                           help="the env's own --walk-ref (recorded npz, residual 0.15) at a zero action")
            p.add_argument("--chain", default=None, metavar="PRESET[:LAG_HZ]",
                           help="add the measured servo response (referee_env chain), e.g. sts2026:8, "
                                "or an eval_precision --servo-chain name (measured, train-slow, ...)")
        if name == "record":
            p.add_argument("--out", default=None, help="default sim/walk_ref_v6ar.npz (v2: _v2.npz, v3: _v3.npz, v4: _v4.npz, "
                                                           "v5: _v5.npz)")
        if name == "film":
            p.add_argument("--out", required=True)
            p.add_argument("--view", default="side")
            p.add_argument("--cmd3", default="0.12,0,0")
            p.add_argument("--n", type=int, default=16)
        if name == "nominal":
            p.add_argument("--cmd3", default="0.12,0,0")
            p.add_argument("--seed", type=int, default=-1, help="-1: the clean plant; else a referee draw")
    a = ap.parse_args(argv)
    P = _params(a.set, a.v2, a.v3, a.v4, a.v5, a.v6, a.v7, a.v8, a.v9, a.v10, a.v11)
    t0 = time.time()
    K = make_consts(P)
    hdr = (f"# walk_ref_analytic {a.cmd}{' --feedback' if a.feedback else ''}  ({time.strftime('%Y-%m-%d')}; "
           f"params {dict(sorted(P.items())) or 'defaults'})")
    if a.cmd == "nominal":
        c = tuple(float(x) for x in a.cmd3.split(","))
        r = rollout(K, max(a.seed, 0), [(1.0, (0, 0, 0)), (11.0, c)], feedback=a.feedback, nominal=a.seed < 0,
                    overload=True)
        rep = r.pop("overload")
        print(hdr)
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
        top = sorted(rep.items(), key=lambda kv: -kv[1]["peak_torque"])[:6]
        print("peak |torque| / stall:", ", ".join(f"{j} {100 * v['peak_torque']:.0f}%" for j, v in top))
    elif a.cmd == "limits":
        env = referee_env(11.0, True)
        print(hdr)
        print("constants:", {k: round(K[k], 5) for k in ("x_trunk", "x_trunk_stand", "kappa_x", "kappa_y", "z_com",
                                                         "Tc", "zmp_y", "mass")})
        print()
        print("\n".join(limits_lines(K, env._lo, env._hi)))
        print()
        print("largest command per axis within: joints <= 180 deg/s, stance ankle <= 38 deg, knee bent >= 15 deg, "
              "swing toe tipped <= 8 deg, at f = 0.70 / 0.75 / 0.80:")
        for name, v, why, pk in command_max(K, env._lo, env._hi):
            print(f"  {name:<12} {v:+.3f}  (peak {pk:.0f} deg/s there; just past it: {', '.join(why)})")
    elif a.cmd == "grid":
        res = grid(P, a.scen.split(","), n=a.n, s0=a.s0, feedback=a.feedback, workers=a.workers,
                   via_env=a.via_env, chain=_chain(a.chain))
        print("\n".join(grid_lines(res, hdr + (" --via-env" if a.via_env else "") + (f" --chain {a.chain}" if a.chain else "") + f"  draws {a.n} (seeds {a.s0}..{a.s0 + a.n - 1})")))
        print(f"\n({time.time() - t0:.0f} s)")
    elif a.cmd == "lean":
        print(hdr)
        print("static: CoM ahead of the sole centre (mm, soles flat; the pads span -61 .. +61 mm about it)")
        print("walk: 0.12 m/s for 10 s on the clean plant with only this offset")
        print(f"{'zero offset (both legs)':<26} {'stand':>7} {'crouch':>7}  {'walk 0.12':>18}")
        for grp, off, s0_, s1_, f1, t1, d1, dist in lean_study(K, a.feedback):
            print(f"{grp + f' {off:+.0f} deg':<26} {1000 * s0_:>7.1f} {1000 * s1_:>7.1f}  "
                  f"{('fell ' + d1 + f' at {t1:.1f} s') if f1 else f'{dist:.2f} m':>18}")
    elif a.cmd == "record":
        print(record(a.out or (WALK_REF_V11 if a.v11 else WALK_REF_V10 if a.v10 else WALK_REF_V9 if a.v9 else WALK_REF_V8 if a.v8 else WALK_REF_V7 if a.v7 else WALK_REF_V6 if a.v6 else WALK_REF_V5 if a.v5 else WALK_REF_V4 if a.v4 else WALK_REF_V3 if a.v3 else WALK_REF_V2 if a.v2
                               else WALK_REF_DEFAULT), K))
    elif a.cmd == "film":
        c = tuple(float(x) for x in a.cmd3.split(","))
        r, frames, env = film(K, a.out, c, a.view, n=a.n, feedback=a.feedback)
        print(hdr)
        print("fell" if r["fell"] else "walked", a.out)
        for s in foot_clearance(env, frames):
            print(f"  swing {s['side']}: apex {s['apex_mm']:.1f} mm (lowest pad), {s['frames']} ticks in the air, "
                  f"sole pitch at touchdown {s['td_pitch_deg']:+.1f} deg")
    elif a.cmd == "audit":
        fr = {}
        for b in ((0.12, 0, 0), (0.15, 0, 0), (0, 0.08, 0), (0, 0, 0.5)):
            r = rollout(K, 0, [(1.0, (0, 0, 0)), (8.0, b)], feedback=a.feedback, nominal=True, film=True)
            fr[str(b)] = r["film"]
        print(hdr)
        print(f"{'poses':<34} {'self-pen. beyond design mm':>26}  {'arm-leg clearance mm':>20}  worst pair")
        for name, ex, pair, cl in audit(K, fr):
            print(f"{name:<34} {1000 * ex:>26.1f}  {1000 * cl:>20.1f}  {pair}")
    print(f"# {time.time() - t0:.0f} s", file=sys.stderr)


if __name__ == "__main__":
    main()

