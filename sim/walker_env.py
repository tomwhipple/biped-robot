"""Stage-2a: Gymnasium environment for the biped (CPU MuJoCo).

Wraps a plant (default build/v6/sim/bimo_biped_v6ar.xml) as a standard RL env so a policy can learn to walk
forward. Kept deliberately framework-light (plain MuJoCo, no MJX) so it runs on
the Mac for fast iteration; the reward/obs design carries over to the MJX port
(Stage 2b) unchanged.

Env contract (Gymnasium >=1.0):
    obs, info              = env.reset(seed=...)
    obs, rew, term, trunc, info = env.step(action)

Action  : 8 target joint angles, normalized to [-1, 1] (mapped to each joint's
          physical range). Written to the position actuators.
Obs (36): joint qpos (8), joint qvel (8), torso up-vector (3), torso linear
          vel (3), torso angular vel (3), previous action (8), plus torso
          height (1) and a phase clock sin/cos (2)  -> stable, Markov-ish state.
Reward  : forward velocity + upright + alive - energy - action-rate,
          plus optional gait-quality terms (feet air-time, single-support,
          lateral/yaw drift, torso rate) that default to 0 so old runs reproduce.
Terminate: torso falls (height above local ground < 0.18 m) or tips over
          (up-vector z < 0.4). On flat ground local ground z == 0, so this is
          identical to the original world-z check.
Terrain : optional procedural heightfield (terrain_amplitude > 0). The flat
          plane in the plant is swapped for an hfield geom at model-load
          time; height data is re-randomized every reset (smoothed uniform
          noise with a flattened spawn pad). Default (0.0) keeps the original
          flat-plane model byte-for-byte.
Actuator: actuator_model="sts3215" replaces the ideal MJCF position servos
          with a PD torque controller clamped to the STS3215 DC-motor
          torque-speed envelope, scaled to supply_voltage (2S=7.4 V default).
          Default "ideal" reproduces every old run bit-exactly.
Dash    : dash=True adds the 2 m dash objective -- the episode succeeds
          (terminates with finish_bonus) only when torso x >= dash_distance
          AND the robot is still upright dash_hold seconds later; time-to-2m
          is reported in info. Off by default.
"""
from __future__ import annotations
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import paths  # noqa: E402
import supply_sag  # noqa: E402  (#6: the bus sag kernel, shared with env_mjx)
import servo_thermal as thermal_kernel  # noqa: E402  (#6: servo temperature + over-temperature cutoff, shared with env_mjx)
import re
import numpy as np
import mujoco
import gymnasium as gym
from gymnasium import spaces

_XML = paths.v6_plant("bimo_biped_v6ar.xml")   # robot_plant.ROBOT_XML

# qpos/qvel layout: freejoint (7 pos+quat / 6 vel) then the hinge joints. The
# actuated-joint slices/index maps are derived per-instance from the loaded
# model (self._jqpos / self._jqvel / self._legL / self._legR), so both the
# 8-DOF plant and the 10-DOF hip-yaw plant work with no literals here.

# -- STS3215 servo datasheet numbers (Waveshare ST3215 wiki, checked 2026-07-11:
# https://www.waveshare.com/wiki/ST3215_Servo). "High torque, up to 30kg.cm@12V"
# and "No load Speed: 0.222sec/60deg (45RPM) @12V"; input voltage 6-12.6 V, so a
# 2S (7.4 V) or 3S (11.1 V) LiPo is in-spec. Stall torque and no-load speed are
# scaled linearly with supply voltage (standard DC-motor approximation).
_STS_STALL_12V = 2.94                       # N*m  (30 kg*cm)
# Datasheet says 0.222 s/60deg -> 4.712 rad/s at 12 V. MEASURED 2026-08-03
# on the assembled robot (tools/measure_servo_speed.py, R_knee free sweeps,
# 2140 ticks travel, both directions): ~2700 steps/s at 12.3 V = 4.14 rad/s,
# i.e. 86% of the datasheet line. Commanded goal speeds 500..2000 tracked
# within 0.5%, so this is the servo's ceiling, not a control artifact.
# 4.14 * (12.0/12.3) = 4.04 rad/s per 12 V.
_STS_NOLOAD_12V = 4.04                      # rad/s, measured (was 4.712)

# -- torso-top payload: GoPro MAX 360 camera, 154 g incl. battery, ~64 wide x
# 69 tall x 25 deep (mm), CG ~45 mm above the tower top plate with the folding
# finger mount => ~+0.08 m above the torso center. Box inertia via the compiler.
_PAYLOAD_REF = 0.154   # kg -- reference (real camera) mass for inertia scaling

# -- heightfield terrain constants -------------------------------------------
# Grid spans x in [cx-rx, cx+rx], y in [-ry, ry]; ~2 cm cells (feet are 8.4 cm
# long, so bumps are resolved well below foot scale). Long axis points +x so a
# full 10 s episode at >1 m/s stays on the field.
_HF_NROW, _HF_NCOL = 100, 600            # y rows, x cols
_HF_RX, _HF_RY, _HF_CX = 6.0, 1.0, 4.5   # meters: field spans x -1.5..10.5

# -- STS3215 encoder/bus quantization (quantize_ticks) ------------------------
# The deployment boundary, defined by sim/sil/harness.py + docs/sil-harness.md:
# the servo reports POSITION as a uint16 tick word (4096 ticks/rev, full scale
# 0..4095, "middle" 2048 == scsbus::kStepsPerRev / obs::Calibration) and
# VELOCITY as an integer reg-58 word in steps/s (sign-magnitude, 15-bit
# magnitude), and goal positions are written back as integer ticks. Mirrors
# harness.STEPS_PER_REV / RAD_PER_STEP / CENTER_STEPS / MAX_STEPS exactly, and
# is mirrored again in sim/mjx/env_mjx.py (parity gate 2i).
_TICK_STEPS_PER_REV = 4096
_TICK_RAD = 2.0 * np.pi / _TICK_STEPS_PER_REV   # one quantum, rad
_TICK_ZERO = 2048                                # zero_steps, nominal cal
_TICK_MAX = 4095                                 # encoder full scale
_TICK_VEL_MAX = 32767                            # reg-58 sign-magnitude |v|
# obs::goalSpeedSteps (actuation.h): goal speed = headroom x gap / tick, steps/s (goal_speed_slew;
# the same values as env_mjx's)
_GOAL_SPEED_HEADROOM = 1.25
_GOAL_SPEED_FLOOR = 50.0                         # steps/s (0 would mean UNLIMITED)
_GOAL_SPEED_MAX = 3400.0                         # steps/s, scsbus::kMaxGoalSpeed
# Per-joint direction signs. Cross-ref sim/sil/cal/cal_nominal.json ("dir":
# [1]*10 for the v3yaw joint order L_hip_yaw..R_ankle) == obs::Calibration's
# C++ default == harness.Calibration.nominal(): a correctly oriented, freshly
# "Set Middle Position"-ed robot has dir +1 on every joint. Kept as an explicit
# per-joint vector so a measured (dir=-1) calibration is a one-line change.
_TICK_DIR = 1.0
# Per-role tick-window centre, deg: the joint angle at the servo's mid tick
# 2048. An STS servo in position mode cannot cross its 0/4095 seam, so it
# reaches +-180 deg about this angle. 0 (every leg joint, the neck, the elbows)
# is the nominal calibration above and the arithmetic of _quant_angle is the
# old one bit for bit. The shoulder's range is -20..270 (issue #417, the
# forward get-up needs 255): its horn is indexed so 2048 sits at 125 deg, the
# middle of the range -- cad/v6/dimensions_v6.py ARM_SERVO_CENTER, and what the
# firmware's nominal calibration does with a range too wide for 2048 +-180 deg
# (sim/sil/harness.py nominal_zero_steps: zero_steps 626). Rounded to a whole
# number of ticks per servo at env construction. MIRRORED in env_mjx.
_TICK_CENTER_DEG = {"shoulder": 125.0}


def tick_center_vector(names):
    """Per-actuator tick-window centre, rad, rounded to whole ticks (0.0 where
    _TICK_CENTER_DEG names no role of the joint). Mirror of env_mjx's."""
    roles = {joint_role(n) for n in names} | set(names)
    spec = {k: v for k, v in _TICK_CENTER_DEG.items() if k in roles}
    deg = role_vector(names, spec, 0.0, "tick_center")
    return np.rint(np.radians(deg) / _TICK_RAD) * _TICK_RAD


def policy_range(m, physical=False, within_stops=False):
    """Per-actuator (lo, hi) the POLICY trains in, radians. MIRRORED in
    sim/mjx/env_mjx.py -- keep the two identical.

    The plant's JOINT limit is the mechanical stop: how far the joint can be
    driven before it hits metal. The POLICY range is a separate, narrower
    thing: action +-1 is defined as its edge, so moving it silently rescales
    every action a trained policy emits, and every scorecard with it.

    A plant declares the split by putting a ctrlrange on its <position>
    actuators; that is the policy range, and the joint limit is left as the
    mechanical stop. A plant that declares none falls back to the joint
    limit.

    This is the same split firmware/main/mech_envelope.h draws between
    obs_spec.h's kJointLo/kJointHi (policy, action scaling) and the bench
    clamp. tools/gen_obs_spec.py emits kJointLo/kJointHi from env._lo/_hi, so
    a run trained on a split plant still ships the POLICY range to the robot
    and the envelope's containment static_assert still holds.

    NOTE ctrlrange is in the actuator's own units and the compiler does NOT
    apply angle="degree" to it (unlike jnt_range) -- so a split plant spells
    its ctrlrange in radians. tests/test_rom_contacts.py pins those numbers.
    """
    jnt = m.actuator_trnid[:, 0]
    lo = np.array(m.jnt_range[jnt, 0], dtype=float)
    hi = np.array(m.jnt_range[jnt, 1], dtype=float)
    if physical:
        # ctrl_physical (2026-10-11): the policy may command the whole
        # mechanical stop (the CAD envelope) -- for the get-up, which needs
        # hip roll / knee travel the walking range never used
        return lo, hi
    jlo, jhi = lo.copy(), hi.copy()
    lim = np.asarray(m.actuator_ctrllimited).astype(bool)
    lo[lim] = np.asarray(m.actuator_ctrlrange)[lim, 0]
    hi[lim] = np.asarray(m.actuator_ctrlrange)[lim, 1]
    if within_stops:
        # ctrl_within_stops (2026-10-30): never a policy range past the
        # mechanical stop. The v6 plants' ankle ctrlrange is +-45 deg, its stop
        # +-40: a full-map action of +-1 drives the servo 5 deg into the stop
        # on hardware. Opt-in (config.json records it), so no older run's
        # action scaling moves.
        lo, hi = np.maximum(lo, jlo), np.minimum(hi, jhi)
    return lo, hi


# -- joint roles and per-servo stiffness: EXACT MIRROR of sim/mjx/env_mjx.py
# (read the comments there; tests/test_robot_plant.py pins the copies equal).
# Duplicated rather than imported so this env keeps its jax-free import graph.
LEG_ROLES = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll")
ARM_ROLES = ("shoulder", "elbow")
BODY_JOINTS = ("neck_yaw",)


def joint_role(name):
    """Role of an actuated joint by name, or None (mirror of env_mjx)."""
    if name in BODY_JOINTS:
        return name
    if name[:2] in ("L_", "R_") and name[2:] in LEG_ROLES + ARM_ROLES:
        return name[2:]
    return None



# The per-episode gait-clock draw, Hz, when a run does not set its own (--gait-freq).
GAIT_FREQ_RANGE = (1.25, 1.75)
GAIT_FREQ_MIN = 0.4       # Hz, the slowest clock a run may train at (both envs, train_mjx --gait-freq)


def cmd_obs_slice(env):
    """Where the command channels sit in the head (newest) observation frame, for the drivers that patch this
    tick's command in place (eval_precision.Driver, sil_twin, eval_stand_arm). The frame ends with the command,
    or, with obs_range (#417 section 28), with the command followed by the one range term."""
    hi = env.obs_frame - (1 if getattr(env, "obs_range", False) else 0)
    return slice(hi - env._ncmd, hi)


def deploy_gait_hz(cfg=None):
    """The fixed clock a policy runs at outside training (the firmware's
    obs::kGaitFreqHz, the SIL, the grader), from its run's config.json: the
    midpoint of the trained gait_freq_range, 1.5 Hz for a run without the setting."""
    lo, hi = (cfg or {}).get("gait_freq_range") or GAIT_FREQ_RANGE
    return 0.5 * (float(lo) + float(hi))


def mimic_lift_coefs(model, sg_pitch=None, hmax=0.08, n=33):
    """Calibration for the imitation reference's swing lift (mimic_lift):
    per leg (L, R), the hip-pitch and knee offsets from the home pose
    (qpos0) that raise the sole straight up by h with no fore-aft move,
    solved by Newton on MuJoCo kinematics (torso fixed) on the flexion
    branch, and fitted through the origin in u = sqrt(h):
        d(h) = u * (c0 + c1 u + c2 u^2)
    (the joint angles grow like sqrt(h) out of a straight leg). sg_pitch:
    the env's (hip, knee, ankle) pitch-axis signs; when given, the ankle
    keeps the sole level during the solve exactly as the reference does
    (mimic_sole_level), so the lift is the levelled sole's. Returns
    (ch, ck), each (2, 3), radians. Jax-free; both envs call it on their own
    model so the reference is identical in both."""
    import mujoco
    d = mujoco.MjData(model)
    q0 = model.qpos0.copy()
    torso = model.body("torso").id
    ch, ck = [], []
    for li, side in enumerate("LR"):
        jh, jk = model.joint(f"{side}_hip_pitch"), model.joint(f"{side}_knee")
        ah, ak = model.jnt_qposadr[jh.id], model.jnt_qposadr[jk.id]
        aa = model.jnt_qposadr[model.joint(f"{side}_ankle").id]
        sole = model.geom(f"{side}_sole").id

        def fk(x):
            d.qpos[:] = q0
            d.qpos[ah] += x[0]
            d.qpos[ak] += x[1]
            if sg_pitch is not None:
                s_h, s_k, s_a = (float(np.ravel(np.asarray(v))[li]) for v in sg_pitch)
                d.qpos[aa] -= (s_h * x[0] + s_k * x[1]) / s_a
            mujoco.mj_kinematics(model, d)
            R = d.xmat[torso].reshape(3, 3)
            p = R.T @ (d.geom_xpos[sole] - d.xpos[torso])
            return np.array([p[0], p[2]])
        base = fk(np.zeros(2))
        hs = np.linspace(0.0, hmax, n)
        sol, x = [np.zeros(2)], np.zeros(2)
        for h in hs[1:]:
            if not x.any():
                x = np.array([-0.08, -0.13])   # leave the straight leg on the flexion branch
            for _ in range(50):
                f0 = fk(x) - base - np.array([0.0, h])
                if np.abs(f0).max() < 1e-9:
                    break
                J = np.empty((2, 2))
                for j in range(2):
                    e = np.zeros(2)
                    e[j] = 1e-6
                    J[:, j] = (fk(x + e) - fk(x - e)) / 2e-6
                x = x - np.linalg.solve(J, f0)
            for jnt, v in ((jh, x[0]), (jk, x[1])):
                lo, hi = model.jnt_range[jnt.id]
                if model.jnt_limited[jnt.id] and not lo <= q0[model.jnt_qposadr[jnt.id]] + v <= hi:
                    raise ValueError(f"mimic_lift: {jnt.name} leaves its range at {h * 100:.1f} cm "
                                     f"({np.degrees(v):.1f} deg): wrong IK branch or lift too high")
            sol.append(x.copy())
        sol = np.array(sol)
        u = np.sqrt(hs)
        V = np.stack([u, u ** 2, u ** 3], axis=1)
        ch.append(np.linalg.lstsq(V, sol[:, 0], rcond=None)[0])
        ck.append(np.linalg.lstsq(V, sol[:, 1], rcond=None)[0])
    return np.array(ch), np.array(ck)


def dwell_swing(phase, dwell):
    """The gait clock's swing envelopes with a double-support DWELL (numpy; env_mjx mirrors it).

    Returns (sw_L, sw_R, y). Each half cycle keeps the swing foot DOWN for its first and last
    dwell/2 (both feet on the floor) and runs the sin-shaped swing in the middle 1 - dwell; L
    swings on the half where sin(phase) > 0, as the plain clock. y in [-1, 1] is the lateral
    shift profile: +1 = the torso fully over R (L swinging), -1 = over L; it crosses over in the
    middle half of each double-support band and holds the full shift through the dwell and the
    swing (the host stepper's gait: shift with both feet down, wait, raise, move, lower;
    2026-11-19). dwell = 0 is NOT handled here (the callers keep the plain clip(+-sin) path, so
    the default stays bit-exact)."""
    a = 0.5 * np.pi * float(dwell)
    ph = float(np.mod(phase, np.pi))
    left = float(np.mod(phase, 2.0 * np.pi)) < np.pi
    u = min(1.0, max(0.0, (ph - a) / (np.pi - 2.0 * a)))
    e = float(np.sin(np.pi * u))
    y = min(1.0, max(-1.0, float(np.sin(phase)) / float(np.sin(0.5 * a))))
    return (e if left else 0.0), (0.0 if left else e), y


def mimic_sway_coefs(model, sg_roll):
    """Calibration for the imitation reference's lateral weight shift
    (mimic_sway): per leg (L, R), the hip-roll offset from the home pose
    (qpos0), per metre, that moves the torso +y (toward the LEFT foot)
    relative to that leg's sole, with the ankle roll cancelling the hip roll
    exactly as the reference does (the sole stays parallel to the torso).
    Finite difference on MuJoCo kinematics, torso fixed: the sign comes from
    the model, not from axis conventions. sg_roll: the env's (hip roll,
    ankle roll) x-axis signs. Returns a (2,) array, rad/m. Jax-free; both
    envs call it on their own model so the reference is identical in both."""
    import mujoco
    d = mujoco.MjData(model)
    q0 = model.qpos0.copy()
    torso = model.body("torso").id
    out = []
    for li, side in enumerate("LR"):
        ar = model.jnt_qposadr[model.joint(f"{side}_hip_roll").id]
        aa = model.jnt_qposadr[model.joint(f"{side}_ankle_roll").id]
        s_hr, s_ar = (float(np.ravel(np.asarray(v))[li]) for v in sg_roll)
        sole = model.geom(f"{side}_sole").id

        def y(x):
            d.qpos[:] = q0
            d.qpos[ar] += x
            d.qpos[aa] -= s_hr * x / s_ar
            mujoco.mj_kinematics(model, d)
            R = d.xmat[torso].reshape(3, 3)
            return float((R.T @ (d.geom_xpos[sole] - d.xpos[torso]))[1])
        dy = (y(1e-4) - y(-1e-4)) / 2e-4       # sole y in the torso frame, per rad
        if abs(dy) < 0.05:
            raise ValueError(f"mimic_sway: {side} hip roll barely moves the sole ({dy:.3f} m/rad)")
        out.append(-1.0 / dy)                  # torso +y vs the sole = sole -y vs the torso
    return np.array(out)


# The imitation reference's stride saturation (rad): fore-aft hip pitch, lateral hip roll.
MIMIC_A_MAX, MIMIC_B_MAX = 0.45, 0.3


def mimic_lead_out(model, sg_roll, default, lo, hi, i_roll, i_aroll=None):
    """Calibration for the volume imitation reference (mimic_volume_ref, #263): per leg (L, R),
    the sign s such that a hip-roll offset of +s moves that leg's sole OUTWARD (L +y, R -y in
    the torso frame; finite difference on MuJoCo kinematics, torso fixed, so the sign comes
    from the model), and the largest lateral stride amplitude B the lead-out profile can use:
    the swing roll spans [0, 2|B|] outward of the home pose, so 2|B| must fit the hip roll's
    outward range and, with ankle-roll joints (i_aroll, sg_roll), the opposite ankle roll that
    keeps the sole level -- in the env's own policy-joint ranges (default, lo, hi: per policy
    joint; i_roll / i_aroll: the (L, R) indices), the ones _mimic_ref clips to. Capped at
    MIMIC_B_MAX. Returns ((2,) signs, b_max). Jax-free; both envs call it on their own model
    and ranges so the reference is identical in both."""
    import mujoco
    d = mujoco.MjData(model)
    q0 = model.qpos0.copy()
    torso = model.body("torso").id
    default, lo, hi = (np.asarray(v, dtype=float) for v in (default, lo, hi))
    signs, room = [], []

    def room_of(i, off_sign):
        return float(hi[i] - default[i]) if off_sign > 0 else float(default[i] - lo[i])
    for li, side in enumerate("LR"):
        ar = model.jnt_qposadr[model.joint(f"{side}_hip_roll").id]
        sole = model.geom(f"{side}_sole").id

        def y(x):
            d.qpos[:] = q0
            d.qpos[ar] += x
            mujoco.mj_kinematics(model, d)
            R = d.xmat[torso].reshape(3, 3)
            return float((R.T @ (d.geom_xpos[sole] - d.xpos[torso]))[1])
        dy = (y(1e-4) - y(-1e-4)) / 2e-4
        if abs(dy) < 0.05:
            raise ValueError(f"mimic_volume_ref: {side} hip roll barely moves the sole ({dy:.3f} m/rad)")
        s = float(np.sign(dy)) * (1.0 if side == "L" else -1.0)
        signs.append(s)
        room.append(room_of(int(np.ravel(i_roll)[li]), s))
        if i_aroll is not None:
            s_hr, s_ar = (float(np.ravel(np.asarray(v))[li]) for v in sg_roll)
            room.append(room_of(int(np.ravel(i_aroll)[li]), -s_hr * s / s_ar))
    return np.array(signs), float(min(MIMIC_B_MAX, 0.5 * min(room)))


# The turn reference's per-leg sole-yaw amplitude cap (rad): |Y| = wz / (4 f) and each leg's yaw
# spans [0, 2|Y|] outward of home (toe out), so the soles open to a V of 4|Y| at the leading foot's
# touchdown. 0.35 leaves wz = 1 rad/s at 0.75 Hz unsaturated and fits the robot's +/-0.785 rad
# hip-yaw policy range (FK record: docs/design-v6/2026-11-23-volume-reference-turn.md).
MIMIC_Y_MAX = 0.35


def mimic_turn_out(model, default, lo, hi, i_yaw):
    """Calibration for the turn imitation reference (mimic_turn_ref, #263): per leg (L, R), the
    joint sign k such that a hip-yaw offset of +k rotates that leg's sole by +1 rad about the
    torso's z axis (CCW seen from above; finite difference on MuJoCo kinematics, torso fixed, so
    the sign comes from the model), and the largest per-leg yaw amplitude Y the lead-out profile
    can use: each leg's sole yaw spans [0, 2|Y|] OUTWARD of home (toe out: L CCW, R CW), so 2|Y|
    must fit the hip yaw's outward range in the env's own policy-joint ranges (default, lo, hi:
    per policy joint; i_yaw: the (L, R) indices), the ones _mimic_ref clips to. Capped at
    MIMIC_Y_MAX. Returns ((2,) signs, y_max). Jax-free; both envs call it on their own model and
    ranges so the reference is identical in both."""
    import mujoco
    d = mujoco.MjData(model)
    q0 = model.qpos0.copy()
    torso = model.body("torso").id
    default, lo, hi = (np.asarray(v, dtype=float) for v in (default, lo, hi))
    signs, room = [], []
    for li, side in enumerate("LR"):
        ay = model.jnt_qposadr[model.joint(f"{side}_hip_yaw").id]
        sole = model.geom(f"{side}_sole").id

        def yaw(x):
            d.qpos[:] = q0
            d.qpos[ay] += x
            mujoco.mj_kinematics(model, d)
            R = d.xmat[torso].reshape(3, 3).T @ d.geom_xmat[sole].reshape(3, 3)
            return float(np.arctan2(R[1, 0], R[0, 0]))
        dpsi = (yaw(1e-4) - yaw(-1e-4)) / 2e-4
        if abs(abs(dpsi) - 1.0) > 0.05:
            raise ValueError(f"mimic_turn_ref: {side} hip yaw turns the sole {dpsi:.3f} rad/rad, "
                             "not about the vertical")
        k = float(np.sign(dpsi))
        signs.append(k)
        out = (1.0 if side == "L" else -1.0) * k          # the joint direction of toe-out
        i = int(np.ravel(i_yaw)[li])
        room.append(float(hi[i] - default[i]) if out > 0 else float(default[i] - lo[i]))
    return np.array(signs), float(min(MIMIC_Y_MAX, 0.5 * min(room)))


# toe-out direction of each sole's yaw (L, R), CCW-positive about the torso's z
MIMIC_TURN_OUT = (1.0, -1.0)
# hip roll (rad) the turn's leading foot stands out by, per rad of its toe-out 2|Y|: room for the
# heels in the V. Without it the robot plant's feet overlap from a ~0.5 rad/s pivot; with 0.3 the
# legs keep >= 10 mm apart over the volume (the closest: a slow walk with a full-rate turn)
MIMIC_TURN_ROOM = 0.3


MIMIC_CAL_N = 46           # points per travel table (mimic_travel_cal)


def mimic_travel_cal(model, default, i_pitch, i_knee, i_ankle, i_roll, i_aroll, sg_pitch,
                     sg_roll, lead_out, b_max, n=MIMIC_CAL_N):
    """Calibration for the volume imitation reference's travel (mimic_volume_cal, #263): forward
    kinematics of the reference's STANCE leg on the env's own model and default pose, torso
    fixed. Over a stance half (xn from +1 to -1) a leg's hip pitch sweeps hp0 - a -> hp0 + a
    (knee at its default, ankle as _mimic_ref sets it: sole-level with sg_pitch, else plain)
    and its hip roll r0 + b + |b| s_out -> r0 - b + |b| s_out (lead_out signs; the ankle roll
    cancels it with sg_roll when i_aroll is given). The body travels minus the stance sole's
    sweep. Returns (a (n,), ta (2, n), b (n,), tb (n,)): per leg (L, R) the fore-aft travel per
    gait cycle if both legs strode a (twice the leg's stance sweep), on a in [0, MIMIC_A_MAX];
    and the lateral travel per cycle of the two legs at amplitude b, on b in [0, b_max]. Both
    are odd in their amplitude (the stance sweep reverses), so _mimic_ref inverts them on
    |travel| (mimic_cal_stride). Jax-free; both envs call it on their own model and joint
    indices so the reference is identical in both. Record:
    docs/design-v6/2026-11-24-volume-reference-travel-calibration.md."""
    import mujoco
    d = mujoco.MjData(model)
    torso = model.body("torso").id
    default = np.asarray(default, dtype=float)
    a = np.linspace(0.0, MIMIC_A_MAX, n)
    b = np.linspace(0.0, float(b_max), n)
    ta, tb = np.zeros((2, n)), np.zeros(n)
    for li, side in enumerate("LR"):
        roles = {"hip_pitch": i_pitch, "knee": i_knee, "ankle": i_ankle, "hip_roll": i_roll}
        if i_aroll is not None:
            roles["ankle_roll"] = i_aroll
        adr = {r: model.jnt_qposadr[model.joint(f"{side}_{r}").id] for r in roles}
        q0 = {r: float(default[int(np.ravel(ix)[li])]) for r, ix in roles.items()}
        sgp = None if sg_pitch is None else [float(np.ravel(v)[li]) for v in sg_pitch]
        sgr = None if i_aroll is None else [float(np.ravel(v)[li]) for v in sg_roll]
        s_out = float(np.ravel(lead_out)[li])

        def sole(dp, dr):
            d.qpos[:] = model.qpos0
            for r, v in q0.items():
                d.qpos[adr[r]] = v
            d.qpos[adr["hip_pitch"]] += dp
            d.qpos[adr["ankle"]] -= dp if sgp is None else sgp[0] * dp / sgp[2]
            d.qpos[adr["hip_roll"]] += dr
            if sgr is not None:
                d.qpos[adr["ankle_roll"]] -= sgr[0] * dr / sgr[1]
            mujoco.mj_kinematics(model, d)
            R = d.xmat[torso].reshape(3, 3)
            return R.T @ (d.geom_xpos[model.geom(f"{side}_sole").id] - d.xpos[torso])
        for k in range(n):
            ta[li, k] = 2.0 * (sole(-a[k], 0.0)[0] - sole(a[k], 0.0)[0])
            tb[k] += sole(0.0, b[k] * (1.0 + s_out))[1] - sole(0.0, b[k] * (s_out - 1.0))[1]
    for t, what in ((ta[0], "L fore-aft"), (ta[1], "R fore-aft"), (tb, "lateral")):
        if not np.all(np.diff(t) > 0.0):
            raise ValueError(f"mimic_volume_cal: the {what} travel is not monotone in the "
                             "stride amplitude on this plant")
    return a, ta, b, tb


def mimic_cal_stride(t, tab_t, tab_a, k_end, xp=np):
    """The stride amplitude whose travel per cycle is t, from a mimic_travel_cal table (tab_t
    increasing from 0, tab_a its amplitudes): odd in t, piecewise linear inside the table and
    linear past its end with the end slope k_end, so a command past the cap still maps past it
    and the reference's saturation scale brings it back. xp: np (CPU env) or jax.numpy."""
    at = xp.abs(t)
    return xp.sign(t) * (xp.interp(at, tab_t, tab_a) + k_end * xp.maximum(at - tab_t[-1], 0.0))


DQ_OBS_WINDOW_MAX = 8      # ticks (160 ms): the history the dq obs window can reach


def parse_dq_obs_window(spec):
    """dq_obs_window -> (lo, hi) control ticks, or None when off. Accepts None, 0, N,
    (lo, hi) / [lo, hi], or the CLI strings "N" / "lo,hi". Shared by env_mjx and the
    CPU env so both read a config.json the same way."""
    if spec is None:
        return None
    if isinstance(spec, str):
        spec = [int(x) for x in spec.split(",")]
    if isinstance(spec, (int, np.integer)):
        spec = (int(spec), int(spec))
    spec = [int(x) for x in spec]
    if len(spec) == 1:
        spec = spec * 2
    if len(spec) != 2:
        raise ValueError(f"dq_obs_window {spec}: want N or lo,hi")
    lo, hi = spec
    if lo == 0 and hi == 0:
        return None
    if not 1 <= lo <= hi <= DQ_OBS_WINDOW_MAX:
        raise ValueError(f"dq_obs_window {spec}: need 1 <= lo <= hi <= {DQ_OBS_WINDOW_MAX}")
    return (lo, hi)


ROLL_SERIES_ROLES = ("hip", "ankle")
# per-side roles (2026-11-28, #6 gear compliance): the flight records put the left stance chain's
# give at about twice the right's (docs/design-v6/2026-11-28-gear-compliance.md)
ROLL_SERIES_SIDE_ROLES = ("L_hip", "R_hip", "L_ankle", "R_ankle")


def parse_roll_series_k(spec):
    """roll_series_k -> {"hip": (lo, hi), "ankle": (lo, hi)} N m/rad (a role left out is
    rigid), or None when off. Accepts None / "" / {}, the CLI string "hip=LO:HI,ankle=LO:HI"
    (a single value = no DR) or the dict config.json stores ({"hip": [lo, hi], ...} or
    numbers). Shared by env_mjx and the CPU env so both read a config.json the same way.
    Per side: a key "L_hip", "R_hip", "L_ankle" or "R_ankle" sets that one joint's k and
    overrides its role's on that side. With any side key the result is per side
    ({"L_hip": ..., "R_hip": ...}, a role key filling both of its sides unless a side key
    overrides it), and every side draws its own k (roll_series_role_names)."""
    if spec is None or spec == "" or spec == {}:
        return None
    if isinstance(spec, str):
        d = {}
        for tok in spec.split(","):
            tok = tok.strip()
            if not tok:
                continue
            k, eq, v = tok.partition("=")
            if not eq:
                raise ValueError(f"roll_series_k {spec!r}: want hip=LO:HI,ankle=LO:HI")
            d[k.strip()] = [float(x) for x in v.split(":")]
        spec = d
    out = {}
    for k, v in dict(spec).items():
        if k not in ROLL_SERIES_ROLES + ROLL_SERIES_SIDE_ROLES:
            raise ValueError(f"roll_series_k: role {k!r} not in "
                             f"{ROLL_SERIES_ROLES + ROLL_SERIES_SIDE_ROLES}")
        v = [float(v)] if isinstance(v, (int, float, np.integer, np.floating)) else [float(x) for x in v]
        if len(v) == 1:
            v = v * 2
        if len(v) != 2 or not (0.0 < v[0] <= v[1] < float("inf")):
            raise ValueError(f"roll_series_k {k}={v}: need 0 < lo <= hi (N m/rad)")
        out[k] = (v[0], v[1])
    if any(k in ROLL_SERIES_SIDE_ROLES for k in out):
        side = {}
        for r in ROLL_SERIES_SIDE_ROLES:
            if r in out:
                side[r] = out[r]
            elif r[2:] in out:
                side[r] = out[r[2:]]
        out = side
    return out or None


def roll_series_role_names(spec):
    """The roles a parsed roll_series_k draws one k for: ROLL_SERIES_ROLES (L and R share it)
    or, when the spec is per side, ROLL_SERIES_SIDE_ROLES."""
    return (ROLL_SERIES_SIDE_ROLES if spec and any(k in ROLL_SERIES_SIDE_ROLES for k in spec)
            else ROLL_SERIES_ROLES)


ROLL_PLAY_MAX_DEG = 30.0
# roll_play_deg keys: a role (both sides), or one side's joint ("L_hip" = L_hip_roll), which
# overrides its role's range on that side
ROLL_PLAY_KEYS = ROLL_SERIES_ROLES + tuple(f"{s}_{r}" for s in "LR" for r in ROLL_SERIES_ROLES)


def parse_roll_play_deg(spec):
    """roll_play_deg -> {"hip": (lo, hi), "ankle": (lo, hi)} deg peak to peak (a role left out
    has no play), or None when off. Accepts None / "" / {}, one range for all four rolls
    ("LO:HI", or one value = no DR), per role ("hip=LO:HI,ankle=LO:HI") or the dict config.json
    stores ({"hip": [lo, hi], ...} or numbers). Shared by env_mjx and the CPU env.
    Per side: "L_hip", "R_hip", "L_ankle", "R_ankle" keys set that one joint's range and override
    the role's on that side ("hip=3:5,L_hip=8:10,ankle=4:6": the L hip roll 8..10, the R 3..5)."""
    if spec is None or spec == "" or spec == {}:
        return None
    if isinstance(spec, (int, float, np.integer, np.floating)):
        spec = {r: float(spec) for r in ROLL_SERIES_ROLES}
    elif isinstance(spec, str):
        d = {}
        for tok in spec.split(","):
            tok = tok.strip()
            if not tok:
                continue
            k, eq, v = tok.partition("=")
            if not eq:          # one range for every roll joint
                v, k = k, None
            try:
                vals = [float(x) for x in v.split(":")]
            except ValueError:
                raise ValueError(f"roll_play_deg {spec!r}: want LO:HI or hip=LO:HI,ankle=LO:HI"
                                 f" (per side: L_hip=, R_hip=, L_ankle=, R_ankle=)")
            for r in (ROLL_SERIES_ROLES if k is None else (k.strip(),)):
                d[r] = vals
        spec = d
    out = {}
    for k, v in dict(spec).items():
        if k not in ROLL_PLAY_KEYS:
            raise ValueError(f"roll_play_deg: key {k!r} not in {ROLL_PLAY_KEYS}")
        v = [float(v)] if isinstance(v, (int, float, np.integer, np.floating)) else [float(x) for x in v]
        if len(v) == 1:
            v = v * 2
        if len(v) != 2 or not (0.0 <= v[0] <= v[1] <= ROLL_PLAY_MAX_DEG):
            raise ValueError(f"roll_play_deg {k}={v}: need 0 <= lo <= hi <= {ROLL_PLAY_MAX_DEG:g} (deg)")
        out[k] = (v[0], v[1])
    return out if any(hi > 0.0 for _, hi in out.values()) else None


def roll_play_bounds(spec, servo_names):
    """per servo (lo, hi) half-widths of the roll play, rad (0 off the four rolls). A side's own
    key ("L_hip") wins over its role's ("hip")."""
    role = roll_series_roles(servo_names)
    lo, hi = np.zeros(len(servo_names)), np.zeros(len(servo_names))
    for i, r in enumerate(role):
        if r < 0:
            continue
        own = f"{servo_names[i][0]}_{ROLL_SERIES_ROLES[r]}"
        key = own if own in spec else ROLL_SERIES_ROLES[r]
        if key in spec:
            a, b = spec[key]
            lo[i], hi[i] = 0.5 * np.deg2rad(a), 0.5 * np.deg2rad(b)
    return lo, hi


def roll_play_substep(cur, q, shaft, h, lim, xp=np):
    """One substep of the roll play (roll_play_deg), numpy or jax (the operators only).

    The servo shaft is position-controlled and is what the encoder reads; the link floats
    inside +/-h of it with no torque between them. A free shaft runs toward the set point
    `cur` at up to the no-load speed (lim = w0 x sim_dt per substep); where that would carry
    it past the link's band edge, the link holds it at the edge (shaft = link -/+ h) and the
    servo's PD acts on the link through the contact. -> (engaged, sign of the contact,
    the shaft after the substep). Rows with h = 0 are not play joints (the caller masks them).
    xp: numpy (walker_env) or jax.numpy (env_mjx)."""
    s_c = shaft + xp.clip(cur - shaft, -lim, lim)
    e = s_c - q
    sg = xp.sign(e)
    eng = xp.abs(e) > h
    return eng, sg, xp.where(eng, q + sg * h, s_c)


# The foot-off sag (footoff_sag; #297, hw_sessions/2026-11-16/DESIGN_moving_lift_gait.md section 1):
# when a foot leaves the floor the robot's body rolls toward it, beyond the stance encoders, by a
# per-side angle (fit: 6.4 deg on a LEFT stance, 2.9 on a RIGHT one), released over ~0.66 s, and
# rings there (2.0 Hz, damping ratio 0.05 in the fit). The plant's form: a spring FOOTOFF_SAG_K in
# series with each hip-roll and ankle-roll servo, beyond its encoder (quasi-static, as
# roll_series_k: the link sees the PD x k/(kp+k), the encoder reads link + deflection), whose rest
# angle carries a preload toward the other foot that scales with this foot's share of the floor
# load (its sole pads' penetration). In double support the two legs' preloads push against each
# other through the floor; as the other foot unloads, the stance leg's preload is released and the
# body sags onto the springs as fast as the swing foot rises. FOOTOFF_SAG_ANKLE_SHARE of the preload
# sits at the ankle (it rolls the whole body over the foot), the rest at the hip (it tilts the
# torso over the stance leg). It is a model of the beyond-encoder roll yield, as roll_play_deg and
# roll_series_k are, and replaces them. Calibrated on grade.py's plant against the 2026-11-16 track
# walks (experiments/roll-balance/footoff_sag.py; the README's "The foot-off sag"): with K and GAIN
# below, a value of X deg gives a replayed static sag of about X deg.
FOOTOFF_SAG_ANKLE_SHARE = 0.3  # the preload's share at the ankle roll (design note: ~30 % whole body)
FOOTOFF_SAG_K = 60.0          # N m/rad, the series springs (hip and ankle rolls, both sides)
FOOTOFF_SAG_GAIN = 0.5        # the springs' rest offset (rad) per rad of the requested static sag
FOOTOFF_SAG_MAX_DEG = 20.0


def parse_footoff_sag(spec):
    """footoff_sag -> {"L": (lo, hi), "R": (lo, hi)} deg (a side left out has no preload; the
    springs are on all four rolls whenever the term is on), or None when off. Accepts None / "" /
    {}, "L=6.4,R=2.9" (a value per STANCE side: the sag toward the lifted foot while that foot
    stands alone), "L=3.2:9.6,R=1.5:4.4" (a uniform per-episode draw per side), one value for
    both sides, or the dict config.json stores ({"L": [lo, hi], ...})."""
    if spec is None or spec == "" or spec == {} or spec is False:
        return None
    if isinstance(spec, (int, float, np.integer, np.floating)):
        spec = {"L": float(spec), "R": float(spec)}
    elif isinstance(spec, str):
        d = {}
        for tok in spec.split(","):
            tok = tok.strip()
            if not tok:
                continue
            k, eq, v = tok.partition("=")
            if not eq:
                v, k = k, None
            try:
                vals = [float(x) for x in v.split(":")]
            except ValueError:
                raise ValueError(f"footoff_sag {spec!r}: want L=LO:HI,R=LO:HI (deg)")
            for s_ in ("LR" if k is None else (k.strip(),)):
                d[s_] = vals
        spec = d
    out = {}
    for k, v in dict(spec).items():
        if k not in ("L", "R"):
            raise ValueError(f"footoff_sag: key {k!r} not L / R")
        v = [float(v)] if isinstance(v, (int, float, np.integer, np.floating)) else [float(x) for x in v]
        if len(v) == 1:
            v = v * 2
        if len(v) != 2 or not (0.0 <= v[0] <= v[1] <= FOOTOFF_SAG_MAX_DEG):
            raise ValueError(f"footoff_sag {k}={v}: need 0 <= lo <= hi <= {FOOTOFF_SAG_MAX_DEG:g} (deg)")
        out[k] = (v[0], v[1])
    return out or None


def footoff_sag_layout(servo_names, ankle_share=None):
    """(mask, side, sign, part) per servo: mask 1.0 on the hip and ankle rolls (the springs),
    side 0 = L / 1 = R, sign = the link-angle direction that rolls the body toward the OTHER
    foot (every roll axis is +x and each roll joint's child is the body below it: with that foot
    on the floor, +q rolls everything above the joint to the robot's left), part = the share of
    the preload the joint carries (FOOTOFF_SAG_ANKLE_SHARE at the ankle, the rest at the hip)."""
    a = FOOTOFF_SAG_ANKLE_SHARE if ankle_share is None else float(ankle_share)
    mask = np.array([1.0 if n.endswith(("hip_roll", "ankle_roll")) else 0.0 for n in servo_names])
    side = np.array([1 if n.startswith("R_") else 0 for n in servo_names], dtype=np.int64)
    sign = np.where(side == 0, -1.0, 1.0)
    part = np.array([a if n.endswith("ankle_roll") else (1.0 - a) if n.endswith("hip_roll") else 0.0
                     for n in servo_names])
    return mask, side, sign, part


# #417 R11 (docs/design-v6/2026-12-22-walk-ref-analytic.md section 24): the per-leg calibration tilt
# ("rock") DR. With the sole flat a leg's sagittal zero offsets tilt the pelvis by
# -(off_ankle - off_knee + off_hip_pitch) (leg_ik: q_ankle = sole_pitch + q_knee - q_hip; the ankle is
# toe-down +). lean = the mean of the two legs' tilts, rock = half their difference (L - R).
# On a share of the episodes zero_offset_rock_deg adds r ~ U(-R, R) to the rock with the lean kept: the
# left leg's tilt +r, the right leg's -r, each split in thirds over hip pitch, knee and ankle pitch
# (the minimum-norm split, every joint has a unit coefficient in the tilt), clipped per joint.
ROCK_JOINTS = (("ankle", -1.0), ("knee", 1.0), ("hip_pitch", -1.0))   # dq per unit tilt change, / 3
ROCK_CLIP_DEG = 3.0       # deg: no pitch-chain joint's total zero offset exceeds this with the option on


def rock_layout(servo_names):
    """(n_servo,) w: zero_off + r w moves the left leg's sole-flat tilt by +r and the right leg's by -r
    (rad per rad): -/+1/3 on the ankle, +/-1/3 on the knee, -/+1/3 on the hip pitch, 0 elsewhere"""
    w = np.zeros(len(servo_names))
    for i, n in enumerate(servo_names):
        for j, js in ROCK_JOINTS:
            if n == f"L_{j}":
                w[i] = js / 3.0
            elif n == f"R_{j}":
                w[i] = -js / 3.0
    if np.count_nonzero(w) != 6:
        raise ValueError(f"rock_layout: want L/R hip_pitch, knee, ankle in {servo_names}")
    return w


def rock_apply(zero_off, r, w, clip_rad, xp=np):
    """zero_off + r w, the six pitch-chain joints clipped to +-clip_rad (the others as drawn). numpy or jax"""
    return xp.where(w != 0.0, xp.clip(zero_off + r * w, -clip_rad, clip_rad), zero_off)


def leg_tilts(servo_names, zero_off):
    """(tilt_L, tilt_R, lean, rock), the units of zero_off: tilt = -(ankle - knee + hip_pitch) per leg,
    lean their mean, rock half their difference (L - R). zero_off (..., n_servo), numpy"""
    zo = np.asarray(zero_off)
    ix = {n: i for i, n in enumerate(servo_names)}
    t = [-(zo[..., ix[f"{s}_ankle"]] - zo[..., ix[f"{s}_knee"]] + zo[..., ix[f"{s}_hip_pitch"]]) for s in "LR"]
    return t[0], t[1], 0.5 * (t[0] + t[1]), 0.5 * (t[0] - t[1])


def check_rock(zero_offset_deg, rock_deg, rock_prob):
    """the zero_offset_rock_* arguments' constraints (both envs); raises ValueError"""
    if rock_deg < 0.0 or not 0.0 <= rock_prob <= 1.0:
        raise ValueError(f"zero_offset_rock_deg {rock_deg} must be >= 0 and zero_offset_rock_prob "
                         f"{rock_prob} in [0, 1]")
    if rock_deg > 0.0:
        if not rock_prob > 0.0:
            raise ValueError("zero_offset_rock_deg needs zero_offset_rock_prob > 0")
        if not 0.0 < zero_offset_deg <= ROCK_CLIP_DEG:
            raise ValueError(f"zero_offset_rock_deg adds to the zero-offset draw: needs 0 < zero_offset_deg "
                             f"<= {ROCK_CLIP_DEG:g} (the per-joint clip), got {zero_offset_deg}")


def footoff_load_share(pad_z, pad_r, xp=np):
    """(2,) each foot's share of the floor load, from its sole pads' penetration: pad_z (2, P)
    pad-centre heights above the local ground, pad_r their radius. 0 for a foot off the floor;
    both 0 with both feet up. numpy or jax (the operators only)."""
    pen = xp.sum(xp.maximum(pad_r - pad_z, 0.0), axis=1)
    return pen / xp.maximum(xp.sum(pen), 1e-9)


SLIP_PAD_BAND = 1e-3   # m: a pad this close to its foot's lowest pad carries the slip reading (the band of
                       # env_mjx._foot_contacts under Warp)


def sole_slip_speed(cvel, com, pads, pad_r, xp=np):
    """(2,) m/s: each foot's horizontal speed where it stands, for w_feet_slip with slip_at_sole. The mean
    over the foot's lowest pads (within SLIP_PAD_BAND of the lowest) of the speed of the foot at the pad's
    underside. cvel (2, 6) the foot bodies' com-based velocity (angular, linear), com (3,) the point it is
    taken about (data.subtree_com of their root body), pads (2, P, 3) pad centres, pad_r their radius.
    The reference point cancels, so a stale CoM does not move it. numpy or jax (the operators only)."""
    r = pads - com
    w, v = cvel[:, None, :3], cvel[:, None, 3:]
    rz = r[..., 2] - pad_r
    vx = v[..., 0] + w[..., 1] * rz - w[..., 2] * r[..., 1]
    vy = v[..., 1] + w[..., 2] * r[..., 0] - w[..., 0] * rz
    z = pads[..., 2]
    low = (z - xp.min(z, axis=1, keepdims=True) < SLIP_PAD_BAND) * 1.0
    return xp.sum(low * xp.sqrt(vx ** 2 + vy ** 2 + 1e-12), axis=1) / xp.sum(low, axis=1)


def footoff_sag_shift(theta, share, side, sign, part):
    """per servo: the spring's rest angle (rad, link side) under this tick's load shares:
    sign x part x theta[side] x share[side] on the roll joints. theta (2,) rad per side."""
    return part * sign * theta[side] * share[side]


def parse_trim_T(spec):
    """'Llo:Lhi,Rlo:Rhi' (deg) -> ((Llo, Lhi), (Rlo, Rhi)); a single value is a fixed trim."""
    out = []
    for part in str(spec).split(","):
        a, _, b = part.partition(":")
        out.append((float(a), float(b or a)))
    if len(out) != 2:
        raise ValueError(f"stance_trim_T {spec!r}: want 'Llo:Lhi,Rlo:Rhi'")
    return tuple(out)


def roll_series_roles(servo_names, per_side=False):
    """per servo: index into ROLL_SERIES_ROLES (hip_roll -> 0, ankle_roll -> 1), -1 otherwise;
    per_side: into ROLL_SERIES_SIDE_ROLES (L_hip_roll -> 0, R_hip_roll -> 1, L_ankle_roll -> 2,
    R_ankle_roll -> 3)."""
    role = np.array([0 if n.endswith("hip_roll") else 1 if n.endswith("ankle_roll") else -1
                     for n in servo_names], dtype=np.int64)
    if per_side:
        side = np.array([0 if n[:2] == "L_" else 1 for n in servo_names], dtype=np.int64)
        role = np.where(role >= 0, 2 * role + side, -1)
    return role


def march_unload_term(com, stance_w, swing_w, foot_clear, tgt_clear, on, xp=np):
    """The ungated march lift term (w_march_unload), numpy or jax (the operators only):

        r = on * 0.5 * (u + h)
        u = clip(((c - p_sw) . e) / |e|^2, 0, 1),  e = p_st - p_sw   (horizontal: x, y)
        h = clip(foot_clear / tgt_clear, 0, 1)

    c is the whole-robot CoM, p_sw / p_st the commanded swing / stance sole centres. u is the
    swing foot's static unloading by the lever rule (0 = the CoM over the swing sole, all the
    weight on it; 1 = over the stance sole, none), h the swing sole's height as a fraction of
    the commanded swing height (lift_height + c6). Neither is gated on contact or clearance, so
    the foot that has never lifted is paid from the first millimetre of weight shift and of
    lift. Symmetric in L/R by construction (only "commanded swing" / "stance" enter).
    on: 1.0 during a gait-clock march (traj mode 4) with the lift channel set, else 0."""
    ex, ey = stance_w[0] - swing_w[0], stance_w[1] - swing_w[1]
    u = xp.clip(((com[0] - swing_w[0]) * ex + (com[1] - swing_w[1]) * ey)
                / xp.maximum(ex * ex + ey * ey, 1e-6), 0.0, 1.0)
    h = xp.clip(foot_clear / xp.maximum(tgt_clear, 1e-6), 0.0, 1.0)
    return on * 0.5 * (u + h)


def march_both_update(cur, last, s, swing_r, on, xp=np):
    """The two-foot (AND) march term (w_march_both), numpy or jax (the operators only).

    Every march reward so far (w_lift, w_knee_high, the clearance-gated kernels, the ungated
    w_march_unload) pays each foot's swing on its own and the two are added, so a policy that
    marches well on one foot and keeps the other planted collects about half of everything:
    all 20 seeds that found a march (11-10 .. 11-12) settled there, the warm start picking the side. This
    term pays the WEAKER foot: per foot the best 0.5 (u + h) (march_unload_term's score) over
    its last completed commanded swing, and r = on * min(L, R). A one-legged march earns at
    most the planted foot's unloading; the gradient of the min flows to that foot.

    cur, last: (2,) [L, R], the running best of the swing in progress and the latched best of
    the last completed swing; s: this tick's score of the commanded swing foot (0..1);
    swing_r: 1.0 when the commanded swing foot is R, else 0.0; on: 1.0 during a gait-clock
    march (traj mode 4) with the lift channel set, else 0.0 (both reset to 0 when off).
    Returns (cur, last, r)."""
    sw = xp.stack([1.0 - swing_r, 0.0 * swing_r + swing_r])
    run = xp.where(sw > 0.5, xp.maximum(cur, s), cur)
    latch = (sw < 0.5) & (cur > 0.0)        # this foot's commanded swing has just ended
    last = xp.where(latch, cur, last)
    cur = xp.where(sw < 0.5, 0.0, run)
    keep = on > 0.5
    cur = xp.where(keep, cur, 0.0)
    last = xp.where(keep, last, 0.0)
    return cur, last, on * xp.minimum(last[0], last[1])


def refresh_subtree_mass(model):
    """model.body_subtreemass from the model's CURRENT body_mass; call it after any edit of the masses.
    The compiler derives that field once. MuJoCo and Warp divide by it for data.subtree_com, so a stale
    one scales the CoM about the WORLD ORIGIN by (actual / compiled mass): 6 cm at 1 m on the median DR
    draw (docs/design-v6/2026-12-22-subtree-com.md). qacc does not depend on it (subtree_com is only the
    point cdof / cvel / cinert are taken about). The masses an XML compiles to come back bit for bit.
    body_invweight0 / dof_invweight0 (constraint softness) stay at the compiled masses, in every engine."""
    s = model.body_mass.copy()
    for i in range(model.nbody - 1, 0, -1):
        s[model.body_parentid[i]] += s[i]
    model.body_subtreemass[:] = s


def apply_floor_contacts(model, floor_contacts):
    """Training-only collision set. "all" (default): the plant as drawn.
    "feet": only the sole pads (contype 1) touch the floor -- the servo
    boxes, the torso / leg fall colliders and the arms (contype 2) stop
    colliding with it; the explicit self-collision pairs are untouched. The
    non-foot floor contacts only matter in a fall, which ends the episode,
    but MJX reserves and solves their slots every step: on the robot plant
    "feet" cuts the contact slots 182 -> 56 and the physics step ~3.5x
    (laptop CPU, 2026-10-07). The referee always grades with "all"."""
    if floor_contacts == "all":
        return model
    if floor_contacts != "feet":
        raise ValueError(f"floor_contacts={floor_contacts!r}: expected 'all' or 'feet'")
    import mujoco
    f = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    if f < 0:
        raise ValueError("floor_contacts='feet' needs a geom named 'floor'")
    model.geom_conaffinity[f] &= 1
    return model

def parse_sole_in(spec):
    """sole_in_mm -> {"L": mm | None, "R": mm | None}, or None (off). "X" (both feet), "L,R",
    "L=X,R=Y", a number, or a dict. mm = the inner support edge's distance INBOARD of that foot's
    ankle-roll axis (the plant's pads reach ~22 mm; the robot's inward edge sits near the axis:
    2026-11-12 dwell runs, #297); negative = outboard of the axis."""
    if spec is None or spec == "" or spec is False:
        return None
    if isinstance(spec, dict):
        out = {s_: (None if spec.get(s_) is None else float(spec[s_])) for s_ in "LR"}
    elif isinstance(spec, (int, float)):
        out = {"L": float(spec), "R": float(spec)}
    else:
        toks = [t.strip() for t in str(spec).split(",") if t.strip()]
        if len(toks) == 1 and "=" not in toks[0]:
            out = {"L": float(toks[0]), "R": float(toks[0])}
        elif all("=" in t for t in toks):
            out = {"L": None, "R": None}
            for t in toks:
                k, _, v = t.partition("=")
                if k not in ("L", "R"):
                    raise ValueError(f"sole_in_mm {spec!r}: key {k!r} not L / R")
                out[k] = float(v)
        elif len(toks) == 2:
            out = {"L": float(toks[0]), "R": float(toks[1])}
        else:
            raise ValueError(f"sole_in_mm {spec!r}: want X, L,R or L=X,R=Y (mm)")
    for k, v in out.items():
        if v is not None and not -30.0 <= v <= 30.0:
            raise ValueError(f"sole_in_mm {k}={v}: need -30..30 mm")
    return out if any(v is not None for v in out.values()) else None


def sole_pad_nominal(model):
    """{geom id: y (m, foot frame)} of every sole pad (geoms named <side>_pad_*)."""
    import mujoco
    out = {}
    for g in range(model.ngeom):
        n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if n[:2] in ("L_", "R_") and n[2:].startswith("pad_"):
            out[g] = float(model.geom_pos[g][1])
    return out


def apply_sole_inset(model, sole_in, nominal=None):
    """Move every sole pad inboard of the line `sole_in[side]` mm from the ankle-roll axis onto it
    (laterally, in the foot frame; inboard = -y on the left foot, +y on the right). Pads outboard of
    the line keep their place. jax-free, shared with env_mjx (applied to the MjModel before upload),
    so CPU and MJX train and grade on the same sole. `nominal` ({gid: y}) makes it idempotent."""
    spec = parse_sole_in(sole_in)
    if spec is None:
        return model
    import mujoco
    nom = nominal if nominal is not None else sole_pad_nominal(model)
    for g, y0 in nom.items():
        n = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        side = n[0]
        mm = spec.get(side)
        if mm is None:
            model.geom_pos[g][1] = y0
            continue
        edge = 1e-3 * mm
        if side == "L":
            model.geom_pos[g][1] = max(y0, -edge)
        else:
            model.geom_pos[g][1] = min(y0, edge)
    return model


SERVO_KP_PRESETS = {
    "stock": {},
    "planb": {"hip_roll": 4.0, "ankle_roll": 4.0, "knee": 4.0},
    # the robot's servo set (DESIGN.md section 4): an STS3250 at each hip roll
    # (the model's 4x credit) and the ankle-roll and knee STS3215s at the
    # bench's P 96 / D 0, ~2.8x (experiments/plan-b-bench, issue #73)
    "robot": {"hip_roll": 4.0, "ankle_roll": 2.8, "knee": 2.8},
    # the robot AS BUILT AND AS RUN (2026-10-30): every leg servo at the
    # factory P 32 / D 32 the robot runs (firmware/main/servo_gains.h; tests/
    # test_servo_gains_asbuilt.py pins the two equal), in the model's units.
    # The model's kp 12 N*m/rad is soft for a real P 32: the bench's bottle
    # midpoints measured 34 +- 3 N*m/rad on an STS3215 at P 32 (2.8x;
    # plan-b-bench 2026-10-01), and the legs-only robot at P 32 reads its
    # stance ankle-roll encoder 1.0-1.5 deg in the one-leg lift where this
    # model gives 1.3 at 2.8x and 4.5 at 1x (sim/roll_compliance.py, hw
    # 2026-10-24). The STS3250 hip roll reads 0.7-0.9 deg there: 0.74 at 4x,
    # 1.45 at 2x, 2.65 at 1x -- the 4x the model already credited it with.
    # No P is raised: the STS3250 limit-cycles from P 96 and P 64's stiffness
    # is unmeasured (plan-b-bench 2026-10-23), and a value is modelled only
    # once measured. The neck and arms are STS3215s at the same factory P 32
    # (servo_gains.h rows 13-17), so 2.8x too; a plant without them (the
    # legs-only body) takes the rows it has (servo_kp_scale_vector).
    "asbuilt": {"hip_yaw": 2.8, "hip_roll": 4.0, "hip_pitch": 2.8,
                "knee": 2.8, "ankle": 2.8, "ankle_roll": 2.8,
                "neck_yaw": 2.8, "shoulder": 2.8, "elbow": 2.8},
}


# Servo torque/speed envelopes relative to the STS3215 the env models
# (stall 2.94 N*m, no-load 4.04 rad/s at 12 V): (stall ratio, no-load ratio).
# STS3250: 4.90 N*m stall, 7.87 rad/s no-load derated 0.86 like the 3215
# (sim/design_gates.py SERVOS). Before 2026-10-10 the env had ONE envelope for
# every servo (robot_plant: "the STS3250's larger stall and speed are not
# modelled") -- the get-up study found the elbow-arm seat push stands the
# plant up only with STS3250 knees, which the single envelope cannot show.
SERVO_TYPES = {"sts3215": (1.0, 1.0),
               "sts3250": (4.90 / 2.94, 7.87 * 0.86 / 4.04)}


def _envelope(t):
    """A servo_types value: a SERVO_TYPES name, or an explicit (stall ratio, no-load
    ratio) pair relative to the STS3215 -- a measured refit (experiments/policy/
    actuator-refit) that has no type name."""
    if isinstance(t, (list, tuple)):
        if len(t) != 2 or not all(float(x) > 0 for x in t):
            raise ValueError(f"servo envelope {t!r}: want (stall ratio, no-load ratio) > 0")
        return float(t[0]), float(t[1])
    if t not in SERVO_TYPES:
        raise ValueError(f"unknown servo type {t!r} (have {sorted(SERVO_TYPES)})")
    return SERVO_TYPES[t]


def servo_envelope_vectors(names, spec):
    """(stall_prof, w0_prof) per actuator from {actuator or role: type name, or a
    (stall ratio, no-load ratio) pair} (mirror of env_mjx). None -> all ones (one
    STS3215 envelope). An actuator key wins over its role's."""
    n = len(names)
    stall, w0 = np.ones(n), np.ones(n)
    if not spec:
        return stall, w0
    roles = [joint_role(nm) for nm in names]
    known = set(names) | {r for r in roles if r is not None}
    bad = [k for k in spec if k not in known]
    if bad:
        raise ValueError(f"servo_types keys {bad} match no actuator of this plant")
    for t in spec.values():
        _envelope(t)
    for i, (nm, r) in enumerate(zip(names, roles)):
        t = spec.get(nm, spec.get(r))
        if t is not None:
            stall[i], w0[i] = _envelope(t)
    return stall, w0


def role_vector(names, spec, default, what):
    """{actuator | role: value} (or None) -> per-actuator vector, `default` elsewhere."""
    n = len(names)
    out = np.full(n, float(default))
    if not spec:
        return out
    roles = [joint_role(nm) for nm in names]
    known = set(names) | {r for r in roles if r is not None}
    bad = [k for k in spec if k not in known]
    if bad:
        raise ValueError(f"{what} keys {bad} match no actuator of this plant ({list(names)})")
    for i, (nm, r) in enumerate(zip(names, roles)):
        if nm in spec:
            out[i] = float(spec[nm])
        elif r is not None and r in spec:
            out[i] = float(spec[r])
    return out


# Per-servo-type actuator response (2026-11-01 loaded step responses + the double-support roll
# sweep, experiments/one-leg-stand/2026-11-01-floors-fit.md): the STS3215s sit ~60-75 ms of dead
# time behind the STS3250 hip rolls. As control ticks (20 ms) of EXTRA dead time and as a
# multiplier on the act-lag pole, per role. Used as --act-delay-extra sts2026 --act-lag-scale sts2026.
ACT_DELAY_EXTRA_PRESETS = {
    "sts2026": {"hip_yaw": 3, "hip_pitch": 3, "knee": 3, "ankle": 3, "ankle_roll": 3, "hip_roll": 0},
}
ACT_LAG_SCALE_PRESETS = {
    "sts2026": {"hip_roll": 4.0},
}


def servo_kp_scale_vector(names, spec):
    """Per-actuator stiffness multiplier (mirror of env_mjx)."""
    n = len(names)
    if spec is None:
        return np.ones(n)
    if isinstance(spec, str):
        if spec not in SERVO_KP_PRESETS:
            raise ValueError(f"unknown servo_kp_scale preset {spec!r} "
                             f"(have {sorted(SERVO_KP_PRESETS)})")
        spec = SERVO_KP_PRESETS[spec]
        # a preset names the robot's servos; a plant without some of them
        # (the legs-only body: no neck, no arms) takes the ones it has. An
        # explicit map stays strict: a typo must not silently leave a servo
        # stock.
        roles = [joint_role(nm) for nm in names]
        known = set(names) | {r for r in roles if r is not None}
        spec = {k: v for k, v in spec.items() if k in known}
    if isinstance(spec, dict):
        roles = [joint_role(nm) for nm in names]
        known = set(names) | {r for r in roles if r is not None}
        bad = [k for k in spec if k not in known]
        if bad:
            raise ValueError(f"servo_kp_scale keys {bad} match no actuator "
                             f"of this plant ({list(names)})")
        out = np.ones(n)
        for i, (nm, r) in enumerate(zip(names, roles)):
            if nm in spec:
                out[i] = float(spec[nm])
            elif r is not None and r in spec:
                out[i] = float(spec[r])
        return out
    arr = np.asarray(spec, dtype=float)
    if arr.ndim == 0:
        return np.full(n, float(arr))
    if arr.shape != (n,):
        raise ValueError(f"servo_kp_scale needs {n} per-actuator values, "
                         f"got {arr.shape}")
    return arr.copy()


def _per_servo(value, n, what):
    """(ref, profile) for a scalar or per-actuator gain (mirror of env_mjx)."""
    arr = np.asarray(value, dtype=float)
    if arr.ndim == 0:
        return float(arr), np.ones(n)
    if arr.shape != (n,):
        raise ValueError(f"{what} needs a scalar or {n} per-actuator values, "
                         f"got {arr.shape}")
    return 1.0, arr.copy()


def _gauss_smooth(field: np.ndarray, sigma: float) -> np.ndarray:
    """Separable Gaussian blur (reflect-padded), sigma in cells. Pure numpy so
    we don't add a scipy dependency for one filter."""
    if sigma < 0.5:
        return field
    r = max(1, int(3 * sigma))
    x = np.arange(-r, r + 1)
    k = np.exp(-0.5 * (x / sigma) ** 2)
    k /= k.sum()
    conv = lambda v: np.convolve(np.pad(v, r, mode="reflect"), k, "valid")
    return np.apply_along_axis(conv, 0, np.apply_along_axis(conv, 1, field))



RISE_ROOT_SIG_Z = 0.05    # m: pelvis-height scale of the root-tracking kernel
RISE_ROOT_SIG_UP = 0.4    # scale on |world-up in the torso frame - reference's|


def _root_up_body(w, x, y, z):
    """World-up expressed in the torso frame (the third row of R(quat)): yaw
    invariant, but it tells face-down, side and face-up apart (torso up-z
    alone is ~0 for all three, which gave the prone roll no root signal)."""
    return (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))


def rise_root_ref(qpos):
    """(T, 4) [pelvis z, world-up in the torso frame (3)] of a recorded
    reference's root pose (qpos[:, 3:7] = w, x, y, z)."""
    qpos = np.asarray(qpos)
    ux, uy, uz = _root_up_body(qpos[:, 3], qpos[:, 4], qpos[:, 5], qpos[:, 6])
    return np.stack([qpos[:, 2], ux, uy, uz], axis=1)


def rise_root_kernel(z, quat, ref, xp):
    """exp(-[(dz/0.05)^2 + |du|^2/0.4^2]) of the root against ref = [z, u(3)];
    xp = jax.numpy or numpy, so both envs share the exact formula."""
    ux, uy, uz = _root_up_body(quat[0], quat[1], quat[2], quat[3])
    du2 = (ux - ref[1]) ** 2 + (uy - ref[2]) ** 2 + (uz - ref[3]) ** 2
    return xp.exp(-(((z - ref[0]) / RISE_ROOT_SIG_Z) ** 2 + du2 / RISE_ROOT_SIG_UP ** 2))


LOW_SWING_CLEAR = 0.03    # m: every step's sole peak (the referee's SWING_CLEAR, walk_steps_L/R)
LOW_SWING_MIN_TICKS = 3   # a shorter swing is contact chatter, not a step (the referee's SWING_MIN_TICKS)


def low_swing_shortfall(peak, xp, clear=LOW_SWING_CLEAR):
    """Fraction of `clear` (default LOW_SWING_CLEAR, the referee's 3 cm) a
    completed swing's sole peak fell short by: 0 at or above it, 1 for a foot
    that left the floor without rising. A lower `clear` (--low-swing-clear)
    lets the penalty run with a low imitation lift (a 2 cm --mimic-lift fought
    the fixed 3 cm). xp = jax.numpy or numpy, so both envs share the exact
    formula."""
    return xp.clip((clear - peak) / clear, 0.0, 1.0)

class BimoWalkerEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(
        self,
        xml_path: str = _XML,
        control_hz: float = 50.0,
        episode_seconds: float = 10.0,
        render_mode: str | None = None,
        # -- reward shaping (override to iterate without editing step()) --------
        w_forward: float = 1.5,        # weight on forward velocity
        target_speed: float | None = None,  # cap fwd-vel reward here (m/s); None = uncapped
        w_upright: float = 0.5,        # weight on torso up-vector z
        alive_bonus: float = 0.1,      # per-step reward for not terminating
        w_height: float = 0.0,         # penalty on |height - nominal| (posture)
        w_energy: float = 0.002,       # penalty on actuator work
        w_action_rate: float = 0.05,   # penalty on action jitter
        w_residual: float = 0.0,       # #417: -w mean(clip(a)^2) over the policy joints, every
        # tick: under walk_ref_residual action 0 is the reference, so this prices leaving it.
        # 0 = off (bit-exact). Mirror of env_mjx
        fall_cost: float = 1.0,        # one-off penalty on termination
        # -- gait-quality shaping (all default 0 -> old reward reproduces) ------
        w_feet_air: float = 0.0,       # reward per-foot swing time on touchdown
        air_time_target: float = 0.3,  # cap the rewarded swing duration (s)
        w_single_support: float = 0.0, # per-step reward when exactly 1 foot down
        w_lateral: float = 0.0,        # penalty on lateral vel + y drift
        w_yaw: float = 0.0,            # penalty on heading error + yaw rate
        w_pitch_rate: float = 0.0,     # penalty on torso roll/pitch rates
        w_pitch_hinge: float = 0.0,    # penalty on |torso pitch| past a deadband
        pitch_deadband_deg: float = 5.0,  # free pitch band (deg) before it bites
        # -- actuator model ("ideal" -> original MJCF position servos) ----------
        actuator_model: str = "ideal", # "ideal" | "sts3215" (torque-speed limited)
        supply_voltage: float = 7.4,   # V; stall torque + no-load speed scale ~V/12
        supply_sag_ohm=None,           # supply sag V = V0 - R*I_bus per substep (#6; sim/supply_sag.py):
        # R ohms fixed, or "LO:HI" drawn per episode; None = off (a fixed supply_voltage)
        servo_thermal=None,            # servo temperature + the 70 degC cutoff (#6; sim/servo_thermal.py):
        # the start temperature degC, fixed or "LO:HI" drawn per episode per servo; None = off
        servo_kp: float | tuple = 12.0,  # sts3215 PD gain, N*m/rad (see fit
        # note); a sequence gives one per actuator
        servo_kd: float | tuple = 0.25,  # sts3215 PD damping, N*m*s/rad
        servo_types=None,              # {actuator or role: "sts3250"}: per-servo stall/speed envelope
        ctrl_physical=False,           # policy range = the joints' mechanical stops (not the ctrlrange)
        ctrl_within_stops=False,       # policy range = ctrlrange clipped to the mechanical stops
        servo_kp_scale=None,           # per-servo P multiplier on kp AND kd:
        # None, a number, a per-actuator sequence, {actuator | role: factor},
        # or a preset name (SERVO_KP_PRESETS; mirror of env_mjx)
        held_joints: dict | None = None,  # {actuator: target deg}: servos
        # held at a fixed target, out of the action and the observation
        # (the robot's neck and arms while walking; mirror of env_mjx)
        mimic_sole_level: bool = False,  # imitation ankle pitch solved level
        floor_contacts: str = "all",     # "feet": only the sole pads touch the floor (training-only)
        sole_in_mm=None,     # the sole's INNER support edge at this many mm inboard of the ankle-roll
        # axis ("X", "L,R", "L=X,R=Y"; walker_env.parse_sole_in / apply_sole_inset, shared by both
        # envs); None = the plant's sole (bit-exact). 2026-11-12 (#297): the robot's inward edge is ~0
        mimic_lift: float = 0.0,         # m: imitation swing lifts the sole this high (IK), 0 = knee-bend reference
        mimic_sway: float = 0.0,         # m: imitation lateral torso shift toward the stance foot while walking (mimic_sway_coefs), 0 = none
        mimic_sway_lead: float = 0.785,  # rad: the sway leads the swing clock by this phase
        mimic_march: float = 0.0,        # m: during a gait-clock march (march_mix) the imitation reference lifts the swing sole this high (IK) on the clock, with mimic_sway and no stride; 0 = the reference is off during a march (mirror of env_mjx)
        mimic_dwell: float = 0.0,        # [0, 0.8): double-support fraction of each half cycle in the imitation reference and the w_feet_phase targets (dwell_swing); 0 = the plain clock (bit-exact)
        mimic_volume_ref: bool = False,  # #263: the imitation reference for the whole command volume -- lateral strides lead-foot-out / trail-foot-closes (the stance never narrows below home), and the stride saturates along the command's own direction (mimic_lead_out); False = the cardinal-band reference (bit-exact)
        mimic_turn_ref: bool = False,    # #263, needs mimic_volume_ref: a turn command yaws the soles (hip yaw) per step about the stance hip, lead foot out / trail foot closes, so the reference yaws the body wz/f per cycle (mimic_turn_out); False = hip yaws held at home (bit-exact)
        mimic_volume_cal: bool = False,  # #263, needs mimic_volume_ref: the stride amplitudes come from the plant's forward kinematics (mimic_travel_cal), so the reference's travel per cycle matches the command below saturation (the fixed gains 1.4 / 1.1 over-travel 1.2-1.44x); False = the fixed gains (bit-exact)
        walk_ref: str | None = None,     # #417: the analytic walking reference (sim/walk_ref_analytic.py; "analytic" = sim/walk_ref_v6ar.npz, else an npz path): evaluated every tick at the command and the gait clock, it is the imitation reference (w_mimic) instead of _mimic_ref; None = off (bit-exact). Mirror of env_mjx
        walk_ref_residual: float = 0.0,  # rad, needs walk_ref: >0 the leg targets are clip(reference + this x action) instead of the action map (the residual policy; action 0 = the reference open loop); 0 = the action map
        walk_ref_feedback: bool = False,  # needs walk_ref: the reference runs its IMU feedback (walk_ref_analytic.fb_step: stance ankles and torso pitch from the tilt and the gyro, as a firmware could)
        walk_ref_residual_pitch: float | None = None,  # rad, needs walk_ref_residual > 0 (#417 R7): the residual scale for both legs' hip pitch, knee and ankle pitch instead of walk_ref_residual (0 = those channels do nothing); None = walk_ref_residual on every joint (bit-exact). Mirror of env_mjx
        range_sensor=None,               # #417 section 28: a forward range sensor on the torso front (sim/range_sensor.py: True = its DEFAULTS, a dict / "k=v,..." overrides them): VL53-class, 50 Hz, one tick late; analytic8 triggers its wall reaction from it. None = off (bit-exact; the sensor never draws from the env's generator). Mirror of env_mjx
        obs_range: bool = False,         # #417 section 28, needs range_sensor: the observation frame gains one term, the nearest delivered range reading (m), after the command. False = the frame unchanged. Mirror of env_mjx
        walk_ref_residual_pitch_react: float | None = None,  # rad, needs walk_ref_residual_pitch, walk_ref analytic3/analytic4/analytic5 and walk_ref_feedback (#417 R8): the sagittal chain's residual scale while v3's wall reaction is engaged, blended by its level h: walk_ref_residual_pitch + (this - walk_ref_residual_pitch) h; None = walk_ref_residual_pitch always (bit-exact). Mirror of env_mjx
        # from the joint axes (mirror of env_mjx)
        servo_range: float = 0.15,     # DR: stall/no-load speed scale +/- this
        servo_joint_damping: float = 0.1,  # sts3215: joint damping override --
        # the MJCF's 0.6 N*m*s/rad was a stability proxy for the ideal servo and
        # double-counts motor losses the datasheet no-load speed already includes
        # (it alone would eat the whole stall torque at ~3 rad/s). 0.1 leaves a
        # small bearing/gear-mesh loss. Fit check: 60 deg step @7.4 V reaches 90%
        # in 0.394 s (envelope-limited minimum 0.360 s), ~1.4% overshoot.
        # -- torso-top payload (GoPro MAX 360: 154 g, ~64x69x25 mm, CG ~45 mm
        # above the tower top plate => ~+0.08 m above the torso center) ---------
        payload_mass: float = 0.0,     # fixed payload mass (kg); 0 = none
        payload_max: float | None = None,  # if set, per-episode mass drawn
        # uniform(0, payload_max) -- one policy handles camera-on AND camera-off
        # -- 2 m dash objective (off by default) --------------------------------
        dash: bool = False,            # success = cross dash_distance AND stay
        dash_distance: float = 2.0,    # upright for dash_hold s after crossing
        dash_hold: float = 1.0,        # (kills the dive-across-the-line exploit)
        dash_stop: bool = False,       # stricter finish: after crossing, come to
        # a STANDSTILL -- planar speed < stand_speed continuously for dash_hold s
        # while upright (a jog-through no longer finishes). Post-cross, the
        # forward reward flips to a brake-and-stand term and the gait-shaping
        # bonuses (feet-air, single-support) switch off.
        stand_speed: float = 0.15,     # m/s planar speed that counts as standing
        w_time_stop: float = 1.5,      # EXTRA per-step time penalty once the
        # line is crossed (dash_stop only). Sized to beat the ~1.1/step that
        # alive+upright farm: without it, loitering past the line to
        # truncation out-earns the finish bonus (observed: dash_11v1_real
        # crossed then walked circles for 7 s, 0/16). With it, every
        # non-finishing post-cross step is net-negative and confirming the
        # stand ASAP is the only profitable move.
        w_time: float = 0.0,           # per-step time penalty (dash urgency)
        finish_bonus: float = 0.0,     # one-off reward on a confirmed finish
        # -- procedural terrain (0.0 -> original flat plane) --------------------
        terrain_amplitude: float = 0.0,   # max bump height (m); 0.01 is serious
        terrain_smoothness: float = 0.15, # bump feature size (m)
        terrain_amplitude_min: float | None = None,  # if set, per-episode bump
        # height is drawn uniform(min, amplitude) -- mixes easy/hard episodes
        # (a built-in curriculum) instead of every episode at max roughness
        # a lab world (#419, sim/world_geoms.py): {"world": name | path, "groups": [...], "spawn": bool,
        # "cable_as": "capsule" | "box"} -- its walls, furniture, clutter (and cables) as static geoms on the
        # plane, the same geoms sim/mjx builds; spawn=True draws each episode's start uniformly over the world's
        # spawn cells with a uniform heading (else the home marker, yaw 0). None = no world, the model unchanged.
        # "floor_friction": True = sliding friction per floor zone (world_geoms.FloorFriction); absent = off
        # "room_variation": True = a varied room per episode (world_geoms.RoomVariation, with domain_rand); absent = off
        world: dict | None = None,
        terrain_mosaic: bool = False,  # loco_v7knee (2026-07-29): load the
        # SHARED static tiled mosaic (build/v6/sim/terrain_mosaic.npz, 0-20 mm tiles)
        # instead of regenerating noise -- per-episode roughness variation
        # comes from a random spawn location. Mirrors sim/mjx exactly (the
        # npz is the single source of ground truth).
        mimic_knee_w: float = 1.0,     # per-joint mimic weighting on the knee
        # (mirrors sim/mjx; the lump-sum kernel let hips+ankles satisfy the
        # gait reference while the knee stayed jammed at its extension stop)
        # -- domain randomization (sim-to-real hardening; off by default) -------
        domain_rand: bool = False,     # master switch for mass/friction/gain DR
        mass_range: float = 0.15,      # per-body mass+inertia scale +/- this
        friction_range: float = 0.4,   # floor sliding friction scale +/- this
        gain_range: float = 0.2,       # actuator kp scale +/- this
        action_latency: int = 0,       # control-step delay on applied action
        # -- sub-step action latency: real bus/control latency is a few ms, far
        # finer than the 20 ms control step (the coarse action_latency above).
        # The first round(latency_ms / sim_dt) physics substeps of each control
        # step run with the PREVIOUS target still applied, then the new target
        # takes over. Composes with action_latency for delays > one step.
        latency_ms: float = 0.0,       # fixed sub-step latency, 0..20 ms
        latency_ms_max: float | None = None,  # if set, per-episode latency is
        # drawn uniform(latency_ms, latency_ms_max) -- built-in latency DR
        latency_jitter_ms: float = 0.0,  # per-control-step +/- jitter around
        # the episode latency (real bus timing is not constant)
        backlash_deg: float = 0.0,     # gear backlash as a +/-b/2 deadzone on
        # the PD position error (issues #6/#13: STS3215 geartrains measure
        # ~0.5-1.0 deg of lash). 0 = legacy behavior, bit-exact.
        backlash_deg_max: float | None = None,  # per-episode draw
        # uniform(backlash_deg, max) -- backlash DR
        zero_offset_deg: float = 0.0,  # per-episode per-joint zero offset,
        # uniform(-z, +z) deg: calibration-error DR (mirror of env_mjx)
        zero_offset_rock_deg: float = 0.0,   # #417 R11: on a share zero_offset_rock_prob of the
        # episodes add a per-leg tilt r ~ U(-R, R) deg to the zero-offset draw (rock_layout; 0 = off)
        zero_offset_rock_prob: float = 0.0,
        roll_lash_deg: float = 0.0,    # EXTRA deadzone width (peak-to-peak, deg)
        # on the four roll joints (hip_roll, ankle_roll) only, on top of
        # backlash_deg: the play downstream of the encoders (hw 2026-10-24,
        # legs-only body: a 30 mm one-foot lift tilts the torso ~5 deg while
        # the stance encoders move ~1 deg). Mirror of env_mjx roll_lash_deg.
        roll_lash_deg_max: float | None = None,  # per-episode draw
        # uniform(roll_lash_deg, max)
        roll_series_k=None,            # a spring (N m/rad) in series with the hip /
        # ankle roll servos, BEYOND the encoder: {"hip": (lo, hi), "ankle": (lo, hi)}
        # or "hip=LO:HI,ankle=LO:HI", per-episode draw per role (parse_roll_series_k); per side
        # with "L_hip=", "R_hip=", "L_ankle=", "R_ankle=" keys. None = rigid (bit-exact). Mirror
        # of env_mjx roll_series_k.
        roll_play_deg=None,            # FREE PLAY (deg peak to peak) inside the hip / ankle
        # roll servos BEYOND the encoder: the shaft is position-controlled and is what the
        # encoder reads, the link floats inside +/-play/2 of it (roll_play_substep). "LO:HI"
        # (all four rolls), "hip=LO:HI,ankle=LO:HI" or {"hip": (lo, hi), ...}: drawn per
        # episode per joint (parse_roll_play_deg). None = off (bit-exact). Mirror of env_mjx.
        footoff_sag=None,              # the FOOT-OFF SAG (deg per stance side, "L=6.4,R=2.9" or
        # "L=LO:HI,R=LO:HI" drawn per episode): a preloaded spring in series with the roll servos
        # beyond the encoder, released as the other foot unloads (FOOTOFF_SAG_*, parse_footoff_sag).
        # Exclusive with roll_play_deg / roll_series_k. None = off (bit-exact). Mirror of env_mjx.
        torso_mass_range: float | None = None,   # per-episode torso mass/inertia
        # scale U(1-r, 1+r) INSTEAD of the generic mass_range for the torso body
        torso_com_y: float = 0.0,      # per-episode lateral torso CoM offset
        # U(-c, +c) m (body_ipos y of the torso) -- lateral-asymmetry DR
        torso_com_z: float = 0.0,      # per-episode VERTICAL / SAGITTAL torso CoM offset,
        torso_com_x: float = 0.0,      # U(-c, +c) m on body_ipos z / x of the torso (#417: the v9
        # upper body is unweighed and the pack / Pi placement moves its CoM). Drawn after the y
        # draw, each only when > 0, so 0 (default) leaves the random stream bit-identical.
        # Mirror of env_mjx.domain_randomize.
        play_deg: float = 0.0,         # FREE TRAVEL between servo shaft and
        # link, peak-to-peak (hw 2026-09-02: L hip roll ~3 deg). Unlike
        # backlash_deg (a deadzone on the servo's error) this is mechanical
        # hysteresis: the shaft follows the command, the link floats freely
        # inside +/-play/2 of the shaft and is driven only at the band edges.
        play_joints: tuple | None = None,  # joint names it applies to; None = all
        fall_height: float = 0.18,     # terminate below this torso height (m)
        fall_up_z: float = 0.4,        # terminate below this up-vector z
        # (issue #10: 0.4 = 66 deg lean is generous; kept as the default for
        # legacy-run reproducibility -- tighten per-run for future training)
        push_prob: float | None = None,  # per-control-step shove chance (None=auto w/ DR)
        push_force: float | None = None, # shove magnitude (N); 0 disables, None=auto w/ DR
        # -- command-conditioned locomotion (2026-07-12) -------------------------
        # The successor to the dash objective: the policy observes a commanded
        # body-frame forward velocity + yaw rate (resampled mid-episode,
        # including zero = stand still) and is rewarded for TRACKING it.
        # Stopping and turning become continuously-practiced behaviors instead
        # of a terminal event -- which is what made the dash_stop objective
        # exploitable three different ways (see docs/archive/2026-07-to-09-prototype-design-log.md). Obs grows by 2
        # (the command), so command policies don't warm-start from dash ones.
        command_mode: bool = False,
        cmd_v_range: tuple = (0.3, 1.0),   # forward-speed command draw (m/s)
        cmd_w_range: float = 1.0,          # |yaw-rate| command bound (rad/s)
        cmd_stand_prob: float = 0.3,       # chance a command is "stand still"
        cmd_resample_s: tuple = (2.5, 4.5),  # seconds between command changes
        cmd_fixed: tuple | None = None,  # pin the command to (v, w) for the
        # whole run: single-behavior EXPERT training for distillation (the
        # command obs channels stay present but constant, so experts share
        # the student's observation space)
        cmd_dense: bool = False,       # dense-progress velocity reward for
        # moving commands: w_track_v * min(vx, cmd_v)/cmd_v -- the dash-style
        # any-progress-pays gradient that demonstrably teaches walking on
        # this plant, instead of the exp kernel (which pays ~nothing until
        # you're already near the commanded speed). Stand commands and the
        # yaw term keep the kernel.
        w_track_v: float = 2.0,        # velocity-tracking reward (exp kernel)
        w_track_w: float = 1.0,        # yaw-rate-tracking reward (exp kernel)
        # -- precision command mode (2026-07-17; arithmetic mirrors sim/mjx) ----
        # 7-channel commands (vx, vy, wz, crouch height frac, foot-lift,
        # swing-foot dx, dz): sidestep, backward walk, crouch, one-leg
        # balance, air circles. Requires command_mode. obs grows to 43.
        ext_cmd: bool = False,
        cmd_vy_range: float = 0.25,
        cmd_back_range: tuple = (-0.4, -0.15),
        crouch_range: tuple = (0.6, 0.9),
        lift_height: float = 0.06,
        w_track_h: float = 0.0,        # height-tracking kernel weight
        w_lift: float = 0.0,           # correct one-foot contact pattern
        w_track_foot: float = 0.0,     # swing-foot target kernel weight
        foot_sigma: float = 0.06,      # widened 0.03 -> 0.06 with sim/mjx
        # (a 3 cm kernel pays ~0 gradient at v4's ~15 cm foot error)
        traj_radius: tuple = (0.02, 0.05),
        traj_period: tuple = (1.5, 3.5),
        ext_mix: tuple = (0.20, 0.08, 0.15, 0.12, 0.10),  # stand, crouch,
        # balance, circle, pivot[, march, sway]; 5-tuple = no march/sway
        walk_submix: tuple = (0.15, 0.15),  # of walks: (backward, sidestep)
        turn_emph: bool = False,       # mirrors sim/mjx turn_emph (loco_v5t)
        w_foot_cross: float = 0.0,     # feet-crossing guard (mirrors sim/mjx)
        # The guard's reward term, as env_mjx applies it. Off by default: the
        # referee rebuilds from config.json (which carries w_foot_cross) and
        # its scores do not involve reward; the Mac trainer turns it on.
        foot_cross_term: bool = False,
        foot_cross_sep: float = 0.051,   # env_mjx default: sole width + 5 mm
        sway_vy: float = 0.12,         # sway-command vy amplitude (m/s)
        # -- knee-high marching (2026-08-01; mirrors sim/mjx) -----------------
        march_mix: float = 0.0,        # fraction of ext_cmd command draws that
        # are a KNEE-HIGH march: an extra slice carved out after the ext_mix
        # slices (walk takes the remainder). 0.0 -> the slice is empty and the
        # draw is bit-identical to before the feature existed.
        w_march_unload: float = 0.0,   # UNGATED march lift term (mirrors sim/mjx): during
        # a gait-clock march (traj mode 4) pays the COMMANDED swing foot's static
        # unloading (the CoM's progress from the swing sole to the stance sole) and
        # its sole height (fraction of lift_height + c6), whether or not the foot is
        # already off the floor. 0 = off (bit-exact).
        w_march_both: float = 0.0,     # TWO-FOOT (AND) march term (mirrors sim/mjx,
        # march_both_update): min over the feet of each foot's best 0.5 (u + h) over its
        # last completed commanded swing; a one-legged march earns ~nothing. 0 = off.
        w_knee_high: float = 0.0,      # knee-high clearance kernel weight
        # (mirrors sim/mjx): pays the FRACTION of the commanded swing height
        # (lift_height + c6) the swing sole actually reaches, gated on the
        # correct one-foot contact pattern. Ordinary lifts command c6 = 0, so
        # the kernel degrades to "reach lift_height"; the march commands
        # c6 = march_dz, i.e. a target at the opposite knee's standing height.
        march_lift: float = 0.0,       # m: the march's peak commanded swing-sole
        # height (lift_height + c6); 0 = the opposite knee's standing height
        # (mirror of env_mjx)
        march_hz: float = 0.0,         # COMMANDED march cadence in full L/R
        # cycles per second. 0.0 (default) = alternate on the gait clock,
        # which inherits its 1.25-1.75 Hz draw -> 0.29-0.40 s per lift; that
        # is a sprinter's march, and 165 ms of upswing to knee height is the
        # trainability risk. A positive march_hz pins a deliberate cadence
        # instead (1.0 -> 0.5 s per lift) and DECOUPLES the march from the
        # gait clock: the gait-clock obs channel keeps running at its own
        # rate, so the policy has to learn that during a march the swing
        # timing comes from the commanded pattern, not from the clock.
        # -- plan-v2 Phase A terms (2026-07-20; mirror sim/mjx, default off) ---
        gait_clock: bool = False,
        gait_freq_range: tuple = GAIT_FREQ_RANGE,  # Hz, the per-episode clock draw (mirrors sim/mjx)
        speed_clock: bool = False,  # scale the clock with commanded planar
        # speed (mirror of env_mjx.speed_clock_scale -- referee obs must
        # match training)
        speed_clock_lo: float = 0.7,
        speed_clock_hi: float = 1.7,
        clock_stand_freeze: bool = False,   # hold phase at a plain stand
        # (mirror of env_mjx; the obs stop oscillating, 2026-08-12)
        clock_stand_coast: float | None = None,  # at a plain stand keep the rate
        # until the phase reaches this (rad), then hold (mirror of env_mjx; the
        # firmware's `standclock coast`, 2026-11-02)
        w_feet_phase: float = 0.0,
        swing_height: float = 0.06,
        feet_phase_s2: float = 0.004,
        w_feet_slip: float = 0.0,
        slip_at_sole: bool = False,   # w_feet_slip reads the sole where it stands (sole_slip_speed)
        # instead of the foot body at the robot's CoM; False = bit-exact (env_mjx mirror, #434)
        w_orientation: float = 0.0,
        w_ang_vel_xy: float = 0.0,
        w_pose: float = 0.0,
        w_dof_limits: float = 0.0,
        push_kick: bool = False,
        kick_range: tuple = (0.1, 1.0),
        obs_hist_len: int = 1,
        joint_frictionloss: float = 0.0,
        joint_armature: float = 0.0,
        # -- torque-off standing (eval-only power-saving idle) ------------------
        # When servo torque is released (set_torque_enabled(False)) the joints'
        # static friction is raised to off_frictionloss for the duration.
        # Rationale: joint_frictionloss (0.05 N*m) was BAM-identified for the
        # POWERED STS3215 and reflects gear-mesh + bearing drag while the motor
        # is driving. A POWERED-OFF STS3215 is much harder to backdrive: the
        # ~1:345 metal gear train reflects the rotor's detent/cogging torque and
        # coulomb friction to the output, so the static breakaway is a sizeable
        # fraction of rated output (30 kg*cm = 2.94 N*m @12V). 0.35 N*m ~= 12% of
        # stall is a plausible unpowered breakaway, but it is an ESTIMATE from
        # the gear-train class, not a measurement -- must be measured on the real
        # servos when they arrive (see the sensitivity sweep in eval_precision).
        off_frictionloss: float = 0.35,
        w_mimic: float = 0.0,          # procedural-gait imitation (Phase B;
        # mirrors sim/mjx _mimic_ref exactly -- requires gait_clock)
        mimic_s2: float = 0.72,
        w_rise_dofvel: float = 0.0,    # rise jerk control (recovery only)
        w_rise_ref: float = 0.0,       # staged-rise reference kernel while
                                       # down (mirrors sim/mjx _rise_ref)
        rise_secs: float = 4.0,
        rise_ref_s2: float = 2.0,
        rise_ref_npz: str | None = None,   # recorded get-up reference (mirror of env_mjx; sim/record_getup_ref.py)
        rise_ref_residual: float = 0.0,    # rad: residual get-up (mirror of env_mjx)
        rise_ref_hold: bool = False,       # no handover at recovered (mirror of env_mjx)
        w_rise_root: float = 0.0,          # root tracking while down (mirror of env_mjx)
        w_symmetry: float = 0.0,       # gait-symmetry penalty on touchdown:
        # |this swing duration - other foot's last swing| (mirrors sim/mjx)
        w_low_swing: float = 0.0,      # per-step clearance penalty on touchdown
        # (mirrors sim/mjx; low_swing_shortfall above)
        low_swing_clear: float = LOW_SWING_CLEAR,  # m: w_low_swing's clearance
        # target (mirrors sim/mjx; the referee keeps its own SWING_CLEAR)
        w_foot_under: float = 0.0,     # mirrors sim/mjx w_foot_under
        w_up_vel: float = 0.0,         # mirrors sim/mjx w_up_vel (getup_v5)
        w_com_stance: float = 0.0,     # while lifted: CoM-over-stance-foot
                                       # kernel (mirrors sim/mjx -- knee-
                                       # flexion lifts keep the CG planted)
        com_sigma: float = 0.04,       # CoM-offset kernel width (m)
        track_w_sigma: float = 0.5,    # yaw-rate tracking kernel width, rad/s (mirrors sim/mjx; 0.5 = bit-exact)
        w_heading: float = 0.0,        # integrated-heading kernel weight
                                       # (mirrors sim/mjx heading integrator)
        lift_clear: float = 0.03,      # lifted-foot min clearance (m); the
        # lift reward pays only >= this above the standing sole height
        recover_mix: float = 0.0,      # fraction of episodes starting from a
        # settled ragdoll fall: recovery reward while down, command pinned
        # to stand, no fall termination until the first achieved stand
        # (mirrors sim/mjx; single-leg-crouch mix removed same date)
        recover_start_mix: tuple = (1.0, 0.0, 0.0, 0.0),  # recovery-episode
        # start states (ragdoll, kneel, squat, sit) -- reverse curriculum;
        # poses mirror sim/mjx/_fallen_data. Referee scenarios pin this.
        # payload CG height above torso center (m); 0.08 = 2026-07-11 spec,
        # 0.0945 = current stack (battery-bay tower + imu_carrier + gopro_base)
        payload_cg_z: float = 0.08,
        payload_cg_x: float = 0.0,
        w_power: float = 0.0,          # electrical-power penalty (W). Unlike
        # w_energy (mechanical |tau*w|), this prices what drains the battery:
        # P = sum(max(tau*w, 0) + K_CU * tau^2) -- the tau^2 copper loss means
        # HOLDING torque costs watts at zero motion (a stiff, trembling stand
        # is expensive; a relaxed one is cheap). K_CU from ST3215 stall:
        # ~32 W electrical at 2.94 N*m stall, zero mechanical -> 3.75 W/(N*m)^2.
        # -- get-up mode (fall recovery, 2026-07-14; matches sim/mjx) -----------
        # Episodes start from a settled ragdoll fall; NO fall termination
        # (being down is the task). Primary reward (requires command_mode,
        # command pinned to (0,0) so the obs layout matches the command
        # family): height progress + uprightness + a standing bonus.
        getup: bool = False,
        getup_settle_s: float = 0.4,
        getup_start_mix: tuple = (1.0, 0.0, 0.0),  # getup reset-state mix:
        # (ragdoll fall, upright kneel, feet-loaded squat) -- reverse
        # curriculum, mirrors sim/mjx getup_start_mix. Referee evals keep
        # (1,0,0) -- the CLAIM is fall recovery.
        w_recover_h: float = 1.0,
        w_recover_up: float = 0.8,
        stand_bonus: float = 1.0,
        # -- action mapping (2026-07-14) -----------------------------------------
        # "legacy": target = default + 0.5*(hi-lo)*a -- a symmetric band that
        # CANNOT reach the far side of asymmetric ranges (the knee, -95..+5,
        # was capped at -50 deg for every policy ever trained -- found by the
        # get-up study's dangle test). "full": piecewise-linear residual that
        # reaches both true limits; action 0 is still the standing pose.
        action_map: str = "legacy",
        # -- hip-pitch flexion override (get-up study, 2026-07-14) ---------------
        # The study's static path analysis: a CoM-over-soles sit->stand needs
        # >= 95 deg of hip FLEXION (flexion is negative on this model); the
        # CAD yoke currently stops at 60. Set e.g. 110.0 to train/eval with
        # the widened range before the yoke is redesigned. None = XML truth.
        hip_flex_deg: float | None = None,
        # -- hardware-realizable observations (sensing audit 2026-07-11) --------
        imu_obs: bool = False,         # torso linear velocity + height are ZEROED
        # (the real robot has no sensor for them; obs stays 36-wide so warm
        # starts still work), and up-vector/gyro become IMU-like: per-episode
        # mounting misalignment + gyro bias, per-step noise (BNO085-class
        # magnitudes) -- applied only when domain_rand is on.
        imu_noise: float = 1.0,        # scale on IMU misalignment/bias/noise DR
        imu_mount_deg: float = 2.0,    # 1-sigma IMU mounting misalignment (deg), before the imu_noise scale
        # -- servo tick quantization (SIL boundary realism, 2026-07-31) --------
        # The policy trains on float joint states, but the real robot reads
        # STS3215 ENCODERS: position as a uint16 tick word (4096/rev, zero
        # 2048) and velocity as an integer reg-58 steps/s word, and it writes
        # goal positions back as integer ticks. quantize_ticks puts that
        # quantizer inside training: joint-position/velocity OBSERVATIONS and
        # the COMMANDED target angles are rounded to the servo grid. The IMU
        # channels and the physics state itself are untouched -- only what the
        # policy sees and what the bus can express. Mirrored exactly in
        # sim/mjx/env_mjx.py (parity gate 2i). Default False = bit-exact
        # legacy behavior.
        quantize_ticks: bool = False,
        # -- robot-like joint-velocity OBS (2026-11-05 kick analysis) ----------
        # The robot's dq is the STS3215 speed register 58: the MEAN joint velocity
        # over the last ~40 ms in 50 steps/s steps. dq_obs_window = N (or a
        # per-episode (lo, hi) draw) feeds (q_t - q_{t-N}) / (N control_dt);
        # dq_obs_quantum = Q rounds the dq obs to Q steps/s (replacing
        # quantize_ticks' 1-step dq rounding). Mirror of env_mjx's; None / 0 =
        # off = the instantaneous qvel, bit-exact old behaviour.
        dq_obs_window=None,
        dq_obs_quantum: float = 0.0,
        # -- action-chain lag (referee-side servo dynamics, 2026-09-02) --------
        # The 2026-08-31 bench measured the STS3215's dynamic response at
        # ~10 rad/s^2 accel cap / ~1.7 Hz bandwidth; ~2 Hz of 3-stage target
        # filtering reproduces the hardware stride numbers. env_mjx trains
        # ROBUST across a pole family (--act-lag lo,hi DR); here the referee
        # applies one FIXED pole so lag-trained policies are judged against
        # the servo we measured instead of an instant-actuation plant.
        # 0.0 = pass-through (bit-exact legacy behavior). Same law as
        # env_mjx: 3 cascaded first-order stages before tick quantization.
        act_lag_hz: float = 0.0,
        # Per-episode pole DR, as env_mjx --act-lag lo,hi (its act_lag_hz_max;
        # named apart so a referee rebuilding from config.json never inherits
        # it and keeps its one pinned pole): when set, each
        # episode draws its pole uniform(act_lag_hz, act_lag_dr_max). None
        # (the referee) keeps the one fixed pole and the RNG stream unchanged.
        act_lag_dr_max: float | None = None,
        # -- servo dead time (referee-side, 2026-09-06) ------------------------
        # The 2026-09-05 clamped-foot step test measured ~85 ms of PURE delay
        # before the STS3215 follows a target (amplitude/load independent) --
        # a term the lag cascade cannot express. Same law as env_mjx
        # --act-delay-max, but FIXED: the actuator serves the target from
        # act_delay_ticks control steps ago (20 ms each), applied BEFORE the
        # lag cascade like the deploy path. 0 = pass-through.
        act_delay_ticks: int = 0,
        # the FIRMWARE command shaper (obs::CommandShaper; env_mjx fw_shaper_hz): 3 cascaded
        # first-order lags on the policy targets, seeded at the default pose, then the goal
        # ticks, BEFORE the servo (dead time, act-lag). A run trained with it inherits it
        # through config.json -- it is the robot's firmware, not training DR -- and the
        # referee grades at the deployed pole: fw_shaper_hz, or the middle of a drawn band
        # (fw_shaper_hz_max). 0 = off (2026-11-02).
        # seed the servo chain (shaper, dead-time ring, act-lag cascade, last target) at
        # the episode's START pose instead of the stand pose, as the firmware seeds its
        # shaper at measured q (mirror of env_mjx seed_chain_at_q; 2026-11-04)
        seed_chain_at_q: bool = False,
        fw_shaper_hz: float = 0.0,
        fw_shaper_hz_max: float | None = None,
        # the FIRMWARE motion limiter (obs::MotionLimiter; env_mjx fw_limit): (vmax deg/s,
        # amax deg/s^2[, jmax deg/s^3]) or 'vmax,amax[,jmax]' after the shaper, before the goal
        # ticks; seeded where the shaper is, at rest. Inherited from config.json like the
        # shaper -- it is the robot's firmware. None = off (2026-11-03; sim/fw_limit.py).
        fw_limit=None,
        # the FIRMWARE stance trim on the gait clock (#297; sim/trim_kernel.py, the same law and
        # support map as balance::TrimDriver in the robot's control tick): the stance hip roll gets
        # the trim's correction after the shaper, before the motion limiter, while a walk / lift is
        # commanded. stance_trim_T: per-episode learned trims, uniform, 'Llo:Lhi,Rlo:Rhi' deg (hike
        # convention). Off by default; env_mjx mirrors it (parity block stance_trim).
        stance_trim: bool = False,
        stance_trim_T: str = "2:9,1:6",
        # per-actuator EXTRA dead time on top of act_delay_ticks, {actuator | role: ticks}
        # (or a ACT_DELAY_EXTRA_PRESETS name), and a per-actuator multiplier on the act-lag
        # pole ({actuator | role: x} or a ACT_LAG_SCALE_PRESETS name); mirror of env_mjx
        act_delay_extra=None,
        act_lag_scale=None,
        # -- the training's servo chain, for a referee that asks for it (#417, 2026-12-22) --------
        # Each is env_mjx's element under a name of its own, so a referee rebuilding from a run's
        # config.json (eval_precision.make_env passes every key the signature knows) never
        # inherits the training value; eval_precision --servo-chain sets them. Off = the old path
        # bit for bit.
        # act_delay_type_ticks: env_mjx act_delay_types. {servo type: (lo, hi)} control ticks of
        # dead time per SERVO, drawn per episode uniform over the integers lo..hi (a servo's type:
        # its servo_types name, else sts3215; a refit envelope pair stays an sts3215). On top of
        # act_delay_ticks + act_delay_extra. lo == hi everywhere draws no RNG.
        act_delay_type_ticks: dict | None = None,
        # act_lag_stages: env_mjx act_lag_order. 3 = the cascade above; 1 = the servo's own
        # first-order rise (pole 1/(2 pi tau)), for use with the firmware shaper (fw_shaper_hz)
        act_lag_stages: int = 3,
        # goal_speed_slew: env_mjx fw_goal_speed. The firmware's per-joint goal speed
        # (obs::goalSpeedSteps, register 46): 1.25 x |goal - present| / 20 ms, 50..3400 steps/s
        # (under fw_limit the limited velocity x 1.25); within the tick the PD set point slews
        # from the last one at that speed instead of stepping. Needs fw_shaper_hz or fw_limit.
        goal_speed_slew: bool = False,
        # -- explicit squat reference (2026-09-11, mirror of env_mjx) -----------
        crouch_pose_ref: bool = False,
        crouch_theta_max_deg: float = 39.0,   # 1 deg inside the +-40 ankle limit (bench max was 40)
        crouch_deep_ref: tuple | None = None,  # (hip, knee, ankle) deg at crouch 0.7; mirror of env_mjx
        # -- crouch-command variation (SIL finding #2, docs/sil-harness.md) ----
        # cmd[3] (crouch height fraction) was frozen at exactly 1.0 through
        # every training run, so its obs-normalizer std collapsed to ~1e-6 --
        # but the firmware feeds that channel battguard's crouch(), which ramps
        # BELOW 1.0 on a sagging pack, normalizing to ~-1.5e5 (five orders out
        # of distribution, exactly when the battery is dying). A per-episode
        # uniform draw over this range replaces the frozen 1.0 wherever a
        # SAMPLED command would have used it; an explicit crouch-skill draw
        # (ext_mix crouch commands) and set_command() overrides are left alone.
        # (1.0, 1.0) = the legacy frozen channel, no RNG consumed.
        cmd_crouch_range: tuple = (1.0, 1.0),
        # -- the operator command's slew and volume (#266, #263; sim/cmd_kernel.py) ------------
        # cmd_slew: per-channel rate limit (vx m/s^2, vy m/s^2, wz rad/s^2) on the planar command
        # ahead of the observation, the firmware's law (firmware/components/cmdslew): a drawn or
        # set_command() command becomes the TARGET, and c0..c2 (what the policy sees and the
        # reward grades) ramp toward it each control tick; an episode starts from the stand. The
        # other channels snap. ext_cmd only; None = off (no ramp, bit-exact). Mirrored in env_mjx.
        cmd_slew: tuple | str | None = None,
        # cmd_volume: the fraction of WALK draws taken from the full (vx, vy, wz) volume inside the
        # envelope (cmd_kernel.volume_cmd: any compass direction, speed uniform from zero to the
        # envelope's edge, turning or not) instead of the forward / backward / sidestep bands.
        # ext_cmd only; 0.0 = off (no RNG consumed). Mirrored in env_mjx.
        cmd_volume: float = 0.0,
        # cmd_stand_band: |c0|, |c1|, |c2| at or below it are the plain stand (no gait shaping,
        # no stepping reference, the stand terms, the clock's stand rule, the trim off), above it
        # a walk (cmd_kernel.py, "The STAND BAND"). 0.05 = the legacy band and the default, also
        # with cmd_volume; cmd_kernel.STAND_BAND_VOLUME is the volume's band, set explicitly. The dense velocity term keeps its own 0.05
        # floor. Mirrored in env_mjx.
        cmd_stand_band: float = 0.05,
    ):
        super().__init__()
        self.w_forward = w_forward
        self.target_speed = target_speed
        self.w_upright = w_upright
        self.alive_bonus = alive_bonus
        self.w_height = w_height
        self.w_energy = w_energy
        self.w_action_rate = w_action_rate
        if not float(w_residual) >= 0.0:
            raise ValueError(f"w_residual {w_residual!r}: want >= 0")
        self.w_residual = float(w_residual)
        self.fall_cost = fall_cost
        self.w_feet_air = w_feet_air
        self.air_time_target = air_time_target
        self.w_single_support = w_single_support
        self.w_lateral = w_lateral
        self.w_yaw = w_yaw
        self.w_pitch_rate = w_pitch_rate
        # torso-pitch MAGNITUDE hinge (day 13): the direct lever on the
        # "controlled fall" lean. The upright term is cos-flat (cos(13.5 deg)
        # = 0.972, so the whole lean costs 0.022/step at loco_v11gait's
        # w_upright 0.8 against a 2.0/step velocity income), and
        # the CoM-over-stance kernel is clearance-gated and never binds
        # during the walk cycle (refuted, docs/archive/2026-07-precision-progress.md day 12).
        # This penalizes |pitch| itself, quadratically past a free deadband.
        # PITCH ONLY -- roll is untouched, sidestep gaits legitimately roll.
        self.w_pitch_hinge = w_pitch_hinge
        self.pitch_deadband_deg = pitch_deadband_deg
        self._pitch_db = float(np.radians(pitch_deadband_deg))
        self.terrain_amplitude = terrain_amplitude
        self.terrain_smoothness = terrain_smoothness
        self.terrain_amplitude_min = terrain_amplitude_min
        self.domain_rand = domain_rand
        self.mass_range = mass_range
        self.friction_range = friction_range
        self.gain_range = gain_range
        # Shoves: auto-enable a *gentle* default with DR unless set explicitly.
        # None => auto; an explicit 0 disables (distinct from "unset").
        self.action_latency = action_latency
        self.latency_ms = latency_ms
        self.latency_ms_max = latency_ms_max
        self.latency_jitter_ms = latency_jitter_ms
        self.backlash_deg = backlash_deg
        self.backlash_deg_max = backlash_deg_max
        self._lash_rad = np.deg2rad(backlash_deg)
        self.roll_lash_deg = float(roll_lash_deg)
        self.roll_lash_deg_max = roll_lash_deg_max
        self._roll_lash_rad = float(np.deg2rad(roll_lash_deg))
        self.roll_series_k = parse_roll_series_k(roll_series_k)
        self.roll_play_deg = parse_roll_play_deg(roll_play_deg)
        if self.roll_play_deg is not None and self.roll_series_k is not None:
            raise ValueError("roll_play_deg and roll_series_k are two models of the same "
                             "beyond-encoder roll yield: set one")
        self.footoff_sag = parse_footoff_sag(footoff_sag)
        if self.footoff_sag is not None and (self.roll_play_deg is not None
                                             or self.roll_series_k is not None):
            raise ValueError("footoff_sag is a model of the beyond-encoder roll yield, as "
                             "roll_play_deg and roll_series_k are: set one")
        self.torso_mass_range = torso_mass_range
        self.torso_com_y = float(torso_com_y)
        self.torso_com_z = float(torso_com_z)
        self.torso_com_x = float(torso_com_x)
        self.zero_offset_deg = float(zero_offset_deg)
        self._zero_off = None            # (n_servo,) rad, drawn at reset
        check_rock(self.zero_offset_deg, float(zero_offset_rock_deg), float(zero_offset_rock_prob))
        self.zero_offset_rock_deg = float(zero_offset_rock_deg)
        self.zero_offset_rock_prob = float(zero_offset_rock_prob)
        self._rock_r = 0.0               # deg: the rock added this episode (0 when off or not drawn)
        self.play_deg = float(play_deg)
        self.play_joints = tuple(play_joints) if play_joints else None
        self._play_rad = np.deg2rad(self.play_deg)
        self._shaft = None               # per-joint servo shaft angle (play model)
        self.fall_height = fall_height
        self.fall_up_z = fall_up_z
        self.push_prob = (0.01 if domain_rand else 0.0) if push_prob is None else push_prob
        self.push_force = (5.0 if domain_rand else 0.0) if push_force is None else push_force
        self.payload_mass = payload_mass
        self.payload_max = payload_max
        self.getup = getup
        self._getup_settle = max(1, round(getup_settle_s / 0.002))
        self.getup_start_mix = getup_start_mix
        self.w_recover_h = w_recover_h
        self.w_recover_up = w_recover_up
        self.stand_bonus = stand_bonus
        if getup:
            if not command_mode:
                raise ValueError("getup mode requires command_mode "
                                 "(obs layout compatibility)")
            if ext_cmd:
                raise ValueError("getup and ext_cmd are separate objectives")
            cmd_fixed = (0.0, 0.0)
        if ext_cmd and not command_mode:
            raise ValueError("ext_cmd requires command_mode")
        self.command_mode = command_mode
        self.cmd_v_range = cmd_v_range
        self.cmd_w_range = cmd_w_range
        self.cmd_stand_prob = cmd_stand_prob
        self.cmd_resample_s = cmd_resample_s
        self.cmd_fixed = cmd_fixed
        self.cmd_dense = cmd_dense
        self.w_track_v = w_track_v
        self.w_track_w = w_track_w
        self.ext_cmd = ext_cmd
        self.cmd_vy_range = cmd_vy_range
        self.cmd_back_range = cmd_back_range
        self.crouch_range = crouch_range
        self.lift_height = lift_height
        self.w_track_h = w_track_h
        self.w_lift = w_lift
        self.w_track_foot = w_track_foot
        self.foot_sigma = foot_sigma
        self.traj_radius = traj_radius
        self.traj_period = traj_period
        self.ext_mix = tuple(ext_mix) + (0.0,) * (7 - len(ext_mix))
        self.walk_submix = walk_submix
        self.turn_emph = turn_emph
        _cs = os.path.join(os.path.dirname(xml_path), "getup_catch_states.npz")
        self._catch_states = np.load(_cs) if os.path.exists(_cs) else None
        self.w_foot_cross = w_foot_cross
        self.foot_cross_term = bool(foot_cross_term)
        self.foot_cross_sep = float(foot_cross_sep)
        self.sway_vy = sway_vy
        self.march_mix = float(march_mix)
        self.march_lift = float(march_lift)
        self.w_knee_high = w_knee_high
        self.w_march_unload = float(w_march_unload)
        self.w_march_both = float(w_march_both)
        self.march_hz = float(march_hz)
        self.gait_clock = gait_clock
        self.gait_freq_range = (float(gait_freq_range[0]), float(gait_freq_range[1]))
        if not GAIT_FREQ_MIN <= self.gait_freq_range[0] <= self.gait_freq_range[1]:
            raise ValueError(f"gait_freq_range {gait_freq_range}: need {GAIT_FREQ_MIN} <= lo <= hi")
        # _mimic_ref's floor: the strides follow the clock down to the run's own slowest draw
        self._mimic_f_min = min(0.5, self.gait_freq_range[0])
        # the clock this policy runs at outside training (obs::kGaitFreqHz)
        self.deploy_gait_freq = deploy_gait_hz(dict(gait_freq_range=self.gait_freq_range))
        self.speed_clock = speed_clock
        self.speed_clock_lo = speed_clock_lo
        self.speed_clock_hi = speed_clock_hi
        self.clock_stand_freeze = clock_stand_freeze
        self.clock_stand_coast = (None if clock_stand_coast is None
                                  else float(clock_stand_coast))
        self.w_feet_phase = w_feet_phase
        self.swing_height = swing_height
        self.feet_phase_s2 = feet_phase_s2
        self.w_feet_slip = w_feet_slip
        self.slip_at_sole = bool(slip_at_sole)
        self.w_orientation = w_orientation
        self.w_ang_vel_xy = w_ang_vel_xy
        self.w_pose = w_pose
        self.w_dof_limits = w_dof_limits
        self.push_kick = push_kick
        self.kick_range = kick_range
        self.obs_hist_len = max(1, int(obs_hist_len))
        self.w_mimic = w_mimic
        self.mimic_s2 = mimic_s2
        self.w_rise_dofvel = w_rise_dofvel
        self.w_rise_ref = w_rise_ref
        self.rise_secs = rise_secs
        self.rise_ref_s2 = rise_ref_s2
        if w_mimic > 0 and not gait_clock:
            raise ValueError("w_mimic requires gait_clock")
        self._gait_freq = 0.0
        self._gait_phase = 0.0
        self._obs_hist = []
        self.w_symmetry = w_symmetry
        self.w_low_swing = w_low_swing
        self.low_swing_clear = float(low_swing_clear)
        if self.low_swing_clear <= 0.0:
            raise ValueError("low_swing_clear must be > 0")
        self._swing_peak = np.zeros(2)   # per-foot sole peak (m) of the swing in progress
        self._march_cur = np.zeros(2)    # w_march_both: best score of the commanded swing in progress
        self._march_last = np.zeros(2)   # w_march_both: best score of the last completed one
        self.w_com_stance = w_com_stance
        self.w_foot_under = w_foot_under
        self.w_up_vel = w_up_vel
        self.com_sigma = com_sigma
        self.track_w_sigma = float(track_w_sigma)
        self.w_heading = w_heading
        self._last_air = np.zeros(2)
        self.lift_clear = lift_clear
        self.recover_mix = recover_mix
        self.recover_start_mix = recover_start_mix
        self._recover_ep = False       # this episode started fallen
        self._recovered = True         # first stand achieved (or normal ep)
        self._stand_streak = 0.0       # consecutive standing steps (getup_v9)
        self.payload_cg_z = payload_cg_z
        self.payload_cg_x = payload_cg_x
        self.w_power = w_power
        self._K_CU = 3.75              # W/(N*m)^2, ST3215 stall calibration
        self._ncmd = 7 if ext_cmd else 2
        self._cmd = np.zeros(self._ncmd)  # (vx, wz) or 7-channel ext
        if ext_cmd:
            self._cmd[3] = 1.0            # crouch channel: 1 = full height
        self.quantize_ticks = bool(quantize_ticks)
        self.set_dq_obs(dq_obs_window, dq_obs_quantum)
        self.act_lag_hz = float(act_lag_hz)
        self.act_lag_dr_max = None if act_lag_dr_max is None else float(act_lag_dr_max)
        self._act_lag_ep = self.act_lag_hz   # this episode's pole (DR draws it in reset)
        self._lag_y = None       # (3, n_act) cascade state; seeded on 1st step
        self.act_delay_ticks = int(act_delay_ticks)
        self.seed_chain_at_q = bool(seed_chain_at_q)
        self._chain0 = None
        self.fw_shaper_hz = (0.5 * (float(fw_shaper_hz) + float(fw_shaper_hz_max))
                             if fw_shaper_hz_max is not None else float(fw_shaper_hz))
        self._shp_y = None       # (3, n_servo) shaper state; seeded on 1st step
        import fw_limit as _fwl
        self.fw_limit = _fwl.parse(fw_limit)
        self._lim = None         # fw_limit.MotionLimiter; seeded on 1st step
        self.stance_trim = bool(stance_trim)
        self._trim_T_rng = parse_trim_T(stance_trim_T)
        self._trim = None        # trim_kernel state; drawn at reset
        self.crouch_pose_ref = bool(crouch_pose_ref)
        self.crouch_theta_max = float(np.radians(crouch_theta_max_deg))
        self.crouch_deep = (None if crouch_deep_ref is None
                            else np.radians(np.asarray(crouch_deep_ref, dtype=np.float32)))
        self._leg_len_cache = None    # (thigh, shank), computed on first use
        assert 0 <= self.act_delay_ticks <= 10, "act_delay_ticks (20 ms each)"
        if isinstance(act_delay_extra, str):
            act_delay_extra = ACT_DELAY_EXTRA_PRESETS[act_delay_extra]
        if isinstance(act_lag_scale, str):
            act_lag_scale = ACT_LAG_SCALE_PRESETS[act_lag_scale]
        self._act_delay_extra_spec, self._act_lag_scale_spec = act_delay_extra, act_lag_scale
        self._act_hist = None    # target ring for the dead-time delay
        assert act_lag_stages in (1, 3), "act_lag_stages: 1 or 3 stages"
        self.act_lag_stages = int(act_lag_stages)
        self.act_delay_type_ticks = ({k: (int(v[0]), int(v[1])) for k, v in act_delay_type_ticks.items()}
                                     if act_delay_type_ticks else None)
        self.goal_speed_slew = bool(goal_speed_slew)
        assert not self.goal_speed_slew or self.fw_shaper_hz > 0.0 or self.fw_limit is not None, \
            "goal_speed_slew needs fw_shaper_hz or fw_limit (the firmware writes it with shaped targets)"
        self.cmd_crouch_range = tuple(cmd_crouch_range)
        # feature flag: (1,1) draws no RNG at all, so runs with the default
        # consume the identical random stream as before
        self._crouch_dr = (self.cmd_crouch_range != (1.0, 1.0))
        if self._crouch_dr and not ext_cmd:
            raise ValueError("cmd_crouch_range requires ext_cmd "
                             "(cmd[3] only exists in the 7-channel layout)")
        if self.march_mix > 0.0 and not ext_cmd:
            raise ValueError("march_mix requires ext_cmd (the knee-high "
                             "march is expressed through c4/c6)")
        self._cmd_crouch = 1.0            # per-episode crouch-command draw
        import cmd_kernel as _ck
        self._ck = _ck
        self.cmd_slew = _ck.parse_slew(cmd_slew)
        self.cmd_volume = float(cmd_volume)
        self.cmd_stand_band = _ck.parse_stand_band(cmd_stand_band)
        if (self.cmd_slew is not None or self.cmd_volume > 0.0
                or self.cmd_stand_band != _ck.STAND_BAND) and not ext_cmd:
            raise ValueError("cmd_slew / cmd_volume / cmd_stand_band need ext_cmd (the planar "
                             "command is c0..c2 of the 7-channel layout)")
        self._cmd_tgt = None              # the slew's target (c0..c2); None = slew off
        self._cmd_next = 0
        self._traj = np.zeros(3)       # air-circle: radius, omega, phase0
        self._traj_on = 0.0            # trajectory mode (0/1/2/3)
        self.imu_obs = imu_obs
        self.imu_noise = imu_noise
        self.imu_mount_deg = float(imu_mount_deg)
        self._imu_R = np.eye(3)          # per-episode mounting misalignment
        self._imu_gyro_bias = np.zeros(3)
        xml_src = None
        self.terrain_mosaic = terrain_mosaic
        self._mosaic = None
        if terrain_mosaic:
            _tm = np.load(paths.V6_TERRAIN)
            self._mosaic = _tm
            xml_src = self._terrain_xml(
                xml_path, float(_tm["max_amp"]),
                nrow=int(_tm["nrow"]), ncol=int(_tm["ncol"]),
                rx=float(_tm["rx"]), ry=float(_tm["ry"]),
                cx=float(_tm["cx"]))
        elif terrain_amplitude > 0:
            # Patch the flat-plane MJCF into a heightfield variant at load time
            # (single source of truth: no duplicated terrain XML to drift).
            xml_src = self._terrain_xml(xml_path, terrain_amplitude)
        if payload_mass > 0 or payload_max:
            # Torso-top camera payload, also MJCF-patched (default: no payload,
            # model byte-for-byte identical). Compile with the reference camera
            # mass when randomizing so the nominal inertia is the real camera's.
            if xml_src is None:
                with open(xml_path) as f:
                    xml_src = f.read()
            xml_src = self._payload_xml(
                xml_src, payload_mass if payload_mass > 0 else _PAYLOAD_REF,
                payload_cg_z, payload_cg_x)
        import world_geoms
        self.world = world_geoms.spec_from(**world) if world else None
        self._world_spawn = None
        if self.world:
            if xml_src is None:
                with open(xml_path) as f:
                    xml_src = f.read()
            xml_src = world_geoms.inject(xml_src, self.world)
            if self.world["spawn"]:
                _w = world_geoms.load(self.world["world"])
                self._world_spawn = (world_geoms.spawn_points(_w), world_geoms.spawn_cell(_w))
        if xml_src is not None:
            # from_xml_string resolves a relative meshdir against the CWD, not
            # the source file -- absolutize it against the XML's own directory
            xml_src = re.sub(
                r'meshdir="([^"]+)"',
                lambda m: 'meshdir="' + os.path.normpath(os.path.join(
                    os.path.dirname(os.path.abspath(xml_path)), m.group(1))) + '"',
                xml_src)
            self.model = mujoco.MjModel.from_xml_string(xml_src)
        else:
            self.model = mujoco.MjModel.from_xml_path(xml_path)
        apply_floor_contacts(self.model, floor_contacts)
        world_geoms.apply(self.model, self.world)     # the robot geoms that meet the world (#419; env_mjx mirror)
        self.floor_contacts = floor_contacts
        self.sole_in_mm = parse_sole_in(sole_in_mm)
        apply_sole_inset(self.model, self.sole_in_mm)
        self.data = mujoco.MjData(self.model)
        self._payload_bid = (self.model.body("payload").id
                             if (payload_mass > 0 or payload_max) else None)

        # Actuated-joint layout, derived from the model (NOT literals) so any
        # plant works (mirror of env_mjx). Two levels:
        #   SERVO level  -- every actuator, in actuator order == qpos order
        #                   (checked): _sqpos/_sqvel, _n_servo, _servo_names.
        #                   The PD loop, the target chain, torque and power.
        #   POLICY level -- the servos the policy drives: _jqpos/_jqvel,
        #                   _nq_act, _act_names, _default/_lo/_hi. The action,
        #                   the observation, the joint reward terms.
        # They coincide (and _jqpos/_jqvel stay slices) unless held_joints
        # takes servos out of the policy.
        _jnt = self.model.actuator_trnid[:, 0]
        _qadr = self.model.jnt_qposadr[_jnt]
        _vadr = self.model.jnt_dofadr[_jnt]
        self._jq0, self._jq1 = int(_qadr.min()), int(_qadr.max()) + 1
        self._jv0, self._jv1 = int(_vadr.min()), int(_vadr.max()) + 1
        if (not np.array_equal(_qadr, np.arange(self._jq0, self._jq1))
                or not np.array_equal(_vadr, np.arange(self._jv0, self._jv1))):
            raise ValueError(
                "actuators must drive consecutive hinge joints in qpos order "
                f"(qpos addresses {_qadr.tolist()})")
        if (self._catch_states is not None
                and self._catch_states["qpos"].shape[1] != self.model.nq):
            self._catch_states = None    # harvested on another plant
        self._n_servo = self._jq1 - self._jq0
        self._sqpos = slice(self._jq0, self._jq1)
        self._sqvel = slice(self._jv0, self._jv1)
        self._servo_names = [self.model.joint(int(j)).name for j in _jnt]
        self._act_delay_vec = (self.act_delay_ticks + role_vector(
            self._servo_names, self._act_delay_extra_spec, 0, "act_delay_extra")).astype(int)
        assert self._act_delay_vec.max() <= 12, "dead time ring holds 12 ticks"
        self._act_lag_scale = role_vector(self._servo_names, self._act_lag_scale_spec, 1.0, "act_lag_scale")
        self._sname2i = {n: i for i, n in enumerate(self._servo_names)}
        self._roll_mask = np.array([n[2:] in ("hip_roll", "ankle_roll")
                                    for n in self._servo_names], dtype=np.float64)
        # roll series spring (roll_series_k): per-servo compliance 1/k (0 = rigid), drawn at
        # reset; the shaft-link deflection tau/k the encoders add. None when off.
        self._ser_roles = roll_series_role_names(self.roll_series_k)
        self._ser_role = roll_series_roles(self._servo_names,
                                           self._ser_roles is ROLL_SERIES_SIDE_ROLES)
        self._ser_c = self._ser_defl = self._ser_dq = None
        if self.roll_series_k is not None:
            self._ser_c = np.zeros(len(self._servo_names))
            self._ser_defl = np.zeros(len(self._servo_names))
            self._ser_dq = np.zeros(len(self._servo_names))
        # roll play (roll_play_deg): per-servo half-width h (rad, 0 off the rolls) drawn at
        # reset, and the shaft - link offset the encoders add (within +/-h). None when off.
        self._rp_h = self._rp_off = self._rp_dq = None
        # foot-off sag (footoff_sag): the roll springs' layout, the per-side preload theta
        # (rad, drawn at reset), the shaft - link deflection the encoders add. None when off.
        self._fs_mask, self._fs_side, self._fs_sign, self._fs_part = footoff_sag_layout(self._servo_names)
        self._fs_theta = self._fs_defl = self._fs_dq = self._fs_shift = None
        self._fs_k, self._fs_gain = FOOTOFF_SAG_K, FOOTOFF_SAG_GAIN
        self.held_joints = ({} if not held_joints else
                            {str(k): float(v) for k, v in held_joints.items()})
        _bad = [k for k in self.held_joints if k not in self._sname2i]
        if _bad:
            raise ValueError(f"held_joints {_bad} are not actuators of this "
                             f"plant ({self._servo_names})")
        if self.held_joints:
            # the held pose is those joints' home pose: qpos0 carries it
            # (reset, the target-chain seed, every qpos0-built reference)
            for k, deg in self.held_joints.items():
                self.model.qpos0[self._jq0 + self._sname2i[k]] = np.deg2rad(deg)
            mujoco.mj_setConst(self.model, mujoco.MjData(self.model))
        self._pi = np.array([i for i, n in enumerate(self._servo_names)
                             if n not in self.held_joints], dtype=np.int64)
        if len(self._pi) == 0:
            raise ValueError("held_joints leaves the policy no joint")
        self._all_pol = len(self._pi) == self._n_servo
        self._nq_act = len(self._pi)
        if self._all_pol:
            self._jqpos = slice(self._jq0, self._jq1)
            self._jqvel = slice(self._jv0, self._jv1)
        else:
            self._jqpos = self._jq0 + self._pi
            self._jqvel = self._jv0 + self._pi
        self._act_names = [self._servo_names[i] for i in self._pi]
        self._jname2i = {n: i for i, n in enumerate(self._act_names)}
        if command_mode:
            # a policy env: every policy joint needs a reward role (see
            # env_mjx.joint_role). Scripted-plant users (the design-gate
            # scripts, whose study plants add tails and shoulder
            # abductors) drive every joint themselves and skip this.
            _unroled = [n for n in self._act_names if joint_role(n) is None]
            if _unroled:
                raise ValueError(
                    f"policy joints {_unroled} have no role (joint_role): "
                    "give them one, or hold them (held_joints)")
        self._legL = {r: self._jname2i.get(f"L_{r}") for r in LEG_ROLES}
        self._legR = {r: self._jname2i.get(f"R_{r}") for r in LEG_ROLES}
        # per-role (L, R) action-index pairs (hip_yaw absent on the 8-DOF plant)
        self._i_roll = np.array([self._legL["hip_roll"], self._legR["hip_roll"]])
        self._i_pitch = np.array([self._legL["hip_pitch"],
                                  self._legR["hip_pitch"]])
        self._i_knee = np.array([self._legL["knee"], self._legR["knee"]])
        self._i_ankle = np.array([self._legL["ankle"], self._legR["ankle"]])
        # ankle roll: the robot's 6th leg joint, None on every prototype
        _la, _ra = self._legL.get("ankle_roll"), self._legR.get("ankle_roll")
        self._i_aroll = (None if _la is None or _ra is None
                         else np.array([_la, _ra]))
        # joint-axis signs for the sole-levelling reference (mirror of env_mjx)
        self.mimic_sole_level = bool(mimic_sole_level)

        def _axis_sign(role, comp):
            out = []
            for side in ("L", "R"):
                ax = self.model.jnt_axis[self.model.joint(f"{side}_{role}").id]
                if abs(abs(ax[comp]) - 1.0) > 1e-9:
                    raise ValueError(f"{side}_{role} axis {ax} is not along "
                                     f"{'xyz'[comp]}: the sole-level "
                                     "reference assumes it is")
                out.append(float(np.sign(ax[comp])))
            return np.asarray(out)
        if self.mimic_sole_level:
            self._sg_pitch = (_axis_sign("hip_pitch", 1), _axis_sign("knee", 1),
                              _axis_sign("ankle", 1))
        if self._i_aroll is not None:
            self._sg_roll = (_axis_sign("hip_roll", 0),
                             _axis_sign("ankle_roll", 0))
        self.mimic_knee_w = mimic_knee_w
        self._mimic_w = np.ones(self._nq_act)
        self._mimic_w[self._i_knee] = mimic_knee_w
        # per-joint encoder direction (nominal calibration -- see _TICK_DIR):
        # per servo for goal ticks, per policy joint for the observation
        self._tick_dir = np.full(self._n_servo, _TICK_DIR, dtype=np.float64)
        self._tick_dir_p = np.full(self._nq_act, _TICK_DIR, dtype=np.float64)
        # per-joint tick-window centre (see _TICK_CENTER_DEG), the same two levels
        self._tick_ctr = tick_center_vector(self._servo_names)
        self._tick_ctr_p = self._p(self._tick_ctr).copy()

        # Realistic actuator model: torque is computed here (PD on the commanded
        # angle) and clamped to the DC-motor torque-speed envelope -- available
        # torque falls linearly from stall at zero speed to zero at no-load
        # speed (magnitude clamped symmetrically). The MJCF position actuators
        # are silenced (gain/bias zeroed) and torque enters via qfrc_applied.
        # This MUST happen before the nominal-parameter snapshot below, so DR
        # re-derives from the silenced actuators, not the ideal ones.
        self.actuator_model = actuator_model
        self.supply_voltage = supply_voltage
        _names = [self.model.actuator(i).name for i in range(self.model.nu)]
        self._play_h = np.zeros(self.model.nu)
        if self._play_rad > 0.0:
            for i, n in enumerate(_names):
                if self.play_joints is None or n in self.play_joints:
                    self._play_h[i] = 0.5 * self._play_rad
        # per-servo gain profile (mirror of env_mjx): the step's PD uses
        # _servo[0:2] (the DR-scaled reference kp/kd) times these -- ones for
        # a scalar gain and no servo_kp_scale, i.e. every run before the
        # robot's, and every script that writes per-joint arrays into
        # _servo itself (the design-gate studies) is left untouched
        kp_ref, kp_prof = _per_servo(servo_kp, self._n_servo, "servo_kp")
        kd_ref, kd_prof = _per_servo(servo_kd, self._n_servo, "servo_kd")
        self.servo_kp_scale = servo_kp_scale_vector(self._servo_names,
                                                    servo_kp_scale)
        self._kp_prof = kp_prof * self.servo_kp_scale
        self.servo_types = dict(servo_types) if servo_types else None
        self._stall_prof, self._w0_prof = servo_envelope_vectors(
            self._servo_names, self.servo_types)
        # per-servo-type dead time (act_delay_type_ticks; env_mjx act_delay_types): each servo's
        # (lo, hi) ticks by its type, the same type rule as env_mjx
        self._adt_lo = self._adt_hi = None
        self._act_delay_type = np.zeros(self._n_servo, dtype=int)   # this episode's draw
        if self.act_delay_type_ticks:
            types = {n: "sts3215" for n in self._servo_names}
            for k, v in (self.servo_types or {}).items():
                for n in self._servo_names:
                    # an explicit (stall, no-load) envelope pair is a refit STS3215: its dead
                    # time stays the 3215's
                    if (n == k or joint_role(n) == k) and isinstance(v, str):
                        types[n] = v
            self._adt_lo = np.array([self.act_delay_type_ticks.get(types[n], (0, 0))[0]
                                     for n in self._servo_names], dtype=int)
            self._adt_hi = np.array([self.act_delay_type_ticks.get(types[n], (0, 0))[1]
                                     for n in self._servo_names], dtype=int)
            assert np.all((0 <= self._adt_lo) & (self._adt_lo <= self._adt_hi)), \
                "act_delay_type_ticks wants 0 <= lo <= hi ticks"
            assert (self._act_delay_vec + self._adt_hi).max() <= 12, "dead time ring holds 12 ticks"
            self._act_delay_type = self._adt_lo.copy()
        self._kd_prof = kd_prof * self.servo_kp_scale
        if actuator_model == "sts3215":
            v = supply_voltage / 12.0
            # [kp, kd, stall torque, no-load speed] -- DR rescales from nominal
            self._nom_servo = np.array([kp_ref, kd_ref,
                                        _STS_STALL_12V * v, _STS_NOLOAD_12V * v])
            self._servo = self._nom_servo.copy()
            self.model.actuator_gainprm[:] = 0.0
            self.model.actuator_biasprm[:] = 0.0
            self.model.dof_damping[self._sqvel] = servo_joint_damping
        elif actuator_model == "ideal":
            self._nom_servo = None
            self._servo = None
        else:
            raise ValueError(f"unknown actuator_model {actuator_model!r}")
        self.servo_range = servo_range
        self._servo_tau = np.zeros(self._n_servo)
        # supply sag (#6, sim/supply_sag.py): the episode's R (None = off), the supply scale
        # V/V0 the next substep runs on, and the last substep's bus current (A)
        self.supply_sag_ohm = supply_sag.parse_sag(supply_sag_ohm)
        if self.supply_sag_ohm is not None and self._servo is None:
            raise ValueError("supply_sag_ohm needs actuator_model='sts3215' (the PD torque model)")
        self._sag_r = None
        self._sag_s = 1.0
        self._sag_s_run = 1.0          # the scale the last substep ran on (the overload meter reads it)
        self._sag_i = 0.0
        # each servo's (K_CU, stall current at 12 V) by its physical type (supply_sag.servo_elec)
        self._sag_elec = (supply_sag.servo_elec(self._servo_names, self.servo_types)
                          if self.supply_sag_ohm is not None else None)
        # servo temperature (#6, sim/servo_thermal.py): per servo the temperature (degC; None =
        # off), the latched over-temperature cutoff, the tick's summed substep heat, and the
        # episode's tallies for thermal_report()
        self.servo_thermal = thermal_kernel.parse_thermal(servo_thermal)
        if self.servo_thermal is not None and self._servo is None:
            raise ValueError("servo_thermal needs actuator_model='sts3215' (the PD torque model)")
        self._th_t = None
        self._th_off = None
        self._th_consts = (thermal_kernel.thermal_consts(self._servo_names, self.servo_types,
                                                         self.supply_voltage)
                           if self.servo_thermal is not None else None)
        if self.roll_series_k is not None and self._servo is None:
            raise ValueError("roll_series_k needs actuator_model='sts3215' (the PD torque model)")
        if self.roll_play_deg is not None and self._servo is None:
            raise ValueError("roll_play_deg needs actuator_model='sts3215' (the PD torque model)")
        if self.footoff_sag is not None and self._servo is None:
            raise ValueError("footoff_sag needs actuator_model='sts3215' (the PD torque model)")
        self._torque_on = True         # see set_torque_enabled()
        self.off_frictionloss = off_frictionloss
        self._held_frictionloss = None  # saved joint frictionloss while released

        self.dash = dash
        self.dash_distance = dash_distance
        self.dash_hold = dash_hold
        self.dash_stop = dash_stop
        self.stand_speed = stand_speed
        self.w_time_stop = w_time_stop
        self.w_time = w_time
        self.finish_bonus = finish_bonus

        # Nominal dynamics parameters, snapshotted so each reset re-randomizes
        # from the originals rather than compounding noise across episodes.
        self._nom_ipos = self.model.body_ipos.copy()
        self._nom_mass = self.model.body_mass.copy()
        self._nom_inertia = self.model.body_inertia.copy()
        self._nom_friction = self.model.geom_friction.copy()
        self._nom_gain = self.model.actuator_gainprm.copy()
        self._nom_bias = self.model.actuator_biasprm.copy()
        self._floor_gid = self.model.geom("floor").id
        self._torso_bid = self.model.body("torso").id
        self._sole_gids = (self.model.geom("L_sole").id, self.model.geom("R_sole").id)
        # Ground-contact geoms per foot. On the v3yaw plant (2026-07-30) the
        # sole box became a non-colliding REFERENCE geom and the floor contact
        # moved to four "<side>_pad_*" corner spheres -- one analytic contact
        # point each, which MJX and CPU agree on, unlike a box manifold. Legacy
        # plants have no pad geoms, so the sole box itself is the contact geom.
        self._pad_gids = tuple(
            tuple(g for g in range(self.model.ngeom)
                  if (mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, g)
                      or "").startswith(f"{side}_pad")) or (sole,)
            for side, sole in (("L", self._sole_gids[0]),
                               ("R", self._sole_gids[1])))
        if self.slip_at_sole and self._pad_gids[0][0] == self._sole_gids[0]:
            raise ValueError("slip_at_sole needs a plant with sole pads")
        # sliding friction per floor zone (#419, world spec floor_friction; env_mjx mirror); None = off
        self._zone_fr = self._zone_mu = None
        if self.world and self.world.get("floor_friction"):
            self._zone_fr = world_geoms.FloorFriction(
                world_geoms.load(self.world["world"]), self._pad_gids, self._floor_gid,
                self.model.geom_priority, self.model.geom_priority[self._floor_gid])
        # a varied room (#419, world spec room_variation; env_mjx mirror): with domain_rand, one per episode, each
        # drawn from the literal room's tables; None = off
        self._room = None
        if self.world and self.world.get("room_variation"):
            self._room = world_geoms.RoomVariation(world_geoms.load(self.world["world"]), self.world,
                                                   lambda n: self.model.geom(n).id)
            g = self._room.gids
            self._room_nom = tuple(a[g].copy() for a in self._room_fields())
            # CPU MuJoCo's midphase culls with the world body's bounding-volume tree (m.bvh_aabb), built at compile
            # time and never updated: a moved or grown room geom would lose its contacts outside its literal
            # footprint. Off with the varied room only (MJX has no midphase)
            self.model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MIDPHASE

        # Terrain bookkeeping: cached (nrow, ncol) height grid in [0,1] for the
        # ground-height lookup, and a dirty flag so render() re-uploads the
        # hfield to the GPU after each re-randomization.
        self._hf_grid = None
        self._terrain_dirty = False
        # grid dims used by _ground_z (legacy defaults; mosaic overrides)
        self._hf_dims = (_HF_NROW, _HF_NCOL, _HF_RX, _HF_RY, _HF_CX)
        if self._mosaic is not None:
            _tm = self._mosaic
            self._hf_dims = (int(_tm["nrow"]), int(_tm["ncol"]),
                             float(_tm["rx"]), float(_tm["ry"]),
                             float(_tm["cx"]))
            # grid stored in METERS (amplitude baked in); _ground_z scales by
            # terrain_amplitude, so pin it to 1.0 in mosaic mode
            self._hf_grid = np.asarray(_tm["field"], dtype=np.float64)
            self.terrain_amplitude = 1.0
            self.model.hfield_data[:] = (self._hf_grid.ravel()
                                         / float(_tm["max_amp"]))
            self._terrain_dirty = True

        self.sim_dt = self.model.opt.timestep                 # 0.002 s
        self.n_substeps = max(1, round((1.0 / control_hz) / self.sim_dt))
        self.control_dt = self.n_substeps * self.sim_dt        # ~0.02 s
        # getup_v9: held-stand requirement for the recovered flip (mirrors
        # sim/mjx stand_hold_n)
        self._stand_hold_n = max(1, round(0.5 / self.control_dt))
        self.max_steps = int(episode_seconds / self.control_dt)

        # Per-joint actuator ranges (radians). Actions are a residual around the
        # nominal standing pose (qpos0, all-zeros here) so that action 0 == stand
        # -- the standard locomotion-RL convention. Without this, action 0 maps to
        # each joint's range midpoint (a deep knee crouch) and the robot topples.
        jnt = self.model.actuator_trnid[:, 0]
        # hip_flex_deg re-sets the hip-pitch FLEXION limit (get-up study). It
        # is a training-range knob, so on a plant that separates the two
        # (policy_range()) it moves the ctrlrange and leaves the mechanical
        # stop alone; on the legacy plants ctrlrange does not exist and it
        # moves jnt_range exactly as it always did.
        if hip_flex_deg is not None:
            for i in (self._sname2i["L_hip_pitch"], self._sname2i["R_hip_pitch"]):
                if self.model.actuator_ctrllimited[i]:
                    self.model.actuator_ctrlrange[i, 0] = -np.deg2rad(hip_flex_deg)
                else:
                    self.model.jnt_range[jnt[i], 0] = -np.deg2rad(hip_flex_deg)
        self.hip_flex_deg = hip_flex_deg
        if action_map not in ("legacy", "full"):
            raise ValueError(f"unknown action_map {action_map!r}")
        self.action_map = action_map
        self._lo, self._hi = policy_range(self.model, physical=ctrl_physical,
                                          within_stops=ctrl_within_stops)
        self.ctrl_physical = bool(ctrl_physical)
        self.ctrl_within_stops = bool(ctrl_within_stops)
        # recorded get-up reference (mirror of env_mjx rise_ref_npz)
        self._rr = None
        if rise_ref_npz:
            z = np.load(rise_ref_npz if os.path.isabs(rise_ref_npz)
                        else os.path.join(os.path.dirname(os.path.abspath(__file__)), rise_ref_npz))
            names = [str(n) for n in z["joint_names"]]
            col = np.array([names.index(n) for n in self._servo_names])
            self._rr = dict(q=np.asarray(z["q"])[:, col][:, self._pi],
                            root=rise_root_ref(z["qpos"]),
                            dt=float(z["control_dt"]), T=int(len(z["t"])))
            self.rise_secs = self._rr["T"] * self._rr["dt"]
        self.rise_ref_residual = float(rise_ref_residual)
        if self.rise_ref_residual > 0.0 and self._rr is None:
            raise ValueError("rise_ref_residual needs rise_ref_npz")
        self.rise_ref_hold = bool(rise_ref_hold)
        if self.rise_ref_hold and self._rr is None:
            raise ValueError("rise_ref_hold needs rise_ref_npz")
        self.w_rise_root = float(w_rise_root)
        if self.w_rise_root > 0.0 and self._rr is None:
            raise ValueError("w_rise_root needs rise_ref_npz")
        self._lo, self._hi = self._lo[self._pi], self._hi[self._pi]  # policy
        # home pose per servo (held joints at their hold) and per policy joint
        self._sdefault = self.model.qpos0[self._sqpos].copy()
        self._default = self.model.qpos0[self._jqpos].copy()        # standing pose
        self._scale = 0.5 * (self._hi - self._lo)              # per-joint residual
        self.mimic_lift = float(mimic_lift)
        if self.mimic_lift > 0.0:
            self._lift_ch, self._lift_ck = mimic_lift_coefs(
                self.model, self._sg_pitch if self.mimic_sole_level else None)
        self.mimic_sway = float(mimic_sway)
        self.mimic_sway_lead = float(mimic_sway_lead)
        if self.mimic_sway != 0.0:
            if self._i_aroll is None:
                raise ValueError("mimic_sway needs ankle-roll joints (the sole stays level)")
            self._sway_k = mimic_sway_coefs(self.model, self._sg_roll)
        self.mimic_march = float(mimic_march)
        if self.mimic_march != 0.0:
            if not 0.0 < self.mimic_march <= 0.08:
                raise ValueError("mimic_march must be in (0, 0.08] m (the mimic_lift IK table)")
            if self.mimic_lift <= 0.0 or not gait_clock or float(march_hz) > 0.0:
                raise ValueError("mimic_march needs mimic_lift > 0, gait_clock, and march_hz 0 "
                                 "(the reference follows the gait clock)")
        self.mimic_dwell = float(mimic_dwell)
        if self.mimic_dwell != 0.0 and not (0.0 < self.mimic_dwell < 0.8 and gait_clock):
            raise ValueError("mimic_dwell must be in (0, 0.8) and needs the gait clock")
        self.mimic_volume_ref = bool(mimic_volume_ref)
        if self.mimic_volume_ref:
            aro = self._i_aroll is not None
            self._lead_out, self._vref_bmax = mimic_lead_out(
                self.model, self._sg_roll if aro else None, self._default, self._lo,
                self._hi, self._i_roll, self._i_aroll if aro else None)
        self.mimic_turn_ref = bool(mimic_turn_ref)
        if self.mimic_turn_ref:
            if not self.mimic_volume_ref:
                raise ValueError("mimic_turn_ref needs mimic_volume_ref (the turn's lead-out and "
                                 "saturation extend the volume reference's)")
            _ly, _ry = self._legL.get("hip_yaw"), self._legR.get("hip_yaw")
            if _ly is None or _ry is None:
                raise ValueError("mimic_turn_ref needs hip-yaw policy joints")
            self._i_yaw = np.array([_ly, _ry])
            self._yaw_sign, self._vref_ymax = mimic_turn_out(
                self.model, self._default, self._lo, self._hi, self._i_yaw)
        self.mimic_volume_cal = bool(mimic_volume_cal)
        if self.mimic_volume_cal:
            if not self.mimic_volume_ref:
                raise ValueError("mimic_volume_cal needs mimic_volume_ref (it calibrates that "
                                 "reference's strides inside its saturation scale)")
            aro = self._i_aroll is not None
            _a, _ta, _b, _tb = mimic_travel_cal(
                self.model, self._default, self._i_pitch, self._i_knee, self._i_ankle,
                self._i_roll, self._i_aroll if aro else None,
                self._sg_pitch if self.mimic_sole_level else None,
                self._sg_roll if aro else None, self._lead_out, self._vref_bmax)
            self._cal_a, self._cal_ta, self._cal_b, self._cal_tb = _a, _ta, _b, _tb
            self._cal_ka = np.array([(_a[-1] - _a[-2]) / (t[-1] - t[-2]) for t in _ta])
            self._cal_kb = float((_b[-1] - _b[-2]) / (_tb[-1] - _tb[-2]))
        # the analytic walking reference (#417; mirror of env_mjx walk_ref)
        self.walk_ref = walk_ref or None
        self.walk_ref_residual = float(walk_ref_residual)
        self.walk_ref_feedback = bool(walk_ref_feedback)
        self._wr_K = self._wr_idx = None
        self._wref = self._wr_q = None
        if self.walk_ref is None:
            if self.walk_ref_residual or self.walk_ref_feedback:
                raise ValueError("walk_ref_residual / walk_ref_feedback need walk_ref")
        else:
            import walk_ref_analytic as _wra
            self._wr_K, self._wr_idx = _wra.env_setup(self.walk_ref, self._act_names, gait_clock,
                                                      self.cmd_stand_band)
            if self.walk_ref_residual < 0.0:
                raise ValueError("walk_ref_residual must be >= 0")
        # the residual map's per-joint scale (#417 R7): the scalar walk_ref_residual unless
        # walk_ref_residual_pitch is set (walk_ref_analytic.residual_scale; mirror of env_mjx)
        self.walk_ref_residual_pitch = (None if walk_ref_residual_pitch is None
                                        else float(walk_ref_residual_pitch))
        self._wr_scale = self.walk_ref_residual
        if self.walk_ref_residual_pitch is not None:
            import walk_ref_analytic as _wra
            self._wr_scale = _wra.residual_scale(self._act_names, self.walk_ref_residual,
                                                 self.walk_ref_residual_pitch)
        # the reaction-gated pitch authority (#417 R8): the scale's increment at a full gate; the
        # gate is v3's reaction level h in the reference state (walk_ref_analytic.react_gate)
        self.walk_ref_residual_pitch_react = (None if walk_ref_residual_pitch_react is None
                                              else float(walk_ref_residual_pitch_react))
        self._wr_react_d = None
        if self.walk_ref_residual_pitch_react is not None:
            import walk_ref_analytic as _wra
            if not (self._wr_K is not None and self._wr_K.get("v3") and self.walk_ref_feedback):
                raise ValueError("walk_ref_residual_pitch_react needs walk_ref analytic3/analytic4/analytic5 "
                                 "(v3, v4 or v5) with walk_ref_feedback: the wall reaction runs in their "
                                 "feedback controller")
            self._wr_react_d = _wra.residual_react_delta(self._act_names, self.walk_ref_residual,
                                                         self.walk_ref_residual_pitch,
                                                         self.walk_ref_residual_pitch_react)
        # the forward range sensor (#417 section 28; sim/range_sensor.py; mirror of env_mjx): its own random stream
        # (never the env's np_random), the world's static geoms gathered once
        import range_sensor as _rs
        self._rs = _rs.parse(range_sensor)
        self.range_sensor = None if self._rs is None else dict(self._rs)
        self.obs_range = bool(obs_range)
        self._rs_tab = self._rs_s = self._rs_deliv = None
        if self.obs_range and self._rs is None:
            raise ValueError("obs_range needs range_sensor")
        if self._wr_K is not None and self._wr_K.get("v8") and self._rs is None:
            raise ValueError("walk_ref analytic8 / analytic9 needs range_sensor (its wall reaction's second trigger)")
        if self._rs is not None:
            self._rs_tab = _rs.world_table(self.model)
            self._rs_rng = np.random.default_rng(_rs.SALT)

        self._up_id = self.model.sensor("torso_up").adr[0]
        self._nominal_h = float(self.model.body("torso").pos[2])  # 0.28 m
        if joint_frictionloss > 0:
            self.model.dof_frictionloss[self._sqvel] = joint_frictionloss
        if joint_armature > 0:
            self.model.dof_armature[self._sqvel] = joint_armature
        self._foot_bids = (self.model.body("L_foot").id,
                           self.model.body("R_foot").id)
        # soft joint limits (90% of range) for the dof-limit penalty. Measured
        # against the POLICY range, not the mechanical stop: the penalty exists
        # to keep a policy off the edge of what it may command, and reading it
        # off a widened stop would quietly relax the shaping on a split plant.
        _mid = 0.5 * (self._lo + self._hi)
        _half = 0.5 * (self._hi - self._lo)
        self._soft_lo = _mid - 0.9 * _half
        self._soft_hi = _mid + 0.9 * _half
        if True:   # sole/foot reference constants (used by ext skills AND
            # the plan-v2 feet-phase reward)
            d0 = mujoco.MjData(self.model)
            d0.qpos[:] = self.model.qpos0
            mujoco.mj_forward(self.model, d0)
            self._foot_rel0 = np.stack([
                d0.geom_xpos[self._sole_gids[0]] - d0.xpos[self._torso_bid],
                d0.geom_xpos[self._sole_gids[1]] - d0.xpos[self._torso_bid]])
            # standing sole-center height: lift clearance reference
            self._sole_z0 = float(d0.geom_xpos[self._sole_gids[0]][2])
            # KNEE-HIGH reference, MEASURED on the plant (not guessed):
            # world z of the knee joint's anchor in the standing pose, less
            # the sole center's. Mirrored in sim/mjx/env_mjx.py.
            _knee_jid = self.model.joint(
                self._act_names[self._legL["knee"]]).id
            self._knee_z0 = float(d0.xanchor[_knee_jid][2])
            self.march_clear = (self.march_lift if self.march_lift > 0.0
                                else max(self._knee_z0 - self._sole_z0, 0.0))
            # commanded c6 offset that puts the swing-foot TARGET (which is
            # lift_height + c6 above the standing sole) at knee height
            self._march_dz = max(self.march_clear - self.lift_height, 0.0)
        # Fixed-cadence march clock (march_hz > 0), expressed in WHOLE control
        # steps. th_m = 2*pi*march_hz*step_i*control_dt is the definition, but
        # evaluating it that way puts the c4 sign flip exactly on sin(th_m)=0,
        # where float32 (MJX, training) and float64 (CPU referee) land on
        # OPPOSITE sides -- a whole-leg command disagreement at every flip.
        # So the half-cycle is rounded to an integer number of control steps
        # once, here, and the flip is an exact integer compare in both
        # engines; the |sin| envelope is then evaluated on the wrapped step
        # count, which keeps the float argument inside [0, 2*pi) and the two
        # engines within ~1e-7 of each other. Mirrored in sim/mjx/env_mjx.py.
        self._march_half = (max(1, int(round(0.5 / (self.march_hz
                                                    * self.control_dt))))
                            if self.march_hz > 0.0 else 0)
        self._march_period = 2 * self._march_half

        self.action_space = spaces.Box(-1.0, 1.0, shape=(self._nq_act,),
                                       dtype=np.float32)
        # per-joint blocks (qpos, qvel, prev_action) scale with the joint
        # count; the rest is fixed. 8-DOF: 36 + ncmd; 10-DOF hip-yaw: 42 + ncmd
        self.obs_frame = (3 * self._nq_act + 3 + 3 + 3 + 1 + 2
                          + (self._ncmd if command_mode else 0))
        if self.obs_range:
            self.obs_frame += 1                # the nearest range reading (#417 section 28)
        obs_dim = self.obs_frame * self.obs_hist_len
        self.observation_space = spaces.Box(
            -np.inf, np.inf, shape=(obs_dim,), dtype=np.float32
        )

        self.render_mode = render_mode
        self._renderer = None
        # Optional decorative floor marker (green square) at a stored (x, y);
        # None = off. Drawn as a non-colliding mjvGeom in render() so it needs
        # no XML/model change and cannot touch physics. Set e.g. to the
        # episode's start position so a "return to start" is visually gradeable.
        self.mark_xy = None
        self._prev_action = np.zeros(self._nq_act, dtype=np.float32)
        self._air_time = np.zeros(2)   # per-foot time since last ground contact
        self._step_i = 0

    # -- helpers -----------------------------------------------------------
    def _p(self, x):
        """Servo-level vector -> policy joints (identity when none is held)."""
        return x if self._all_pol else np.asarray(x)[..., self._pi]

    def _to_servo(self, x):
        """Policy-level joint vector -> servo level, held joints at their
        hold targets (identity when none is held)."""
        if self._all_pol:
            return x
        out = self._sdefault.astype(np.result_type(x, np.float64)).copy()
        out[self._pi] = x
        return out

    def _action_to_ctrl(self, action: np.ndarray) -> np.ndarray:
        action = np.clip(action, -1.0, 1.0)
        if (self.rise_ref_residual > 0.0 and self.ext_cmd
                and self._recover_ep
                and (self.rise_ref_hold or not self._recovered)):
            # residual get-up (mirror of env_mjx step): reference + correction
            t_rr = self._rise_t0 + self._step_i * self.control_dt
            return np.clip(self._rise_ref(t_rr) + self.rise_ref_residual * action,
                           self._lo, self._hi)
        if self.walk_ref_residual > 0.0:
            # residual walk (walk_ref; mirror of env_mjx step): the reference + a correction
            s = self._wr_scale
            if self._wr_react_d is not None:
                # reaction-gated pitch authority (#417 R8): this tick's gate from the reference state
                import walk_ref_analytic as _wra
                s = _wra.residual_react_scale(s, self._wr_react_d, float(_wra.react_gate(self._wref)))
            if self.walk_ref_residual_pitch is not None:
                s = s.astype(action.dtype, copy=False)   # as the scalar promotes: in the action's precision
            return np.clip(self._wr_q + s * action, self._lo, self._hi)
        if self.action_map == "full":
            # piecewise-linear: full range on both sides, action 0 = stand
            span = np.where(action >= 0.0, self._hi - self._default,
                            self._default - self._lo)
            return self._default + span * action
        return np.clip(self._default + self._scale * action, self._lo, self._hi)

    # -- servo tick quantization (mirrored in sim/mjx/env_mjx.py) -----------
    def _quant_angle(self, rad, tick_dir=None, tick_ctr=None):
        """rad -> encoder tick (round-half-to-even, clipped to 0..4095) -> rad.

        obs::angleToSteps followed by obs::stepsToAngle under the nominal
        calibration (zero_steps 2048, dir +1) -- see harness.angle_to_steps /
        steps_to_angle. np.rint is round-half-to-even, matching lrintf()'s
        default mode (and jnp.round on the MJX side, which is what makes the
        parity gate bit-identical). No joint-range clamp here: the harness
        clamps because the firmware does, but every angle this env feeds
        through is already inside [lo, hi] (the physics enforce it for
        observations, _action_to_ctrl for targets).

        tick_dir / tick_ctr: per servo by default (goal ticks); the
        observation passes the policy joints' (_tick_dir_p, _tick_ctr_p). A
        joint whose tick-window centre c is not 0 (the shoulders,
        _TICK_CENTER_DEG) quantizes c + quant(rad - c), clipped the same way
        about c; every joint with c == 0 gets the old expression bit for bit
        (np.where picks it, so not even a +0.0 touches its value)."""
        dr = self._tick_dir if tick_dir is None else tick_dir
        c = self._tick_ctr if tick_ctr is None else tick_ctr
        if not np.any(c):
            ticks = np.clip(_TICK_ZERO + np.rint(np.asarray(rad, dtype=np.float64)
                                                 / _TICK_RAD * dr),
                            0.0, float(_TICK_MAX))
            return (ticks - _TICK_ZERO) * _TICK_RAD * dr
        ticks = np.clip(_TICK_ZERO + np.rint((np.asarray(rad, dtype=np.float64) - c)
                                             / _TICK_RAD * dr),
                        0.0, float(_TICK_MAX))
        out = (ticks - _TICK_ZERO) * _TICK_RAD * dr
        return np.where(c != 0.0, c + out, out)

    def set_dq_obs(self, window=None, quantum=0.0):
        """(Re)configure the robot-like dq obs (takes effect at the next reset).
        Graders flip it on a cached env per probe."""
        self.dq_obs_window = parse_dq_obs_window(window)
        self.dq_obs_quantum = float(quantum or 0.0)
        assert self.dq_obs_quantum >= 0.0
        self._dq_win = self.dq_obs_window[0] if self.dq_obs_window else 0
        self._dq_qhist = None          # newest first; seeded in reset()

    def _dq_q(self):
        q = np.array(self.data.qpos[self._jqpos], dtype=np.float64)
        if self._ser_c is not None:
            q = q + self._p(self._ser_defl)      # the encoder reads the shaft
        if self._rp_h is not None:
            q = q + self._p(self._rp_off)        # the encoder reads the shaft
        if self._fs_theta is not None:
            q = q + self._p(self._fs_defl)       # the encoder reads the shaft
        return q

    def _footoff_share(self):
        """(2,) each foot's share of the floor load (footoff_load_share), from the pads now (the
        kinematics recomputed: after mj_step the positions lag qpos by one substep)."""
        mujoco.mj_kinematics(self.model, self.data)
        xyz = self.data.geom_xpos
        z = np.array([[xyz[g][2] - self._ground_z(float(xyz[g][0]), float(xyz[g][1])) for g in gs]
                      for gs in self._pad_gids])
        r = float(self.model.geom_size[self._pad_gids[0][0]][0])
        return footoff_load_share(z, r)

    def _sole_slip(self):
        """(2,) sole_slip_speed of the feet now."""
        d, bids = self.data, list(self._foot_bids)
        return sole_slip_speed(d.cvel[bids], d.subtree_com[self.model.body_rootid[bids[0]]],
                               d.geom_xpos[np.array(self._pad_gids)],
                               float(self.model.geom_size[self._pad_gids[0][0]][0]))

    def _dq_qhist_seed(self):
        """The history at rest at the current pose (env_mjx _dq_qhist0)."""
        if self.dq_obs_window is None:
            self._dq_qhist = None
            return
        q = self._dq_q()
        self._dq_qhist = [q.copy() for _ in range(self.dq_obs_window[1] + 1)]

    def _quant_vel_q(self, rad_s, quantum, tick_dir=None):
        """_quant_vel on a coarser grid (dq_obs_quantum steps/s)."""
        dr = self._tick_dir if tick_dir is None else tick_dir
        steps = np.clip(quantum * np.rint(np.asarray(rad_s, dtype=np.float64)
                                          / (_TICK_RAD * quantum) * dr),
                        -float(_TICK_VEL_MAX), float(_TICK_VEL_MAX))
        return steps * _TICK_RAD * dr

    def _quant_vel(self, rad_s, tick_dir=None):
        """rad/s -> integer reg-58 steps/s -> rad/s (harness.rad_s_to_steps_s /
        steps_s_to_rad_s). The wire word is sign-magnitude with a 15-bit
        magnitude, so the reachable range is +/-32767 steps/s (~+/-50 rad/s --
        never binding on this plant, but it is the boundary's real limit)."""
        dr = self._tick_dir if tick_dir is None else tick_dir
        steps = np.clip(np.rint(np.asarray(rad_s, dtype=np.float64)
                                / _TICK_RAD * dr),
                        -float(_TICK_VEL_MAX), float(_TICK_VEL_MAX))
        return steps * _TICK_RAD * dr

    # -- terrain -------------------------------------------------------------
    @staticmethod
    def _terrain_xml(xml_path: str, amplitude: float,
                     nrow: int = _HF_NROW, ncol: int = _HF_NCOL,
                     rx: float = _HF_RX, ry: float = _HF_RY,
                     cx: float = _HF_CX) -> str:
        """Return the MJCF with the flat floor plane replaced by an hfield geom
        (same name 'floor' so friction DR keeps working) plus its asset.
        Grid defaults are the legacy Stage-2b field; the mosaic passes its
        own dimensions from terrain_mosaic.npz."""
        with open(xml_path) as f:
            xml = f.read()
        asset = (f'<asset><hfield name="terrain" nrow="{nrow}" '
                 f'ncol="{ncol}" size="{rx} {ry} {amplitude} 0.1"/>'
                 f'</asset>\n  ')
        # keep the original floor's appearance (v2 has a checker material,
        # v1 a plain rgba) so terrain runs give the same motion cues
        orig = re.search(r'<geom name="floor"[^>]*?/>', xml, flags=re.S)
        look = re.search(r'(material="[^"]+"|rgba="[^"]+")', orig.group(0)) if orig else None
        geom = (f'<geom name="floor" type="hfield" hfield="terrain" '
                f'pos="{cx} 0 0" contype="1" conaffinity="3" '
                # carpet grips (user 2026-08-01): sliding 1.3 vs the smooth
                # plane's 1.0, torsional 0.05 (pile engagement resists yaw
                # pivots) -- pair friction = elementwise max vs the pads'
                # 1/0.02/0.001. Bench-measure both when the robot walks on
                # the real carpet; mirrors sim/mjx _terrain_patch EXACTLY.
                f'{look.group(1) if look else ""} friction="1.3 0.05 0.001" '
                f'condim="4"/>')
        patched, n = re.subn(r'<geom name="floor"[^>]*?/>', geom, xml, flags=re.S)
        if n != 1:
            raise ValueError(f"expected exactly one floor geom in {xml_path}, found {n}")
        return patched.replace("<worldbody>", asset + "<worldbody>", 1)

    @staticmethod
    def _payload_xml(xml: str, mass: float, cg_z: float = 0.08,
                     cg_x: float = 0.0) -> str:
        """Insert the camera payload as its own (jointless, i.e. welded) child
        body of the torso, so its mass/inertia stay separately addressable at
        runtime for per-episode payload randomization."""
        # cg_x: the camera bolts to gopro_base at GP_MOUNT_X, not on the
        # centreline (fixed 2026-08-06; x was hard-coded to 0).
        body = (f'<body name="payload" pos="{cg_x} 0 {cg_z}">'
                f'<geom name="payload" type="box" size="0.0125 0.032 0.0345" '
                f'mass="{mass}" contype="2" conaffinity="0" '
                f'rgba="0.12 0.12 0.14 1"/></body>')
        patched, n = re.subn(r'(<site name="imu"[^>]*/>)', lambda m: m.group(1) + body,
                             xml, count=1)
        if n != 1:
            raise ValueError("expected exactly one imu site to anchor the payload")
        return patched

    def _generate_terrain(self):
        """Re-randomize the heightfield: smoothed uniform noise, normalized to
        [0,1] (world height = data * amplitude), with the spawn area flattened
        to 0 and a smoothstep ramp so the robot starts on level ground.
        On CPU MuJoCo, collisions read model.hfield_data directly each step, so
        rewriting it before mj_resetData is sufficient (verified by test)."""
        dx = 2 * _HF_RX / (_HF_NCOL - 1)
        field = self.np_random.uniform(0.0, 1.0, (_HF_NROW, _HF_NCOL))
        field = _gauss_smooth(field, self.terrain_smoothness / dx)
        field -= field.min()
        field /= max(float(np.ptp(field)), 1e-9)
        # flat pad within |x| < 0.3 m of spawn, full roughness beyond 0.9 m
        x_world = (_HF_CX - _HF_RX) + np.arange(_HF_NCOL) * dx
        t = np.clip((np.abs(x_world) - 0.3) / 0.6, 0.0, 1.0)
        field *= (t * t * (3.0 - 2.0 * t))[None, :]
        if self.terrain_amplitude_min is not None:
            # per-episode difficulty draw: scale bump height down from the max
            # (hfield size[2] stays terrain_amplitude; data is in [0, scale])
            ep_amp = self.np_random.uniform(self.terrain_amplitude_min,
                                            self.terrain_amplitude)
            field *= ep_amp / self.terrain_amplitude
        self.model.hfield_data[:] = field.ravel()
        self._hf_grid = field
        self._terrain_dirty = True

    def _ground_z(self, x: float, y: float) -> float:
        """Terrain height (m) under world point (x, y); 0 on the flat plane or
        off the field. Bilinear interpolation of the cached grid."""
        if self._hf_grid is None:
            return 0.0
        nrow, ncol, rx, ry, cx = self._hf_dims
        c = (x - (cx - rx)) / (2 * rx) * (ncol - 1)
        r = (y + ry) / (2 * ry) * (nrow - 1)
        if not (0.0 <= c <= ncol - 1 and 0.0 <= r <= nrow - 1):
            return 0.0
        c0, r0 = int(c), int(r)
        c1, r1 = min(c0 + 1, ncol - 1), min(r0 + 1, nrow - 1)
        fc, fr = c - c0, r - r0
        g = self._hf_grid
        h = ((1 - fr) * ((1 - fc) * g[r0, c0] + fc * g[r0, c1])
             + fr * ((1 - fc) * g[r1, c0] + fc * g[r1, c1]))
        return float(h) * self.terrain_amplitude

    def _foot_contacts(self) -> tuple[bool, bool]:
        """(left, right) sole-in-contact flags. The pad geoms are the only ones
        with floor collisions enabled on the feet, so any contact involving one
        of them is ground contact."""
        n = self.data.ncon
        if n == 0:
            return False, False
        g1 = self.data.contact.geom1[:n]
        g2 = self.data.contact.geom2[:n]
        return tuple(bool(np.any(np.isin(g1, gids) | np.isin(g2, gids)))
                     for gids in self._pad_gids)

    def _room_fields(self):
        """The model's geom tables a varied room rewrites (#419), in RoomVariation.tables()' order."""
        m = self.model
        return m.geom_pos, m.geom_quat, m.geom_size, m.geom_rbound, m.geom_aabb

    def _randomize_dynamics(self):
        """Re-sample mass/inertia, floor friction, and actuator gain from nominal.
        Called on reset so the policy must be robust to model error -- the reason
        DR is required before sim-to-real. All draws are re-derived from the
        stored nominals, never compounded."""
        rng, m = self.np_random, self.model
        mf = rng.uniform(1 - self.mass_range, 1 + self.mass_range, size=m.nbody)
        if self.torso_mass_range is not None:
            mf[self._torso_bid] = rng.uniform(1 - self.torso_mass_range,
                                              1 + self.torso_mass_range)
        m.body_mass[:] = self._nom_mass * mf
        m.body_inertia[:] = self._nom_inertia * mf[:, None]
        if self.torso_com_y > 0.0 or self.torso_com_z > 0.0 or self.torso_com_x > 0.0:
            m.body_ipos[:] = self._nom_ipos
        if self.torso_com_y > 0.0:
            m.body_ipos[self._torso_bid, 1] += rng.uniform(-self.torso_com_y,
                                                           self.torso_com_y)
        # vertical then sagittal (#417); each draws only when on (mirror of env_mjx)
        if self.torso_com_z > 0.0:
            m.body_ipos[self._torso_bid, 2] += rng.uniform(-self.torso_com_z,
                                                           self.torso_com_z)
        if self.torso_com_x > 0.0:
            m.body_ipos[self._torso_bid, 0] += rng.uniform(-self.torso_com_x,
                                                           self.torso_com_x)
        ff = rng.uniform(1 - self.friction_range, 1 + self.friction_range)
        m.geom_friction[self._floor_gid, 0] = self._nom_friction[self._floor_gid, 0] * ff
        gf = rng.uniform(1 - self.gain_range, 1 + self.gain_range)
        # Position actuator: gainprm[0]=kp, biasprm[1]=-kp -- scale both together.
        # (Under actuator_model="sts3215" the MJCF actuators are zeroed, so this
        # is a no-op there; the servo parameters are randomized instead.)
        m.actuator_gainprm[:] = self._nom_gain * gf
        m.actuator_biasprm[:] = self._nom_bias * gf
        if self._servo is not None:
            # kp/kd follow the actuator-gain range (+/-20% default); the motor
            # envelope (stall torque, no-load speed) gets its own +/-15% range.
            sf = np.concatenate([
                rng.uniform(1 - self.gain_range, 1 + self.gain_range, size=2),
                rng.uniform(1 - self.servo_range, 1 + self.servo_range, size=2)])
            self._servo = self._nom_servo * sf

    def _obs(self) -> np.ndarray:
        d = self.data
        up = d.sensordata[self._up_id : self._up_id + 3]
        gyro = d.qvel[3:6]
        linvel = d.qvel[0:3]
        height = d.qpos[2] - self._ground_z(d.qpos[0], d.qpos[1])
        if self.imu_obs:
            # what the real robot can sense: attitude + rates via the IMU
            # (misaligned, biased, noisy under DR); linear velocity and height
            # have no sensor -> zeroed (obs stays 36-wide for warm starts)
            noisy = self.domain_rand and self.imu_noise > 0.0
            up = self._imu_R @ up
            gyro = gyro + self._imu_gyro_bias
            if noisy:
                up = up + self.np_random.normal(0.0, 0.01 * self.imu_noise, 3)
                gyro = gyro + self.np_random.normal(0.0, 0.03 * self.imu_noise, 3)
            linvel = np.zeros(3)
            height = 0.0
        if self.gait_clock:
            phase = self._gait_phase
        else:
            phase = 2 * np.pi * (self._step_i / self.max_steps)
        q_j = d.qpos[self._jqpos]
        if self._ser_c is not None:
            # roll series spring: the encoder reads the servo shaft, link + tau/k
            q_j = q_j + self._p(self._ser_defl)
        if self._rp_h is not None:
            # roll play: the encoder reads the servo shaft, link + (shaft - link)
            q_j = q_j + self._p(self._rp_off)
        if self._fs_theta is not None:
            # foot-off sag: the encoder reads the servo shaft, link + the spring's deflection
            q_j = q_j + self._p(self._fs_defl)
        if self._zero_off is not None:
            # calibration-error DR (env_mjx parity)
            q_j = q_j - self._p(self._zero_off)
        dq_j = d.qvel[self._jqvel]
        if self._ser_c is not None:
            dq_j = dq_j + self._p(self._ser_dq)
        if self._rp_h is not None:
            dq_j = dq_j + self._p(self._rp_dq)
        if self._fs_theta is not None:
            dq_j = dq_j + self._p(self._fs_dq)
        if self.dq_obs_window is not None and self._dq_qhist is not None:
            # reg-58 view: the mean joint velocity over the last _dq_win ticks
            # (the history is advanced in reset()/step(); this stays a pure read)
            dq_j = ((self._dq_qhist[0] - self._dq_qhist[self._dq_win])
                    / (self._dq_win * self.control_dt))
        if self.quantize_ticks:
            # servo-side view: what a SYNC READ can actually report (encoder
            # ticks + reg-58 steps/s). The physics state is untouched.
            q_j = self._quant_angle(q_j, self._tick_dir_p, self._tick_ctr_p)
            if self.dq_obs_quantum <= 0.0:
                dq_j = self._quant_vel(dq_j, self._tick_dir_p)
        if self.dq_obs_quantum > 0.0:
            dq_j = self._quant_vel_q(dq_j, self.dq_obs_quantum, self._tick_dir_p)
        parts = [
            q_j,                                    # 8 joint angles
            dq_j,                                   # 8 joint velocities
            up,                                # 3 torso up-vector
            linvel,                            # 3 torso linear velocity
            gyro,                              # 3 torso angular velocity
            self._prev_action,                 # 8 last action
            # torso height above *local ground* (== world z on flat ground, so
            # flat-ground policies see the exact same observation as before)
            [height],
            [np.sin(phase), np.cos(phase)],    # 2 phase clock
        ]
        if self.command_mode:
            parts.append(self._cmd)            # 2 commanded (vx, yaw rate)
        if self.obs_range:
            # the nearest range reading available for the next tick (#417 section 28; mirror of env_mjx)
            import range_sensor as _rs
            parts.append([_rs.nearest(self._rs_s[:_rs.n_rays(self._rs)])])
        frame = np.concatenate(parts).astype(np.float32)
        if self.obs_hist_len > 1:
            # pure read: history is updated explicitly in reset()/step()
            return np.concatenate([frame] + list(self._obs_hist))
        return frame

    def _phase_cmd(self):
        """Numpy mirror of sim/mjx _phase_cmd (getup_v4, parity-gated): on
        recovery episodes expose the rise-schedule phase through command
        channel c5 (0..1 over the scripted rise, held at 1 once recovered)."""
        if not (self.ext_cmd and self.w_rise_ref and self._recover_ep):
            return
        phase = float(np.clip(
            (self._rise_t0 + self._step_i * self.control_dt)
            / self.rise_secs, 0.0, 1.0))
        self._cmd[5] = max(phase, 1.0 if self._recovered else 0.0)

    def _rise_ref(self, t_s):
        """Numpy mirror of sim/mjx BimoMJXEnv._rise_ref (parity-gated)."""
        if self._rr is not None:
            k = int(np.clip(np.round(t_s / self._rr["dt"]), 0, self._rr["T"] - 1))
            return np.clip(self._rr["q"][k], self._lo, self._hi)
        d = self._default
        stages = np.array([
            [-1.92, -1.62, -0.55],
            [-0.20, -1.62, -0.60],
            [-0.80, -0.80, 0.10],
        ])
        stand = np.array([d[self._i_pitch][0], d[self._i_knee][0],
                          d[self._i_ankle][0]])
        keys = np.concatenate([stages, stand[None]], axis=0)
        u = float(np.clip(t_s / self.rise_secs, 0.0, 1.0)) * 3.0
        i0 = int(np.clip(np.floor(u), 0, 2))
        w = u - i0
        tgt = keys[i0] * (1.0 - w) + keys[i0 + 1] * w
        q = d.copy()
        q[self._i_pitch] = tgt[0]
        q[self._i_knee] = tgt[1]
        q[self._i_ankle] = tgt[2]
        return np.clip(q, self._lo, self._hi)

    @property
    def _segments(self):
        if self._leg_len_cache is None:
            d0 = mujoco.MjData(self.model); mujoco.mj_forward(self.model, d0)
            hp = d0.xanchor[self.model.joint("L_hip_pitch").id]
            kn = d0.xanchor[self.model.joint("L_knee").id]
            an = d0.xanchor[self.model.joint("L_ankle").id]
            self._leg_len_cache = (float(np.linalg.norm(kn - hp)), float(np.linalg.norm(an - kn)))
        return self._leg_len_cache

    @property
    def _leg_len(self):
        return sum(self._segments)

    def _crouch_theta(self, cmd3):
        return self.crouch_theta_max * float(np.clip((1.0 - cmd3) / 0.3, 0.0, 1.0))

    def _crouch_pose(self, cmd3):
        if self.crouch_deep is not None:
            dep = float(np.clip((1.0 - cmd3) / 0.3, 0.0, 1.0))
            return tuple(float(dep * v) for v in self.crouch_deep)
        th = self._crouch_theta(cmd3)
        return -th, -2.0 * th, -th

    def _crouch_drop(self, cmd3):
        thigh, shank = self._segments
        _h, k, a = self._crouch_pose(cmd3)
        return shank * (1.0 - np.cos(-a)) + thigh * (1.0 - np.cos((-k) - (-a)))

    def _cmd_is_moving(self, cmd):
        b = self.cmd_stand_band
        return bool(abs(cmd[0]) > b or abs(cmd[1]) > b or abs(cmd[2]) > b)

    def _crouch_h_target(self, cmd3, moving=False):
        if not self.crouch_pose_ref or moving:
            return cmd3 * self._nominal_h
        return self._nominal_h - self._crouch_drop(cmd3)

    def _mimic_ref(self, cmd, phase, freq, march=None):
        """Numpy mirror of sim/mjx BimoMJXEnv._mimic_ref (parity-gated)."""
        f = max(float(freq), self._mimic_f_min)
        d = self._default
        s, c = np.sin(phase), np.cos(phase)
        sw = np.array([max(0.0, s), max(0.0, -s)])
        if self.mimic_dwell != 0.0:
            # double-support dwell (dwell_swing; mirror of env_mjx)
            sw_l, sw_r, y_dw = dwell_swing(phase, self.mimic_dwell)
            sw = np.array([sw_l, sw_r])
        xn = np.array([-c, c])
        if self.mimic_volume_ref:
            # saturate along the command's own direction (mirror of env_mjx): one scale on
            # both legs' fore-aft strides and the lateral one keeps a diagonal's heading and a
            # back + turn's stride difference, where the per-axis clips flattened them
            if self.mimic_volume_cal:
                # travel-calibrated strides (mimic_travel_cal; mirror of env_mjx): each leg's
                # amplitude is the one whose stance sweep, by the plant's forward kinematics,
                # travels v_leg / f per cycle, the lateral one vy / f
                tl = (cmd[0] + np.array([-1.0, 1.0]) * 0.028 * cmd[2]) / f
                A = np.array([mimic_cal_stride(float(tl[i]), self._cal_ta[i], self._cal_a,
                                               self._cal_ka[i]) for i in range(2)])
                B = float(mimic_cal_stride(float(cmd[1]) / f, self._cal_tb, self._cal_b,
                                           self._cal_kb))
            else:
                A = 1.4 * (cmd[0] + np.array([-1.0, 1.0]) * 0.028 * cmd[2]) / f
                B = 1.1 * float(cmd[1]) / f
            sc = min(1.0, MIMIC_A_MAX / max(float(np.max(np.abs(A))), 1e-9),
                     self._vref_bmax / max(abs(B), 1e-9))
            if self.mimic_turn_ref:
                # the turn (mirror of env_mjx): each stance half yaws the body wz / (2 f), so a
                # sole's yaw amplitude is wz / (4 f). It shares the one saturation scale (a
                # saturated command keeps its path's curvature), capped at y_max, and the lateral
                # cap covers the lead-out roll plus the turn's room roll (both outward)
                Y = float(cmd[2]) / (4.0 * f)
                sc = min(sc, self._vref_ymax / max(abs(Y), 1e-9),
                         self._vref_bmax / max(abs(B) + MIMIC_TURN_ROOM * abs(Y), 1e-9))
                Y = Y * sc
            A = A * sc
            B = B * sc
        else:
            A = np.clip(1.4 * (cmd[0] + np.array([-1.0, 1.0]) * 0.028 * cmd[2])
                        / f, -0.45, 0.45)
            B = float(np.clip(1.1 * cmd[1] / f, -0.3, 0.3))
        hp0 = d[self._i_pitch]                  # hip-pitch defaults (L, R)
        kn0 = d[self._i_knee]
        hipP = hp0 - A * xn
        # knee swing-bend scales with commanded activity: zero command ->
        # the reference IS the standing pose (no knee pumping)
        mag = min(1.0, (float(np.max(np.abs(A))) + abs(B)) / 0.35)
        if self.mimic_lift > 0.0:
            # swing lift by IK (mimic_lift_coefs): the sole rises straight up
            # by mimic_lift * sw**2 at any walking speed (zero vertical speed
            # at liftoff and touchdown, and u = sqrt(h) stays smooth); the
            # stance leg and the standing reference are unchanged
            g = 1.0 if self._cmd_is_moving(cmd) else 0.0
            u = np.sqrt(self.mimic_lift) * sw * g
            if self.mimic_march != 0.0 and march:
                u = np.sqrt(self.mimic_march) * sw
            ch, ck = self._lift_ch, self._lift_ck
            hipP = hipP + u * (ch[:, 0] + u * (ch[:, 1] + u * ch[:, 2]))
            knee = kn0 + u * (ck[:, 0] + u * (ck[:, 1] + u * ck[:, 2]))
        else:
            knee = kn0 - 0.55 * mag * sw
        roll = d[self._i_roll] + B * xn
        if self.mimic_volume_ref:
            # lead foot out, trail foot closes (mirror of env_mjx; track_host's sideways
            # step): each roll is offset |B| outward, so a leg's roll spans [0, 2|B|] outward
            # of home and the stance width spans [home, home + the lateral travel per cycle]
            # instead of home -/+ half of it (which landed the closing foot on, or across,
            # the other one)
            roll = roll + abs(B) * self._lead_out
        if self.mimic_turn_ref:
            # room for the turn's V (mirror of env_mjx): the leading foot (L on a left turn) lands
            # toe-out 2|Y| beside a trailing foot that ends its stance toe-out 2|Y| too, so their
            # heels converge; that foot stands out by MIMIC_TURN_ROOM * 2|Y| of hip roll the whole
            # cycle (a constant offset: no lateral travel)
            roll = roll + (MIMIC_TURN_ROOM * 2.0 * np.maximum(Y * np.array(MIMIC_TURN_OUT), 0.0)
                           * self._lead_out)
        if self.mimic_sway != 0.0:
            # lateral weight shift (mirror of env_mjx): the torso moves toward
            # the stance foot by mimic_sway, leading the swing by the lead
            # phase (L swings on sin > 0, so the torso goes -y, toward R)
            g = 1.0 if self._cmd_is_moving(cmd) else 0.0
            if self.mimic_march != 0.0 and march:
                g = 1.0
            prof = (y_dw if self.mimic_dwell != 0.0
                    else np.sin(phase + self.mimic_sway_lead))
            roll = roll + self._sway_k * (-self.mimic_sway * g * prof)
        if self.mimic_sole_level:
            # sole pitch = sum of axis-sign * angle over the pitch chain
            s_h, s_k, s_a = self._sg_pitch
            ank = d[self._i_ankle] - (s_h * (hipP - hp0)
                                      + s_k * (knee - kn0)) / s_a
        else:
            ank = d[self._i_ankle] - (hipP - hp0) - (knee - kn0)
        if self.crouch_pose_ref:
            g = 0.0 if self._cmd_is_moving(cmd) else 1.0
            oh, ok, oa = self._crouch_pose(float(cmd[3]))
            hipP = hipP + g * oh
            knee = knee + g * ok
            ank = ank + g * oa
        # scatter the per-leg references onto the standing pose; any hip_yaw
        # joints stay at their default (0.0) -> neutral regularization
        q = d.copy()
        q[self._i_roll] = roll
        q[self._i_pitch] = hipP
        q[self._i_knee] = knee
        q[self._i_ankle] = ank
        if self._i_aroll is not None:
            # the ankle roll cancels the hip roll (mirror of env_mjx)
            s_hr, s_ar = self._sg_roll
            q[self._i_aroll] = (d[self._i_aroll]
                                - s_hr * (roll - d[self._i_roll]) / s_ar)
        if self.mimic_turn_ref:
            # the soles yaw about the stance hip (mirror of env_mjx; mimic_turn_out): a stance
            # sole's yaw sweeps 2Y back across its half cycle on the same cosine as the stride
            # (the body yaws 2Y on it), offset |Y| toe-out, so each sole's yaw spans [0, 2|Y|]
            # outward of home -- the turn's leading foot opens, the trailing one closes parallel
            psi = Y * xn + abs(Y) * np.array(MIMIC_TURN_OUT)
            q[self._i_yaw] = d[self._i_yaw] + self._yaw_sign * psi
        return np.clip(q, self._lo, self._hi)

    def _sample_command(self):
        """New (vx, yaw-rate) command. Mix: stand / pivot-in-place / walk
        (straight or turning). Pivot commands matter: with no hip-yaw joint,
        pivoting is this morphology's easiest turn -- leaving it out of the
        training distribution left cmd_11v1/b unable to track yaw at all."""
        if self.cmd_fixed is not None:
            self._cmd = np.asarray(self.cmd_fixed, dtype=float)
            if len(self._cmd) != self._ncmd:
                raise ValueError(f"cmd_fixed needs {self._ncmd} channels")
            self._cmd_next = 10 ** 9
            self._traj_on = 0.0
            self._apply_crouch_draw()
            return
        if self.ext_cmd:
            self._sample_command_ext()
            return
        u = float(self.np_random.uniform())
        if u < self.cmd_stand_prob:
            self._cmd = np.zeros(2)
        elif u < self.cmd_stand_prob + 0.15:
            w = float(self.np_random.uniform(0.3, self.cmd_w_range))
            self._cmd = np.array([0.0, w if self.np_random.uniform() < 0.5
                                  else -w])
        else:
            v = float(self.np_random.uniform(*self.cmd_v_range))
            w = (float(self.np_random.uniform(-self.cmd_w_range,
                                              self.cmd_w_range))
                 if self.np_random.uniform() < 0.6 else 0.0)
            self._cmd = np.array([v, w])
        lo, hi = self.cmd_resample_s
        self._cmd_next = self._step_i + int(
            self.np_random.uniform(lo, hi) / self.control_dt)

    def _sample_command_ext(self):
        """7-channel precision command draw; mirrors sim/mjx _sample_cmd_ext
        (same mix and ranges; RNG streams differ by construction)."""
        rng = self.np_random
        u = float(rng.uniform())
        t = np.cumsum(self.ext_mix)    # stand, crouch, bal, circle, pivot,
        cmd = np.zeros(7)              # march, sway, knee-high march;
        cmd[3] = 1.0                   # remainder = walk
        t7 = float(t[6]) + self.march_mix     # knee-high march slice end
        self._traj_on = 0.0            # mode: 0 off, 1 circle, 2 march,
                                       # 3 sway, 4 knee-high march
        if u < t[0]:
            pass                                       # stand
        elif u < t[1]:                                 # crouch hold
            cmd[3] = float(rng.uniform(*self.crouch_range))
        elif u < t[3]:                                 # one-leg balance/circle
            cmd[4] = 1.0 if rng.uniform() < 0.5 else -1.0
            if u >= t[2]:
                self._traj_on = 1.0                    # air circle (c5/c6 ride)
        elif u < t[4]:                                 # pivot in place
            w = float(rng.uniform(0.3, self.cmd_w_range))
            cmd[2] = w if rng.uniform() < 0.5 else -w
        elif u < t[5]:                                 # march in place
            self._traj_on = 2.0
        elif u < t[6]:                                 # lateral sway
            self._traj_on = 3.0
        elif u < t7:                                   # knee-high march
            self._traj_on = 4.0
        elif self.cmd_volume > 0.0 and rng.uniform() < self.cmd_volume:
            # walk from the full volume (cmd_kernel.volume_cmd, the env_mjx law)
            u = rng.uniform(size=4)
            cmd[0], cmd[1], cmd[2] = self._ck.volume_cmd(
                float(u[0]), float(u[1]), float(u[2]), float(u[3]), self._volume_axes())
        else:                                          # walk fwd / back / side
            uw = float(rng.uniform())
            p_back, p_side = self.walk_submix
            if uw < p_back:
                cmd[0] = float(rng.uniform(*self.cmd_back_range))
            elif uw < p_back + p_side:
                vy = float(rng.uniform(0.1, self.cmd_vy_range))
                cmd[1] = vy if rng.uniform() < 0.5 else -vy
            else:
                cmd[0] = float(rng.uniform(*self.cmd_v_range))
                if rng.uniform() < (0.85 if self.turn_emph else 0.6):
                    wz = float(rng.uniform(-self.cmd_w_range,
                                           self.cmd_w_range))
                    if self.turn_emph:   # mirrors sim/mjx: |wz| floored 0.25
                        wz = float(np.sign(wz)) * (
                            0.25 + abs(wz) * (self.cmd_w_range - 0.25)
                            / self.cmd_w_range)
                    cmd[2] = wz
        self._cmd = cmd
        lo, hi = self.cmd_resample_s
        self._cmd_next = self._step_i + int(
            self.np_random.uniform(lo, hi) / self.control_dt)
        self._apply_crouch_draw()

    def _volume_axes(self):
        return self._ck.volume_axes(self.cmd_v_range, self.cmd_back_range, self.cmd_vy_range,
                                    self.cmd_w_range)

    def _slew_begin(self):
        """At reset: the command just drawn becomes the slew's target and c0..c2 start from the
        stand (the robot is armed standing with a zero command). env_mjx _slew_begin mirror."""
        if self.cmd_slew is None:
            return
        self._cmd = np.array(self._cmd, dtype=float)   # own copy: cmd_fixed may be an array
        self._cmd_tgt = self._cmd[:3].copy()
        self._cmd[:3] = 0.0

    def _slew_tick(self, prev3, resampled):
        """One control tick of the slew (cmd_kernel.slew_step): a fresh draw replaces the target,
        and c0..c2 move from where they were toward it."""
        if self.cmd_slew is None:
            return
        if resampled:
            self._cmd_tgt = np.array(self._cmd[:3], dtype=float)
        self._cmd[:3] = self._ck.slew_step(
            prev3, self._cmd_tgt, self._ck.slew_delta(self.cmd_slew, self.control_dt).astype(float))

    def _apply_crouch_draw(self):
        """Replace a FROZEN full-height crouch channel with this episode's
        draw (SIL finding #2). Only the exactly-1.0 case is replaced, so an
        ext_mix crouch command keeps its own crouch_range draw; set_command()
        never routes through here, so scenario evals are untouched. Mirrored
        in sim/mjx/env_mjx.py (_apply_crouch)."""
        if not self._crouch_dr:
            return
        if float(self._cmd[3]) == 1.0:
            self._cmd[3] = self._cmd_crouch

    def set_command(self, *chans: float):
        """External command override (scenario evals / teleop or goal-seeking
        layers -- see link/). Disables auto-resampling until the next reset.
        Legacy envs take (v, w); ext_cmd envs take up to 7 channels (vx, vy,
        wz, crouch, lift, foot_dx, foot_dz) -- omitted trailing channels
        default to (0, 0, 0, 1, 0, 0, 0). NOTE the channel meaning shift:
        channel 1 is yaw rate on legacy envs but vy on ext envs."""
        base = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])[:self._ncmd]
        base[:len(chans)] = [float(c) for c in chans]
        if self.cmd_slew is not None:
            # the slew's target; c0..c2 ramp toward it from the next step on (cmd_slew)
            self._cmd_tgt = base[:3].copy()
            base[:3] = self._cmd[:3]
        self._cmd = base
        self._cmd_next = 10 ** 9
        self._traj_on = 0.0

    def _th_start(self, temp):
        """servo_thermal: start every servo at `temp` (degC, per servo), none cut off, and zero the
        episode's tallies (thermal_report). reset() and gate_common's servo_temp term call it."""
        self._th_t = np.array(temp, dtype=np.float64)
        self._th_off = self._th_t >= thermal_kernel.T_CUTOFF
        self._th_q = np.zeros(self._n_servo)
        self._th_t0 = self._th_t.copy()
        self._th_peak = self._th_t.copy()
        self._th_psum = np.zeros(self._n_servo)
        self._th_n = 0
        self._th_trip_t = np.where(self._th_off, 0.0, np.inf)

    def thermal_report(self):
        """servo_thermal on: per servo name, this episode's mean heat (W), start / end / peak
        temperature (degC), when it cut off (s, None = never) and the minutes a servo held at this
        mean heat would take from the idle equilibrium to the cutoff (None = never). None when off."""
        if self._th_t is None:
            return None
        p = self._th_psum / max(self._th_n, 1)
        mins = thermal_kernel.minutes_to_cutoff(p, self._th_consts[2], self._th_consts[3])
        return {n: dict(heat_w=float(p[i]), t_start=float(self._th_t0[i]),
                        t_end=float(self._th_t[i]), t_peak=float(self._th_peak[i]),
                        cutoff_s=(None if np.isinf(self._th_trip_t[i]) else float(self._th_trip_t[i])),
                        min_to_cutoff=(None if np.isinf(mins[i]) else float(mins[i])))
                for i, n in enumerate(self._servo_names)}

    def set_torque_enabled(self, on: bool):
        """Release / re-engage servo torque, both actuator models.

        The hardware analogue is the STS3215's torque-enable register (the
        "Release" step in docs/wiring.md's bring-up checklist), and the
        wireless link's watchdog needs it: a link dead for seconds must not
        leave eight servos cooking at stall to hold a pose nobody is asking
        for. Limp is the safe state off-link -- the robot is 28 cm tall and
        falls better than it overheats.

        Note the ideal-actuator path edits model gains, which a reset under
        domain_rand re-randomizes from nominal (i.e. re-enables). The link
        agent re-asserts this every tick, so it does not drift.
        """
        on = bool(on)
        if on == self._torque_on:
            return
        self._torque_on = on
        # Passive static friction bump while released (both actuator models):
        # a powered-off STS3215 resists backdriving far more than the powered
        # BAM-fit frictionloss. dof_frictionloss is untouched by DR, so the
        # saved value restores cleanly on re-engage.
        if on:
            if self._held_frictionloss is not None:
                self.model.dof_frictionloss[self._sqvel] = self._held_frictionloss
                self._held_frictionloss = None
        else:
            self._held_frictionloss = \
                self.model.dof_frictionloss[self._sqvel].copy()
            self.model.dof_frictionloss[self._sqvel] = self.off_frictionloss
        if self.actuator_model == "ideal":
            if on:
                # Restore what was there, NOT _nom_gain: under DR this episode
                # is running scaled gains, and re-engaging must not silently
                # hand the policy a different plant than it fell asleep on.
                self.model.actuator_gainprm[:] = self._held_gain
                self.model.actuator_biasprm[:] = self._held_bias
            else:
                # Silence the MJCF position actuators the same way the sts3215
                # model silences them permanently at construction.
                self._held_gain = self.model.actuator_gainprm.copy()
                self._held_bias = self.model.actuator_biasprm.copy()
                self.model.actuator_gainprm[:] = 0.0
                self.model.actuator_biasprm[:] = 0.0
        # sts3215 torque is recomputed per substep in step(), gated on the flag.

    # -- gym API -----------------------------------------------------------
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        # Every episode starts powered: the torque-off idle is cut mid-episode
        # by set_torque_enabled(False), and a cached/reused env must not inherit
        # a released state (and its raised frictionloss) from a prior episode.
        if not self._torque_on:
            self.set_torque_enabled(True)
        if self._zone_fr is not None:
            # the last episode's zone friction off the pads and the floor, before the dynamics draw
            g = np.append(self._zone_fr.pads, self._floor_gid)
            self.model.geom_friction[g, 0] = self._nom_friction[g, 0]
        if self.domain_rand:
            self._randomize_dynamics()
        if self._zone_fr is not None:
            # this episode's friction per floor zone (step() puts it under the pads); the fall and settle of a
            # recovery start still run on the friction without zones, as in env_mjx
            zf = self._zone_fr
            self._zone_mu = (self.np_random.uniform(zf.lo, zf.hi) if self.domain_rand
                             else 0.5 * (zf.lo + zf.hi))
            self._zone_out = zf.outside(self.model.geom_friction)
        if self._payload_bid is not None and self.payload_max:
            # per-episode payload draw (after DR, which rewrites all body
            # masses from nominal): uniform 0..payload_max, inertia scaled
            # with mass (fixed geometry). 0 kg = camera off; welded body, so
            # zero mass is numerically safe.
            mp = self.np_random.uniform(0.0, self.payload_max)
            self.model.body_mass[self._payload_bid] = mp
            self.model.body_inertia[self._payload_bid] = \
                self._nom_inertia[self._payload_bid] * (mp / _PAYLOAD_REF)
        # the masses are final: this reset's draws, or a caller's edits of the built env (the card's robot plant)
        refresh_subtree_mass(self.model)
        if self._room is not None:
            # this episode's room (#419; env_mjx draws one per env in domain_randomize): the literal one without
            # domain_rand
            vals = (self._room.draw(self.np_random.uniform(size=(self._room.n_obj, self._room.N_U)))
                    if self.domain_rand else self._room_nom)
            for a, v in zip(self._room_fields(), vals):
                a[self._room.gids] = v.reshape((-1,) + a.shape[1:])
            if self._rs is not None:
                import range_sensor as _rs
                self._rs_tab = _rs.world_table(self.model)       # the ray sees this episode's room
        if self.terrain_amplitude > 0 and self._mosaic is None:
            self._generate_terrain()   # before mj_resetData; CPU collisions read it live
        mujoco.mj_resetData(self.model, self.data)
        self._recover_ep = False
        self._recovered = True
        self._stand_streak = 0.0       # mirrors State.stand_streak
        self._rise_t0 = 0.0            # rise-phase offset (mirrors State.rise_t0)
        if self.ext_cmd and self.recover_mix > 0:
            self._recover_ep = bool(self.np_random.uniform()
                                    < self.recover_mix)
            self._recovered = not self._recover_ep
        if self.getup or self._recover_ep:
            # start-state draw. Recovery episodes use recover_start_mix
            # (ragdoll/kneel/squat/sit/catch); getup mode uses getup_start_mix
            # (ragdoll/kneel/squat -- reverse curriculum, mirrors sim/mjx).
            # Poses mirror sim/mjx/_fallen_data exactly.
            kind = "ragdoll"
            if self._recover_ep:
                mix = tuple(self.recover_start_mix) + (0.0,) * 5
            else:
                mix = tuple(self.getup_start_mix) + (0.0,) * 5
            # pure ragdoll draws NO random number, so a (1,0,0) getup eval
            # keeps the exact pre-getup_start_mix RNG stream (old referee
            # numbers stay comparable)
            u = 0.0 if mix[0] >= 1.0 else float(self.np_random.uniform())
            if u < mix[0]:
                kind = "ragdoll"
            elif u < mix[0] + mix[1]:
                kind = "kneel"
            elif u < mix[0] + mix[1] + mix[2]:
                kind = "squat"
            elif u < mix[0] + mix[1] + mix[2] + mix[3]:
                kind = "sit"
            else:
                kind = "catch"
            self.data.qpos[:] = self.model.qpos0
            self.data.qvel[:] = 0.0
            # staged poses settle 1.0 s holding their own pose (getup_v7):
            # at 0.25 s the kneel is mid-bounce at h 0.277, 2 mm above the
            # recovered threshold -- the episode began instantly recovered
            settle_n = 200
            # named-joint pose builders (any hip_yaw joints stay at 0)
            j = np.zeros(self._nq_act)
            if kind == "ragdoll":
                u1, u2, u3 = self.np_random.uniform(size=3)
                tp = 2 * np.pi
                quat = np.array([np.sqrt(u1) * np.cos(tp * u3),
                                 np.sqrt(1 - u1) * np.sin(tp * u2),
                                 np.sqrt(1 - u1) * np.cos(tp * u2),
                                 np.sqrt(u1) * np.sin(tp * u3)])
                joints = np.clip(self._default + self.np_random.uniform(
                    -0.6, 0.6, size=self._nq_act) * self._scale,
                    self._lo, self._hi)
                self.data.qpos[2] = 0.35
                self.data.qpos[3:7] = quat
                self.data.qpos[self._jqpos] = joints
                settle_n = self._getup_settle
            elif kind == "kneel":
                j[self._i_pitch] = -0.2
                j[self._i_knee] = -1.62
                j[self._i_ankle] = -0.6
                self.data.qpos[2] = 0.13
                self.data.qpos[self._jqpos] = np.clip(j, self._lo, self._hi)
                # getup_v7: kneel start == reference stage 1 (high-kneel)
                self._rise_t0 = self.rise_secs / 3.0
            elif kind == "squat":
                j[self._i_pitch] = self._lo[self._legL["hip_pitch"]] + 0.05
                j[self._i_knee] = -1.62
                j[self._i_ankle] = 0.65
                ang = 0.55
                self.data.qpos[2] = 0.10
                self.data.qpos[3:7] = [np.cos(ang / 2), 0, np.sin(ang / 2), 0]
                self.data.qpos[self._jqpos] = np.clip(j, self._lo, self._hi)
            elif kind == "catch":      # v6/v7: harvested RSI bank state
                z = self._catch_states
                row = int(self.np_random.integers(z["qpos"].shape[0]))
                self.data.qpos[:] = z["qpos"][row]
                self.data.qvel[:] = z["qvel"][row]
                settle_n = 0           # momentum IS the start state
                self._rise_t0 = (float(z["t0"][row]) if "t0" in z.files
                                 else self.rise_secs / 3.0)
            else:                      # sit: torso UP, waist 90 deg, legs
                j[self._i_pitch] = -1.57   # out front, feet splayed apart
                j[self._i_knee] = -0.09    # (mirrors sim/mjx)
                j[self._legL["hip_roll"]] = 0.10
                j[self._legR["hip_roll"]] = -0.10
                self.data.qpos[2] = 0.08
                self.data.qpos[self._jqpos] = np.clip(j, self._lo, self._hi)
            # getup_v7: staged poses settle holding their OWN pose (mirrors
            # sim/mjx _settle ctrl arg) -- under stand-drive the kneel start
            # settled to h 0.28 > the recovered threshold, so every kneel
            # episode began recovered=1 and trained nothing
            self.data.ctrl[:] = (self._to_servo(np.clip(j, self._lo, self._hi))
                                 if kind in ("kneel", "squat", "sit")
                                 else self._sdefault)
            for _ in range(settle_n):
                mujoco.mj_step(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
        else:
            # small noise so the policy can't memorize one trajectory
            self.data.qpos[:] = self.model.qpos0
            self.data.qpos[self._sqpos] += self.np_random.uniform(
                -0.03, 0.03, size=self._n_servo)
            if self._mosaic is not None:
                # mosaic spawn: per-episode roughness = per-episode location
                # (mirrors sim/mjx _terrain_spawn; margins keep the episode
                # on the field, z rides the local ground)
                sx = self.np_random.uniform(-0.5, 4.0)
                sy = self.np_random.uniform(-2.0, 2.0)
                self.data.qpos[0] += sx
                self.data.qpos[1] += sy
                self.data.qpos[2] += self._ground_z(sx, sy)
            if self._world_spawn is not None:
                # world spawn (#419; mirrors sim/mjx _world_spawn): a spawn cell, a point in it, a heading
                pts, cell = self._world_spawn
                k = int(self.np_random.integers(len(pts)))
                j = self.np_random.uniform(-0.5 * cell, 0.5 * cell, size=2)
                yaw = self.np_random.uniform(-np.pi, np.pi)
                xy = pts[k] + j
                if self._room is not None and self.domain_rand:
                    # a varied room: the first of the tries that keeps ROOM_CLEAR from it (env_mjx mirror)
                    n = self._room.TRIES - 1
                    cand = np.concatenate([xy[None], pts[self.np_random.integers(len(pts), size=n)]
                                           + self.np_random.uniform(-0.5 * cell, 0.5 * cell, size=(n, 2))])
                    m = self.model
                    xy = cand[int(self._room.pick(self._room.clearance(cand, m.geom_pos, m.geom_quat,
                                                                       m.geom_size)))]
                self.data.qpos[0] += xy[0]
                self.data.qpos[1] += xy[1]
                q = self.data.qpos[3:7].copy()
                mujoco.mju_mulQuat(self.data.qpos[3:7], np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]), q)
            self.data.qvel[:] = self.np_random.uniform(-0.02, 0.02, size=self.model.nv)
            self.data.ctrl[:] = self._sdefault
            mujoco.mj_forward(self.model, self.data)
        self._prev_action[:] = 0.0
        # recovery height ratchet: episode-best torso height (mirrors sim/mjx
        # State.best_h; only NEW height above this pays while down)
        self._best_h = float(self.data.qpos[2])
        # heading integrator reference (mirrors sim/mjx State.head_ref)
        q = self.data.qpos[3:7]
        self._head_ref = float(np.arctan2(
            2 * (q[0] * q[3] + q[1] * q[2]),
            1 - 2 * (q[2] * q[2] + q[3] * q[3])))
        # action-latency buffer: past ctrl targets, applied `action_latency` steps late
        self._ctrl_buf = [self._sdefault.copy()
                          for _ in range(self.action_latency + 1)]
        # sub-step latency: per-episode draw (only draws RNG when enabled, so
        # disabled runs consume the identical random stream as before) and the
        # target that was in force before this control step (= stand at reset)
        if self.latency_ms_max is not None:
            self._lat_ms_ep = float(self.np_random.uniform(self.latency_ms,
                                                           self.latency_ms_max))
        else:
            self._lat_ms_ep = self.latency_ms
        if self.backlash_deg_max is not None:
            self._lash_rad = np.deg2rad(float(self.np_random.uniform(
                self.backlash_deg, self.backlash_deg_max)))
        if self.roll_lash_deg_max is not None:
            self._roll_lash_rad = float(np.deg2rad(self.np_random.uniform(
                self.roll_lash_deg, self.roll_lash_deg_max)))
        if self.zero_offset_deg > 0.0 and self.domain_rand:
            # a DR term: off with domain_rand, so the golden obs vectors
            # (gen_obs_spec, DR off) stay a pure function of scripted inputs
            self._zero_off = np.deg2rad(self.np_random.uniform(
                -self.zero_offset_deg, self.zero_offset_deg, self._n_servo))
            if self.zero_offset_rock_deg > 0.0:
                # #417 R11: the per-leg tilt on a share of the episodes (both numbers drawn every
                # episode, so the stream after it does not depend on the outcome; only drawn when on)
                u = float(self.np_random.uniform())
                r = float(self.np_random.uniform(-self.zero_offset_rock_deg, self.zero_offset_rock_deg))
                self._rock_r = r if u < self.zero_offset_rock_prob else 0.0
                if u < self.zero_offset_rock_prob:
                    self._zero_off = rock_apply(self._zero_off, np.deg2rad(r), rock_layout(self._servo_names),
                                                np.deg2rad(ROCK_CLIP_DEG))
        else:
            self._zero_off = None
        if self._crouch_dr:
            # per-episode crouch-command draw (SIL finding #2). Drawn HERE,
            # with the other per-episode DR draws and before _sample_command()
            # consumes it; only draws RNG when the feature is on, so default
            # runs keep their exact random streams.
            self._cmd_crouch = float(self.np_random.uniform(
                *self.cmd_crouch_range))
        self._last_target = self._sdefault.copy()
        self._shaft = None
        self._air_time[:] = 0.0
        self._last_air[:] = 0.0
        self._swing_peak[:] = 0.0
        self._march_cur[:] = 0.0
        self._march_last[:] = 0.0
        self._servo_tau[:] = 0.0
        self._cross_t = None    # dash: time the torso first crossed dash_distance
        self._stand_t = None    # dash_stop: start of the current standstill
        if self.command_mode:
            self._sample_command()
        if self._recover_ep:
            # recovery episode: stand command pinned for the whole episode
            self._cmd = np.array([0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
            self._cmd_next = 10 ** 9
            self._traj_on = 0.0
        if self.ext_cmd:
            # per-episode air-circle parameters (mirrors sim/mjx _draw_traj)
            rad = float(self.np_random.uniform(*self.traj_radius))
            per = float(self.np_random.uniform(*self.traj_period))
            omega = (2 * np.pi / per) * (1.0 if self.np_random.uniform() < 0.5
                                         else -1.0)
            self._traj = np.array([rad, omega,
                                   float(self.np_random.uniform(0, 2 * np.pi))])
        # IMU DR: per-episode mounting misalignment (small random rotation) and
        # gyro bias, BNO085-class magnitudes scaled by imu_noise. Only draws
        # RNG when enabled, so other runs keep their exact random streams.
        if self.imu_obs and self.domain_rand and self.imu_noise > 0.0:
            ang = self.np_random.normal(0.0, np.deg2rad(self.imu_mount_deg)) * self.imu_noise
            ax = self.np_random.normal(size=3)
            ax /= np.linalg.norm(ax) + 1e-9
            k = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]],
                          [-ax[1], ax[0], 0]])
            self._imu_R = np.eye(3) + np.sin(ang) * k + (1 - np.cos(ang)) * k @ k
            self._imu_gyro_bias = (self.np_random.uniform(-0.03, 0.03, 3)
                                   * self.imu_noise)
        if self._wr_K is not None:
            import walk_ref_analytic as _wra
            self._wref = _wra.wref_init(n=_wra.wref_n(self._wr_K))   # stand, the command filter at 0, feedback unseeded
            self._wr_q = None
        if self._rs is not None:
            # the range sensor's episode (#417 section 28): its own stream, reseeded from the reset's seed (a reset
            # without one continues it); the tilt error and bias drawn under domain_rand; nothing delivered yet
            import range_sensor as _rs
            if seed is not None:
                self._rs_rng = np.random.default_rng((int(seed), _rs.SALT))
            u = self._rs_rng.random(2)
            self._rs_s = _rs.init_state(self._rs, float(u[0]), float(u[1]), self.domain_rand)
            self._rs_deliv = self._rs_s[:_rs.n_rays(self._rs)].copy()
        self._step_i = 0
        if self.command_mode:
            self._slew_begin()
        self._phase_cmd()
        if self.gait_clock:
            self._gait_freq = float(self.np_random.uniform(*self.gait_freq_range))
            self._gait_phase = float(self.np_random.uniform(-np.pi, np.pi))
        self._lag_y = None                    # re-seed the act-lag cascade
        self._chain0 = None                   # chain seed: taken on the first step
        self._shp_y = None                    # re-seed the firmware shaper
        self._lim = None                      # ... and the motion limiter
        if self.stance_trim:
            import trim_kernel as _tk
            (a, b), (c, e) = self._trim_T_rng
            self._trim = _tk.trim_init((), float(np.radians(self.np_random.uniform(a, b))),
                                       float(np.radians(self.np_random.uniform(c, e))))
        if self.act_lag_dr_max is not None:
            self._act_lag_ep = float(self.np_random.uniform(self.act_lag_hz,
                                                            self.act_lag_dr_max))
        else:
            self._act_lag_ep = self.act_lag_hz
        self._act_hist = None                 # re-seed the dead-time ring
        if self.dq_obs_window is not None:
            lo, hi = self.dq_obs_window
            # drawn last, so every other draw keeps its stream
            self._dq_win = lo if lo == hi else int(self.np_random.integers(lo, hi + 1))
        if self._ser_c is not None:
            # roll series spring: k per role (L and R share it; per side, each side its own),
            # uniform in k; a fixed k draws nothing. After every other draw, so they keep their
            # streams.
            # (the roles from the spec as it is now: a harness may set roll_series_k after init)
            self._ser_roles = roll_series_role_names(self.roll_series_k)
            self._ser_role = roll_series_roles(self._servo_names,
                                               self._ser_roles is ROLL_SERIES_SIDE_ROLES)
            c = np.zeros(len(self._ser_roles))
            for r, role in enumerate(self._ser_roles):
                if role in self.roll_series_k:
                    lo, hi = self.roll_series_k[role]
                    c[r] = 1.0 / (lo if lo == hi else float(self.np_random.uniform(lo, hi)))
            self._ser_c = np.where(self._ser_role >= 0, c[np.maximum(self._ser_role, 0)], 0.0)
            self._ser_defl = np.zeros(self._n_servo)
            self._ser_dq = np.zeros(self._n_servo)
        self._rp_h = None
        if self.roll_play_deg is not None:
            # roll play: a half-width per joint, uniform in the role's range (a fixed range
            # draws nothing), after every other draw so they keep their streams. The shaft
            # starts on the link (offset 0).
            if self._servo is None:
                raise ValueError("roll_play_deg needs actuator_model='sts3215'")
            if self.roll_series_k is not None:
                raise ValueError("roll_play_deg and roll_series_k: set one")
            lo, hi = roll_play_bounds(self.roll_play_deg, self._servo_names)
            h = lo.copy()
            for i in np.flatnonzero(hi > lo):
                h[i] = float(self.np_random.uniform(lo[i], hi[i]))
            self._rp_h = h
            self._rp_off = np.zeros(self._n_servo)
            self._rp_dq = np.zeros(self._n_servo)
        self._fs_theta = None
        if self.footoff_sag is not None:
            # foot-off sag: the preload per stance side, uniform in its range (a fixed value
            # draws nothing), after every other draw so they keep their streams; the springs
            # start relaxed
            if self._servo is None:
                raise ValueError("footoff_sag needs actuator_model='sts3215'")
            th = np.zeros(2)
            for i, s_ in enumerate("LR"):
                if s_ in self.footoff_sag:
                    lo, hi = self.footoff_sag[s_]
                    th[i] = lo if lo == hi else float(self.np_random.uniform(lo, hi))
            self._fs_theta = self._fs_gain * np.deg2rad(th)
            self._fs_defl = np.zeros(self._n_servo)
            self._fs_dq = np.zeros(self._n_servo)
            self._fs_shift = np.zeros(self._n_servo)
        self._sag_r = None
        if self.supply_sag_ohm is not None:
            # supply sag: R uniform in its range (a fixed R draws nothing), after every other
            # draw so they keep their streams; the supply starts unloaded
            lo, hi = self.supply_sag_ohm
            self._sag_r = lo if lo == hi else float(self.np_random.uniform(lo, hi))
            self._sag_s = 1.0
            self._sag_s_run = 1.0
            self._sag_i = 0.0
        self._th_t = None
        if self.servo_thermal is not None:
            # servo temperature: the start per servo, uniform in its range (a fixed value draws
            # nothing), after every other draw (the sag's too) so they keep their streams
            lo, hi = self.servo_thermal
            self._th_start(np.full(self._n_servo, lo) if lo == hi
                           else self.np_random.uniform(lo, hi, self._n_servo))
        if self._adt_lo is not None:
            # per-servo-type dead time: each servo's ticks uniform over lo..hi (env_mjx
            # _draw_act_delay); a fixed range draws nothing. After every other draw, so they
            # keep their streams.
            d = self._adt_lo.copy()
            for i in np.flatnonzero(self._adt_hi > self._adt_lo):
                d[i] = int(self.np_random.integers(self._adt_lo[i], self._adt_hi[i] + 1))
            self._act_delay_type = d
        self._dq_qhist_seed()
        if self.obs_hist_len > 1:
            self._obs_hist = []
            first = self._obs()                # frame only (hist empty)
            self._obs_hist = [first.copy()
                              for _ in range(self.obs_hist_len - 1)]
        return self._obs(), {}

    def _trim_walking(self):
        """The trim runs while a walk or a lift is commanded (the gait clock's own moving / lifted gate)."""
        c = self._cmd
        if c is None or not self.gait_clock:
            return False
        b = self.cmd_stand_band
        if self.ext_cmd:
            return bool(abs(c[0]) > b or abs(c[1]) > b or abs(c[2]) > b or abs(c[4]) > 0.5)
        return bool(abs(c[0]) > b or abs(c[1]) > b)

    def _stance_trim(self, target):
        """One control tick of the firmware's stance trim (sim/trim_kernel.py) on the servo targets: the
        roll is the torso's as the IMU reads it at the start of the tick, the phase the clock's now."""
        import trim_kernel as _tk
        up = _tk.up_from_quat(self.data.qpos[3:7])
        if self.imu_obs:
            up = self._imu_R @ up
        roll = -float(np.arcsin(np.clip(up[1], -1.0, 1.0)))
        self._trim, hl, hr = _tk.trim_step(self._trim, roll, self._gait_phase, self._trim_walking(),
                                           self.control_dt)
        target = target.copy()
        target[self._sname2i["L_hip_roll"]] += float(hl)
        target[self._sname2i["R_hip_roll"]] += float(hr)
        return target

    def _walk_ref_tick(self):
        """the analytic walking reference's tick (walk_ref; mirror of env_mjx _walk_ref_tick): its
        state advanced at the command and the clock as they stand before this tick's action, the
        12 targets in policy order into _wr_q"""
        import trim_kernel as _tk
        import walk_ref_analytic as _wra
        up = _tk.up_from_quat(self.data.qpos[3:7])
        gyro = np.asarray(self.data.qvel[3:6], dtype=np.float64)
        if self.imu_obs:
            up = self._imu_R @ up
            gyro = gyro + self._imu_gyro_bias
        arm = self._wref_arm(self._wref_arm_idx()) if self._wr_K.get("v3") else None
        if self._wr_K.get("v8"):
            # v8: + the range readings delivered this tick (#417 section 28)
            self._wref, q = _wra.wref_step(self._wr_K, self._wref, np.asarray(self._cmd[:3], dtype=np.float64),
                                           self._gait_phase, self._gait_freq, up, gyro, self.control_dt,
                                           self.walk_ref_feedback, arm=arm, legerr=self._wref_legerr(),
                                           rng=np.asarray(self._rs_deliv, dtype=np.float64))
        elif self._wr_K.get("v6"):
            self._wref, q = _wra.wref_step(self._wr_K, self._wref, np.asarray(self._cmd[:3], dtype=np.float64),
                                           self._gait_phase, self._gait_freq, up, gyro, self.control_dt,
                                           self.walk_ref_feedback, arm=arm, legerr=self._wref_legerr())
        else:
            self._wref, q = _wra.wref_step(self._wr_K, self._wref, np.asarray(self._cmd[:3], dtype=np.float64),
                                           self._gait_phase, self._gait_freq, up, gyro, self.control_dt,
                                           self.walk_ref_feedback, arm=arm)
        self._wr_q = q[self._wr_idx]

    def _wref_legerr(self):
        """v6's stand calibration input (#417 section 24): the six pitch-chain servos' (CAL_LEG_JOINTS) goal less
        their reading, in the firmware's frame -- the goal in force (the served set point less the calibration
        offset) less the encoder reading (_wref_arm's law). Mirror of env_mjx _wref_legerr"""
        import walk_ref_analytic as _wra
        idx = np.array([self._sname2i[n] for n in _wra.CAL_LEG_JOINTS])
        goal = np.asarray(self._last_target[idx], dtype=np.float64)
        if self._zero_off is not None:
            goal = goal - self._zero_off[idx]
        return goal - self._wref_arm(idx)

    def _wref_arm_idx(self):
        """the servo indices of the arm servos (L shoulder, R shoulder, L elbow, R elbow): the analytic
        reference v3's wall signal"""
        import walk_ref_analytic as _wra
        try:
            return np.array([self._sname2i[n] for n in _wra.WREF_ARM_SERVOS])
        except KeyError:
            raise ValueError(f"walk_ref analytic3 reads the arm servos {_wra.WREF_ARM_SERVOS}: this plant "
                             "lacks some") from None

    def _wref_arm(self, idx):
        """the servos idx's angles as the firmware reads them: the joint less the calibration offset,
        at encoder ticks (the observation's law for the policy joints; mirror of env_mjx _wref_arm)"""
        q = np.asarray(self.data.qpos[self._jq0 + idx], dtype=np.float64)
        if self._zero_off is not None:
            q = q - self._zero_off[idx]
        if self.quantize_ticks:
            q = self._quant_angle(q, self._tick_dir[idx], self._tick_ctr[idx])
        return q

    def _range_tick(self):
        """the forward range sensor's tick (#417 section 28; mirror of env_mjx _range_tick): a reading measured at
        the tick's start pose into the state, the previous one delivered (_rs_deliv)"""
        import range_sensor as _rs
        nr = _rs.n_rays(self._rs)
        n01 = self._rs_rng.standard_normal(nr)
        u01 = self._rs_rng.random(nr)
        self._rs_s, self._rs_deliv = _rs.step(self._rs, self._rs_tab, self._rs_s,
                                              np.asarray(self.data.qpos[:7], dtype=np.float64), n01, u01)

    # one step's servo goals from the firmware itself (set_firmware_goal), else None
    _fw_goal = None

    def set_firmware_goal(self, goal_rad, speed_rad_s):
        """The next step() serves these goals -- one per actuated servo (_servo_names order), as the
        firmware wrote them on the bus -- in place of everything this env does between the action and
        the bus: the action map, a reference, the shaper, the trim, the limiter and the tick rounding.
        speed_rad_s: the goal speeds of the same write, used where the env models them
        (goal_speed_slew). The SIL's direct path (sim/sil/harness.py)."""
        self._fw_goal = (np.array(goal_rad, dtype=np.float64), np.array(speed_rad_s, dtype=np.float64))

    # the next step()'s action carries targets the firmware's own shaper made (set_firmware_shaped)
    _fw_shaped = False

    def set_firmware_shaped(self):
        """The next step() leaves out this env's model of the firmware shaper (fw_shaper_hz): its action
        is the firmware's shaped goal turned back into an action, and the robot has one shaper. All the
        rest (trim, limiter, goal ticks, goal speed) acts as it does. The SIL's action path
        (sim/sil/harness.py)."""
        self._fw_shaped = True

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        fw_goal, self._fw_goal = self._fw_goal, None
        fw_shaped, self._fw_shaped = self._fw_shaped, False
        if self._rs is not None:
            self._range_tick()
        if self._wr_K is not None:
            self._walk_ref_tick()
        # policy targets onto the servo vector (held joints at their hold);
        # everything downstream is per servo
        target = self._to_servo(self._action_to_ctrl(action))
        if self._chain0 is None:
            # the pose the servo chain starts from (env_mjx seeds at reset; the first
            # step's q IS the reset state)
            if self.seed_chain_at_q:
                self._chain0 = np.asarray(self.data.qpos[self._sqpos], dtype=np.float64).copy()
                self._last_target = self._chain0.copy()
            else:
                self._chain0 = np.asarray(self._sdefault, dtype=np.float64)
        if self.fw_shaper_hz > 0.0 and not fw_shaped:
            # the firmware shaper, then the goal ticks (mirror of env_mjx step)
            if self._shp_y is None:
                self._shp_y = np.stack([self._chain0] * 3)
            ks = 1.0 - np.exp(-2.0 * np.pi * self.fw_shaper_hz * self.control_dt)
            self._shp_y[0] += ks * (target - self._shp_y[0])
            self._shp_y[1] += ks * (self._shp_y[0] - self._shp_y[1])
            self._shp_y[2] += ks * (self._shp_y[1] - self._shp_y[2])
            target = self._shp_y[2].copy()
        if self.stance_trim:
            target = self._stance_trim(target)
        if self.fw_limit is not None:
            # the firmware motion limiter, after the shaper (mirror of env_mjx step)
            if self._lim is None:
                import fw_limit as _fwl
                self._lim = _fwl.MotionLimiter(self.fw_limit, dt=self.control_dt)
                self._lim.reset(np.asarray(self._sdefault, dtype=np.float64))
            target, self._lim_vel = self._lim(target)
        if (self.fw_shaper_hz > 0.0 or self.fw_limit is not None) and self.quantize_ticks:
            target = self._quant_angle(target)
        if fw_goal is not None:
            target = fw_goal[0]
        goal_written = target          # what the SYNC WRITE carries (goal_speed_slew's goal)
        dvec = (self._act_delay_vec if self._adt_lo is None
                else self._act_delay_vec + self._act_delay_type)
        nd = int(dvec.max())
        if nd > 0:
            # servo dead time: serve the target from act_delay_ticks (+ the actuator's
            # act_delay_extra, + its per-type draw) ago, BEFORE the lag cascade -- matching
            # env_mjx's act_hist order
            if self._act_hist is None:
                self._act_hist = [self._chain0.copy()] * nd
            self._act_hist.append(target.astype(np.float64))
            hist = np.stack(self._act_hist)              # oldest first, newest (this tick) last
            target = hist[nd - dvec, np.arange(hist.shape[1])]
            self._act_hist.pop(0)
        if self._act_lag_ep > 0.0:
            # action-chain lag (3 cascaded first-order stages, the firmware C2
            # shaper's structure) BEFORE quantization, matching env_mjx and
            # the deploy path's shaper -> angleToSteps order
            if self._lag_y is None:
                # seeded with the default pose, matching env_mjx reset
                self._lag_y = np.stack(
                    [self._chain0] * 3)
            k = 1.0 - np.exp(-2.0 * np.pi * self._act_lag_ep * self._act_lag_scale * self.control_dt)
            self._lag_y[0] += k * (target - self._lag_y[0])
            if self.act_lag_stages == 1:
                # the servo's own first-order rise (env_mjx act_lag_order 1; the shaper is
                # modelled above); all three rows carry it, as env_mjx's lag_y
                self._lag_y[1] = self._lag_y[0]
                self._lag_y[2] = self._lag_y[0]
            else:
                self._lag_y[1] += k * (self._lag_y[0] - self._lag_y[1])
                self._lag_y[2] += k * (self._lag_y[1] - self._lag_y[2])
            target = self._lag_y[2].copy()
        if (self.quantize_ticks and fw_goal is None
                and not (self.fw_shaper_hz > 0.0 or self.fw_limit is not None)):
            # the firmware writes INTEGER goal ticks (SYNC WRITE), so the
            # servo never sees the float target -- quantize before the
            # actuator path (latency buffer, PD, backlash) touches it
            target = self._quant_angle(target)
        if self.action_latency:                       # apply a delayed target
            self._ctrl_buf.append(target)
            target = self._ctrl_buf.pop(0)
        self.data.ctrl[:] = target

        # Random shove: apply a horizontal force to the torso for this control
        # step (models an unexpected push -- key for a robust real-world gait).
        self.data.xfrc_applied[self._torso_bid, :] = 0.0
        if self.push_kick:
            # velocity-kick perturbation (plan v2, Playground style)
            if self.np_random.uniform() < self.push_prob:
                ang = self.np_random.uniform(0, 2 * np.pi)
                mag = float(self.np_random.uniform(*self.kick_range))
                self.data.qvel[0] += mag * np.cos(ang)
                self.data.qvel[1] += mag * np.sin(ang)
        elif self.push_force and self.np_random.uniform() < self.push_prob:
            ang = self.np_random.uniform(0, 2 * np.pi)
            self.data.xfrc_applied[self._torso_bid, 0] = self.push_force * np.cos(ang)
            self.data.xfrc_applied[self._torso_bid, 1] = self.push_force * np.sin(ang)

        # Sub-step latency: the first lat_k substeps still run on the previous
        # control target (lat_k = 0 when the feature is off -> path identical).
        lat_k = 0
        if self._lat_ms_ep > 0.0 or self.latency_jitter_ms > 0.0:
            ms = self._lat_ms_ep
            if self.latency_jitter_ms > 0.0:
                ms += self.np_random.uniform(-self.latency_jitter_ms,
                                             self.latency_jitter_ms)
            ms = float(np.clip(ms, 0.0, self.control_dt * 1000.0))
            lat_k = min(int(round(ms / (self.sim_dt * 1000.0))), self.n_substeps)

        if self._zero_off is not None:
            target = target + self._zero_off  # the servo serves the PHYSICAL target (env_mjx parity)
        v_goal = None
        if self.goal_speed_slew:
            # obs::goalSpeedSteps from the written goal and the PRESENT position (the firmware's
            # last feedback = the joint at the start of this tick, as the encoder reads it), rad/s
            # (mirror of env_mjx fw_goal_speed)
            q_now = np.asarray(self.data.qpos[self._sqpos], dtype=np.float64).copy()
            if self._ser_c is not None:
                q_now = q_now + self._ser_defl      # the feedback is the shaft's
            if self._rp_h is not None:
                q_now = q_now + self._rp_off        # the feedback is the shaft's
            if self._fs_theta is not None:
                q_now = q_now + self._fs_defl       # the feedback is the shaft's
            zo = 0.0 if self._zero_off is None else self._zero_off
            gap = np.abs(goal_written + zo - q_now)
            v_goal = np.clip(_GOAL_SPEED_HEADROOM * gap / self.control_dt,
                             _GOAL_SPEED_FLOOR * _TICK_RAD, _GOAL_SPEED_MAX * _TICK_RAD)
            if self.fw_limit is not None:
                # obs::limitGoalSpeedSteps: the policy joints' goal speed is the LIMITED velocity
                # x 1.25 (integer steps/s); held servos keep the gap law
                import fw_limit as _fwl
                v_lim = _fwl.goal_speed_steps(np.asarray(self._lim_vel)) * _TICK_RAD
                if self._all_pol:
                    v_goal = v_lim
                else:
                    v_goal[self._pi] = v_lim[self._pi]
            if fw_goal is not None:
                v_goal = fw_goal[1]
            # where the slewed set point ends this tick (the next tick ramps on from there)
            t_end = (self.n_substeps - lat_k) * self.sim_dt
            served_end = self._last_target + np.clip(target - self._last_target,
                                                     -v_goal * t_end, v_goal * t_end)
        x_before = float(self.data.qpos[0])
        if self._rp_h is not None:
            rp_off0 = self._rp_off.copy()
        if self._fs_theta is not None:
            # foot-off sag: this tick's spring rest angles from the feet's load shares now
            self._fs_shift = footoff_sag_shift(self._fs_theta, self._footoff_share(),
                                               self._fs_side, self._fs_sign, self._fs_part)
        if self._zone_fr is not None:
            # the friction of the floor zone under each sole pad, held for the tick (#419)
            zf, fr = self._zone_fr, self.model.geom_friction
            fr[zf.pads, 0], fr[self._floor_gid, 0] = zf.slides(
                self._zone_mu, self.data.geom_xpos[zf.pads, :2], self._zone_out)
        for i in range(self.n_substeps):
            if v_goal is not None:
                # the set point slews from the last one at the goal speed (latency: held first)
                t_i = max(i - lat_k + 1, 0) * self.sim_dt
                cur = self._last_target + np.clip(target - self._last_target,
                                                  -v_goal * t_i, v_goal * t_i)
            else:
                cur = self._last_target if i < lat_k else target
            if self._servo is not None:
                # PD on the commanded angle, clamped each substep to the
                # DC-motor torque-speed envelope (linear stall -> no-load).
                kp, kd, stall, w0 = self._servo
                # per-servo gains: reference x static profile (env_mjx
                # parity; the profile is all ones unless configured)
                kp = kp * self._kp_prof
                kd = kd * self._kd_prof
                if self._ser_c is not None:
                    # roll series spring, quasi-static (massless shaft): the link sees
                    # the servo PD in series with k, gains x k/(kp+k) = 1/(1+kp/k)
                    x_ser = 1.0 / (1.0 + kp * self._ser_c)
                    kp = kp * x_ser
                    kd = kd * x_ser
                if self._fs_theta is not None:
                    # foot-off sag springs (quasi-static, as the roll series spring) on the
                    # hip and ankle rolls: gains x k/(kp+k)
                    x_fs = np.where(self._fs_mask > 0, self._fs_k / (kp + self._fs_k), 1.0)
                    kp = kp * x_fs
                    kd = kd * x_fs
                stall = stall * self._stall_prof
                w0 = w0 * self._w0_prof
                if self._sag_r is not None:
                    # supply sag: the envelope at this substep's supply (scale V/V0)
                    stall = stall * self._sag_s
                    w0 = w0 * self._sag_s
                    self._sag_s_run = self._sag_s
                q = self.data.qpos[self._sqpos]
                qd = self.data.qvel[self._sqvel]
                cap = stall * np.clip(1.0 - np.abs(qd) / w0, 0.0, 1.0)
                free = None
                if self._play_rad > 0.0:
                    # play model: a massless output shaft tracks the command
                    # at up to the no-load speed; the link is pushed only
                    # when it sits outside the shaft's +/-h free band, and
                    # inside it the servo neither drives nor damps it.
                    if self._shaft is None:
                        self._shaft = q.copy()
                    lim = w0 * self.sim_dt
                    self._shaft = self._shaft + np.clip(cur - self._shaft, -lim, lim)
                    e = self._shaft - q
                    err = np.sign(e) * np.maximum(np.abs(e) - self._play_h, 0.0)
                    free = (err == 0.0) & (self._play_h > 0.0)
                else:
                    err = cur - q
                if self._rp_h is not None:
                    # roll play beyond the encoder (roll_play_substep): the PD acts on the
                    # shaft, and on the link only through the band edge it is held at
                    rp = self._rp_h > 0.0
                    rp_eng, rp_sg, shaft = roll_play_substep(
                        cur, q, q + self._rp_off, self._rp_h,
                        w0 * self.sim_dt if self._torque_on else 0.0)
                    err = np.where(rp, cur - shaft, err)
                if self._fs_theta is not None:
                    # the spring's rest angle is shifted by the preload (link side)
                    err = err + self._fs_shift
                if self._lash_rad > 0.0 or self._roll_lash_rad > 0.0:
                    # gear backlash: +/-lash/2 deadzone on the position error
                    # (inside the lash the output gear floats -- no P torque);
                    # the roll joints add their own downstream play
                    err = np.sign(err) * np.maximum(
                        np.abs(err) - 0.5 * (self._lash_rad
                                             + self._roll_lash_rad * self._roll_mask), 0.0)
                self._servo_tau = np.clip(kp * err - kd * qd, -cap, cap)
                if free is not None:
                    self._servo_tau = np.where(free, 0.0, self._servo_tau)
                if self._rp_h is not None:
                    # a contact pushes only: inside the band, or a servo pulling away from
                    # the edge, leaves the link free (no drive, no damping)
                    self._servo_tau = np.where(
                        rp, np.where(rp_eng, rp_sg * np.maximum(rp_sg * self._servo_tau, 0.0),
                                     0.0), self._servo_tau)
                if not self._torque_on:      # released servos: limp, no hold
                    self._servo_tau = np.zeros(self._n_servo)
                if self._th_t is not None:
                    # over temperature: a cut-off servo is limp (and draws nothing); the rest heat
                    self._servo_tau = np.where(self._th_off, 0.0, self._servo_tau)
                    self._th_q = self._th_q + thermal_kernel.heat(self._servo_tau, self._th_consts)
                if self._sag_r is not None:
                    # this substep's bus current sets the next substep's supply (supply_sag)
                    self._sag_s, self._sag_i = supply_sag.sag_step(
                        self._servo_tau, qd, self._sag_s, self._sag_r, self.supply_voltage,
                        self._sag_elec)
                self.data.qfrc_applied[self._sqvel] = self._servo_tau
            elif lat_k or v_goal is not None:
                # ideal position actuators read data.ctrl -- hold the previous
                # target for the first lat_k substeps, then switch (or slew)
                self.data.ctrl[:] = cur
            mujoco.mj_step(self.model, self.data)
            if self._servo is not None and self._rp_h is not None:
                # the shaft stays where it is while the link moves on, and is pushed along
                # where the link reaches the band edge
                self._rp_off = np.where(rp, np.clip(shaft - self.data.qpos[self._sqpos],
                                                    -self._rp_h, self._rp_h), 0.0)
        self._last_target = target if v_goal is None else served_end
        if self._th_t is not None:
            # servo temperature: one tick at the substeps' mean heat; the cutoff latches
            p = self._th_q / self.n_substeps
            self._th_t, self._th_off = thermal_kernel.thermal_step(
                self._th_t, self._th_off, p, self.control_dt, self._th_consts)
            self._th_q = np.zeros(self._n_servo)
            self._th_psum = self._th_psum + p
            self._th_n += 1
            self._th_peak = np.maximum(self._th_peak, self._th_t)
            self._th_trip_t = np.where(self._th_off & np.isinf(self._th_trip_t),
                                       self._th_n * self.control_dt, self._th_trip_t)
        if self._rp_h is not None:
            # what the encoders read is the shaft (q obs, the dq history); its offset rate
            # joins the link's velocity in the dq obs
            self._rp_dq = (self._rp_off - rp_off0) / self.control_dt
        if self._ser_c is not None:
            # the servo shaft leads the link by the spring's deflection tau/k: what the
            # encoders read (q obs, the dq history) is link + defl
            defl = self._servo_tau * self._ser_c
            self._ser_dq = (defl - self._ser_defl) / self.control_dt
            self._ser_defl = defl
        if self._fs_theta is not None:
            # foot-off sag: the shaft sits at link - rest shift + tau/k (what the encoders read)
            defl = self._fs_mask * (self._servo_tau / self._fs_k - self._fs_shift)
            self._fs_dq = (defl - self._fs_defl) / self.control_dt
            self._fs_defl = defl
        x_after = float(self.data.qpos[0])

        d = self.data
        up_z = float(d.sensordata[self._up_id + 2])
        # height above *local ground* -- on terrain, world z rises/falls with the
        # surface, so the fall check and posture term must be terrain-relative
        # (otherwise walking uphill/downhill falsely terminates). On the flat
        # plane _ground_z() is 0 and this is exactly the original world-z height.
        height = float(d.qpos[2]) - self._ground_z(float(d.qpos[0]), float(d.qpos[1]))

        fwd_vel = (x_after - x_before) / self.control_dt
        # Cap the forward term at target_speed so a lunge/faceplant (a big one-step
        # positive velocity) can't out-earn a steady gait -- the classic exploit.
        cap_speed = self.target_speed
        if (self.dash and self.dash_stop and self._cross_t is None
                and cap_speed is not None):
            # approach taper: the speed cap ramps down over the last 0.7 m
            # before the line, so the policy ARRIVES slow enough that braking
            # to a standstill is a small, discoverable step (a full-sprint
            # arrival makes every brake attempt a fall)
            dist_left = self.dash_distance - float(d.qpos[0])
            cap_speed = cap_speed * float(np.clip(dist_left / 0.7, 0.3, 1.0))
        fwd_term = fwd_vel if cap_speed is None else min(fwd_vel, cap_speed)
        # energy ~ actuator force * joint velocity; action-rate penalizes jitter
        # (under the sts3215 model the MJCF actuators are silent, so use the
        # torque we actually applied)
        force = self._servo_tau if self._servo is not None else d.actuator_force
        energy = float(np.sum(np.abs(force) * np.abs(d.qvel[self._sqvel])))
        action_rate = float(np.sum((action - self._prev_action) ** 2))
        # electrical power draw (W): driven mechanical work + copper losses.
        # Computed always (cheap, reported in info); penalized only if w_power.
        qd_j = np.asarray(d.qvel[self._sqvel])
        power_w = float(np.sum(np.maximum(np.asarray(force) * qd_j, 0.0)
                               + self._K_CU * np.asarray(force) ** 2))

        # dash_stop: once the line is crossed the mission changes -- the primary
        # term flips from "go forward" to "brake to a standstill" (same scale:
        # standing earns what running at the cap earned, so crossing is never
        # disincentivized) and the gait-shaping bonuses below switch off.
        braking = self.dash and self.dash_stop and self._cross_t is not None
        vx_body = wz_rate = 0.0
        if self.command_mode:
            # track the commanded body-frame velocity + yaw rate (exp kernels,
            # legged_gym-style). A zero command makes standing the primary
            # reward -- stopping is practiced continuously, not a terminal
            # event, which is what made the dash_stop objective exploitable.
            qw, qx, qy, qz = d.qpos[3:7]
            yaw = np.arctan2(2 * (qw * qz + qx * qy),
                             1 - 2 * (qy * qy + qz * qz))
            cth, sth = np.cos(yaw), np.sin(yaw)
            vx_body = cth * float(d.qvel[0]) + sth * float(d.qvel[1])
            vy_body = -sth * float(d.qvel[0]) + cth * float(d.qvel[1])
            wz_rate = float(d.qvel[5])
            # kernel widths: sigma 0.5 matches the legged_gym reference
            # exp(-err^2/0.25). The first five command runs used sigma 0.25 --
            # HALF the reference width -- which pays ~nothing (0.003) for
            # attempting to walk from standstill vs 0.24 at reference width.
            # Plausibly the root cause of "stands great, won't walk"
            # (found 2026-07-13 when even a pinned-command walk expert froze).
            march_unload = 0.0
            march_both = 0.0
            if self.getup:
                # recovery primary (matches sim/mjx): height + HEIGHT-GATED
                # uprightness progress, standing bonus (half up, half still).
                # The gate keeps the upright kneel from being an absorbing
                # local optimum (see env_mjx.py / docs/archive/2026-07-to-09-prototype-design-log.md get-up v3).
                planar_g = float(np.hypot(d.qvel[0], d.qvel[1]))
                standing = float((height > 0.85 * self._nominal_h)
                                 and (up_z > 0.9))
                still = float(np.exp(-((planar_g / 0.2) ** 2)))
                up_gate = float(np.clip((height - 0.12) / 0.08, 0.0, 1.0))
                primary = (self.w_recover_h
                           * float(np.clip(height / self._nominal_h, 0.0, 1.0))
                           + self.w_recover_up * 0.5 * (up_z + 1.0) * up_gate
                           + self.stand_bonus * standing * (0.5 + 0.5 * still))
            elif self.ext_cmd:
                # precision tracking (mirrors sim/mjx): joint 2D velocity
                # kernel, yaw kernel, height kernel vs the commanded crouch.
                # cmd_dense = round-2 fix for the precision_v1 do-nothing
                # optimum: dense directional progress under moving commands
                # (see env_mjx.py for the economics).
                sp_cmd = float(np.hypot(self._cmd[0], self._cmd[1]))
                v_kernel = self.w_track_v * float(np.exp(
                    -((vx_body - self._cmd[0]) ** 2
                      + (vy_body - self._cmd[1]) ** 2) / 0.25))
                if self.cmd_dense and sp_cmd > 0.05:
                    v_par = (vx_body * self._cmd[0]
                             + vy_body * self._cmd[1]) / max(sp_cmd, 1e-9)
                    v_term = self.w_track_v * float(np.clip(
                        v_par / max(sp_cmd, 1e-9), -1.0, 1.0))
                else:
                    v_term = v_kernel
                w_term = self.w_track_w * float(np.exp(
                    -((wz_rate - self._cmd[2]) / self.track_w_sigma) ** 2))
                # integrated-heading kernel (mirrors sim/mjx): facing error
                # vs the integrated commanded heading, inside the gated
                # primary like the rate kernel
                ref_now = self._head_ref + float(self._cmd[2]) * self.control_dt
                head_err = float(np.arctan2(np.sin(yaw - ref_now),
                                            np.cos(yaw - ref_now)))
                w_term = w_term + self.w_heading * float(np.exp(
                    -((head_err / 0.25) ** 2)))
                h_gate = (0.3 if (sp_cmd > self.cmd_stand_band
                                  or abs(self._cmd[2]) > self.cmd_stand_band) else 1.0)
                h_norm = float(np.exp(
                    -(((height - self._crouch_h_target(float(self._cmd[3]), self._cmd_is_moving(self._cmd))) / 0.04) ** 2)))
                h_term = self.w_track_h * h_gate * h_norm
                # one-leg geometry pre-reward (mirrors sim/mjx): contact
                # pattern + clearance + swing-foot target kernel
                con_l, con_r = self._foot_contacts()
                lifted = abs(float(self._cmd[4])) > 0.5
                is_r = float(self._cmd[4]) > 0.0
                con_swing = con_r if is_r else con_l
                con_stance = con_l if is_r else con_r
                gid = self._sole_gids[1 if is_r else 0]
                foot_clear = float(d.geom_xpos[gid][2]) - self._sole_z0
                lift_ok = float(lifted and (not con_swing) and con_stance
                                and foot_clear >= self.lift_clear)
                rel_w = d.geom_xpos[gid] - d.xpos[self._torso_bid]
                rel = np.array([cth * rel_w[0] + sth * rel_w[1],
                                -sth * rel_w[0] + cth * rel_w[1], rel_w[2]])
                base = self._foot_rel0[1 if is_r else 0]
                tgt = base + np.array([self._cmd[5], 0.0,
                                       self.lift_height + self._cmd[6]])
                foot_err = float(np.linalg.norm(rel - tgt))
                foot_kernel = float(lifted) * float(np.exp(
                    -((foot_err / self.foot_sigma) ** 2)))
                # tight horizontal foot-under kernel (mirrors sim/mjx)
                d_xy2 = (rel[0] - tgt[0]) ** 2 + (rel[1] - tgt[1]) ** 2
                foot_under = (float(lifted)
                              * float(np.clip(foot_clear / self.lift_clear,
                                              0.0, 1.0))
                              * float(np.exp(-d_xy2 / (0.03 ** 2))))
                # knee-high clearance kernel (mirrors sim/mjx): the fraction
                # of the COMMANDED swing height (lift_height + c6) the swing
                # sole actually reaches, on the correct one-foot contact
                # pattern. Linear (not Gaussian) so a 10 cm target still
                # pays gradient from a 2 cm lift -- the kernel-width lesson.
                # c6 = 0 under a plain balance lift -> "reach lift_height";
                # the knee-high march drives c6 to march_dz.
                tgt_clear = self.lift_height + float(self._cmd[6])
                knee_frac = (float(lifted) * float(not con_swing)
                             * float(con_stance)
                             * float(np.clip(foot_clear
                                             / max(tgt_clear, 1e-6),
                                             0.0, 1.0)))
                # CoM-over-stance-foot kernel (mirrors sim/mjx): pay for
                # keeping the whole-robot CoM planted over the support sole
                # while a lift is commanded (knee-flexion lifts)
                com = d.subtree_com[self._torso_bid]
                stance_gid = self._sole_gids[0 if is_r else 1]
                stance_w = d.geom_xpos[stance_gid]
                com_off = float(np.sqrt((com[0] - stance_w[0]) ** 2
                                        + (com[1] - stance_w[1]) ** 2
                                        + 1e-12))
                com_kernel = float(np.exp(-((com_off / self.com_sigma) ** 2)))
                if self.w_march_unload:
                    march_unload = march_unload_term(
                        com, d.geom_xpos[stance_gid], d.geom_xpos[gid], foot_clear,
                        self.lift_height + float(self._cmd[6]),
                        float(self._traj_on == 4.0 and lifted), np)
                if self.w_march_both:
                    s_m = float(march_unload_term(
                        com, d.geom_xpos[stance_gid], d.geom_xpos[gid], foot_clear,
                        self.lift_height + float(self._cmd[6]), 1.0, np))
                    self._march_cur, self._march_last, march_both = march_both_update(
                        self._march_cur, self._march_last, s_m, float(is_r),
                        float(self._traj_on == 4.0 and lifted), np)
                    march_both = float(march_both)
                # skill-compliance gate (round 4, mirrors sim/mjx): under a
                # skill command the velocity/yaw kernels pay in proportion
                # to the skill being DONE (precision_v3 stood through them)
                crouching = (not lifted) and float(self._cmd[3]) < 0.97
                g_skill = (0.2 + 0.8 * lift_ok) if lifted else 1.0
                if crouching:
                    g_skill = 0.2 + 0.8 * h_norm
                primary = g_skill * (v_term + w_term) + h_term
                if self.recover_mix > 0 and not self._recovered:
                    # down in a recovery episode: height RATCHET is the
                    # primary until the first stand (mirrors sim/mjx --
                    # only NEW height above the episode best pays; static
                    # height income was a do-nothing optimum, getup_v1)
                    planar_g = float(np.hypot(d.qvel[0], d.qvel[1]))
                    standing_r = float((height > 0.85 * self._nominal_h)
                                       and (up_z > 0.9))
                    still = float(np.exp(-((planar_g / 0.2) ** 2)))
                    h_gain = max(height - self._best_h, 0.0)
                    # getup_v8: RELATIVE height income while down (0.6 * h/N,
                    # max 0.5/step < the 0.7 bleed, so do-nothing stays
                    # net-negative) -- v7 descended from the high-kneel to
                    # park at h 0.14 because the one-way ratchet made all
                    # parking spots pay alike; holding HIGH must beat low
                    primary = (200.0 * h_gain
                               + 0.6 * min(height / self._nominal_h, 1.0)
                               + 1.0 * standing_r * (0.5 + 0.5 * still)
                               - 0.7)
            elif self.cmd_dense and self._cmd[0] > 0.05:
                # any forward progress pays immediately, capped at the command
                v_term = self.w_track_v * min(vx_body, self._cmd[0]) / self._cmd[0]
                primary = v_term + self.w_track_w * float(
                    np.exp(-((wz_rate - self._cmd[1]) / self.track_w_sigma) ** 2))
            else:
                v_term = self.w_track_v * float(np.exp(
                    -((vx_body - self._cmd[0]) / 0.5) ** 2))
                primary = v_term + self.w_track_w * float(
                    np.exp(-((wz_rate - self._cmd[1]) / self.track_w_sigma) ** 2))
            reward_time_stop = 0.0
        elif braking:
            planar = float(np.hypot(d.qvel[0], d.qvel[1]))
            cap = 1.0 if self.target_speed is None else self.target_speed
            # sharp ramp: full credit only near standstill, zero above
            # 3x stand_speed -- "slow walking" earns (almost) nothing
            primary = self.w_forward * cap * float(
                np.clip(1.0 - planar / (3.0 * self.stand_speed), 0.0, 1.0))
            reward_time_stop = self.w_time_stop
        else:
            primary = self.w_forward * fwd_term
            reward_time_stop = 0.0
        # gait shaping is for locomotion: off while braking, and off under a
        # stand-still command (double support is rewarded instead, below)
        lifted = self.ext_cmd and abs(float(self._cmd[4])) > 0.5
        sb = self.cmd_stand_band
        cmd_moving = (not self.command_mode) or abs(self._cmd[0]) > sb \
            or abs(self._cmd[1]) > sb
        if self.ext_cmd:
            # a lifted command is a balance task, not locomotion
            cmd_moving = (abs(self._cmd[0]) > sb or abs(self._cmd[1]) > sb
                          or abs(self._cmd[2]) > sb) and not lifted
        shaping_on = cmd_moving and not braking
        # posture reference: the commanded crouch height in ext mode
        h_ref = (self._crouch_h_target(float(self._cmd[3]), self._cmd_is_moving(self._cmd)) if self.ext_cmd
                 else self._nominal_h)

        reward = (
            primary                                       # go forward / brake
            + self.w_upright * up_z                       # stay upright
            + self.alive_bonus                            # alive bonus
            - self.w_height * abs(height - h_ref)         # hold posture
            - self.w_energy * energy                      # be efficient
            - self.w_action_rate * action_rate            # be smooth
            - self.w_power * power_w                      # battery-life cost
            - reward_time_stop                            # post-cross urgency
        )
        if self.w_residual:
            # the price of leaving the reference (mirror of env_mjx; the clipped action as there)
            reward -= self.w_residual * float(np.mean(np.clip(action, -1.0, 1.0) ** 2))

        # -- gait-quality shaping (all weights default 0 -> no-op) -----------
        con_l, con_r = self._foot_contacts()
        touchdown_air = 0.0   # summed swing durations of feet that just landed
        for f, con in enumerate((con_l, con_r)):
            if con:
                if self._air_time[f] > 0.0:
                    touchdown_air += self._air_time[f]
                    # legged_gym-style: on touchdown, reward the swing duration,
                    # capped at air_time_target (no hopping incentive), minus a
                    # baseline of half the target so quick shuffle taps score
                    # *negative* -- the gradient pushes toward deliberate swings.
                    if shaping_on:
                        reward += self.w_feet_air * (
                            min(self._air_time[f], self.air_time_target)
                            - 0.5 * self.air_time_target)
                        # gait symmetry: mismatch vs the OTHER foot's last
                        # completed swing (mirrors sim/mjx)
                        if self.w_symmetry and self._last_air[1 - f] > 0.0:
                            reward -= self.w_symmetry * abs(
                                self._air_time[f] - self._last_air[1 - f])
                    # per-step clearance (Tom 2026-10-24: every foot lifts
                    # >= 3 cm on every step): a completed swing of >= 3 ticks
                    # pays its shortfall, under ANY command -- the start and
                    # stop steps the gait shaping above never sees included
                    if (self.w_low_swing and self._recovered
                            and self._air_time[f]
                            >= (LOW_SWING_MIN_TICKS - 0.5) * self.control_dt):
                        reward -= self.w_low_swing * float(
                            low_swing_shortfall(self._swing_peak[f], np,
                                                self.low_swing_clear))
                    self._last_air[f] = self._air_time[f]
                self._air_time[f] = 0.0
                self._swing_peak[f] = 0.0
            else:
                self._air_time[f] += self.control_dt
                self._swing_peak[f] = max(
                    self._swing_peak[f],
                    float(self.data.geom_xpos[self._sole_gids[f]][2])
                    - getattr(self, "_sole_z0", 0.0))
        single_support = con_l != con_r
        double_support = con_l and con_r
        if self.ext_cmd:
            # lift + swing-foot rewards (geometry computed pre-reward in the
            # command block, mirrors sim/mjx)
            reward += self.w_lift * lift_ok
            reward += self.w_track_foot * foot_kernel
            if self.foot_cross_term and self.w_foot_cross:
                # feet-crossing guard (env_mjx): the torso-frame lateral
                # separation of the two sole centres must stay >= sole
                # width + 5 mm
                pL = d.geom_xpos[self._sole_gids[0]] - d.xpos[self._torso_bid]
                pR = d.geom_xpos[self._sole_gids[1]] - d.xpos[self._torso_bid]
                y_sep = abs((-sth * pL[0] + cth * pL[1]) - (-sth * pR[0] + cth * pR[1]))
                reward -= self.w_foot_cross * float(np.clip(
                    (self.foot_cross_sep - y_sep) / self.foot_cross_sep, 0.0, 1.0))
            # clearance-gated (mirrors sim/mjx -- skills_v2 leaning loophole)
            reward += (self.w_com_stance * float(lifted) * com_kernel
                       * float(np.clip(foot_clear / self.lift_clear,
                                       0.0, 1.0)))
            if self.w_foot_under:
                reward += self.w_foot_under * foot_under
            if self.w_knee_high:
                reward += self.w_knee_high * knee_frac
            if self.w_march_unload:
                reward += self.w_march_unload * march_unload
            if self.w_march_both:
                reward += self.w_march_both * march_both
        if self.w_single_support:
            if shaping_on:
                reward += self.w_single_support * float(single_support)
            elif self.command_mode and not cmd_moving:
                # under a stand command, plant both feet -- unless a foot is
                # commanded lifted, in which case single support IS the task
                reward += self.w_single_support * float(
                    single_support if lifted else double_support)
        if self.w_lateral:
            if self.ext_cmd:
                # vy is a tracked command channel: penalize the ERROR
                reward -= self.w_lateral * abs(vy_body - float(self._cmd[1]))
            elif self.command_mode:
                # body-frame side-slip (world drift is meaningless when the
                # command says turn); vy_body computed in the tracking block
                reward -= self.w_lateral * abs(vy_body)
            else:   # walk straight: lateral speed + sideways drift
                reward -= self.w_lateral * (abs(float(d.qvel[1]))
                                            + 0.5 * abs(float(d.qpos[1])))
        if self.w_yaw and not self.command_mode:  # face +x (yaw-rate tracking
            qw, qx, qy, qz = d.qpos[3:7]          # replaces this in cmd mode)
            yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            reward -= self.w_yaw * (abs(float(yaw)) + 0.1 * abs(float(d.qvel[5])))
        if self.w_pitch_rate:   # calm torso: roll + pitch angular rates
            reward -= self.w_pitch_rate * (abs(float(d.qvel[3]))
                                           + abs(float(d.qvel[4])))
        if self.w_pitch_hinge:  # upright torso: |pitch| past a free deadband
            # ZYX-euler pitch off the root quaternion -- the SAME arithmetic
            # as sim/mjx/env_mjx._quat_pitch and as the gait probe (+ = nose
            # down toward +x). Roll is deliberately NOT penalized.
            qw, qx, qy, qz = d.qpos[3:7]
            pitch = float(np.arcsin(np.clip(2 * (qw * qy - qz * qx),
                                            -1.0, 1.0)))
            excess = max(0.0, abs(pitch) - self._pitch_db)
            # locomotion only: while DOWN in a recovery episode a face-plant
            # pitch is the task, not a fault (mirrors w_up_vel/w_rise_* which
            # are gated the other way on the same flag)
            if self._recovered and not self.getup:
                reward -= self.w_pitch_hinge * excess * excess

        # -- plan-v2 Phase A terms (mirror sim/mjx; defaults off) --------------
        if self.gait_clock:
            # clock_stand_freeze (mirror of env_mjx, 2026-08-12): at a plain
            # stand the phase HOLDS instead of oscillating in the obs
            c = self._cmd
            sb = self.cmd_stand_band
            if self.ext_cmd:
                moving = (abs(c[0]) > sb or abs(c[1]) > sb
                          or abs(c[2]) > sb)
                lifted = abs(c[4]) > 0.5
            else:                       # legacy 2-channel (vx, wz)
                moving = abs(c[0]) > sb or abs(c[1]) > sb
                lifted = False
            freq = self._gait_freq
            if self.speed_clock:
                # mirror of env_mjx.speed_clock_scale: cadence follows the
                # commanded planar speed (x1.0 at 0.35 m/s, sqrt shape,
                # clipped to [0.7, 1.7])
                v = (float(np.hypot(c[0], c[1])) if self.ext_cmd
                     else abs(float(c[0])))
                freq *= float(np.clip(np.sqrt(max(v, 0.0) / 0.35),
                                      self.speed_clock_lo,
                                      self.speed_clock_hi))
            stand = not moving and not lifted
            if self.clock_stand_coast is not None and stand:
                # coast (mirror of env_mjx / obs::GaitClock::coastTo): advance at
                # the rate until within one step of the stand phase, then hold
                tgt = float((self.clock_stand_coast + np.pi) % (2 * np.pi) - np.pi)
                step_ph = 2 * np.pi * self.control_dt * freq
                to_go = (tgt - self._gait_phase) % (2 * np.pi)
                if to_go <= step_ph or to_go >= 2 * np.pi - 1e-4:
                    self._gait_phase = tgt
                else:
                    self._gait_phase = float(
                        (self._gait_phase + step_ph + np.pi) % (2 * np.pi) - np.pi)
            elif not (self.clock_stand_freeze and stand):
                self._gait_phase = float(
                    (self._gait_phase + 2 * np.pi * self.control_dt
                     * freq + np.pi) % (2 * np.pi) - np.pi)
        if self.w_feet_phase:
            rz_l = self.swing_height * max(0.0, float(np.sin(self._gait_phase)))
            rz_r = self.swing_height * max(0.0, float(-np.sin(self._gait_phase)))
            if self.mimic_dwell != 0.0:
                sw_l, sw_r, _ = dwell_swing(self._gait_phase, self.mimic_dwell)
                rz_l = self.swing_height * sw_l
                rz_r = self.swing_height * sw_r
            z_l = float(d.geom_xpos[self._sole_gids[0]][2]) - self._sole_z0
            z_r = float(d.geom_xpos[self._sole_gids[1]][2]) - self._sole_z0
            if cmd_moving:
                reward += self.w_feet_phase * float(np.exp(
                    -((z_l - rz_l) ** 2 + (z_r - rz_r) ** 2)
                    / self.feet_phase_s2))
        if self.w_feet_slip:
            if self.slip_at_sole:
                s_l, s_r = self._sole_slip()
            else:
                v_l = d.cvel[self._foot_bids[0], 3:5]
                v_r = d.cvel[self._foot_bids[1], 3:5]
                s_l = np.sqrt(np.sum(v_l ** 2) + 1e-12)
                s_r = np.sqrt(np.sum(v_r ** 2) + 1e-12)
            reward -= self.w_feet_slip * (float(con_l) * float(s_l) + float(con_r) * float(s_r))
        if self.w_orientation:
            upv = d.sensordata[self._up_id:self._up_id + 3]
            reward -= self.w_orientation * float(upv[0] ** 2 + upv[1] ** 2)
        if self.w_ang_vel_xy:
            reward -= self.w_ang_vel_xy * float(d.qvel[3] ** 2
                                                + d.qvel[4] ** 2)
        if self.w_pose:
            if self.ext_cmd:
                pose_gate = float((not lifted)
                                  and float(self._cmd[3]) >= 0.97
                                  and self._recovered)
            else:
                pose_gate = 1.0
            reward -= (self.w_pose * pose_gate
                       * float(np.sum((d.qpos[self._jqpos] - self._default) ** 2)))
        if self.w_dof_limits:
            q = d.qpos[self._jqpos]
            out = (np.maximum(self._soft_lo - q, 0.0)
                   + np.maximum(q - self._soft_hi, 0.0))
            reward -= self.w_dof_limits * float(np.sum(out))
        if self.w_mimic:
            on_march = self.mimic_march != 0.0 and self._traj_on == 4.0 and bool(lifted)
            if self._wr_K is not None:
                q_ref = self._wr_q          # the analytic reference of this tick (walk_ref)
            elif self.mimic_march != 0.0:
                q_ref = self._mimic_ref(self._cmd, self._gait_phase, freq, march=on_march)
            else:
                q_ref = self._mimic_ref(self._cmd, self._gait_phase, freq)
            dq = np.asarray(d.qpos[self._jqpos]) - q_ref
            mim_gate = 1.0
            if self.ext_cmd:
                mim_gate = float(((not lifted) or on_march) and self._recovered)
            reward += (self.w_mimic * mim_gate
                       * float(np.exp(-np.sum(self._mimic_w * dq ** 2)
                                      / self.mimic_s2)))
        if self.w_rise_dofvel and self.ext_cmd and self.recover_mix > 0:
            if not self._recovered:
                reward -= self.w_rise_dofvel * float(np.sum(
                    np.asarray(d.qvel[self._jqvel]) ** 2))
        if self.w_rise_ref and self.ext_cmd and self.recover_mix > 0:
            if not self._recovered or (self.rise_ref_hold and self._recover_ep):
                # staged-rise reference (mirrors sim/mjx _rise_ref exactly)
                q_rr = self._rise_ref(self._rise_t0
                                      + self._step_i * self.control_dt)
                dq_rr = np.asarray(d.qpos[self._jqpos]) - q_rr
                reward += self.w_rise_ref * float(np.exp(
                    -np.sum(dq_rr ** 2) / self.rise_ref_s2))
        if self.w_rise_root and self.ext_cmd and self.recover_mix > 0:
            if not self._recovered or (self.rise_ref_hold and self._recover_ep):
                # root tracking while down (mirrors sim/mjx exactly)
                k_rt = int(np.clip(np.round((self._rise_t0 + self._step_i * self.control_dt)
                                            / self._rr["dt"]), 0, self._rr["T"] - 1))
                reward += self.w_rise_root * float(rise_root_kernel(
                    float(d.qpos[2]), np.asarray(d.qpos[3:7]), self._rr["root"][k_rt], np))
        if self.w_up_vel and self.ext_cmd and self.recover_mix > 0:
            # getup_v5 momentum incentive (mirrors sim/mjx)
            if not self._recovered:
                reward += self.w_up_vel * float(np.clip(d.qvel[2], 0.0, 0.5))

        self._prev_action[:] = action
        self._step_i += 1
        # ratchet update AFTER grading (mirrors sim/mjx: reward uses the
        # pre-step best, the returned state carries the new best)
        self._best_h = max(self._best_h, height)

        # ext mode: the fall floor tracks the commanded crouch (a commanded
        # 0.6-height crouch is 0.17 m -- below the legacy 0.18 fall line)
        fall_h = (self.fall_height * float(self._cmd[3]) if self.ext_cmd
                  else self.fall_height)
        fell = (height < fall_h) or (up_z < self.fall_up_z)
        if self.ext_cmd and self.recover_mix > 0 and self._recover_ep:
            # getup_v9 (mirrors sim/mjx): recovery episodes NEVER terminate
            # on falls -- pre-recover the fall is the task, post-recover a
            # fall just loses the standing income and the rise is
            # re-practiced in the same episode. recovered requires a HELD
            # stand (stand_hold_n consecutive standing steps), not an
            # instantaneous crossing (ballistic bank starts farmed the flip
            # mid-flight). Pre-step flag gates the reward; update after.
            fell = False
            if (height > 0.85 * self._nominal_h) and (up_z > 0.9):
                self._stand_streak += 1.0
            else:
                self._stand_streak = 0.0
            if self._stand_streak >= self._stand_hold_n:
                self._recovered = True
        # -- 2 m dash: success only if, after crossing the line, the robot is
        # still upright dash_hold seconds later. A dive that crosses the line
        # and faceplants therefore never finishes -- it just falls.
        dash_success = False
        if self.dash:
            reward -= self.w_time
            t_now = self._step_i * self.control_dt
            if self._cross_t is None and x_after >= self.dash_distance:
                self._cross_t = t_now              # clock stops at the crossing
            if self.dash_stop:
                # confirmed finish = a sustained STANDSTILL past the line:
                # planar speed under stand_speed for dash_hold s, upright the
                # whole time (a jog-through or a stumbling stop doesn't count)
                standing = (not fell and self._cross_t is not None
                            and float(np.hypot(d.qvel[0], d.qvel[1]))
                            < self.stand_speed)
                if standing:
                    if self._stand_t is None:
                        self._stand_t = t_now      # standstill clock starts
                    if t_now - self._stand_t >= self.dash_hold:
                        dash_success = True        # confirmed standing finish
                        reward += self.finish_bonus
                else:
                    self._stand_t = None           # moved/fell -> restart clock
            elif (not fell and self._cross_t is not None
                    and t_now - self._cross_t >= self.dash_hold):
                dash_success = True                # confirmed upright finish
                reward += self.finish_bonus

        terminated = (fell or dash_success) and not self.getup
        truncated = self._step_i >= self.max_steps
        if fell and not self.getup:
            # dash_stop: falling PAST the line costs 3x -- otherwise "sprint
            # and dive at the line" is the least-bad explored policy (braking
            # attempts that fall cost the same as diving, and the standing
            # payoff is never sampled; observed in dash_11v1_real2, 0/16 all
            # by post-cross falls)
            reward -= self.fall_cost * (
                3.0 if (self.dash_stop and self._cross_t is not None) else 1.0)

        info = {"fwd_vel": fwd_vel, "height": height, "up_z": up_z, "x": x_after,
                "double_support": double_support, "single_support": single_support,
                "touchdown_air": touchdown_air, "dash_success": dash_success,
                "power_w": power_w,
                "standing": float((height > 0.85 * self._nominal_h)
                                  and (up_z > 0.9)),
                "time_to_2m": float("nan") if self._cross_t is None else self._cross_t}
        if self.command_mode:
            info.update(cmd_v=float(self._cmd[0]), cmd_w=float(self._cmd[1]),
                        vx_body=vx_body, wz=wz_rate,
                        y=float(d.qpos[1]))
            if self.ext_cmd:
                info.update(cmd_w=float(self._cmd[2]),
                            cmd_vy=float(self._cmd[1]),
                            cmd_h=float(self._cmd[3]),
                            cmd_lift=float(self._cmd[4]),
                            vy_body=vy_body,
                            height_err=abs(height - h_ref),
                            foot_err=float(lifted) * foot_err,
                            foot_clear=float(lifted) * foot_clear,
                            # achieved swing-foot offset from the hang pose
                            # (comparable to commanded c5/c6; referee traces
                            # the actual circle from these)
                            foot_dx=float(rel[0] - base[0]),
                            foot_dz=float(rel[2] - base[2]
                                          - self.lift_height),
                            lift_ok=lift_ok,
                            # knee-high march telemetry (CPU referee only):
                            # the commanded swing-height target and the
                            # fraction of it actually reached
                            cmd_dz=float(self._cmd[6]),
                            knee_tgt=float(self.lift_height
                                           + self._cmd[6]),
                            knee_frac=knee_frac,
                            **({"march_unload": march_unload} if self.w_march_unload else {}),
                            **({"march_both": march_both} if self.w_march_both else {}),
                            recovered=float(self._recovered),
                            com_stance=float(lifted) * com_off,
                            head_err=abs(head_err))
            # heading reference: advance by the GRADED command's yaw rate,
            # wrap, restart at the current facing on resample (mirrors
            # sim/mjx: yaw rate lives in c2 ext / c1 legacy)
            self._head_ref += (float(self._cmd[2]) if self.ext_cmd
                               else float(self._cmd[1])) * self.control_dt
            self._head_ref = float(np.arctan2(np.sin(self._head_ref),
                                              np.cos(self._head_ref)))
            # resample AFTER the reward (which graded the command the policy
            # saw); the returned obs carries the new command
            prev3 = self._cmd[:3].copy() if self.cmd_slew is not None else None
            resampled = self._step_i >= self._cmd_next
            if resampled:
                self._head_ref = yaw
                self._sample_command()
            self._slew_tick(prev3, resampled)
            if self.ext_cmd and self._traj_on:
                # trajectory-mode evolution (mirrors sim/mjx): 1 = foot
                # circle, 2 = march (alternating lifts + height bob),
                # 3 = lateral sway, 4 = KNEE-HIGH march. Pinned commands
                # keep mode 0.
                th = (self._traj[2]
                      + self._traj[1] * self._step_i * self.control_dt)
                # knee-high march clock (mirrors sim/mjx). march_hz > 0 pins
                # a COMMANDED cadence: the swing timing is then the command's
                # own, deliberately decoupled from the gait clock (which
                # keeps running at its own rate in the obs -- the policy has
                # to learn the difference). march_hz == 0 falls back to the
                # gait clock, so the alternation stays anticipatable from the
                # sin/cos(phase) obs channels and firmware can regenerate it
                # from its own gait clock; with neither, the per-episode
                # trajectory clock.
                if self.march_hz > 0.0:
                    n_m = self._step_i % self._march_period
                    m_left = n_m < self._march_half
                    th_m = 2 * np.pi * n_m / self._march_period
                else:
                    th_m = self._gait_phase if self.gait_clock else th
                    m_left = np.sin(th_m) >= 0
                if self._traj_on == 1.0:
                    self._cmd[5] = self._traj[0] * np.cos(th)
                    self._cmd[6] = self._traj[0] * np.sin(th)
                elif self._traj_on == 2.0:
                    self._cmd[4] = 1.0 if np.sin(th) >= 0 else -1.0
                    self._cmd[5] = 0.0
                    self._cmd[6] = self._traj[0] * abs(np.sin(th))
                elif self._traj_on == 3.0:
                    self._cmd[1] = self.sway_vy * np.sin(th)
                elif self._traj_on == 4.0:
                    # knee-high march: vx/vy/wz stay 0 (drawn that way), the
                    # LIFT channel alternates on the march clock using the
                    # same left/right convention as w_feet_phase (left
                    # swings on the first half cycle -> lift = -1), and c6
                    # raises the swing-foot TARGET from lift_height up to
                    # knee height over the swing.
                    self._cmd[4] = -1.0 if m_left else 1.0
                    self._cmd[5] = 0.0
                    self._cmd[6] = self._march_dz * abs(np.sin(th_m))
        self._phase_cmd()
        if self._dq_qhist is not None:
            self._dq_qhist = [self._dq_q()] + self._dq_qhist[:-1]
        obs_out = self._obs()
        if self.obs_hist_len > 1:
            self._obs_hist = ([obs_out[:self.obs_frame].copy()]
                              + self._obs_hist[:-1])
        return obs_out, float(reward), terminated, truncated, info

    def render(self):
        if self.render_mode != "rgb_array":
            return None
        if self._renderer is not None and self._terrain_dirty:
            # hfield data changed since the renderer uploaded it to the GPU --
            # recreate the renderer so the drawn terrain matches the physics.
            self._renderer.close()
            self._renderer = None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._terrain_dirty = False
        cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(cam)
        # track the torso in BOTH planar axes -- sidestep/turn maneuvers walk
        # out of a forward-only frame (user feedback 2026-07-18)
        x, y = float(self.data.qpos[0]), float(self.data.qpos[1])
        ground = self._ground_z(x, y)
        cam.lookat[:] = [x, y, 0.14 + ground]
        cam.distance, cam.azimuth, cam.elevation = 0.9, 135, -12
        self._renderer.update_scene(self.data, cam)
        # Decorative floor marker: a flat, semi-transparent green square at the
        # stored (x, y), drawn just above the floor. Appended AFTER scene update
        # as a decor geom -> purely visual, never enters physics.
        if self.mark_xy is not None:
            scn = self._renderer.scene
            if scn.ngeom < scn.maxgeom:
                mx, my = float(self.mark_xy[0]), float(self.mark_xy[1])
                mz = self._ground_z(mx, my) + 0.002
                g = scn.geoms[scn.ngeom]
                mujoco.mjv_initGeom(
                    g, mujoco.mjtGeom.mjGEOM_BOX,
                    np.array([0.06, 0.06, 0.002]),      # 12x12 cm, 4 mm thick
                    np.array([mx, my, mz]),
                    np.eye(3).ravel(),
                    np.array([0.2, 0.8, 0.2, 0.5], dtype=np.float32))
                g.category = int(mujoco.mjtCatBit.mjCAT_DECOR)
                scn.ngeom += 1
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
