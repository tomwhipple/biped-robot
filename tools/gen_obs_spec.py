#!/usr/bin/env python3
"""Generate the firmware's obs spec header + golden observation vectors.

Run:  `make policy` (tools/policy_profile.py runs it per policy set, with
      --run firmware/deployed/runs/<run> [--profile <set>])

--run is REQUIRED (a name under sim/runs/ or a run directory): this header is
the deployed obs layout, so it may only change because somebody said which
run to deploy (`make deploy`).

docs/firmware-design.md section 5 says the obs SPEC "is exported from the sim
as a generated header so it cannot drift by hand". This is that exporter. It
reads the deployed run's config.json and its MJCF, and writes:

  build/policy/<set>/obs/obs_spec.h         layout + joint table
  build/policy/<set>/vectors/obs_vectors.h  real _obs() frames

The golden frames come from walker_env._obs() itself (domain randomisation
off, so the IMU misalignment is identity and the gyro bias zero), driven from
scripted qpos/qvel/quaternion/prev_action/phase/command values. If anybody
reorders the observation, the C assembler's host test goes red.

The action-index -> servo-ID map is NOT in the sim; it is the robot's bus
map (obs/bus_map.h, docs/servo-map.md) and lives in ID_BY_ROLE below. It is a
genuine permutation: the sim's action order is left leg then right, proximal
to distal, hip yaw first, and the bus numbering follows neither.
"""
import argparse
import inspect
import json
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import paths  # noqa: E402

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "sim"))

import mujoco                                          # noqa: E402
from walker_env import BimoWalkerEnv, deploy_gait_hz   # noqa: E402
from cmd_kernel import STAND_BAND, parse_stand_band    # noqa: E402

sys.path.insert(0, HERE)
import policy_profile                                  # noqa: E402

# The deployed set; --profile <name> writes build/policy/<name>/ instead
# (tools/policy_profile.py).
SPEC_OUT = policy_profile.files()["spec_h"]
VEC_OUT = policy_profile.files()["obs_vectors_h"]

# The bus map as assembled (2026-10-23, written on each servo): one entry per
# servo on the robot, the same map as the firmware's obs/bus_map.h
# (kBusServoId) -- the SIL suite checks that they agree. Only the roles the
# run's plant actuates or holds are looked up. The STS3250 hip rolls are
# 52 (R) / 51 (L).
ID_BY_ROLE = {
    "L_hip_roll": 51, "L_hip_pitch": 2, "L_knee": 3, "L_ankle": 4,
    "R_hip_roll": 52, "R_hip_pitch": 6, "R_knee": 7, "R_ankle": 8,
    "L_hip_yaw": 9, "R_hip_yaw": 10,
    "R_ankle_roll": 11, "L_ankle_roll": 12, "neck_yaw": 13,
    "R_shoulder": 14, "R_elbow": 15, "L_shoulder": 16, "L_elbow": 17,
}


def fl(x):
    s = "%.9g" % float(x)
    if not any(c in s for c in ".eEn"):
        s += ".0"
    return s + "f"


def farr(v):
    return "{" + ", ".join(fl(x) for x in np.ravel(v)) + "}"


def build_env(run_dir):
    cfg = json.load(open(os.path.join(run_dir, "config.json")))
    if not cfg.get("xml_path"):
        raise SystemExit(f"{run_dir}/config.json has no xml_path: a run that "
                         "predates recording its plant is not deployable")
    params = set(inspect.signature(BimoWalkerEnv.__init__).parameters)
    kw = {k: v for k, v in cfg.items() if k in params}
    kw.update(
        xml_path=paths.resolve_plant(cfg["xml_path"]),
        command_mode=True, imu_obs=True, actuator_model="sts3215",
        # DR off: we want the identity IMU mount and zero gyro bias, so the
        # frames are a pure function of the scripted inputs.
        domain_rand=False, latency_ms=0.0, latency_ms_max=None,
        zero_offset_deg=0.0,   # calibration-error DR: a frame input, not a sensor
        # ... and for the same reason the servo-side tick quantizer is off.
        # A run trained with quantize_ticks=True (every run since 2026-07-31)
        # would otherwise round q/dq on the way into the frame while the
        # golden case still records the UNrounded scripted q as the C
        # assembler's input -- obs::Assembler takes radians and does not
        # re-quantize, so the vectors would be unsatisfiable by construction.
        # The quantizer is a property of the sensor path, tested where it
        # lives (angleToSteps/stepsToAngle, and the SIL closed loop).
        quantize_ticks=False,
        # The reg-58 dq view is the same kind of thing. A run trained with
        # --dq-obs-window computes dq from a joint-position history that the
        # scripted states below never fill, so every frame would read dq = 0
        # against a non-zero scripted input (84 false failures in test_obs on
        # the first deploy that regenerated these vectors, 2026-11-06). On the
        # robot the speed register IS the lagged view; obs::Assembler just
        # takes it as an input.
        dq_obs_window=None, dq_obs_quantum=0.0,
        render_mode=None,
    )
    return cfg, BimoWalkerEnv(**kw)


def sample_frames(env, n=8, seed=0):
    """Drive _obs() from scripted state and return (inputs, frame) pairs."""
    rng = np.random.default_rng(seed)
    env.reset(seed=seed)
    nq = env._nq_act
    out = []
    for k in range(n):
        d = env.data
        q = rng.uniform(env._lo, env._hi) if k else np.zeros(nq)
        dq = rng.uniform(-4.0, 4.0, nq) if k else np.zeros(nq)
        # A random unit quaternion gives a non-trivial up-vector; the first
        # sample stays upright so the "standing" case is pinned exactly.
        quat = np.array([1.0, 0.0, 0.0, 0.0]) if k == 0 else rng.normal(size=4)
        quat = quat / np.linalg.norm(quat)
        gyro = rng.uniform(-3.0, 3.0, 3) if k else np.zeros(3)
        prev = rng.uniform(-1.0, 1.0, nq) if k else np.zeros(nq)
        phase = float(rng.uniform(-np.pi, np.pi)) if k else 0.0
        cmd = rng.uniform(-1.0, 1.0, env._ncmd) if k else np.zeros(env._ncmd)

        d.qpos[env._jqpos] = q
        d.qvel[env._jqvel] = dq
        d.qpos[3:7] = quat
        d.qvel[3:6] = gyro
        d.qvel[0:3] = rng.uniform(-1.0, 1.0, 3)   # must be ZEROED in the obs
        d.qpos[2] = 0.31                          # ... and so must height
        mujoco.mj_forward(env.model, d)
        env._prev_action = prev.astype(np.float32)
        env._gait_phase = phase
        env._cmd = cmd
        # Read the up-vector the sensor produced: that is what the BNO085 has
        # to reproduce on hardware, so it is an INPUT to the C assembler.
        up = np.array(d.sensordata[env._up_id:env._up_id + 3])

        env._obs_hist = []          # frame-only read; history is tested in C
        frame = env._obs()
        assert frame.shape == (env.obs_frame,), frame.shape
        out.append(dict(q=q, dq=dq, up=up, gyro=gyro, prev=prev, phase=phase,
                        cmd=cmd, frame=frame))
    return out


def stand_band(cfg):
    """The run's cmd_stand_band when it is not the legacy 0.05 (cmd_kernel.STAND_BAND), else None:
    only such a run writes OBS_STAND_BAND / kStandBand, so every other run's obs_spec.h keeps its
    bytes (the headers.sha256 pins)."""
    b = parse_stand_band(cfg.get("cmd_stand_band"))
    return None if b == STAND_BAND else b


def rise_ref(cfg, env):
    """The recorded get-up a run's action corrects (rise_ref_residual > 0), or None for a run without
    one. Read from the env itself (_rise_ref, the referee's start hooks), so the table is what
    training played. Refuses the variants firmware/components/getup does not play."""
    if not float(cfg.get("rise_ref_residual") or 0.0) > 0.0:
        return None
    bad = []
    if not cfg.get("rise_ref_hold"):
        bad.append("no rise_ref_hold (the residual ends at the stand)")
    if not float(cfg.get("w_rise_ref") or 0.0) > 0.0:
        bad.append("w_rise_ref 0 (no phase channel)")
    if env._ncmd < 6:
        bad.append("%d command channels (the phase is the sixth)" % env._ncmd)
    if abs(env._rr["dt"] - env.control_dt) > 1e-9:
        bad.append("a reference at %g s per frame, control %g s" % (env._rr["dt"], env.control_dt))
    if bad:
        raise SystemExit("refusing to export: the firmware cannot play this run's reference: "
                         + "; ".join(bad))
    sys.path.insert(0, os.path.join(ROOT, "sim", "mjx"))
    import eval_precision as ep
    T, dt, npz = env._rr["T"], env.control_dt, cfg["rise_ref_npz"]
    qpos = np.asarray(np.load(ep._rise_ref_path(npz))["qpos"], dtype=float)
    w, x, y, z = qpos[:, 3:7].T
    grav = np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)
    if not grav[0, 0] > 0.9:
        raise SystemExit("refusing to export: %s does not start on the back" % npz)
    # the front start below, its frame and its pose, is the forward get-ups'
    if not ep.ref_is_forward(npz) or not 0.0 < ep.ref_prone_phase(npz) < T * dt:
        raise SystemExit("refusing to export: %s is not a forward get-up that rolls onto its front" % npz)

    def heading(p):         # where the torso z axis points, in the world
        a, b, c, d = p[3:7]
        return float(np.arctan2(2 * (c * d - a * b), 2 * (b * d + a * c)))
    prone = np.load(ep._rise_ref_path(ep.FWD_PRONE_NPZ))["qpos"][0]
    return dict(name=os.path.basename(npz), frames=T,
                q=np.stack([env._rise_ref(k * dt) for k in range(T)]), gravity=grav,
                residual=float(env.rise_ref_residual), hold=int(env._stand_hold_n),
                prone_start=int(round(ep.ref_prone_phase(npz) / dt)),
                stand_from=int(np.argmax(qpos[:, 2] > 0.85 * env._nominal_h)),
                heading_supine=heading(qpos[0]), heading_prone=heading(prone))


def write_rise_ref(rr, path, profile=None):
    L = []
    w = L.append
    w("// GENERATED by tools/gen_obs_spec.py -- do not edit.")
    w("// The recorded get-up (sim/%s) this run's action corrects;" % rr["name"])
    w("// played by firmware/components/getup.")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "rise_ref.h"))
    w('#include "obs/obs_spec.h"')
    w("")
    w("namespace obs {")
    w("")
    w("inline constexpr int kRiseFrames = %d;   // one per control tick" % rr["frames"])
    w("inline constexpr float kRiseResidual = %s;   // rad per unit action (rise_ref_residual)"
      % fl(rr["residual"]))
    w("inline constexpr int kRiseProneStart = %d;   // the frame a start on the front begins at"
      % rr["prone_start"])
    w("inline constexpr int kRiseStandFrom = %d;   // first frame with the pelvis above 0.85 of standing"
      % rr["stand_from"])
    w("inline constexpr int kRiseStandHold = %d;   // ticks upright that count as standing" % rr["hold"])
    w("// Where the torso z axis points in the trained starts, world heading, rad.")
    w("inline constexpr float kRiseHeadingSupine = %s;" % fl(rr["heading_supine"]))
    w("inline constexpr float kRiseHeadingProne = %s;" % fl(rr["heading_prone"]))
    w("// The world's up direction in the torso frame.")
    w("inline constexpr float kRiseGravity[kRiseFrames][3] = {")
    L.extend("    %s," % farr(r) for r in rr["gravity"])
    w("};")
    w("// Joint targets, rad, within the stops.")
    w("inline constexpr float kRiseQ[kRiseFrames][kNumJoints] = {")
    L.extend("    %s," % farr(r) for r in rr["q"])
    w("};")
    w("")
    w("}  // namespace obs")
    w("")
    with open(path, "w") as f:
        f.write("\n".join(L))


def walk_ref(cfg, env):
    """The numbers of a run trained around the walking reference (walk_ref_residual > 0) that the
    firmware needs, or None for a run without one. policy_profile.refuse_reference_residual has already
    refused a config that components/walkref does not play; here the env it builds is checked against the
    reference file that name stands for."""
    if not float(cfg.get("walk_ref_residual") or 0.0) > 0.0 or policy_profile.reference_residual(cfg):
        return None
    import walk_ref_analytic as WRA
    names = list(env._act_names)
    bad = []
    if names != list(WRA.LEG_JOINTS):
        bad.append("policy joints %s" % names)
    want = WRA.load_consts(WRA.resolve_walk_ref(cfg["walk_ref"]))
    bad += ["%s of the env is not the reference's" % k for k, v in want.items()
            if not np.array_equal(np.asarray(v), np.asarray(env._wr_K[k]))]
    if abs(env.control_dt - 0.02) > 1e-12:
        bad.append("control period %g s" % env.control_dt)
    if bad:
        raise SystemExit("refusing to export: the firmware cannot play this run's walking reference: "
                         + "; ".join(bad))
    return dict(name=str(cfg["walk_ref"]),
                file=os.path.basename(WRA.resolve_walk_ref(cfg["walk_ref"])),
                residual=np.broadcast_to(np.asarray(env._wr_scale, float), (len(names),)),
                coast=float(env.clock_stand_coast), shaper=float(env.fw_shaper_hz))


def write_walk_ref(wr, path, profile=None):
    L = []
    w = L.append
    w("// GENERATED by tools/gen_obs_spec.py -- do not edit.")
    w("// The run's action corrects the walking reference %s (sim/%s)," % (wr["name"], wr["file"]))
    w("// played by firmware/components/walkref; walkref/deployed.h checks these against its params.h.")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "walk_ref.h"))
    w('#include "obs/obs_spec.h"')
    w("")
    w("namespace obs {")
    w("")
    w('inline constexpr const char* kWalkRef = "%s";' % wr["name"])
    w("// rad per unit action (walk_ref_residual, walk_ref_residual_pitch), the policy's joint order")
    w("inline constexpr float kWalkResidual[kNumJoints] = {%s};" % ", ".join(fl(v) for v in wr["residual"]))
    w("// Where the gait clock comes to rest at a stand, rad (clock_stand_coast).")
    w("inline constexpr float kWalkCoastPhase = %s;" % fl(wr["coast"]))
    w("// The command shaper's pole the run trained through, Hz (fw_shaper_hz).")
    w("inline constexpr float kWalkShaperHz = %s;" % fl(wr["shaper"]))
    w("")
    w("}  // namespace obs")
    w("")
    with open(path, "w") as f:
        f.write("\n".join(L))


def write_spec(cfg, env, path, profile=None, rise=False, walk=False):
    names = env._act_names
    ids = [ID_BY_ROLE[n] for n in names]
    nq, ncmd, hist = env._nq_act, env._ncmd, env.obs_hist_len
    L = []
    w = L.append
    w("// GENERATED by tools/gen_obs_spec.py -- do not edit.")
    w("// Source: sim/runs/%s/config.json + sim/%s"
      % (os.path.basename(cfg["_run"]), cfg["xml_path"]))
    w("//")
    w("// The observation layout the deployed policy was trained against. Any")
    w("// retrain that changes joint count, command width or history depth")
    w("// regenerates this file; nothing downstream hardcodes the widths.")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "obs_spec.h"))
    w("#include <stdint.h>")
    w("")
    band = stand_band(cfg)
    if band is not None:
        w("// The run trained with its own stand band (cmd_stand_band, sim/cmd_kernel.py):")
        w("// |vx|, |vy|, |wz| at or below kStandBand are the plain stand. A run without")
        w("// one defines none of this, and obs/assembler.h's 0.05 holds.")
        w("#define OBS_STAND_BAND 1")
        w("")
    if rise:
        w("// The run's action corrects a recorded get-up (rise_ref_residual): obs/rise_ref.h has the")
        w("// table, components/getup plays it. A run without one defines none of this.")
        w("#define OBS_RISE_REF 1")
        w("")
    if walk:
        w("// The run's action corrects the walking reference (walk_ref_residual): obs/walk_ref.h has the")
        w("// run's numbers, components/walkref plays it. A run without one defines none of this.")
        w("#define OBS_WALK_REF 1")
        w("")
    w("namespace obs {")
    w("")
    w("// -- deployed run ------------------------------------------------------")
    w("// The policy profile this set belongs to (tools/policy_profile.py):")
    w("// \"\" for the deployed set in the components, else the BIMO_POLICY name.")
    w('inline constexpr const char* kPolicyProfile = "%s";' % (profile or ""))
    w('inline constexpr const char* kRunName = "%s";'
      % os.path.basename(cfg["_run"]))
    w('inline constexpr const char* kPlantXml = "%s";' % cfg["xml_path"])
    w('inline constexpr const char* kActionMap = "%s";' % env.action_map)
    w("inline constexpr bool kImuObs = %s;   // linvel + height are zeroed"
      % ("true" if env.imu_obs else "false"))
    w("inline constexpr bool kGaitClock = %s;"
      % ("true" if env.gait_clock else "false"))
    w("inline constexpr float kGaitFreqHz = %s;   // base clock: the midpoint of "
      "the trained gait_freq_range (walker_env.deploy_gait_hz)"
      % fl(deploy_gait_hz(cfg)))
    w("inline constexpr bool kClockStandFreeze = %s;   // hold phase at a "
      "plain stand (must match training; env_mjx.clock_stand_freeze)"
      % ("true" if getattr(env, "clock_stand_freeze", False) else "false"))
    if band is not None:
        w("inline constexpr float kStandBand = %s;   // cmd_stand_band: the plain stand's "
          "|vx|, |vy|, |wz| (the clock, trim, walk and flail-guard gates)" % fl(band))
    # speed clock (env_mjx.speed_clock_scale, mirrored in walker_env): the
    # clock frequency is scaled by clip(sqrt(v_planar / ref), lo, hi) under a
    # velocity command. Every recipe since loco_v32 (2026-09-06) trains with
    # it; the firmware ran the base frequency until 2026-09-08 (found by the
    # tethered obs dump: 1.50 Hz on the robot vs 1.81 in the twin).
    sc = bool(getattr(env, "speed_clock", False))
    sc_lo = getattr(env, "speed_clock_lo", None)
    sc_hi = getattr(env, "speed_clock_hi", None)
    if sc_lo is None:
        sc_lo = 0.7    # env_mjx.SPEED_CLOCK_LO (train_mjx leaves the default)
    if sc_hi is None:
        sc_hi = 1.7    # env_mjx.SPEED_CLOCK_HI
    w("inline constexpr bool kSpeedClock = %s;   // clock freq x clip(sqrt(v/"
      "kSpeedClockRef), lo, hi) under a velocity command (env_mjx.speed_clock)"
      % ("true" if sc else "false"))
    w("inline constexpr float kSpeedClockRef = 0.35f;   // m/s at which the scale is x1 (env_mjx.SPEED_CLOCK_REF)")
    w("inline constexpr float kSpeedClockLo = %s;" % fl(float(sc_lo)))
    w("inline constexpr float kSpeedClockHi = %s;" % fl(float(sc_hi)))
    w("inline constexpr float kControlDt = %s;   // 50 Hz tick"
      % fl(env.control_dt))
    w("")
    w("// -- dimensions --------------------------------------------------------")
    w("inline constexpr int kNumJoints = %d;" % nq)
    w("inline constexpr int kActDim = %d;" % nq)
    w("inline constexpr int kNumCmd = %d;" % ncmd)
    w("inline constexpr int kHistLen = %d;" % hist)
    w("inline constexpr int kFrameDim = %d;" % env.obs_frame)
    w("inline constexpr int kObsDim = %d;" % (env.obs_frame * hist))
    w("")
    w("// -- frame layout (offsets into one kFrameDim-wide frame) --------------")
    off = 0
    for label, size in (("Q", nq), ("Dq", nq), ("Up", 3), ("LinVel", 3),
                        ("Gyro", 3), ("PrevAction", nq), ("Height", 1),
                        ("Phase", 2), ("Cmd", ncmd)):
        w("inline constexpr int kOff%s = %d;%s"
          % (label, off, "   // %d wide" % size))
        off += size
    assert off == env.obs_frame, (off, env.obs_frame)
    w("")
    w("// -- joints ------------------------------------------------------------")
    w("// Index == the policy's action index == the sim's actuator order")
    w("// (joint-tree / qpos-address order). kServoId maps it onto the servo")
    w("// bus IDs (obs/bus_map.h) -- a real permutation, not an identity.")
    w("inline constexpr const char* kJointNames[kNumJoints] = {%s};"
      % ", ".join('"%s"' % n for n in names))
    w("inline constexpr uint8_t kServoId[kNumJoints] = {%s};"
      % ", ".join(str(i) for i in ids))
    w("inline constexpr float kJointLo[kNumJoints] = %s;" % farr(env._lo))
    w("inline constexpr float kJointHi[kNumJoints] = %s;" % farr(env._hi))
    w("inline constexpr float kJointDefault[kNumJoints] = %s;"
      % farr(env._default))
    w("")
    write_servo_tables(w, env)
    w("")
    w("}  // namespace obs")
    w("")
    with open(path, "w") as f:
        f.write("\n".join(L))
    return ids


def write_servo_tables(w, env):
    """Every servo the run's plant actuates, beyond the policy's joints.

    The robot's runs (sim/mjx/robot_plant.py) HOLD some servos at a fixed
    target the policy never commands (the neck, the arms): the firmware must
    write each of them its target every armed tick, so their IDs and targets
    are part of the deployed spec. And they train with a per-servo position-
    loop stiffness (servo_kp_scale; Plan B = x4 on hip roll, ankle roll and
    knee), which the robot's servos must realise: the firmware's gain table
    (main/servo_gains.h) is checked against it at compile time. A prototype
    run has no held servos and every factor 1."""
    names = list(getattr(env, "_servo_names", env._act_names))
    held = dict(getattr(env, "held_joints", {}) or {})
    scale = np.asarray(getattr(env, "servo_kp_scale", np.ones(len(names))),
                       dtype=float)
    assert len(scale) == len(names), (len(scale), len(names))
    missing = [n for n in names if n not in ID_BY_ROLE]
    if missing:
        raise SystemExit("no servo ID for %s: add the role to ID_BY_ROLE "
                         "(docs/servo-map.md section 2.1)" % missing)
    held_names = [n for n in names if n in held]
    cap = max(1, len(held_names))       # C++ has no zero-length arrays
    pad = cap - len(held_names)
    w("// -- servos beyond the policy's joints ----------------------------------")
    w("// HELD servos: actuated by the plant at a fixed target the policy never")
    w("// commands (the robot's neck and arms). The firmware writes each one its")
    w("// target every armed tick. kNumHeld may be 0; the arrays then carry one")
    w("// unused entry, because C++ has no zero-length arrays.")
    w("inline constexpr int kNumHeld = %d;" % len(held_names))
    w("inline constexpr const char* kHeldNames[%d] = {%s};"
      % (cap, ", ".join(['"%s"' % n for n in held_names] + ['""'] * pad)))
    w("inline constexpr uint8_t kHeldServoId[%d] = {%s};"
      % (cap, ", ".join([str(ID_BY_ROLE[n]) for n in held_names]
                        + ["0"] * pad)))
    w("inline constexpr float kHeldTarget[%d] = %s;   // rad, sim joint frame"
      % (cap, farr([np.deg2rad(held[n]) for n in held_names] + [0.0] * pad)))
    w("// Position-loop stiffness factor per actuated servo, as trained")
    w("// (servo_kp_scale): 1 = the servo's factory P. main/servo_gains.h must")
    w("// raise P exactly where this is above 1.")
    w("inline constexpr int kNumPlantServos = %d;" % len(names))
    w("inline constexpr uint8_t kPlantServoId[kNumPlantServos] = {%s};"
      % ", ".join(str(ID_BY_ROLE[n]) for n in names))
    w("inline constexpr float kServoKpScale[kNumPlantServos] = %s;"
      % farr(scale))


def write_vectors(env, samples, path, profile=None):
    L = []
    w = L.append
    w("// GENERATED by tools/gen_obs_spec.py -- do not edit.")
    w("// Real walker_env._obs() frames (domain randomisation off).")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "obs_vectors.h"))
    w("#include <stddef.h>")
    w("")
    w("namespace obs_vectors {")
    w("")
    w("inline constexpr int kNumJoints = %d;" % env._nq_act)
    w("inline constexpr int kNumCmd = %d;" % env._ncmd)
    w("inline constexpr int kFrameDim = %d;" % env.obs_frame)
    w("")
    w("struct Case {")
    w("    float q[kNumJoints]; float dq[kNumJoints];")
    w("    float up[3]; float gyro[3]; float prev_action[kNumJoints];")
    w("    float phase; float cmd[kNumCmd];")
    w("    float frame[kFrameDim];")
    w("};")
    w("inline const Case kCases[] = {")
    for s in samples:
        w("    {%s, %s, %s, %s, %s, %s, %s,"
          % (farr(s["q"]), farr(s["dq"]), farr(s["up"]), farr(s["gyro"]),
             farr(s["prev"]), fl(s["phase"]), farr(s["cmd"])))
        w("     %s}," % farr(s["frame"]))
    w("};")
    w("inline constexpr size_t kNumCases = sizeof kCases / sizeof kCases[0];")
    w("")
    w("}  // namespace obs_vectors")
    w("")
    with open(path, "w") as f:
        f.write("\n".join(L))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run",
                    help="run under sim/runs/ whose config defines the spec")
    ap.add_argument("--samples", type=int, default=8)
    ap.add_argument("--profile", default=None,
                    help="write policy profile <name>'s set under "
                         "build/policy/<name>/ instead of the deployed "
                         "headers (tools/policy_profile.py)")
    args = ap.parse_args()
    profile = policy_profile.check(args.profile)
    out = policy_profile.files(profile)
    spec_out, vec_out = out["spec_h"], out["obs_vectors_h"]

    if not args.run:
        raise SystemExit(
            "name the run: --run <run under sim/runs/>.  There is no default: "
            "the header this writes IS the deployed observation layout, and "
            "an argument-less run would silently re-point the firmware's idea "
            "of its own obs at some other policy (gen_policy_weights.py has "
            "the same guard).  The run currently deployed is named in "
            "kRunName in %s." % os.path.relpath(SPEC_OUT, ROOT))

    run_dir = (args.run if os.path.isdir(args.run)
               else os.path.join(ROOT, "sim", "runs", args.run))
    cfg, env = build_env(run_dir)
    cfg["_run"] = run_dir
    if not env.imu_obs:
        raise SystemExit("refusing to export: the deployed run must be "
                         "imu_obs=True (the robot has no linvel/height sensor)")
    if env.action_map != "full":
        raise SystemExit(
            "refusing to export: action_map %r -- the firmware implements "
            "'full' only (obs/actuation.h actionToAngles; "
            "tools/export_policy_weights.py refuses the same)"
            % env.action_map)
    policy_profile.refuse_reference_residual(cfg, os.path.basename(os.path.normpath(run_dir)))
    rise = rise_ref(cfg, env)
    walk = walk_ref(cfg, env)
    samples = sample_frames(env, args.samples)
    os.makedirs(os.path.dirname(spec_out), exist_ok=True)
    os.makedirs(os.path.dirname(vec_out), exist_ok=True)
    ids = write_spec(cfg, env, spec_out, profile, rise is not None, walk is not None)
    if rise is not None:
        write_rise_ref(rise, out["rise_ref_h"], profile)
        print("reference : %s, %d frames, residual %g rad, from the front at frame %d"
              % (rise["name"], rise["frames"], rise["residual"], rise["prone_start"]))
    elif os.path.exists(out["rise_ref_h"]):
        os.remove(out["rise_ref_h"])       # the set's last run had one
    if walk is not None:
        write_walk_ref(walk, out["walk_ref_h"], profile)
        print("reference : %s, coast to %g rad, shaper %g Hz" % (walk["name"], walk["coast"], walk["shaper"]))
    elif os.path.exists(out["walk_ref_h"]):
        os.remove(out["walk_ref_h"])
    write_vectors(env, samples, vec_out, profile)
    print("run       : %s (%s)" % (args.run, cfg["xml_path"]))
    print("obs       : %d joints, %d cmd, hist %d -> frame %d, obs %d"
          % (env._nq_act, env._ncmd, env.obs_hist_len, env.obs_frame,
             env.obs_frame * env.obs_hist_len))
    print("action->ID: %s"
          % ", ".join("%s=%d" % (n, i) for n, i in zip(env._act_names, ids)))
    print("profile   : %s" % (profile or "(deployed)"))
    print("wrote %s" % spec_out)
    print("wrote %s (%d cases)" % (vec_out, len(samples)))


if __name__ == "__main__":
    main()
