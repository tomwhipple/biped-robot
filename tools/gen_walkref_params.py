#!/usr/bin/env python3
"""Generate the firmware walking reference's constants from a recorded reference npz (#417).

Run:  .venv/bin/python tools/gen_walkref_params.py            # writes the committed header
      .venv/bin/python tools/gen_walkref_params.py --check    # exit 1 if the committed header differs

What it writes: firmware/components/walkref/include/walkref/params.h, the constants of
firmware/components/walkref (the C++ port of sim/walk_ref_analytic.py controller `analytic9`; with the
range input at its "no return" value kRangeMax it is `analytic7` bit for bit -- the v9 npz carries every
v7 constant at v7's value, and the generator checks that against sim/walk_ref_v6ar_v7.npz):

  - the reference's scalars and its five 7-term harmonic tables, from the npz
    (walk_ref_analytic.load_consts: exactly what both training envs read), rounded to float32;
  - v8/v9's range-reaction times and threshold also as float64 (the timer and the trigger compare in
    double, as the Python does), and the range sensor's "no return" reading (range_sensor.DEFAULTS);
  - CAL_W (v6's per-leg tilt layout, walk_ref_analytic.CAL_W);
  - the residual map of the deploy candidate: per policy joint the residual scale
    (walk_ref_analytic.residual_scale: --residual on hip yaw / roll and ankle roll, --residual-pitch
    on hip pitch, knee and ankle pitch) and the policy range (lo, hi) the env clips the target to.
    The range and the joint order come from the env itself (walker_env.BimoWalkerEnv built from
    --config, the referee's b1 config the deploy candidate shares), so they cannot drift from it.

The firmware implements the terms that are live at the recorded parameters. The terms that are
off there (each one is skipped outright by the Python at its committed 0) are refused here: a
reference that switches one on fails generation instead of compiling into a controller that
ignores it. The list is OFF_TERMS below; docs/design-v6/2026-12-24-walk-ref-firmware.md section 2.

Deterministic: the same npz, config and plant give the same bytes (tests/test_walkref_firmware.py
regenerates and compares).
"""
import argparse
import hashlib
import inspect
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

DEFAULT_NPZ = os.path.join(ROOT, "sim", "walk_ref_v6ar_v9.npz")
V7_NPZ = os.path.join(ROOT, "sim", "walk_ref_v6ar_v7.npz")
DEFAULT_CFG = os.path.join(ROOT, "sim", "walk_ref_referee_b1_config.json")
OUT = os.path.join(ROOT, "firmware", "components", "walkref", "include", "walkref", "params.h")

# version flags the npz must carry (a v9 K carries every earlier version's keys)
VERSION_FLAGS = ("v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9")

# terms the firmware does not implement: (key, value it must have, why the term is then inert)
OFF_TERMS = (
    ("fb_kx", 0.0, "v1 foot placement from the capture tilt (sagittal): off"),
    ("fb_ky", 0.0, "v1 foot placement (lateral): off"),
    ("cs_kx", 0.0, "v2 catch step (sagittal): off, so the feedback's foot offsets stay 0"),
    ("cs_ky", 0.0, "v2 catch step (lateral): off"),
    ("ad_el", 0.0, "v3 elbows as wall sensors: off, so only the two shoulders are read"),
    ("pz_pitch", 0.0, "v4 forward lean at the wall: off"),
    ("pz_x", 0.0, "v4 trunk shift at the wall: off"),
    ("rx_ramp", 0.0, "v4 back-off speed ramp: off (the pause rule is implemented)"),
    ("on_gate", 0.0, "v5 state-based step start: off"),
    ("on_t", 0.0, "v5 onset window (ankle gains, trunk shift): off"),
    ("on_a", 0.0, "v5 onset acceleration limit: off"),
    ("st_k", 0.0, "v5 per-leg stance trim: off"),
    ("rg_side", 0.0, "v8 range turn side: the command's turn sign only (0; 1 last, 2 alternate, 3 fan: not ported)"),
    ("rg_clear", 0.0, "v9 turn until the reading clears: off, so a range reaction runs its full timer"),
    ("rg_tlift", 0.0, "v9 higher swing in a range turn: off"),
    ("rg_slow", 0.0, "v9 slow-and-steer before the trigger: off (rg_steer, rg_tmin are then unused)"),
)

# the scalars the firmware reads, in the header's order: (K key, C name, comment)
SCALARS = (
    # gait (section 2 of the walk-ref record)
    ("ds", "kDs", "double-support fraction of each step"),
    ("drop", "kDrop", "m, pelvis below straight legs while walking"),
    ("stand_drop", "kStandDrop", "m, ... at stand"),
    ("pitch", "kPitch", "rad, torso forward pitch while walking"),
    ("x_trunk", "kXTrunk", "m, trunk x offset at the walking crouch (plant statics)"),
    ("x_trunk_stand", "kXTrunkStand", "m, ... at the stand"),
    ("y_foot", "kYFoot", "m, ankle points this much wider than the hips"),
    ("Tc", "kTc", "s, LIPM time constant sqrt(z_com / g)"),
    ("zmp_y", "kZmpY", "m, single-support lateral ZMP target"),
    ("kappa_x", "kKappaX", "CoM shift per pelvis shift, x"),
    ("kappa_y", "kKappaY", "CoM shift per pelvis shift, y"),
    ("sway_gain", "kSwayGain", "x the LIPM sway"),
    ("sway_lead", "kSwayLead", "rad of phase the sway leads"),
    ("zmp_x_beta", "kZmpXBeta", "LIPM share of the sagittal ZMP correction"),
    ("lift", "kLift", "m, swing apex at the largest command"),
    ("lift_slow", "kLiftSlow", "m, ... at a slow one"),
    ("sag_L", "kSagL", "deg, foot-off sag feed-forward, left stance"),
    ("sag_R", "kSagR", "deg, ... right stance"),
    ("sag_ankle_share", "kSagAnkleShare", "its share at the ankle roll"),
    ("swing_match", "kSwingMatch", "1: swing leaves / lands at the sweep's speed"),
    ("ankle_max", "kAnkleMax", "rad, |ankle pitch| cap"),
    ("vx_max", "kVxMax", "m/s forward"),
    ("vx_back", "kVxBack", "m/s backward"),
    ("vy_max", "kVyMax", "m/s sideways"),
    ("wz_max", "kWzMax", "rad/s turn (v7: 0.5)"),
    ("t_sway_on", "kTSwayOn", "s, engagement ramps"),
    ("t_step_on", "kTStepOn", "s"),
    ("t_step_off", "kTStepOff", "s"),
    ("t_sway_off", "kTSwayOff", "s"),
    ("t_cmd", "kTCmd", "s, command filter time constant"),
    ("stand_band", "kStandBand", "|cmd| above this on any axis is moving (the env's cmd_stand_band)"),
    # geometry (gen_plant_v6.DesignParams)
    ("hip_sep", "kHipSep", "m"),
    ("hip_z", "kHipZ", "m"),
    ("d_yaw_roll", "kDYawRoll", "m"),
    ("d_roll_pitch", "kDRollPitch", "m"),
    ("thigh", "kThigh", "m"),
    ("shank", "kShank", "m"),
    ("d_ankle", "kDAnkle", "m"),
    ("z_ankle0", "kZAnkle0", "m, ankle-roll point below the torso origin, straight legs"),
    # IMU feedback (fb_step / fb_step2)
    ("fb_ka", "kFbKa", "stance ankle pitch, rad per rad of capture tilt"),
    ("fb_kr", "kFbKr", "stance ankle roll, rad per rad"),
    ("fb_kh", "kFbKh", "torso pitch, rad per rad of tilt"),
    ("fb_tau", "kFbTau", "s, tilt baseline time constant at stand"),
    ("fb_tau_walk", "kFbTauWalk", "s, ... while stepping (0: frozen)"),
    ("fb_lp", "kFbLp", "s, low-pass on the capture tilt (0: none)"),
    ("fb_a_max", "kFbAMax", "rad, clip of the three feedback outputs"),
    # v2 tracking gains
    ("k_vy", "kKVy", "vy walked = k x the command"),
    ("k_back", "kKBack", "backward vx walked = k x the command"),
    ("k_wz", "kKWz", "wz walked = k x the command"),
    # v3 wall reaction (shoulder encoders), v4 pause, v5 ramp-in
    ("ad_thr", "kAdThr", "rad, shoulder deflection past its baseline that is a wall"),
    ("ad_abs", "kAdAbs", "1: a shoulder deflected either way counts (0: pushed back only)"),
    ("ad_tau", "kAdTau", "s, the shoulder baselines' EMA (frozen while reacting)"),
    ("ad_arm", "kAdArm", "s from the start before the detector may fire"),
    ("rx_vmin", "kRxVmin", "m/s, walking forward = the command's vx above this"),
    ("rx_pause", "kRxPause", "s, stepping in place after the trigger before the back-off"),
    ("rx_back", "kRxBack", "s, back-off"),
    ("rx_turn", "kRxTurn", "s, turn in place after it"),
    ("rx_ret", "kRxRet", "m/s, back-off speed"),
    ("rx_wz", "kRxWz", "rad/s, the reaction's turn"),
    ("rx_lift", "kRxLift", "share of the swing lift taken out in the back-off"),
    ("rx_rise", "kRxRise", "s, h's ramp in (v5: 0.08)"),
    ("rx_fall", "kRxFall", "s, h's ramp out"),
    ("rx_blend", "kRxBlend", "s, back-off -> turn cross-fade"),
    # v6 stand calibration
    ("cal_tau", "kCalTau", "s, the stand integrator's time constant"),
    ("cal_t0", "kCalT0", "s, standing still this long before it integrates"),
    ("cal_max", "kCalMax", "rad, |rock_hat| clip"),
    # v8 range trigger, v9 range reaction (sections 28-29 of the walk-ref record)
    ("rg_x", "kRgX", "m, a range reading below this is a wall ahead (v8 0.35, v9 0.25)"),
    ("rg_arm", "kRgArm", "s from the start before the range trigger may fire"),
    ("rg_idle", "kRgIdle", "1: the range trigger fires only while no reaction runs"),
    ("rg_back", "kRgBack", "s, a range reaction's back-off (the arm's: rx_back)"),
    ("rg_ret", "kRgRet", "m/s, its back-off speed"),
    ("rg_turn", "kRgTurn", "s, its turn in place"),
    ("rg_lift", "kRgLift", "share of the swing lift taken out in a range back-off"),
)
# ... also as float64 (the C++ compares the double timer and the reading with them as the Python does)
DOUBLES = (("rg_x", "kRgXD"), ("rg_arm", "kRgArmD"), ("rg_back", "kRgBackD"), ("rg_turn", "kRgTurnD"))
ARRAYS = (("ky_h", "kKyH", "lateral sway harmonics (odd: 1, 3, ..., 13)"),
          ("by_h", "kByH", "unit trapezoid's sine coefficients"),
          ("kx_h", "kKxH", "sagittal harmonics of theta = 2 phase (1..7)"),
          ("ax_h", "kAxH", "sawtooth cosine coefficients"),
          ("bx_h", "kBxH", "sawtooth sine coefficients"))


def f32(v):
    """the C literal of v rounded to float32 (shortest text that round-trips the float32)"""
    x = np.float32(v)
    if not np.isfinite(x):
        raise ValueError(f"non-finite constant {v!r}")
    if x != 0 and (abs(x) < 1e-4 or abs(x) >= 1e6):
        s = np.format_float_scientific(x, unique=True, trim="0")       # numpy's shortest float32 round trip
    else:
        s = np.format_float_positional(x, unique=True, trim="0")
    if s.endswith("."):
        s += "0"
    assert np.float32(float(s)) == x, (v, s)
    return s + "f"


def f64(v):
    """the C literal of the float64 v (Python's shortest round trip; C parses it to the same double)"""
    x = float(v)
    if not np.isfinite(x):
        raise ValueError(f"non-finite constant {v!r}")
    s = repr(x)
    assert float(s) == x
    return s


def env_residual(cfg_path, residual, residual_pitch, walk_ref):
    """(policy joint names, lo, hi, per-joint residual scale, stand band) from the env built on cfg_path"""
    import walker_env as WE
    import walk_ref_analytic as WRA
    import paths
    cfg = json.load(open(cfg_path))
    params = set(inspect.signature(WE.BimoWalkerEnv.__init__).parameters)
    kw = {k: v for k, v in cfg.items() if k in params}
    kw.pop("world", None)
    kw.update(xml_path=paths.resolve_plant(cfg["xml_path"]), walk_ref=walk_ref, walk_ref_residual=residual,
              walk_ref_residual_pitch=residual_pitch, walk_ref_feedback=True, domain_rand=False,
              command_mode=True, ext_cmd=True, actuator_model="sts3215", imu_obs=True, getup=False,
              cmd_fixed=None, recover_mix=0.0, render_mode=None)       # as eval_precision.make_env
    if WRA.load_consts(WRA.resolve_walk_ref(walk_ref)).get("v8"):
        kw["range_sensor"] = True       # analytic8 / 9 refuse to build without it (eval_precision.with_range_sensor)
    env = WE.BimoWalkerEnv(**kw)
    names = list(env._act_names)
    scale = np.broadcast_to(np.asarray(env._wr_scale, float), (len(names),)).copy()
    want = WRA.residual_scale(names, residual, residual_pitch)
    assert np.array_equal(scale, want), (scale, want)
    return names, np.asarray(env._lo, float), np.asarray(env._hi, float), scale, float(env.cmd_stand_band), env


def generate(npz, cfg_path, residual, residual_pitch):
    import walk_ref_analytic as WRA
    import range_sensor
    K = WRA.load_consts(npz)
    for fl in VERSION_FLAGS:
        if not K.get(fl):
            raise SystemExit(f"{npz}: not a v9 reference (no {fl!r} flag); the firmware ports analytic9")
    # the firmware's v7 is this header with the range at kRangeMax: every v7 constant must be v7's
    K7 = WRA.load_consts(V7_NPZ)
    for k, v in K7.items():
        if not np.array_equal(np.asarray(v), np.asarray(K[k])):
            raise SystemExit(f"{npz}: {k} = {K[k]} differs from analytic7's {v} ({os.path.relpath(V7_NPZ, ROOT)}): "
                             "the firmware's sensor-less mode would no longer be analytic7")
    if K["rg_idle"] not in (0.0, 1.0):
        raise SystemExit(f"{npz}: rg_idle = {K['rg_idle']}: the firmware takes 0 or 1")
    rmax = float(range_sensor.DEFAULTS["max_range"])
    if not rmax >= K["rg_x"]:
        raise SystemExit("the sensor's no-return reading must not trigger")
    for k, v, why in OFF_TERMS:
        if float(K[k]) != v:
            raise SystemExit(f"{npz}: {k} = {K[k]} but the firmware implements {why.split(':')[0]} only at "
                             f"{k} = {v} ({why})")
    if len(K["ky_h"]) != 7 or len(K["kx_h"]) != 7:
        raise SystemExit("the firmware's harmonic tables are 7 terms")
    ky = np.asarray(K["ky_h"])
    kx = np.asarray(K["kx_h"])
    if not (np.array_equal(ky, np.arange(1, 14, 2)) and np.array_equal(kx, np.arange(1, 8))):
        raise SystemExit("the firmware's harmonic recurrences assume ky_h = 1, 3, ..., 13 and kx_h = 1..7")
    names, lo, hi, scale, band, _env = env_residual(cfg_path, residual, residual_pitch, "analytic9"
                                                    if os.path.abspath(npz) == os.path.abspath(DEFAULT_NPZ)
                                                    else npz)
    if names != list(WRA.LEG_JOINTS):
        raise SystemExit(f"the env's policy joints {names} are not LEG_JOINTS {WRA.LEG_JOINTS}: the firmware's "
                         "output order is LEG_JOINTS; add a permutation before using this config")
    if float(K["stand_band"]) != band:
        raise SystemExit(f"the npz's stand_band {K['stand_band']} is not the env's cmd_stand_band {band} "
                         "(env_setup overrides it with the env's): regenerate with the env's band")
    sha = hashlib.sha256(open(npz, "rb").read()).hexdigest()
    z = np.load(npz, allow_pickle=False)
    version = str(z["version"])
    rel = os.path.relpath(npz, ROOT)
    L = []
    w = L.append
    w("// GENERATED by tools/gen_walkref_params.py -- do not edit. Regenerate:")
    w("//   .venv/bin/python tools/gen_walkref_params.py   (tests/test_walkref_firmware.py checks the bytes)")
    w("//")
    w(f"// source:   {rel} ({version})")
    w(f"//           sha256 {sha}")
    w(f"// residual: {os.path.relpath(cfg_path, ROOT)} + walk_ref_residual {residual:g}, "
      f"walk_ref_residual_pitch {residual_pitch:g}")
    w("// Every value is the npz's float64 constant rounded to float32 (the k*D doubles: the float64 itself).")
    w(f"// Every analytic7 constant equals {os.path.relpath(V7_NPZ, ROOT)}'s (checked), so with the range input at")
    w("// kRangeMax the component is analytic7.")
    w("//")
    w("// Terms the firmware does not implement, refused by the generator unless at these values:")
    for k, v, why in OFF_TERMS:
        w(f"//   {k:<9} {v:g}   {why}")
    w("#pragma once")
    w("")
    w("namespace walkref {")
    w("namespace gen {")
    w("")
    w(f"inline constexpr const char* kSourceSha256 = \"{sha}\";")
    w(f"inline constexpr const char* kSourceVersion = \"{version}\";")
    w("")
    for k, c, com in SCALARS:
        w(f"inline constexpr float {c} = {f32(K[k])};  // {k}: {com}")
    w("")
    w("// v8 / v9's threshold and times in float64: the reaction's timer is a double (walkref.h State) and the")
    w("// Python sums and compares these in float64")
    for k, c in DOUBLES:
        w(f"inline constexpr double {c} = {f64(K[k])};  // {k}")
    w("")
    w("// the range sensor's reading with no return within its range (sim/range_sensor.py DEFAULTS max_range):")
    w("// what the controller is given on a timeout, an invalid status or with no sensor (>= kRgX: never a trigger)")
    w(f"inline constexpr float kRangeMax = {f32(rmax)};")
    w("")
    w("inline constexpr int kNHarm = 7;")
    for k, c, com in ARRAYS:
        vals = ", ".join(f32(v) for v in np.asarray(K[k], float))
        w(f"// {k}: {com}")
        w(f"inline constexpr float {c}[kNHarm] = {{{vals}}};")
    w("")
    w("// v6: the leg targets carry -rock_hat x kCalW (LEG_JOINTS order; walk_ref_analytic.CAL_W)")
    w(f"inline constexpr float kCalW[12] = {{{', '.join(f32(v) for v in WRA.CAL_W)}}};")
    w("")
    w("// the residual map, policy joint order = LEG_JOINTS (L hip_yaw, hip_roll, hip_pitch, knee, ankle,")
    w("// ankle_roll, then R): target = clip(reference + kResScale * clip(action, -1, 1), kLo, kHi)")
    w(f"inline constexpr float kResScale[12] = {{{', '.join(f32(v) for v in scale)}}};")
    w(f"inline constexpr float kLo[12] = {{{', '.join(f32(v) for v in lo)}}};")
    w(f"inline constexpr float kHi[12] = {{{', '.join(f32(v) for v in hi)}}};")
    w("")
    w("}  // namespace gen")
    w("}  // namespace walkref")
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--npz", default=DEFAULT_NPZ)
    ap.add_argument("--config", default=DEFAULT_CFG, help="the env config the residual map's range is built from")
    ap.add_argument("--residual", type=float, default=0.15)
    ap.add_argument("--residual-pitch", type=float, default=0.05)
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--check", action="store_true", help="compare with --out instead of writing it")
    a = ap.parse_args(argv)
    text = generate(a.npz, a.config, a.residual, a.residual_pitch)
    if a.check:
        old = open(a.out).read() if os.path.exists(a.out) else None
        if old != text:
            print(f"{a.out}: differs from the generator's output (regenerate it)", file=sys.stderr)
            return 1
        print(f"{a.out}: up to date")
        return 0
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        f.write(text)
    print(a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
