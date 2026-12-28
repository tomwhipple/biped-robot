#!/usr/bin/env python3
"""Generate the command envelope the robot enforces, from the deployed run.

Run:  .venv/bin/python tools/gen_envelope.py --run <deployed run> [--profile <name>]
      (`make policy` runs it per policy set, from firmware/deployed/)

--run is REQUIRED, like gen_obs_spec.py: the envelope is a property of the
policy that is flashed, so it may only change because somebody said which run
to deploy. The run is a name under sim/runs/ or a path to a run directory.

What a run trained on, and where this reads it (docs/training.md section 4):

  forward  vx   U(cmd_v_range)                     config.json cmd_v_range
  backward vx   U(cmd_back_range), <0              code default, NOT in config.json
  lateral  |vy| U(0.1, cmd_vy_range), either sign  code default, NOT in config.json
  turn     |wz| <= cmd_w_range                     config.json cmd_w_range
  crouch   1.0, or cmd_crouch_range, or (for an    config.json cmd_crouch_range,
           ext_mix crouch slice) crouch_range      ext_mix; crouch_range = code default

train_mjx.py has no flag for cmd_back_range, cmd_vy_range or crouch_range, so a
run never records them: they are the defaults of the env's constructor
(sim/walker_env.py BimoWalkerEnv, which sim/mjx/env_mjx.py mirrors; a test pins
that the two agree). They are resolved from those defaults HERE, at generation
time, and recorded with the word "default" in the generated file -- not copied
into this script, where they would drift from the env. The 0.1 m/s floor of the
sidestep draw is a literal in both envs (`uniform(0.1, cmd_vy_range)`); it is
CMD_VY_DRAW_MIN below, and tests/test_cmd_envelope.py greps the env sources so
a change there fails.

Whether a band was trained at all follows the command mix: walk_submix
(backward, sidestep) fractions of the walk commands, ext_cmd for the extended
channels. A band that was never drawn is generated as absent (0, 0): the robot
snaps a command into it to a stand.

Writes, per policy profile (tools/policy_profile.py):

  linkproto/cmd_envelope.h     the firmware's constants (namespace linkproto)
  linkproto/cmd_envelope.py    the Python twin link/protocol.py reads
  vectors/cmd_envelope_vectors.h   the clamp, run through link/protocol.py's
                                   Python on this envelope, for the host test
"""
import argparse
import importlib.util
import inspect
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "sim"))
sys.path.insert(0, os.path.join(ROOT, "link"))
sys.path.insert(0, HERE)

import numpy as np                                     # noqa: E402
import policy_profile                                  # noqa: E402

# env_mjx.py / walker_env.py: `jax.random.uniform(rs[7], minval=0.1, ...)` and
# `rng.uniform(0.1, self.cmd_vy_range)`: the sidestep draw's lower bound.
CMD_VY_DRAW_MIN = 0.1

# The constructor arguments the envelope reads. cfg (config.json) wins; the
# env's own default is used, and recorded as such, when the run did not say.
KEYS = ("ext_cmd", "cmd_v_range", "cmd_w_range", "cmd_back_range",
        "cmd_vy_range", "cmd_crouch_range", "crouch_range", "ext_mix",
        "walk_submix", "sway_vy")
# Opt-in settings (#263, #266): read only when the run's config.json has them on, so a run that
# trained without them generates byte-identical files (headers.sha256 pins them).
#   cmd_volume > 0   walks drawn from the whole volume (sim/cmd_kernel.py volume_cmd): every band
#                    opens down to zero and reaches the volume's axes
#   cmd_slew         the command slew's rates (vx, vy, wz): the firmware's cmdslew runs them
#                    (a run trained without it can be given rates at deploy time: slew_override())
# A volume-trained run's header and twin also carry the volume's planar ellipse (volume_axes()):
# the robot holds (vx, vy) inside it (linkproto::clampToVolume, protocol.py clamp_to_volume).
OPT_KEYS = ("cmd_volume", "cmd_slew")
# What `make deploy CMD_SLEW=` accepts per channel (m/s^2, m/s^2, rad/s^2). The stop ramps at the
# same rate, so a rate that is too low walks on after the stick is let go (0.24 m/s at 0.05 m/s^2:
# 4.8 s), and one that is too high is no ramp (a full stick in one 20 ms tick): both are typos.
SLEW_OVERRIDE_MIN, SLEW_OVERRIDE_MAX = 0.05, 50.0


def env_defaults():
    """The default of each KEYS argument of walker_env.BimoWalkerEnv."""
    from walker_env import BimoWalkerEnv
    sig = inspect.signature(BimoWalkerEnv.__init__).parameters
    return {k: sig[k].default for k in KEYS}


def slew_override(cfg, spec):
    """The slew rates `make deploy CMD_SLEW=vx,vy,wz` gives a run that trained without them (#266),
    or None when nothing was given (None or "") or the run trained with exactly these rates. A bad
    value, or rates other than the run's own, is a SystemExit: the policy knows its own ramp."""
    if spec is None or spec == "":
        return None
    from cmd_kernel import parse_slew
    try:
        rates = parse_slew(spec)
        if rates is None:
            raise ValueError("no rates in %r" % (spec,))
    except ValueError as e:
        raise SystemExit("CMD_SLEW=%s: want three rates vx,vy,wz (m/s^2, m/s^2, rad/s^2): %s"
                         % (spec, e))
    if not all(SLEW_OVERRIDE_MIN <= r <= SLEW_OVERRIDE_MAX for r in rates):
        raise SystemExit("CMD_SLEW=%s: each rate must be %g..%g"
                         % (spec, SLEW_OVERRIDE_MIN, SLEW_OVERRIDE_MAX))
    own = parse_slew(cfg.get("cmd_slew") or None)
    if own is None:
        return rates
    if own != rates:
        raise SystemExit("CMD_SLEW=%s: this run trained with its own command slew, cmd_slew %s in "
                         "its config.json. Deploy it without CMD_SLEW."
                         % (spec, ",".join("%g" % r for r in own)))
    return None


def read_source(cfg, defaults=None, cmd_slew=None):
    """{key: value} and {key: "config" | "default"} for the KEYS. cmd_slew: rates given at deploy
    time to a run trained without them (slew_override), recorded as "override"."""
    defaults = env_defaults() if defaults is None else defaults
    val, where = {}, {}
    for k in KEYS:
        if k in cfg and cfg[k] is not None:
            val[k], where[k] = cfg[k], "config"
        else:
            val[k], where[k] = defaults[k], "default"
        if isinstance(val[k], (list, tuple)):
            val[k] = [float(x) for x in val[k]]
        elif not isinstance(val[k], bool):
            val[k] = float(val[k])
    if cfg.get("cmd_volume"):
        val["cmd_volume"], where["cmd_volume"] = float(cfg["cmd_volume"]), "config"
    if cfg.get("cmd_slew"):
        from cmd_kernel import parse_slew
        val["cmd_slew"] = [float(x) for x in parse_slew(cfg["cmd_slew"])]
        where["cmd_slew"] = "config"
    rates = slew_override(cfg, cmd_slew)
    if rates is not None:
        val["cmd_slew"], where["cmd_slew"] = [float(x) for x in rates], "override"
    return val, where


def bands(src):
    """The envelope, a pure function of the resolved training settings.

    Returns {v_fwd_min, v_fwd_max, v_back_min, v_back_max, vy_min, vy_max,
    w_max, crouch_min}: magnitudes, >= 0. A band that was not trained is
    (0, 0)."""
    ext = bool(src["ext_cmd"])
    mix = list(src["ext_mix"]) if ext else []
    p_crouch = mix[1] if len(mix) > 1 else 0.0
    p_sway = mix[6] if len(mix) > 6 else 0.0
    p_back, p_side = src["walk_submix"] if ext else (0.0, 0.0)
    v_lo, v_hi = src["cmd_v_range"]
    out = dict(v_fwd_min=v_lo, v_fwd_max=v_hi, v_back_min=0.0, v_back_max=0.0,
               vy_min=0.0, vy_max=0.0, w_max=src["cmd_w_range"],
               crouch_min=1.0)
    if p_back > 0.0:
        b_lo, b_hi = sorted(abs(x) for x in src["cmd_back_range"])
        out.update(v_back_min=b_lo, v_back_max=b_hi)
    if p_side > 0.0:
        out.update(vy_min=CMD_VY_DRAW_MIN, vy_max=src["cmd_vy_range"])
    if p_sway > 0.0:
        # sway commands an oscillating vy through zero: no hole under it
        out.update(vy_min=0.0, vy_max=max(out["vy_max"], src["sway_vy"]))
    if ext and src.get("cmd_volume", 0.0) > 0.0:
        # the volume draw (sim/cmd_kernel.py volume_axes): continuous from zero to each axis
        b_hi = max(abs(x) for x in src["cmd_back_range"])
        out.update(v_fwd_min=0.0, v_back_min=0.0, v_back_max=max(out["v_back_max"], b_hi),
                   vy_min=0.0, vy_max=max(out["vy_max"], src["cmd_vy_range"]))
    if ext:
        crouch = src["cmd_crouch_range"][0]
        if p_crouch > 0.0:
            crouch = min(crouch, src["crouch_range"][0])
        out["crouch_min"] = crouch
    return out


def volume_axes(src):
    """A volume-trained run's planar ellipse (fwd, back, lat), m/s: sim/cmd_kernel.py volume_axes,
    the semi-axes its volume draw reached. None for any other run (bands() opens the volume under
    the same condition)."""
    if not (bool(src["ext_cmd"]) and src.get("cmd_volume", 0.0) > 0.0):
        return None
    from cmd_kernel import volume_axes as axes
    return tuple(float(x) for x in axes(src["cmd_v_range"], src["cmd_back_range"],
                                        src["cmd_vy_range"], src["cmd_w_range"])[:3])


def load_config(run):
    run_dir = run if os.sep in run else os.path.join(ROOT, "sim", "runs", run)
    path = os.path.join(run_dir, "config.json")
    if not os.path.isfile(path):
        raise SystemExit("no %s: name a run under sim/runs/ or give its "
                         "directory" % path)
    with open(path) as f:
        return os.path.basename(os.path.normpath(run_dir)), json.load(f)


def fl(x):
    s = "%.9g" % float(x)
    if not any(c in s for c in ".eEn"):
        s += ".0"
    return s + "f"


def _fmt(x):
    return "%.9g" % float(x)


def write_header(path, profile, run, band, src, where):
    L = []
    w = L.append
    w("// GENERATED by tools/gen_envelope.py -- do not edit.")
    w("// Source: sim/runs/%s/config.json (+ BimoWalkerEnv defaults where the"
      % run)
    w("// run records nothing: marked `default` below).")
    w("//")
    w("// The command envelope of the deployed policy: the region of commands it")
    w("// was trained on. clampToEnvelope() / clampExtToEnvelope() (protocol.cpp)")
    w("// enforce it; link/cmd_envelope.py is the Python twin. A speed below a")
    w("// band's minimum is a hole in the training distribution, not a slow walk,")
    w("// and is snapped to a stand. A band that was never trained is 0..0.")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "cmd_envelope.h"))
    w("")
    slew = src.get("cmd_slew")
    if slew and where["cmd_slew"] == "override":
        w("// OVERRIDE: the run trained WITHOUT a command slew. These rates were given at")
        w("// deploy time (make deploy CMD_SLEW=%s, kept in" % ",".join(_fmt(x) for x in slew))
        w("// firmware/deployed/policies.txt): the firmware's cmdslew rate-limits")
        w("// (vx, vy, wz) ahead of the observation at them.")
        w("#define LINKPROTO_CMD_SLEW 1")
        w("")
    elif slew:
        w("// The run trained with the command slew (cmd_slew, sim/cmd_kernel.py): the")
        w("// firmware's cmdslew rate-limits (vx, vy, wz) ahead of the observation at")
        w("// these rates. A run without it defines none of this, and the slew is off.")
        w("#define LINKPROTO_CMD_SLEW 1")
        w("")
    vol = volume_axes(src)
    if vol:
        w("// The run trained on the full command volume (cmd_volume, sim/cmd_kernel.py):")
        w("// (vx, vy) drawn inside an ellipse, so clampToVolume() (protocol.cpp) holds a")
        w("// command inside it too, not only inside each axis's band. A run without it")
        w("// defines none of this.")
        w("#define LINKPROTO_CMD_VOLUME 1")
        w("")
    w("namespace linkproto {")
    w("")
    w('inline constexpr const char* kEnvelopeRun = "%s";' % run)
    w("")
    w("// forward vx in [kVFwdMin, kVFwdMax]       cmd_v_range (%s)"
      % where["cmd_v_range"])
    w("inline constexpr float kVFwdMin = %s;" % fl(band["v_fwd_min"]))
    w("inline constexpr float kVFwdMax = %s;" % fl(band["v_fwd_max"]))
    w("// backward vx in [-kVBackMax, -kVBackMin]  cmd_back_range (%s)"
      % where["cmd_back_range"])
    w("inline constexpr float kVBackMin = %s;" % fl(band["v_back_min"]))
    w("inline constexpr float kVBackMax = %s;" % fl(band["v_back_max"]))
    w("// lateral |vy| in [kVyMin, kVyMax]         cmd_vy_range (%s)"
      % where["cmd_vy_range"])
    w("inline constexpr float kVyMin = %s;" % fl(band["vy_min"]))
    w("inline constexpr float kVyMax = %s;" % fl(band["vy_max"]))
    w("// turn |wz| <= kWMax                       cmd_w_range (%s)"
      % where["cmd_w_range"])
    w("inline constexpr float kWMax = %s;" % fl(band["w_max"]))
    w("// crouch in [kCrouchMin, 1]                cmd_crouch_range (%s)"
      % where["cmd_crouch_range"])
    w("inline constexpr float kCrouchMin = %s;" % fl(band["crouch_min"]))
    if slew:
        w("// command slew, per control tick at most rate x dt   cmd_slew (%s)" % where["cmd_slew"])
        w("inline constexpr float kSlewVx = %s;  // m/s^2" % fl(slew[0]))
        w("inline constexpr float kSlewVy = %s;  // m/s^2" % fl(slew[1]))
        w("inline constexpr float kSlewWz = %s;  // rad/s^2" % fl(slew[2]))
    if vol:
        w("// the volume's planar ellipse, semi-axes                cmd_volume (config)")
        w("inline constexpr float kVolFwd = %s;   // m/s, vx >= 0" % fl(vol[0]))
        w("inline constexpr float kVolBack = %s;  // m/s, vx < 0 (magnitude)" % fl(vol[1]))
        w("inline constexpr float kVolLat = %s;   // m/s, |vy|" % fl(vol[2]))
    w("")
    w("}  // namespace linkproto")
    w("")
    _write(path, L)


def write_py(path, profile, run, band, src, where):
    L = []
    w = L.append
    w("# GENERATED by tools/gen_envelope.py -- do not edit.")
    w("# Source: sim/runs/%s/config.json (+ BimoWalkerEnv defaults where the"
      % run)
    w("# run records nothing: SOURCE_FROM says which).")
    w("#")
    w("# The Python twin of linkproto/cmd_envelope.h: the command envelope of the")
    w("# policy profile %r (\"\" = the deployed set). link/protocol.py reads it;"
      % (profile or ""))
    w("# a profile's twin is chosen by $BIMO_POLICY. Magnitudes, >= 0; a band")
    w("# that was never trained is 0..0.")
    w('PROFILE = "%s"' % (profile or ""))
    w('RUN = "%s"' % run)
    for k in ("v_fwd_min", "v_fwd_max", "v_back_min", "v_back_max",
              "vy_min", "vy_max", "w_max", "crouch_min"):
        w("%s = %r" % (k.upper(), float(band[k])))
    if src.get("cmd_slew"):
        w("# the command slew's rates (vx m/s^2, vy m/s^2, wz rad/s^2); absent = off")
        w("SLEW = %r" % (tuple(float(x) for x in src["cmd_slew"]),))
    if volume_axes(src):
        w("# the volume's planar ellipse (fwd, back, lat), m/s: clamp_to_volume; absent = none")
        w("VOLUME = %r" % (volume_axes(src),))
    w("")
    w("# The training settings the band was derived from (tools/gen_envelope.py"
      " bands()).")
    w("SOURCE = %r" % (dict(sorted(src.items())),))
    w("SOURCE_FROM = %r" % (dict(sorted(where.items())),))
    w("")
    _write(path, L)


def _write(path, lines):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("\n".join(lines))


def load_twin(path):
    spec = importlib.util.spec_from_file_location("cmd_envelope_gen", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def f32(x):
    return float(np.float32(x))


def clamp_inputs(band):
    """vx / wz probes: every edge of every band, both sides, the holes, past."""
    vs = [0.0]
    for lo, hi, sgn in ((band["v_fwd_min"], band["v_fwd_max"], 1.0),
                        (band["v_back_min"], band["v_back_max"], -1.0)):
        for m in (lo * 0.5, lo * 0.9, lo, (lo + hi) / 2.0, hi, hi * 1.5,
                  hi + 5.0):
            vs.append(sgn * m)
    vs.extend([9.0, -9.0])
    ws = [0.0, 0.5, band["w_max"], band["w_max"] + 1.0,
          -band["w_max"] - 1.0, -0.7]
    return sorted(set(f32(v) for v in vs)), ws


def ext_inputs(band):
    vys = [0.0]
    lo, hi = band["vy_min"], band["vy_max"]
    for m in (lo * 0.5, lo * 0.9, lo, (lo + hi) / 2.0, hi, hi * 1.5, 5.0):
        vys.extend([m, -m])
    cs = [-1.0, band["crouch_min"] * 0.5, band["crouch_min"],
          (band["crouch_min"] + 1.0) / 2.0, 1.0, 2.0]
    return sorted(set(f32(v) for v in vys)), sorted(set(f32(c) for c in cs))


def write_vectors(path, profile, run, band, env):
    import protocol as P
    L = []
    w = L.append
    w("// GENERATED by tools/gen_envelope.py -- do not edit.")
    w("// link/protocol.py's clamp_to_envelope / clamp_ext_to_envelope on the")
    w("// envelope derived from sim/runs/%s/config.json, run through the Python" % run)
    w("// reference; firmware/host/test_protocol.cpp asserts the C++ port against it.")
    w("#pragma once")
    L.extend(policy_profile.guard_lines(profile, "cmd_envelope_vectors.h"))
    w("#include <stddef.h>")
    w("")
    w("namespace envelope_vectors {")
    w("")
    w("// The bands as derived from the run's training settings. The host test")
    w("// pins linkproto/cmd_envelope.h's constants against these: a hand edit of")
    w("// either file fails it.")
    w("struct Bands { float v_fwd_min, v_fwd_max, v_back_min, v_back_max, "
      "vy_min, vy_max, w_max, crouch_min; };")
    w("inline constexpr Bands kBands = {%s};" % ", ".join(
        fl(band[k]) for k in ("v_fwd_min", "v_fwd_max", "v_back_min",
                              "v_back_max", "vy_min", "vy_max", "w_max",
                              "crouch_min")))
    w("")
    w("struct ClampCase { float vx; float wz; float out_vx; float out_wz; };")
    w("inline const ClampCase kClamp[] = {")
    vs, ws = clamp_inputs(band)
    n = 0
    for vx in vs:
        for wz in ws:
            ov, ow = P.clamp_to_envelope(vx, f32(wz), env)
            w("    {%s, %s, %s, %s}," % (fl(vx), fl(wz), fl(ov), fl(ow)))
            n += 1
    w("};")
    w("inline constexpr size_t kNumClamp = sizeof kClamp / sizeof kClamp[0];")
    w("")
    w("// clamp_ext_to_envelope of the extended channels (vy, crouch, lift, fdx, fdz).")
    w("struct ClampExtCase { float in[5]; float out[5]; };")
    w("inline const ClampExtCase kClampExt[] = {")
    vys, cs = ext_inputs(band)
    rows = [(vy, c, 0.0, 0.0, 0.0) for vy in vys for c in cs]
    # lift and the foot offsets are not from a run's config (protocol.py
    # FOOT_D_MAX), but they ride the same clamp: keep them covered
    rows += [(0.0, 1.0, l, dx, dz) for l, dx, dz in
             ((2.0, 0.2, -0.2), (-2.0, -0.2, 0.2), (0.5, 0.03, 0.045),
              (-0.5, -0.0625, 0.0625))]
    for row in rows:
        row = tuple(f32(v) for v in row)
        d = P.Command(0, 0.0, 0.0, 0, vy=row[0], crouch=row[1], lift=row[2], foot_dx=row[3],
                      foot_dz=row[4])
        out = P.clamp_ext_to_envelope(d, env)
        w("    {{%s}, {%s}}," % (", ".join(fl(v) for v in row),
                                ", ".join(fl(v) for v in out)))
    w("};")
    w("inline constexpr size_t kNumClampExt = "
      "sizeof kClampExt / sizeof kClampExt[0];")
    w("")
    if env.volume:
        # a volume-trained run: its ellipse clamp, from sim/cmd_kernel.py volume_clamp in float32
        # (the firmware's arithmetic); test_protocol.cpp runs it under LINKPROTO_CMD_VOLUME
        from cmd_kernel import volume_clamp
        ax = tuple(np.float32(a) for a in env.volume)
        w("// linkproto::clampToVolume on this run's ellipse: sim/cmd_kernel.py volume_clamp.")
        w("struct ClampVolCase { float vx; float vy; float out_vx; float out_vy; };")
        w("inline const ClampVolCase kClampVol[] = {")
        f, b, lat = env.volume
        for vx, vy in ((f, lat), (f, -lat), (-b, lat), (-b, -lat), (f / 2, lat / 2),
                       (-b / 2, -lat / 2), (f, 0.0), (0.0, lat), (-b, 0.0), (0.0, -lat),
                       (0.0, 0.0), (f * 0.9, lat * 0.6), (-b * 0.8, lat * 0.8)):
            ix, iy = np.float32(vx), np.float32(vy)
            ox, oy = volume_clamp(ix, iy, ax)
            w("    {%s, %s, %s, %s}," % (fl(ix), fl(iy), fl(np.float32(ox)), fl(np.float32(oy))))
        w("};")
        w("inline constexpr size_t kNumClampVol = sizeof kClampVol / sizeof kClampVol[0];")
        w("")
    w("}  // namespace envelope_vectors")
    w("")
    _write(path, L)
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", help="run under sim/runs/ (or a run directory) "
                                  "whose config.json defines the envelope")
    ap.add_argument("--profile", default=None,
                    help="write policy profile <name>'s set under "
                         "build/policy/<name>/ instead of the deployed "
                         "files (tools/policy_profile.py)")
    ap.add_argument("--cmd-slew", default=None, metavar="VX,VY,WZ",
                    help="command slew rates for a run trained without them "
                         "(make deploy CMD_SLEW=; m/s^2, m/s^2, rad/s^2)")
    args = ap.parse_args()
    profile = policy_profile.check(args.profile)
    out = policy_profile.files(profile)
    if not args.run:
        raise SystemExit(
            "name the run: --run <run under sim/runs/>.  There is no default: "
            "the files this writes ARE the command envelope the flashed policy "
            "is held to (kEnvelopeRun in %s names the run now)."
            % os.path.relpath(out["envelope_h"], ROOT))
    run, cfg = load_config(args.run)
    src, where = read_source(cfg, cmd_slew=args.cmd_slew)
    band = bands(src)
    write_header(out["envelope_h"], profile, run, band, src, where)
    write_py(out["envelope_py"], profile, run, band, src, where)
    import protocol as P
    env = P.load_envelope(load_twin(out["envelope_py"]))
    n = write_vectors(out["envelope_vectors_h"], profile, run, band, env)
    print("run       : %s" % run)
    print("profile   : %s" % (profile or "(deployed)"))
    for k, v in band.items():
        print("%-10s: %s" % (k, _fmt(v)))
    for k in OPT_KEYS:
        if k in src:
            print("%-10s: %s%s" % (k, src[k], " (OVERRIDE: not trained with it)"
                                   if where[k] == "override" else ""))
    print("from      : %s" % ", ".join(
        "%s=%s" % (k, where[k]) for k in ("cmd_v_range", "cmd_back_range",
                                          "cmd_vy_range", "cmd_w_range",
                                          "cmd_crouch_range")))
    print("wrote %s" % out["envelope_h"])
    print("wrote %s" % out["envelope_py"])
    print("wrote %s (%d clamp cases)" % (out["envelope_vectors_h"], n))


if __name__ == "__main__":
    main()
