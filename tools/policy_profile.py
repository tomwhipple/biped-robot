"""Policy sets: which compiled-in policy a firmware build carries.

What is committed is each set's INPUTS, never its generated files:

    firmware/deployed/policies.txt          the sets: name, run, net format, and the
                                            command slew given at deploy time, if any
    firmware/deployed/runs/<run>/           config.json + params.pkl, copied
                                            from sim/runs/<run>/ by `make deploy`
    firmware/deployed/q8/<set>.npz          an int8 set's quantized kernels
                                            (GPTQ on CPU-plant rollouts at
                                            deploy time: the plant moves on,
                                            so the rounding is kept, not redone)
    firmware/deployed/headers.sha256        the bytes of the generated headers
                                            as deployed, which every rebuild
                                            must reproduce

`make policy` generates every set into build/policy/<set>/ (gitignored):

    obs/obs_spec.h                 tools/gen_obs_spec.py
    obs/rise_ref.h                 (a run around a recorded get-up only)
    obs/walk_ref.h                 (a run around the walking reference only)
    vectors/obs_vectors.h
    linkproto/cmd_envelope.{h,py}  tools/gen_envelope.py
    vectors/cmd_envelope_vectors.h
    weights/<run>.silw(.json)      tools/export_policy_weights.py
    golden/{obs,policy}_vectors.json
    policy/weights.h               tools/gen_policy_weights.py
    vectors/policy_vectors.h

The set named `deployed` is what a plain build flashes. Any other set is a
policy PROFILE (v6legs, v6legs256: walk policies for the 12-joint legs-only
robot), selected with BIMO_POLICY=<profile> (`make -C firmware/host
POLICY=<profile>`, `idf.py -DBIMO_POLICY=<profile>`, `make firmware
POLICY=<profile>`): its directory goes FIRST on the include path and the
build defines BIMO_POLICY_OVERLAY and BIMO_POLICY_PROFILE_<NAME>. Every
generated header carries a guard against the other kind of build (guard_lines
below), so an include-path mistake is a compile error, never the wrong policy.

The generators take --profile; python that reads a spec (sim/sil/harness.py)
or the command envelope (link/protocol.py) follows $BIMO_POLICY.

    python tools/policy_profile.py gen envelope|net <set>    (what make runs)
    python tools/policy_profile.py deploy --run <run> [--profile <set>] [--quant int8]
                                       [--cmd-slew vx,vy,wz]
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FIRMWARE = os.path.join(ROOT, "firmware")
# the committed inputs
INPUTS = os.path.join(FIRMWARE, "deployed")
MANIFEST = os.path.join(INPUTS, "policies.txt")
RUN_INPUTS = os.path.join(INPUTS, "runs")
Q8_INPUTS = os.path.join(INPUTS, "q8")
PINS = os.path.join(INPUTS, "headers.sha256")
# the generated sets
BUILD = os.path.join(ROOT, "build", "policy")
DEPLOYED = "deployed"
RUN_FILES = ("config.json", "params.pkl")

_NAME = re.compile(r"^[a-z0-9_]+$")


def check(profile):
    """None for the deployed set, else a validated profile name."""
    if not profile or profile == DEPLOYED:
        return None
    if not _NAME.match(profile):
        raise SystemExit(f"policy profile {profile!r}: lower-case letters, "
                         "digits and _ only (it becomes a C macro name)")
    return profile


def from_env():
    return check(os.environ.get("BIMO_POLICY") or None)


def macro(profile):
    return "BIMO_POLICY_PROFILE_" + profile.upper()


def set_name(profile=None):
    """The set's name in the manifest and under build/policy/."""
    return check(profile) or DEPLOYED


def set_dir(profile=None):
    return os.path.join(BUILD, set_name(profile))


def files(profile=None):
    """{spec_h, weights_h, rise_ref_h, walk_ref_h, obs_vectors_h, policy_vectors_h, golden_dir,
    weights_dir, envelope_h, envelope_py, envelope_vectors_h}: where `make
    policy` writes the set (build/policy/<set>/)."""
    d = set_dir(profile)
    return dict(
        spec_h=os.path.join(d, "obs", "obs_spec.h"),
        weights_h=os.path.join(d, "policy", "weights.h"),
        rise_ref_h=os.path.join(d, "obs", "rise_ref.h"),   # only a run around a recorded get-up
        walk_ref_h=os.path.join(d, "obs", "walk_ref.h"),   # only a walk around the reference
        obs_vectors_h=os.path.join(d, "vectors", "obs_vectors.h"),
        policy_vectors_h=os.path.join(d, "vectors", "policy_vectors.h"),
        envelope_h=os.path.join(d, "linkproto", "cmd_envelope.h"),
        envelope_py=os.path.join(d, "linkproto", "cmd_envelope.py"),
        envelope_vectors_h=os.path.join(d, "vectors", "cmd_envelope_vectors.h"),
        golden_dir=os.path.join(d, "golden"),
        weights_dir=os.path.join(d, "weights"))


def read_manifest(path=MANIFEST):
    """{set: (run, quant)} in file order."""
    return {s: (run, quant) for s, (run, quant, _) in _read_lines(path).items()}


def read_slew_overrides(path=MANIFEST):
    """{set: "vx,vy,wz"} for the sets whose run was given a command slew at deploy time
    (`make deploy CMD_SLEW=`, #266); a set without one is absent."""
    return {s: slew for s, (_, _, slew) in _read_lines(path).items() if slew}


SLEW_FIELD = "cmd_slew="      # the manifest's optional fourth field


def _read_lines(path):
    """{set: (run, quant, slew override or None)} in file order."""
    out = {}
    with open(path) as f:
        for n, line in enumerate(f, 1):
            line = line.split("#", 1)[0].split()
            if not line:
                continue
            slew = None
            if len(line) == 4 and len(line[3]) > len(SLEW_FIELD) and line[3].startswith(SLEW_FIELD):
                slew = line.pop()[len(SLEW_FIELD):]
            if len(line) != 3 or line[2] not in ("float", "int8"):
                raise SystemExit(f"{path}:{n}: want `<set> <run> float|int8 "
                                 f"[{SLEW_FIELD}vx,vy,wz]`")
            if line[0] != DEPLOYED:
                check(line[0])
            out[line[0]] = (line[1], line[2], slew)
    return out


def list_profiles():
    """The policy profiles (every set but the deployed one), sorted."""
    return sorted(s for s in read_manifest() if s != DEPLOYED)


def run_inputs(run):
    """firmware/deployed/runs/<run>/: the committed config.json + params.pkl."""
    return os.path.join(RUN_INPUTS, run)


def q8_path(profile):
    return os.path.join(Q8_INPUTS, set_name(profile) + ".npz")


def guard_lines(profile, what):
    """The preprocessor guard every generated header of a set carries.

    Its text still names firmware/policies/, where the sets lived when the
    headers were committed: the deployed headers' bytes are pinned
    (headers.sha256): a change here needs `make deploy` of each set again
    (an int8 set keeps its kernels when redeployed without QUANT=int8).

    The deployed set refuses a profile build (BIMO_POLICY_OVERLAY defined:
    the profile's copy should have been found first); a profile's set refuses
    any build that did not select it."""
    profile = check(profile)
    if profile is None:
        return [
            "#ifdef BIMO_POLICY_OVERLAY",
            '#error "this is the DEPLOYED %s, but the build selected a policy '
            'profile (BIMO_POLICY): its firmware/policies/<profile> directory '
            'must come first on the include path"' % what,
            "#endif",
        ]
    return [
        "#ifndef %s" % macro(profile),
        '#error "this %s is policy profile %s (firmware/policies/%s): build '
        'with BIMO_POLICY=%s (make POLICY=%s, idf.py -DBIMO_POLICY=%s)"'
        % (what, profile, profile, profile, profile, profile),
        "#endif",
    ]


# ---------------------------------------------------------------------
#  runs the firmware cannot drive
# ---------------------------------------------------------------------
# A run with one of these trained as reference(t) + residual * action
# (walker_env._action_to_ctrl). The firmware plays a get-up's reference
# (components/getup) under the hold contract (rise_ref_hold: play once, hold the
# last frame), and one walking reference (components/walkref) on exactly the
# settings of WALK_REF. For any other it would apply the full-range map
# (obs::actionToAngles): a different motion (#454). SIL does not show it for
# those: its harness turns the firmware's angles back into an action and the env
# adds the reference.
REFERENCE_RESIDUALS = ("rise_ref_residual", "walk_ref_residual")
SIL_ONLY_ENV = "BIMO_SIL_ONLY"

# What components/walkref plays: controller analytic7 (with no range sensor
# fitted, analytic9 is that; a run configured for analytic9 counts on one), its
# IMU feedback on, and the residual map of walkref/params.h. A key a config
# leaves out has the value the env gives it. walkref/deployed.h checks the
# generated numbers against params.h again at compile time.
WALK_REF = {
    "walk_ref": "analytic7",
    "walk_ref_residual": 0.15,
    "walk_ref_residual_pitch": 0.05,
    "walk_ref_residual_pitch_react": None,
    "walk_ref_feedback": True,
    "gait_clock": True,
    "speed_clock": False,
    "clock_stand_freeze": False,
    "cmd_stand_band": 0.05,
    "ext_cmd": True,
    "stance_trim": False,
    "fw_limit": None,
}
WALK_REF_UNSET = {"cmd_stand_band": 0.05}     # the env's value for a key set to None


def walk_ref_mismatch(cfg):
    """Why the firmware cannot play this walking run's reference: a list, empty if it can."""
    bad = []
    for k, want in WALK_REF.items():
        got = cfg.get(k)
        if got is None:
            got = WALK_REF_UNSET.get(k, False if want is False else None)
        same = (abs(got - want) < 1e-9 if isinstance(want, float) and isinstance(got, (int, float))
                else got == want)
        if not same:
            bad.append("%s %s (the firmware plays %s)" % (k, got, want))
    if cfg.get("clock_stand_coast") is None:
        bad.append("no clock_stand_coast (the firmware's clock comes to rest at a stand)")
    if not cfg.get("fw_shaper_hz"):
        bad.append("no fw_shaper_hz (the firmware shapes every goal)")
    return bad


def reference_residual(cfg):
    """The key of a reference residual the firmware cannot play in this run's
    config, or None."""
    played = {"rise_ref_residual": bool(cfg.get("rise_ref_hold")),
              "walk_ref_residual": bool(cfg.get("walk_ref_residual")) and not walk_ref_mismatch(cfg)}
    keys = [k for k in REFERENCE_RESIDUALS if cfg.get(k)]
    if len(keys) > 1:
        return keys[-1]                 # the firmware plays one reference
    return next((k for k in keys if not played[k]), None)


def sil_only():
    return os.environ.get(SIL_ONLY_ENV) == "1"


def refuse_reference_residual(cfg, run):
    """Stop unless the firmware can drive this run. With BIMO_SIL_ONLY=1 a
    residual run passes with a warning; gen_policy_weights.py then marks its net
    a placeholder, which the firmware refuses to arm on. Returns the key."""
    key = reference_residual(cfg)
    if key is None:
        return None
    if not sil_only():
        why = ("" if key != "walk_ref_residual" else " This run's: %s."
               % ("; ".join(walk_ref_mismatch(cfg)) or "a get-up reference as well"))
        raise SystemExit(
            "refusing to deploy %s: it trained with %s %g, so its joint targets "
            "are reference(t) + residual * action. The firmware plays only a "
            "get-up reference trained with rise_ref_hold and the walking "
            "reference %s on walkref/params.h's settings; here it would apply "
            "the full-range action map: a different motion (#454).%s For a "
            "SIL-only build that refuses to arm, set %s=1."
            % (run, key, cfg[key], WALK_REF["walk_ref"], why, SIL_ONLY_ENV))
    print("WARNING: %s trained with %s: a SIL-only set, the firmware refuses "
          "to arm on it" % (run, key), file=sys.stderr)
    return key


# ---------------------------------------------------------------------
#  generation (make policy) and deployment (make deploy)
# ---------------------------------------------------------------------
def _run(cmd):
    # The goldens are brax forward passes: always on the CPU, never a GPU
    # that a night job may be using.
    env = dict(os.environ, JAX_PLATFORMS="cpu")
    print("+ " + " ".join(os.path.relpath(c, ROOT) if os.path.isabs(c) else c
                          for c in cmd), flush=True)
    subprocess.run(cmd, cwd=ROOT, env=env, check=True)


def _tool(name):
    return [sys.executable, os.path.join(HERE, name)]


# The generated files the firmware compiles in (and link/protocol.py's twin),
# per stage. Their bytes are pinned at deploy time: a rebuild that comes out
# different -- the plant or a generator changed what the run compiles to --
# fails instead of silently flashing something nobody deployed.
PINNED = {"envelope": ("linkproto/cmd_envelope.h", "linkproto/cmd_envelope.py"),
          "net": ("obs/obs_spec.h", "policy/weights.h")}
# ... and only for a run that has one (its obs_spec.h defines OBS_RISE_REF or OBS_WALK_REF).
PINNED_OPTIONAL = {"net": ("obs/rise_ref.h", "obs/walk_ref.h")}


def pinned(stage, set_):
    """The files of a generated set's stage whose bytes are pinned."""
    return PINNED[stage] + tuple(f for f in PINNED_OPTIONAL.get(stage, ())
                                 if os.path.exists(os.path.join(BUILD, set_, f)))


def _sha256(path):
    import hashlib
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def read_pins(path=PINS):
    """{"<set>/<file>": sha256} (sha256sum's format, paths under build/policy)."""
    out = {}
    if os.path.exists(path):
        with open(path) as f:
            for line in f:
                if line.strip() and not line.startswith("#"):
                    h, name = line.split(None, 1)
                    out[name.strip()] = h
    return out


def write_pins(pins, path=PINS):
    with open(path, "w") as f:
        f.write("# sha256 of the generated policy headers as deployed "
                "(tools/policy_profile.py,\n# `make deploy`); `make policy` "
                "checks the files it builds into build/policy/\n# against "
                "these. Never edit by hand.\n")
        for name in sorted(pins):
            f.write("%s  %s\n" % (pins[name], name))


def pin_or_verify(stage, set_, pin):
    pins = read_pins()
    names = ["%s/%s" % (set_, f) for f in pinned(stage, set_)]
    if pin:
        for f in PINNED_OPTIONAL.get(stage, ()):
            pins.pop("%s/%s" % (set_, f), None)     # the set's last run may have had one
        for n in names:
            pins[n] = _sha256(os.path.join(BUILD, n))
        write_pins(pins)
        return
    bad = []
    for n in names:
        got = _sha256(os.path.join(BUILD, n))
        if pins.get(n) != got:
            bad.append("  build/policy/%s: %s, deployed %s"
                       % (n, got[:16], (pins.get(n) or "(none)")[:16]))
    if bad:
        run = read_manifest()[set_][0]
        raise SystemExit(
            "the generated policy set %r is not the one deployed "
            "(firmware/deployed/headers.sha256):\n%s\nThe run's inputs are "
            "unchanged, so a generator or the plant changed what they "
            "compile to. If that is intended, deploy the run again -- `make "
            "deploy RUN=%s%s` -- and commit firmware/deployed/."
            % (set_, "\n".join(bad), run,
               "" if set_ == DEPLOYED else " POLICY=" + set_))


def gen(stage, set_, q8_save=False, pin=False):
    """Generate one stage of a set from its committed inputs.

    envelope: linkproto/cmd_envelope.{h,py} + its vectors (config.json only;
              what link/protocol.py needs)
    net:      the obs spec, the .silw + goldens, the weights header (needs
              the plant: build/v6/sim)
    q8_save:  (deploy) quantize an int8 set afresh and store its kernels in
              firmware/deployed/q8/<set>.npz instead of reading them there.
    pin:      (deploy) record the PINNED files' bytes instead of checking
              them."""
    sets = read_manifest()
    if set_ not in sets:
        raise SystemExit(f"no set {set_!r} in {os.path.relpath(MANIFEST, ROOT)}"
                         f" (sets: {', '.join(sets)})")
    run, quant = sets[set_]
    rdir = run_inputs(run)
    for f in RUN_FILES:
        if not os.path.exists(os.path.join(rdir, f)):
            raise SystemExit(f"{os.path.relpath(rdir, ROOT)}/{f} missing: "
                             f"`make deploy RUN={run}` copies it from sim/runs")
    prof = [] if set_ == DEPLOYED else ["--profile", set_]
    out = files(None if set_ == DEPLOYED else set_)
    if stage == "envelope":
        slew = read_slew_overrides().get(set_)
        _run(_tool("gen_envelope.py") + ["--run", rdir] + prof
             + (["--cmd-slew=" + slew] if slew else []))
        pin_or_verify(stage, set_, pin)
        return
    if stage != "net":
        raise SystemExit(f"stage {stage!r}: envelope or net")
    silw = os.path.join(out["weights_dir"], run + ".silw")
    _run(_tool("gen_obs_spec.py") + ["--run", rdir] + prof)
    _run(_tool("export_policy_weights.py") + ["--run", rdir, "--out", silw]
         + prof)
    q8 = []
    if quant == "int8":
        q8 = ["--q8-save" if q8_save else "--q8", q8_path(set_)]
    _run(_tool("gen_policy_weights.py") + ["--silw", silw, "--run-dir", rdir,
                                           "--quant", "int8" if quant == "int8"
                                           else "none"] + prof + q8)
    pin_or_verify(stage, set_, pin)


def write_manifest(sets, path=MANIFEST, slews=None):
    """Rewrite the set lines of the manifest, keeping its comment header. slews: {set: "vx,vy,wz"}
    given at deploy time, a fourth field on those sets' lines only."""
    head = []
    with open(path) as f:
        for line in f:
            if line.split("#", 1)[0].strip():
                break
            head.append(line)
    w = max([12] + [len(s) + 2 for s in sets])
    wr = max([32] + [len(r) + 2 for r, _ in sets.values()])
    slews = slews or {}
    body = ["%s%s%s%s\n" % (s.ljust(w), r.ljust(wr), q,
                            "  " + SLEW_FIELD + slews[s] if s in slews else "")
            for s, (r, q) in sets.items()]
    with open(path, "w") as f:
        f.writelines(head + body)


def check_slew(src, cmd_slew):
    """The slew override a deploy of the run directory `src` records ("vx,vy,wz"), or None."""
    if not cmd_slew:
        return None
    import gen_envelope
    with open(os.path.join(src, "config.json")) as f:
        rates = gen_envelope.slew_override(json.load(f), cmd_slew)
    if rates is None:
        print("CMD_SLEW=%s: the run trained with these rates; no override recorded" % cmd_slew)
        return None
    return ",".join("%.9g" % r for r in rates)


def deploy(run, profile=None, quant=None, cmd_slew=None):
    """Point a set at a run: copy the run's inputs into firmware/deployed/,
    rewrite its manifest line, generate the set (an int8 one quantized on
    today's plant) and pin its headers' bytes. `make deploy` then runs `make
    policy`, which rebuilds it from the committed inputs against the pins.
    cmd_slew ("vx,vy,wz"): command slew rates for a run trained without them (#266). Every deploy
    of a set states them again: without cmd_slew the set gets what its run's config.json says."""
    profile = check(profile)
    set_ = set_name(profile)
    src = run if os.sep in run else os.path.join(ROOT, "sim", "runs", run)
    name = os.path.basename(os.path.normpath(src))
    sets = read_manifest()
    # An int8 set is quantized afresh when the deploy says QUANT=int8 or the
    # run changes; re-deploying its run without QUANT keeps the kernels (only
    # the pins are rewritten, e.g. after a generator's text changed).
    requant = quant == "int8" or sets.get(set_, (None,))[0] != name \
        or not os.path.exists(q8_path(set_))
    if quant is None:   # a set that is int8 stays int8
        quant = sets.get(set_, (None, "float"))[1]
    quant = "int8" if quant == "int8" else "float"
    if quant == "int8" and profile is None:
        raise SystemExit("--quant int8 is for a policy PROFILE's net: the "
                         "deployed set stays float")
    for f in RUN_FILES:
        if not os.path.exists(os.path.join(src, f)):
            raise SystemExit(f"{os.path.join(src, f)} missing: nothing to deploy")
    with open(os.path.join(src, "config.json")) as f:
        refuse_reference_residual(json.load(f), name)   # before anything is written
    slew = check_slew(src, cmd_slew)     # refuses before anything is written
    slews = read_slew_overrides()
    old = slews.pop(set_, None)
    if slew:
        slews[set_] = slew
        print("%s: command slew OVERRIDE %s (the run trained without one)" % (set_, slew))
    elif old:
        print("%s: the command slew override %s is dropped (no CMD_SLEW)" % (set_, old))
    dst = run_inputs(name)
    os.makedirs(dst, exist_ok=True)
    for f in RUN_FILES:
        p = os.path.join(src, f)
        q = os.path.join(dst, f)
        if not (os.path.exists(q) and os.path.samefile(p, q)):
            shutil.copy2(p, q)
    sets[set_] = (name, quant)
    if set_ == DEPLOYED:   # the deployed set stays the first line
        sets = {DEPLOYED: sets.pop(DEPLOYED), **sets}
    write_manifest(sets, slews=slews)
    # inputs no set uses any more leave with the deploy
    used = {r for r, _ in sets.values()}
    for r in os.listdir(RUN_INPUTS):
        if r not in used:
            shutil.rmtree(os.path.join(RUN_INPUTS, r))
            print("removed %s" % os.path.relpath(run_inputs(r), ROOT))
    if quant == "float" and os.path.exists(q8_path(set_)):
        os.remove(q8_path(set_))
    pins = {n: h for n, h in read_pins().items() if n.split("/")[0] in sets}
    write_pins(pins)
    print("%s: %s (%s), inputs in %s" % (set_, name, quant,
                                         os.path.relpath(dst, ROOT)))
    gen("envelope", set_, pin=True)
    gen("net", set_, q8_save=quant == "int8" and requant, pin=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("gen", help="generate a set's stage into build/policy/")
    g.add_argument("stage", choices=("envelope", "net"))
    g.add_argument("set")
    d = sub.add_parser("deploy", help="point a set at a run (make deploy)")
    d.add_argument("--run", required=True,
                   help="a run under sim/runs/, or a run directory")
    d.add_argument("--profile", default=None,
                   help="the set to point (default: the deployed one)")
    d.add_argument("--quant", choices=("float", "none", "int8"), default=None,
                   help="the net format (default: what the set already is)")
    d.add_argument("--cmd-slew", default=None, metavar="VX,VY,WZ",
                   help="command slew rates for a run trained without them "
                        "(m/s^2, m/s^2, rad/s^2; default: the run's own, if any)")
    sub.add_parser("sets", help="print the set names, one per line")
    a = ap.parse_args()
    if a.cmd == "gen":
        gen(a.stage, a.set)
    elif a.cmd == "deploy":
        deploy(a.run, a.profile, a.quant, a.cmd_slew)
    else:
        print("\n".join(read_manifest()))


if __name__ == "__main__":
    main()
