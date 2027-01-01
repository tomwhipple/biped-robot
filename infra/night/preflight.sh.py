#!/usr/bin/env python3
"""Night pre-flight: verify tonight's queued jobs before the 22:00 window.

Tom's rule (2026-10-23): "Make sure to always test these jobs before spending
all night on them." Night 2 burned the night on an untested --rise-ref-hold
recipe; the CPU env constructor validates the exact class of bug (plant
mismatch, missing servos, bad hold contract) that killed it, in seconds,
without touching the GPU.

Per queued job, checks (runner-equivalent parsing, then the REAL constructor):
  1. job file parses to an arg list (comments/BRANCH stripped like night_run.sh)
  2. --out unique across queue/, queue/done/ and sim/runs/
  3. --init-from checkpoint exists in sim/runs/, or is the --out of an EARLIER queued job
  4. --rise-ref npz exists and resolves as the env resolves it (sim/<name>); the same for
     --walk-ref ('analytic' = sim/walk_ref_v6ar.npz, 'analytic2' = sim/walk_ref_v6ar_v2.npz,
     'analytic3' = sim/walk_ref_v6ar_v3.npz, 'analytic4' = sim/walk_ref_v6ar_v4.npz,
     'analytic5' = sim/walk_ref_v6ar_v5.npz, 'analytic6' = sim/walk_ref_v6ar_v6.npz,
     'analytic7' = sim/walk_ref_v6ar_v7.npz, 'analytic8' = sim/walk_ref_v6ar_v8.npz,
     'analytic9' = sim/walk_ref_v6ar_v9.npz, 'analytic10' = sim/walk_ref_v6ar_v10.npz,
     'analytic11' = sim/walk_ref_v6ar_v11.npz;
     #417, #263; --range-sensor / --range-sensor-set / --obs-range: section 28, analytic8, 9 and 11 need --range-sensor)
  5. env constructs on CPU with the recipe's full env_kw (robot plant + arms
     held + servo map + rise-ref/hold contract) — constructor raises here, not
     at 22:00, on plant/servo/hold mismatches
  6. train_mjx.py's own argument parser and build_env_kw take the job's args, started from
     sim/mjx without PYTHONPATH as the runner starts it (2026-12-29: --supply-sag-ohm
     passed 1-5 and died at launch on an import only a script run hits)
A BRANCH= job is checked (4, 5, 6) in a checkout of THAT branch with its plant
built (night/preflight-tree), because that is the tree the runner trains on
(2026-12-18: main lacked a reference that the job's branch carried).
CMD= jobs (2026-10-30): a distill job (infra/night_distill.sh <teacher>
[<student>]) is checked for a unique student name (= its OUT=), a teacher
that already exists in the night clone's sim/runs OR is the --out of an
EARLIER queued job (sorted order = run order), a teacher action_map 'full'
(the exporter takes nothing else; DISTILL_ALLOW_LEGACY=1 in the CMD opts
out), the wrapper present on the job's branch, and -- for an existing
teacher -- the distill env constructing on CPU from the teacher's own
config.json.  Any other CMD= job passes with a note (it used to fail as
"no args line").
Exit code: 0 if every job passes, 1 otherwise. NO_NOTIFY/NIGHT_DIR envs for
testing; notifies Tom on failure only (pre-authorized send: the rule is his).
"""
import glob
import json
import os
import subprocess
import sys
import time

BASE = "/home/claw/code/robot"
# The runner trains from the night clone (synced to the job's branch right before pre-flight), so
# env construction, the venv, --init-from and --rise-ref are checked THERE -- the shared checkout
# can lag main (2026-10-30: it lacked #172 and pre-flight refused jobs the clone could run).
CODE = os.environ.get("PREFLIGHT_CODE", "/home/claw/code/robot-mjx")
Q = os.environ.get("NIGHT_DIR", "/home/claw/code/robot-mjx") + "/night/queue"
NOTIFY = os.environ.get("NO_NOTIFY", "") == ""
# Tom via the Claude app (Mattermost fallback); no Hermes (Tom 2026-11-19)
NOTIFY_CMD = os.environ.get("NOTIFY_CMD", os.path.expanduser("~/code/claude-runs/bin/notify-tom"))
VENV = os.path.join(CODE, ".venv/bin/python")
LOG = os.environ.get("PREFLIGHT_LOG", "/home/claw/code/robot-mjx/night/preflight.log")


def log(msg):
    line = f"[{time.strftime('%F %T')}] {msg}"
    with open(LOG, "a") as f:
        f.write(line + "\n")
    print(line)


def notify(text):
    # Tom 2026-11-02: DM notifications OFF while Claude Code manages the sims;
    # re-enable with NIGHT_DM_NOTIFY=1 (NO_NOTIFY still wins)
    if NOTIFY and os.environ.get("NIGHT_DM_NOTIFY", "") == "1":
        subprocess.run([NOTIFY_CMD, f"Night pre-flight: {text}"],
                       timeout=60, capture_output=True)


def job_field(path, key):
    for line in open(path):
        if line.startswith(key + "="):
            return line[len(key) + 1:].strip()
    return None


def parse_job(path):
    args = []
    for line in open(path):
        s = line.rstrip("\n")
        if not s.strip() or s.lstrip().startswith("#") or s.startswith(("BRANCH=", "CMD=", "OUT=")):
            continue
        args.extend(s.split())
    return args


def getopt(name, args):
    return args[args.index(name) + 1] if name in args else None


def resolve_out_dir(d, out):
    if not out:
        return None
    return os.path.join(d, out) if d != Q else None


# the env-construction test runs IN the venv (jax/mujoco loaded fresh per job;
# cheap on CPU, ~5-10 s each)
ENV_TEST = r"""
import sys, os, json
sys.path.insert(0, "sim/mjx")
os.chdir("sim/mjx")
os.environ.setdefault("JAX_PLATFORMS", "cpu")
kw = json.loads(sys.argv[1])
import robot_plant
kw_robot = robot_plant.robot_env_kwargs(kw["xml"])
if kw.get("servo_3250"):
    kw_robot["servo_types"] = dict(kw_robot.get("servo_types") or {},
        **{r.strip(): "sts3250" for r in kw["servo_3250"].split(",") if r.strip()})
if kw.get("robot_arms"):
    kw_robot["held_joints"] = {k: v for k, v in (kw_robot.get("held_joints") or {}).items()
                               if robot_plant._role(k) not in ("shoulder", "elbow")}
kw_robot["recover_mix"] = 0.0
kw_robot.update(kw["env_kw"])
sys.path.insert(0, os.path.join(os.getcwd(), "..", ".."))
import paths
kw_robot["xml_path"] = paths.resolve_plant(kw["xml"])
from env_mjx import BimoMJXEnv
env = BimoMJXEnv(**kw_robot)
print("OK nq=%d rise_secs=%s obs=%d range_sensor=%s" % (env.mj_model.nq, getattr(env, "rise_secs", None), env.obs_size,
                                                    getattr(env, "range_sensor", None) is not None))
"""


# check 6; run with cwd sim/mjx, which `-c` puts first on sys.path as a script run would
TRAIN_ARGS_TEST = ("import sys, train_mjx as t; "
                   "t.build_env_kw(t.make_parser().parse_args(sys.argv[1:])); print('OK args')")


def check_train_args(tree, tm_src, args):
    """-> error ("" = ok): the job's args through the tree's own train_mjx.py, no GPU."""
    if "def build_env_kw" not in tm_src or "def make_parser" not in tm_src:
        return ""                       # an old branch without the two functions
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    env.update(JAX_PLATFORMS="cpu", CUDA_VISIBLE_DEVICES="")
    r = subprocess.run([VENV, "-c", TRAIN_ARGS_TEST, *args], capture_output=True, text=True,
                       cwd=os.path.join(tree, "sim", "mjx"), env=env, timeout=600)
    if r.returncode == 0 and "OK args" in r.stdout:
        return ""
    return "train_mjx.py REFUSES the args: " + ((r.stderr or r.stdout).strip().splitlines() or ["?"])[-1]


MJX = "/home/claw/code/robot-mjx"
NIGHT_RUNS = os.path.join(MJX, "sim", "runs")
TREE = os.path.join(MJX, "night", "preflight-tree")     # worktree for BRANCH= jobs; its build/ is kept
_fetched = set()
_trees = {}     # branch -> error ("" = ok), for the branch checked out in TREE


def fetch(branch):
    """Fetch origin/<branch> once per pre-flight. A stalled fetch is retried, then the
    last fetched tip is used: the runner fetches and verifies again before each launch
    (2026-12-18: one hung fetch of 45 failed a good job)."""
    if branch in _fetched:
        return
    env = {**os.environ, "GIT_HTTP_LOW_SPEED_LIMIT": "1000", "GIT_HTTP_LOW_SPEED_TIME": "20"}
    for _ in range(2):
        try:
            r = subprocess.run(["git", "-C", MJX, "fetch", "-q", "--filter=blob:none", "origin",
                                f"+refs/heads/{branch}:refs/remotes/origin/{branch}"],
                               capture_output=True, text=True, timeout=60, env=env)
        except subprocess.TimeoutExpired:
            why = "timed out"
            continue
        if r.returncode == 0:
            _fetched.add(branch)
            return
        why = (r.stderr.strip().splitlines() or ["failed"])[-1]
    log(f"  fetch of origin/{branch}: {why}; using the last fetched tip")
    _fetched.add(branch)


def code_tree(branch):
    """-> (tree to check the job in, error). main: the clone itself, which the runner has
    just synced and built. Any other branch: TREE at origin/<branch>, plant built."""
    if branch == "main":
        return CODE, ""
    if branch not in _trees:
        _trees.clear()      # TREE holds one branch at a time
        _trees[branch] = _prepare_tree(branch)
    return TREE, _trees[branch]


def _prepare_tree(branch):
    def run(what, *cmd, timeout):
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            return f"{what} timed out after {timeout} s"
        tail = ((r.stderr or r.stdout).strip().splitlines() or [""])[-1]
        return f"{what} failed: {tail}" if r.returncode else ""

    fetch(branch)
    ref = f"refs/remotes/origin/{branch}"
    if os.path.exists(os.path.join(TREE, ".git")):
        err = run(f"checkout of origin/{branch}", "git", "-C", TREE, "checkout", "-q", "--force",
                  "--detach", ref, timeout=180)
    else:
        err = run(f"checkout of origin/{branch}", "git", "-C", MJX, "worktree", "add", "-q", "--force",
                  "--detach", TREE, ref, timeout=180)
    return err or run(f"make plant-data on {branch}", "make", "-j6", "-C", TREE, "plant-data",
                      f"PY={VENV}", timeout=900)

# the distill env: the teacher's own config.json through distill_student's
# env_kwargs (on the jax impl -- Warp has no CPU path; same plant and kwargs)
DISTILL_ENV_TEST = r"""
import sys, os, json
sys.path.insert(0, "sim/mjx")
os.environ.setdefault("JAX_PLATFORMS", "cpu")
cfg = json.load(open(sys.argv[1]))
from distill_student import env_kwargs
from env_mjx import BimoMJXEnv
try:
    kw = env_kwargs(cfg, "jax", 512)
except TypeError:           # a checkout predating the mjx_impl override
    kw = env_kwargs(cfg)
    kw.pop("mjx_impl", None); kw.pop("warp_envs", None)
env = BimoMJXEnv(**kw)
print("OK obs=%d act=%d map=%s" % (env.obs_size, env.action_size, cfg.get("action_map")))
"""


def check_cmd_job(jf, cmd, seen_outs, queued):
    """CMD= job.  Distill jobs get the real checks; others a parse note."""
    job = os.path.basename(jf)
    e = {"job": job, "ok": False, "errors": []}
    out = job_field(jf, "OUT") or job
    if out in seen_outs:
        e["errors"].append(f"OUT {out} duplicates another queued job")
    seen_outs.add(out)
    for d in (os.path.join(BASE, "sim", "runs"), NIGHT_RUNS):
        if os.path.exists(os.path.join(d, out)):
            e["errors"].append(f"OUT {out} already exists in {d}")
    words = cmd.split()
    if not any(w.endswith("night_distill.sh") for w in words):
        e["env"] = "CMD job (not a distill; command not validated)"
        e["ok"] = not e["errors"]
        return e
    i = next(k for k, w in enumerate(words) if w.endswith("night_distill.sh"))
    pos = [w for w in words[i + 1:] if not w.startswith("-")][:2]
    if not pos:
        e["errors"].append("night_distill.sh needs <teacher> [<student>]")
        return e
    teacher = pos[0]
    student = pos[1] if len(pos) > 1 else teacher + "_s128r24"
    if student != out:
        e["errors"].append(f"student {student} != OUT={out} (the log and the "
                           "collector key on the student name)")
    branch = job_field(jf, "BRANCH") or "main"
    fetch(branch)
    r = subprocess.run(["git", "-C", MJX, "cat-file", "-e",
                        f"origin/{branch}:{words[i]}"], capture_output=True)
    if r.returncode != 0:
        e["errors"].append(f"{words[i]} is not on origin/{branch} (the tree the "
                           "runner will check out)")
    allow_legacy = "DISTILL_ALLOW_LEGACY=1" in cmd
    tcfg = os.path.join(NIGHT_RUNS, teacher, "config.json")
    if teacher in queued:
        e["env"] = f"teacher {teacher} trains earlier tonight ({queued[teacher]['job']})"
        amap = queued[teacher]["action_map"]
        if not queued[teacher]["ok"]:
            e["errors"].append(f"teacher job {queued[teacher]['job']} failed pre-flight")
    elif os.path.exists(os.path.join(NIGHT_RUNS, teacher, "params.pkl")) and os.path.exists(tcfg):
        amap = json.load(open(tcfg)).get("action_map", "legacy")
        tree, err = code_tree(branch)
        if err:
            e["errors"].append(err)
            return e
        r = subprocess.run([VENV, "-c", DISTILL_ENV_TEST, tcfg],
                           capture_output=True, text=True, cwd=tree, timeout=600)
        if "OK obs=" in r.stdout:
            e["env"] = "teacher exists; " + r.stdout.strip().splitlines()[-1]
        else:
            e["errors"].append("distill env CONSTRUCTION FAILED: " +
                               (r.stderr.strip().splitlines()[-1] if r.stderr else r.stdout[-300:]))
    else:
        e["errors"].append(f"teacher {teacher}: no params.pkl in {NIGHT_RUNS} and "
                           "no EARLIER queued job trains it (a distill job must "
                           "sort after its teacher's)")
        return e
    if amap != "full" and not allow_legacy:
        e["errors"].append(f"teacher action_map {amap!r}: the student would not "
                           "be exportable (export_policy_weights.py takes 'full' "
                           "only); train with --action-map full, or put "
                           "DISTILL_ALLOW_LEGACY=1 in the CMD for a referee-only student")
    e["ok"] = not e["errors"]
    return e


def check_job(jf, seen_outs, queued=None):
    queued = {} if queued is None else queued
    job = os.path.basename(jf)
    cmd = job_field(jf, "CMD")
    if cmd:
        return check_cmd_job(jf, cmd, seen_outs, queued)
    e = {"job": job, "ok": False, "errors": []}
    args = parse_job(jf)
    if not args:
        e["errors"].append("no args line")
        return e
    out = getopt("--out", args)
    init = getopt("--init-from", args)
    npz = getopt("--rise-ref", args)
    xml = getopt("--xml", args) or "bimo_biped_v6ar.xml"
    # 2) unique --out (keyed on the --out VALUE, not the queue-file basename —
    #    night_run.sh consumes the file and launches `--out <value>`)
    if out in seen_outs:
        e["errors"].append(f"--out {out} duplicates another queued/earlier job")
    seen_outs.add(out)
    for d in (os.path.join(Q, "done"),
              os.path.join(BASE, "sim", "runs"),
              "/home/claw/code/robot-mjx/sim/runs"):
        p = resolve_out_dir(d, out)
        if out and p and os.path.exists(p):
            e["errors"].append(f"--out {out} already exists in {d}")
    # 3) checkpoint
    if init:
        p = os.path.join(CODE, "sim", "runs", init, "params.pkl")     # train_mjx loads ../runs/<init>
        if init in queued:
            # a curriculum stage (2026-12-23, #417 R4 -> R4K): the checkpoint is the --out of an
            # EARLIER queued job (sorted order = run order), as a distill may name its teacher
            e["env_note"] = f"--init-from {init} trains earlier tonight ({queued[init]['job']})"
            if not queued[init]["ok"]:
                e["errors"].append(f"--init-from job {queued[init]['job']} failed pre-flight")
        elif not os.path.exists(p):
            e["errors"].append(f"missing --init-from checkpoint {p} (and no EARLIER queued "
                               "job trains it)")
    # 4) npz as the env resolves it, in the tree the runner will train on
    tree, err = code_tree(job_field(jf, "BRANCH") or "main")
    if err:
        e["errors"].append(err)
        return e
    if npz:
        p = os.path.join(tree, "sim", npz)
        if not os.path.exists(p):
            e["errors"].append(f"missing --rise-ref npz {p}")
    # extra flags the env would reject without their dependencies
    if "--rise-ref-hold" in args and not npz:
        e["errors"].append("--rise-ref-hold requires --rise-ref")
    # the analytic walking reference (#417): the npz as walk_ref_analytic.resolve_walk_ref finds it
    wref = getopt("--walk-ref", args)
    if wref:
        named = {"analytic": "walk_ref_v6ar.npz", "analytic2": "walk_ref_v6ar_v2.npz",
                 "analytic3": "walk_ref_v6ar_v3.npz", "analytic4": "walk_ref_v6ar_v4.npz",
                 "analytic5": "walk_ref_v6ar_v5.npz", "analytic6": "walk_ref_v6ar_v6.npz",
                 "analytic7": "walk_ref_v6ar_v7.npz", "analytic8": "walk_ref_v6ar_v8.npz",
                 "analytic9": "walk_ref_v6ar_v9.npz", "analytic10": "walk_ref_v6ar_v10.npz",
                 "analytic11": "walk_ref_v6ar_v11.npz"}
        p = (os.path.join(tree, "sim", named[wref]) if wref in named else
             wref if os.path.isabs(wref) else os.path.join(tree, "sim", wref))
        if not os.path.exists(p):
            e["errors"].append(f"missing --walk-ref npz {p}")
    for flag, needs in (("--w-rise-root", "--rise-ref"),
                        ("--rise-ref-residual", "--rise-ref"),
                        ("--rise-ref-s2", "--rise-ref"),
                        ("--rise-ref-et", "--rise-ref"),
                        ("--walk-ref-residual", "--walk-ref"),
                        ("--walk-ref-residual-pitch", "--walk-ref-residual"),
                        ("--walk-ref-residual-pitch-react", "--walk-ref-residual-pitch"),
                        ("--walk-ref-residual-pitch-react", "--walk-ref-feedback"),
                        ("--zero-offset-rock-deg", "--zero-offset-deg"),
                        ("--range-sensor-set", "--range-sensor"),
                        ("--obs-range", "--range-sensor"),
                        ("--zero-offset-rock-deg", "--zero-offset-rock-prob"),
                        ("--zero-offset-rock-prob", "--zero-offset-rock-deg"),
                        ("--walk-ref-feedback", "--walk-ref")):
        if flag in args and needs not in args:
            e["errors"].append(f"{flag} requires {needs}")
    # the Warp OOM at the 16th eval (convex_narrowphase, 229M of 300M steps): hit 3 times by
    # --w-mirror-loss runs (prec28 11-09, prec71 s14 and s15 11-11, fixer.log); --num-evals 12 cured
    # every one. Root cause unknown (needs a GPU repro); until then a mirror-loss job must stop short.
    try:
        mirror = float(getopt("--w-mirror-loss", args) or 0)
        n_evals = int(getopt("--num-evals", args) or 20)
    except ValueError:
        mirror, n_evals = 0.0, 20
    if mirror > 0 and n_evals >= 16:
        e["errors"].append(f"--w-mirror-loss with --num-evals {n_evals}: add --num-evals 12 "
                           "(the 16th-eval Warp OOM, fixer.log 2026-11-09/11)")
    # the policy's initial distribution (#417; train_mjx.policy_init_check): a fresh policy only,
    # and a std above brax's min_std
    if "--policy-init-std" in args:
        try:
            s_ = float(getopt("--policy-init-std", args))
        except (TypeError, ValueError):
            s_ = None
        if s_ is None or not s_ > 0.001:
            e["errors"].append("--policy-init-std: expected a std > 0.001")
    if init and ("--policy-zero-init" in args or "--policy-init-std" in args):
        e["errors"].append("--policy-zero-init / --policy-init-std shape a fresh policy; "
                           "--init-from replaces it")
    try:
        tm_src = open(os.path.join(tree, "sim", "mjx", "train_mjx.py")).read()
    except OSError:
        tm_src = ""
    for flag in ("--policy-zero-init", "--policy-init-std", "--w-residual", "--walk-ref-residual-pitch",
                 "--walk-ref-residual-pitch-react", "--zero-offset-rock-deg", "--zero-offset-rock-prob",
                 "--range-sensor", "--range-sensor-set", "--obs-range"):
        if flag in args and f'"{flag}"' not in tm_src:
            e["errors"].append(f"{flag}: not a flag of {tree}'s train_mjx.py (branch too old?)")
    # #417 R7 / R8: the sagittal chain's residual scale, and its scale while v3's wall reaction is
    # engaged; rad >= 0 (0 = those channels do nothing)
    for flag in ("--walk-ref-residual-pitch", "--walk-ref-residual-pitch-react"):
        if flag in args:
            try:
                ok_ = float(getopt(flag, args)) >= 0.0
            except (TypeError, ValueError):
                ok_ = False
            if not ok_:
                e["errors"].append(f"{flag}: expected a scale >= 0 (rad)")
    # #417 R11: the per-leg calibration tilt adds to the zero-offset draw: R > 0, P in (0, 1], and the
    # zero-offset range within the per-joint clip (3 deg)
    if "--zero-offset-rock-deg" in args:
        try:
            r_, p_, z_ = (float(getopt(f, args)) for f in ("--zero-offset-rock-deg", "--zero-offset-rock-prob",
                                                           "--zero-offset-deg"))
            ok_ = r_ > 0.0 and 0.0 < p_ <= 1.0 and 0.0 < z_ <= 3.0
        except (TypeError, ValueError):
            ok_ = False
        if not ok_:
            e["errors"].append("--zero-offset-rock-deg R --zero-offset-rock-prob P: expected R > 0, P in (0, 1] "
                               "and --zero-offset-deg in (0, 3]")
    if "--walk-ref-residual-pitch-react" in args and wref and wref not in (
            "analytic3", "analytic4", "analytic5", "analytic6", "analytic7", "analytic8", "analytic9", "analytic10",
            "analytic11"):
        e["errors"].append("--walk-ref-residual-pitch-react gates on v3's wall reaction: needs "
                           "--walk-ref analytic3, analytic4, analytic5, analytic6, analytic7, analytic8, analytic9, "
                           "analytic10 or analytic11")
    if wref in ("analytic8", "analytic9", "analytic11") and "--range-sensor" not in args:
        e["errors"].append(f"--walk-ref {wref} requires --range-sensor (its wall reaction's second trigger; "
                           "sections 28-29)")
    if "--w-residual" in args:
        try:
            ok_ = float(getopt("--w-residual", args)) >= 0.0
        except (TypeError, ValueError):
            ok_ = False
        if not ok_:
            e["errors"].append("--w-residual: expected a weight >= 0")
    if e["errors"]:
        return e
    # 5) THE REAL TEST — construct the env on CPU with the recipe's kw
    env_kw = {}

    def fget(flag, conv):
        if flag not in args:
            return None
        try:
            return conv(args[args.index(flag) + 1])
        except (IndexError, ValueError):
            return None

    if "--zero-offset-rock-deg" in args:
        # #417 R11: the env checks the option against the zero-offset range (built with both)
        for flag, key in (("--zero-offset-deg", "zero_offset_deg"), ("--zero-offset-rock-deg", "zero_offset_rock_deg"),
                          ("--zero-offset-rock-prob", "zero_offset_rock_prob")):
            v = fget(flag, float)
            if v is not None:
                env_kw[key] = v
    if "--rise-ref-hold" in args:
        env_kw["rise_ref_hold"] = True
    if "--rise-ref-et-hold" in args:
        env_kw["rise_ref_et_hold"] = True
    if "--clock-freeze-stand" in args:
        env_kw["clock_stand_freeze"] = True
    g = fget("--stop-grace-s", float)
    if g:
        env_kw["stop_grace_s"] = g
    for flag, key, conv in (("--rise-ref", "rise_ref_npz", str),
                            ("--rise-ref-et", "rise_ref_et", float),
                            ("--rise-ref-s2", "rise_ref_s2", float),
                            ("--rise-ref-rsi", "rise_ref_rsi", float),
                            ("--rise-ref-residual", "rise_ref_residual", float)):
        v = fget(flag, conv)
        if v:
            env_kw[key] = v
    # the RSI phase window (train_mjx --rise-ref-rsi-window lo,hi): the env rejects one
    # outside [0, 1] -- check it here, not at 22:00 (issue #417)
    w = fget("--rise-ref-rsi-window", str)
    if w:
        try:
            env_kw["rise_ref_rsi_window"] = [float(x) for x in w.split(",")]
        except ValueError:
            e["errors"].append(f"--rise-ref-rsi-window {w!r}: expected lo,hi")
            return e
    for flag, key in (("--w-rise-ref", "w_rise_ref"), ("--w-rise-root", "w_rise_root")):
        v = fget(flag, float)
        if v:
            env_kw[key] = v
    if wref:
        # the env takes the reference, its residual map and its feedback at construction (it
        # needs the gait clock, which the loco family turns on)
        env_kw["walk_ref"] = wref
        env_kw["gait_clock"] = True
        r_ = fget("--walk-ref-residual", float)
        if r_:
            env_kw["walk_ref_residual"] = r_
        rp_ = fget("--walk-ref-residual-pitch", float)
        if rp_ is not None:
            env_kw["walk_ref_residual_pitch"] = rp_     # #417 R7 (0 is a value, not off)
        rr_ = fget("--walk-ref-residual-pitch-react", float)
        if rr_ is not None:
            env_kw["walk_ref_residual_pitch_react"] = rr_   # #417 R8 (0 is a value, not off)
        if "--walk-ref-feedback" in args:
            env_kw["walk_ref_feedback"] = True
    w_res = fget("--w-residual", float)
    if w_res:
        env_kw["w_residual"] = w_res      # #417: the env takes it (an old checkout's TypeError shows here)
    if "--range-sensor" in args:
        # #417 section 28: the env parses the parameters (range_sensor.parse), so a bad key fails here
        env_kw["range_sensor"] = fget("--range-sensor-set", str) or True
    if "--obs-range" in args:
        env_kw["obs_range"] = True
    f = fget("--joint-frictionloss", float)
    if f:
        env_kw["joint_frictionloss"] = f
    rng = fget("--joint-frictionloss-range", str)
    if rng:
        env_kw["joint_frictionloss_range"] = tuple(float(x) for x in rng.split(","))
    # the torso DR (train_mjx --torso-mass-range / --torso-com-y / -z / -x, #417): the env
    # constructor takes them, so a typo'd or unsupported one fails here, not at 22:00
    for flag, key in (("--torso-mass-range", "torso_mass_range"), ("--torso-com-y", "torso_com_y"),
                      ("--torso-com-z", "torso_com_z"), ("--torso-com-x", "torso_com_x")):
        if flag in args:
            v = fget(flag, float)
            if v is None or v < 0:
                e["errors"].append(f"{flag}: expected a number >= 0")
                return e
            env_kw[key] = v
    w = fget("--world", str)
    if w:
        # the lab world (#419): the env builds its geoms and spawn set from sim/worlds/<name>.json
        env_kw["world"] = {"world": w, "groups": fget("--world-groups", str),
                           "spawn": "--world-spawn" in args}
        if "--world-floor-friction" in args:      # only when asked: a job's older tree does not know the key
            env_kw["world"]["floor_friction"] = True
        if "--world-room-variation" in args:      # the same: only when asked
            env_kw["world"]["room_variation"] = True
    elif {"--world-groups", "--world-spawn", "--world-floor-friction", "--world-room-variation"} & set(args):
        e["errors"].append("--world-groups / --world-spawn / --world-floor-friction / --world-room-variation "
                           "need --world")
        return e
    payload = {"xml": xml, "servo_3250": fget("--servo-3250", str),
               "robot_arms": "--robot-arms" in args, "env_kw": env_kw}
    r = subprocess.run([VENV, "-c", ENV_TEST, json.dumps(payload)],
                       capture_output=True, text=True, cwd=tree, timeout=600)
    if "OK nq=" in r.stdout:
        e["env"] = r.stdout.strip().splitlines()[-1]
        if e.get("env_note"):
            e["env"] += "; " + e["env_note"]
        err = check_train_args(tree, tm_src, args)      # 6)
        if err:
            e["errors"].append(err)
        e["ok"] = not e["errors"]
    else:
        e["errors"].append("env CONSTRUCTION FAILED: " +
                           (r.stderr.strip().splitlines()[-1] if r.stderr else r.stdout[-300:]))
    return e


def main():
    jobs = sorted(glob.glob(os.path.join(Q, "[0-9]*")))
    log(f"=== pre-flight: {len(jobs)} queued job(s) ===")
    seen = set()
    queued = {}     # --out -> {job, action_map, ok}: teachers a later distill may name
    results = []
    for jf in jobs:
        try:
            res = check_job(jf, seen, queued)
            if not job_field(jf, "CMD"):
                a = parse_job(jf)
                if "--out" in a:
                    queued[getopt("--out", a)] = dict(
                        job=os.path.basename(jf), ok=res["ok"],
                        action_map=getopt("--action-map", a) or "legacy")
        except Exception as ex:
            res = {"job": os.path.basename(jf), "ok": False,
                   "errors": [f"preflight error: {ex!r}"]}
        results.append(res)
        log(f"  {res['job']}: {'PASS' if res['ok'] else 'FAIL'}"
            + (f" ({res.get('env')})" if res.get("env") else "")
            + ("; " + "; ".join(res["errors"]) if res["errors"] else ""))
    bad = [r for r in results if not r["ok"]]
    if bad and NOTIFY:
        notify(f"FAILED pre-flight for {len(bad)}/{len(results)} queued job(s): "
               + "; ".join(f"{r['job']}: {r['errors'][0][:160]}" for r in bad)
               + " — fix before 22:00 or the night is wasted.")
    log(f"=== pre-flight {'FAILED' if bad else 'PASSED'}: {len(bad)} bad of {len(results)} ===")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()