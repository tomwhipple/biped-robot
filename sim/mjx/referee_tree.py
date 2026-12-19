"""Grade a run from an unmerged branch on the code it trained on.

The night collector referees in the main checkout. A BRANCH= job may carry its own
plant, reference or scenarios, which main does not have: the referee then crashes
(2026-12-18, robot_getup_x1k: its --rise-ref existed only on sim/417-getup-v9), or,
worse, grades the policy on another robot. For such a run the collector writes
<run>/referee_code.json ({"branch", "sha"}, `referee_tree.py mark`), and
eval_precision.py, run as a script, re-executes itself in a worktree at that commit
with the plant built. The results land in the same run directory.

A run without the marker, or whose commit is already in this checkout's history, is
graded here as before. If the tree cannot be prepared the referee fails: it never
falls back to this checkout's plant.

Trees are kept, one per commit, in $REFEREE_TREES (default
~/code/robot-mjx/night/referee-trees); `git worktree remove --force` drops one.
Stdlib only: this runs before jax and mujoco are imported.
"""
import fcntl
import json
import os
import subprocess
import sys

MARKER = "referee_code.json"


def _git(root, *args):
    return subprocess.run(["git", "-C", root, *args], capture_output=True, text=True)


def _in_history(root, sha):
    return _git(root, "merge-base", "--is-ancestor", sha, "HEAD").returncode == 0


def _have(root, sha):
    return _git(root, "cat-file", "-e", f"{sha}^{{commit}}").returncode == 0


def mark(run_dir, branch, sha):
    """Record the commit a branch run trained on. main and unknown commits: no marker."""
    if branch in ("", "main") or not sha:
        return False
    with open(os.path.join(run_dir, MARKER), "w") as f:
        json.dump({"branch": branch, "sha": sha}, f)
    return True


def foreign_code(root, run_dir):
    """The run's {"branch", "sha"} if it must be graded on other code than root's, else None."""
    try:
        with open(os.path.join(run_dir, MARKER)) as f:
            code = json.load(f)
    except FileNotFoundError:
        return None
    return None if _in_history(root, code["sha"]) else code


def trees_dir():
    return os.environ.get("REFEREE_TREES") or os.path.expanduser(
        "~/code/robot-mjx/night/referee-trees")


def prepare(root, code, run_name, run_dir, python=sys.executable):
    """-> a worktree at code["sha"], plant built, with sim/runs/<run_name> linked to run_dir."""
    sha, branch = code["sha"], code["branch"]
    os.makedirs(trees_dir(), exist_ok=True)
    tree = os.path.join(trees_dir(), sha[:12])
    with open(tree + ".lock", "w") as lock:      # the collector referees several runs at once
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not _have(root, sha):
            _git(root, "fetch", "-q", "origin", branch)
        if not os.path.exists(os.path.join(tree, ".git")):
            r = _git(root, "worktree", "add", "-q", "--force", "--detach", tree, sha)
            if r.returncode:
                raise SystemExit(f"[referee-tree] no worktree at {branch} {sha[:12]}: {r.stderr.strip()}")
        head = _git(tree, "rev-parse", "HEAD").stdout.strip()
        if head != sha:
            raise SystemExit(f"[referee-tree] {tree} is at {head[:12]}, not {sha[:12]}")
        r = subprocess.run(["make", "-j6", "-C", tree, "plant-data", f"PY={python}"],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode:
            raise SystemExit(f"[referee-tree] make plant-data failed in {tree}:\n{r.stdout[-3000:]}")
        link = os.path.join(tree, "sim", "runs", run_name)
        os.makedirs(os.path.dirname(link), exist_ok=True)
        if os.path.islink(link):
            os.unlink(link)
        os.symlink(os.path.realpath(run_dir), link)
    return tree


def _run_name(argv):
    for i, a in enumerate(argv):
        if a == "--run-name" and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith("--run-name="):
            return a.split("=", 1)[1]
    return None


def delegate(root, argv):
    """Re-execute eval_precision.py in the run's own tree if it needs one; else return."""
    name = _run_name(argv)
    if not name:
        return
    run_dir = os.path.join(root, "sim", "runs", name)
    code = foreign_code(root, run_dir)
    if code is None:
        return
    tree = prepare(root, code, name, run_dir)
    print(f"[referee-tree] {name} trained on {code['branch']} {code['sha'][:12]}, not in this "
          f"checkout: refereeing in {tree}", flush=True)
    mjx = os.path.join(tree, "sim", "mjx")
    os.chdir(mjx)
    os.execv(sys.executable, [sys.executable, os.path.join(mjx, "eval_precision.py"), *argv])


if __name__ == "__main__":
    # referee_tree.py mark <run dir> <branch> <sha>   (night_collect_local.sh)
    if len(sys.argv) != 5 or sys.argv[1] != "mark":
        sys.exit("usage: referee_tree.py mark <run dir> <branch> <sha>")
    mark(*sys.argv[2:])
