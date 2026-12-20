"""sim/mjx/referee_tree.py: a BRANCH= run is refereed on the code it trained on.

2026-12-18: robot_getup_x1k trained on sim/417-getup-v9, whose reference and plant main
does not have; the collector refereed it in main's tree and crashed. Throwaway git repos
only: the stub eval_precision.py prints where it ran, the stub Makefile "builds" a plant.
"""
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
MJX = os.path.join(HERE, "..", "sim", "mjx")
sys.path.insert(0, MJX)

import referee_tree as R                            # noqa: E402

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux"),
                                reason="the night harness is Linux-only")
# no GIT_* from a pre-push hook: the throwaway repo must not resolve to this one
ENV = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
STUB = """import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import referee_tree
referee_tree.delegate(ROOT, sys.argv[1:])
name = sys.argv[sys.argv.index("--run-name") + 1]
open(os.path.join(ROOT, "sim", "runs", name, "scorecard.md"), "w").write(
    open(os.path.join(ROOT, "plant")).read())
print("graded in", ROOT, sys.argv[1:])
"""


def git(root, *args):
    return subprocess.run(["git", "-C", str(root), "-c", "user.name=t", "-c", "user.email=t@t", *args],
                          check=True, capture_output=True, text=True, env=ENV).stdout.strip()


@pytest.fixture
def rig(tmp_path, monkeypatch):
    for k in list(os.environ):
        if k.startswith("GIT_"):
            monkeypatch.delenv(k)
    monkeypatch.setenv("REFEREE_TREES", str(tmp_path / "trees"))
    root = tmp_path / "repo"
    (root / "sim" / "mjx").mkdir(parents=True)
    shutil.copy(os.path.join(MJX, "referee_tree.py"), root / "sim" / "mjx")
    (root / "sim" / "mjx" / "eval_precision.py").write_text(STUB)
    (root / "Makefile").write_text("plant-data:\n\tcp body plant\n")
    (root / "body").write_text("main body")
    (root / "plant").write_text("main body")
    (root / ".gitignore").write_text("plant\nsim/runs\n")
    git(tmp_path, "init", "-q", "-b", "main", str(root))
    git(root, "add", "-A")
    git(root, "commit", "-qm", "main")
    git(root, "checkout", "-q", "-b", "topic")
    (root / "body").write_text("topic body")
    git(root, "commit", "-qam", "topic")
    sha = git(root, "rev-parse", "HEAD")
    git(root, "checkout", "-q", "main")
    run = root / "sim" / "runs" / "r1"
    run.mkdir(parents=True)
    return root, run, sha


def referee(root):
    return subprocess.run([sys.executable, str(root / "sim" / "mjx" / "eval_precision.py"),
                           "--run-name", "r1", "--render"], capture_output=True, text=True)


def test_branch_run_is_graded_on_its_own_plant_into_the_same_run_dir(rig, tmp_path):
    root, run, sha = rig
    assert R.mark(str(run), "topic", sha)
    for _ in range(2):                       # the second referee (--sil) reuses the tree
        r = referee(root)
        assert r.returncode == 0, r.stderr
        assert f"graded in {tmp_path}/trees/{sha[:12]}" in r.stdout
        assert "['--run-name', 'r1', '--render']" in r.stdout
        assert (run / "scorecard.md").read_text() == "topic body"
    assert (root / "plant").read_text() == "main body"


def test_unmarked_run_is_graded_here(rig, tmp_path):
    root, run, _ = rig
    r = referee(root)
    assert r.returncode == 0 and f"graded in {root}" in r.stdout
    assert not (tmp_path / "trees").exists()


def test_merged_branch_is_graded_here(rig):
    root, run, sha = rig
    R.mark(str(run), "topic", sha)
    git(root, "merge", "-q", "--ff-only", "topic")
    assert R.foreign_code(str(root), str(run)) is None
    assert f"graded in {root}" in referee(root).stdout


def test_main_job_gets_no_marker(rig):
    _, run, sha = rig
    assert not R.mark(str(run), "main", sha)
    assert not R.mark(str(run), "", sha)
    assert not R.mark(str(run), "topic", "")
    assert not (run / R.MARKER).exists()


@pytest.mark.parametrize("broken", ["sha", "build"])
def test_unpreparable_tree_fails_instead_of_grading_here(rig, broken):
    root, run, sha = rig
    if broken == "build":
        git(root, "checkout", "-q", "topic")
        (root / "Makefile").write_text("plant-data:\n\tfalse\n")
        git(root, "commit", "-qam", "broken build")
        sha = git(root, "rev-parse", "HEAD")
        git(root, "checkout", "-q", "main")
    R.mark(str(run), "topic", "0" * 40 if broken == "sha" else sha)
    r = referee(root)
    assert r.returncode != 0 and "[referee-tree]" in r.stderr
    assert not (run / "scorecard.md").exists()


def test_marker_without_a_branch_name_fetches_the_commit(rig, tmp_path):
    """The referee checkout fetches only main: a distill's commit may be missing there."""
    root, run, sha = rig
    git(tmp_path, "clone", "-q", "--bare", str(root), str(tmp_path / "origin.git"))
    only_main = tmp_path / "only_main"
    git(tmp_path, "clone", "-q", "--single-branch", "-b", "main",
        f"file://{tmp_path}/origin.git", str(only_main))
    run2 = only_main / "sim" / "runs" / "r1"
    run2.mkdir(parents=True)
    (only_main / "plant").write_text("main body")
    assert not R._have(str(only_main), sha)
    assert R.mark(str(run2), sha, sha)
    r = referee(only_main)
    assert r.returncode == 0, r.stderr
    assert (run2 / "scorecard.md").read_text() == "topic body"


@pytest.mark.parametrize("branch,merged,marked", [
    ("topic", False, "topic"), ("main", False, None),
    (None, False, "a" * 40),       # a distill job's state: SHA= only, not on main
    (None, True, None)])           # ... and on main
def test_collector_marks_branch_runs(tmp_path, branch, merged, marked):
    """The real night_collect_local.sh on a fake night; the referee is a stub python."""
    repo, night, src, home = (tmp_path / d for d in ("repo", "night", "src", "home"))
    for d in (night, src / "r1", home, repo / "sim" / "mjx"):
        d.mkdir(parents=True)
    (src / "r1" / "config.json").write_text("{}")
    shutil.copy(os.path.join(MJX, "referee_tree.py"), repo / "sim" / "mjx")
    (repo / "Makefile").write_text("plant-data:\n\ttrue\n")
    origin = tmp_path / "origin.git"
    git(tmp_path, "init", "-q", "-b", "main", str(repo))
    git(repo, "add", "-A")
    git(repo, "commit", "-qm", "x")
    git(tmp_path, "clone", "-q", "--bare", str(repo), str(origin))
    git(repo, "remote", "add", "origin", str(origin))
    sha = git(repo, "rev-parse", "HEAD") if merged else "a" * 40
    (night / "state.done.r1").write_text(
        f"PID=1\nOUT=r1\nSHA={sha}\n" + (f"BRANCH={branch}\n" if branch else ""))
    py = tmp_path / "py"
    py.write_text(f'#!/bin/bash\n[[ $1 == *referee_tree.py ]] && exec {sys.executable} "$@"\nexit 0\n')
    py.chmod(0o755)
    env = {**ENV, "HOME": str(home), "COLLECT_REPO": str(repo), "NIGHT_DIR": str(night),
           "COLLECT_SRC": str(src), "COLLECT_LOG": str(tmp_path / "log"), "COLLECT_PY": str(py)}
    r = subprocess.run(["bash", os.path.join(HERE, "..", "infra", "night_collect_local.sh")],
                       env=env, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    marker = repo / "sim" / "runs" / "r1" / R.MARKER
    assert "SCORECARD: sim/runs/r1/scorecard.md" in (tmp_path / "log").read_text()
    assert marker.exists() == bool(marked)
    if marked:
        assert json.loads(marker.read_text()) == {"branch": marked, "sha": sha}
