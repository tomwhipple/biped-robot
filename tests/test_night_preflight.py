"""infra/night/preflight.sh.py: a BRANCH= job is checked in its own branch's tree,
and a stalled fetch does not fail a job (both 2026-12-18). A throwaway origin and
clone; the env constructor is a stub, so no jax, no GPU, no network."""
import importlib.machinery
import importlib.util
import os
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GIT_ENV = {**{k: v for k, v in os.environ.items() if not k.startswith("GIT_")},
           "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t",
           "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t"}


def git(cwd, *a):
    return subprocess.run(["git", "-C", str(cwd), *a], check=True, env=GIT_ENV,
                          capture_output=True, text=True).stdout.strip()


@pytest.fixture
def pf(tmp_path, monkeypatch):
    for k in [k for k in os.environ if k.startswith("GIT_")]:
        monkeypatch.delenv(k)           # the pre-push hook exports GIT_DIR
    work, origin, mjx = tmp_path / "work", tmp_path / "origin.git", tmp_path / "mjx"
    subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(origin)], check=True)
    (work / "sim").mkdir(parents=True)
    git(work, "init", "-q", "-b", "main")
    git(work, "remote", "add", "origin", str(origin))
    (work / ".gitignore").write_text("build/\n/night/\n")
    (work / "Makefile").write_text("plant-data:\n\tmkdir -p build && cp sim/plant build/plant\n")
    (work / "sim" / "plant").write_text("main")
    git(work, "add", "-A")
    git(work, "commit", "-qm", "main")
    git(work, "push", "-q", "origin", "main")
    for br, body in (("feat", "plant-data:\n\tmkdir -p build && cp sim/plant build/plant\n"),
                     ("broken", "plant-data:\n\t@echo no plant >&2; exit 3\n")):
        git(work, "checkout", "-q", "-b", br, "main")
        (work / "sim" / "ref.npz").write_text("x")
        (work / "sim" / "plant").write_text(br)
        (work / "Makefile").write_text(body)
        git(work, "add", "-A")
        git(work, "commit", "-qm", br)
        git(work, "push", "-q", "origin", br)
    subprocess.run(["git", "clone", "-q", str(origin), str(mjx)], check=True)
    q = mjx / "night" / "queue"
    q.mkdir(parents=True)
    loader = importlib.machinery.SourceFileLoader(
        "preflight_ut", os.path.join(ROOT, "infra", "night", "preflight.sh.py"))
    m = importlib.util.module_from_spec(importlib.util.spec_from_loader("preflight_ut", loader))
    monkeypatch.setattr(sys, "dont_write_bytecode", True)
    loader.exec_module(m)
    for k, v in dict(BASE=str(tmp_path / "base"), CODE=str(mjx), MJX=str(mjx), Q=str(q),
                     NIGHT_RUNS=str(mjx / "sim" / "runs"), TREE=str(mjx / "night" / "preflight-tree"),
                     VENV=sys.executable, LOG=str(tmp_path / "log"),
                     # the stub "env": reports which tree's plant it was built from
                     ENV_TEST="print('OK nq=' + open('build/plant').read())").items():
        monkeypatch.setattr(m, k, v)
    m.work = work
    return m


def job(pf, name, branch, ref="--rise-ref ref.npz"):
    p = os.path.join(pf.Q, name)
    with open(p, "w") as f:
        f.write((f"BRANCH={branch}\n" if branch else "") + f"--out {name}_run {ref}\n")
    return p


def test_branch_job_is_checked_in_its_own_tree(pf):
    head = git(pf.MJX, "rev-parse", "HEAD")
    r = pf.check_job(job(pf, "1-a", "feat"), set())
    assert r["ok"], r["errors"]
    assert r["env"] == "OK nq=feat"                                 # the branch's plant, not main's
    assert git(pf.MJX, "rev-parse", "HEAD") == head                 # the clone stays on main
    assert not os.path.exists(os.path.join(pf.MJX, "sim", "ref.npz"))


def test_new_branch_tip_is_picked_up_by_the_kept_tree(pf):
    assert pf.check_job(job(pf, "1-a", "feat"), set())["ok"]
    git(pf.work, "checkout", "-q", "feat")
    (pf.work / "sim" / "plant").write_text("feat2")
    git(pf.work, "commit", "-qam", "2")
    git(pf.work, "push", "-q", "origin", "feat")
    pf._fetched.clear()
    pf._trees.clear()                                               # the next pre-flight
    assert pf.check_job(job(pf, "1-b", "feat"), set())["env"] == "OK nq=feat2"


def test_branch_job_finds_its_walk_reference_and_flags_in_its_own_tree(pf):
    """#417: a walking job on a branch names a reference and trainer flags main does not have yet."""
    git(pf.work, "checkout", "-q", "feat")
    (pf.work / "sim" / "mjx").mkdir()
    (pf.work / "sim" / "mjx" / "train_mjx.py").write_text('p.add_argument("--policy-zero-init")\n')
    git(pf.work, "add", "-A")
    git(pf.work, "commit", "-qm", "walk")
    git(pf.work, "push", "-q", "origin", "feat")
    ref = "--walk-ref ref.npz --policy-zero-init"
    r = pf.check_job(job(pf, "1-a", "feat", ref), set())
    assert r["ok"], r["errors"]
    r = pf.check_job(job(pf, "1-b", None, ref), set())
    assert any("missing --walk-ref npz" in x for x in r["errors"])
    assert any("not a flag of" in x for x in r["errors"])


def test_main_job_still_fails_on_a_reference_main_lacks(pf):
    r = pf.check_job(job(pf, "1-a", None), set())
    assert not r["ok"] and "missing --rise-ref npz" in r["errors"][0]
    assert not os.path.exists(pf.TREE)                              # main needs no second tree


@pytest.mark.parametrize("branch,why", [("broken", "make plant-data on broken failed"),
                                        ("nosuch", "checkout of origin/nosuch failed")])
def test_unusable_branch_fails_the_job(pf, branch, why):
    r = pf.check_job(job(pf, "1-a", branch), set())
    assert not r["ok"] and why in r["errors"][0]


def test_stalled_fetch_is_retried_once_then_uses_the_last_tip(pf, monkeypatch):
    real, fetches = subprocess.run, []

    def run(cmd, *a, **kw):
        if "fetch" in cmd:
            fetches.append(cmd)
            raise subprocess.TimeoutExpired(cmd, kw["timeout"])
        return real(cmd, *a, **kw)
    monkeypatch.setattr(pf.subprocess, "run", run)
    for name in ("1-a", "1-b"):
        assert pf.check_job(job(pf, name, "feat"), set())["ok"]
    assert len(fetches) == 2                                        # two tries, once per pre-flight
    assert "timed out; using the last fetched tip" in open(pf.LOG).read()


def init_job(pf, name, init):
    p = os.path.join(pf.Q, name)
    with open(p, "w") as f:
        f.write(f"--out {name}_run --init-from {init}\n")
    return p


def test_init_from_an_earlier_queued_job_passes(pf):
    """2026-12-23: a curriculum stage-2 job warm-starts from a stage-1 job queued the same night."""
    os.makedirs(os.path.join(pf.CODE, "build"), exist_ok=True)
    with open(os.path.join(pf.CODE, "build", "plant"), "w") as f:
        f.write("main")
    seen, queued = set(), {}
    queued["01-stage1_run"] = dict(job="01-stage1", ok=True, action_map="full")
    r2 = pf.check_job(init_job(pf, "02-stage2", "01-stage1_run"), seen, queued)
    assert r2["ok"], r2
    assert "trains earlier tonight" in r2["env"]


def test_init_from_a_failed_earlier_job_fails(pf):
    queued = {"01-stage1_run": dict(job="01-stage1", ok=False, action_map="full")}
    r = pf.check_job(init_job(pf, "02-stage2", "01-stage1_run"), set(), queued)
    assert not r["ok"] and "failed pre-flight" in r["errors"][0]


def test_init_from_missing_and_not_queued_fails(pf):
    r = pf.check_job(init_job(pf, "02-stage2", "nowhere_run"), set(), {})
    assert not r["ok"] and "missing --init-from checkpoint" in r["errors"][0]


def test_the_trainers_own_parser_sees_the_args(pf):
    """#454: --supply-sag-ohm built its env here and died at launch on an import inside build_env_kw."""
    git(pf.work, "checkout", "-q", "feat")
    (pf.work / "sim" / "mjx").mkdir()
    (pf.work / "sim" / "kernels.py").write_text("")
    (pf.work / "sim" / "mjx" / "train_mjx.py").write_text(
        "import argparse, os\n"
        "def make_parser():\n"
        "    p = argparse.ArgumentParser()\n"
        "    for f in (\"--out\", \"--rise-ref\", \"--sag\"):\n"
        "        p.add_argument(f)\n"
        "    return p\n"
        "def build_env_kw(a):\n"
        "    assert os.environ[\"CUDA_VISIBLE_DEVICES\"] == \"\"\n"
        "    if a.sag:\n"
        "        import kernels\n")
    git(pf.work, "add", "-A")
    git(pf.work, "commit", "-qm", "trainer")
    git(pf.work, "push", "-q", "origin", "feat")
    r = pf.check_job(job(pf, "1-a", "feat"), set())
    assert r["ok"], r["errors"]
    r = pf.check_job(job(pf, "1-b", "feat", "--sag 1"), set())
    assert not r["ok"] and "No module named 'kernels'" in r["errors"][0]
    r = pf.check_job(job(pf, "1-c", "feat", "--typo 1"), set())
    assert not r["ok"] and "unrecognized arguments: --typo" in r["errors"][0]
