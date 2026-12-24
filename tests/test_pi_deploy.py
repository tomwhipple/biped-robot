"""bipedd's cross-build and deploy (pi/cross/, pi/deploy-send.sh, pi/deploy.sh, pi/deployed.sh, the units and
pi/biped.conf), run as they are against scratch directories in tmp_path, with recording stubs on PATH for
docker, ssh, rsync, sudo, systemctl, journalctl, ldd, id and readelf. Nothing here needs Docker, a Pi, root
or the network, and nothing touches the machine's own /etc or /usr: `make cross-test` runs it, and so does
`make pytest`.

The real cross-build is `make cross-build` (or the pre-push hook's `make cross-gate`) where the pinned
image is on the machine.
"""
import grp
import hashlib
import os
import pwd
import re
import shutil
import stat
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
PI = ROOT / "pi"
CROSS = PI / "cross"
COMMIT = "0123456789abcdef0123456789abcdef01234567"
RC_COMMIT = "fedcba9876543210fedcba9876543210fedcba98"
LIB = b"a stand-in for the pinned libzenohc.so\n"
UNITS = ["bipedd.service", "biped-halt.path", "biped-halt.service"]
OWNER = f"{pwd.getpwuid(os.getuid()).pw_name}:{grp.getgrgid(os.getgid()).gr_name}"


MAKE_VARS = ("MAKEFLAGS", "MFLAGS", "MAKELEVEL", "MAKEOVERRIDES")


def clean_env(**extra):
    """The environment for EVERY subprocess here: this process's, without any GIT_* variable and
    without make's. A pre-push hook exports GIT_DIR and GIT_INDEX_FILE naming the pushing repo, and
    runs pytest under make: inherited, they would make a script (or git) run in a scratch repo describe
    or write the real one, and a make run here join the hook's."""
    e = {k: v for k, v in os.environ.items() if not k.startswith("GIT_") and k not in MAKE_VARS}
    # Several tests point HOME at a scratch dir, which drops the user's global safe.directory: git
    # then calls a checkout owned by another user (mira's ~/code/robot is owned by tw, run as claw)
    # "dubious" and cross.sh says it "is not a git checkout". Command-line scope (GIT_CONFIG_*) is
    # protected config, so git honours safe.directory from it.
    e.update(GIT_CONFIG_COUNT="1", GIT_CONFIG_KEY_0="safe.directory", GIT_CONFIG_VALUE_0=str(ROOT))
    e.update(extra)
    return e


def git(cwd, *args):
    """git in cwd and only there (clean_env), as a fixed test author."""
    env = clean_env(GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com", GIT_COMMITTER_NAME="t",
                    GIT_COMMITTER_EMAIL="t@example.com")
    return subprocess.run(["git", *args], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout.strip()


def sha(b):
    return hashlib.sha256(b).hexdigest()


def text(r):
    return r.stdout + r.stderr


def make_exec(p, body):
    p.write_text("#!/bin/sh\n" + body)
    p.chmod(p.stat().st_mode | stat.S_IXUSR)


# ---------------------------------------------------------------------------- the stubs

STUBS = {
    "sudo": 'echo "sudo $*" >> "$CALLS"\nexec "$@"\n',
    # systemd's state is files under $STATE: enabled/<unit>, active/<unit>, pid, since. A (re)start of
    # bipedd fails (the unit is left inactive) while the installed program's sha256 is $STUB_BAD_SHA.
    "systemctl": r'''echo "systemctl $*" >> "$CALLS"
verb=$1; shift
quiet=0; unit=
for a in "$@"; do case "$a" in --quiet) quiet=1 ;; -*) ;; *) unit=$a ;; esac; done
case "$verb" in
  is-active)
    if [ -e "$STATE/active/$unit" ]; then [ "$quiet" = 1 ] || echo active; exit 0
    else [ "$quiet" = 1 ] || echo inactive; exit 3; fi ;;
  is-enabled)
    if [ -e "$STATE/enabled/$unit" ]; then [ "$quiet" = 1 ] || echo enabled; exit 0
    else [ "$quiet" = 1 ] || echo disabled; exit 1; fi ;;
  enable) : > "$STATE/enabled/$unit" ;;
  stop) rm -f "$STATE/active/$unit" ;;
  start|restart)
    if [ "$unit" = bipedd ] && [ -n "${STUB_BAD_SHA:-}" ] && \
       [ "$(sha256sum "$DEPLOY_PREFIX/bin/bipedd" | cut -d' ' -f1)" = "$STUB_BAD_SHA" ]; then
      rm -f "$STATE/active/bipedd"; exit 0
    fi
    : > "$STATE/active/$unit"
    if [ "$unit" = bipedd ]; then
      echo $(( $(cat "$STATE/pid" 2>/dev/null || echo 100) + 1 )) > "$STATE/pid"
      date '+%Y-%m-%d %H:%M:%S' > "$STATE/since"
    fi ;;
  show)
    prop=$2
    case "$prop" in
      MainPID) if [ -e "$STATE/active/$unit" ]; then cat "$STATE/pid"; else echo 0; fi ;;
      ActiveEnterTimestamp) cat "$STATE/since" 2>/dev/null || true ;;
      NRestarts) echo 0 ;;
    esac ;;
esac
exit 0
''',
    "journalctl": 'echo "journalctl $*" >> "$CALLS"\necho "bipedd: version v-stub (link v2), robot biped, board none"\n',
    # ldd: libzenohc.so resolves to $STUB_LDD_ZLIB (default $DEPLOY_ZENOH_LIB); STUB_LDD_MISSING=1 says
    # "not found"; STUB_LDD_OTHER_FOR=<path>: for that file, another libzenohc.
    "ldd": r'''echo "ldd $*" >> "$CALLS"
[ -z "${LD_LIBRARY_PATH:-}" ] || echo "ldd saw LD_LIBRARY_PATH=$LD_LIBRARY_PATH" >> "$CALLS"
if [ -n "${STUB_LDD_MISSING:-}" ]; then
  printf '\tlibzenohc.so => not found\n'; exit 0
fi
z=${STUB_LDD_ZLIB:-$DEPLOY_ZENOH_LIB}
[ "$1" != "${STUB_LDD_OTHER_FOR:-}" ] || z=/opt/elsewhere/libzenohc.so
printf '\tlinux-vdso.so.1 (0x0000ffff00000000)\n'
printf '\tlibzenohc.so => %s (0x0000ffff00010000)\n' "$z"
printf '\tlibprotobuf.so.32 => /lib/aarch64-linux-gnu/libprotobuf.so.32 (0x0000ffff00020000)\n'
''',
    "id": r'''echo "id $*" >> "$CALLS"
if [ "$*" = "-u robot" ]; then [ -z "${STUB_NO_ROBOT:-}" ] || exit 1; echo 999; exit 0; fi
exec /usr/bin/id "$@"
''',
    "ssh": 'echo "ssh $*" >> "$CALLS"\n',
    "rsync": 'echo "rsync $*" >> "$CALLS"\n',
    # docker: `image inspect -f {{.Id}} X` answers $STUB_IMAGE_ID (none: exit 1). `run` is logged, and
    # writes a stand-in bipedd and manifest into the /out mount.
    "docker": r'''echo "docker $*" >> "$CALLS"
case "$1" in
  image) [ -n "${STUB_IMAGE_ID:-}" ] || exit 1; echo "$STUB_IMAGE_ID" ;;
  run)
    for a in "$@"; do case "$a" in *:/out) o=${a%:/out} ;; esac; done
    printf 'stand-in\n' > "$o/bipedd"
    echo "file=bipedd sha256=$(sha256sum "$o/bipedd" | cut -d' ' -f1) size=9" > "$o/manifest" ;;
  *) exit 2 ;;
esac
''',
}
READONLY = ("systemctl is-", "systemctl show", "id ", "ldd ")


class Pi:
    """A scratch Pi: ~/biped/pi (the repo's scripts and units, a test pin for libzenohc),
    ~/biped/deploy-in (what make pi-deploy sent), the root (/usr/local, /etc, /usr/lib) and the stubs."""

    def __init__(self, tmp):
        self.tmp = tmp
        self.pidir = tmp / "home/biped/pi"
        self.inbox = tmp / "home/biped/deploy-in"
        self.root = tmp / "root"
        self.prefix = self.root / "usr/local"
        self.units = self.root / "etc/systemd/system"
        self.conf = self.root / "etc/biped.conf"
        self.zlib = self.root / "usr/lib/libzenohc.so"
        self.stub = tmp / "stub"
        self.state = self.stub / "state"
        for d in (self.pidir, self.inbox, self.prefix, self.units, self.zlib.parent,
                  self.stub / "bin", self.state / "enabled", self.state / "active"):
            d.mkdir(parents=True, exist_ok=True)
        for f in ["deploy.sh", "deployed.sh", "biped.conf", *UNITS]:
            shutil.copy(PI / f, self.pidir / f)
        self.zlib.write_bytes(LIB)
        (self.pidir / "zenoh-lib.pins").write_text(
            f"# test pin\nlib  {len(LIB)}  {sha(LIB)}  usr/lib/libzenohc.so\n")
        for name, body in STUBS.items():
            make_exec(self.stub / "bin" / name, body)
        self.calls = self.stub / "calls.log"
        self.calls.write_text("")
        self.env = clean_env(PATH=f"{self.stub / 'bin'}:{os.environ['PATH']}", CALLS=str(self.calls),
                        STATE=str(self.state), DEPLOY_PREFIX=str(self.prefix), DEPLOY_UNIT_DIR=str(self.units),
                        DEPLOY_CONF=str(self.conf), DEPLOY_ZENOH_LIB=str(self.zlib), DEPLOY_OWNER=OWNER,
                        DEPLOY_SETTLE="0", HOME=str(tmp / "home"))
        for k in ("ALLOW_DIRTY", "LD_LIBRARY_PATH", "SUDO"):
            self.env.pop(k, None)
        self.version = None

    def build(self, version="v1-test-1-g0123456", tag="a", dirty=0, rc_dirty=0, note="", commit=COMMIT):
        """What make pi-deploy sends: a stand-in bipedd (it answers --version) and its manifest, written by
        pi/cross/manifest.sh."""
        b = self.inbox / "bipedd"
        make_exec(b, f"# build {tag}\necho 'bipedd {version} (link v2)'\n")
        e = clean_env(BIPED_COMMIT=commit, RC_COMMIT=RC_COMMIT, BIPED_DIRTY=str(dirty),
                 RC_DIRTY=str(rc_dirty), BIPEDD_VERSION=version, CROSS_NOTE=note, CROSS_IMAGE="test image")
        r = subprocess.run(["sh", str(CROSS / "manifest.sh"), str(self.inbox), "bipedd"], env=e,
                           capture_output=True, text=True)
        assert r.returncode == 0, text(r)
        self.version = version
        return b

    def run(self, script, *args, **env):
        e = dict(self.env)
        for k, v in env.items():
            if v is None:
                e.pop(k, None)
            else:
                e[k] = v
        return subprocess.run(["sh", str(self.pidir / script), *args], env=e, cwd=self.tmp / "home",
                              capture_output=True, text=True, timeout=60)

    def deploy(self, *args, **env):
        return self.run("deploy.sh", *args, **env)

    def deployed(self, want=COMMIT, dirty="0", units=True, **env):
        w = " ".join(f"{u}={sha((PI / u).read_bytes())}" for u in UNITS) if units else ""
        return self.run("deployed.sh", WANT_COMMIT=want, WANT_DIRTY=dirty, WANT_UNITS=w,
                        ZLIB_PIN=f"{len(LIB)} {sha(LIB)}", **env)

    def call_log(self):
        return [ln for ln in self.calls.read_text().splitlines() if ln]

    def sudo_calls(self):
        return [ln for ln in self.call_log() if ln.startswith("sudo ")]

    def clear_calls(self):
        self.calls.write_text("")

    def snap(self):
        out = {}
        for p in sorted(self.root.rglob("*")):
            rel = str(p.relative_to(self.root))
            out[rel] = None if p.is_dir() else p.read_bytes()
        return out

    def bin(self):
        return self.prefix / "bin/bipedd"

    def assert_readonly(self):
        bad = [c for c in self.call_log() if not c.startswith(READONLY)]
        assert not bad, f"mutating calls: {bad}"


@pytest.fixture
def pi(tmp_path):
    if not sys.platform.startswith("linux"):
        pytest.skip("deploy.sh and deployed.sh run on the Pi: Linux-only")
    return Pi(tmp_path)


# ---------------------------------------------------------------------------- every script

SCRIPTS = [PI / "deploy.sh", PI / "deployed.sh", PI / "deploy-send.sh", CROSS / "cross.sh",
           CROSS / "inside-build.sh", CROSS / "unpack-zenoh.sh", CROSS / "check-binaries.sh", CROSS / "manifest.sh"]


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_syntax_is_posix_sh(script):
    dash = shutil.which("dash")
    if not dash:
        pytest.skip("dash is not installed: the Pi's /bin/sh could not be checked")
    r = subprocess.run([dash, "-n", str(script)], env=clean_env(), capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_shellcheck(script):
    sc = shutil.which("shellcheck")
    if not sc:
        pytest.skip("shellcheck is not installed")
    r = subprocess.run([sc, "-s", "sh", "-e", "SC2046,SC2086,SC2012", str(script)], env=clean_env(), capture_output=True,
                       text=True)
    assert r.returncode == 0, r.stdout


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_nothing_is_downloaded_built_or_pulled(script):
    """No script of the cross-build or the deploy fetches anything or makes an image."""
    body = "\n".join(ln for ln in script.read_text().splitlines() if not ln.lstrip().startswith("#"))
    for word in ("curl", "wget", "docker build", "docker pull", "buildx", "apt-get", "pip "):
        assert word not in body, f"{script.name} mentions {word!r}"


# ---------------------------------------------------------------------------- the units and the conf

def unit(name):
    return (PI / name).read_text()


def directives(name):
    out = {}
    for ln in unit(name).splitlines():
        if "=" in ln and not ln.lstrip().startswith(("#", "[")):
            k, v = ln.split("=", 1)
            out.setdefault(k.strip(), []).append(v.strip())
    return out


def test_bipedd_service_is_the_fixed_design():
    d = directives("bipedd.service")
    assert d["User"] == ["robot"] and d["Restart"] == ["always"] and d["RestartSec"] == ["2"]
    assert d["RuntimeDirectory"] == ["bipedd"] and "RuntimeDirectoryPreserve" not in d
    assert d["After"] == ["network-online.target"] and d["Wants"] == ["network-online.target"]
    assert d["NoNewPrivileges"] == ["yes"] and d["ProtectSystem"] == ["strict"]
    assert d["ProtectHome"] == ["yes"] and d["PrivateTmp"] == ["yes"]
    assert "PrivateDevices" not in d                     # /dev/serial0 is the next link
    assert d["EnvironmentFile"] == ["-/usr/local/share/biped/deployed.env"]
    assert d["UnsetEnvironment"] == ["LD_LIBRARY_PATH LD_PRELOAD"]
    assert not any(k == "Environment" and "LD_" in v for k, vs in d.items() for v in vs)
    assert "LD_LIBRARY_PATH=" not in unit("bipedd.service") and "LD_PRELOAD=" not in unit("bipedd.service")
    (start,) = d["ExecStart"]
    assert start == "/usr/local/bin/bipedd --robot-id biped --description-commit ${BIPED_DESCRIPTION_COMMIT}"
    # the options are bipedd's own, and the bus is robo-control's defaults (no ROBO_* setting)
    main = (PI / "bipedd/src/main.cpp").read_text()
    for opt in re.findall(r"--[a-z-]+", start):
        assert f'"{opt}"' in main, opt
    assert "ROBO_" not in "".join(v for vs in d.values() for v in vs)


def test_deployed_env_is_what_the_unit_reads():
    body = (PI / "deploy.sh").read_text()
    assert "BIPED_DESCRIPTION_COMMIT=%s" in body and "$share/deployed.env" in body
    assert "share=$prefix/share/biped" in body


def test_halt_units_watch_bipedds_runtime_directory():
    d = directives("biped-halt.path")
    assert d["PathExists"] == ["/run/bipedd/halt-request"] and d["Unit"] == ["biped-halt.service"]
    assert "MakeDirectory" not in d
    assert d["WantedBy"] == ["multi-user.target"]
    # the file bipedd writes: RuntimeDirectory=bipedd and kHaltRequestName
    assert 'kHaltRequestName = "halt-request"' in (PI / "bipedd/src/instance_lock.hpp").read_text()
    # the reasoning is in the path unit's comment
    assert "RuntimeDirectoryPreserve" in unit("biped-halt.path") and "tmpfs" in unit("biped-halt.path")
    s = directives("biped-halt.service")
    assert s["Type"] == ["oneshot"]
    (start,) = s["ExecStart"]
    assert start.startswith("/bin/sh -c ") and "systemctl --no-block poweroff" in start
    assert "/run/bipedd/halt-request" in start
    assert "%" not in start                              # no systemd specifier by accident


def test_halt_service_command_runs_as_written(tmp_path):
    """The shell line of biped-halt.service, as systemd hands it to /bin/sh ($$ is $), with systemctl stubbed."""
    (start,) = directives("biped-halt.service")["ExecStart"]
    line = start[len("/bin/sh -c '"):-1].replace("$$", "$").replace("/run/bipedd/halt-request", str(tmp_path / "req"))
    (tmp_path / "bin").mkdir()
    make_exec(tmp_path / "bin/systemctl", f'echo "systemctl $*" > {tmp_path / "called"}\n')
    (tmp_path / "req").write_text("battery guard LANDING (level 2) for 5000 ms, pack 10.512 V, t\n\x07")
    env = clean_env(PATH=f"{tmp_path / 'bin'}:{os.environ['PATH']}")
    r = subprocess.run(["sh", "-c", line], env=env, capture_output=True, text=True)
    assert r.returncode == 0
    assert r.stdout == ("bipedd asked for a halt: battery guard LANDING (level 2) for 5000 ms, pack 10.512 V, t; "
                        "powering off\n")
    assert (tmp_path / "called").read_text() == "systemctl --no-block poweroff\n"
    (tmp_path / "req").unlink()
    r = subprocess.run(["sh", "-c", line], env=env, capture_output=True, text=True)
    assert "the request was already gone" in r.stdout


def test_shipped_conf_sets_nothing_and_says_what_board_host_means():
    body = (PI / "biped.conf").read_text()
    active = [ln for ln in body.splitlines() if ln.split("#", 1)[0].strip()]
    assert active == [], active
    for key in ("board_host", "board_port", "pi_halt"):
        assert re.search(rf"^# {key} =", body, re.M), key
    assert "ONLY COMMANDER" in body and "TETHER'S `run`" in body and "SENDS NOTHING" in body
    assert "bipedd is the only commander" in body


# ---------------------------------------------------------------------------- pi/deploy.sh

def test_fresh_install(pi):
    pi.build()
    r = pi.deploy()
    assert r.returncode == 0, text(r)
    b = pi.bin()
    assert b.read_bytes() == (pi.inbox / "bipedd").read_bytes() and stat.S_IMODE(b.stat().st_mode) == 0o755
    for u in UNITS:
        assert (pi.units / u).read_bytes() == (PI / u).read_bytes()
    assert pi.conf.read_bytes() == (PI / "biped.conf").read_bytes()
    assert (pi.prefix / "share/biped/deployed.env").read_text() == "BIPED_DESCRIPTION_COMMIT=0123456\n"
    assert (pi.prefix / "share/biped/manifest").read_bytes() == (pi.inbox / "manifest").read_bytes()
    assert not (pi.prefix / "bin/bipedd.prev").exists()
    assert not list((pi.prefix / "bin").glob(".bipedd*"))
    calls = pi.call_log()
    for c in ("sudo systemctl daemon-reload", "sudo systemctl enable --quiet biped-halt.path",
              "sudo systemctl enable --quiet bipedd", "sudo systemctl restart bipedd",
              "sudo journalctl -u bipedd"):
        assert any(x.startswith(c) for x in calls), (c, calls)
    # the path unit is enabled and started before bipedd is started
    assert calls.index("sudo systemctl restart biped-halt.path") < calls.index("sudo systemctl restart bipedd")
    out = r.stdout
    assert "bipedd is running; its first lines:" in out and "  | bipedd: version" in out
    assert "board: none" in out and "pi_halt on" in out


def test_second_run_changes_nothing_and_calls_no_sudo(pi):
    pi.build()
    assert pi.deploy().returncode == 0
    before = pi.snap()
    pi.clear_calls()
    r = pi.deploy()
    assert r.returncode == 0, text(r)
    assert pi.sudo_calls() == []
    assert pi.snap() == before
    assert "bipedd unchanged, left running" in r.stdout


def test_check_changes_nothing(pi):
    pi.build()
    before = pi.snap()
    r = pi.deploy("--check")
    assert r.returncode == 1, text(r)
    assert "would install" in r.stdout and "nothing was changed" in r.stdout
    assert pi.snap() == before
    pi.assert_readonly()
    assert pi.deploy().returncode == 0
    pi.clear_calls()
    before = pi.snap()
    r = pi.deploy("--check")
    assert r.returncode == 0, text(r)
    assert "nothing to do" in r.stdout
    assert pi.snap() == before
    pi.assert_readonly()


def test_an_existing_conf_is_never_touched(pi):
    pi.conf.parent.mkdir(parents=True, exist_ok=True)
    mine = "board_host = 192.168.2.90\npi_halt = off\n"
    pi.conf.write_text(mine)
    pi.conf.chmod(0o600)
    pi.build()
    r = pi.deploy()
    assert r.returncode == 0, text(r)
    assert pi.conf.read_text() == mine and stat.S_IMODE(pi.conf.stat().st_mode) == 0o600
    assert not [c for c in pi.sudo_calls() if str(pi.conf) in c]
    assert "board: 192.168.2.90" in r.stdout and "pi_halt off" in r.stdout
    # nor by a later deploy of a new build, nor by --check
    pi.build(version="v1-test-2-g1111111", tag="b")
    assert pi.deploy("--check").returncode == 1
    assert pi.deploy().returncode == 0
    assert pi.conf.read_text() == mine


@pytest.mark.parametrize("kw,msg", [(dict(dirty=1), "dirty tree"), (dict(rc_dirty=1), "dirty tree"),
                                    (dict(note="NOT DEPLOYABLE: test"), "the manifest says: NOT DEPLOYABLE")])
def test_dirty_or_noted_builds_are_refused(pi, kw, msg):
    pi.build(**kw)
    before = pi.snap()
    r = pi.deploy()
    assert r.returncode == 1 and msg in r.stderr, text(r)
    assert pi.snap() == before and pi.sudo_calls() == []


def test_a_dirty_build_deploys_only_with_allow_dirty(pi):
    pi.build(dirty=1)
    assert pi.deploy().returncode == 1
    r = pi.deploy(ALLOW_DIRTY="1")
    assert r.returncode == 0, text(r)
    assert (pi.prefix / "share/biped/deployed.env").read_text() == "BIPED_DESCRIPTION_COMMIT=0123456-dirty\n"
    assert pi.deploy(ALLOW_DIRTY="yes").returncode == 64


def test_a_program_that_is_not_the_manifests_is_refused(pi):
    b = pi.build()
    b.write_text(b.read_text() + "# tampered\n")
    before = pi.snap()
    r = pi.deploy()
    assert r.returncode == 1 and "not the manifest's" in r.stderr
    assert pi.snap() == before and pi.sudo_calls() == []


def test_a_program_whose_version_is_not_the_manifests_is_refused(pi):
    b = pi.build()
    make_exec(b, "echo 'bipedd v0-other (link v2)'\n")
    # the manifest is rewritten to name these bytes, but their --version is another build's
    e = clean_env(BIPED_COMMIT=COMMIT, RC_COMMIT=RC_COMMIT, BIPEDD_VERSION="v1-test-1-g0123456")
    subprocess.run(["sh", str(CROSS / "manifest.sh"), str(pi.inbox), "bipedd"], env=e, check=True,
                   capture_output=True)
    r = pi.deploy()
    assert r.returncode == 1 and "--version says 'bipedd v0-other (link v2)'" in r.stderr, text(r)
    assert pi.sudo_calls() == []


def test_no_robot_account_is_refused(pi):
    pi.build()
    r = pi.deploy(STUB_NO_ROBOT="1")
    assert r.returncode == 1 and "no robot account" in r.stderr and pi.sudo_calls() == []


def test_no_manifest_is_refused(pi):
    pi.build()
    (pi.inbox / "manifest").unlink()
    r = pi.deploy()
    assert r.returncode == 1 and "no manifest" in r.stderr and pi.sudo_calls() == []


def test_a_libzenohc_that_is_not_the_pinned_one_is_refused(pi):
    pi.build()
    pi.zlib.write_bytes(b"another library\n")
    r = pi.deploy()
    assert r.returncode == 1 and "is not the pinned libzenohc" in r.stderr and "make pi-setup" in r.stderr
    assert pi.sudo_calls() == []


@pytest.mark.parametrize("env,msg", [(dict(STUB_LDD_MISSING="1"), "needs a library this Pi lacks"),
                                     (dict(STUB_LDD_ZLIB="/usr/local/lib/libzenohc.so"),
                                      "resolves libzenohc.so to /usr/local/lib/libzenohc.so")])
def test_ldd_refusals_install_nothing(pi, env, msg):
    pi.build()
    before = pi.snap()
    r = pi.deploy(**env)
    assert r.returncode == 1 and msg in r.stderr, text(r)
    assert "nothing installed" in r.stderr
    assert pi.snap() == before and pi.sudo_calls() == []


def test_ldd_through_a_directory_symlink_to_the_pinned_file_is_accepted(pi):
    (pi.root / "lib").symlink_to(pi.root / "usr/lib")        # merged /usr: /lib -> usr/lib
    pi.build()
    r = pi.deploy(STUB_LDD_ZLIB=str(pi.root / "lib/libzenohc.so"))
    assert r.returncode == 0, text(r)
    assert "which is " + str(pi.zlib) in r.stdout


def test_ldd_runs_without_the_callers_library_path(pi):
    pi.build()
    r = pi.deploy(LD_LIBRARY_PATH="/nonexistent/lib")
    assert r.returncode == 0, text(r)
    assert not [c for c in pi.call_log() if "ldd saw" in c]
    assert [c for c in pi.call_log() if c.startswith("ldd ")]


def test_the_installed_program_is_checked_with_ldd_before_any_start(pi):
    """ldd of /usr/local/bin/bipedd itself must resolve libzenohc to the pinned file before the service
    starts; when it does not, the previous binary is put back and nothing is started."""
    pi.build()
    assert pi.deploy().returncode == 0
    old = pi.bin().read_bytes()
    pi.build(version="v1-test-2-g1111111", tag="b")
    pi.clear_calls()
    r = pi.deploy(STUB_LDD_OTHER_FOR=str(pi.bin()))
    assert r.returncode == 1 and "bipedd was not started" in r.stderr, text(r)
    assert pi.bin().read_bytes() == old
    assert not [c for c in pi.call_log() if re.match(r"sudo systemctl (re)?start bipedd", c)]


def test_first_install_whose_ldd_fails_after_install_is_not_started(pi):
    pi.build()
    r = pi.deploy(STUB_LDD_OTHER_FOR=str(Path(pi.prefix) / "bin/bipedd"))
    assert r.returncode == 1 and "bipedd was not started" in r.stderr
    assert not [c for c in pi.call_log() if re.match(r"sudo systemctl (re)?start bipedd", c)]


def test_an_upgrade_keeps_one_previous_binary(pi):
    pi.build()
    assert pi.deploy().returncode == 0
    first = pi.bin().read_bytes()
    pi.build(version="v1-test-2-g1111111", tag="b")
    r = pi.deploy()
    assert r.returncode == 0, text(r)
    assert (pi.prefix / "bin/bipedd.prev").read_bytes() == first
    second = pi.bin().read_bytes()
    pi.build(version="v1-test-3-g2222222", tag="c")
    assert pi.deploy().returncode == 0
    assert (pi.prefix / "bin/bipedd.prev").read_bytes() == second    # one previous binary, the last one
    # the program is put in place by a rename of a file beside it
    calls = pi.sudo_calls()
    assert any(re.match(rf"sudo mv -f {re.escape(str(pi.prefix))}/bin/\.bipedd\.new {re.escape(str(pi.bin()))}$", c)
               for c in calls), calls


def test_a_failed_start_puts_the_previous_binary_back(pi):
    pi.build()
    assert pi.deploy().returncode == 0
    old_bin = pi.bin().read_bytes()
    old_env = (pi.prefix / "share/biped/deployed.env").read_text()
    old_man = (pi.prefix / "share/biped/manifest").read_bytes()
    bad = pi.build(version="v1-test-2-g1111111", tag="bad", commit="1" * 40)
    pi.clear_calls()
    r = pi.deploy(STUB_BAD_SHA=sha(bad.read_bytes()))
    assert r.returncode == 1, text(r)
    assert "did not stay running" in r.stderr and "put the previous bipedd back" in r.stdout
    assert "the previous bipedd runs again" in r.stdout
    assert pi.bin().read_bytes() == old_bin
    assert (pi.prefix / "share/biped/deployed.env").read_text() == old_env
    assert (pi.prefix / "share/biped/manifest").read_bytes() == old_man      # the record still says the old build
    assert [c for c in pi.call_log() if c == "sudo systemctl restart bipedd"] == ["sudo systemctl restart bipedd"] * 2
    assert (pi.state / "active/bipedd").exists()


def test_a_failed_first_start_says_there_is_nothing_to_put_back(pi):
    b = pi.build()
    r = pi.deploy(STUB_BAD_SHA=sha(b.read_bytes()))
    assert r.returncode == 1 and "no previous bipedd to put back" in r.stderr, text(r)
    assert not (pi.prefix / "share/biped/manifest").exists()


@pytest.mark.parametrize("args", [("--bogus",), ("--check", "--check"), ("x",)])
def test_bad_arguments_are_64(pi, args):
    pi.build()
    before = pi.snap()
    r = pi.deploy(*args)
    assert r.returncode == 64 and "usage" in r.stderr
    assert pi.snap() == before and pi.sudo_calls() == []


# ---------------------------------------------------------------------------- pi/deployed.sh

def test_deployed_after_a_deploy_is_this_checkouts_build(pi):
    pi.build()
    assert pi.deploy().returncode == 0
    pi.clear_calls()
    r = pi.deployed()
    assert r.returncode == 0, text(r)
    out = r.stdout
    assert out.splitlines()[-1] == "deployed: the Pi runs this checkout's build (0123456)"
    assert "manifest: biped 0123456 (clean), robo-control fedcba9 (clean), bipedd v1-test-1-g0123456" in out
    assert "is the manifest's file" in out and "version: bipedd v1-test-1-g0123456 (link v2)" in out
    assert "unit: bipedd.service is this checkout's" in out and "halt: biped-halt.path active, enabled" in out
    assert "no board address" in out and "the pinned file" in out
    assert pi.sudo_calls() == []
    pi.assert_readonly()


@pytest.mark.parametrize("change,reason", [
    (lambda p: p.deployed(want="f" * 40), "the Pi runs 0123456, this checkout is fffffff"),
    (lambda p: p.deployed(dirty="1"), "this checkout has uncommitted changes"),
    (lambda p: (p.bin().write_text("other\n"), p.deployed())[1], "the installed bipedd is not the manifest's"),
    (lambda p: ((p.state / "active/bipedd").unlink(), p.deployed())[1], "bipedd is inactive active"),
    (lambda p: ((p.state / "active/biped-halt.path").unlink(), p.deployed())[1], "biped-halt.path is not active"),
    (lambda p: ((p.units / "bipedd.service").write_text("[Unit]\n"), p.deployed())[1],
     "bipedd.service differs from this checkout's"),
    (lambda p: ((p.state / "since").write_text("2000-01-01 00:00:00\n"), p.deployed())[1],
     "bipedd runs an older program (restart pending)"),
    (lambda p: (p.zlib.write_bytes(b"x"), p.deployed())[1], "is not the pinned libzenohc"),
])
def test_deployed_says_why_not(pi, change, reason):
    pi.build()
    assert pi.deploy().returncode == 0
    r = change(pi)
    assert r.returncode == 1, text(r)
    last = r.stdout.splitlines()[-1]
    assert last.startswith("deployed: NOT this checkout's build:") and reason in last, last


def test_deployed_with_nothing_deployed(pi):
    r = pi.deployed()
    assert r.returncode == 1
    assert "manifest: none" in r.stdout and "no deployed manifest" in r.stdout.splitlines()[-1]


def test_deployed_reports_the_board_address(pi):
    pi.conf.parent.mkdir(parents=True, exist_ok=True)
    pi.conf.write_text("board_host = 192.168.2.90  # the robot\n")
    pi.build()
    assert pi.deploy().returncode == 0
    r = pi.deployed()
    assert r.returncode == 0, text(r)
    assert "board_host = 192.168.2.90: bipedd is that board's only commander" in r.stdout


def run_make(*args, **env):
    """make as a fresh top-level run (tests/test_pi_setup.py's helper): the gate runs pytest under make."""
    return subprocess.run(["make", "--no-print-directory", *args], cwd=ROOT, env=clean_env(**env), capture_output=True,
                          text=True, timeout=120)


@pytest.mark.skipif(shutil.which("make") is None, reason="make is not installed")
def test_make_deployed_pipes_the_report_with_this_checkouts_facts(pi):
    """make pi-deployed over a stand-in ssh that runs the remote command here: this checkout's HEAD, dirty
    flag, unit hashes and the library pin reach pi/deployed.sh."""
    head = git(ROOT, "rev-parse", "HEAD")
    pi.build(commit=head)
    # the Pi's library is the real pin's size and hash in this test, so the repo's pin matches
    assert pi.deploy().returncode == 0
    fake = pi.tmp / "fakessh"
    make_exec(fake, 'echo "fakessh $*" >> "$CALLS"\nshift\nexec sh -c "$1"\n')
    r = run_make("-s", "-f", "mk/pi.mk", "pi-deployed",f"PI_SSH={fake}", "PI_HOST=pi.invalid", **pi.env)
    out = r.stdout
    assert f"manifest: biped {head[:7]}" in out, text(r)
    for u in UNITS:
        assert f"unit: {u} is this checkout's" in out
    dirty = git(ROOT, "status", "--porcelain", "--untracked-files=no") != ""
    if dirty:
        assert r.returncode != 0 and "uncommitted changes" in out.splitlines()[-1]
    # the libzenohc pin make sends is the repo's (not the test's), so the stand-in library is reported
    # as not pinned, and the verdict is NOT; everything else is this checkout's
    assert "which is NOT the pinned file" in out
    assert [c for c in pi.call_log() if c.startswith("fakessh pi.invalid WANT_COMMIT=" + head)]


@pytest.mark.skipif(shutil.which("make") is None, reason="make is not installed")
def test_the_pi_targets_override_no_other_target():
    """`make deploy` stays the policy's (mk/firmware.mk); the Pi's are pi-deploy and pi-deployed."""
    r = run_make("-n", "help")
    assert r.returncode == 0, text(r)
    assert "overriding recipe" not in r.stderr, r.stderr
    r = run_make("help")
    assert "make pi-deploy " in r.stdout and "make pi-deployed " in r.stdout and "make cross-gate " in r.stdout


@pytest.mark.skipif(shutil.which("make") is None, reason="make is not installed")
@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the cross-build runs on the lab server: Linux-only")
def test_make_pi_deploy_dry_run_runs_nothing(tmp_path):
    stub = tmp_path / "bin"
    stub.mkdir()
    calls = tmp_path / "calls"
    for name in ("docker", "ssh", "rsync"):
        make_exec(stub / name, f'echo "{name} $*" >> {calls}\n')
    r = run_make("-s", "pi-deploy-dry-run","PI_HOST=claw@pi.invalid", "PI_SSH=ssh -i key -o BatchMode=yes",
                 "CROSS_OUT=build/pi-dry-test", PATH=f"{stub}:{os.environ['PATH']}", STUB_IMAGE_ID="",
                 CROSS_DL=str(tmp_path / "nozips"))
    # the zips are checked even in a dry run: without them it stops before anything
    assert not calls.exists() or "run" not in calls.read_text()
    assert r.returncode != 0 and "make cross-fetch" in r.stderr, text(r)


# ---------------------------------------------------------------------------- pi/deploy-send.sh

class Sender:
    """pi/deploy-send.sh with a stand-in cross build (DEPLOY_CROSS) and recording ssh and rsync."""

    def __init__(self, tmp):
        self.tmp = tmp
        self.stub = tmp / "bin"
        self.stub.mkdir()
        self.calls = tmp / "calls.log"
        self.out = tmp / "out"
        for name in ("ssh", "rsync"):
            make_exec(self.stub / name, STUBS[name])
        self.cross = tmp / "cross"
        make_exec(self.cross, f'''echo "cross $* CROSS_OUT=$CROSS_OUT CROSS_DRY_RUN=$CROSS_DRY_RUN" >> "$CALLS"
[ -z "${{STUB_CROSS_FAIL:-}}" ] || exit 1
[ "$CROSS_DRY_RUN" = 1 ] && exit 0
mkdir -p "$CROSS_OUT"
printf 'bipedd stand-in\\n' > "$CROSS_OUT/bipedd"
BIPED_COMMIT={COMMIT} RC_COMMIT={RC_COMMIT} BIPED_DIRTY=${{STUB_DIRTY:-0}} RC_DIRTY=${{STUB_RC_DIRTY:-0}} \\
BIPEDD_VERSION=v1 CROSS_NOTE="${{STUB_NOTE:-}}" sh {CROSS / "manifest.sh"} "$CROSS_OUT" bipedd >/dev/null
''')
        self.env = clean_env(PATH=f"{self.stub}:{os.environ['PATH']}", CALLS=str(self.calls),
                        PI_HOST="claw@pi.invalid", PI_DIR="biped", DEPLOY_OUT=str(self.out),
                        DEPLOY_CROSS=f"sh {self.cross}")
        for k in ("ALLOW_DIRTY", "PI_SSH", "DEPLOY_DRY_RUN"):
            self.env.pop(k, None)

    def run(self, **env):
        self.calls.write_text("")
        e = dict(self.env)
        e.update(env)
        return subprocess.run(["sh", str(PI / "deploy-send.sh")], env=e, capture_output=True, text=True, timeout=60)

    def log(self):
        return [ln for ln in self.calls.read_text().splitlines() if ln]


def test_send_order_program_then_manifest_then_install(tmp_path):
    s = Sender(tmp_path)
    r = s.run(PI_SSH="ssh -i /k/biped_ed25519 -o IdentitiesOnly=yes -o BatchMode=yes")
    assert r.returncode == 0, text(r)
    log = s.log()
    assert log[0].startswith("cross build CROSS_OUT=" + str(s.out) + " CROSS_DRY_RUN=0")
    sent = [c for c in log if not c.startswith("cross ")]
    ssh = "ssh -i /k/biped_ed25519 -o IdentitiesOnly=yes -o BatchMode=yes"
    assert sent == [
        f"{ssh} claw@pi.invalid mkdir -p 'biped/pi' 'biped/deploy-in'",
        f"rsync -rlpc --delete --exclude __pycache__ -e {ssh} pi/ claw@pi.invalid:biped/pi/",
        f"rsync -pc -e {ssh} {s.out}/bipedd claw@pi.invalid:biped/deploy-in/bipedd",
        f"rsync -pc -e {ssh} {s.out}/manifest claw@pi.invalid:biped/deploy-in/manifest",
        f"{ssh} claw@pi.invalid ALLOW_DIRTY=0 sh 'biped/pi/deploy.sh'",
    ], sent


@pytest.mark.parametrize("env,msg", [(dict(STUB_DIRTY="1"), "dirty tree"), (dict(STUB_RC_DIRTY="1"), "dirty tree"),
                                     (dict(STUB_NOTE="NOT DEPLOYABLE: x"), "the manifest says"),
                                     (dict(STUB_CROSS_FAIL="1"), "")])
def test_send_refuses_before_sending_anything(tmp_path, env, msg):
    s = Sender(tmp_path)
    r = s.run(**env)
    assert r.returncode != 0 and msg in r.stderr, text(r)
    assert [c for c in s.log() if not c.startswith("cross ")] == []


def test_send_a_dirty_build_with_allow_dirty(tmp_path):
    s = Sender(tmp_path)
    r = s.run(STUB_DIRTY="1", ALLOW_DIRTY="1")
    assert r.returncode == 0, text(r)
    assert s.log()[-1] == "ssh claw@pi.invalid ALLOW_DIRTY=1 sh 'biped/pi/deploy.sh'"


def test_send_dry_run_prints_and_sends_nothing(tmp_path):
    s = Sender(tmp_path)
    r = s.run(DEPLOY_DRY_RUN="1")
    assert r.returncode == 0, text(r)
    assert [c for c in s.log() if not c.startswith("cross ")] == []
    assert "CROSS_DRY_RUN=1" in s.log()[0]
    assert "+ rsync -pc -e ssh" in r.stdout and "+ ssh claw@pi.invalid ALLOW_DIRTY=0 sh" in r.stdout


# ---------------------------------------------------------------------------- pi/cross/cross.sh

PIN = "sha256:003da587e15502f6c5a24e3c9677b4dde343511c748d84052a5c1324dd3ff0dd"


class Cross:
    """A scratch checkout holding pi/cross (the scripts and the real image pin, test zip pins), the command
    envelope, a scratch robo-control checkout, a zip cache and a stand-in docker."""

    def __init__(self, tmp):
        self.repo = tmp / "repo"
        (self.repo / "pi/cross").mkdir(parents=True)
        for f in ("cross.sh", "image.pin"):
            shutil.copy(CROSS / f, self.repo / "pi/cross" / f)
        env_h = self.repo / "build/policy/deployed/linkproto/cmd_envelope.h"
        env_h.parent.mkdir(parents=True)
        env_h.write_text("// envelope\n")
        (self.repo / ".gitignore").write_text("build/\n")
        git(tmp, "init", "-q", str(self.repo))
        git(self.repo, "add", "-A")
        git(self.repo, "commit", "-q", "-m", "init")
        self.rc = tmp / "robo-control"
        for f in ("core/CMakeLists.txt", "schemas/robo_v1.proto"):
            (self.rc / f).parent.mkdir(parents=True, exist_ok=True)
            (self.rc / f).write_text("x\n")
        git(tmp, "init", "-q", str(self.rc))
        git(self.rc, "add", "-A")
        git(self.rc, "commit", "-q", "-m", "init")
        self.dl = tmp / "dl"
        self.dl.mkdir()
        zips = {"libzenohc-test.zip": b"zip one\n", "zenohcpp-test.zip": b"zip two\n"}
        for name, b in zips.items():
            (self.dl / name).write_bytes(b)
        self.pins = tmp / "zenoh.pins"
        self.pins.write_text("# test\n" + "".join(f"{sha(b)}  {n}  https://example.invalid/{n}\n" for n, b in zips.items()))
        self.stub = tmp / "bin"
        self.stub.mkdir()
        make_exec(self.stub / "docker", STUBS["docker"])
        self.calls = tmp / "calls.log"
        self.out = tmp / "out"
        self.env = clean_env(PATH=f"{self.stub}:{os.environ['PATH']}", CALLS=str(self.calls),
                        CROSS_DL=str(self.dl), CROSS_ZENOH_PINS=str(self.pins), ROBO_CONTROL_DIR=str(self.rc),
                        CROSS_OUT=str(self.out), CROSS_WORK=str(tmp / "work"), STUB_IMAGE_ID=PIN, JOBS="4")
        for k in ("CROSS_DRY_RUN", "DOCKER", "CROSS_IMAGE_PIN"):
            self.env.pop(k, None)

    def run(self, *args, **env):
        self.calls.write_text("")
        e = dict(self.env)
        for k, v in env.items():
            if v is None:
                e.pop(k, None)
            else:
                e[k] = v
        return subprocess.run(["sh", str(self.repo / "pi/cross/cross.sh"), *args], env=e, capture_output=True,
                              text=True, timeout=60)

    def log(self):
        return [ln for ln in self.calls.read_text().splitlines() if ln]

    def docker_runs(self):
        return [c for c in self.log() if c.startswith("docker run")]


@pytest.fixture
def cross(tmp_path):
    return Cross(tmp_path)


def test_image_pin_is_the_rovers_reviewed_image():
    rover = Path(os.environ.get("ROVER_DIR", ROOT.parent / "rover-bot")) / "pi/cross/image.pin"
    ours = [ln.split() for ln in (CROSS / "image.pin").read_text().splitlines() if ln.startswith("image ")]
    assert ours == [["image", PIN, "rover-cross:aae71cc0e895"]]
    if rover.exists():
        theirs = [ln.split() for ln in rover.read_text().splitlines() if ln.startswith("image ")]
        assert theirs[0][1] == PIN


def test_zip_pins_are_the_rovers_and_bind_the_pis_deb():
    pins = [ln.split() for ln in (CROSS / "zenoh.pins").read_text().splitlines() if ln and not ln.startswith("#")]
    assert [(p[0], p[1]) for p in pins] == [
        ("52ff50ed232d95d7cdd6fef7732e10ba1a3e2a976c56ac97efb52aa3cee95dad",
         "libzenohc-1.10.2-aarch64-unknown-linux-gnu-debian.zip"),
        ("82364dfabadee3c12cbabd2d61a59a2a30fed1f07d22c4888ba78ef4ec10f622", "zenohcpp-1.10.2-debian.zip")]
    # the Pi's .deb pin names the same release zip
    assert "52ff50ed232d95d7cdd6fef7732e10ba1a3e2a976c56ac97efb52aa3cee95dad" in (PI / "zenoh-lib.pins").read_text()


def test_build_runs_the_pinned_image_with_no_network(cross):
    r = cross.run("build")
    assert r.returncode == 0, text(r)
    (run,) = cross.docker_runs()
    args = run.split()
    assert args[-3:] == [PIN, "sh", "/src/pi/cross/inside-build.sh"]
    assert "--network none" in run and "--read-only" in run and "--cap-drop ALL" in run
    assert "--security-opt no-new-privileges" in run and f"--user {os.getuid()}:{os.getgid()}" in run
    for mount in (f"{cross.repo}:/src:ro", f"{cross.rc}/core:/rc/core:ro", f"{cross.rc}/schemas:/rc/schemas:ro",
                  f"{cross.dl}:/dl:ro", f"{cross.out}:/out"):
        assert f"-v {mount} " in run, mount
    head = git(cross.repo, "rev-parse", "HEAD")
    for e in (f"BIPED_COMMIT={head}", "BIPED_DIRTY=0", "RC_DIRTY=0", "JOBS=4",
              f"BIPEDD_VERSION={git(cross.repo, 'describe', '--always', '--dirty')}"):
        assert f"-e {e} " in run, e
    assert not [c for c in cross.log() if re.match(r"docker (build|pull|buildx|image (pull|build))", c)]


def test_build_records_both_dirty_trees(cross):
    (cross.repo / "pi/cross/image.pin").write_text((cross.repo / "pi/cross/image.pin").read_text() + "\n")
    (cross.rc / "core/new.h").write_text("untracked\n")
    r = cross.run("build")
    assert r.returncode == 0, text(r)
    (run,) = cross.docker_runs()
    assert "-e BIPED_DIRTY=1 " in run and "-e RC_DIRTY=1 " in run and "-dirty " in run


def test_an_untracked_file_does_not_make_this_checkout_dirty(cross):
    (cross.repo / "scratch.txt").write_text("notes\n")
    assert cross.run("biped-dirty").stdout.strip() == "0"
    (cross.repo / "pi/cross/cross.sh").write_text((cross.repo / "pi/cross/cross.sh").read_text() + "\n")
    assert cross.run("biped-dirty").stdout.strip() == "1"


@pytest.fixture
def other_repo(tmp_path):
    """ANOTHER scratch repo, dirty, with a commit and a tag of its own: what a hostile GIT_DIR names."""
    o = tmp_path / "other"
    o.mkdir()
    git(tmp_path, "init", "-q", str(o))
    (o / "f.txt").write_text("other\n")
    git(o, "add", "-A")
    git(o, "commit", "-q", "-m", "other")
    git(o, "tag", "other-tag")
    (o / "f.txt").write_text("other, changed\n")
    return o


def hostile(o):
    """The git environment a pre-push hook gives its children, naming the other repo."""
    gd = str(o / ".git")
    return dict(GIT_DIR=gd, GIT_WORK_TREE=str(o), GIT_INDEX_FILE=gd + "/index", GIT_PREFIX="",
                GIT_COMMON_DIR=gd)


def test_a_hostile_git_environment_does_not_change_what_cross_describes(cross, other_repo):
    """With GIT_DIR (and its kind) naming another repo, the commit, the dirty flags and the version are
    still this scratch checkout's and its robo-control's: what is mounted into the container."""
    clean = cross.run("sources")
    assert clean.returncode == 0, text(clean)
    r = cross.run("sources", **hostile(other_repo))
    assert r.returncode == 0, text(r)
    assert r.stdout == clean.stdout
    facts = dict(ln.split("=", 1) for ln in r.stdout.splitlines())
    assert facts["biped_commit"] == git(cross.repo, "rev-parse", "HEAD")
    assert facts["robo_control_commit"] == git(cross.rc, "rev-parse", "HEAD")
    assert facts["biped_dirty"] == "0" and facts["robo_control_dirty"] == "0"
    assert "other-tag" not in facts["bipedd_version"]
    for cmd, want in (("biped-dirty", "0"), ("biped-commit", facts["biped_commit"])):
        assert cross.run(cmd, **hostile(other_repo)).stdout.strip() == want
    # and the build passes this checkout's facts to the container
    b = cross.run("build", **hostile(other_repo))
    assert b.returncode == 0, text(b)
    (run,) = cross.docker_runs()
    assert f"-e BIPED_COMMIT={facts['biped_commit']} " in run and "-e BIPED_DIRTY=0 " in run
    assert f"-e RC_COMMIT={facts['robo_control_commit']} " in run
    # the other repo was only named, never written
    assert git(other_repo, "status", "--porcelain") == "M f.txt"


def test_a_checkout_in_a_worktree_is_described_as_itself(cross, tmp_path):
    """This repo is often a git worktree (a .git file): cross.sh describes the worktree's HEAD."""
    wt = tmp_path / "wt"
    git(cross.repo, "worktree", "add", "-q", "-b", "wt", str(wt))
    (wt / "pi/cross/image.pin").write_text((wt / "pi/cross/image.pin").read_text() + "\n")
    git(wt, "commit", "-q", "-am", "in the worktree")
    r = subprocess.run(["sh", str(wt / "pi/cross/cross.sh"), "sources"], env=cross.env, capture_output=True,
                       text=True, timeout=60)
    assert r.returncode == 0, text(r)
    facts = dict(ln.split("=", 1) for ln in r.stdout.splitlines())
    assert facts["biped_commit"] == git(wt, "rev-parse", "HEAD") != git(cross.repo, "rev-parse", "HEAD")
    assert facts["biped_dirty"] == "0"


def test_a_checkout_that_is_not_its_own_repo_is_refused(cross):
    """cross.sh copied into a plain directory inside another repo must not describe that repo."""
    inner = cross.repo / "sub"
    (inner / "pi/cross").mkdir(parents=True)
    for f in ("cross.sh", "image.pin"):
        shutil.copy(cross.repo / "pi/cross" / f, inner / "pi/cross" / f)
    r = subprocess.run(["sh", str(inner / "pi/cross/cross.sh"), "sources"], env=cross.env, capture_output=True,
                       text=True, timeout=60)
    assert r.returncode == 1 and "is not the top of a git checkout" in r.stderr, text(r)


def test_any_other_image_is_refused(cross):
    r = cross.run("build", STUB_IMAGE_ID="sha256:" + "e" * 64)
    assert r.returncode == 1 and "not the pinned one: refused" in r.stderr, text(r)
    assert cross.docker_runs() == []


@pytest.mark.parametrize("cmd", ["build", "verify"])
def test_a_missing_image_names_the_rover_repo_and_nothing_is_built(cross, cmd):
    r = cross.run(cmd, STUB_IMAGE_ID="")
    assert r.returncode == 1, text(r)
    assert "rover-bot: make cross-image" in r.stderr and "never builds or pulls" in r.stderr
    assert [c for c in cross.log() if not c.startswith("docker image inspect")] == []


def test_a_zip_with_another_hash_is_refused(cross):
    (cross.dl / "zenohcpp-test.zip").write_bytes(b"not the pinned zip\n")
    r = cross.run("build")
    assert r.returncode == 1 and "not the pinned" in r.stderr and "refused" in r.stderr, text(r)
    assert cross.docker_runs() == []


def test_a_missing_zip_names_the_rover_repos_fetch(cross):
    (cross.dl / "libzenohc-test.zip").unlink()
    r = cross.run("build")
    assert r.returncode == 1 and "rover-bot: make cross-fetch" in r.stderr and "never downloads" in r.stderr
    assert cross.docker_runs() == []


def test_the_zips_are_checked_even_in_a_dry_run(cross):
    (cross.dl / "libzenohc-test.zip").unlink()
    assert cross.run("build", CROSS_DRY_RUN="1").returncode == 1
    (cross.dl / "libzenohc-test.zip").write_bytes(b"zip one\n")
    r = cross.run("build", CROSS_DRY_RUN="1")
    assert r.returncode == 0, text(r)
    assert "+ docker run --rm --network none" in r.stdout and cross.log() == []


def test_jobs_above_8_are_refused(cross):
    r = cross.run("build", JOBS="12")
    assert r.returncode == 1 and "JOBS must be 1 to 8" in r.stderr and cross.docker_runs() == []


def test_no_envelope_is_refused(cross):
    (cross.repo / "build/policy/deployed/linkproto/cmd_envelope.h").unlink()
    r = cross.run("build")
    assert r.returncode == 1 and "make envelope" in r.stderr and cross.docker_runs() == []


def test_a_symlink_left_in_the_output_is_refused(cross):
    cross.out.mkdir()
    (cross.out / "evil").symlink_to("/etc/passwd")
    r = cross.run("build")
    assert r.returncode == 1 and "symlink" in r.stderr


@pytest.mark.parametrize("env", [dict(STUB_IMAGE_ID=""), dict(DOCKER="/nonexistent/docker")])
def test_gate_without_the_image_skips_and_passes(cross, env):
    r = cross.run("gate", **env)
    assert r.returncode == 0, text(r)
    assert r.stdout.startswith("cross-gate: skipped: no cross image (003da587e155, rover-cross:aae71cc0e895)")
    assert cross.docker_runs() == []


def test_gate_with_the_image_builds(cross):
    r = cross.run("gate")
    assert r.returncode == 0, text(r)
    assert len(cross.docker_runs()) == 1 and "check-binaries.sh passed" in r.stdout


def test_a_bad_image_pin_is_refused(cross):
    (cross.repo / "pi/cross/image.pin").write_text("image rover-cross:latest\n")
    r = cross.run("build")
    assert r.returncode == 1 and "no image line with a sha256: ID" in r.stderr


# ---------------------------------------------------------------------------- the files inside the image

def test_inside_build_checks_the_link_line_and_the_binary():
    body = (CROSS / "inside-build.sh").read_text()
    assert "--network none" in body or "other than lo" in body
    assert 'sh "$here/unpack-zenoh.sh"' in body and "check-binaries.sh\" bipedd" in body
    assert "-DCMAKE_SKIP_RPATH=ON" in body and '-DBIPEDD_GIT_DESCRIBE="$BIPEDD_VERSION"' in body
    assert "grep -qF \"$zlib\"" in body
    # the manifest is written last
    assert body.rstrip().endswith('sh "$here/manifest.sh" "$out" bipedd')


READELF_OK = {
    "-h": "  Class:                             ELF64\n  Machine:                           AArch64\n",
    "-l": "  [Requesting program interpreter: /lib/ld-linux-aarch64.so.1]\n  GNU_STACK      0x0 0x0 0x0 0x0 0x0 RW  0x10\n",
    "-d": "".join(f" 0x1 (NEEDED)             Shared library: [{n}]\n" for n in
                  ("libzenohc.so", "libprotobuf.so.32", "libstdc++.so.6", "libgcc_s.so.1", "libc.so.6")),
    "-V": ("Version needs section '.gnu.version_r' contains 2 entries:\n"
           "  000000: Version: 1  File: libstdc++.so.6  Cnt: 1\n"
           "  0x0010:   Name: GLIBCXX_3.4.32  Flags: none  Version: 3\n"
           "  0x0020: Version: 1  File: libc.so.6  Cnt: 1\n"
           "  0x0030:   Name: GLIBC_2.34  Flags: none  Version: 2\n"),
}


def check_binaries(tmp_path, **override):
    d = tmp_path / "readelf-out"
    d.mkdir(exist_ok=True)
    parts = dict(READELF_OK, **override)
    for k, v in parts.items():
        (d / k.strip("-")).write_text(v)
    make_exec(tmp_path / "readelf", f'cat "{d}/$(echo "$1" | tr -d -)"\n')
    (tmp_path / "bipedd").write_bytes(b"\x7fELF stand-in")
    return subprocess.run(["sh", str(CROSS / "check-binaries.sh"), str(tmp_path / "bipedd")],
                          env=clean_env(READELF=str(tmp_path / "readelf")), capture_output=True, text=True)


def test_check_binaries_passes_the_pis_libraries(tmp_path):
    r = check_binaries(tmp_path)
    assert r.returncode == 0, text(r)
    assert "5 libraries" in r.stdout


@pytest.mark.parametrize("override,msg", [
    (dict(h="  Class:                             ELF64\n  Machine:                           Advanced Micro Devices X86-64\n"),
     "not an AArch64 binary"),
    ({"-d": READELF_OK["-d"] + " 0x1 (NEEDED)             Shared library: [libturbojpeg.so.0]\n"},
     "needs a library the Pi may not have: libturbojpeg.so.0"),
    ({"-d": READELF_OK["-d"] + " 0x1d (RUNPATH)            Library runpath: [/tmp/zenoh-root/usr/lib]\n"},
     "RPATH or RUNPATH"),
    ({"-V": READELF_OK["-V"].replace("GLIBCXX_3.4.32", "GLIBCXX_3.4.34")}, "needs GLIBCXX_3.4.34"),
    ({"-l": READELF_OK["-l"].replace("RW ", "RWE")}, "executable stack"),
])
def test_check_binaries_refuses(tmp_path, override, msg):
    override = {("-" + k if not k.startswith("-") else k): v for k, v in override.items()}
    r = check_binaries(tmp_path, **override)
    assert r.returncode == 1 and msg in r.stderr, text(r)


def test_allowed_libraries_are_exactly_what_the_pi_has():
    allowed = [ln for ln in (CROSS / "allowed-needed.txt").read_text().splitlines() if ln and not ln.startswith("#")]
    assert sorted(allowed) == sorted(["libc.so.6", "libm.so.6", "libstdc++.so.6", "libgcc_s.so.1",
                                      "ld-linux-aarch64.so.1", "libprotobuf.so.32", "libzenohc.so"])


ZIPS = Path(os.environ.get("CROSS_DL", Path.home() / ".cache/rover-bot/cross-dl"))


@pytest.mark.skipif(not all(shutil.which(t) for t in ("unzip", "dpkg-deb")), reason="unzip or dpkg-deb is not installed")
def test_unpack_refuses_a_zip_with_another_hash(tmp_path):
    dl = tmp_path / "dl"
    dl.mkdir()
    for ln in (CROSS / "zenoh.pins").read_text().splitlines():
        if ln and not ln.startswith("#"):
            (dl / ln.split()[1]).write_bytes(b"not the release\n")
    r = subprocess.run(["sh", str(CROSS / "unpack-zenoh.sh"), str(dl), str(tmp_path / "z")], env=clean_env(),
                       capture_output=True, text=True)
    assert r.returncode == 1 and "does not have the pinned sha256" in r.stderr
    assert not list((tmp_path / "z").iterdir())


@pytest.mark.skipif(not all(shutil.which(t) for t in ("unzip", "dpkg-deb")), reason="unzip or dpkg-deb is not installed")
@pytest.mark.skipif(not (ZIPS / "zenohcpp-1.10.2-debian.zip").exists(), reason="the rover's zenoh zips are not in the cache")
def test_unpack_the_pinned_zips_gives_the_pis_library(tmp_path):
    z = tmp_path / "z"
    r = subprocess.run(["sh", str(CROSS / "unpack-zenoh.sh"), str(ZIPS), str(z)], env=clean_env(),
                       capture_output=True, text=True)
    assert r.returncode == 0, text(r)
    lib = [ln.split() for ln in (PI / "zenoh-lib.pins").read_text().splitlines() if ln.startswith("lib")][0]
    assert sha((z / "usr/lib/libzenohc.so").read_bytes()) == lib[2]
    # a second run into the same prefix is refused: nothing stale is ever linked
    r = subprocess.run(["sh", str(CROSS / "unpack-zenoh.sh"), str(ZIPS), str(z)], env=clean_env(),
                       capture_output=True, text=True)
    assert r.returncode == 1 and "exists already" in r.stderr


# ---------------------------------------------------------------------------- pi/cross/manifest.sh

def manifest(tmp_path, **env):
    (tmp_path / "bipedd").write_bytes(b"program\n")
    e = clean_env(BIPED_COMMIT=COMMIT, RC_COMMIT=RC_COMMIT, BIPEDD_VERSION="v1-2-gabc", SOURCE_DATE_EPOCH="0")
    for k in ("BIPED_DIRTY", "RC_DIRTY", "CROSS_NOTE"):
        e.pop(k, None)
    e.update(env)
    return subprocess.run(["sh", str(CROSS / "manifest.sh"), str(tmp_path), "bipedd"], env=e, capture_output=True, text=True)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the cross-build runs on the lab server: Linux-only")
def test_manifest_names_both_commits_the_version_and_the_hash(tmp_path):
    r = manifest(tmp_path, BIPED_DIRTY="1")
    assert r.returncode == 0, text(r)
    m = (tmp_path / "manifest").read_text().splitlines()
    assert m[:5] == [f"biped_commit={COMMIT}", "biped_dirty=1", f"robo_control_commit={RC_COMMIT}",
                     "robo_control_dirty=0", "bipedd_version=v1-2-gabc"]
    assert "built_at=1970-01-01T00:00:00Z" in m
    assert m[-1] == f"file=bipedd sha256={sha(b'program' + bytes([10]))} size=8"


@pytest.mark.parametrize("env,msg", [(dict(BIPED_COMMIT="abc"), "BIPED_COMMIT"), (dict(RC_DIRTY="2"), "RC_DIRTY"),
                                     (dict(BIPEDD_VERSION=""), "BIPEDD_VERSION"),
                                     (dict(CROSS_NOTE="two\nlines"), "one line")])
def test_manifest_refuses_bad_values(tmp_path, env, msg):
    r = manifest(tmp_path, **env)
    assert r.returncode == 1 and msg in r.stderr
    assert not (tmp_path / "manifest").exists()
