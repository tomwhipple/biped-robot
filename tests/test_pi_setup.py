"""pi/: the biped Pi's set-up scripts (header UART, journal, clock, bus libraries), its Wi-Fi check and
pi/setup.sh, run as they are against scratch files in tmp_path, with recording stubs on PATH for sudo,
systemctl, journalctl, apt-get, dpkg, dpkg-query, timedatectl, id, nmcli and the SNTP probe. Nothing here needs root, a
Pi or the network, and nothing touches the machine's own /boot, /etc or /usr.

Run:  .venv/bin/python -m pytest tests/test_pi_setup.py -n 4 -q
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

# The scripts set up the Pi (Debian): Linux-only code, tested on Linux only (Tom, 2026-12-06).
pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux"),
                                reason="pi/ set-up scripts are Linux-only")

ROOT = Path(__file__).resolve().parent.parent
PI = ROOT / "pi"

# What the Pi's files are today.
PI_CMDLINE = ("console=serial0,115200 console=tty1 root=PARTUUID=6e4840ce-02 rootfstype=ext4 "
              "fsck.repair=yes rootwait cfg80211.ieee80211_regdom=US\n")
REST = "console=tty1 root=PARTUUID=6e4840ce-02 rootfstype=ext4 fsck.repair=yes rootwait cfg80211.ieee80211_regdom=US"
PI_CONFIG = """\
# For more options and information see
# http://rptl.io/configtxt
# Some settings may impact device functionality. See link above for details

# Uncomment some or all of these to enable the optional hardware interfaces
#dtparam=i2c_arm=on
#dtparam=i2s=on
#dtparam=spi=on

# Enable audio (loads snd_bcm2835)
dtparam=audio=on

# Automatically load overlays for detected cameras
camera_auto_detect=1

# Enable DRM VC4 V3D driver
dtoverlay=vc4-kms-v3d
max_framebuffers=2

# Run in 64-bit mode
arm_64bit=1

[cm4]
# Enable host mode on the 2711 built-in XHCI USB controller.
otg_mode=1

[cm5]
dtoverlay=dwc2,dr_mode=host

[pi5]
dtoverlay=nospi10

[all]
"""
UART_LINES = "enable_uart=1\ndtoverlay=disable-bt\n"
PROC_BEFORE = "coherent_pool=1M numa=fake=2 console=ttyS0,115200 console=tty1 root=PARTUUID=6e4840ce-02 rootwait\n"
PROC_AFTER = "coherent_pool=1M numa=fake=2 console=tty1 root=PARTUUID=6e4840ce-02 rootwait\n"

# Stubs on PATH. Every call is logged to $CALLS; sudo logs and then runs its command (the stubs, or the
# real mkdir/install/tee against scratch paths). systemd's state is files under $STATE.
STUBS = {
    "sudo": 'echo "sudo $*" >> "$CALLS"\nexec "$@"\n',
    "systemctl": r'''echo "systemctl $*" >> "$CALLS"
verb=$1; shift
quiet=0; now=0; unit=
for a in "$@"; do
  case "$a" in --quiet) quiet=1 ;; --now) now=1 ;; -*) ;; *) unit=$a ;; esac
done
case "$verb" in
  is-enabled)
    w=$(cat "$STATE/enabled/$unit" 2>/dev/null || echo disabled)
    [ "$quiet" = 1 ] || echo "$w"
    case "$w" in enabled*) exit 0 ;; *) exit 1 ;; esac ;;
  is-active)
    if [ -e "$STATE/active/$unit" ]; then [ "$quiet" = 1 ] || echo active; exit 0
    else [ "$quiet" = 1 ] || echo inactive; exit 3; fi ;;
  disable) echo disabled > "$STATE/enabled/$unit"; [ "$now" = 0 ] || rm -f "$STATE/active/$unit" ;;
  stop) rm -f "$STATE/active/$unit" ;;
  restart) : > "$STATE/restarted-$unit" ;;
esac
exit 0
''',
    "journalctl": r'''echo "journalctl $*" >> "$CALLS"
case "$*" in
  *--disk-usage*) echo "Archived and active journals take up 8.0M in the file system." ;;
  *--list-boots*) printf '%s\n' '-1 aaa Mon 2026-12-07 10:00:00 MST' ' 0 bbb Tue 2026-12-08 09:00:00 MST' ;;
esac
exit 0
''',
    "systemd-tmpfiles": 'echo "systemd-tmpfiles $*" >> "$CALLS"\n',
    "apt-get": r'''echo "apt-get $*" >> "$CALLS"
case "$1" in
  -s)
    if [ -e "$STATE/apt-sim" ]; then cat "$STATE/apt-sim"; else
      printf '%s\n' 'NOTE: This is only a simulation!' 'The following NEW packages will be installed:' '  libprotobuf32t64' \
        '0 upgraded, 1 newly installed, 0 to remove and 0 not upgraded.' \
        'Inst libprotobuf32t64 (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])' \
        'Conf libprotobuf32t64 (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])'
    fi ;;
  install) : > "$STATE/pkg-installed" ;;
esac
exit 0
''',
    "apt-mark": r'''echo "apt-mark $*" >> "$CALLS"
case "$1" in
  showhold) cat "$STATE/holds" 2>/dev/null || true ;;
  hold) echo "$2" >> "$STATE/holds" ;;
esac
exit 0
''',
    "ldconfig": 'echo "ldconfig $*" >> "$CALLS"\n',
    "dpkg-query": r'''printf '%s\n' "dpkg-query $*" >> "$CALLS"
for last; do :; done
if [ "$last" = libzenohc ]; then
  [ -e "$STATE/zenohc-status" ] || exit 1
  s=$(cat "$STATE/zenohc-status")
  if [ -e "$STATE/holds" ] && grep -qx libzenohc "$STATE/holds"; then s=$(echo "$s" | sed 's/ install ok/ hold ok/'); fi
  echo "$s"
  exit 0
fi
[ -e "$STATE/pkg-installed" ] || exit 1
case "$*" in *Status-Status*) echo installed ;; *) echo 3.21.12-11+deb13u1 ;; esac
''',
    "dpkg": r'''echo "dpkg $*" >> "$CALLS"
case "$1" in
  -i)
    [ -z "${STUB_DPKG_FAIL:-}" ] || exit 1
    cp "$STUB_PAYLOAD" "$BOARD_BUSLIBS_LIB"; chmod "${STUB_LIB_MODE:-644}" "$BOARD_BUSLIBS_LIB"
    echo "${STUB_ZENOH_STATUS:-1.10.2 arm64 install ok installed}" > "$STATE/zenohc-status" ;;
  -V) [ ! -e "$STATE/verify" ] || cat "$STATE/verify" ;;
  -P) rm -f "$BOARD_BUSLIBS_LIB" "$STATE/zenohc-status" "$STATE/holds" ;;
esac
exit 0
''',
    "timedatectl": r'''echo "timedatectl $*" >> "$CALLS"
case "$*" in
  *NTPSynchronized*) echo "${STUB_SYNC:-yes}" ;;
  *ServerName*) echo "${STUB_SERVER:-192.168.2.5}" ;;
esac
''',
    "id": '''echo "id $*" >> "$CALLS"
if [ "$*" = "-nG robot" ]; then
  if [ "${STUB_ROBOT_GROUPS+set}" = set ]; then echo "$STUB_ROBOT_GROUPS"; exit 0; fi
  exit 1
fi
exec /usr/bin/id "$@"
''',
    # NetworkManager's side: $STATE/nmcli has the profiles, UUID:TYPE:FILENAME a line, $STATE/inactive the UUIDs
    # not in use; autoconnect and the Wi-Fi mode are what the scratch keyfile says.
    "nmcli": r'''printf '%s\n' "nmcli $*" >> "$CALLS"
[ -e "$STATE/nmcli" ] || exit 8
case "$*" in
  "-e no -g UUID,TYPE,AUTOCONNECT,ACTIVE,FILENAME connection show")
    while IFS=: read -r u t f; do
      [ -n "$u" ] || continue
      auto=yes; active=yes
      if grep -qs '^autoconnect=false' "$BOARD_WIFI_ROOT$f"; then auto=no; fi
      if grep -qsx "$u" "$STATE/inactive"; then active=no; fi
      printf '%s:%s:%s:%s:%s\n' "$u" "$t" "$auto" "$active" "$f"
    done < "$STATE/nmcli" ;;
  "-e no -g 802-11-wireless.mode connection show uuid "*)
    for u; do :; done
    f=$(sed -n "s/^$u:[^:]*://p" "$STATE/nmcli")
    mode=$(sed -n 's/^mode=//p' "$BOARD_WIFI_ROOT$f" 2>/dev/null)
    echo "${mode:-infrastructure}" ;;
  *) echo "nmcli stub: $*" >&2; exit 2 ;;
esac
''',
    "probe": 'echo "probe $*" >> "$CALLS"\nexit "${STUB_PROBE_RC:-0}"\n',
}

# Calls that read and never change anything.
READONLY = ("systemctl is-enabled", "systemctl is-active", "journalctl --disk-usage",
            "journalctl --list-boots", "dpkg-query", "timedatectl", "id ", "apt-get -s", "apt-mark showhold",
            "dpkg -V", "nmcli -e no -g UUID,TYPE,AUTOCONNECT,ACTIVE,FILENAME connection show",
            "nmcli -e no -g 802-11-wireless.mode connection show uuid ")

# The Wi-Fi as Tom's play leaves it: a keyfile, and cloud-init's network config off. PSK must never be printed.
PSK = "correct-horse-battery-staple"
KEYS = "/etc/NetworkManager/system-connections"
RUN_KEYS = "/run/NetworkManager/system-connections"
WIFI_UUID = "56ded3d3-0000-4000-8000-000000000001"
ETH_PROFILE = f"75a1216a-0000-4000-8000-000000000002:802-3-ethernet:{RUN_KEYS}/Wired connection 1.nmconnection\n"
WIFI_PROFILE = f"{WIFI_UUID}:802-11-wireless:{KEYS}/lab.nmconnection\n"
NETPLAN_PROFILE = f"{WIFI_UUID}:802-11-wireless:{RUN_KEYS}/netplan-NM-{WIFI_UUID}-lab.nmconnection\n"
NETPLAN_YAML = f"network:\n  wifis:\n    wlan0:\n      access-points:\n        lab: {{auth: {{password: {PSK}}}}}\n"
CLOUD_OFF = "99-robot-no-network-config.cfg"

DEB_BYTES = b"a stand-in for the reviewed zenoh .deb\n"
LIB_BYTES = b"a stand-in for libzenohc.so\n"
DEB_NAME = "libzenohc-1.10.2-arm64.deb"


def clean_env(**extra):
    """The environment for every subprocess here: without GIT_* (a pre-push hook exports GIT_DIR and
    GIT_INDEX_FILE naming the pushing repo, and make calls git) and without make's own variables (the
    hook runs pytest under make). tests/test_pi_deploy.py has the same helper."""
    e = {k: v for k, v in os.environ.items()
         if not k.startswith("GIT_") and k not in ("MAKEFLAGS", "MFLAGS", "MAKELEVEL", "MAKEOVERRIDES")}
    e.update(extra)
    return e


def sha(b):
    return hashlib.sha256(b).hexdigest()


class Box:
    """A scratch Pi: its files, the stubs, and the environment that points the scripts at them."""

    def __init__(self, tmp):
        self.tmp = tmp
        self.root = tmp / "root"
        self.stub = tmp / "stub"
        self.tmpd = tmp / "tmpdir"
        for d in ("boot/firmware", "dev", "etc/systemd", "var/log", "usr/lib"):
            (self.root / d).mkdir(parents=True)
        for d in ("bin", "state/enabled", "state/active"):
            (self.stub / d).mkdir(parents=True)
        self.tmpd.mkdir()
        for name, body in STUBS.items():
            p = self.stub / "bin" / name
            p.write_text("#!/bin/sh\n" + body)
            p.chmod(p.stat().st_mode | stat.S_IXUSR)
        self.calls = self.stub / "calls.log"
        self.calls.write_text("")
        self.cmdline = self.root / "boot/firmware/cmdline.txt"
        self.config = self.root / "boot/firmware/config.txt"
        self.proc = tmp / "proc-cmdline"
        self.tty = self.root / "dev/ttyAMA0"
        self.dev = self.root / "dev/serial0"
        self.jdropdir = self.root / "etc/systemd/journald.conf.d"
        self.jdir = self.root / "var/log/journal"
        self.tdropdir = self.root / "etc/systemd/timesyncd.conf.d"
        self.lib = self.root / "usr/lib/libzenohc.so"
        self.pins = tmp / "zenoh-lib.pins"
        self.deb = tmp / DEB_NAME
        self.payload = tmp / "payload.so"
        self.model = tmp / "model"
        self.group = grp.getgrgid(os.getgid()).gr_name
        self.cmdline.write_text(PI_CMDLINE)
        self.config.write_text(PI_CONFIG)
        self.proc.write_text(PROC_BEFORE)
        self.tty.write_text("")
        self.deb.write_bytes(DEB_BYTES)
        self.payload.write_bytes(LIB_BYTES)
        self.model.write_bytes(b"Raspberry Pi 4 Model B Rev 1.5\0")
        self.write_pins()
        self.put(f"{KEYS}/lab.nmconnection", f"[connection]\nid=lab\n[wifi-security]\npsk={PSK}\n", 0o600)
        self.put("/etc/cloud/cloud.cfg", "# network: {config: disabled} is not said here\nusers:\n  - default\n")
        self.put(f"/etc/cloud/cloud.cfg.d/{CLOUD_OFF}", "network: {config: disabled}\n")
        self.profiles(ETH_PROFILE + WIFI_PROFILE)
        self.enable("systemd-timesyncd")
        self.env = clean_env(
            PATH=f"{self.stub / 'bin'}:{os.environ['PATH']}",
            TMPDIR=str(self.tmpd),
            CALLS=str(self.calls),
            STATE=str(self.stub / "state"),
            BOARD_UART_CMDLINE=str(self.cmdline),
            BOARD_UART_CONFIG=str(self.config),
            BOARD_UART_PROC_CMDLINE=str(self.proc),
            BOARD_UART_DEV=str(self.dev),
            BOARD_UART_GROUP=self.group,
            BOARD_JOURNAL_DROPIN_DIR=str(self.jdropdir),
            BOARD_JOURNAL_DIR=str(self.jdir),
            BOARD_TIME_DROPIN_DIR=str(self.tdropdir),
            BOARD_TIME_PROBE='probe "$1"',
            BOARD_BUSLIBS_LIB=str(self.lib),
            BOARD_BUSLIBS_PINS=str(self.pins),
            STUB_PAYLOAD=str(self.payload),
            BOARD_BUSLIBS_OWNER=f"{pwd.getpwuid(os.getuid()).pw_name}:{grp.getgrgid(os.getgid()).gr_name}",
            SETUP_MODEL_FILE=str(self.model),
            BOARD_WIFI_ROOT=str(self.root),
            BOARD_WIFI_UID=str(os.getuid()),
            STUB_ROBOT_GROUPS=f"robot {self.group} video",
        )
        self.env.pop("ZENOH_DEB", None)

    def write_pins(self, deb_sha=None, lib_bytes=LIB_BYTES):
        deb_sha = deb_sha or sha(DEB_BYTES)
        self.pins.write_text(
            f"# test pins\ndeb  {deb_sha}  {DEB_NAME}\nlib  {len(lib_bytes)}  {sha(lib_bytes)}  usr/lib/libzenohc.so\n")

    def put(self, path, text, mode=0o644):
        """A file of the scratch Pi, by its path on the Pi."""
        p = self.root / path.lstrip("/")
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)
        p.chmod(mode)
        return p

    def profiles(self, lines, inactive=()):
        """The profiles NetworkManager has, UUID:TYPE:FILENAME a line, and the UUIDs of those not in use;
        None: NetworkManager is not running."""
        (self.stub / "state/inactive").write_text("".join(u + "\n" for u in inactive))
        f = self.stub / "state/nmcli"
        f.unlink(missing_ok=True) if lines is None else f.write_text(lines)

    def enable(self, unit, word="enabled"):
        (self.stub / "state/enabled" / unit).write_text(word + "\n")

    def activate(self, unit):
        (self.stub / "state/active" / unit).write_text("")

    def reboot(self):
        """What the Pi has after the next boot: no console on the header, serial0 is the PL011."""
        self.proc.write_text(PROC_AFTER)
        if not self.dev.is_symlink():
            self.dev.symlink_to(self.tty)

    def run(self, script, *args, **env):
        e = dict(self.env)
        e.update(env)
        return subprocess.run(["sh", str(PI / script), *args], env=e, cwd=self.tmp, capture_output=True,
                              text=True, timeout=60)

    def call_log(self):
        return [l for l in self.calls.read_text().splitlines() if l]

    def clear_calls(self):
        self.calls.write_text("")

    def snap(self):
        """Every file under the scratch root: path -> bytes (None for a directory)."""
        out = {}
        for p in sorted(self.root.rglob("*")):
            rel = str(p.relative_to(self.root))
            if p.is_symlink():
                out[rel] = "-> " + os.readlink(p)
            elif p.is_dir():
                out[rel] = None
            else:
                out[rel] = p.read_bytes()
        return out

    def assert_readonly(self):
        bad = [c for c in self.call_log() if not c.startswith(READONLY)]
        assert not bad, f"mutating calls: {bad}"

    def assert_no_leftovers(self):
        assert list(self.tmpd.iterdir()) == [], "the script left a temporary file behind"


@pytest.fixture
def box(tmp_path):
    return Box(tmp_path)


def text(r):
    return r.stdout + r.stderr


# ---------------------------------------------------------------------------- every script

ALL = ["board-uart.sh", "board-journal.sh", "board-time.sh", "board-buslibs.sh", "board-wifi.sh", "setup.sh"]


@pytest.mark.parametrize("script", ALL)
def test_syntax_is_posix_sh(script):
    dash = shutil.which("dash")
    if not dash:
        pytest.skip("dash is not installed: the Pi's /bin/sh could not be checked")
    r = subprocess.run([dash, "-n", str(PI / script)], env=clean_env(), capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


@pytest.mark.parametrize("script", ALL)
def test_shellcheck(script):
    sc = shutil.which("shellcheck")
    if not sc:
        pytest.skip("shellcheck is not installed")
    r = subprocess.run([sc, "-s", "sh", "-e", "SC2046,SC2086,SC2012", str(PI / script)], env=clean_env(),
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout


@pytest.mark.parametrize("script", ALL)
@pytest.mark.parametrize("args", [("--bogus",), ("--check", "--check2"), ("-x",)])
def test_bad_argument_is_64(box, script, args):
    before = box.snap()
    r = box.run(script, *args)
    assert r.returncode == 64, text(r)
    assert "usage" in r.stderr
    assert box.snap() == before
    box.assert_readonly()


@pytest.mark.parametrize("script", ["board-uart.sh", "board-journal.sh", "board-time.sh", "setup.sh"])
def test_two_arguments_is_64(box, script):
    assert box.run(script, "--check", "extra").returncode == 64


# ---------------------------------------------------------------------------- board-uart.sh

def uart_settled(box):
    """A second run changes nothing and calls nothing that changes."""
    first = box.snap()
    box.clear_calls()
    r = box.run("board-uart.sh")
    assert box.snap() == first
    box.assert_readonly()
    return r


def test_uart_fresh_setup_from_the_pis_files(box):
    r = box.run("board-uart.sh")
    assert box.cmdline.read_text() == REST + "\n"
    assert box.config.read_text() == PI_CONFIG + UART_LINES
    assert r.returncode == 2, text(r)          # files right, running system not yet
    assert "reboot needed" in r.stdout
    assert "the files say: set up" in r.stdout
    assert "the running system has: not live" in r.stdout
    assert f"{box.proc} still names a serial console" in r.stdout
    assert f"{box.dev} does not exist" in r.stdout
    assert uart_settled(box).returncode == 2
    box.assert_no_leftovers()


def test_uart_live_after_the_reboot(box):
    box.run("board-uart.sh")
    box.reboot()
    r = box.run("board-uart.sh")
    assert r.returncode == 0, text(r)
    assert "the running system has: the header UART free of the console" in r.stdout
    assert "ttyAMA0 (the PL011)" in r.stdout
    assert f"belongs to group {box.group}" in r.stdout
    assert f"robot is in group {box.group}" in r.stdout


def test_uart_serial0_on_the_mini_uart_is_not_live(box):
    box.run("board-uart.sh")
    box.proc.write_text(PROC_AFTER)
    mini = box.root / "dev/ttyS0"
    mini.write_text("")
    box.dev.symlink_to(mini)
    r = box.run("board-uart.sh")
    assert r.returncode == 2
    assert "not ttyAMA0" in r.stdout


def test_uart_reports_but_does_not_judge_the_robot_account(box):
    box.run("board-uart.sh")
    box.reboot()
    r = box.run("board-uart.sh", STUB_ROBOT_GROUPS="robot video")
    assert r.returncode == 0
    assert "robot is NOT in group" in r.stdout
    box.env.pop("STUB_ROBOT_GROUPS")
    box.env["BOARD_UART_ROBOT"] = "nobody-such"
    r = box.run("board-uart.sh")
    assert r.returncode == 0
    assert "no account nobody-such" in r.stdout


CMDLINES = {
    "first": ("console=serial0,115200 " + REST + "\n", REST + "\n"),
    "last": (REST + " console=serial0,115200\n", REST + "\n"),
    "middle": ("console=tty1 console=ttyAMA0,115200 root=PARTUUID=6e4840ce-02 rootwait\n",
               "console=tty1 root=PARTUUID=6e4840ce-02 rootwait\n"),
    "absent": (REST + "\n", REST + "\n"),
    "absent-no-newline-untouched": (REST, REST),
    "both": ("console=serial0,115200 console=ttyAMA0,115200 " + REST + "\n", REST + "\n"),
    "ttyS0-without-baud": ("console=ttyS0 " + REST + "\n", REST + "\n"),
    "no-trailing-newline": ("console=serial0,115200 " + REST, REST + "\n"),
    "tty1-stays": ("console=tty1 root=/dev/x console=serial0,9600\n", "console=tty1 root=/dev/x\n"),
}


@pytest.mark.parametrize("name", CMDLINES)
def test_uart_cmdline_variants(box, name):
    given, wanted = CMDLINES[name]
    box.cmdline.write_text(given)
    r = box.run("board-uart.sh")
    assert box.cmdline.read_bytes() == wanted.encode(), text(r)
    assert "console=serial" not in box.cmdline.read_text() and "console=ttyAMA0" not in box.cmdline.read_text()
    uart_settled(box)


def test_uart_never_empties_the_command_line(box):
    box.cmdline.write_text("console=serial0,115200\n")
    r = box.run("board-uart.sh")
    assert box.cmdline.read_text() == "console=serial0,115200\n"
    assert "would leave" in r.stderr
    assert r.returncode == 1


CONFIGS = {
    "the-pis-file": (PI_CONFIG, PI_CONFIG + UART_LINES),
    "no-all-section-at-all": ("dtparam=audio=on\n", "dtparam=audio=on\n\n[all]\n" + UART_LINES),
    "sections-but-no-all": ("[pi5]\nx=1\n", "[pi5]\nx=1\n\n[all]\n" + UART_LINES),
    "all-in-the-middle": ("[all]\nfoo=1\n[pi5]\nbar=2\n", "[all]\nfoo=1\n[pi5]\nbar=2\n\n[all]\n" + UART_LINES),
    "both-present": (PI_CONFIG + UART_LINES, PI_CONFIG + UART_LINES),
    "both-present-reversed": (PI_CONFIG + "dtoverlay=disable-bt\nenable_uart=1\n",
                              PI_CONFIG + "dtoverlay=disable-bt\nenable_uart=1\n"),
    "one-present": (PI_CONFIG + "enable_uart=1\n", PI_CONFIG + "enable_uart=1\ndtoverlay=disable-bt\n"),
    "commented-out": (PI_CONFIG + "#enable_uart=1\n#dtoverlay=disable-bt\n",
                      PI_CONFIG + "#enable_uart=1\n#dtoverlay=disable-bt\n" + UART_LINES),
    "only-in-pi5-section": ("[pi5]\nenable_uart=1\ndtoverlay=disable-bt\n",
                            "[pi5]\nenable_uart=1\ndtoverlay=disable-bt\n\n[all]\n" + UART_LINES),
    "before-any-section": ("enable_uart=1\ndtoverlay=disable-bt\n[pi5]\nx=1\n",
                           "enable_uart=1\ndtoverlay=disable-bt\n[pi5]\nx=1\n"),
    "no-trailing-newline": ("[all]", "[all]\n" + UART_LINES),
    "all-with-trailing-space": ("[pi5]\nx=1\n[all] \n", "[pi5]\nx=1\n[all] \n" + UART_LINES),
}


@pytest.mark.parametrize("name", CONFIGS)
def test_uart_config_variants(box, name):
    given, wanted = CONFIGS[name]
    box.config.write_text(given)
    r = box.run("board-uart.sh")
    assert box.config.read_text() == wanted, text(r)
    for line in UART_LINES.split():
        scope = [l for l in wanted.splitlines() if l == line]
        assert len(scope) >= 1
    uart_settled(box)


def test_uart_enables_and_stops_a_running_getty(box):
    for u in ("serial-getty@ttyS0.service", "serial-getty@ttyAMA0.service"):
        box.enable(u)
        box.activate(u)
    r = box.run("board-uart.sh")
    calls = box.call_log()
    assert "sudo systemctl disable --now serial-getty@ttyS0.service" in calls
    assert "sudo systemctl disable --now serial-getty@ttyAMA0.service" in calls
    assert r.returncode == 2, text(r)
    assert "serial-getty@ttyS0.service is disabled and inactive" in r.stdout
    uart_settled(box)


def test_uart_getty_that_will_not_stop_is_not_set_up(box):
    box.activate("serial-getty@ttyAMA0.service")
    # a stop that does not take: the stub's state is read-only to it
    stub = box.stub / "bin/systemctl"
    stub.write_text(stub.read_text().replace('stop) rm -f "$STATE/active/$unit" ;;', "stop) : ;;"))
    assert "stop) : ;;" in stub.read_text()
    r = box.run("board-uart.sh")
    assert r.returncode == 1
    assert "serial-getty@ttyAMA0.service is disabled and active" in r.stdout


def test_uart_check_changes_nothing(box):
    before = box.snap()
    r = box.run("board-uart.sh", "--check")
    assert r.returncode == 1, text(r)
    assert box.snap() == before
    assert box.cmdline.read_text() == PI_CMDLINE
    assert not [c for c in box.call_log() if c.startswith("sudo")]
    box.assert_readonly()
    assert "still names a serial console" in r.stdout
    assert "lacks enable_uart=1" in r.stdout and "lacks dtoverlay=disable-bt" in r.stdout
    assert "the files say: not set up" in r.stdout
    box.assert_no_leftovers()


def test_uart_check_after_setup_and_reboot_is_zero(box):
    box.run("board-uart.sh")
    box.reboot()
    box.clear_calls()
    before = box.snap()
    r = box.run("board-uart.sh", "--check")
    assert r.returncode == 0, text(r)
    assert box.snap() == before
    box.assert_readonly()


def test_uart_check_says_reboot_needed(box):
    box.run("board-uart.sh")
    r = box.run("board-uart.sh", "--check")
    assert r.returncode == 2 and "reboot needed" in r.stdout


def test_uart_keeps_the_originals_once(box):
    cb = box.cmdline.with_name("cmdline.txt.pre-board-uart")
    fb = box.config.with_name("config.txt.pre-board-uart")
    r = box.run("board-uart.sh")
    assert cb.read_text() == PI_CMDLINE and fb.read_text() == PI_CONFIG
    assert f"kept the original as {box.cmdline}.pre-board-uart" in r.stdout
    assert f"kept the original as {box.config}.pre-board-uart" in r.stdout
    # the files change again (someone puts the console back): the backups stay the first originals
    box.cmdline.write_text("console=serial0,9600 " + REST + "\n")
    box.config.write_text(PI_CONFIG + "x=1\n")
    r = box.run("board-uart.sh")
    assert cb.read_text() == PI_CMDLINE and fb.read_text() == PI_CONFIG
    assert "kept the original" not in r.stdout


def test_uart_makes_no_backup_when_nothing_changes(box):
    box.cmdline.write_text(REST + "\n")
    box.config.write_text(PI_CONFIG + UART_LINES)
    box.run("board-uart.sh")
    assert not list(box.cmdline.parent.glob("*.pre-board-uart"))


def test_uart_check_makes_no_backup(box):
    box.run("board-uart.sh", "--check")
    assert not list(box.cmdline.parent.glob("*.pre-board-uart"))


def test_uart_backup_goes_through_sudo_where_the_directory_is_not_writable(box):
    box.cmdline.parent.chmod(0o555)
    try:
        if os.access(box.cmdline.parent, os.W_OK):
            pytest.skip("running as a user who can write anywhere")
        box.cmdline.chmod(0o644)
        r = box.run("board-uart.sh")
        # the stub sudo runs tee as the same user, so the write fails, and the file is left alone
        assert box.cmdline.read_text() == PI_CMDLINE
        assert any(c.startswith("sudo tee") and c.endswith(".pre-board-uart") for c in box.call_log())
        assert r.returncode != 0 or "kept the original" not in r.stdout
    finally:
        box.cmdline.parent.chmod(0o755)


def test_uart_missing_files_are_not_created(box):
    box.cmdline.unlink()
    box.config.unlink()
    r = box.run("board-uart.sh")
    assert r.returncode == 1
    assert not box.cmdline.exists() and not box.config.exists()


# ---------------------------------------------------------------------------- board-journal.sh

def test_journal_fresh_then_nothing_changes(box):
    r = box.run("board-journal.sh")
    assert r.returncode == 0, text(r)
    dropin = box.jdropdir / "50-biped.conf"
    body = dropin.read_text()
    assert body.startswith("# written by pi/board-journal.sh")
    for line in ("[Journal]", "Storage=persistent", "SystemMaxUse=200M", "SystemKeepFree=1G",
                 "MaxRetentionSec=1month", "SyncIntervalSec=30s"):
        assert line in body.splitlines()
    assert (dropin.stat().st_mode & 0o777) == 0o644
    assert box.jdir.is_dir()
    calls = box.call_log()
    assert "sudo systemctl restart systemd-journald" in calls
    assert "sudo journalctl --flush" in calls
    assert "the journal holds 2 boot(s)" in r.stdout
    box.assert_no_leftovers()
    first = box.snap()
    box.clear_calls()
    r = box.run("board-journal.sh")
    assert r.returncode == 0
    assert box.snap() == first
    box.assert_readonly()


def test_journal_replaces_a_drop_in_that_differs(box):
    box.jdropdir.mkdir(parents=True)
    (box.jdropdir / "50-biped.conf").write_text("[Journal]\nStorage=volatile\n")
    r = box.run("board-journal.sh")
    assert r.returncode == 0
    assert "Storage=persistent" in (box.jdropdir / "50-biped.conf").read_text()


def test_journal_check_changes_nothing(box):
    before = box.snap()
    r = box.run("board-journal.sh", "--check")
    assert r.returncode == 1
    assert "is missing" in r.stdout and "does not exist" in r.stdout
    assert box.snap() == before
    assert not [c for c in box.call_log() if c.startswith("sudo")]
    box.assert_readonly()
    box.assert_no_leftovers()


def test_journal_check_after_setup_is_zero(box):
    box.run("board-journal.sh")
    box.clear_calls()
    r = box.run("board-journal.sh", "--check")
    assert r.returncode == 0
    assert "installed and matches" in r.stdout
    box.assert_readonly()


def test_journal_check_sees_a_changed_setting(box):
    box.run("board-journal.sh")
    d = box.jdropdir / "50-biped.conf"
    d.write_text(d.read_text().replace("200M", "2G"))
    r = box.run("board-journal.sh", "--check")
    assert r.returncode == 1 and "differs" in r.stdout


# ---------------------------------------------------------------------------- board-time.sh

def time_dropin(box):
    return box.tdropdir / "50-lab.conf"


def test_time_conf_file_and_script_agree():
    conf = [l for l in (PI / "timesyncd-lab.conf").read_text().splitlines() if l.strip() and not l.startswith("#")]
    assert conf == ["[Time]", "NTP=192.168.2.5 100.105.166.4", "FallbackNTP="]


def test_time_installs_when_the_lab_server_answers(box):
    r = box.run("board-time.sh")
    assert r.returncode == 0, text(r)
    assert time_dropin(box).read_bytes() == (PI / "timesyncd-lab.conf").read_bytes()
    calls = box.call_log()
    assert "probe 192.168.2.5" in calls
    assert "sudo systemctl restart systemd-timesyncd" in calls
    assert "clock synchronised: yes" in r.stdout
    assert "server in use: 192.168.2.5" in r.stdout
    box.assert_no_leftovers()
    first = box.snap()
    box.clear_calls()
    r = box.run("board-time.sh")
    assert r.returncode == 0 and "installed and matches" in r.stdout
    assert box.snap() == first
    box.assert_readonly()
    assert not [c for c in box.call_log() if c.startswith("probe")]


def test_time_changes_nothing_when_timesyncd_is_not_the_client(box):
    (box.stub / "state/enabled/systemd-timesyncd").unlink()
    before = box.snap()
    r = box.run("board-time.sh")
    assert r.returncode == 2
    assert "not this Pi's NTP client" in r.stderr
    assert box.snap() == before
    assert not time_dropin(box).exists()
    assert not [c for c in box.call_log() if c.startswith(("sudo", "probe"))]


def test_time_changes_nothing_when_the_lab_server_is_silent(box):
    before = box.snap()
    r = box.run("board-time.sh", STUB_PROBE_RC="1")
    assert r.returncode == 3
    assert "does not answer with synchronised time" in r.stderr
    assert box.snap() == before
    assert "probe 192.168.2.5" in box.call_log()
    assert not [c for c in box.call_log() if c.startswith("sudo")]


def test_time_probe_reads_the_leap_indicator_and_stratum():
    """The real probe (no stub) against a UDP server on a port of its own is not possible (port 123 is
    fixed), so the probe's python is checked by reading it: it must refuse leap indicator 3 and stratum
    outside 1 to 15."""
    src = (PI / "board-time.sh").read_text()
    assert "d[0] >> 6 != 3 and 1 <= d[1] <= 15" in src


def test_time_check_changes_nothing_and_sends_no_query(box):
    before = box.snap()
    r = box.run("board-time.sh", "--check")
    assert r.returncode == 1
    assert "is missing" in r.stdout
    assert box.snap() == before
    box.assert_readonly()
    assert not [c for c in box.call_log() if c.startswith("probe")]


def test_time_check_reports_server_and_synchronisation(box):
    box.run("board-time.sh")
    box.clear_calls()
    r = box.run("board-time.sh", "--check")
    assert r.returncode == 0
    assert "clock synchronised: yes" in r.stdout and "server in use: 192.168.2.5" in r.stdout
    r = box.run("board-time.sh", "--check", STUB_SYNC="no", STUB_SERVER="100.105.166.4")
    assert "clock synchronised: no" in r.stdout and "server in use: 100.105.166.4" in r.stdout
    box.assert_readonly()


def test_time_check_works_piped_without_the_conf_file(box):
    """pi-check pipes the script (`sh -s`), so --check must not need the conf file beside it."""
    box.run("board-time.sh")
    r = subprocess.run(["sh", "-s", "--", "--check"], input=(PI / "board-time.sh").read_text(), env=box.env,
                       cwd=box.tmp, capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, text(r)


# ---------------------------------------------------------------------------- board-buslibs.sh

def buslibs(box, *args, **env):
    return box.run("board-buslibs.sh", *args, ZENOH_DEB=str(box.deb), **env)


def test_buslibs_fresh_install(box):
    r = buslibs(box)
    assert r.returncode == 0, text(r)
    calls = box.call_log()
    assert "sudo apt-get install -y libprotobuf32t64" in calls
    dpkg = [c for c in calls if c.startswith("sudo dpkg -i")]
    assert len(dpkg) == 1
    assert box.lib.read_bytes() == LIB_BYTES
    assert "libprotobuf32t64 is installed" in r.stdout and "matches the pin" in r.stdout
    box.assert_no_leftovers()


def test_buslibs_deb_path_as_argument(box):
    r = box.run("board-buslibs.sh", str(box.deb))
    assert r.returncode == 0, text(r)
    assert box.lib.read_bytes() == LIB_BYTES


def test_buslibs_second_run_changes_nothing_and_needs_no_deb(box):
    buslibs(box)
    first = box.snap()
    box.clear_calls()
    r = box.run("board-buslibs.sh")
    assert r.returncode == 0, text(r)
    assert box.snap() == first
    box.assert_readonly()


def test_buslibs_refuses_while_the_deb_pin_is_the_placeholder(box):
    box.pins.write_text(
        "deb  PLACEHOLDER-sha256-of-the-reviewed-deb-from-the-dependency-review  PLACEHOLDER-libzenohc-1.10.2-arm64.deb\n"
        f"lib  {len(LIB_BYTES)}  {sha(LIB_BYTES)}  usr/lib/libzenohc.so\n")
    r = buslibs(box)
    assert r.returncode == 3
    assert "REFUSED" in r.stderr and "placeholder" in r.stderr
    assert not any(c.startswith("sudo dpkg") for c in box.call_log())
    assert not box.lib.exists()


def test_buslibs_refuses_with_no_pins_file(box):
    box.pins.unlink()
    r = buslibs(box)
    assert r.returncode == 3
    assert not any(c.startswith("sudo dpkg") for c in box.call_log())


def test_buslibs_wrong_deb_hash_is_not_installed(box):
    box.deb.write_bytes(DEB_BYTES + b"tampered")
    r = buslibs(box)
    assert r.returncode == 1
    assert "FAILED" in r.stderr and sha(DEB_BYTES + b"tampered") in r.stderr
    assert not any(c.startswith("sudo dpkg") for c in box.call_log())
    assert not box.lib.exists()
    box.assert_no_leftovers()


def test_buslibs_missing_deb_file(box):
    r = box.run("board-buslibs.sh", ZENOH_DEB=str(box.tmp / "nope.deb"))
    assert r.returncode == 1 and "no such .deb" in r.stderr


def test_buslibs_no_deb_given_and_library_missing(box):
    r = box.run("board-buslibs.sh")
    assert r.returncode == 1
    assert "no .deb was given" in r.stderr
    assert not any(c.startswith("sudo dpkg") for c in box.call_log())


def test_buslibs_installed_library_with_the_wrong_hash_fails_loudly(box):
    box.lib.write_bytes(b"X" * len(LIB_BYTES))        # right size, wrong bytes
    r = box.run("board-buslibs.sh")
    assert r.returncode == 1
    assert "FAILED" in r.stderr and "sha256" in r.stderr
    r = box.run("board-buslibs.sh", "--check")
    assert r.returncode == 1 and "FAILED" in r.stderr


def test_buslibs_installed_library_with_the_wrong_size_fails_loudly(box):
    box.lib.write_bytes(LIB_BYTES + b"more")
    r = box.run("board-buslibs.sh", "--check")
    assert r.returncode == 1 and "bytes" in r.stderr


def test_buslibs_library_that_is_a_symlink_is_not_the_pin(box):
    other = box.tmp / "real.so"
    other.write_bytes(LIB_BYTES)
    box.lib.symlink_to(other)
    r = box.run("board-buslibs.sh", "--check")
    assert r.returncode == 1 and "not a regular file" in r.stderr


def test_buslibs_a_deb_that_installs_the_wrong_library_fails_loudly(box):
    box.payload.write_bytes(b"not the pinned library")
    r = buslibs(box)
    assert r.returncode == 1
    assert "FAILED" in r.stderr


def test_buslibs_dpkg_failure(box):
    r = buslibs(box, STUB_DPKG_FAIL="1")
    assert r.returncode == 1
    assert "dpkg -i failed" in r.stderr and not box.lib.exists()


def test_buslibs_never_installs_over_a_library_that_is_already_there(box):
    box.lib.write_bytes(b"old")
    r = buslibs(box)
    assert r.returncode == 1
    assert "already there" in r.stderr and "FAILED" in r.stderr
    assert not any("dpkg" in c and (" -i" in c or " -P" in c) for c in box.call_log())
    assert box.lib.read_bytes() == b"old"


def test_buslibs_never_uses_a_force_option():
    src = (PI / "board-buslibs.sh").read_text()
    assert "--force" not in "\n".join(l for l in src.splitlines() if not l.lstrip().startswith("#"))


def test_buslibs_fresh_install_checks_holds_and_runs_ldconfig(box):
    r = buslibs(box)
    assert r.returncode == 0, text(r)
    calls = box.call_log()
    assert "sudo apt-mark hold libzenohc" in calls
    assert "sudo ldconfig" in calls
    assert calls.index("sudo apt-mark hold libzenohc") > calls.index([c for c in calls if c.startswith("sudo dpkg -i")][0])
    assert "dpkg -V libzenohc" in calls
    assert "installing libprotobuf32t64 3.21.12-11+deb13u1" in r.stdout
    assert "libzenohc package: 1.10.2 arm64 hold ok installed" in r.stdout
    assert "libzenohc is held" in r.stdout
    assert "dpkg -V libzenohc is clean" in r.stdout
    assert not any(" --force" in c for c in calls)


@pytest.mark.parametrize("what,env,fragment", [
    ("wrong version", {"STUB_ZENOH_STATUS": "1.10.3 arm64 install ok installed"}, "package status"),
    ("wrong architecture", {"STUB_ZENOH_STATUS": "1.10.2 amd64 install ok installed"}, "package status"),
    ("half-installed", {"STUB_ZENOH_STATUS": "1.10.2 arm64 install ok half-configured"}, "package status"),
    ("wrong mode", {"STUB_LIB_MODE": "664"}, "wrongmode"),
])
def test_buslibs_a_failed_post_install_check_purges_the_package(box, what, env, fragment):
    r = buslibs(box, **env)
    assert r.returncode == 1, text(r)
    assert "FAILED right after the install" in r.stderr and fragment in r.stderr
    calls = box.call_log()
    assert "sudo dpkg -P libzenohc" in calls
    assert not any(c.startswith("sudo apt-mark hold") for c in calls)
    assert not box.lib.exists()


def test_buslibs_dpkg_verify_output_after_install_purges(box):
    (box.stub / "state/verify").write_text("??5?????? /usr/lib/libzenohc.so\n")
    r = buslibs(box)
    assert r.returncode == 1
    assert "dpkg -V libzenohc prints something" in r.stderr
    assert "sudo dpkg -P libzenohc" in box.call_log()


def test_buslibs_wrong_owner_after_install_purges(box):
    r = buslibs(box, BOARD_BUSLIBS_OWNER="root:root" if os.getuid() else "nobody:nogroup")
    assert r.returncode == 1 and "wrongowner" in r.stderr
    assert "sudo dpkg -P libzenohc" in box.call_log()


def test_buslibs_later_run_reapplies_a_missing_hold(box):
    buslibs(box)
    (box.stub / "state/holds").write_text("")
    box.clear_calls()
    r = box.run("board-buslibs.sh")
    assert r.returncode == 0, text(r)
    assert [c for c in box.call_log() if c.startswith("sudo")] == ["sudo apt-mark hold libzenohc"]


def test_buslibs_check_reports_a_missing_hold_without_changing_it(box):
    buslibs(box)
    (box.stub / "state/holds").write_text("")
    box.clear_calls()
    before = box.snap()
    r = box.run("board-buslibs.sh", "--check")
    assert r.returncode == 1 and "NOT held" in r.stdout
    assert box.snap() == before
    box.assert_readonly()


def test_buslibs_later_mismatch_is_loud_and_not_purged(box):
    buslibs(box)
    box.lib.chmod(0o755)
    (box.stub / "state/verify").write_text("..?...... /usr/lib/libzenohc.so\n")
    box.clear_calls()
    for args in ((), ("--check",)):
        r = box.run("board-buslibs.sh", *args)
        assert r.returncode == 1
        assert "FAILED" in r.stderr and "mode 755" in r.stderr and "dpkg -V libzenohc says" in r.stderr
    assert not [c for c in box.call_log() if c.startswith("sudo")]


@pytest.mark.parametrize("sim", [
    "Inst libprotobuf32t64 (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])\nInst libother (1 Debian [arm64])\n",
    "Inst libprotobuf32t64 (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])\nRemv libold [1.0]\n",
    "Inst libprotobuf32t64 [3.21.12-1] (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])\nInst libx [1] (2 Debian [arm64])\n",
    "Inst libprotobuf32t64 [3.21.12-1] (3.21.12-11+deb13u1 Debian:13.2/stable [arm64])\n",
    "E: Unable to locate package libprotobuf32t64\n",
    "",
])
def test_buslibs_protobuf_install_is_refused_unless_apt_shows_exactly_one_new_package(box, sim):
    (box.stub / "state/apt-sim").write_text(sim)
    r = buslibs(box)
    assert r.returncode == 1
    assert "REFUSED" in r.stderr
    for line in sim.splitlines():
        if line.startswith(("Inst", "Remv")):
            assert line in r.stderr
    assert not any(c.startswith("sudo apt-get install") for c in box.call_log())
    assert box.lib.read_bytes() == LIB_BYTES        # the zenoh part still ran


def test_buslibs_protobuf_already_installed_runs_no_simulation(box):
    (box.stub / "state/pkg-installed").write_text("")
    buslibs(box)
    assert not any(c.startswith("apt-get") for c in box.call_log())


def test_buslibs_script_pins_no_protobuf_version():
    assert "3.21.12" not in (PI / "board-buslibs.sh").read_text()


def test_buslibs_check_changes_nothing(box):
    before = box.snap()
    r = buslibs(box, "--check")
    assert r.returncode == 1
    assert "libprotobuf32t64 is missing" in r.stdout and "is missing (give the reviewed .deb" in r.stdout
    assert box.snap() == before
    assert not [c for c in box.call_log() if c.startswith("sudo")]
    box.assert_readonly()
    box.assert_no_leftovers()


def test_buslibs_check_after_install_is_zero(box):
    buslibs(box)
    box.clear_calls()
    r = box.run("board-buslibs.sh", "--check")
    assert r.returncode == 0, text(r)
    box.assert_readonly()


def test_buslibs_repo_pins_file_holds_the_reviewed_deb():
    deb = [l.split() for l in (PI / "zenoh-lib.pins").read_text().splitlines() if l.startswith("deb")]
    assert deb == [["deb", "0486e5b4249fd0f9b682a4fae91d11501d83984d9abdc54ca1bc8e6f404a5a77",
                    "libzenohc_1.10.2_arm64.deb"]]


def test_buslibs_check_says_when_the_pin_is_the_placeholder(box):
    box.pins.write_text(f"deb  PLACEHOLDER  PLACEHOLDER.deb\nlib  {len(LIB_BYTES)}  {sha(LIB_BYTES)}  usr/lib/libzenohc.so\n")
    r = box.run("board-buslibs.sh", "--check")
    assert "the .deb pin is still the placeholder" in r.stdout


def test_buslibs_check_names_the_pinned_deb_when_the_pins_file_has_a_sha(box):
    r = box.run("board-buslibs.sh", "--check")
    assert f"the pinned .deb is {DEB_NAME} (sha256 {sha(DEB_BYTES)})" in r.stdout
    assert "placeholder" not in r.stdout


def test_buslibs_check_piped_says_nothing_about_the_deb_pin(box):
    """pi-check pipes the script: no pins file beside it, so no word about the .deb pin."""
    buslibs(box)
    elsewhere = box.tmp / "home2"
    elsewhere.mkdir()
    env = dict(box.env)
    env.pop("BOARD_BUSLIBS_PINS")
    r = subprocess.run(["sh", "-s", "--", "--check"], input=(PI / "board-buslibs.sh").read_text(), env=env,
                       cwd=elsewhere, capture_output=True, text=True, timeout=60)
    assert ".deb" not in r.stdout and "placeholder" not in r.stdout and "pinned" not in r.stdout


def test_time_check_says_why_the_drop_in_is_missing(box):
    r = box.run("board-time.sh", "--check", STUB_SYNC="no")
    assert r.returncode == 1
    why = [l for l in r.stdout.splitlines() if "why:" in l]
    assert len(why) == 1
    assert "robo-control#44" in why[0] and "make pi-setup" in why[0] and "NOT synchronised" in why[0]
    r = box.run("board-time.sh", "--check", STUB_SYNC="yes")
    assert "is synchronised" in r.stdout
    box.run("board-time.sh")
    r = box.run("board-time.sh", "--check")
    assert "why:" not in r.stdout


def run_make(*args, **env):
    """make as a fresh top-level run: the gate runs pytest under `make pytest`, whose MAKEFLAGS, MFLAGS,
    MAKELEVEL and MAKEOVERRIDES would make this make print "Entering/Leaving directory" lines."""
    return subprocess.run(["make", "--no-print-directory", *args], cwd=ROOT, env=clean_env(**env), capture_output=True,
                          text=True, timeout=60)


@pytest.mark.skipif(shutil.which("make") is None, reason="make is not installed")
def test_make_pi_check_ends_with_a_summary_line(box):
    fake = box.tmp / "fakessh"
    fake.write_text('#!/bin/sh\nshift\ncat > /dev/null\ncase "$*" in *) ;; esac\n'
                    'exit "${FAKE_RC:-0}"\n')
    fake.chmod(0o755)
    r = run_make("-s", "-f", "mk/pi.mk", "pi-check", f"PI_SSH={fake}")
    assert r.returncode == 0, r.stderr
    assert r.stdout.strip().splitlines()[-1] == "pi-check: uart ok, journal ok, time ok, buslibs ok, wifi ok"
    r = run_make("-s", "-f", "mk/pi.mk", "pi-check", f"PI_SSH={fake}", FAKE_RC="1")
    assert r.returncode != 0
    assert r.stdout.strip().splitlines()[-1] == ("pi-check: uart NOT set up, journal NOT set up, "
                                                 "time NOT set up, buslibs NOT set up, wifi NOT set up")


def test_buslibs_script_and_pins_file_carry_the_same_library_pin():
    pins = [l.split() for l in (PI / "zenoh-lib.pins").read_text().splitlines() if l.startswith("lib")]
    assert pins == [["lib", "16792256", "33d9deb105caa7352fa84722720f5ec1859fe1ed4300da6d30ee2699b8bd02f1",
                     "usr/lib/libzenohc.so"]]
    src = (PI / "board-buslibs.sh").read_text()
    assert re.search(r"^lib_size=16792256$", src, re.M)
    assert re.search(r"^lib_sha=33d9deb105caa7352fa84722720f5ec1859fe1ed4300da6d30ee2699b8bd02f1$", src, re.M)


def test_buslibs_check_piped_uses_its_built_in_library_pin(box):
    """pi-check pipes the script, so no pins file is beside it: the library's pin is built in."""
    box.lib.write_bytes(LIB_BYTES)
    env = dict(box.env)
    env.pop("BOARD_BUSLIBS_PINS")
    elsewhere = box.tmp / "home"
    elsewhere.mkdir()
    r = subprocess.run(["sh", "-s", "--", "--check"], input=(PI / "board-buslibs.sh").read_text(), env=env,
                       cwd=elsewhere, capture_output=True, text=True, timeout=60)
    assert r.returncode == 1
    assert "FAILED" in r.stderr and "16792256" in r.stderr     # the stand-in is not the real library


def test_buslibs_never_downloads():
    src = (PI / "board-buslibs.sh").read_text()
    code = "\n".join(l for l in src.splitlines() if not l.lstrip().startswith("#"))
    for word in ("curl", "wget", "http://", "https://", "apt-get update", "git "):
        assert word not in code


# ---------------------------------------------------------------------------- board-wifi.sh

def wifi(box, *args):
    """board-wifi.sh, which never changes a file, calls sudo or prints the password. Its faults are returned too."""
    before = box.snap()
    r = box.run("board-wifi.sh", *args)
    assert PSK not in text(r) and "psk" not in text(r).lower()
    assert box.snap() == before
    box.assert_readonly()
    box.assert_no_leftovers()
    faults = [l for l in r.stdout.splitlines() if l.startswith("board-wifi: FAULT: ")]
    assert r.returncode == (1 if faults else 0), text(r)
    todo = [l for l in r.stdout.splitlines() if "what to do" in l]
    assert len(todo) == (1 if faults else 0)
    if faults:
        assert "robot-pi.yml" in todo[0] and KEYS in todo[0] and "pi/README.md" in todo[0]
    return r, faults


@pytest.mark.parametrize("args", [(), ("--check",)])
def test_wifi_from_a_keyfile_passes(box, args):
    r, faults = wifi(box, *args)
    assert not faults
    assert f"Wi-Fi profile from the keyfile {KEYS}/lab.nmconnection" in r.stdout
    assert f"cloud-init writes no network config (/etc/cloud/cloud.cfg.d/{CLOUD_OFF})" in r.stdout


def test_wifi_from_netplan_is_a_fault(box):
    """A Pi as Raspberry Pi OS sets it up, before any power cut: it works, and the check fails."""
    box.put(f"/etc/netplan/90-NM-{WIFI_UUID}.yaml", NETPLAN_YAML, 0o600)
    (box.root / KEYS.lstrip("/") / "lab.nmconnection").unlink()
    box.profiles(ETH_PROFILE + NETPLAN_PROFILE)
    _, faults = wifi(box, "--check")
    assert len(faults) == 2
    assert "comes from netplan" in faults[0] and f"netplan-NM-{WIFI_UUID}-lab" in faults[0]
    assert "no Wi-Fi profile from a NetworkManager keyfile" in faults[1]


def test_wifi_from_netplan_beside_a_keyfile_is_still_a_fault(box):
    box.profiles(WIFI_PROFILE + NETPLAN_PROFILE)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and "comes from netplan" in faults[0]


def test_wifi_the_card_of_2026_12_30(box):
    """Both netplan files 0 bytes, no Wi-Fi profile at all, nothing that stops cloud-init: every fault is said."""
    for u in ("56ded3d3", "75a1216a"):
        box.put(f"/etc/netplan/90-NM-{u}.yaml", "", 0o600)
    (box.root / KEYS.lstrip("/") / "lab.nmconnection").unlink()
    (box.root / "etc/cloud/cloud.cfg.d" / CLOUD_OFF).unlink()
    box.profiles(ETH_PROFILE)
    _, faults = wifi(box, "--check")
    assert len(faults) == 4
    assert "/etc/netplan/90-NM-56ded3d3.yaml is empty" in faults[0]
    assert "/etc/netplan/90-NM-75a1216a.yaml is empty" in faults[1]
    assert "no Wi-Fi profile from a NetworkManager keyfile" in faults[2]
    assert "cloud-init can write network config" in faults[3]


def test_wifi_an_empty_netplan_file_is_a_fault_on_its_own(box):
    box.put("/etc/netplan/90-NM-75a1216a.yaml", "", 0o600)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and "/etc/netplan/90-NM-75a1216a.yaml is empty" in faults[0]


def test_wifi_an_empty_keyfile_is_a_fault(box):
    box.put(f"{KEYS}/old.nmconnection", "", 0o600)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and f"{KEYS}/old.nmconnection is empty" in faults[0]


def test_wifi_a_netplan_file_for_the_cable_is_no_fault(box):
    box.put("/etc/netplan/50-eth.yaml", "network: {version: 2, ethernets: {eth0: {dhcp4: true}}}\n", 0o600)
    box.profiles(f"75a1216a:802-3-ethernet:{RUN_KEYS}/netplan-eth0.nmconnection\n" + WIFI_PROFILE)
    assert not wifi(box, "--check")[1]


def test_wifi_a_keyfile_name_with_a_colon_spaces_and_a_backslash(box):
    name = f"{KEYS}/the lab: 5\\c GHz.nmconnection"
    box.put(name, "x", 0o600)
    box.profiles(f"{WIFI_UUID}:802-11-wireless:{name}\n")
    r, faults = wifi(box, "--check")
    assert not faults and f"Wi-Fi profile from the keyfile {name}\n" in r.stdout


MEMORY_PROFILE = f"u2:802-11-wireless:{RUN_KEYS}/tlw.nmconnection\n"


def test_wifi_a_profile_in_memory_only_is_not_a_keyfile(box):
    box.profiles(MEMORY_PROFILE, inactive=["u2"])
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and "no Wi-Fi profile from a NetworkManager keyfile" in faults[0]


def test_wifi_in_use_from_memory_is_a_fault_beside_a_keyfile(box):
    """The keyfile is another network's: the one the Pi is on is gone at the next boot."""
    box.profiles(WIFI_PROFILE + MEMORY_PROFILE)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and "in memory only" in faults[0] and "tlw" in faults[0]
    box.profiles(WIFI_PROFILE + MEMORY_PROFILE, inactive=["u2"])
    r, faults = wifi(box, "--check")
    assert not faults and "in memory only, and not in use" in r.stdout


@pytest.mark.parametrize("body,why", [
    ("[connection]\nid=lab\nautoconnect=false\n", "does not connect by itself"),
    ("[wifi]\nmode=ap\n", "its mode is ap"),
    ("[wifi]\nmode=adhoc\n", "its mode is adhoc"),
])
def test_wifi_a_keyfile_that_joins_no_network_does_not_count(box, body, why):
    box.put(f"{KEYS}/other.nmconnection", body, 0o600)
    other = f"u3:802-11-wireless:{KEYS}/other.nmconnection\n"
    box.profiles(other)
    r, faults = wifi(box, "--check")
    assert len(faults) == 1 and "no Wi-Fi profile from a NetworkManager keyfile" in faults[0] and why in r.stdout
    box.profiles(other + WIFI_PROFILE)                      # beside one that does, it does no harm
    assert not wifi(box, "--check")[1]


def test_wifi_a_keyfile_gone_from_the_card_is_a_fault(box):
    (box.root / KEYS.lstrip("/") / "lab.nmconnection").unlink()
    _, faults = wifi(box, "--check")
    assert len(faults) == 2 and "lab.nmconnection is not on the card" in faults[0]


def test_wifi_a_keyfile_emptied_after_it_was_loaded_is_a_fault(box):
    box.put(f"{KEYS}/lab.nmconnection", "", 0o600)
    _, faults = wifi(box, "--check")
    assert len(faults) == 2 and "lab.nmconnection is empty" in faults[0]
    assert "no Wi-Fi profile from a NetworkManager keyfile" in faults[1]


@pytest.mark.parametrize("mode", [0o644, 0o640, 0o660])
def test_wifi_a_keyfile_others_can_read_is_a_fault(box, mode):
    (box.root / KEYS.lstrip("/") / "lab.nmconnection").chmod(mode)
    _, faults = wifi(box, "--check")
    assert len(faults) == 2 and "must be root's with mode 0600" in faults[0] and f"{mode:o} {os.getuid()}" in faults[0]


def test_wifi_a_keyfile_that_is_not_roots_is_a_fault(box):
    box.env["BOARD_WIFI_UID"] = str(os.getuid() + 1)
    _, faults = wifi(box, "--check")
    assert len(faults) == 2 and "must be root's with mode 0600" in faults[0]
    assert "owner=${BOARD_WIFI_UID:-0}\n" in (PI / "board-wifi.sh").read_text()


def test_wifi_a_netplan_file_left_for_the_keyfiles_profile_is_a_fault(box):
    f = box.put(f"/etc/netplan/90-NM-{WIFI_UUID}.yaml", NETPLAN_YAML, 0o600)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and f"/etc/netplan/90-NM-{WIFI_UUID}.yaml is still there" in faults[0]
    f.rename(f.with_name("90-NM-75a1216a-0000-4000-8000-000000000002.yaml"))      # the cable's
    assert not wifi(box, "--check")[1]


def test_wifi_says_what_it_cannot_see():
    head = (PI / "board-wifi.sh").read_text().split("set -eu")[0]
    for word in ("NUL bytes", "another name than 90-NM-<uuid>.yaml", "syntax error", "kernel command line"):
        assert word in head


def test_wifi_without_networkmanager_is_not_a_pass(box):
    box.profiles(None)
    _, faults = wifi(box, "--check")
    assert len(faults) == 1 and "nmcli does not answer" in faults[0]


@pytest.mark.parametrize("files,ok", [
    ({CLOUD_OFF: "network:\n  config: disabled\n"}, True),
    ({CLOUD_OFF: "# ours\nnetwork: { 'config': \"disabled\" }  # off\n"}, True),
    ({CLOUD_OFF: "#network: {config: disabled}\n"}, False),
    ({CLOUD_OFF: "datasource:\n  network:\n    config: disabled\n"}, False),         # not the top-level key
    ({CLOUD_OFF: "network:\n  version: 2\nother:\n  config: disabled\n"}, False),    # not network's config
    ({CLOUD_OFF: ""}, False),                                                         # a power cut's
    ({}, False),
    ({"50-net.cfg": "network: {version: 2}\n", CLOUD_OFF: "network: {config: disabled}\n"}, True),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "network:\n  version: 2\n"}, False),   # the last one wins
    ({CLOUD_OFF + ".bak": "network: {config: disabled}\n"}, False),                   # cloud-init reads *.cfg
    ({CLOUD_OFF: "network: {config:disabled}\n"}, False),                             # one word, not a setting
    ({CLOUD_OFF: "network:\n  config:disabled\n"}, False),
    ({CLOUD_OFF: "network:\n\tconfig: disabled\n"}, False),                           # a tab is no indent
    ({CLOUD_OFF: "network:\n  \tconfig: disabled\n"}, False),
    ({CLOUD_OFF: "network:\n  version: 2\n  x:\n    config: disabled\n"}, False),     # too deep
    ({CLOUD_OFF: "network:\n  x:\n    config: disabled\n  version: 2\n"}, False),
    ({CLOUD_OFF: "network:\n    config: disabled\n  version: 2\n"}, False),           # not YAML
    ({CLOUD_OFF: "network:\n  config: disabled\n    not\n"}, False),                  # "disabled not"
    ({CLOUD_OFF: "network: {config: disabled-not}\n"}, False),
    ({CLOUD_OFF: "network:\n  config: disabled\nnetwork:\n  config: enabled\n"}, False),
    ({CLOUD_OFF: "network:\n  version: 2\n  config: disabled\n"}, True),
    ({CLOUD_OFF: "---\nnetwork:\n\n    # why\n    config: disabled   # off\nusers: []\n"}, True),
    ({CLOUD_OFF: "  network:\n    config: disabled\n"}, True),                        # the whole file indented
    ({CLOUD_OFF: "network: {config: disabled}\r\n"}, True),
    ({CLOUD_OFF: "\"network\": {\"config\": \"disabled\"}\n"}, True),
    ({CLOUD_OFF: "'network':\n  'config': 'disabled'\n"}, True),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "\"network\": {config: enabled}\n"}, False),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "'network':\n  config: enabled\n"}, False),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "  network: {config: enabled}\n"}, False),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "{\n  network: {config: enabled}}\n"}, False),
    ({CLOUD_OFF: "network: {config: disabled}\n", "99-zz.cfg": "networks: 1\nx:\n  network: 2\n"}, True),    # other keys
])
@pytest.mark.parametrize("awk", ["mawk", "gawk"])
def test_wifi_cloud_init_network_config(box, files, ok, awk):
    if not shutil.which(awk):
        pytest.skip(f"{awk} is not installed")
    (box.stub / "bin/awk").symlink_to(shutil.which(awk))
    (box.root / "etc/cloud/cloud.cfg.d" / CLOUD_OFF).unlink()
    for name, body in files.items():
        box.put(f"/etc/cloud/cloud.cfg.d/{name}", body)
    _, faults = wifi(box, "--check")
    assert len(faults) == (0 if ok else 1), faults
    assert ok or "cloud-init" in faults[0]


def test_wifi_cloud_init_disabled_or_absent_is_no_fault(box):
    d = box.root / "etc/cloud"
    (d / "cloud.cfg.d" / CLOUD_OFF).unlink()
    box.put("/etc/cloud/cloud-init.disabled", "")
    r, faults = wifi(box, "--check")
    assert not faults and "cloud-init is disabled" in r.stdout
    d.rename(box.tmp / "cloud-moved-away")
    r, faults = wifi(box, "--check")
    assert not faults and "cloud-init is not installed" in r.stdout


@pytest.mark.skipif(os.geteuid() == 0, reason="root can read every file")
def test_wifi_what_cannot_be_read_is_not_a_pass(box):
    secret = box.put("/etc/cloud/cloud.cfg.d/99-zz.cfg", "network: {version: 2}\n")
    before = box.snap()
    secret.chmod(0)
    r = box.run("board-wifi.sh", "--check")
    assert r.returncode == 1 and "99-zz.cfg cannot be read" in r.stdout
    secret.chmod(0o644)
    netplan = box.put("/etc/netplan/90-NM-x.yaml", "").parent
    netplan.chmod(0)
    r = box.run("board-wifi.sh", "--check")
    netplan.chmod(0o755)
    assert r.returncode == 1 and "/etc/netplan cannot be listed" in r.stdout
    assert before.items() <= box.snap().items()


@pytest.mark.skipif(os.geteuid() == 0, reason="root can read every file")
def test_wifi_reads_no_file_that_holds_the_password(box):
    """The netplan files and keyfiles are root's, 0600 on the Pi: the check must work without opening one."""
    files = [box.root / KEYS.lstrip("/") / "lab.nmconnection", box.put("/etc/netplan/90-NM-x.yaml", NETPLAN_YAML)]
    for f in files:
        f.chmod(0)
    st = box.stub / "bin/stat"                # root's 0600, which here only a mode of 0 can stand for
    st.write_text(f"#!/bin/sh\necho 600 {os.getuid()}\n")
    st.chmod(0o755)
    r = box.run("board-wifi.sh", "--check")
    for f in files:
        f.chmod(0o600)
    assert r.returncode == 0 and r.stderr == "", text(r)


def test_wifi_check_piped_as_pi_check_does(box):
    box.profiles(ETH_PROFILE + NETPLAN_PROFILE)
    r = subprocess.run(["sh", "-s", "--", "--check"], input=(PI / "board-wifi.sh").read_text(), env=box.env,
                       cwd=box.tmp, capture_output=True, text=True, timeout=60)
    assert r.returncode == 1 and r.stderr == ""
    assert r.stdout == box.run("board-wifi.sh", "--check").stdout and "what to do" in r.stdout.splitlines()[-1]


def test_setup_only_checks_the_wifi_and_says_whose_the_fix_is(box):
    box.reboot()
    box.put("/etc/netplan/90-NM-x.yaml", "", 0o600)
    r = box.run("setup.sh", ZENOH_DEB=str(box.deb))
    assert r.returncode == 1
    assert summary(r)[-1].startswith("setup: board-wifi: exit 1 (") and "robot-pi.yml" in summary(r)[-1]
    assert all(l.endswith("(ok)") for l in summary(r)[:-1])
    assert (box.root / "etc/netplan/90-NM-x.yaml").read_bytes() == b""
    assert not [c for c in box.call_log() if c.startswith("sudo") and ("netplan" in c or "NetworkManager" in c or "cloud" in c)]


# ---------------------------------------------------------------------------- setup.sh

def summary(r):
    return [l for l in r.stdout.splitlines() if l.startswith("setup: ")]


def test_setup_runs_all_five_and_summarises(box):
    r = box.run("setup.sh", ZENOH_DEB=str(box.deb))
    lines = summary(r)
    assert lines == [
        "setup: board-uart: exit 2 (reboot needed)",
        "setup: board-journal: exit 0 (ok)",
        "setup: board-time: exit 0 (ok)",
        "setup: board-buslibs: exit 0 (ok)",
        "setup: board-wifi: exit 0 (ok)",
    ], text(r)
    assert r.returncode == 1
    assert [l for l in r.stdout.splitlines() if l.startswith("== ")] == [
        "== board-uart", "== board-journal", "== board-time", "== board-buslibs", "== board-wifi", "== summary"]
    box.reboot()
    box.clear_calls()
    first = box.snap()
    r = box.run("setup.sh", ZENOH_DEB=str(box.deb))
    assert r.returncode == 0, text(r)
    assert all(l.endswith("(ok)") for l in summary(r)) and len(summary(r)) == 5
    assert box.snap() == first
    box.assert_readonly()
    box.assert_no_leftovers()


def test_setup_goes_on_past_a_failure_and_exits_non_zero(box):
    box.reboot()
    r = box.run("setup.sh", ZENOH_DEB=str(box.deb), STUB_PROBE_RC="1")
    assert "setup: board-time: exit 3" in r.stdout
    assert "setup: board-buslibs: exit 0 (ok)" in r.stdout
    assert box.lib.read_bytes() == LIB_BYTES
    assert r.returncode == 1


def test_setup_with_the_placeholder_pin_reports_the_refusal(box):
    box.reboot()
    box.pins.write_text(f"deb  PLACEHOLDER  PLACEHOLDER.deb\nlib  {len(LIB_BYTES)}  {sha(LIB_BYTES)}  usr/lib/libzenohc.so\n")
    r = box.run("setup.sh", ZENOH_DEB=str(box.deb))
    assert "setup: board-buslibs: exit 3 (refused: the .deb pin is the placeholder)" in r.stdout
    assert r.returncode == 1


def test_setup_check_passes_through_and_changes_nothing(box):
    before = box.snap()
    r = box.run("setup.sh", "--check", ZENOH_DEB=str(box.deb))
    assert r.returncode == 1
    assert len(summary(r)) == 5
    assert box.snap() == before
    assert not [c for c in box.call_log() if c.startswith("sudo")]
    box.assert_readonly()


def test_setup_check_on_a_set_up_pi_is_zero(box):
    box.run("setup.sh", ZENOH_DEB=str(box.deb))
    box.reboot()
    box.clear_calls()
    r = box.run("setup.sh", "--check")
    assert r.returncode == 0, text(r)
    box.assert_readonly()


@pytest.mark.parametrize("model", [b"Dell XPS 13\0", b"", None])
def test_setup_refuses_on_a_machine_that_is_not_a_pi(box, model):
    if model is None:
        box.model.unlink()
    else:
        box.model.write_bytes(model)
    before = box.snap()
    r = box.run("setup.sh")
    assert r.returncode == 66
    assert "not a Raspberry Pi" in r.stderr
    assert box.snap() == before
    assert box.call_log() == []
    r = box.run("setup.sh", "--check")
    assert r.returncode == 66


# ---------------------------------------------------------------------------- mk/pi.mk

@pytest.mark.skipif(shutil.which("make") is None, reason="make is not installed")
def test_make_targets_take_their_ssh_options_from_variables():
    base = ["-n", "-f", "mk/pi.mk"]
    ssh = "ssh -i ~/.ssh/biped_ed25519 -o IdentitiesOnly=yes"
    r = run_make(*base, "pi-setup", "PI_HOST=claw@biped.local", f"PI_SSH={ssh}", "ZENOH_DEB=/tmp/x/" + DEB_NAME)
    assert r.returncode == 0, r.stderr
    out = r.stdout
    assert f"{ssh} claw@biped.local 'mkdir -p biped/pi'" in out
    assert f"rsync -rlpc --exclude __pycache__ -e '{ssh}' --delete pi/ claw@biped.local:biped/pi/" in out
    assert f"'/tmp/x/{DEB_NAME}' claw@biped.local:biped/debs/" in out
    assert f"ZENOH_DEB=biped/debs/{DEB_NAME} sh biped/pi/setup.sh" in out
    r = run_make(*base, "pi-setup")
    assert "ssh biped.local 'sh biped/pi/setup.sh'" in r.stdout and "ZENOH_DEB" not in r.stdout
    r = run_make(*base, "pi-check")
    assert "sh -s -- --check" in r.stdout and "uart journal time buslibs wifi" in r.stdout
    assert "sudo" not in r.stdout
