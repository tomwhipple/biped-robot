"""schematic netlist -> place (gen_pcb) -> DSN -> Freerouting -> session import + pours -> DRC.
usage: python3 tools/route.py <work dir>   (from pcb/power-lite; KiCad 10 and Freerouting 2.5.0)

Freerouting is the jar in $FREEROUTING_JAR, run by $JAVA (Java 25 or later). Its analytics are on by default and
send the command line, host details and a per-install ID, so every run passes the switches that turn them off and
keep its settings and logs in the work dir (FREEROUTING_PRIVACY), on every platform. On Linux it runs only inside
a bwrap sandbox with no network and /run hidden (systemd-resolved's socket there resolves names from inside a bare
network namespace), and only the reviewed jar (tomwhipple/biped-robot#385, the dependency review of 2026-12-07);
without bwrap it refuses to run."""
import collections
import hashlib
import os
import platform
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJ = HERE.parent
WORK = Path(sys.argv[1]).resolve()
WORK.mkdir(parents=True, exist_ok=True)
LINUX = platform.system() == "Linux"
# KiCad's python (with pcbnew) and kicad-cli; $KICAD_PYTHON and $KICAD_CLI override
KPY = os.environ.get("KICAD_PYTHON", "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3")
KCLI = os.environ.get("KICAD_CLI", "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
FR_HOME = Path.home() / ".local/share/freerouting"   # where the reviewed jar and JRE are installed on Linux
JAVA = os.environ.get("JAVA", str(FR_HOME / "jre-25/usr/lib/jvm/java-25-openjdk-amd64/bin/java") if LINUX
                      else "/opt/homebrew/opt/openjdk/bin/java")
JAR = os.environ.get("FREEROUTING_JAR", str(FR_HOME / "freerouting-2.5.0.jar") if LINUX else "")
JAR_SHA256 = "f6f51bb02245e8e717f9359bd260cc9c5c0b1bc0acc8b7cb2cd5b8ffeb5de3c7"   # freerouting-2.5.0.jar, reviewed
BOARD = str(PROJ / "power-lite.kicad_pcb")
FREEROUTING_PRIVACY = ["--usage_and_diagnostic_data.disable_analytics=true", "--profile.allow_telemetry=false",
                       "--logging.file.enabled=false", f"--user_data_path={WORK / 'freerouting-userdata'}"]
# the jar's update check (api.github.com) cannot be switched off: point it at a dead proxy; no hsperfdata in /tmp
JVM_OPTS = ["-XX:-UsePerfData", "-Djava.awt.headless=true", "-Dhttps.proxyHost=127.0.0.1", "-Dhttps.proxyPort=9",
            "-Dhttp.proxyHost=127.0.0.1", "-Dhttp.proxyPort=9"]


def freerouting(args):
    """The command that runs Freerouting with <args>: the privacy switches always, and on Linux the reviewed jar
    inside an offline bwrap sandbox that can write only the work dir."""
    cmd = [JAVA, *JVM_OPTS, "-jar", JAR, *FREEROUTING_PRIVACY, *args]
    if not LINUX:
        return cmd
    bwrap = shutil.which("bwrap")
    if not bwrap:
        sys.exit("route.py: bwrap not found; Freerouting runs only offline, inside bwrap (--unshare-net)")
    return [bwrap, "--ro-bind", "/", "/", "--dev", "/dev", "--proc", "/proc", "--tmpfs", "/tmp", "--tmpfs", "/run",
            "--bind", WORK, WORK, "--unshare-net", "--die-with-parent", "--setenv", "HOME", WORK,
            "--chdir", WORK, *cmd]


if not JAR:
    sys.exit("route.py: set FREEROUTING_JAR to the Freerouting 2.5.0 jar")
if LINUX:
    got = hashlib.sha256(Path(JAR).read_bytes()).hexdigest()
    if got != JAR_SHA256:
        sys.exit(f"route.py: {JAR} is not the reviewed freerouting-2.5.0.jar (sha256 {got})")


def run(cmd, log=None):
    r = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    out = "\n".join(line for line in (r.stdout + r.stderr).splitlines()
                    if "assert" not in line.lower() and "Fontconfig" not in line)
    if log:
        Path(log).write_text(out)
    if r.returncode:
        sys.exit(f"FAILED {cmd[:2]}\n{out[-3000:]}")
    return out


net = WORK / "power-lite.net"
run([KCLI, "sch", "export", "netlist", "-o", net, PROJ / "power-lite.kicad_sch"])
print(run([sys.executable, HERE / "netcheck.py", net]))
print(run([KPY, HERE / "gen_pcb.py", net]))
print(run([KPY, HERE / "export_dsn.py", BOARD, WORK / "power-lite.dsn"]))
best = None
for i, extra in enumerate((["-mp", "60"], ["-mp", "100", "-is", "random"], ["-mp", "100", "-is", "sequential"])):
    ses = WORK / f"try{i}.ses"
    fr = run(freerouting(["-de", WORK / "power-lite.dsn", "-do", ses, "--gui.enabled=false"] + extra),
             log=WORK / f"try{i}.log")
    unrouted = sorted({ln.strip() for ln in fr.splitlines() if "->" in ln and ln.strip().startswith("-")})
    print(f"freerouting try {i} {' '.join(extra)}: unrouted {unrouted or 'none'}")
    if best is None or len(unrouted) < len(best[1]):
        best = (ses, unrouted)
    if not unrouted:
        break
print(run([KPY, HERE / "post_pcb.py", BOARD, best[0]]))
print(run([sys.executable, HERE / "netcheck.py", "--keys", BOARD]))
run([KCLI, "pcb", "drc", "--severity-all", "--schematic-parity", "-o", WORK / "drc.rpt", BOARD])
rpt = (WORK / "drc.rpt").read_text()
print("DRC:", dict(collections.Counter(re.findall(r"^\[(\w+)\]", rpt, re.M))))
print("\n".join(line for line in rpt.splitlines() if "**" in line))
