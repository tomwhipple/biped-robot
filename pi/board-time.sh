#!/bin/sh
# The Pi's clock from the lab server, run ON THE PI: by pi/setup.sh, or alone with `make pi-setup`.
#
# Why. Raspberry Pi OS follows Debian's NTP pool; every lab machine takes its time from the lab server,
# mira (robo-control plan.md section 2, Time; robo-control#44), so that the robot's records and the
# lab's share one clock. systemd-timesyncd, the Pi's own NTP client, reads the drop-in
# pi/timesyncd-lab.conf, installed as /etc/systemd/timesyncd.conf.d/50-lab.conf: the lab server's LAN
# address, then its Tailnet address, and no public fallback.
#
# The guard. A Pi pointed at a server that does not serve time would have no time source. So the drop-in
# is installed only when systemd-timesyncd is the Pi's NTP client (enabled; a Pi running chrony or ntpd
# is left alone) and the lab server answers an SNTP query with synchronised time (leap indicator not 3,
# stratum 1 to 15). Otherwise nothing is changed, the reason is said, and the exit status says which.
#
# Usage: board-time.sh           set up and report: install the drop-in where it differs (when the guard
#                                allows), restart systemd-timesyncd, then report
#        board-time.sh --check   report only; no sudo, no network query, no change: whether the drop-in
#                                is installed, the server in use and whether the clock is synchronised
# Sudo is used only for mkdir -p and install of the drop-in and for restarting systemd-timesyncd.
# The drop-in is installed from pi/timesyncd-lab.conf beside this script; --check does not need that
# file (it compares with the two settings below), so it can be piped over ssh.
#
# Exit status: 0 the drop-in is installed and matches (the report says whether the clock is
# synchronised yet: it is within seconds of a restart); 1 not installed, or it differs, or the install
# did not take; 2 systemd-timesyncd is not enabled, so it is not the Pi's NTP client: nothing changed;
# 3 the lab server did not answer with synchronised time: nothing changed (set-up mode only; --check
# sends no query); 64 unknown argument or more than one argument.
#
# Environment, for the test (tests/test_pi_setup.py) only: BOARD_TIME_DROPIN_DIR (default
# /etc/systemd/timesyncd.conf.d), BOARD_TIME_CONF (default timesyncd-lab.conf beside this script),
# BOARD_TIME_SERVER (default 192.168.2.5, the lab server's LAN address), BOARD_TIME_PROBE (a command run
# by sh -c with the server as $1 in place of the python SNTP probe; its exit status is the answer).
set -eu

dirdrop=${BOARD_TIME_DROPIN_DIR:-/etc/systemd/timesyncd.conf.d}
dropin=$dirdrop/50-lab.conf
src=${BOARD_TIME_CONF:-$(dirname "$0")/timesyncd-lab.conf}
server=${BOARD_TIME_SERVER:-192.168.2.5}
# What pi/timesyncd-lab.conf says apart from its comments (a test keeps the two equal).
wanted='[Time]
NTP=192.168.2.5 100.105.166.4
FallbackNTP='

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-time.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-time.sh [--check]" >&2; exit 64; }

# The lab server serves time when it answers an SNTP client request with a leap indicator other than 3
# (alarm: not synchronised) and a stratum from 1 to 15.
serves_time() {
  if [ -n "${BOARD_TIME_PROBE:-}" ]; then
    sh -c "$BOARD_TIME_PROBE" probe "$1" >/dev/null 2>&1
  else
    python3 -c 'import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(2)
try:
    s.sendto(b"\x23" + 47 * b"\0", (sys.argv[1], 123))
    d = s.recvfrom(48)[0]
except OSError:
    sys.exit(1)
sys.exit(0 if len(d) >= 48 and d[0] >> 6 != 3 and 1 <= d[1] <= 15 else 1)' "$1" >/dev/null 2>&1
  fi
}

# 0 when the installed drop-in says what we want, comments and blank lines ignored.
matches() {
  [ -f "$dropin" ] && [ "$(awk '!/^#/ && NF' "$dropin")" = "$wanted" ]
}

report_clock() {
  echo "board-time: clock synchronised: $(timedatectl show -P NTPSynchronized 2>/dev/null || echo unknown)"
  echo "board-time: server in use: $(timedatectl show-timesync -P ServerName 2>/dev/null || true)"
}

if ! systemctl is-enabled --quiet systemd-timesyncd 2>/dev/null; then
  echo "board-time: systemd-timesyncd is not this Pi's NTP client (not enabled); nothing changed: point its client at the lab server by hand" >&2
  report_clock
  exit 2
fi

if matches; then
  echo "board-time: $dropin is installed and matches"
  report_clock
  exit 0
fi

if [ -f "$dropin" ]; then
  echo "board-time: $dropin differs from what pi/board-time.sh wants"
else
  echo "board-time: $dropin is missing; the clock follows Debian's NTP pool, not the lab server"
fi
if [ "$check" = 1 ]; then
  if [ ! -f "$dropin" ]; then
    sync=$(timedatectl show -P NTPSynchronized 2>/dev/null || echo unknown)
    case "$sync" in yes) sync="is synchronised" ;; no) sync="is NOT synchronised" ;; *) sync="may or may not be synchronised" ;; esac
    echo "board-time: why: set-up installs it only once the lab server answers with synchronised time (tomwhipple/robo-control#44), and make pi-setup then installs it; meanwhile the clock $sync from the server in use ($(timedatectl show-timesync -P ServerName 2>/dev/null || echo unknown))"
  fi
  report_clock
  exit 1
fi

if ! serves_time "$server"; then
  echo "board-time: $server does not answer with synchronised time yet; nothing changed, the Pi keeps its NTP servers" >&2
  report_clock
  exit 3
fi
if [ ! -f "$src" ]; then
  echo "board-time: no $src to install" >&2
  exit 1
fi
sudo mkdir -p "$dirdrop" || echo "board-time: could not make $dirdrop" >&2
sudo install -m 644 "$src" "$dropin" || echo "board-time: could not install $dropin" >&2
sudo systemctl restart systemd-timesyncd || echo "board-time: could not restart systemd-timesyncd" >&2
if matches; then
  echo "board-time: installed $dropin ($server answers with synchronised time)"
  report_clock
  exit 0
fi
echo "board-time: $dropin did not take" >&2
report_clock
exit 1
