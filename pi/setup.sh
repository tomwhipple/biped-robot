#!/bin/sh
# Sets up the biped's Pi from this repo, run ON THE PI: by `make pi-setup` (which copies pi/ to the Pi
# first), or alone as `sh ~/biped/pi/setup.sh`. See pi/README.md.
#
# It runs the four set-up scripts in a fixed order, each one idempotent: board-uart.sh (the header UART,
# the link to the ESP32 control board), board-journal.sh (the journal kept on the SD card),
# board-time.sh (the clock from the lab server) and board-buslibs.sh (libprotobuf32t64 and libzenohc;
# ZENOH_DEB names the reviewed .deb). Last it runs board-wifi.sh, which only checks that the Wi-Fi profile
# survives a power cut: the fix is Tom's Ansible play. It goes on past one that fails, prints one summary
# line per script and exits non-zero if any did not finish set up.
#
# Usage: setup.sh           set up every item and report
#        setup.sh --check   every script's --check: report only, nothing changes
# It refuses, before anything changes, on a machine that is not a Raspberry Pi (/proc/device-tree/model
# says so): these scripts edit /boot/firmware and the system's services.
#
# Exit status: 0 every script exited 0; 1 at least one did not; 64 unknown argument; 66 not a Raspberry
# Pi. A script's own exit status is in its summary line (board-uart: 2 is "reboot needed"; board-time:
# 2 and 3 are "systemd-timesyncd is not the NTP client" and "the lab server does not answer"; board-buslibs:
# 3 is "refused: the .deb pin is the placeholder").
#
# Environment, for the test (tests/test_pi_setup.py) only: SETUP_MODEL_FILE (default
# /proc/device-tree/model).
set -eu

here=$(dirname "$0")
model_file=${SETUP_MODEL_FILE:-/proc/device-tree/model}

mode=
case "${1:-}" in
  "") ;;
  --check) mode=--check ;;
  *) echo "usage: setup.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: setup.sh [--check]" >&2; exit 64; }

if ! tr -d '\0' < "$model_file" 2>/dev/null | grep -q 'Raspberry Pi'; then
  echo "setup: this machine is not a Raspberry Pi ($model_file does not say so); nothing changed" >&2
  exit 66
fi

failed=0
summary=
for s in board-uart board-journal board-time board-buslibs board-wifi; do
  echo "== $s"
  rc=0
  if [ -n "$mode" ]; then
    sh "$here/$s.sh" "$mode" || rc=$?
  else
    sh "$here/$s.sh" || rc=$?
  fi
  case "$rc" in
    0) note=ok ;;
    *)
      failed=1
      case "$s:$rc" in
        board-uart:1) note="not set up" ;;
        board-uart:2) note="reboot needed" ;;
        board-time:2) note="systemd-timesyncd is not the NTP client; nothing changed" ;;
        board-time:3) note="the lab server does not answer with synchronised time; nothing changed" ;;
        board-buslibs:3) note="refused: the .deb pin is the placeholder" ;;
        board-wifi:1) note="a power cut can lose the Wi-Fi; only checked here, Tom's Ansible play robot-pi.yml fixes it" ;;
        *) note="not set up" ;;
      esac ;;
  esac
  summary="$summary$s: exit $rc ($note)
"
done

echo "== summary"
printf '%s' "$summary" | sed 's/^/setup: /'
exit "$failed"
