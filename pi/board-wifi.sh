#!/bin/sh
# Whether the Pi's Wi-Fi profile survives a power cut, run ON THE PI: by pi/setup.sh, or by
# `make pi-check`. It only checks, with and without --check: nothing here changes the Pi.
#
# Why. Raspberry Pi OS keeps the Wi-Fi in netplan, and NetworkManager rewrites its netplan files
# (/etc/netplan/90-NM-<uuid>.yaml) at every start. The robot is switched off at its battery switch, and a
# power cut before that write has reached the card leaves the file empty: the Pi then has no Wi-Fi profile
# and never joins the network again (2026-12-30, tomwhipple/biped-robot#87; the rover, 2026-12-14). A
# NetworkManager keyfile in /etc/NetworkManager/system-connections is written only when the profile
# changes. cloud-init must not write network config, or it puts a netplan file back.
#
# Who fixes it: Tom's Ansible play, robot-pi.yml, which is not in this repo. It moves the Wi-Fi to a
# keyfile, moves the netplan files away and turns cloud-init's network config off. This script says what is
# wrong and names the play; it does not do the play's work.
#
# What it reads: file names, sizes, cloud-init's settings, and from nmcli each profile's UUID, type and
# file. It never opens a netplan file or a keyfile (root 0600, they hold the Wi-Fi password) and never
# asks nmcli for a secret, so no password can be in what it prints. No sudo.
#
# Usage: board-wifi.sh [--check]   report only, either way
#
# Exit status: 0 the Wi-Fi comes from a NetworkManager keyfile, no Wi-Fi from netplan, no empty netplan file
# or keyfile, and cloud-init writes no network config; 1 any of these does not hold or cannot be told;
# 64 unknown argument or more than one argument.
#
# Environment, for the test (tests/test_pi_setup.py) only: BOARD_WIFI_ROOT (a directory in place of /).
set -eu

root=${BOARD_WIFI_ROOT:-}
keydir=/etc/NetworkManager/system-connections
clouddir=/etc/cloud
offname=99-robot-no-network-config.cfg

case "${1:-}" in
  ""|--check) ;;
  *) echo "usage: board-wifi.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-wifi.sh [--check]" >&2; exit 64; }

bad=0
fault() {
  echo "board-wifi: FAULT: $*"
  bad=1
}

# --- empty files: what a power cut during NetworkManager's write leaves ---
for d in /etc/netplan /run/netplan "$keydir"; do
  [ -d "$root$d" ] || continue
  if [ ! -r "$root$d" ] || [ ! -x "$root$d" ]; then
    fault "$d cannot be listed by $(id -un): whether a file in it is empty is not known"
    continue
  fi
  for f in "$root$d"/*; do
    if [ ! -f "$f" ] || [ -s "$f" ]; then continue; fi
    fault "${f#"$root"} is empty (0 bytes): power was cut while it was being written, and its profile is gone"
  done
done

# --- the Wi-Fi profiles NetworkManager has, and the file each comes from ---
# UUID:TYPE:FILENAME, the file last and unescaped: a UUID and a type hold no colon, a file name may.
# (</dev/null: when this script is piped to sh over ssh, stdin is the script.)
if profiles=$(nmcli -e no -g UUID,TYPE,FILENAME connection show </dev/null 2>/dev/null); then
  wifi=$(printf '%s\n' "$profiles" | sed -n 's/^[^:]*:802-11-wireless://p')
  keyfiles=0
  while IFS= read -r f; do
    [ -n "$f" ] || continue
    case "$f" in
      "$keydir"/*)
        keyfiles=$((keyfiles + 1))
        echo "board-wifi: Wi-Fi profile from the keyfile $f" ;;
      */netplan-*|/etc/netplan/*|/run/netplan/*)
        fault "a Wi-Fi profile comes from netplan ($f): NetworkManager rewrites its netplan file at every start, and a power cut then empties it" ;;
      *)
        echo "board-wifi: a Wi-Fi profile that is not kept on the card: $f" ;;
    esac
  done <<EOF
$wifi
EOF
  [ "$keyfiles" -gt 0 ] || fault "no Wi-Fi profile from a NetworkManager keyfile in $keydir"
else
  fault "nmcli does not answer (is NetworkManager running?): where the Wi-Fi profile comes from is not known"
fi

# --- cloud-init: may it write network config? ---
# Prints "disabled" or "set" when a cloud-init settings file has a top-level `network:`, else nothing. Both
# YAML spellings of `network: {config: disabled}` count, on one line or on two.
network_setting() {
  awk '
    { sub(/\r$/, ""); sub(/(^|[ \t])#.*$/, "") }
    /^[ \t]*$/ { next }
    /^network[ \t]*:/ {
      found = 1; inside = 1; off = 0
      rest = $0; sub(/^network[ \t]*:/, "", rest); gsub(/["\047 \t]/, "", rest)
      if (rest == "{config:disabled}") off = 1
      next
    }
    /^[^ \t]/ { inside = 0 }
    inside {
      line = $0; gsub(/["\047 \t]/, "", line)
      if (line == "config:disabled") off = 1
    }
    END { if (found) print (off ? "disabled" : "set") }
  ' "$1"
}

if [ ! -d "$root$clouddir" ]; then
  echo "board-wifi: cloud-init is not installed"
elif [ -e "$root$clouddir/cloud-init.disabled" ]; then
  echo "board-wifi: cloud-init is disabled ($clouddir/cloud-init.disabled)"
else
  # cloud-init reads cloud.cfg, then cloud.cfg.d/*.cfg in the C locale's order; the last one that says wins.
  # A file this login cannot read may say either, so it counts as not known until a later one says.
  setting=
  from=
  LC_ALL=C
  export LC_ALL
  for f in "$root$clouddir/cloud.cfg" "$root$clouddir"/cloud.cfg.d/*.cfg; do
    [ -f "$f" ] || continue
    if [ -r "$f" ]; then s=$(network_setting "$f"); else s=unread; fi
    if [ -n "$s" ]; then
      setting=$s
      from=${f#"$root"}
    fi
  done
  case "$setting" in
    disabled) echo "board-wifi: cloud-init writes no network config ($from)" ;;
    unread) fault "$from cannot be read by $(id -un): whether cloud-init writes network config is not known" ;;
    set) fault "cloud-init writes network config ($from sets it), which puts the Wi-Fi back into netplan" ;;
    *) fault "cloud-init can write network config (no file in $clouddir/cloud.cfg.d says 'network: {config: disabled}'), which puts the Wi-Fi back into netplan" ;;
  esac
fi

if [ "$bad" = 0 ]; then
  echo "board-wifi: the Wi-Fi profile survives a power cut"
  exit 0
fi
echo "board-wifi: what to do, while the Pi is still on the network: run Tom's Ansible play robot-pi.yml against it (~/ansible on his machine, not in this repo). It moves the Wi-Fi to a keyfile in $keydir (root, 0600), moves the netplan files away and writes $clouddir/cloud.cfg.d/$offname. make pi-setup does not fix this. A Pi that is already off the network needs the same done on its SD card: pi/README.md, The Wi-Fi profile"
exit 1
