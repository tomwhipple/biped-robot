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
# What it reads: file names, sizes, modes and owners, cloud-init's settings, and from nmcli each profile's
# UUID, type, file, whether it connects by itself and whether it is active, and a Wi-Fi profile's mode. It
# never opens a netplan file or a keyfile (root 0600, they hold the Wi-Fi password) and never asks nmcli for a
# secret, so no password can be in what it prints. No sudo.
#
# What it therefore cannot see:
#   - a keyfile whose size is right and whose content is not (filled with NUL bytes, as a power cut can also
#     leave a file, or cut short): NetworkManager still has the profile it loaded, until the next boot;
#   - Wi-Fi in a netplan file of another name than 90-NM-<uuid>.yaml that NetworkManager has not loaded.
# What it does not look at:
#   - a cloud-init settings file with a YAML syntax error anywhere in it: cloud-init then ignores the whole
#     file, and this script, which reads only the `network:` key, may still take it as said;
#   - the kernel command line, where cloud-init=disabled turns cloud-init off and network-config=... sets or
#     disables its network config.
#
# Usage: board-wifi.sh [--check]   report only, either way
#
# Exit status: 0 the Wi-Fi comes from a NetworkManager keyfile that is on the card (not empty, root's, 0600),
# connects by itself and is not an access point; no Wi-Fi comes from netplan, and no active one is in memory
# only; no netplan file or keyfile is empty; and cloud-init writes no network config. 1 any of these does not
# hold or cannot be told; 64 unknown argument or more than one argument.
#
# Environment, for the test (tests/test_pi_setup.py) only: BOARD_WIFI_ROOT (a directory in place of /),
# BOARD_WIFI_UID (the owner a keyfile must have; default 0, root).
set -eu

root=${BOARD_WIFI_ROOT:-}
owner=${BOARD_WIFI_UID:-0}
keydir=/etc/NetworkManager/system-connections
clouddir=/etc/cloud
offname=99-robot-no-network-config.cfg

case "${1:-}" in
  ""|--check) ;;
  *) echo "usage: board-wifi.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-wifi.sh [--check]" >&2; exit 64; }

bad=0
# printf, not echo: a file name may hold a backslash, which dash's echo interprets.
say() { printf 'board-wifi: %s\n' "$*"; }
fault() {
  say "FAULT: $*"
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
# The program is asked in an English UTF-8 locale: "yes" and "no", and file names as they are. </dev/null:
# when this script is piped to sh over ssh, stdin is the script.
nm() { LC_ALL=C.UTF-8 nmcli -e no -g "$@" </dev/null 2>/dev/null; }

# Whether the keyfile $1 is on the card as NetworkManager will take it at the next boot; says what is wrong.
on_card() {
  if [ ! -e "$root$1" ]; then
    fault "the keyfile $1 is not on the card: NetworkManager has it in memory only, until the next boot"
    return 1
  fi
  [ -s "$root$1" ] || return 1          # said above
  st=$(stat -L -c '%a %u' "$root$1" 2>/dev/null) || st=unknown
  [ "$st" = "600 $owner" ] && return 0
  fault "the keyfile $1 must be root's with mode 0600 (mode and owner's uid: $st): NetworkManager loads no keyfile that others can read or own"
  return 1
}

# UUID:TYPE:AUTOCONNECT:ACTIVE:FILENAME, the file last and unescaped: only a file name may hold a colon.
if profiles=$(nm UUID,TYPE,AUTOCONNECT,ACTIVE,FILENAME connection show); then
  keyfiles=0
  while IFS=: read -r uuid type auto active f; do
    [ "$type" = 802-11-wireless ] || continue
    case "$f" in
      "$keydir"/*) ;;
      */netplan-*|/etc/netplan/*|/run/netplan/*)
        fault "a Wi-Fi profile comes from netplan ($f): NetworkManager rewrites its netplan file at every start, and a power cut then empties it"
        continue ;;
      *)
        if [ "$active" = no ]; then
          say "a Wi-Fi profile that is in memory only, and not in use: $f"
        else
          fault "the Wi-Fi in use is in memory only ($f): it is gone at the next boot"
        fi
        continue ;;
    esac
    for y in "$root/etc/netplan/90-NM-$uuid"*.yaml; do
      [ ! -e "$y" ] || fault "${y#"$root"} is still there for the Wi-Fi profile of $f: netplan gives NetworkManager the same profile again at the next boot"
    done
    on_card "$f" || continue
    if [ "$auto" != yes ]; then
      say "the keyfile $f does not connect by itself (autoconnect is off), so it does not count"
      continue
    fi
    mode=$(nm 802-11-wireless.mode connection show uuid "$uuid") || mode=unknown
    case "$mode" in
      infrastructure|"")
        keyfiles=$((keyfiles + 1))
        say "Wi-Fi profile from the keyfile $f" ;;
      *)
        say "the keyfile $f joins no network (its mode is $mode), so it does not count" ;;
    esac
  done <<EOF
$profiles
EOF
  [ "$keyfiles" -gt 0 ] || fault "no Wi-Fi profile from a NetworkManager keyfile in $keydir that joins a network by itself"
else
  fault "nmcli does not answer (is NetworkManager running?): where the Wi-Fi profile comes from is not known"
fi

# --- cloud-init: may it write network config? ---
# Prints "disabled" or "set" when a cloud-init settings file has a top-level `network` key, else nothing.
# The key is looked for loosely and "disabled" taken strictly, so what this does not understand is "set", a
# fault. "disabled" is `network: {config: disabled}` on one line, or `config: disabled` at the first level
# under `network:`, indented with spaces; quotes round a key or the value are taken, and YAML's space after
# the colon is needed (`config:disabled` is one word, not a setting).
network_setting() {
  awk '
    { sub(/\r$/, ""); sub(/(^|[ \t])#.*$/, ""); sub(/[ \t]+$/, "") }
    /^$/ || /^%/ || /^---$/ { next }
    !seen { seen = 1; match($0, /^ */); base = RLENGTH }         # the whole file may be indented
    { line = $0; match(line, /^ */); ind = RLENGTH
      if (ind >= base) { line = substr(line, base + 1); ind -= base } }
    ind == 0 && line ~ /^[{]/ { flow = 1 }                       # the file is one {...}: not taken apart
    flow { if (line ~ /network/) { found = 1; off = 0 } next }
    ind == 0 && line ~ /^(network|"network"|\047network\047)[ \t]*:/ {
      found = 1; off = 0; level = 0; last = 0
      rest = line; sub(/^[^:]*:/, "", rest)
      inside = (rest == "")
      if (rest ~ /^ +[{] *(config|"config"|\047config\047) *: +(disabled|"disabled"|\047disabled\047) *[}]$/) off = 1
      next
    }
    ind == 0 && line !~ /^\t/ { inside = 0 }
    !inside { next }
    line ~ /^ *\t/ { off = 0; inside = 0; next }                 # YAML takes no tab as indent
    { if (!level) level = ind
      if (ind == level) {
        last = (line ~ /^ *(config|"config"|\047config\047) *:/)
        if (last) off = (line ~ /^ *(config|"config"|\047config\047) *: +(disabled|"disabled"|\047disabled\047)$/)
      } else if (ind < level || last) { off = 0; if (ind < level) inside = 0 }
    }
    END { if (found) print (off ? "disabled" : "set") }
  ' "$1"
}

if [ ! -d "$root$clouddir" ]; then
  say "cloud-init is not installed"
elif [ -e "$root$clouddir/cloud-init.disabled" ]; then
  say "cloud-init is disabled ($clouddir/cloud-init.disabled)"
else
  # cloud-init reads cloud.cfg, then cloud.cfg.d/*.cfg in the C locale's order, and a later file's keys win.
  # Here the last file with a `network` key decides, even where cloud-init would merge it with an earlier
  # "disabled": a fault said too often, not too seldom. A file this login cannot read may say either, so it
  # counts as not known until a later one says.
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
    disabled) say "cloud-init writes no network config ($from)" ;;
    unread) fault "$from cannot be read by $(id -un): whether cloud-init writes network config is not known" ;;
    set) fault "cloud-init may write network config ($from has a network key that is not '{config: disabled}'), which puts the Wi-Fi back into netplan" ;;
    *) fault "cloud-init can write network config (no file in $clouddir/cloud.cfg.d says 'network: {config: disabled}'), which puts the Wi-Fi back into netplan" ;;
  esac
fi

if [ "$bad" = 0 ]; then
  say "the Wi-Fi profile survives a power cut"
  exit 0
fi
say "what to do, while the Pi is still on the network: run Tom's Ansible play robot-pi.yml against it (~/ansible on his machine, not in this repo). It moves the Wi-Fi to a keyfile in $keydir (root, 0600), moves the netplan files away and writes $clouddir/cloud.cfg.d/$offname. make pi-setup does not fix this. A Pi that is already off the network needs the same done on its SD card: pi/README.md, The Wi-Fi profile"
exit 1
