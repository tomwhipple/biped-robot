#!/bin/sh
# The Pi's header UART (GPIO14 and GPIO15, header pins 8 and 10, /dev/serial0) as the link to the ESP32
# control board's UART0, which is the firmware's command line: 115200 8N1. Run ON THE PI: by
# pi/setup.sh, or alone with `make pi-setup`.
#
# Why. Raspberry Pi OS puts the Linux serial console on that UART (console=serial0,115200 in
# /boot/firmware/cmdline.txt). With the control board on the header, the Pi's boot messages and its login
# prompt would be typed into the firmware's command line. So this script:
#   * removes any console=serial0, console=ttyAMA0 and console=ttyS0 token from cmdline.txt (one line;
#     every other token stays, console=tty1 included, and the line keeps its single trailing newline);
#   * makes sure no getty runs on the port: serial-getty@ttyS0 and serial-getty@ttyAMA0 are disabled
#     and stopped. They are disabled and inactive on a Pi whose console token the generator has not
#     turned into one, and are only stopped and disabled here when they are not. They are not masked:
#     the console token is what starts them, and the token is gone from cmdline.txt, which this script
#     keeps true on every run;
#   * puts enable_uart=1 and dtoverlay=disable-bt in config.txt, once each, in the scope of the final
#     [all] section (a line that sits in another section, such as [pi5], does not count, because it does
#     not apply to this Pi). disable-bt gives GPIO14 and GPIO15 to the PL011 (/dev/ttyAMA0, which
#     /dev/serial0 then points at), whose baud rate does not follow the core clock; without it they are
#     the mini UART (ttyS0), whose baud rate does. Bluetooth is not used on the robot. A line already
#     present is never added again and no other line is touched; where the file's last section is not
#     [all] (or there is none), a new [all] section is appended with the missing lines;
#   * reports whether /dev/serial0's group is dialout and whether the robot account is in it. That is
#     the daemon's way to open the port, and the account is the lab's Ansible play's job: this only
#     reports.
#
# Before it first changes cmdline.txt or config.txt, the script keeps the original beside it, as
# cmdline.txt.pre-board-uart and config.txt.pre-board-uart (written once, never overwritten, and the
# report says so). If the Pi does not boot, copy those two files back over the originals (pi/README.md).
#
# All of this takes effect at the next boot. The report says two things separately: what the files say,
# and what the running system has (/proc/cmdline names no serial console; /dev/serial0 exists and is
# ttyAMA0). When the files are right and the running system is not, it says "reboot needed".
#
# Usage: board-uart.sh           set up and report
#        board-uart.sh --check   report only; no sudo, no change, no file written
# Sudo is used only to write cmdline.txt and config.txt where they are not writable, and for
# systemctl disable / stop on a getty that is enabled or running.
#
# Exit status: 0 set up and live; 1 not set up (a file lacks something, or a getty is still enabled or
# running; in set-up mode: the set-up did not take); 2 set up but a reboot is needed; 64 unknown argument.
#
# Environment, for the test (tests/test_pi_setup.py) only: BOARD_UART_CMDLINE (default
# /boot/firmware/cmdline.txt), BOARD_UART_CONFIG (default /boot/firmware/config.txt),
# BOARD_UART_PROC_CMDLINE (default /proc/cmdline), BOARD_UART_DEV (default /dev/serial0),
# BOARD_UART_GROUP (default dialout), BOARD_UART_ROBOT (default robot).
set -eu

cmdline=${BOARD_UART_CMDLINE:-/boot/firmware/cmdline.txt}
cfg=${BOARD_UART_CONFIG:-/boot/firmware/config.txt}
proccmd=${BOARD_UART_PROC_CMDLINE:-/proc/cmdline}
dev=${BOARD_UART_DEV:-/dev/serial0}
group=${BOARD_UART_GROUP:-dialout}
robot=${BOARD_UART_ROBOT:-robot}
gettys="serial-getty@ttyS0.service serial-getty@ttyAMA0.service"
console_re='^console=(serial0|ttyAMA0|ttyS0)(,.*)?$'
wanted_lines="enable_uart=1 dtoverlay=disable-bt"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-uart.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-uart.sh [--check]" >&2; exit 64; }

tmp=
if [ "$check" = 0 ]; then
  tmp=$(mktemp)
  # removed when the script ends, however it ends
  trap 'rm -f "$tmp"' EXIT
fi

# True where the file can be written without sudo.
writable() {
  if [ -e "$1" ]; then [ -w "$1" ]; else [ -w "$(dirname "$1")" ]; fi
}

# Replaces the file $1 with the contents of $2, through sudo where it is not writable.
put_file() {
  if writable "$1"; then cat "$2" > "$1"; else sudo tee "$1" < "$2" >/dev/null; fi
}

# Keeps the original of the file $1 beside it as $1.pre-board-uart, once: before this script's first
# change to it. An existing backup is never overwritten, so it stays the file as it was before any change.
# Written the same way as the file itself (through sudo where it is not writable); if it cannot be
# written the script stops before changing the file.
backup() {
  if [ ! -e "$1.pre-board-uart" ]; then
    put_file "$1.pre-board-uart" "$1"
    echo "board-uart: kept the original as $1.pre-board-uart"
  fi
}

# How many serial-console tokens the kernel command line file $1 holds.
console_tokens() {
  tr '\n' ' ' < "$1" | awk -v re="$console_re" '{ for (i = 1; i <= NF; i++) if ($i ~ re) n++ } END { print n + 0 }'
}

# 1 if config.txt has the line $1 in a scope that applies to every Pi (before the first section header,
# or in an [all] section), else 0.
cfg_has() {
  awk -v want="$1" 'BEGIN { all = 1; f = 0 }
    { l = $0; sub(/[ \t\r]+$/, "", l)
      if (l ~ /^\[.*\]$/) { all = (l == "[all]"); next }
      if (all && l == want) f = 1 }
    END { print f }' "$cfg"
}

# 1 if the file ends inside an [all] section, else 0 (also 0 where it has no section at all).
cfg_ends_in_all() {
  awk 'BEGIN { all = 1; sec = 0 }
    { l = $0; sub(/[ \t\r]+$/, "", l)
      if (l ~ /^\[.*\]$/) { all = (l == "[all]"); sec = 1 } }
    END { print (sec && all) ? 1 : 0 }' "$cfg"
}

# --- set up ---
if [ "$check" = 0 ]; then
  if [ -f "$cmdline" ]; then
    if [ "$(console_tokens "$cmdline")" -gt 0 ]; then
      tr '\n' ' ' < "$cmdline" | awk -v re="$console_re" '{
        out = ""
        for (i = 1; i <= NF; i++) { if ($i ~ re) continue; out = out (out == "" ? "" : " ") $i }
        print out }' > "$tmp"
      if [ -s "$tmp" ] && [ "$(wc -l < "$tmp")" = 1 ] && [ "$(wc -c < "$tmp")" -gt 1 ]; then
        backup "$cmdline"
        put_file "$cmdline" "$tmp"
        echo "board-uart: removed the serial console from $cmdline"
      else
        echo "board-uart: removing the console would leave $cmdline empty; not touched" >&2
      fi
    fi
  fi

  if [ -f "$cfg" ]; then
    add=
    for l in $wanted_lines; do
      [ "$(cfg_has "$l")" = 1 ] || add="$add$l
"
    done
    if [ -n "$add" ]; then
      {
        cat "$cfg"
        # a last line without its newline gets one before ours
        if [ -s "$cfg" ] && [ -n "$(tail -c 1 "$cfg")" ]; then printf '\n'; fi
        [ "$(cfg_ends_in_all)" = 1 ] || printf '\n[all]\n'
        printf '%s' "$add"
      } > "$tmp"
      backup "$cfg"
      put_file "$cfg" "$tmp"
      echo "board-uart: added to $cfg: $(echo $add)"
    fi
  fi

  for u in $gettys; do
    enabled=$(systemctl is-enabled "$u" 2>/dev/null || true)
    case "$enabled" in
      enabled*) sudo systemctl disable --now "$u" >/dev/null 2>&1 || echo "board-uart: could not disable $u" >&2 ;;
    esac
    if systemctl is-active --quiet "$u" 2>/dev/null; then
      sudo systemctl stop "$u" >/dev/null 2>&1 || echo "board-uart: could not stop $u" >&2
    fi
  done
fi

# --- the report: what the files say ---
files_ok=1
if [ -f "$cmdline" ]; then
  n=$(console_tokens "$cmdline")
  if [ "$n" = 0 ]; then
    echo "board-uart: $cmdline names no serial console"
  else
    echo "board-uart: $cmdline still names a serial console ($n token(s)); its boot messages and login prompt would be typed into the firmware's command line"
    files_ok=0
  fi
else
  echo "board-uart: no $cmdline"
  files_ok=0
fi
if [ -f "$cfg" ]; then
  for l in $wanted_lines; do
    if [ "$(cfg_has "$l")" = 1 ]; then
      echo "board-uart: $cfg has $l"
    else
      echo "board-uart: $cfg lacks $l (under [all])"
      files_ok=0
    fi
  done
else
  echo "board-uart: no $cfg"
  files_ok=0
fi
for u in $gettys; do
  enabled=$(systemctl is-enabled "$u" 2>/dev/null || true)
  if systemctl is-active --quiet "$u" 2>/dev/null; then active=active; else active=inactive; fi
  echo "board-uart: $u is ${enabled:-unknown} and $active"
  case "$enabled" in enabled*) files_ok=0 ;; esac
  [ "$active" = inactive ] || files_ok=0
done
if [ "$files_ok" = 1 ]; then
  echo "board-uart: the files say: set up"
else
  echo "board-uart: the files say: not set up"
fi

# --- the report: what the running system has ---
live_ok=1
if [ -r "$proccmd" ] && [ "$(console_tokens "$proccmd")" = 0 ]; then
  echo "board-uart: $proccmd names no serial console"
elif [ -r "$proccmd" ]; then
  echo "board-uart: $proccmd still names a serial console"
  live_ok=0
else
  echo "board-uart: cannot read $proccmd"
  live_ok=0
fi
if [ -e "$dev" ]; then
  target=$(readlink -f "$dev" 2>/dev/null || echo "$dev")
  if [ "$(basename "$target")" = ttyAMA0 ]; then
    echo "board-uart: $dev is $target (the PL011)"
  else
    echo "board-uart: $dev is $target, not ttyAMA0 (the PL011)"
    live_ok=0
  fi
  g=$(stat -L -c %G "$dev" 2>/dev/null || echo unknown)
  if [ "$g" = "$group" ]; then
    echo "board-uart: $dev belongs to group $group"
  else
    echo "board-uart: $dev belongs to group $g, not $group"
  fi
  if groups_of=$(id -nG "$robot" 2>/dev/null); then
    case " $groups_of " in
      *" $group "*) echo "board-uart: $robot is in group $group, so the daemon can open $dev" ;;
      *) echo "board-uart: $robot is NOT in group $group, so the daemon cannot open $dev (the lab's Ansible play robot-pi.yml adds it)" ;;
    esac
  else
    echo "board-uart: no account $robot on this machine (the lab's Ansible play robot-pi.yml makes it)"
  fi
else
  echo "board-uart: $dev does not exist"
  live_ok=0
fi
if [ "$live_ok" = 1 ]; then
  echo "board-uart: the running system has: the header UART free of the console"
else
  echo "board-uart: the running system has: not live"
fi

if [ "$files_ok" = 0 ]; then
  exit 1
fi
if [ "$live_ok" = 0 ]; then
  echo "board-uart: reboot needed: the files are right, the running system is not yet"
  exit 2
fi
exit 0
