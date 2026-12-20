#!/bin/sh
# The runtime libraries the robot's daemon needs on the Pi, run ON THE PI: by pi/setup.sh, or alone with
# `make pi-setup`. The script never downloads anything. The conditions below are the dependency review's
# (claude-runs/reviews/biped-robot-394-zenoh-pi.review.md, conditions 1 to 6).
#
# libprotobuf32t64, Debian's own package:
#   * it is installed only after `apt-get -s install libprotobuf32t64` shows exactly one package to
#     install (that one), none to remove and none to upgrade; otherwise the simulation's Inst and Remv
#     lines are printed and this item is refused (the zenoh part still runs). The version being
#     installed is printed; the script pins no version, because Debian's security updates change it.
#
# libzenohc 1.10.2, from the zenoh-c release .deb whose path is the argument or $ZENOH_DEB:
#   * Before dpkg -i, the .deb's sha256 must equal the one pinned in pi/zenoh-lib.pins (a copy is hashed
#     and that copy is installed). While the pin is a placeholder the script REFUSES. No --force option
#     is ever passed to dpkg. Nothing is installed over something already there: if the package or
#     /usr/lib/libzenohc.so exists and is not the reviewed one, the script reports it and stops.
#   * Straight after its own dpkg -i the script checks: dpkg-query says `1.10.2 arm64 install ok
#     installed`; `dpkg -V libzenohc` prints nothing; /usr/lib/libzenohc.so is a regular file of the
#     pinned size, mode 644, owner root:root, with the pinned sha256. If any check fails it says which,
#     takes the package out again with `dpkg -P libzenohc`, and fails (exit 1). If all hold it runs
#     `apt-mark hold libzenohc` and `ldconfig`.
#   * On every later run (set-up and --check) the same checks are reported: package status and version,
#     held or not, `dpkg -V` clean or not, the file's size, hash, mode and owner against the pin. Set-up
#     mode puts a missing hold back. A mismatch is reported loudly and fails, and is never purged
#     automatically.
#   Run again with everything in place, it changes nothing and needs no .deb.
#
# Usage: board-buslibs.sh [DEB]           set up and report
#        board-buslibs.sh --check [DEB]   report only; no sudo, no change (dpkg -V and apt-mark showhold
#                                         need no root)
# Sudo is used only for apt-get install, dpkg -i, dpkg -P, apt-mark hold and ldconfig.
#
# Exit status: 0 both libraries installed, libzenohc as pinned and held; 1 something is missing or wrong
# (--check: not set up; set-up mode: no .deb given, the .deb's hash is not the pinned one, something
# else already holds the library's place, a post-install check failed and the package was purged,
# apt's simulation was refused); 3 refused: the pins file has no real .deb pin (the placeholder), so
# libzenohc was not installed; 64 unknown option or more than one .deb.
#
# Environment: ZENOH_DEB (the .deb, when no argument names it). For the test (tests/test_pi_setup.py)
# only: BOARD_BUSLIBS_PINS (default zenoh-lib.pins beside this script), BOARD_BUSLIBS_LIB (default
# /usr/lib/libzenohc.so), BOARD_BUSLIBS_OWNER (default root:root).
set -eu

lib=${BOARD_BUSLIBS_LIB:-/usr/lib/libzenohc.so}
owner_want=${BOARD_BUSLIBS_OWNER:-root:root}
mode_want=644
pins=${BOARD_BUSLIBS_PINS:-$(dirname "$0")/zenoh-lib.pins}
# The library's pin, as in pi/zenoh-lib.pins; used where that file is not beside the script (--check
# piped over ssh). tests/test_pi_setup.py keeps both equal.
lib_size=16792256
lib_sha=33d9deb105caa7352fa84722720f5ec1859fe1ed4300da6d30ee2699b8bd02f1
protobuf=libprotobuf32t64
zpkg=libzenohc
zver="1.10.2 arm64"

check=0
debarg=
for a in "$@"; do
  case "$a" in
    --check) check=1 ;;
    -*) echo "usage: board-buslibs.sh [--check] [DEB]" >&2; exit 64 ;;
    *)
      [ -z "$debarg" ] || { echo "usage: board-buslibs.sh [--check] [DEB]" >&2; exit 64; }
      debarg=$a ;;
  esac
done
deb=${debarg:-${ZENOH_DEB:-}}

deb_sha=
deb_name=
pins_read=0
if [ -r "$pins" ]; then
  pins_read=1
  set -- $(awk '$1 == "lib" { print $2, $3; exit }' "$pins")
  if [ $# -eq 2 ]; then lib_size=$1; lib_sha=$2; fi
  set -- $(awk '$1 == "deb" { print $2, $3; exit }' "$pins")
  if [ $# -eq 2 ]; then deb_sha=$1; deb_name=$2; fi
fi

sha_of() { sha256sum "$1" | cut -d' ' -f1; }

pkg_installed() {
  [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null || true)" = installed ]
}

# What the installed libzenohc file is: ok, missing, notregular (a symlink or not a plain file),
# wrongsize, wronghash, wrongmode or wrongowner.
lib_state() {
  if [ ! -e "$lib" ] && [ ! -L "$lib" ]; then echo missing; return; fi
  if [ -L "$lib" ] || [ ! -f "$lib" ]; then echo notregular; return; fi
  if [ "$(wc -c < "$lib")" != "$lib_size" ]; then echo wrongsize; return; fi
  if [ "$(sha_of "$lib")" != "$lib_sha" ]; then echo wronghash; return; fi
  if [ "$(stat -c %a "$lib")" != "$mode_want" ]; then echo wrongmode; return; fi
  if [ "$(stat -c %U:%G "$lib")" != "$owner_want" ]; then echo wrongowner; return; fi
  echo ok
}

is_sha() {
  case "$1" in
    *[!0-9a-f]*|"") return 1 ;;
  esac
  [ "${#1}" = 64 ]
}

# Looks at libzenohc and sets: zst (version, architecture and status as dpkg-query says, or empty), zverify
# (what dpkg -V prints), zheld (1/0), lst (lib_state) and zprob (what is wrong, "; "-separated; empty
# when the package and the file are as reviewed). $1 = strict: the status must be "install ok installed"
# (straight after our own dpkg -i, before the hold); otherwise "hold ok installed" is right too.
zcheck() {
  zprob=
  zst=$(dpkg-query -W -f='${Version} ${Architecture} ${Status}\n' "$zpkg" 2>/dev/null || true)
  zverify=
  if apt-mark showhold 2>/dev/null | grep -qx "$zpkg"; then zheld=1; else zheld=0; fi
  case "$zst" in
    "$zver install ok installed") ;;
    "$zver hold ok installed") [ "$1" = strict ] && zprob="$zprob; package status is '$zst', not 'install ok installed'" ;;
    *) zprob="$zprob; package status is '${zst:-not installed}', not '$zver install ok installed'" ;;
  esac
  if [ -n "$zst" ]; then
    zverify=$(dpkg -V "$zpkg" 2>&1 || true)
    [ -z "$zverify" ] || zprob="$zprob; dpkg -V $zpkg prints something (a file differs from the package)"
  fi
  lst=$(lib_state)
  [ "$lst" = ok ] || zprob="$zprob; $lib is not as pinned ($lst)"
  zprob=${zprob#; }
}

failed=0
refused=0
tmpd=
trap '[ -z "$tmpd" ] || { rm -f "$tmpd/deb"; rmdir "$tmpd" 2>/dev/null || true; }' EXIT

# --- set up ---
if [ "$check" = 0 ]; then
  if ! pkg_installed "$protobuf"; then
    sim=$(apt-get -s install "$protobuf" 2>&1) || sim_failed=1
    ninst=$(printf '%s\n' "$sim" | grep -c '^Inst ' || true)
    nremv=$(printf '%s\n' "$sim" | grep -c '^Remv ' || true)
    if [ -z "${sim_failed:-}" ] && [ "$ninst" = 1 ] && [ "$nremv" = 0 ] \
       && printf '%s\n' "$sim" | grep -q "^Inst $protobuf ("; then
      v=$(printf '%s\n' "$sim" | sed -n "s/^Inst $protobuf (\([^ ]*\) .*/\1/p")
      echo "board-buslibs: installing $protobuf $v"
      sudo apt-get install -y "$protobuf" || { echo "board-buslibs: could not install $protobuf" >&2; failed=1; }
    else
      echo "board-buslibs: REFUSED: apt's simulation of installing $protobuf is not exactly one new package and nothing else; it says:" >&2
      printf '%s\n' "$sim" | grep -E '^(Inst|Remv) ' >&2 || printf '%s\n' "$sim" >&2
      failed=1
    fi
  fi

  zcheck any
  if [ -z "$zprob" ]; then
    if [ "$zheld" = 0 ]; then
      sudo apt-mark hold "$zpkg" || { echo "board-buslibs: could not hold $zpkg" >&2; failed=1; }
    fi
  elif [ -n "$zst" ] || [ -e "$lib" ] || [ -L "$lib" ]; then
    echo "board-buslibs: $zpkg or $lib is already there and is not the reviewed one (below); nothing installed over it, nothing purged. Compare with the dependency review first." >&2
    failed=1
  elif [ -z "$deb" ]; then
    echo "board-buslibs: $zpkg is not installed and no .deb was given (argument or ZENOH_DEB); nothing installed" >&2
    failed=1
  elif ! is_sha "$deb_sha"; then
    echo "board-buslibs: REFUSED: $pins has no real sha256 for the .deb (it is still the placeholder); the dependency review of the .deb is not recorded, so nothing is installed" >&2
    refused=1
  elif [ ! -f "$deb" ]; then
    echo "board-buslibs: no such .deb: $deb" >&2
    failed=1
  else
    tmpd=$(mktemp -d)
    cp "$deb" "$tmpd/deb"
    got=$(sha_of "$tmpd/deb")
    if [ "$got" != "$deb_sha" ]; then
      echo "board-buslibs: FAILED: $deb has sha256 $got, the pinned .deb ($deb_name) has $deb_sha; not installed" >&2
      failed=1
    else
      [ "$(basename "$deb")" = "$deb_name" ] || echo "board-buslibs: note: the .deb is named $(basename "$deb"), the pin says $deb_name; its hash is the pinned one" >&2
      if sudo dpkg -i "$tmpd/deb"; then
        zcheck strict
        if [ -n "$zprob" ]; then
          echo "board-buslibs: FAILED right after the install: $zprob" >&2
          echo "board-buslibs: taking $zpkg out again (dpkg -P)" >&2
          sudo dpkg -P "$zpkg" >&2 || echo "board-buslibs: dpkg -P $zpkg failed too" >&2
          failed=1
        else
          sudo apt-mark hold "$zpkg" || { echo "board-buslibs: could not hold $zpkg" >&2; failed=1; }
          sudo ldconfig || echo "board-buslibs: ldconfig failed" >&2
        fi
      else
        echo "board-buslibs: dpkg -i failed" >&2
        failed=1
      fi
    fi
  fi
fi

# --- the report ---
ok=1
if pkg_installed "$protobuf"; then
  echo "board-buslibs: $protobuf is installed ($(dpkg-query -W -f='${Version}' "$protobuf" 2>/dev/null || echo "version unknown"))"
else
  echo "board-buslibs: $protobuf is missing"
  ok=0
fi
zcheck any
echo "board-buslibs: $zpkg package: ${zst:-not installed}"
if [ "$zheld" = 1 ]; then
  echo "board-buslibs: $zpkg is held (apt-mark showhold)"
else
  echo "board-buslibs: $zpkg is NOT held; apt could replace it"
  ok=0
fi
if [ -n "$zst" ]; then
  if [ -z "$zverify" ]; then
    echo "board-buslibs: dpkg -V $zpkg is clean"
  else
    echo "board-buslibs: FAILED: dpkg -V $zpkg says: $zverify" >&2
  fi
fi
case "$lst" in
  ok) echo "board-buslibs: $lib is installed and matches the pin ($lib_size bytes, sha256 $lib_sha, mode $mode_want, owner $owner_want)" ;;
  missing) echo "board-buslibs: $lib is missing (give the reviewed .deb: make pi-setup ZENOH_DEB=<path>)" ;;
  notregular) echo "board-buslibs: FAILED: $lib is not a regular file (a symlink or something else); the pin is a plain file" >&2 ;;
  wrongsize) echo "board-buslibs: FAILED: $lib is $(wc -c < "$lib") bytes, the pin says $lib_size" >&2 ;;
  wronghash) echo "board-buslibs: FAILED: $lib has sha256 $(sha_of "$lib"), the pin says $lib_sha" >&2 ;;
  wrongmode) echo "board-buslibs: FAILED: $lib has mode $(stat -c %a "$lib"), the pin says $mode_want" >&2 ;;
  wrongowner) echo "board-buslibs: FAILED: $lib is owned by $(stat -c %U:%G "$lib"), the pin says $owner_want" >&2 ;;
esac
[ -z "$zprob" ] || ok=0
# The .deb pin is said only where the pins file was read: a script piped over ssh (make pi-check) has
# no pins file beside it, and says nothing about the .deb; the installed library is checked above
# against the built-in pin, which is what matters there.
if [ "$check" = 1 ] && [ "$pins_read" = 1 ]; then
  if is_sha "$deb_sha"; then
    echo "board-buslibs: the pinned .deb is $deb_name (sha256 $deb_sha)"
  else
    echo "board-buslibs: the .deb pin is still the placeholder: libzenohc cannot be installed until the dependency review is recorded and pi/zenoh-lib.pins is filled in"
  fi
fi

if [ "$ok" = 1 ] && [ "$failed" = 0 ] && [ "$refused" = 0 ]; then
  exit 0
fi
[ "$refused" = 0 ] || exit 3
exit 1
