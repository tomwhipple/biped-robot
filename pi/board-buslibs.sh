#!/bin/sh
# The runtime libraries the robot's daemon needs on the Pi, run ON THE PI: by pi/setup.sh, or alone with
# `make pi-setup`. The script never downloads anything.
#
# What it makes true:
#   * Debian's libprotobuf32t64 is installed (apt-get install, only when it is missing).
#   * libzenohc 1.10.2 is installed as /usr/lib/libzenohc.so, from the zenoh-c release .deb, whose path
#     is the argument or $ZENOH_DEB. Before dpkg -i runs, the .deb's sha256 must equal the one pinned in
#     pi/zenoh-lib.pins (a copy of the .deb is hashed and that copy is installed, so the file cannot
#     change in between). While the pin is still the placeholder (the dependency review of the .deb has
#     not been recorded) the script REFUSES to install it. After the install, /usr/lib/libzenohc.so must
#     be a regular file of the pinned size with the pinned sha256: the file the rover's cross-build
#     links against. Anything else fails loudly and is not "installed".
#   Run again with the library already in place and matching, it does nothing and needs no .deb.
#
# Usage: board-buslibs.sh [DEB]           set up and report
#        board-buslibs.sh --check [DEB]   report only; no sudo, no change: whether each library is
#                                         installed and whether libzenohc's hash matches the pin
# Sudo is used only for apt-get install and dpkg -i.
#
# Exit status: 0 both libraries installed and libzenohc matches its pin; 1 something is missing or
# wrong (--check: not set up; set-up mode: it did not take, no .deb was given, the .deb's hash is not
# the pinned one, the installed file is not the pinned one); 3 refused: the pins file has no real .deb
# pin (the placeholder), so libzenohc was not installed; 64 unknown option or more than one .deb.
#
# Environment: ZENOH_DEB (the .deb, when no argument names it). For the test (tests/test_pi_setup.py)
# only: BOARD_BUSLIBS_PINS (default zenoh-lib.pins beside this script), BOARD_BUSLIBS_LIB (default
# /usr/lib/libzenohc.so).
set -eu

lib=${BOARD_BUSLIBS_LIB:-/usr/lib/libzenohc.so}
pins=${BOARD_BUSLIBS_PINS:-$(dirname "$0")/zenoh-lib.pins}
# The library's pin, as in pi/zenoh-lib.pins; used where that file is not beside the script (--check
# piped over ssh). tests/test_pi_setup.py keeps both equal.
lib_size=16792256
lib_sha=33d9deb105caa7352fa84722720f5ec1859fe1ed4300da6d30ee2699b8bd02f1
protobuf=libprotobuf32t64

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
if [ -r "$pins" ]; then
  set -- $(awk '$1 == "lib" { print $2, $3; exit }' "$pins")
  if [ $# -eq 2 ]; then lib_size=$1; lib_sha=$2; fi
  set -- $(awk '$1 == "deb" { print $2, $3; exit }' "$pins")
  if [ $# -eq 2 ]; then deb_sha=$1; deb_name=$2; fi
fi

sha_of() { sha256sum "$1" | cut -d' ' -f1; }

pkg_installed() {
  [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null || true)" = installed ]
}

# What the installed libzenohc is: ok, missing, notregular (a symlink or not a plain file), wrongsize
# or wronghash.
lib_state() {
  if [ ! -e "$lib" ] && [ ! -L "$lib" ]; then echo missing; return; fi
  if [ -L "$lib" ] || [ ! -f "$lib" ]; then echo notregular; return; fi
  if [ "$(wc -c < "$lib")" != "$lib_size" ]; then echo wrongsize; return; fi
  if [ "$(sha_of "$lib")" != "$lib_sha" ]; then echo wronghash; return; fi
  echo ok
}

is_sha() {
  case "$1" in
    *[!0-9a-f]*|"") return 1 ;;
  esac
  [ "${#1}" = 64 ]
}

refused=0
failed=0
tmpd=
trap '[ -z "$tmpd" ] || { rm -f "$tmpd/deb"; rmdir "$tmpd" 2>/dev/null || true; }' EXIT

# --- set up ---
if [ "$check" = 0 ]; then
  if ! pkg_installed "$protobuf"; then
    sudo apt-get install -y "$protobuf" || echo "board-buslibs: could not install $protobuf" >&2
  fi

  if [ "$(lib_state)" != ok ]; then
    if [ -z "$deb" ]; then
      echo "board-buslibs: $lib is not the pinned library and no .deb was given (argument or ZENOH_DEB); nothing installed" >&2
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
        sudo dpkg -i "$tmpd/deb" || echo "board-buslibs: dpkg -i failed" >&2
      fi
    fi
  fi
fi

# --- the report ---
ok=1
if pkg_installed "$protobuf"; then
  echo "board-buslibs: $protobuf is installed"
else
  echo "board-buslibs: $protobuf is missing"
  ok=0
fi
st=$(lib_state)
case "$st" in
  ok) echo "board-buslibs: $lib is installed and matches the pin ($lib_size bytes, sha256 $lib_sha)" ;;
  missing) echo "board-buslibs: $lib is missing (give the reviewed .deb: make pi-setup ZENOH_DEB=<path>)"; ok=0 ;;
  notregular) echo "board-buslibs: FAILED: $lib is not a regular file (a symlink or something else); the pin is a plain file" >&2; ok=0 ;;
  wrongsize) echo "board-buslibs: FAILED: $lib is $(wc -c < "$lib") bytes, the pin says $lib_size" >&2; ok=0 ;;
  wronghash) echo "board-buslibs: FAILED: $lib has sha256 $(sha_of "$lib"), the pin says $lib_sha" >&2; ok=0 ;;
esac
if [ "$check" = 1 ]; then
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
