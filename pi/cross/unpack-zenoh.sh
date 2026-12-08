#!/bin/sh
# Unpacks the pinned zenoh release zips into a prefix, nothing installed, and proves that what the build
# will link against is what the biped's Pi has (rover-bot pi/cross/unpack-zenoh.sh, the same checks).
# Runs inside the cross-build image, before any cmake, from pi/cross/inside-build.sh; it needs unzip,
# dpkg-deb and sha256sum, and reads nothing from the network.
#
#   usage: unpack-zenoh.sh DLDIR ZROOT
#     DLDIR  the zips (names and sha256 in pi/cross/zenoh.pins; the rover repo's `make cross-fetch` put them there)
#     ZROOT  the prefix to unpack the .debs into; it must not exist yet (inside-build.sh puts it on the
#            container's /tmp, which is new at every run, so nothing stale is ever unpacked or linked)
#   ZENOH_PINS  the zips' pins (default: zenoh.pins beside this script)
#   LIB_PINS    the Pi's pins (default: ../zenoh-lib.pins, i.e. pi/zenoh-lib.pins)
#
# Fails unless every zip has its pinned sha256; the zips hold exactly three .debs: libzenohc (arm64),
# libzenohc-dev (arm64) and libzenohcpp-dev (all), each Version exactly 1.10.2, and no symlink; the
# libzenohc .deb is byte for byte the one pi/zenoh-lib.pins pins (its `deb` line: the package
# pi/board-buslibs.sh installs on the Pi); ZROOT/usr/lib/libzenohc.so is a regular file of the pinned size
# and sha256 (its `lib` line: the Pi's /usr/lib/libzenohc.so); and there is exactly one zenohcConfig.cmake
# and one zenohcxxConfig.cmake. Exit 1 on the first failure, 64 on a bad call.
set -eu
LC_ALL=C; export LC_ALL
here=$(cd "$(dirname "$0")" && pwd)
zpins=${ZENOH_PINS:-$here/zenoh.pins}
lpins=${LIB_PINS:-$here/../zenoh-lib.pins}
die() { echo "unpack-zenoh: $*" >&2; exit 1; }
[ $# -eq 2 ] || { echo "usage: unpack-zenoh.sh DLDIR ZROOT" >&2; exit 64; }
dl=$1 zroot=$2
zips=$zroot.zips
[ ! -e "$zroot" ] && [ ! -e "$zips" ] || die "$zroot or $zips exists already: unpack into a new directory"
[ -r "$zpins" ] || die "no zip pins at $zpins"
[ -r "$lpins" ] || die "no library pins at $lpins"
sha() { sha256sum "$1" | cut -d' ' -f1; }
mkdir -p "$zips" "$zroot"

n=0
while read -r want name _url; do
  case $want in ''|'#'*) continue ;; esac
  [ -f "$dl/$name" ] || die "$dl/$name is missing: it comes from the rover repo (rover-bot: make cross-fetch); this repo never downloads it"
  [ "$(sha "$dl/$name")" = "$want" ] || die "$name does not have the pinned sha256 $want"
  unzip -q -o "$dl/$name" -d "$zips"
  n=$((n + 1))
done < "$zpins"
[ "$n" -gt 0 ] || die "$zpins names no zip"

[ -z "$(find "$zips" -type l)" ] || die "a symlink in the zips"
debs=$(find "$zips" -type f -name '*.deb' | sort)
[ -n "$debs" ] || die "no .deb in the zips"
[ "$(printf '%s\n' "$debs" | wc -l | tr -d ' ')" = 3 ] || die "expected exactly three .debs in the zips, found: $(printf '%s\n' "$debs" | tr '\n' ' ')"

deb_sha=$(awk '$1 == "deb" { print $2; exit }' "$lpins")
set -- $(awk '$1 == "lib" { print $2, $3, $4; exit }' "$lpins")
[ $# -eq 3 ] || die "$lpins has no lib line"
lib_size=$1 lib_sha=$2 lib_rel=$3
case $deb_sha in *[!0-9a-f]*|'') die "$lpins has no sha256 on its deb line" ;; esac

seen=
for deb in $debs; do
  pkg=$(dpkg-deb -f "$deb" Package); ver=$(dpkg-deb -f "$deb" Version); arch=$(dpkg-deb -f "$deb" Architecture)
  case "$pkg $arch" in
    "libzenohc arm64"|"libzenohc-dev arm64"|"libzenohcpp-dev all") ;;
    *) die "unexpected package $pkg for $arch" ;;
  esac
  [ "$ver" = 1.10.2 ] || die "$pkg is version '$ver', not 1.10.2"
  case " $seen " in *" $pkg "*) die "$pkg appears twice" ;; esac
  seen="$seen $pkg"
  if [ "$pkg" = libzenohc ]; then
    [ "$(sha "$deb")" = "$deb_sha" ] || die "the libzenohc .deb in the zip has sha256 $(sha "$deb"), not the one $lpins pins ($deb_sha), which is what the Pi has"
  fi
  dpkg-deb -x "$deb" "$zroot"
  echo "unpack-zenoh: unpacked $pkg $ver ($arch)"
done
[ "$(printf '%s\n' $seen | sort | tr '\n' ' ')" = "libzenohc libzenohc-dev libzenohcpp-dev " ] || die "the .debs are not libzenohc, libzenohc-dev and libzenohcpp-dev"

f=$zroot/$lib_rel
[ -f "$f" ] && [ ! -L "$f" ] || die "$lib_rel is not a regular file under the unpacked prefix"
[ "$(wc -c < "$f" | tr -d ' ')" = "$lib_size" ] || die "$lib_rel is not $lib_size bytes"
[ "$(sha "$f")" = "$lib_sha" ] || die "$lib_rel does not have the Pi's sha256 $lib_sha; stop and re-review, do not switch zips"

[ "$(find "$zroot" -name zenohcConfig.cmake | wc -l | tr -d ' ')" = 1 ] || die "not exactly one zenohcConfig.cmake under $zroot"
[ "$(find "$zroot" -name zenohcxxConfig.cmake | wc -l | tr -d ' ')" = 1 ] || die "not exactly one zenohcxxConfig.cmake under $zroot"
echo "unpack-zenoh: libzenohc.so is the pinned file (the Pi's); zenoh prefix at $zroot"
