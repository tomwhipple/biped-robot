#!/bin/sh
# Writes the manifest of a cross-build (rover-bot pi/cross/manifest.sh, for the biped): which commits
# the files in OUTDIR were built from, whether either tree was dirty, with what, bipedd's version, and
# the sha256 of each file. `make pi-deploy` sends it with bipedd; the Pi's installer checks the program
# against it and keeps it as /usr/local/share/biped/manifest, which `make pi-deployed` reads.
#
#   usage: manifest.sh OUTDIR FILE...    FILE are plain names under OUTDIR; the manifest is OUTDIR/manifest
#   BIPED_COMMIT, RC_COMMIT  40 hex digits: this repo's commit and robo-control's (required)
#   BIPED_DIRTY, RC_DIRTY    0 or 1: whether the sources differed from them (default 0)
#   BIPEDD_VERSION           bipedd's `git describe` as built into it (required, one line)
#   CROSS_IMAGE              the image the build ran in: tag and image ID, one line (default unknown)
#   CROSS_TOOLCHAIN          the compiler's version line (default unknown)
#   CROSS_FLAGS              the flags bipedd was built with (default unknown)
#   CROSS_NOTE               a one-line note (e.g. NOT DEPLOYABLE ...), default none; the deploy refuses a manifest with one
#   SOURCE_DATE_EPOCH        if set, the build time is this; else the clock
#
# The file is written whole or not at all, and last, so a manifest in OUTDIR means the files beside it
# are complete. Exit 64 on a bad call, 1 on a bad value or a missing file.
set -eu
LC_ALL=C; export LC_ALL

usage() { echo "usage: manifest.sh OUTDIR FILE..." >&2; exit 64; }
die() { echo "manifest: $*" >&2; exit 1; }
[ $# -ge 2 ] || usage
out=$1; shift
[ -d "$out" ] || die "$out is not a directory"

hex40() { case $1 in *[!0-9a-f]*|'') return 1 ;; esac; [ ${#1} -eq 40 ]; }
flag01() { case $1 in 0|1) ;; *) return 1 ;; esac; }
single() { case $1 in *[![:print:]]*) return 1 ;; esac; }   # one line of printable text

biped=${BIPED_COMMIT:-}; rc=${RC_COMMIT:-}
hex40 "$biped" || die "BIPED_COMMIT must be 40 hex digits, not '$biped'"
hex40 "$rc" || die "RC_COMMIT must be 40 hex digits, not '$rc'"
biped_dirty=${BIPED_DIRTY:-0}; rc_dirty=${RC_DIRTY:-0}
flag01 "$biped_dirty" || die "BIPED_DIRTY must be 0 or 1"
flag01 "$rc_dirty" || die "RC_DIRTY must be 0 or 1"
version=${BIPEDD_VERSION:-}
[ -n "$version" ] || die "BIPEDD_VERSION is empty"
image=${CROSS_IMAGE:-unknown}; tool=${CROSS_TOOLCHAIN:-unknown}; flags=${CROSS_FLAGS:-unknown}
note=${CROSS_NOTE:-}
single "$version" && single "$image" && single "$tool" && single "$flags" && single "$note" || \
  die "BIPEDD_VERSION, CROSS_IMAGE, CROSS_TOOLCHAIN, CROSS_FLAGS and CROSS_NOTE must be one line each"

if [ -n "${SOURCE_DATE_EPOCH:-}" ]; then
  built=$(date -u -d "@$SOURCE_DATE_EPOCH" +%Y-%m-%dT%H:%M:%SZ)
else
  built=$(date -u +%Y-%m-%dT%H:%M:%SZ)
fi

tmp=$(mktemp "$out/.manifest.XXXXXX")
trap 'rm -f "$tmp"' EXIT
{
  echo "biped_commit=$biped"
  echo "biped_dirty=$biped_dirty"
  echo "robo_control_commit=$rc"
  echo "robo_control_dirty=$rc_dirty"
  echo "bipedd_version=$version"
  echo "image=$image"
  echo "toolchain=$tool"
  echo "flags=$flags"
  echo "built_at=$built"
  [ -z "$note" ] || echo "note=$note"
  for f in "$@"; do
    case $f in */*|*..*|*[[:space:]]*|'') die "file names are plain names under OUTDIR, not '$f'" ;; esac
    [ -f "$out/$f" ] && [ ! -L "$out/$f" ] || die "$out/$f is not a regular file"
    echo "file=$f sha256=$(sha256sum "$out/$f" | cut -d' ' -f1) size=$(wc -c < "$out/$f" | tr -d ' ')"
  done
} > "$tmp"
chmod 644 "$tmp"
mv -f "$tmp" "$out/manifest"
trap - EXIT
echo "manifest: $out/manifest ($# file(s), biped $(echo "$biped" | cut -c1-7)$([ "$biped_dirty" = 1 ] && echo -dirty), bipedd $version)"
