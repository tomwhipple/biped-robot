#!/bin/sh
# The lab server's half of `make pi-deploy` (rover-bot pi/deploy-send.sh, for bipedd): build bipedd for the
# Pi here, send it with its manifest, and run pi/deploy.sh on the Pi, which only installs.
#
#   1. pi/cross/cross.sh build   bipedd cross-built in the pinned image (no network), checked by
#                                check-binaries.sh, with a manifest naming both commits, into DEPLOY_OUT
#   2. refuses a manifest with a note, or of a dirty tree (unless ALLOW_DIRTY=1), or one that does not
#      name the bipedd beside it by its sha256; nothing is sent then
#   3. pi/ to PI_HOST:PI_DIR/pi (the units, biped.conf, the scripts, the pins), by checksum, as make pi-sync
#   4. bipedd to PI_HOST:PI_DIR/deploy-in, then the manifest, last (a half-sent set fails the Pi's sha256 check)
#   5. ssh PI_HOST: sh PI_DIR/pi/deploy.sh (it says what it does; it needs sudo there)
#
# Environment: PI_HOST, PI_DIR, PI_SSH (the ssh command and its options, default ssh), ROBO_CONTROL_DIR,
# ALLOW_DIRTY (0|1), DEPLOY_OUT (default build/pi), DEPLOY_WORK (default build/cross/work),
# DEPLOY_DRY_RUN=1 (print what would run, run nothing: no docker, no rsync, no ssh). For tests only:
# DEPLOY_CROSS (default "sh pi/cross/cross.sh").
set -eu
cd "$(dirname "$0")/.."

: "${PI_HOST:?}" "${PI_DIR:?}"
ssh_cmd=${PI_SSH:-ssh}
out=${DEPLOY_OUT:-build/pi}
work=${DEPLOY_WORK:-build/cross/work}
dry=${DEPLOY_DRY_RUN:-0}
allow=${ALLOW_DIRTY:-0}
cross=${DEPLOY_CROSS:-sh pi/cross/cross.sh}
case $allow in 0|1) ;; *) echo "deploy: ALLOW_DIRTY must be 0 or 1" >&2; exit 64 ;; esac

die() { echo "deploy: $*" >&2; exit 1; }
run() {
  if [ "$dry" = 1 ]; then
    printf '+'; for a in "$@"; do printf ' %s' "$a"; done; echo
  else
    "$@"
  fi
}

# 1: the build (in a dry run, the docker command is printed, nothing built)
# shellcheck disable=SC2086
env CROSS_OUT="$out" CROSS_WORK="$work" CROSS_DRY_RUN="$dry" $cross build

# 2: what was built must be deployable, before anything is sent
man=$out/manifest
if [ "$dry" != 1 ]; then
  [ -f "$man" ] || die "the build left no manifest in $out"
  note=$(sed -n 's/^note=//p' "$man" | head -n 1)
  [ -z "$note" ] || die "the manifest says: $note"
  if grep -q '^biped_dirty=1$' "$man" || grep -q '^robo_control_dirty=1$' "$man"; then
    [ "$allow" = 1 ] || die "bipedd was built from a dirty tree (this checkout's tracked files, or robo-control's core/ or schemas/, differ from their commits): commit first, or make pi-deploy ALLOW_DIRTY=1; nothing sent"
  fi
  [ -f "$out/bipedd" ] && [ ! -L "$out/bipedd" ] || die "$out/bipedd was not built"
  want=$(sed -n 's/^file=bipedd sha256=\([0-9a-f]\{64\}\) size=.*/\1/p' "$man" | head -n 1)
  [ -n "$want" ] || die "bipedd is not in $man"
  [ "$(sha256sum "$out/bipedd" | cut -d' ' -f1)" = "$want" ] || die "$out/bipedd is not the file $man names"
fi

# 3, 4: the sources, then the program, then the manifest
run $ssh_cmd "$PI_HOST" "mkdir -p '$PI_DIR/pi' '$PI_DIR/deploy-in'"
run rsync -rlpc --delete --exclude __pycache__ -e "$ssh_cmd" pi/ "$PI_HOST:$PI_DIR/pi/"
run rsync -pc -e "$ssh_cmd" "$out/bipedd" "$PI_HOST:$PI_DIR/deploy-in/bipedd"
run rsync -pc -e "$ssh_cmd" "$man" "$PI_HOST:$PI_DIR/deploy-in/manifest"

# 5: the Pi installs
run $ssh_cmd "$PI_HOST" "ALLOW_DIRTY=$allow sh '$PI_DIR/pi/deploy.sh'"
