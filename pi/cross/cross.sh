#!/bin/sh
# The host's side of the cross-build: bipedd for the biped's Pi, compiled on the lab server in the rover's
# reviewed cross image, with no network (rover-bot pi/cross/cross.sh, the same design, for one program).
# `make cross-build`, `make cross-gate` and `make pi-deploy` call it.
#
#   usage: cross.sh build       bipedd for the Pi into CROSS_OUT, with a manifest
#          cross.sh gate        for the pre-push hook: "skipped: no cross image" (exit 0) where the pinned
#                               image is not on this machine; else build into CROSS_OUT (the make target
#                               gives the gate its own) with every check
#          cross.sh verify      the pinned image is here, by its ID
#          cross.sh have-image  exit 0 when docker and the pinned image are here, else 1
#          cross.sh sources     the commits and dirty flags a build would record, and bipedd's version
#          cross.sh biped-dirty 1 when this checkout counts as dirty (below), else 0 (make pi-deployed)
#          cross.sh biped-commit this checkout's HEAD (make pi-deployed)
#
# "This checkout" is the tree this script lives in (pi/cross/../..) and robo-control is ROBO_CONTROL_DIR,
# whatever git environment the caller has: every git call goes through git_in, with GIT_DIR and its
# kind unset (a pre-push hook exports them, naming the pushing repo). Each must be the top of its own
# git checkout (a worktree is one).
#
# Nothing is downloaded and no image is built or pulled, ever:
#   * the image is the rover's, pinned by ID in pi/cross/image.pin; any other image is refused, and a
#     missing one is built in the rover repo (`make cross-image` there, under its recorded review);
#   * the zenoh-c and zenoh-cpp 1.10.2 release zips are the rover's pinned ones (pi/cross/zenoh.pins), in
#     the shared cache CROSS_DL; each file's sha256 is checked before every use, and a missing one
#     comes from the rover repo's `make cross-fetch`.
# The container runs `docker run --network none` as this user, with a read-only root file system, no
# capabilities, no new privileges, the checkout and robo-control's core/ and schemas/ mounted read-only;
# it writes only CROSS_OUT and CROSS_WORK.
#
# The manifest records whether either tree was dirty: this checkout when a tracked file differs from
# its commit (`git status --porcelain --untracked-files=no`: bipedd's sources are listed by name in
# pi/bipedd/CMakeLists.txt, so an untracked file cannot reach the build without a tracked change),
# robo-control when anything under core/ or schemas/ differs or is untracked (as the rover's).
#
# Environment: CROSS_OUT (default build/pi), CROSS_WORK (default build/cross/work), CROSS_DL (default
# ~/.cache/rover-bot/cross-dl, the rover's cache, shared by every checkout), ROBO_CONTROL_DIR (default
# ../robo-control), JOBS (default min(nproc, 8); at most 8), CROSS_MEMORY (default 8g), DOCKER (default
# docker), CROSS_DRY_RUN=1 (print the docker run, run nothing; the pin and the zips are still checked).
# For tests: CROSS_ZENOH_PINS (default pi/cross/zenoh.pins), CROSS_IMAGE_PIN (default pi/cross/image.pin).
set -eu

here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
docker=${DOCKER:-docker}
out=${CROSS_OUT:-$root/build/pi}
work=${CROSS_WORK:-$root/build/cross/work}
dl=${CROSS_DL:-$HOME/.cache/rover-bot/cross-dl}
zpins=${CROSS_ZENOH_PINS:-$here/zenoh.pins}
ipin=${CROSS_IMAGE_PIN:-$here/image.pin}
rcdir=${ROBO_CONTROL_DIR:-$root/../robo-control}
dry=${CROSS_DRY_RUN:-0}
# docker takes a bind mount only as an absolute path (a relative one is a volume name).
for v in out work dl rcdir; do
  eval "p=\$$v"
  case $p in /*) ;; *) eval "$v=\"\$PWD/\${p#./}\"" ;; esac
done

usage() { echo "usage: cross.sh build | gate | verify | have-image | sources | biped-dirty | biped-commit" >&2; exit 64; }
die() { echo "cross: $*" >&2; exit 1; }
say() { echo "cross: $*"; }

run() {
  if [ "$dry" = 1 ]; then
    printf '+'; for a in "$@"; do printf ' %s' "$a"; done; echo
  else
    "$@"
  fi
}

# The pinned image: its ID and the tag the rover repo gives it.
[ -r "$ipin" ] || die "no readable $ipin"
pin_id=$(grep -Ev '^[[:space:]]*(#|$)' "$ipin" | awk '$1 == "image" { print $2; exit }')
pin_tag=$(grep -Ev '^[[:space:]]*(#|$)' "$ipin" | awk '$1 == "image" { print $3; exit }')
case $pin_id in sha256:*) ;; *) die "$ipin has no image line with a sha256: ID" ;; esac
case ${pin_id#sha256:} in *[!0-9a-f]*) die "$ipin: the image ID is not hex" ;; esac
[ ${#pin_id} -eq 71 ] || die "$ipin: the image ID is not sha256:<64 hex digits>"
short_id=$(echo "${pin_id#sha256:}" | cut -c1-12)
where="it is built in the rover repo (rover-bot: make cross-image, under its recorded review); this repo never builds or pulls an image"

# Sets njobs; called in this shell (not in $(...)), so that its die stops the script.
job_count() {
  if [ -n "${JOBS:-}" ]; then
    case $JOBS in *[!0-9]*) die "JOBS must be a number" ;; esac
    [ "$JOBS" -ge 1 ] && [ "$JOBS" -le 8 ] || die "JOBS must be 1 to 8 (this machine's memory rule), not $JOBS"
    njobs=$JOBS; return 0
  fi
  njobs=$(nproc 2>/dev/null || echo 4)
  [ "$njobs" -le 8 ] || njobs=8
}

have_image() {
  command -v "$docker" >/dev/null 2>&1 || return 1
  [ "$("$docker" image inspect -f '{{.Id}}' "$pin_id" 2>/dev/null)" = "$pin_id" ]
}

# The pinned image is here, by its ID. Nothing else is ever run.
verify_image() {
  if [ "$dry" = 1 ]; then
    echo "+ verify the image $pin_id ($pin_tag) is here"
    return 0
  fi
  command -v "$docker" >/dev/null 2>&1 || die "no docker on this machine"
  got=$("$docker" image inspect -f '{{.Id}}' "$pin_id" 2>/dev/null) || \
    die "no image $short_id ($pin_tag) on this machine: $where"
  [ "$got" = "$pin_id" ] || die "the image found for $pin_id is $got, not the pinned one: refused"
  say "image $short_id ($pin_tag) is the pinned one"
}

# Every zip of the pins is in $dl with its pinned sha256.
check_zips() {
  [ -r "$zpins" ] || die "no zip pins at $zpins"
  while read -r sha name _url; do
    case $sha in ''|'#'*) continue ;; esac
    [ -f "$dl/$name" ] || die "$dl/$name is missing: it comes from the rover repo (rover-bot: make cross-fetch, under its recorded review); this repo never downloads it"
    got=$(sha256sum "$dl/$name" | cut -d' ' -f1)
    [ "$got" = "$sha" ] || die "$dl/$name has sha256 $got, not the pinned $sha: refused"
  done < "$zpins"
}

# git_in DIR ARGS...: git about the checkout at DIR and nothing else. A caller's git environment
# (a pre-push hook exports GIT_DIR, GIT_INDEX_FILE, ...) would otherwise make git describe the repo it
# names, not the tree this script mounts into the container. `git -C` finds a worktree's .git file too.
git_in() {
  _d=$1; shift
  env -u GIT_DIR -u GIT_WORK_TREE -u GIT_INDEX_FILE -u GIT_COMMON_DIR -u GIT_PREFIX \
    -u GIT_OBJECT_DIRECTORY -u GIT_ALTERNATE_OBJECT_DIRECTORIES -u GIT_NAMESPACE \
    git -C "$_d" "$@"
}

# The checkout at DIR is a git tree whose top is DIR itself (not a directory inside some other repo).
own_checkout() {
  _top=$(git_in "$1" rev-parse --show-toplevel 2>/dev/null) || die "$1 is not a git checkout"
  [ "$(cd "$_top" && pwd -P)" = "$(cd "$1" && pwd -P)" ] || die "$1 is not the top of a git checkout (its top is $_top)"
}

biped_dirty() { own_checkout "$root"; if git_in "$root" status --porcelain --untracked-files=no | grep -q .; then echo 1; else echo 0; fi; }
rc_dirty() { own_checkout "$rcdir"; if git_in "$rcdir" status --porcelain -- core schemas | grep -q .; then echo 1; else echo 0; fi; }
biped_commit() { own_checkout "$root"; git_in "$root" rev-parse HEAD; }
rc_commit() { own_checkout "$rcdir"; git_in "$rcdir" rev-parse HEAD; }
biped_version() { git_in "$root" describe --always --dirty; }

# Nothing under CROSS_OUT may be a symlink or anything but a regular file or directory: the container
# wrote there, and what is there is copied to the Pi.
check_out() {
  [ -d "$out" ] || return 0
  odd=$(find "$out" ! -type f ! -type d | head -n 5 | tr '\n' ' ')
  [ -z "$odd" ] || die "$out holds something that is not a regular file or directory (a symlink?): $odd"
}

sources() {
  own_checkout "$root"; own_checkout "$rcdir"
  echo "biped_commit=$(biped_commit)"
  echo "biped_dirty=$(biped_dirty)"
  echo "robo_control_commit=$(rc_commit)"
  echo "robo_control_dirty=$(rc_dirty)"
  echo "bipedd_version=$(biped_version)"
}

build() {
  [ -f "$rcdir/core/CMakeLists.txt" ] && [ -f "$rcdir/schemas/robo_v1.proto" ] || die "ROBO_CONTROL_DIR=$rcdir has no core/ and schemas/"
  [ -f "$root/build/policy/deployed/linkproto/cmd_envelope.h" ] || die "no command envelope in build/policy/deployed: make envelope (make cross-build does it first)"
  job_count
  check_zips
  verify_image
  # own_checkout here, in this shell: inside $(...) its die would not stop the script.
  own_checkout "$root"; own_checkout "$rcdir"
  bc=$(biped_commit)
  rcc=$(rc_commit)
  bd=$(biped_dirty)
  rd=$(rc_dirty)
  ver=$(biped_version)
  say "bipedd $ver: biped $(echo "$bc" | cut -c1-7)$([ "$bd" = 1 ] && echo ' (dirty)'), robo-control $(echo "$rcc" | cut -c1-7)$([ "$rd" = 1 ] && echo ' (dirty)'), into $out"
  mkdir -p "$out" "$work"
  run "$docker" run --rm --network none --user "$(id -u):$(id -g)" \
    --cap-drop ALL --security-opt no-new-privileges --read-only \
    --tmpfs /tmp:rw,exec,nosuid,size=512m --pids-limit 4096 --memory "${CROSS_MEMORY:-8g}" \
    -e HOME=/tmp -e JOBS="$njobs" \
    -e BIPED_COMMIT="$bc" -e BIPED_DIRTY="$bd" -e RC_COMMIT="$rcc" -e RC_DIRTY="$rd" \
    -e BIPEDD_VERSION="$ver" -e CROSS_IMAGE="$pin_tag $pin_id" \
    -v "$root:/src:ro" -v "$rcdir/core:/rc/core:ro" -v "$rcdir/schemas:/rc/schemas:ro" -v "$dl:/dl:ro" \
    -v "$out:/out" -v "$work:/work" \
    "$pin_id" sh /src/pi/cross/inside-build.sh
  [ "$dry" = 1 ] && return 0
  check_out
  [ -f "$out/manifest" ] && [ -f "$out/bipedd" ] || die "the build left no bipedd and manifest in $out"
  say "$out/bipedd: $(wc -c < "$out/bipedd" | tr -d ' ') bytes, sha256 $(sha256sum "$out/bipedd" | cut -d' ' -f1)"
}

[ $# -eq 1 ] || usage
case $1 in
  build) build ;;
  gate)
    if ! have_image; then
      echo "cross-gate: skipped: no cross image ($short_id, $pin_tag) on this machine; $where"
      exit 0
    fi
    build
    say "gate: bipedd cross-built for the Pi in the pinned image, and check-binaries.sh passed"
    ;;
  verify) verify_image ;;
  have-image) have_image ;;
  sources) sources ;;
  biped-dirty) biped_dirty ;;
  biped-commit) biped_commit ;;
  *) usage ;;
esac
