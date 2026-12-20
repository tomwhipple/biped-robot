#!/bin/sh
# The Pi's half of `make pi-deploy`, run ON THE PI as the login user (who has sudo): installs the bipedd that
# `make pi-deploy` cross-built on the lab server and sent, with its manifest, to ~/$PI_DIR/deploy-in, beside
# this script's ~/$PI_DIR/pi (rover-bot pi/deploy.sh, for one program). Nothing is compiled here.
#
# Before anything is installed, it refuses (exit 1) when:
#   * the Pi has no `robot` account (the service runs as robot);
#   * there is no manifest, it names no biped or robo-control commit, or it carries a note ("NOT
#     DEPLOYABLE"); or it says a tree was dirty, unless ALLOW_DIRTY=1;
#   * bipedd was not sent, is not executable, or its sha256 or size is not the manifest's, or its
#     --version is not the manifest's bipedd_version;
#   * /usr/lib/libzenohc.so is not the pinned file (pi/zenoh-lib.pins: size and sha256; pi/board-buslibs.sh
#     installs it: make pi-setup);
#   * `ldd bipedd` (with no LD_LIBRARY_PATH or LD_PRELOAD) finds a library missing, or does not resolve
#     libzenohc.so to /usr/lib/libzenohc.so (the dependency review of the Pi's zenoh packages).
#
# Then, each only where it differs from what is installed (as root, owner root:root):
#   * /etc/systemd/system/bipedd.service, biped-halt.path and biped-halt.service (0644) from pi/;
#   * /etc/biped.conf (0644) from pi/biped.conf, ONLY when no /etc/biped.conf exists: an existing one
#     is never overwritten or edited (it holds the owner's choice of board address);
#   * /usr/local/bin/bipedd (0755), atomically: the new file is installed beside it and renamed over it;
#     the one it replaces is kept as /usr/local/bin/bipedd.prev (one previous binary);
#   * /usr/local/share/biped/deployed.env (BIPED_DESCRIPTION_COMMIT, the --description-commit);
#   * `ldd /usr/local/bin/bipedd` again: the service is never started unless libzenohc.so resolves to
#     /usr/lib/libzenohc.so;
#   * systemctl daemon-reload when a unit changed; biped-halt.path enabled and started; bipedd enabled,
#     and restarted when its program, unit or deployed.env changed (started when it is not running);
#   * after a (re)start it waits DEPLOY_SETTLE seconds, then requires bipedd active with the same main
#     PID a second later, and prints its first journal lines. If it does not stay up, the previous binary
#     (bipedd.prev) and deployed.env are put back and bipedd restarted on them, and the script exits 1;
#     with no previous binary it says so and exits 1;
#   * /usr/local/share/biped/manifest, last, only on success: `make pi-deployed` reads it.
# Run again with nothing new, it changes nothing and calls no sudo.
#
# Usage: deploy.sh            install and (re)start
#        deploy.sh --check    report what it would do; no sudo, no change. Exit 0 when the Pi already
#                             runs this set (installed, units current, both units active and enabled)
#
# Sudo is used for: install (the program, units, conf, deployed.env, manifest), mv (the program into
# place), systemctl daemon-reload/enable/start/restart, journalctl (to read bipedd's first lines).
#
# Exit status: 0 done (--check: nothing to do); 1 refused, failed, or (--check) something to do;
# 64 bad argument.
#
# Environment: ALLOW_DIRTY (0 or 1; default 0), DEPLOY_SETTLE (seconds before the running check,
# default 3). For tests (tests/test_pi_deploy.py) only: DEPLOY_IN (default ../deploy-in beside pi/),
# DEPLOY_PREFIX (default /usr/local), DEPLOY_UNIT_DIR (/etc/systemd/system), DEPLOY_CONF
# (/etc/biped.conf), DEPLOY_ZENOH_LIB (/usr/lib/libzenohc.so), DEPLOY_OWNER (root:root), DEPLOY_LDD (ldd),
# SUDO (default sudo; may be empty).
set -eu

usage() { echo "usage: deploy.sh [--check]" >&2; exit 64; }
check=0
[ $# -le 1 ] || usage
for a in "$@"; do
  case $a in --check) check=1 ;; *) usage ;; esac
done

here=$(cd "$(dirname "$0")" && pwd)
in=${DEPLOY_IN:-$here/../deploy-in}
prefix=${DEPLOY_PREFIX:-/usr/local}
units=${DEPLOY_UNIT_DIR:-/etc/systemd/system}
conf=${DEPLOY_CONF:-/etc/biped.conf}
zlib=${DEPLOY_ZENOH_LIB:-/usr/lib/libzenohc.so}
owner=${DEPLOY_OWNER:-root:root}
sudo=${SUDO-sudo}
ldd=${DEPLOY_LDD:-ldd}
settle=${DEPLOY_SETTLE:-3}
allow=${ALLOW_DIRTY:-0}
bin=$prefix/bin/bipedd
prev=$prefix/bin/bipedd.prev
share=$prefix/share/biped
man=$in/manifest
uown=${owner%%:*}
gown=${owner#*:}
case $allow in 0|1) ;; *) echo "deploy: ALLOW_DIRTY must be 0 or 1" >&2; exit 64 ;; esac
case $settle in ''|*[!0-9]*) echo "deploy: DEPLOY_SETTLE must be whole seconds" >&2; exit 64 ;; esac

die() { echo "deploy: $*" >&2; exit 1; }
say() { echo "deploy: $*"; }
sha_of() { sha256sum "$1" | cut -d' ' -f1; }
tmp=$(mktemp -d)
trap 'rm -f "$tmp/deployed.env" "$tmp/deployed.env.old"; rmdir "$tmp"' EXIT

# ---------------------------------------------------------------- what came, before anything else
id -u robot >/dev/null 2>&1 || die "this Pi has no robot account, which bipedd runs as"
[ -r "$man" ] || die "no manifest at $man: run make pi-deploy on the lab server, which builds and sends bipedd"
field() { sed -n "s/^$1=//p" "$man" | head -n 1; }
hex40() { case $1 in *[!0-9a-f]*|'') return 1 ;; esac; [ ${#1} -eq 40 ]; }
commit=$(field biped_commit); dirty=$(field biped_dirty)
rcc=$(field robo_control_commit); rcd=$(field robo_control_dirty)
version=$(field bipedd_version)
hex40 "$commit" || die "the manifest names no biped commit (biped_commit=$commit)"
hex40 "$rcc" || die "the manifest names no robo-control commit (robo_control_commit=$rcc)"
case $dirty$rcd in [01][01]) ;; *) die "the manifest's dirty flags are not 0 or 1" ;; esac
[ -n "$version" ] || die "the manifest names no bipedd_version"
note=$(field note)
[ -z "$note" ] || die "the manifest says: $note"
if [ "$dirty" = 1 ] || [ "$rcd" = 1 ]; then
  [ "$allow" = 1 ] || die "bipedd was built from a dirty tree (biped dirty=$dirty, robo-control dirty=$rcd): commit first, or make pi-deploy ALLOW_DIRTY=1"
  say "built from a dirty tree (biped dirty=$dirty, robo-control dirty=$rcd); allowed by ALLOW_DIRTY=1"
fi
want=$(sed -n 's/^file=bipedd sha256=\([0-9a-f]\{64\}\) size=\([0-9]*\)$/\1/p' "$man" | head -n 1)
size=$(sed -n 's/^file=bipedd sha256=\([0-9a-f]\{64\}\) size=\([0-9]*\)$/\2/p' "$man" | head -n 1)
[ -n "$want" ] && [ -n "$size" ] || die "bipedd is not in the manifest"
[ -f "$in/bipedd" ] && [ ! -L "$in/bipedd" ] || die "bipedd was not sent ($in/bipedd)"
got=$(sha_of "$in/bipedd")
[ "$got" = "$want" ] || die "bipedd has sha256 $got, not the manifest's $want: nothing installed"
[ "$(wc -c < "$in/bipedd" | tr -d ' ')" = "$size" ] || die "bipedd is not the manifest's $size bytes"
[ -x "$in/bipedd" ] || die "bipedd is not executable"
desc=$(printf '%s' "$commit" | cut -c1-7)
[ "$dirty" = 0 ] || desc="$desc-dirty"

# The pinned zenoh library, as pi/board-buslibs.sh installed it.
pins=$here/zenoh-lib.pins
[ -r "$pins" ] || die "no $pins"
set -- $(awk '$1 == "lib" { print $2, $3; exit }' "$pins")
[ $# -eq 2 ] || die "$pins has no lib line"
lib_size=$1 lib_sha=$2
[ -f "$zlib" ] && [ ! -L "$zlib" ] && [ "$(wc -c < "$zlib" | tr -d ' ')" = "$lib_size" ] && [ "$(sha_of "$zlib")" = "$lib_sha" ] || \
  die "$zlib is not the pinned libzenohc ($lib_size bytes, sha256 $lib_sha): set the Pi up first (make pi-setup; pi/board-buslibs.sh)"

# ldd_ok FILE: every library found, and libzenohc.so resolved to $zlib, with no library path or preload
# of the caller's. Prints why not.
ldd_ok() {
  out=$(env -u LD_LIBRARY_PATH -u LD_PRELOAD "$ldd" "$1" 2>&1) || { echo "deploy: ldd $1 failed: $out" >&2; return 1; }
  if printf '%s\n' "$out" | grep -q 'not found'; then
    echo "deploy: $1 needs a library this Pi lacks: $(printf '%s\n' "$out" | grep 'not found' | tr -s ' \t' ' ' | tr '\n' ';')" >&2
    return 1
  fi
  zl=$(printf '%s\n' "$out" | awk '$1 == "libzenohc.so" && $2 == "=>" { print $3; exit }')
  [ -n "$zl" ] || { echo "deploy: ldd $1 does not list libzenohc.so" >&2; return 1; }
  if [ "$zl" != "$zlib" ]; then
    if [ "$(readlink -f "$zl")" = "$zlib" ]; then
      echo "deploy: ldd resolves libzenohc.so as $zl, which is $zlib (a directory symlink)"
    else
      echo "deploy: ldd $1 resolves libzenohc.so to $zl, not $zlib" >&2
      return 1
    fi
  fi
  return 0
}
ldd_ok "$in/bipedd" || die "the sent bipedd would not run against this Pi's libraries: nothing installed"
vline=$("$in/bipedd" --version 2>&1) || die "bipedd --version fails: $vline"
case "$vline" in "bipedd $version "*) ;; *) die "bipedd --version says '$vline', the manifest says bipedd_version=$version" ;; esac

# ---------------------------------------------------------------- what differs
printf 'BIPED_DESCRIPTION_COMMIT=%s\n' "$desc" > "$tmp/deployed.env"
cur=$(sha_of "$bin" 2>/dev/null || true)
need_bin=0; [ "$cur" = "$want" ] || need_bin=1
need_units=
for u in bipedd.service biped-halt.path biped-halt.service; do
  cmp -s "$here/$u" "$units/$u" || need_units="$need_units $u"
done
need_conf=0; [ -e "$conf" ] || need_conf=1
need_env=0; cmp -s "$tmp/deployed.env" "$share/deployed.env" || need_env=1
need_man=1
if [ -r "$share/manifest" ] && [ "$(grep -v '^built_at=' "$share/manifest")" = "$(grep -v '^built_at=' "$man")" ]; then need_man=0; fi
active() { systemctl is-active --quiet "$1"; }
enabled() { systemctl is-enabled --quiet "$1"; }

if [ "$check" = 1 ]; then
  todo=0
  if [ "$need_bin" = 1 ]; then say "would install $bin ($version, sha256 $(echo "$want" | cut -c1-12); installed: ${cur:-none})"; todo=1
  else say "$bin is this build ($version)"; fi
  for u in $need_units; do say "would install $units/$u"; todo=1; done
  if [ "$need_conf" = 1 ]; then say "would install $conf from pi/biped.conf (no board address: bipedd sends nothing)"; todo=1
  else say "$conf exists and is left as it is"; fi
  [ "$need_env" = 0 ] || { say "would set the description commit to $desc"; todo=1; }
  [ "$need_man" = 0 ] || { say "would install the manifest ($desc)"; todo=1; }
  for s in biped-halt.path bipedd; do
    enabled "$s" || { say "would enable $s"; todo=1; }
    active "$s" || { say "would start $s"; todo=1; }
  done
  if [ "$todo" = 0 ]; then say "check: the Pi runs this build ($desc), nothing to do"; exit 0; fi
  say "check: something to do (above); nothing was changed"
  exit 1
fi

# ---------------------------------------------------------------- install
put() {   # put SRC DST MODE
  $sudo install -D -m "$3" -o "$uown" -g "$gown" "$1" "$2" || die "could not install $2"
  say "installed $2"
}
units_changed=0
bipedd_changed=0
halt_changed=0
for u in $need_units; do
  put "$here/$u" "$units/$u" 644
  units_changed=1
  case $u in bipedd.service) bipedd_changed=1 ;; *) halt_changed=1 ;; esac
done
if [ "$need_conf" = 1 ]; then
  put "$here/biped.conf" "$conf" 644
  say "$conf has no board address: bipedd is on the bus and sends nothing until the owner sets board_host there"
fi

had_prev=0
if [ "$need_bin" = 1 ]; then
  if [ -f "$bin" ]; then
    $sudo install -m 755 -o "$uown" -g "$gown" "$bin" "$prefix/bin/.bipedd.prev.new" || die "could not keep the previous bipedd"
    $sudo mv -f "$prefix/bin/.bipedd.prev.new" "$prev" || die "could not keep the previous bipedd"
    had_prev=1
    say "kept the previous bipedd as $prev"
  fi
  $sudo install -D -m 755 -o "$uown" -g "$gown" "$in/bipedd" "$prefix/bin/.bipedd.new" || die "could not install bipedd"
  $sudo mv -f "$prefix/bin/.bipedd.new" "$bin" || die "could not put bipedd in place"
  [ "$(sha_of "$bin")" = "$want" ] || die "the installed $bin is not the manifest's file"
  say "installed $bin ($version)"
  bipedd_changed=1
fi
if [ "$need_env" = 1 ]; then
  [ ! -f "$share/deployed.env" ] || cp "$share/deployed.env" "$tmp/deployed.env.old"
  put "$tmp/deployed.env" "$share/deployed.env" 644
  bipedd_changed=1
fi

# restore: the previous binary and deployed.env back in place (after a failed start).
restore() {
  $sudo install -m 755 -o "$uown" -g "$gown" "$prev" "$prefix/bin/.bipedd.new" && $sudo mv -f "$prefix/bin/.bipedd.new" "$bin" || \
    die "could not put the previous bipedd back"
  if [ -f "$tmp/deployed.env.old" ]; then
    $sudo install -m 644 -o "$uown" -g "$gown" "$tmp/deployed.env.old" "$share/deployed.env" || echo "deploy: could not put the previous deployed.env back" >&2
  fi
  say "put the previous bipedd back ($("$bin" --version 2>&1 || true))"
}

if ! ldd_ok "$bin"; then
  [ "$had_prev" = 0 ] || restore
  die "ldd $bin does not resolve libzenohc.so to $zlib: bipedd was not started"
fi

[ "$units_changed" = 0 ] || $sudo systemctl daemon-reload
enabled biped-halt.path || $sudo systemctl enable --quiet biped-halt.path
if [ "$halt_changed" = 1 ]; then
  $sudo systemctl restart biped-halt.path
elif ! active biped-halt.path; then
  $sudo systemctl start biped-halt.path
fi
enabled bipedd || $sudo systemctl enable --quiet bipedd

# running: active now and a second later, with the same main PID (Restart=always would show a crash
# as a new PID, or as activating).
running() {
  sleep "$settle"
  s1=$(systemctl is-active bipedd 2>/dev/null || true); p1=$(systemctl show -P MainPID bipedd 2>/dev/null || true)
  [ "$settle" = 0 ] || sleep 1
  s2=$(systemctl is-active bipedd 2>/dev/null || true); p2=$(systemctl show -P MainPID bipedd 2>/dev/null || true)
  [ "$s1" = active ] && [ "$s2" = active ] && [ -n "$p1" ] && [ "$p1" != 0 ] && [ "$p1" = "$p2" ]
}
first_lines() {
  $sudo journalctl -u bipedd --since "@$1" --no-pager -o cat 2>/dev/null | head -n 15 | sed 's/^/  | /' || true
}

# A start that systemd itself refuses is judged by running() like one that crashes: no exit here.
started=0
if [ "$bipedd_changed" = 1 ]; then
  say "restarting bipedd"; t0=$(date +%s); $sudo systemctl restart bipedd || true; started=1
elif ! active bipedd; then
  say "starting bipedd"; t0=$(date +%s); $sudo systemctl start bipedd || true; started=1
else
  say "bipedd unchanged, left running"
fi
if [ "$started" = 1 ]; then
  if running; then
    say "bipedd is running; its first lines:"
    first_lines "$t0"
  else
    echo "deploy: FAILED: bipedd did not stay running; its first lines:" >&2
    first_lines "$t0" >&2
    if [ "$had_prev" = 1 ]; then
      restore
      t1=$(date +%s); $sudo systemctl restart bipedd || true
      if running; then say "the previous bipedd runs again"; else echo "deploy: the previous bipedd does not stay running either" >&2; first_lines "$t1" >&2; fi
    elif [ "$need_bin" = 0 ]; then
      echo "deploy: the program itself did not change (its unit or deployed.env did), so there is nothing to put back; systemd keeps restarting it every 2 s (sudo systemctl stop bipedd stops it)" >&2
    else
      echo "deploy: there is no previous bipedd to put back; systemd keeps restarting this one every 2 s (sudo systemctl stop bipedd stops it)" >&2
    fi
    exit 1
  fi
fi

[ "$need_man" = 0 ] || put "$man" "$share/manifest" 644
board=$(sed -n 's/^[[:space:]]*board_host[[:space:]]*=[[:space:]]*\([^#[:space:]]*\).*/\1/p' "$conf" 2>/dev/null | tail -n 1)
halt=$(sed -n 's/^[[:space:]]*pi_halt[[:space:]]*=[[:space:]]*\([^#[:space:]]*\).*/\1/p' "$conf" 2>/dev/null | tail -n 1)
say "bipedd $version (description commit $desc) runs as robot on the lab's bus (namespace robo, tcp port 7447)"
say "board: ${board:-none: no board_host in $conf, nothing is sent to the robot}"
say "low-battery halt: biped-halt.path $(systemctl is-active biped-halt.path 2>/dev/null || true), pi_halt ${halt:-on}"
