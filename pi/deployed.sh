#!/bin/sh
# The Pi's half of `make pi-deployed`, piped there over ssh (`sh -s < pi/deployed.sh`): what the biped's Pi
# runs, against the checkout `make pi-deployed` was run in (rover-bot pi/deployed.sh, for bipedd). It changes
# nothing and needs no sudo.
#
# It reports: the deployed manifest (/usr/local/share/biped/manifest: the commits, dirty or not, bipedd's
# version, the build); whether /usr/local/bin/bipedd is the manifest's file and its --version; the
# previous binary kept by the installer; the service (active, enabled, since when, main PID, restarts)
# and whether it started after the program was installed; the halt units; whether the installed units
# are this checkout's; /etc/biped.conf's board address and pi_halt; where ldd resolves libzenohc.so and
# whether that file is the pinned one. The last line is the verdict.
#
# Exit 0 only when the Pi runs this checkout's build: the manifest names WANT_COMMIT and neither the
# build nor this checkout is dirty, the installed bipedd is the manifest's file, bipedd is active and
# enabled and started after it was installed, biped-halt.path is active and enabled, the installed units
# are this checkout's (WANT_UNITS), and libzenohc.so resolves to the pinned /usr/lib/libzenohc.so.
# Exit 1 otherwise.
#
# Environment, from `make pi-deployed`: WANT_COMMIT (this checkout's HEAD), WANT_DIRTY (0 or 1: this
# checkout's tracked files differ from it), WANT_UNITS ("<unit>=<sha256> ..." of this checkout's pi/
# units), ZLIB_PIN ("<size> <sha256>", pi/zenoh-lib.pins' lib line). For tests only: DEPLOY_PREFIX,
# DEPLOY_UNIT_DIR, DEPLOY_CONF, DEPLOY_ZENOH_LIB, DEPLOY_LDD (as pi/deploy.sh).
set -u
prefix=${DEPLOY_PREFIX:-/usr/local}
units=${DEPLOY_UNIT_DIR:-/etc/systemd/system}
conf=${DEPLOY_CONF:-/etc/biped.conf}
zlib=${DEPLOY_ZENOH_LIB:-/usr/lib/libzenohc.so}
ldd=${DEPLOY_LDD:-ldd}
bin=$prefix/bin/bipedd
man=$prefix/share/biped/manifest
want_commit=${WANT_COMMIT:-}
want_dirty=${WANT_DIRTY:-0}
bad=
no() { bad="$bad; $*"; }
sha_of() { sha256sum "$1" 2>/dev/null | cut -d' ' -f1; }
short() { printf '%s' "$1" | cut -c1-"${2:-7}"; }

# --- the manifest and the program
if [ ! -r "$man" ]; then
  echo "manifest: none at $man: nothing was deployed from a cross-build yet (make pi-deploy)"
  no "no deployed manifest"
  commit=
else
  field() { sed -n "s/^$1=//p" "$man" | head -n 1; }
  commit=$(field biped_commit)
  state=clean; [ "$(field biped_dirty)" = 0 ] || { state=DIRTY; no "the deployed build is of a dirty tree"; }
  rcstate=clean; [ "$(field robo_control_dirty)" = 0 ] || rcstate=dirty
  echo "manifest: biped $(short "$commit") ($state), robo-control $(short "$(field robo_control_commit)") ($rcstate), bipedd $(field bipedd_version)"
  echo "build: $(field built_at), $(field toolchain), image $(field image)"
  want=$(sed -n 's/^file=bipedd sha256=\([0-9a-f]\{64\}\) size=.*/\1/p' "$man" | head -n 1)
  if [ ! -f "$bin" ]; then
    echo "program: $bin is NOT INSTALLED"; no "bipedd is not installed"
  elif [ "$(sha_of "$bin")" = "$want" ]; then
    echo "program: $bin is the manifest's file (sha256 $(short "$want" 12))"
  else
    echo "program: $bin DIFFERS from the manifest: $(short "$(sha_of "$bin")" 12), manifest $(short "$want" 12)"
    no "the installed bipedd is not the manifest's"
  fi
fi
[ ! -x "$bin" ] || echo "version: $("$bin" --version 2>&1)"
if [ -f "$prefix/bin/bipedd.prev" ]; then
  echo "previous: $prefix/bin/bipedd.prev ($("$prefix/bin/bipedd.prev" --version 2>&1)), what a failed deploy puts back"
else
  echo "previous: none kept"
fi

# --- against this checkout
if [ -z "$want_commit" ]; then
  no "no WANT_COMMIT given (make pi-deployed passes this checkout's HEAD)"
elif [ "$commit" != "$want_commit" ]; then
  echo "checkout: this checkout is $(short "$want_commit"); the Pi runs $(short "${commit:-nothing}")"
  no "the Pi runs $(short "${commit:-nothing}"), this checkout is $(short "$want_commit")"
fi
[ "$want_dirty" = 0 ] || no "this checkout has uncommitted changes, which no build on the Pi has"

# --- the services
st=$(systemctl is-active bipedd 2>/dev/null); en=$(systemctl is-enabled bipedd 2>/dev/null)
since=$(systemctl show -P ActiveEnterTimestamp bipedd 2>/dev/null)
echo "service: bipedd ${st:-unknown}, ${en:-unknown}, since ${since:-never}, main PID $(systemctl show -P MainPID bipedd 2>/dev/null), restarted $(systemctl show -P NRestarts bipedd 2>/dev/null) time(s)"
[ "$st" = active ] || no "bipedd is ${st:-not} active"
[ "$en" = enabled ] || no "bipedd is ${en:-not} enabled"
if [ "$st" = active ] && [ -f "$bin" ] && [ -n "$since" ]; then
  started=$(date -d "$since" +%s 2>/dev/null || echo 0)
  if [ "$started" -lt "$(stat -c %Y "$bin")" ]; then
    echo "service: bipedd started before $bin was installed: it runs the old program until it restarts"
    no "bipedd runs an older program (restart pending)"
  fi
fi
hst=$(systemctl is-active biped-halt.path 2>/dev/null); hen=$(systemctl is-enabled biped-halt.path 2>/dev/null)
echo "halt: biped-halt.path ${hst:-unknown}, ${hen:-unknown}; biped-halt.service $(systemctl is-active biped-halt.service 2>/dev/null)"
[ "$hst" = active ] && [ "$hen" = enabled ] || no "biped-halt.path is not active and enabled"
for pair in ${WANT_UNITS:-}; do
  u=${pair%%=*}; w=${pair#*=}
  if [ ! -f "$units/$u" ]; then
    echo "unit: $u is NOT INSTALLED"; no "$u is not installed"
  elif [ "$(sha_of "$units/$u")" = "$w" ]; then
    echo "unit: $u is this checkout's"
  else
    echo "unit: $u DIFFERS from this checkout's pi/$u"; no "$u differs from this checkout's"
  fi
done

# --- the settings (reported, not judged)
if [ -f "$conf" ]; then
  board=$(sed -n 's/^[[:space:]]*board_host[[:space:]]*=[[:space:]]*\([^#[:space:]]*\).*/\1/p' "$conf" | tail -n 1)
  port=$(sed -n 's/^[[:space:]]*board_port[[:space:]]*=[[:space:]]*\([^#[:space:]]*\).*/\1/p' "$conf" | tail -n 1)
  halt=$(sed -n 's/^[[:space:]]*pi_halt[[:space:]]*=[[:space:]]*\([^#[:space:]]*\).*/\1/p' "$conf" | tail -n 1)
  if [ -n "$board" ]; then
    echo "conf: $conf: board_host = $board${port:+:$port}: bipedd is that board's only commander"
  else
    echo "conf: $conf: no board address: bipedd sends nothing"
  fi
  echo "conf: pi_halt ${halt:-on}"
else
  echo "conf: no $conf: no board address, pi_halt on"
fi

# --- the zenoh library
if [ -f "$bin" ]; then
  zl=$(env -u LD_LIBRARY_PATH -u LD_PRELOAD "$ldd" "$bin" 2>/dev/null | awk '$1 == "libzenohc.so" && $2 == "=>" { print $3; exit }')
  if [ -n "$zl" ] && { [ "$zl" = "$zlib" ] || [ "$(readlink -f "$zl")" = "$zlib" ]; }; then
    msg="libzenohc: ldd resolves it to $zl"
    if [ -n "${ZLIB_PIN:-}" ]; then
      set -- $ZLIB_PIN
      if [ "$(wc -c < "$zlib" | tr -d ' ')" = "$1" ] && [ "$(sha_of "$zlib")" = "$2" ]; then
        msg="$msg, the pinned file"
      else
        msg="$msg, which is NOT the pinned file"; no "$zlib is not the pinned libzenohc"
      fi
    fi
    echo "$msg"
  else
    echo "libzenohc: ldd resolves it to ${zl:-nothing}, not $zlib"; no "libzenohc.so does not resolve to $zlib"
  fi
fi

if [ -z "$bad" ]; then
  echo "deployed: the Pi runs this checkout's build ($(short "$want_commit"))"
  exit 0
fi
echo "deployed: NOT this checkout's build:${bad#;}"
exit 1
