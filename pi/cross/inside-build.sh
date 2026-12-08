#!/bin/sh
# Runs INSIDE the cross-build image, started by pi/cross/cross.sh (`make cross-build`). Compiles bipedd
# for the Pi 4 and writes it, with a manifest, to /out (rover-bot pi/cross/inside-build.sh, for one
# program). Never run it on the host.
#
# Mounts (all read-only but /work and /out): /src this checkout (with the generated command envelope in
# build/policy/deployed), /rc/core and /rc/schemas robo-control's, /dl the zenoh release zips (their
# sha256 checked again here). Environment, from cross.sh: BIPED_COMMIT BIPED_DIRTY RC_COMMIT RC_DIRTY
# (from git, on the host), BIPEDD_VERSION (the checkout's `git describe --always --dirty`: the image has
# no git), JOBS (1..8), CROSS_IMAGE.
#
#   1. no network interface but lo, or it stops;
#   2. pi/cross/unpack-zenoh.sh: the pinned zips into a prefix on this container's /tmp (new at every
#      run), the libzenohc .deb and libzenohc.so checked against pi/zenoh-lib.pins (the Pi's);
#   3. bipedd: CMake, Release, the toolchain file aarch64.cmake, the rover's CPU flags, Debian's arm64
#      protobuf 3.21.12 and zenoh-c/zenoh-cpp 1.10.2 from that prefix, no RPATH;
#   4. the link line names that prefix's libzenohc.so, the pinned file, and no other;
#   5. check-binaries.sh (AArch64, NEEDED within allowed-needed.txt, no RPATH/RUNPATH, symbol versions
#      within the Pi's);
#   6. bipedd copied to /out, then the manifest, last.
set -eu

here=$(cd "$(dirname "$0")" && pwd)
src=/src; rc=/rc; dl=/dl; out=/out; work=/work
die() { echo "cross-build: $*" >&2; exit 1; }
say() { echo "cross-build: $*"; }

nics=$(sed 1,2d /proc/net/dev | cut -d: -f1 | tr -d ' ' | tr '\n' ' ')
[ "$nics" = "lo " ] || die "this container has network interfaces other than lo ($nics): run it through pi/cross/cross.sh"
[ -f "$src/pi/bipedd/CMakeLists.txt" ] || die "no checkout at $src"
[ -f "$rc/core/CMakeLists.txt" ] && [ -f "$rc/schemas/robo_v1.proto" ] || die "no robo-control core/ and schemas/ at $rc"
env_dir=$src/build/policy/deployed
[ -f "$env_dir/linkproto/cmd_envelope.h" ] || die "no command envelope at $env_dir (make envelope, on the host)"
: "${BIPED_COMMIT:?}" "${RC_COMMIT:?}" "${BIPEDD_VERSION:?}"
jobs=${JOBS:-4}
case $jobs in ''|*[!0-9]*) die "JOBS must be a number" ;; esac
[ "$jobs" -ge 1 ] && [ "$jobs" -le 8 ] || die "JOBS must be 1 to 8, not $jobs"

# The rover's flags: no CPU feature past the A72's. The prefix maps keep the container's paths out of
# the binary.
cpu='-march=armv8-a+crc -mtune=cortex-a72'
maps='-ffile-prefix-map=/src=src -ffile-prefix-map=/rc=robo-control -ffile-prefix-map=/work=work -ffile-prefix-map=/tmp=tmp'
export PATH=/usr/bin:/bin
mkdir -p "$work/tmp"
export TMPDIR=$work/tmp

# --- zenoh-c and zenoh-cpp: the release's .debs, checked against the pins, unpacked, not installed ---
zroot=/tmp/zenoh-root
sh "$here/unpack-zenoh.sh" "$dl" "$zroot"
zlib=$zroot/usr/lib/libzenohc.so

# --- bipedd ---
b=$work/bipedd
say "bipedd (CMake, Release, -j$jobs), version $BIPEDD_VERSION"
cmake -S "$src/pi/bipedd" -B "$b" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$here/aarch64.cmake" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="$cpu $maps" -DROBO_CONTROL_DIR="$rc" -DBIPEDD_ENVELOPE_DIR="$env_dir" \
  -DBIPEDD_GIT_DESCRIBE="$BIPEDD_VERSION" \
  -DCMAKE_PREFIX_PATH="$zroot/usr" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_SKIP_RPATH=ON >/dev/null
cmake --build "$b" --target bipedd --parallel "$jobs"

# The link line names the unpacked, pinned libzenohc.so and no other libzenohc.
link=$(ninja -C "$b" -t commands bipedd | tail -n 1)
printf '%s\n' "$link" | grep -qF "$zlib" || die "bipedd's link line does not name $zlib: $link"
others=$(printf '%s\n' "$link" | tr ' ' '\n' | grep zenohc | grep -vxF "$zlib" || true)
[ -z "$others" ] || die "bipedd's link line names another zenoh-c library: $others"
say "linked against $zlib ($(wc -c < "$zlib" | tr -d ' ') bytes, the pinned file)"

# --- check, then publish: the program first, the manifest last ---
say "checking the binary"
(cd "$b" && sh "$here/check-binaries.sh" bipedd)
mkdir -p "$out"
rm -f "$out/manifest"
cp "$b/bipedd" "$out/bipedd.new"
mv -f "$out/bipedd.new" "$out/bipedd"
# (libzenohc.so is not shipped: the Pi has the library, and step 2 proved it is the same file.)
BIPED_DIRTY=${BIPED_DIRTY:-0} RC_DIRTY=${RC_DIRTY:-0} CROSS_IMAGE=${CROSS_IMAGE:-unknown} \
CROSS_TOOLCHAIN="$(sed -n 1p /usr/share/rover-cross/compiler.txt 2>/dev/null || echo unknown)" \
CROSS_FLAGS="$cpu; cmake Release" \
  sh "$here/manifest.sh" "$out" bipedd
