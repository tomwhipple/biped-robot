# Git hooks

The repo ships a versioned pre-push hook that runs the full acceptance-gate
set locally before a push. GitHub Actions CI is disabled (2026-09-16), so the
hook is the **only** gate — everything CI used to check now runs on your
machine.

## Enable (once per clone)

```bash
git config core.hooksPath .githooks
```

This points git at the versioned `.githooks/` directory instead of the
per-clone `.git/hooks/` (which is not portable and does not survive a fresh
clone). Everyone who clones the repo runs the same hook.

## What it runs

The hook diffs each pushed ref against the remote's tip (a new branch
against its merge base with `origin/main`, renames counted as a delete and an
add) and runs only the gates the change can reach. It prints which gates ran
and why. A push it cannot diff runs everything.

- **Docs-only push**: every changed file is one no gate reads. That means
  anything under `docs/`, `*.md`, images (`png`, `jpg`, `gif`, `svg`,
  `webp`), PDFs, HTML reports (`night_summary.html`), `.github/` and
  `.claude/`. It runs no gate. Neither the test suites, the modules they
  import, nor the firmware build read these files; code mentions them only
  in comments, or writes them.
- **C/C++ push**: some other changed file is a C/C++ source or header
  anywhere, anything under `firmware/`, or the root `.clang-tidy`. It runs
  every gate.
- **Any other push** runs the Python gates. The suites read `sim/`, `cad/`
  (the plant's meshes), `tools/`, `link/`, `firmware/` sources and headers,
  and `experiments/`, so every non-docs file triggers both.
- **A push that changes what bipedd reads** — `pi/bipedd/`, `pi/cross/`,
  `link/`, `firmware/components/linkproto/`, `robo/`, `mk/bipedd.mk` or
  `mk/cross.mk` — also runs the bipedd gates, beside the others. C++ under `pi/` is C/C++ like any other, so
  it turns the C/C++ gates on too.

Python gates (every push but a docs-only one):

- **link-tests** — `python3 -m pytest tests/ -q`: protocol, sources, and the
  console e2e suite. **Hard** (needs pytest + numpy installed).
- **sil-suite** — `python3 -m pytest sim/sil -q`: the firmware's control code
  against the CPU plant. **Hard**; tests that need the deployed run's
  gitignored artifacts skip with a reason. On a push with no C/C++ changes the hook
  first builds only its library, `make -C firmware/host sil`.

C/C++ pushes only:

- **host check** — `make -C firmware/host check`: the ASan/UBSan host gate
  (the thing that caught the `mjpeg.cpp` format-truncation break) plus the
  `bimo_tui` console build. On macOS also `deps` + `gui`; on Linux the gui
  half is tolerant until the GUI port lands. **Hard.**
- **cmake-ctest** — configure/build/ctest of `firmware/host`, keeping
  CMakeLists.txt and the Makefile in step. **Hard when cmake is installed**;
  skips with a note when it isn't.
- **clang-tidy** (host) — `run-clang-tidy` over the host build with the
  repo's `.clang-tidy` (WarningsAsErrors), then over `pi/bipedd`
  (`make tidy-bipedd`, from its own build directory `build/bipedd-tidy`).
  Runs when clang-tidy is installed. Without robo-control or zenoh-cpp only
  bipedd's bus-free half can be configured; it checks that and says so.
- **clang-tidy-gui** — `firmware/host/clang-tidy-gui.sh` over the GUI/console
  sources. Runs when clang-tidy is installed (fetches the pinned imgui/stb
  deps first).
- **cppcheck** — `firmware/host/cppcheck.sh`, whole-program (the firmware,
  the consoles and `pi/bipedd`), fails on ANY finding. Runs when cppcheck is
  installed.
- **esp32-build** — `idf.py build` of the project in `firmware/` (the TARGET
  link; no flashing), and again with the power-lite and the
  leg-odometry build options (`make firmware-powerlite`, `make
  firmware-legodom`), so an image nobody flashes yet cannot rot, and with the
  get-up profile and power lite (`make firmware-v6arkneel-powerlite`), the
  first get-up the robot gets; no profile leaves less static RAM. Every one fails when it leaves less than
  8 KB of static DRAM or IRAM (`tools/fw_ram.py`, `FW_RAM_FLOOR` in
  `mk/firmware.mk`).
  Detection: `idf.py` on PATH, else `$IDF_PATH/export.sh`,
  else `~/.espressif/frameworks/esp-idf-v5.4`. Blocks the push when no
  toolchain is found unless `SKIP_ESP32=1` is set.

bipedd pushes (see above):

- **bipedd** — `make bipedd-gate`: `make bipedd-prereq`, then
  `make bipedd-test`, which builds the Pi's daemon
  ([pi/bipedd/README.md](../pi/bipedd/README.md)) against robo-control,
  runs its unit tests, and runs its pytest suite: the real binary against
  `link/link_twin.py` on loopback, each test on a bus namespace of its own,
  on robo-control's interpreter (`$ROBO_CONTROL_DIR/.venv/bin/python`).
  **Hard.** It needs a robo-control checkout (`ROBO_CONTROL_DIR`, default
  `../robo-control`), that checkout's venv, zenoh-c/zenoh-cpp and protobuf
  (`CMAKE_PREFIX_PATH`; `~/.local/opt/robo-native` when it exists and the
  variable is unset) and `protoc`. When any is missing, `bipedd-prereq`
  prints one line per missing piece saying how to provide it, and the gate
  **fails**, as a missing ESP-IDF fails esp32-build. `SKIP_BIPEDD=1` turns
  that into a printed SKIP on a machine that cannot have them; on host
  `mira`, where they are installed, it is ignored and the gate never skips.
- **bipedd cross** — `make cross-gate`, after the bipedd gate in the same
  chain (the two builds never run side by side): bipedd cross-built for the
  Pi in the pinned cross image (`pi/cross/image.pin`, rover-bot's reviewed
  image) with no network, into `build/pi-gate`, and the binary checked by
  `pi/cross/check-binaries.sh` (aarch64, only the Pi's libraries, no
  RPATH/RUNPATH, symbol versions the Pi's Debian 13 has). **Hard where the
  image is on the machine**; elsewhere it prints `skipped: no cross image`
  and passes. It never builds or pulls an image and never downloads the
  zenoh zips (both come from the rover repo; see
  [pi/README.md](../pi/README.md)).

Toolchain-guarded gates (cmake, clang-tidy, cppcheck, esp32) print a SKIP
note when the tool is absent, and the C/C++, Python and bipedd gates print
one when the push does not reach them — a skip is visible in the hook
output, never silent.

## Escape hatches

```bash
git push --no-verify    # skip all gates (you know what you're doing)
SKIP_ESP32=1 git push   # skip just the esp32-build gate
SKIP_BIPEDD=1 git push  # skip the bipedd gate where its prerequisites are missing (not on mira)
PREPUSH_ALL=1 git push  # run every gate, whatever the push changes
```
