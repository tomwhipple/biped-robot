# Working practices for this repo

*For anyone — human or agent — making changes here. The design is
[DESIGN.md](DESIGN.md); how training works is [docs/training.md](docs/training.md).*

<!-- BEGIN common-rules: the same text in biped-robot, robo-control and rover-bot (robo-control#33). Change it in all three together, with the hash in tools/check_common_rules.sh; make prepush checks it. -->
## Common rules (every robot repo)

The robot repos, [biped-robot](https://github.com/tomwhipple/biped-robot),
[robo-control](https://github.com/tomwhipple/robo-control) and
[rover-bot](https://github.com/tomwhipple/rover-bot), share this section word for word; this repo's own
rules follow it. The owner is Tom (GitHub `tomwhipple`). A change to another of these repos follows
that repo's AGENTS.md.

**Identity.** Agents on the lab server (mira) work on GitHub as `hermes-tmw`. The Mac session does its
own GitHub work under its own account once one exists.

**Worktrees.** Never work in a main checkout: it is what the owner runs. Each task gets a fresh
worktree on a new branch from the current default branch (`git fetch`, then
`git worktree add <dir> -b <branch> origin/main`), removed once its work has landed. Never reset, clean,
stash or switch branches in a worktree someone else made.

**Landing a change.**
- A change goes on a branch named `<type>/<issue>-<slug>` (`fix/41-lease-timeout`; the type is `feat`,
  `fix`, `docs`, `test`, `tools`, `infra` or the area it touches) and lands through a pull request whose
  description says `Fixes #N` (`Part of #N` when it does not finish the issue).
- Doc touch-ups (a typo, a wording fix, a corrected number) go straight to the default branch, without
  a branch or pull request, through the pre-push hook like any push.
- Before landing, rebase onto the current default branch. `make prepush` must pass on that rebased
  head, the exact tree that lands; the pull request says what it reported.
- Land by rebase or fast-forward only: `gh pr merge --rebase`, or push the tested commit to the default
  branch as a fast-forward (`git push origin <sha>:main`). No merge commits, no squash.
- Agents land their own work. An open pull request is not waiting on the owner; only `needs-owner`
  holds it. If something breaks after landing, fix it forward the same day or revert it.

**`needs-owner`.** A pull request that lists something only the owner can check before it lands (on
the robot or the bench, a print, a flash, a purchase, a look in CAD or on his Mac, a decision the repo
gives no basis for) carries the `needs-owner` label, starts its description with a
`**Tom:** <what to check>` line and is assigned to him. Agents never land a pull request labelled
`needs-owner`: the owner lands it or removes the label. A check that can wait until after landing needs
no label: land the change and put the check in the issue's **Next**.

**The gate.** `make prepush` is the gate: every check that can run off the robot. The versioned
pre-push hook, `.githooks/pre-push`, runs it before each push (a repo's hook may leave out the gates a
push cannot affect, and says so); `make hooks` turns the hook on once per clone
(`git config core.hooksPath .githooks`, which holds in every worktree). There is no CI: GitHub Actions
runs no gate. A check whose tool is missing says so or fails; it never passes silently. Never
`git push --no-verify`. `make prepush` also checks that this section is unchanged
(`tools/check_common_rules.sh`).

**Issues.** Status lives in GitHub issues and on the
[Robots project](https://github.com/users/tomwhipple/projects/4) (In Progress while someone works on
it, otherwise Todo; priorities are the owner's); documents hold the design, not status. Everything in
progress or planned has an issue, and its body has one shape: **Goal**, **Done so far** (commits, pull
requests and records linked), **Next**, **Blocked by** (what exactly, and by what), **Done when**. When
the status changes, rewrite the body; never stack dated "Updated" notes, and comment only with new
information. When the next step is the owner's, the body's first line is `**Tom:** <action>` and the
issue is assigned to him; unassign him when it is not. Work that needs his Mac (something to look at,
the game pad, macOS) gets the label `agent:mac`, not an assignment. A bloated issue is closed and split
into clear new ones. Labels shared by the three repos: `needs-owner`, `agent:daytime` (for the daytime
run), `agent:mac`, `hold` (leave it alone), `bug`, `enhancement`.

**Hardware.** Agents work on code and in simulation, on the simulated twins. A real robot (its boards,
servos, serial ports and cameras, the rover's Pi) is touched only in a session the owner has set up for
it, under this repo's hardware rules; scheduled and unattended runs never touch it. Anything else that
needs the robot is the owner's next step. Tests and simulations never reach a real robot or the lab's
bus: they use a bus namespace and ports of their own.

**Wiring.** Every circuit board can be unplugged and replaced: a wire reaches a board through a connector
(a header for a crimped housing, a screw terminal, a binding post, a spade tab), never soldered to it.
Choose parts big enough to assemble by hand. Boards already built may keep their soldered leads until
they are replaced (biped-robot#385).

**Documents and data.** Design documents describe the current design only: no "was X, now Y"; history
is in git, and dated records go where this repo keeps them. Recorded data (sessions, video, crash
records) is never committed, except a small example a document needs. A local tool gets a native
window or a terminal, never a web UI.
<!-- END common-rules -->

## Branching

The landing rule is the common one above. Besides doc touch-ups, these go straight to `main` here too:
a report, a regenerated artifact, a number corrected after a bench session. A new capability, a plant
or reward change, a firmware change that will be flashed, a rework of how something is done: those get
a branch, so there is a place to see them whole.

When a PR's primary work is a change or addition of a physical component, include 
rendered images to illustrate the change in the PR message so the reviewer can 
understand the change.

The PR is a record of a substantial change, not a review: the real gates are the ones below, and the
physical ones: a part that prints and fits, a bench measurement.

One kind of change waits for the owner: a **significant change to a printed part** — a new or
reshaped part, a new joint, a layout change. Show it to the owner in CAD (and its print layout, when
asked) before it merges to `main`; its PR carries `needs-owner`. Commit, push the branch and open its
PR meanwhile. Small CAD fixes (a clearance, a corrected number) need no look.

Keep local `main` in sync with `origin/main`: fetch and rebase before working,
push after. `origin/main` moves often — expect to rebase mid-task, and re-check
any claim your change depends on when it does.

Commit at each real milestone without being asked.

## Documentation

The design documents here are the README, DESIGN.md, `docs/*.md` and the
READMEs; they hold the current understanding as well as the current design.
When a change lands, update the doc it affects to the new state. Dated records
— decision records, studies, bench-session write-ups, lessons learned — are
welcome, but they go in
`docs/design-v6/` (records and evidence for the current design) or
`docs/archive/` (everything older), never inside a design document. An
experiment keeps everything specific to it (its tool, rig CAD, figures and
dated session records) together in `experiments/<name>/`; its generated parts
build into `build/<rig>-v<n>/`.

## The gates

Run these *before* committing, and report what they said. The **versioned
pre-push hook is the gate** (common rules); `make hooks` enables it once per
clone (`git config core.hooksPath .githooks`).

The hook runs each gate as its make target, so the target runs it the same
way by hand; `make prepush` runs every gate the hook can. Every push, docs only
included, first checks the common rules (`make common-rules`); a push that runs the
Python gates then checks the venv's GPU stack against its wheel RECORDs
(`make venv-check`, #409).

The hook first builds what every gate reads, alone (`make generated`: the
plant, the policy sets, the test vectors), then runs the gates that share
nothing at the same time: `host` starts with `cmake-check` then `tidy`, `cppcheck` and `firmware` then
`firmware-powerlite` then `firmware-v6arkneel-powerlite` then `firmware-legodom`; `pytest` and `sil-suite` start once `host` is done (they
read what it built); `tidy-gui` starts once all three are done (it may delete
`firmware/host/build`). Each gate's output goes to its own log in
`<git dir>/prepush-logs/<stamp>-<pid>/`, next to the combined
`<stamp>-<pid>.log`, and a failing gate prints `FAIL: <gate>` and its log path.
`PREPUSH_SERIAL=1` runs the gates one at a time. A push that runs gates waits
for any other push's gates on the same machine (one `flock` per user; two
gates side by side with the night training ran mira out of memory on
2026-11-23; `PREPUSH_NOLOCK=1` skips the wait). `make pytest` runs `tests/` in
`PYTEST_WORKERS` pytest-xdist workers (default 8, a capped count: never
`-n auto`; `PYTEST_WORKERS=0` runs one process) with `--dist loadgroup`. A test
module that cannot share a process with another (fixed ports, a fixed shared
path) is listed in `XDIST_GROUPS` in `tests/conftest.py`, which keeps it on one
worker. The tests that run `parity_test.py` go first, and a worker over 4 GB
gives memory back at a module's end: both keep the gate's peak under 45 GB (#458). A new test takes its ports from `free_udp_ports` (`free_port` in
`pi/bipedd/tests`; both reserve them through `tests/ports.py`) or has the process
that uses one bind port 0 and say which it got, and its files from `tmp_path`. `pytest` is pinned in `requirements.txt`: 9.2.0
breaks `--dist loadgroup` (pytest-dev/pytest-xdist #1386, #1407).

| gate                                                                   | covers                                                                                                                                                                                                                                       | in the hook                                                     |
| ---------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------- |
| `make pytest` (`pytest tests/`, in 8 xdist workers)                    | sim physics parity, link protocol, ROM, referee behaviour, the design gates (plant, IK, Gates A/B); power lite's circuit in ngspice (`tests/test_power_lite_sim.py`; skips without a libngspice) | hard, unless the push is docs only                              |
| `make host` (`make -C firmware/host check`)                            | the firmware's pure modules under ASan/UBSan, the SIL golden check, the consoles                                                                                                                                                             | hard, on C/C++ pushes (otherwise only the SIL library is built) |
| `make sil-suite` (`pytest sim/sil`)                                    | the SIL suite: the firmware's control code against the CPU plant, on the deployed run; tests needing that run's gitignored `sim/runs/` or `.silw` skip with a reason                                                                        | hard, unless the push is docs only                              |
| `make cmake-check`: cmake configure / build / ctest of `firmware/host` | CMakeLists.txt and the Makefile agree                                                                                                                                                                                                        | C/C++ pushes, when cmake is installed                           |
| `make tidy`, `make tidy-gui`                                           | `.clang-tidy`, WarningsAsErrors                                                                                                                                                                                                              | C/C++ pushes, when clang-tidy is installed                      |
| `make cppcheck`                                                        | whole-program, fails on any finding                                                                                                                                                                                                          | C/C++ pushes, when cppcheck is installed                        |
| `make firmware`, `make firmware-powerlite`, `make firmware-v6arkneel-powerlite`, `make firmware-legodom` (`idf.py build`, into `build/firmware*`) | the ESP32 target links, with the power-lite and leg-odometry options off and each on, and the get-up profile with power lite; each leaves 8 KB of static RAM (`tools/fw_ram.py`)                                                                                                                                                          | C/C++ pushes, when ESP-IDF is found (`SKIP_ESP32=1` to skip)    |
| `make common-rules` (`tools/check_common_rules.sh`)                     | the common rules at the top of this file are the ones the three robot repos share                                                                                                                                                         | every push, before the other gates                              |
| `make check-cad` (`cad/run_checks.sh`)                                 | swept-ROM interference on the armless and `ARMS=1` builds; printability reports                                                                                                                                                              | not in the hook: run it for any CAD change                      |

A **docs-only push** changes nothing but files no gate reads: anything under
`docs/`, `*.md`, images, PDFs, HTML reports, `.github/` and `.claude/`. It runs
no gate. A **C/C++ push** changes, besides those, a C/C++ source or header
anywhere, anything under `firmware/`, or the root `.clang-tidy`. Other pushes
skip the C/C++ gates. The hook prints which gates a push gets.
`PREPUSH_ALL=1 git push` forces every gate, and so does any push the hook
cannot diff. A toolchain-guarded gate prints a SKIP note when its tool is
absent — a skip is visible, never silent.

## Generated files are generated

Everything generated is built into `build/<version>/<target>/`, which git
ignores: `build/v6/stl`, `build/v6/step`, `build/v6/renders`,
`build/bench-v3/stl` and so on (`paths.py`). That includes what the simulator and
the trainer load: the printed parts' STLs (`build/v6/stl`) and the plant
(`build/v6/sim`: the plant XMLs, the servo meshes they cite, and
`terrain_mosaic.npz`), built by `make plant-data`, which the night harness runs
after every sync of the training clone (`infra/night/night_run.sh`). Resolve them
through `paths.py` (`V6_STL`, `V6_SIM`, `v6_plant(name)`, `resolve_plant(path)`),
never by a `sim/` or `cad/v6/stl` path.

The firmware's policy headers are generated as well, from inputs git does
track, in `firmware/deployed/`: `policies.txt` lists the policy sets (the
deployed one and each profile: its run and net format), `runs/<run>/` holds
each run's `config.json` and `params.pkl`, `q8/<set>.npz` an int8 set's
quantized kernels, and `headers.sha256` the bytes of the headers as deployed.
`make policy` builds every set into `build/policy/<set>/` and fails if a
header comes out different from its pin: then a generator or the plant has
changed what the run compiles to, and only a new deploy may accept that. The
one way to change the policy the robot runs is `make deploy RUN=<run>
[POLICY=<set>] [QUANT=int8]`, which rewrites `firmware/deployed/`; commit it.
`make firmware` therefore needs the Python venv and the plant, as the tests
do.

Git tracks only the generated files below, most because they cannot be rebuilt
from the repo: the flail vectors come from a gitignored recording, the
OrcaSlicer profiles are a snapshot of an external release, power lite's fab
outputs are the files a board house is sent (and need KiCad), and the get-up
references (`sim/getup_ref_v6ar*.npz`, `sim/getup_ref_analytic_roll.json`) are
physics recordings, not rebuildable outputs (a re-record on another toolchain
diverges; `make sim-data` re-records them by hand). The walk references
(`sim/walk_ref_v6ar*.npz`) are tracked as pins: a run's `config.json` names its
reference only as `analytic` or `analyticN`, so the file is what that name
means. They rebuild byte for byte on the body they were recorded on; when a
small body change moves today's plant a little, the file stays and
`tests/walk_ref_pin.py` says how far it may move. A changed gait, or a body
outside that, takes a new N rather than a re-record of an old one. The walking controller's C++ port keeps two more: its
golden traces (`firmware/host/vectors/walkref_golden*.bin`) replay a run in the
gitignored `sim/runs/`, and its constants (`walkref/params.h`) rebuild byte for
byte (`tests/test_walkref_firmware.py` compares) and are tracked only until the
control loop calls the component: then they belong in `build/`, like the policy
headers. The `.silw.json` sidecars
in `sim/sil/weights/` are still tracked: the console's SIM panel lists the runs
it can play from them. The tracked ones **must not be hand-edited**; the
headers carry a "GENERATED by ... do not edit" line:

| file                                                      | generator                                                                                        |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------------------ |
| `firmware/host/vectors/flail_vectors.h`                   | `tools/gen_flail_vectors.py` (from the gitignored 2026-11-01 policy-stand recording in `hw_sessions/`; `--csv` to point elsewhere) |
| `cad/orca/*.json`                                         | `python3 cad/orca_profile.py snapshot [--ref vX.Y.Z]` (OrcaSlicer's profile JSONs at a release tag; [slicing.md](docs/slicing.md)) |
| `pcb/power-lite/power-lite.kicad_sch`, `.kicad_pcb`, `fab/*`, `power-lite.pdf` | `pcb/power-lite/tools/gen_sch.py` from `tools/parts.py`; `tools/route.py` (placement, Freerouting, pours, DRC), or `tools/refresh_fp.py` for a footprint change that keeps every pad; `sh pcb/power-lite/fab.sh` |
| `sim/getup_ref_v6ar*.npz`, `sim/getup_ref_analytic_roll.json` | `make sim-data` (`sim/record_getup_ref.py`), by hand                                          |
| `sim/walk_ref_v6ar*.npz`                                      | `sim/walk_ref_analytic.py record [--vN] --out <file>` (no flag: `analytic`)                   |
| `firmware/host/vectors/walkref_golden*.bin`                    | `tools/gen_walkref_golden.py record` (closed-loop referee episodes of the run named there; `check` re-derives them) |
| `firmware/components/walkref/include/walkref/params.h`        | `tools/gen_walkref_params.py` (`--check` compares)                                             |
| `sim/sil/weights/*.silw.json`                             | `tools/export_policy_weights.py --run <run>` (the sidecar of a run's exported `.silw`)           |
| `robo/robot.json`                                         | `tools/gen_robot_json.py`, after `make plant envelope` (`--check` compares): robo-control reads it from the checkout, so it is tracked; a change of the joints, the command envelope or the body's lengths rewrites it |

Built into `build/`, not tracked:

| built file                                                | generator                                                                                        |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------------------ |
| `build/v6/stl/*`                                          | `make cad` (`cad/v6/parts_v6.py`)                                                                |
| `build/v6/sim/bimo_biped_v6ar.xml`, `build/v6/sim/meshes/*` | `make plant`: `sim/build_v6_inertia.py --write`; the servo meshes: `sim/add_cad_meshes.py --export-servos` |
| `build/v6/sim/bimo_biped_v6ar_meas.xml`, `bimo_biped_v6legs_meas.xml` | `make plant`: `sim/build_v6_inertia.py --measured-stops [--asbuilt-legs] --write` (the joint stops measured on the robot) |
| `build/v6/sim/bimo_biped_v6legs.xml`                      | `make plant`: `sim/build_v6_inertia.py --asbuilt-legs --write` (the legs-only body as built)     |
| `build/v6/sim/bimo_biped_v6legs_meas_sole.xml`            | `make plant`: `sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --write` (the legs-only body, measured joint stops and sole friction) |
| `build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml`      | `make plant`: `sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write` (that body with the best-estimate mass split at the robot's 1621 g, [the record](docs/design-v6/2026-11-29-mass-split.md); opt-in) |
| `build/v6/sim/bimo_biped_v6legs_hang.xml`                 | `make plant`: `sim/build_v6_inertia.py --hang --asbuilt-legs --write` (the legs-only body with its torso welded above stand height, `sim/sil_twin.py --hang`) |
| `build/v6/sim/terrain_mosaic.npz`                         | `make plant-data`: `sim/mjx/gen_terrain_mosaic.py` (seeded)                                       |
| `build/policy/<set>/obs/obs_spec.h`, `vectors/obs_vectors.h` | `make policy`: `tools/gen_obs_spec.py`, from the set's `firmware/deployed/runs/<run>/config.json` and the plant |
| `build/policy/<set>/linkproto/cmd_envelope.{h,py}`, `vectors/cmd_envelope_vectors.h` | `make policy` (`make envelope` alone): `tools/gen_envelope.py`, from the run's `config.json`; `link/protocol.py` reads the `.py` |
| `build/policy/<set>/weights/<run>.silw`, `golden/*.json`  | `make policy`: `tools/export_policy_weights.py`, from the run's `params.pkl`                     |
| `build/policy/<set>/policy/weights.h`, `vectors/policy_vectors.h` | `make policy`: `tools/gen_policy_weights.py`, from that `.silw` (an int8 set: and `firmware/deployed/q8/<set>.npz`) |
| `build/host/vectors/{protocol,flightrec,wcli}_vectors.h`  | `make vectors`: `tools/gen_protocol_vectors.py`, `gen_flightrec_vectors.py`, `gen_wcli_vectors.py` |

The plant XMLs cite their meshes by a `meshdir` relative to `build/v6/sim`
(the repo root), so `build/v6/stl/<part>.stl` and `build/v6/sim/meshes/servo_<k>.stl`
resolve wherever the checkout is. The gates build what they read: `make
pytest` and `make sil-suite` the plant and the policy sets, `make host`,
`make firmware` and the lint gates the policy sets and the vectors; the
pre-push hook builds all of it once, first (`make generated`).

**`make` builds all of it** (`make help` lists the targets), except power
lite's fab outputs, which need KiCad (`fab.sh`). As for compiled
code, make rebuilds what its sources made stale, from file times; a Python
generator's prerequisites are the repo modules it imports (`tools/mkdeps.py`).
`make cad` and `make plant` run on any machine: OCC tessellates differently per
platform, so a rebuilt STL (and servo mesh) keeps the bytes already in `build/` unless
the solid itself changed (`cad/stable_stl.py`); the plant follows the STLs, and
is identical on any machine.
`make clean` empties `build/` and never touches results (`sim/runs/`,
`hw_sessions/`, bench data). The images the docs show are committed beside the
doc (`docs/img/`, `docs/assembly/`, `docs/design-v6/figs/`); `make figures`
renders the ones it knows into `build/` and copies them over.

Rendered movies
(`.mov`/`.mp4`/`.gif`) are **never committed** — they go to
`build/<version>/movies` and are regenerated from the render scripts. Trained policies live in
`sim/runs/` and are gitignored; only `night_summary.html` is committed.

## Training

**Uncommitted code does not get trained.** The training box's tree is a git
clone that pulls before every job (`infra/night/night_run.sh`), so anything not
pushed to `main` is invisible to the trainer. This is not a style rule — an
rsync of a hand-curated file list once silently missed a plant XML and trained
against a stale robot for two days.

Training runs at night (22:00, no new job after 06:45, hard stop 07:00), and
by day when the GPU is idle, started only through `infra/night/day_run.sh`
("Hard limits" in `infra/night/planner_prompt.md` says how; Tom, 2026-12-29).
Simulation work never waits for his answer. GPU BOUNDARY: the 07:00 hard stop
binds EVERY night GPU job on this box, not just night_run-launched trainings.
Standalone GPU runs (foot-contacts probes and friends) must wait for the
hard stop like queued jobs — a probe launched a few minutes after 07:00
starves the daytime GPU owner (vision classify) for hours (2026-10-07
incident: foot_probes.sh launched its probe at 07:05:51, watchdog fired
wichita STARVING; both probes were killed, the backlog drained on GPU).

After every training round, **refresh the visual log**
(`python sim/build_report.py` → `sim/runs/night_summary.html`) — the results
page is how a round is reported.

Never trust MJX numbers alone: a policy is only as good as its CPU-refereed
scorecard, and a referee column is a ranking under a stated plant, not a
prediction of hardware behaviour. Sim scores are gates, not proof. See
[docs/training.md](docs/training.md).

Change one variable per run; a run that changes two cannot say which one
mattered.

## Hardware tests

- **Floor tests run without a catch line** for now (carpet falls have been
  fine, reprints are cheap). Why hip yokes broke:
  [the yoke record](docs/design-v6/2026-11-02-hip-yoke-roll-failure.md).
- **Bench before policy.** A capability claim about the body (a lift, a step, a
  turn, a push recovery, the get-up) is first tried open-loop over the tether,
  with joint readbacks and cameras, and written down — before any training run
  targets it.
- **Calibrate the sim where the question lives.** Before trusting the plant on
  a contact-dominated question, measure the thing (sole friction, speed under
  load, play downstream of the encoders), put it in the plant, or say the plant
  is not calibrated there.
- **Dynamic tests need a stated sim margin and a "go" per attempt**: one motion
  per go, on the floor, never on a table; a spotter in position; torque released
  between runs; reset servos after any fall.
- **Frames are not measurements.** Motion claims come from encoders, the IMU,
  tracked features across frames, or a person's eyes; "cannot tell from the
  camera" is an acceptable answer.
- **One question per failure**: before a local fix, ask whether the same
  symptom would appear if the body simply could not do the thing.
- **Twin first**: before blaming a sensor, run the same command in
  `sim/sil_twin.py` from the same pose and compare.

## Bench safety

The robot is a real machine with torque-producing servos. These rules were each
learned by breaking something:

- **Any bus write is a motion command.** A goal-position write auto-enables
  torque on an STS3215. Never "verify" a calibration against a live robot —
  doing so once broke both feet.
- **Opening the serial port reboots the board**, which eats the first command
  sent after connecting. Drain and verify before any state-writing command; this
  silently saved a wrong calibration once.
- **Check torque before any bench run.** Servos have been found with torque
  dropped overnight, refusing goal writes with no fault flag and no reboot.
- **A reset-servos verdict means *moved*, not "written"** — `homeAll` returns
  `HOME_PENDING` and the firmware reads every joint back before reporting
  `DISARMED_HOME`.
- **Disarming does not lower the robot.** Friction holds the joints and a rigid
  body tips; end a probe with the reset edge while still armed.
- **Gains are registers.** A servo whose position-loop P was raised comes back at
  the factory value after a reset or a swap; read it back before arming.
- **Never release torque with a load on a lever** unless the lever hangs plumb.
  A released, loaded STS3215 back-drives: the Plan B bench dropped a bottle
  this way (2026-10-01, experiments/plan-b-bench). Any abort away from plumb
  keeps torque on.
- **Film whenever an agent moves the servos**, from before the port opens
  until a few seconds after it closes (`tools/cam_record.sh`). Still frames
  before and after could not show how that drop happened. A session in which
  no agent moves a servo (a board on the bench, measurements by hand) needs no
  film.

## Sourcing and documentation

- **Electronics** need **real manufacturer documentation**: connector graphics
  and specs. Rendered web snapshots and self-authored "manuals" do not count as
  a datasheet. The rule is for electronics only: mechanical and passive parts
  (bearings, mirrors, fasteners) can be generic. Measure any dimension the CAD
  depends on when the part arrives, and put the measured value in the design.
- Buy to spec filters, not to listing IDs.
- Deliverables are files in this repo with a path, not cloud artifacts.
- When the bench measures something the sim does not model, model it — but only
  after it is measured. Guessing a domain-randomization range produces a policy
  robust to a thing the robot does not do.
- Print supports are the slicer's job: model printable geometry, never support
  slabs; still teardrop small horizontal bores.

## Local tools are native tools

Native windows only (common rules): not a Flask page, not a served MJPEG
stream, not a browser tab. A tool that drives the sim on this laptop gets a native
window (Qt: `sim/joint_puppet.py`) or a terminal. A browser panel was built
and rejected twice; the detour existed only to dodge a macOS main-thread
problem that Qt solves directly.

- **One window.** A control surface in one place and the picture in another is
  a bug, not a layout.
- **A GUI and MuJoCo's physics must never touch `MjData` at the same instant.**
  Render on one thread, step on another, one lock across both — an unguarded
  read mid-`mj_step` lands in `mj_fwdConstraint` and the OS shows a crash
  dialog ("mjpython quit unexpectedly"); the stack is in
  `~/Library/Logs/DiagnosticReports/mjpython-*.ips`, which is the core file
  for a crash macOS does not dump.
- Renders on the Mac need `MUJOCO_GL=cgl`; scripts default to `cgl` on macOS
  and `egl` elsewhere (an explicit `MUJOCO_GL` wins), and otherwise skip the
  render.
