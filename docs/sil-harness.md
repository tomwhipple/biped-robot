# Software-in-the-loop (SIL) harness — design

*The contract between the simulated plant and the firmware's own control
code. How to build, run and read it: [sim/sil/README.md](../sim/sil/README.md).
Where it sits in the pipeline: [training.md](training.md) §9.*

## Why

The Python stack cannot see a whole class of deployment bugs: byte order,
the action-index → bus-ID permutation, calibration zeros and signs, the
network's activation function, the observation width. SIL runs the
firmware's real control code against the CPU referee plant, so each of
those is a red test on a laptop instead of a robot walking into a wall, and
the same referee that grades policies grades the firmware stack.

## Loop topology (one 20 ms tick)

```
walker_env (CPU referee plant)
  |  SERVO-SIDE VIEW: joint angle -> calibrated ticks (uint16, per-joint
  |    zero_steps/dir, 4096/rev); velocity -> register-58 sign-magnitude
  |    steps/s. IMU: up-vector + gyro taken from the env's own obs frame
  |    (its mounting error and noise included). Exactly what SYNC READ and
  |    the IMU driver deliver.
  v
struct SilSensors                                   [C boundary]
  v
libctrl_sil -- the firmware's code, no sim knowledge:
  stepsToAngle -> gait clock -> obs::assembleFrame -> obs::History
  -> policy::forwardNet (exported weights + normaliser)
  -> actionToAngles -> CommandShaper -> angleToSteps + goal speed
  -> per-bus-ID targets
  v
struct SilTargets                                   [C boundary]
  v
harness: bus order back to joint order -> ticks to angles -> invert the
  env's action map -> env.step(action). The eval_precision scenarios run
  unchanged, so referee results apply to the firmware stack directly.
```

**One shaper.** A run trained with `--fw-shaper` has the firmware's shaper in
the env too. The harness tells the env each tick that the firmware has shaped
the goals (`walker_env.set_firmware_shaped`), so they pass one shaper, as on the
robot, and `eval_precision.sil_setup` sets the library's pole to the run's
trained one, as `shape` does at a deploy. With `sil_set_shaper(0)` the env's
own shaper acts. `test_one_shaper_on_a_shaped_run` pins it (finding 5).

**The direct path.** Inverting the targets into an action hides whatever the env
adds to that action by itself, such as a recorded reference the firmware does not
play. With `SilActAdapter(direct=True)` nothing is inverted: the firmware's goal
ticks and goal speeds go to the plant's servos as written
(`walker_env.set_firmware_goal`), and the env's action map, reference, shaper,
trim, limiter and rounding are all skipped. A get-up build
([firmware-design.md](firmware-design.md) §5.9) always runs this way. The
library then also takes the fused attitude (`sil_set_attitude`, required every
tick), runs the get-up's guards, and returns limp goals after a trip, on which
the harness cuts the plant's torque. `sil_getup_state()` says how it ended,
`sil_set_ramp(1)` adds the takeover ramp, and `sil_set_getup(0)` gives the plain
action map for checks of the layers below.

A library plays one recording, its profile's. `eval_precision.py --sil` picks the
profile that plays the run's (`sil_profile_for`) and refuses a run whose
recording none has. Runs around the same recording may differ in their residual,
so `sil_set_getup_residual(rad)` applies the run's own; the card prints it, and
the image's when that differs. The robot has only the compiled one: deploy a run
before flashing it.

A walk around the walking reference (§5.10 there, profile `v6arwalk`) runs this way too. The library plays the
reference and runs the fall and flail guards; the harness adds the shoulders and an `up` vector with the heading
removed. `sil_walkref_state()` reports the reference and the guards, `sil_set_start_hold(s)` sets the start hold,
`sil_set_heading(1)` adds the heading hold and `sil_set_walkref(0)` gives the plain action map. The env still
computes the reference for itself, for comparison only.

## C ABI (`firmware/host/sil.h` → `libctrl_sil.{dylib,so}`)

```c
// widths: the compiled policy's (bus 17, cmd 7; act/obs 12/165 for the
// deployed policy and the v6legs profiles, 16/201 for the v6ar ones: the arms)
typedef struct {                       // what the bus + IMU deliver
    uint16_t pos_ticks[SIL_NUM_BUS];   // present position, register 56 semantics, bus order
    int16_t  vel_ticks[SIL_NUM_BUS];   // present speed: the register-58 sign-magnitude
                                       //   word (sign in bit 15), carried in an int16
    float    up[3];                    // IMU up-vector
    float    gyro[3];                  // rad/s
    float    cmd[SIL_NUM_CMD];         // command channels (harness-supplied)
} SilSensors;

typedef struct {
    uint16_t goal_ticks[SIL_NUM_BUS];  // SYNC WRITE view, bus order; shaped when
                                       //   the shaper is on (the default, as deployed)
    float    action[SIL_ACT_DIM];      // the raw [-1, 1] policy action (diagnostics)
    float    obs[SIL_OBS_DIM];         // the assembled observation (diagnostics, goldens)
    uint16_t goal_speed[SIL_NUM_BUS];  // per-servo register-46 goal speed, bus
                                       //   order; 0 when shaping is off
} SilTargets;

int  sil_init(const char* weights_path,   // .silw; NULL/"" = the compiled-in weights
              const char* cal_path,       // JSON; NULL/"" = nominal (2048, +1)
              float gait_freq_hz);        // <= 0 = the compiled kGaitFreqHz; 0 on success
void sil_reset(void);                     // history refill + clock zero, like an arm
int  sil_tick(const SilSensors* in, SilTargets* out);
const char* sil_spec(void);               // JSON: dims, offsets, kServoId, the bus map,
                                          //   layout hash, loaded weights, "sil_abi": 4
const char* sil_last_error(void);         // text of the last failure, never NULL
void sil_set_shaper(float pole_hz);       // mirror of the CLI `shape`; 0 = raw targets;
                                          //   sil_init resets it to the firmware default
void sil_set_limiter(float vmax_deg_s,    // mirror of the CLI `limit` (deg units);
                     float amax_deg_s2,   //   vmax 0 = off, the boot state sil_init
                     float jmax_deg_s3);  //   restores; 0 jmax = no jerk limit
int  sil_limit_trace(float vmax, float amax, float jmax, int n,   // pure: a fresh limiter
                     const float* q0, const float* targets,       //   from q0 at rest over n
                     float* out_pos, float* out_vel);             //   ticks; returns its taps
```

- **The arrays are the robot's bus**: 17 slots, one per servo
  (`obs/bus_map.h`), in bus index order: slot *b* is servo `kBusServoId[b]`
  (not ID *b* + 1 since the v6 assembly). Policy joint *j* sits in slot
  `policyToBus(j)` (`busIndexOfId(kServoId[j])`): with the generated
  `kServoId = {9, 51, 2, 3, 4, 10, 52, 6, 7, 8}`, slot 0 is `R_hip_roll`
  (servo 52), which is policy joint 6. Putting
  the permutation on the boundary is what makes it testable end to end.
  `sil_spec()` reports the convention, the permutation and the bus map, and
  the Python side **probes** the built library rather than assuming either
  (see the README).
- **Slots the policy does not drive** (the ankle rolls, neck and arms under the 10-joint policy)
  are sensed but not observed, and their goals **hold**: the deployed run's
  trained target for a servo it holds (`obs_spec.h` `kHeld*`), otherwise the
  position sensed on the first tick after `sil_reset()` -- the firmware's
  hold, without its takeover ramp ([firmware-design.md](firmware-design.md)
  §5.8). The harness fills them with 2048.
- **The widths are the compiled spec's**: one library per policy profile
  (`make -C firmware/host sil POLICY=<profile>` builds into
  `build/policy-<profile>/`; [training.md §9](training.md), "Policy
  profiles"). `sil_spec()` reports every width and the profile, the harness
  sizes its ctypes structs from the same `obs_spec.h` (`$BIMO_POLICY` selects
  a profile's) and refuses a library whose widths differ, so a dimension
  change can never silently reinterpret bytes.
- `sil_abi` 4 is the current ABI. It added `sil_set_limiter()` and
  `sil_limit_trace()`, which mirror the firmware's motion limiter
  ([firmware-design.md](firmware-design.md) §5.3a). The limiter runs after
  the shaper; while it is on, each policy slot's goal speed is the limited
  velocity. `sil_spec()` reports the config under `"limiter"`. `sil_abi` 3
  brought the 17-slot bus arrays, and `sil_abi` 2 added
  goal speeds in `SilTargets` and `sil_set_shaper()`, mirroring the
  firmware's command shaper ([firmware-design.md](firmware-design.md) §5.3).
  The harness resolves array order with the shaper off (the raw map is the
  invertible reference) and restores the pole, so closed-loop scoring runs
  against the shaped plant as deployed.

## Rules

- **The components are linked verbatim.** `obs/`, `policy/` and the
  actuation and calibration code are the firmware's own sources; there is no
  `#ifdef SIL` inside a component. A component that cannot be reused
  unmodified is a finding to report and fix minimally, not a thing to design
  around.
- **The tick sequence mirrors `main/ctrl_task.cpp`'s acting path line by
  line**: advance the gait clock (speed-scaled, frozen at a plain stand, as
  the spec says), assemble the frame, refill the ring on the first tick after
  a reset, build the observation, run the policy, then push the frame and
  latch `prev_action`, then shape. Getting that order wrong shifts the
  history by one tick, which no unit test of a single piece can see.
- **Not mirrored**, because they mean nothing without hardware: the bus
  transaction, the IMU driver, the pack guard, the link watchdog, the torque
  state machine and the takeover ramp. The watchdog's hold-last-target
  behaviour is a harness-side test (pyramid item 4).
- The shared library is built **without** sanitizers (a sanitized dylib
  cannot be `dlopen`ed into a stock Python); the same translation units are
  built with ASan/UBSan into `test_sil`, which feeds the parsers adversarial
  input.

## Weight export (`tools/export_policy_weights.py`)

`params.pkl` (brax) → `sim/sil/weights/<run>.silw` plus a JSON sidecar
`<run>.silw.json`. The canonical `.silw` is a self-describing binary: `SILW`
magic, dimensions, activation, layer sizes, then the normaliser mean and std
and every layer's weights and biases (layout in the README). The sidecar
carries `layer_sizes`, `activation: "swish"`, `obs_dim`, `act_dim`,
`normalizer.{mean,std}` and a `blob` block with the byte count and sha256.

- **The observation normaliser must ship with the weights**: the firmware
  net consumes normalised observations.
- The exporter asserts activation and dimensions against the run's config.
  The C reader accepts the headed blob or a headerless `--raw` one,
  cross-checks the sidecar when present, and errors on disagreement.
- The exporter also writes golden vectors (default: the policy set's
  `build/policy/<set>/golden/`) unless given `--no-golden`. `make policy`
  generates them from the deployed run; the firmware host tests consume them.
- `.silw` blobs are gitignored and regenerated from the run's `params.pkl`;
  sidecars, golden vectors and calibration files are committed.

## Calibration file (for `sil_init`)

JSON with per-joint `{bus_id, zero_steps, dir}`, plus the same three as flat
joint-indexed arrays: an entry for every servo the policy drives, and at
most one per bus servo; each lands on its servo's slot. The harness writes a **nominal** file (every zero
2048, every `dir` +1, `obs::Calibration`'s default -- except a joint whose
policy range does not fit the encoder around 2048, the shoulders' −20 … +270°,
whose range is centred: zero 626, so tick 2048 is at +125°) and a **perturbed** one (random zeros
within ± 350 of those); the tests also build one
with flipped directions. None of them is the as-built calibration, and none
is meant to be: they are round-trip fixtures for a robot whose servos agree
with the plant. A consistent `dir` cancels through angle → ticks → angle, so
closed-loop scores do not depend on the choice.

## Test pyramid

The item numbers are cited from code.

1. **Unit** (C, `make -C firmware/host test`): `test_sil` covers the C
   boundary end to end — angle → ticks → angle within one tick quantum under
   each calibration, the bus permutation, the parsers; `test_sil_golden`
   checks the firmware's frames and actions against the sim's own numbers in
   `build/policy/<set>/golden/`; `test_policy` checks the compiled-in net against numpy
   goldens.
2. **Boundary** (pytest, `sim/sil`): the servo-side view round-trips against
   `walker_env`'s joint state, and the synthesised IMU matches the env's
   observation channels.
3. **Closed loop** (pytest, `sim/sil`, marked `slow`): `stand_10s`,
   `line_1m` and `goal_home` through `SilActAdapter` on the deployed run,
   with the python referee's seeds. Pass rates must agree
   within one seed per scenario; per-tick observation and action divergence
   is logged, and with the gait clocks pinned together it must be tick
   quantisation only. Any larger divergence is a bug with a name, not a
   tolerance.
   `test_sil_getup.py` does the same for the get-ups (`v6ar`, `v6arkneel`) on the
   direct path, from the back and the front. It compares every goal with the
   env's own, and checks that a get-up does not stand without its recording and
   that a run around another recording or residual is refused. `test_sil_walk.py` does it for the `v6arwalk` walk, and also
   compares every goal with the env's own; run by hand it gives the
   referee's scenarios on the firmware and on the Python policy.
4. **Timing and watchdog semantics**: a skipped `sil_tick` (a simulated
   overrun) holds the last target, and a three-tick dropout does not fell the
   standing robot.

## The standing referee column

Every collected training run is scored through the firmware stack as well as
the python policy:

```sh
cd sim/mjx && JAX_PLATFORMS=cpu ../../.venv/bin/python eval_precision.py --run-name <run> --sil
```

- `--sil` puts `SilActAdapter` in the referee's `act()` slot (one adapter per
  episode, so the library's history ring and gait clock reset with the env)
  over `libctrl_sil`, the run's exported weights and the nominal
  calibration. Scenarios, seeds (`100·i + 7`), plant and scoring are
  identical to the python column; only who computes the action differs.
- Prerequisites are built on demand and never half-run: a missing library
  runs `make -C firmware/host sil`; a missing or stale `.silw` runs the
  exporter with `--no-golden`. Any failure exits with the build output and
  writes no scorecard.
- Output: `scorecard_sil.{md,json}` in the run directory, headed
  `[SIL (firmware stack)]`. The python `scorecard.md` is never touched.
- `infra/night_collect_local.sh` runs the SIL leg after the python leg and
  never loses a collection over it.
- The closed loop does **not** pin the gait clock: on the robot the firmware
  runs its own clock from wherever the episode starts, and the referee grades
  the outcome. Per-tick parity with aligned clocks is pytest's job.

## Findings

Numbered because code cites them.

1. **The referee feeds the training stacking.** The observation handed to the
   policy is `[f_t, f_{t−1}, f_{t−2}]`, as training and `obs::History` build
   it. `eval_precision.Driver` reuses the observation `env.step` returned and
   patches only the head frame's command channels; re-reading `env._obs()`
   would prepend a recomputed `f_t` to a ring that already holds it.
   `test_referee_driver_feeds_training_stacking` pins this.
2. **Frozen normaliser channels are a deployment hazard.** brax floors the
   normaliser std at 1e-6, so a channel training never varied turns any
   deviation *d* into *d*·10⁶ at the first layer. The crouch channel
   (`cmd[3]`) is fed by the pack guard's landing ramp on the robot, so
   training varies it (the crouch-command variation in `walker_env` and
   `env_mjx`) when a recipe trains it. In the deployed run,
   `robot_legs_walk16_act_s128r24`, which trains only the planar command, the
   frozen channels are `linvel` (3), `height` and `cmd[3:7]` (crouch, lift,
   `foot_dx`, `foot_dz`). The first four are hard zeros on the robot. The
   command channels are not: a console or guard that fed one of them anything
   but its trained value would put it ~10⁴ σ out. The exporter warns about frozen
   channels and `test_normalizer_frozen_channels_are_known` pins the set for
   the deployed run.
   Since the v6 legs deployment the firmware enforces this itself:
   `policy::pinFrozen` (policy/mlp.h) feeds every frozen **command** channel
   its trained value (the normaliser mean) in `ctrl_task.cpp` and
   `sil_lib.cpp`, whatever the link or the pack guard asks for. The exporter
   refuses a run with a frozen slot that is neither a command channel nor
   one the assembler hard-zeroes (linvel, height). `test_policy` checks the
   compiled-in net's set, and `test_sil_profiles.py` checks it against the
   training env's own command sampler. The v6 legs walk students freeze
   linvel, height and `cmd[3..6]`: crouch is fixed at 1, and lift and foot
   are 0.
3. **The policy takes its weights as a parameter.** `policy::Net` /
   `forwardNet` run an exported `.silw` through exactly the on-target
   arithmetic; `forward()` binds the same code to the generated header.
4. **The encoder path never clamps to the joint range.** Only goals clamp
   (a target outside the mechanical range stalls a horn against a printed
   part); an encoder reports where the joint *is*. MuJoCo joint limits are
   soft, so a joint leaning on its stop sits past it, and the sensor path
   (`angle_to_steps(..., clamp_joint_range=False)`) must pass that through.
5. **SIL cards made before 2026-12-30 shape the goals of a `--fw-shaper` run
   twice**: 10 Hz in the library, then the run's own pole in the env. On
   `robot_legs_prec136_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c35_s3_s128r24`
   (8 Hz) the servos got their goals 56 ms behind the policy's targets, not 32,
   and up to 15° from what the firmware wrote. Six scenarios of its card,
   measured both ways on the card's own plant, seed-passes of 8:

   | | line_1m | backward_1m | sidestep_L | stand_10s | push_gauntlet | reversal |
   |---|---|---|---|---|---|---|
   | shaped twice (the same counts as its old card) | 1 | 1 | 3 | 8 | 0 | 0 |
   | shaped once | 0 | 2 | 1 | 8 | 0 | 0 |
   | its Python card | 0 | 2 | 1 | 8 | 0 | 0 |

   Every `scorecard_sil` of a run whose config.json has `fw_shaper_hz` above 0
   is affected, 1646 on mira from 2026-11-09 to 2026-12-29: 1582 of the runs
   `robot_legs_prec25` to `prec136`, 52 of `robot_v9_walk_*`, and 12 of the
   get-ups `robot_getup_x1k` to `x6k` (these last also hid the recording, see
   "The direct path"). Do not compare those cards with later ones. The Python
   cards, the SIL parity tests, `eval_stand_arm.py --sil` (library shaper off)
   and the runs trained without the shaper, the deployed walk16 among them,
   are not.

## The twin behind the link

`sim/sil_twin.py` puts `libctrl_sil` and the CPU plant behind the real UDP
link ([control-channel.md](control-channel.md), "Simulated robots behind the
link"), so a console drives the control law the robot runs. Around the
library it composes, in Python, what `ctrl_task.cpp` does outside the
control law: the link's `protocol.Supervisor` (arm latch, watchdog,
bench/run mode), the command slew and the armed loop's fall guard.

- **The command slew is the robot's.** The library's `cmd` is the command
  after `ctrl_task.cpp`'s slew (`components/cmdslew`, #266), which runs
  outside it. For a run trained with `cmd_slew` the twin runs that slew on
  the watchdog's command in the firmware's order and arithmetic
  (`sim/cmd_kernel.py` `CommandSlew`, float32, `slewed_command`): one step
  per armed tick before the frame, from the stand at every arm edge, reset
  to the stand on every tick with torque off. `walker_env`'s own slew is
  off there. A run without `cmd_slew` gets the watchdog's command as it is.

- **The fall guard is the robot's.** `sil_twin.FallGuard` is
  `fallguard::Detector`'s fall half under `Motion::kPolicy`, with
  `kPolicyLimits` read out of `fallguard.h`: `up_z` below cos 45 deg
  continuously for 200 ms. It reads the obs frame's up vector and gyro, the
  attitude the firmware stack is fed, once per armed tick in sim time; a
  non-finite sample breaks the run and decides nothing.
- **A trip ends the run on that tick**, as on the robot: torque off,
  benched, `DISARMED_FALL` recorded (`Supervisor.fell`). The beacon says
  `BENCH` with that reason in the diagnostic byte, which is how the robot's
  beacon reports a fall. The commander's held `ARM` level re-arms nothing; a
  fresh `ARM` edge does, and clears the latch, so a plant still lying down
  trips again 200 ms later.
- **No pick-up home.** The bench guard's recovery (upright and still for
  1 s, then a slow home) waits for someone to lift the robot; nobody lifts
  the plant. Stdin `reset` re-rolls the episode standing.
- **A home ends released.** A reset-servos request (`FLAG_HOME`) benches
  the loop and releases torque, as the robot's `home` does after its
  readback; the twin has no bench half to slew the joints to the stand
  first, so the plant goes limp where it is. (The plant-free
  `link/link_twin.py`, which the console launches, does time the home as
  the firmware does; [control-channel.md](control-channel.md), "Simulated
  robots behind the link", lists what each twin still lacks.)
- With `--hang` the torso is welded upright and the guard never trips.

`test_sil_twin.py` pins the limits against the header, the debounce, the
composition with the `Supervisor`, and, on the deployed run's plant, that a
toppled torso trips the guard through the obs frame exactly one debounce
after it first reads past the line.

## Non-goals

UART framing and CRC in the loop (`linkproto` has its own golden tests);
ESP32 timing (the host build is logic-exact, not cycle-exact); MJX (the CPU
env is the deployment referee by project convention).

## One run: the deployed one

The suite, the goldens and the compiled headers are **one run**, the
deployed one (`robot_legs_walk16_act_s128r24` on `bimo_biped_v6legs.xml`):

- The harness does not keep its own default. `harness.DEFAULT_RUN` is
  `obs::kRunName`, read out of the generated `obs_spec.h`, so
  `make deploy RUN=<run>` re-points the suite in the same step (`SIL_RUN`
  still overrides it).
- The goldens in `build/policy/deployed/golden/` and the committed sidecar
  `weights/<run>.silw.json` are exported from the same `params.pkl` as
  `weights.h`: the sidecar's blob sha256 is the one `gen_policy_weights.py`
  stamps into the header. `test_goldens_headers_and_harness_agree_on_one_run`
  pins all of that from committed files alone, so a deploy that forgets to
  re-export the goldens goes red on any clone.
- The run's `config.json`, `params.pkl` and `.silw` are gitignored
  (`sim/runs/`, `sim/sil/weights/*.silw`). Where they are absent, the tests
  that need them **skip and name what to fetch**; nothing fails for want of a
  local artifact.

`pytest sim/sil` is a hard gate in the pre-push hook, after the host build
that produces the library. On the deployed run it is 51 passed and 2
skipped in ~45 s on mira, closed loop included (python vs SIL: `stand_10s`
8/8 vs 8/8, `line_1m` 1/8 vs 1/8, `goal_home` 0/8 vs 0/8); on a clean clone,
29 passed and 24 skipped.

Per-tick parity pins the gait clocks with `pin_gait_clock()` **after** the
command is set: with the deployed spec's speed clock and stand freeze, the
firmware's first step depends on the command (`first_clock_step()`, at the
env's stand band, `obs::kStandBand`).

The referee's SIL column (`eval_precision --sil`) and the suite feed the
library the command the referee env puts in the frame. For a run trained
with `cmd_slew` that env inherits the slew from `config.json` and ramps every
`set_command` in training's order (the ramp's first step lands in the frame
after the tick that set it), so both columns grade the same ramp the policy
trained on. The firmware's own order is what `sim/sil_twin.py` and
`grade.py` run.
