# The analytic walking reference in the firmware (2026-12-24)

#417. The v9 walk is a residual policy on top of an analytic walking controller, `analytic7`
(`sim/walk_ref_analytic.py`, parameters `sim/walk_ref_v6ar_v7.npz`; the record is
[2026-12-22-walk-ref-analytic.md](2026-12-22-walk-ref-analytic.md), "the walk-ref record" below). The
firmware had no such reference, so it could not run the deploy candidate `robot_v9_walk_r7_labc_s128r24d1`
(§27), and the referee's `--sil` refuses a walk_ref run. This record covers the port:
`firmware/components/walkref`.

**The answer.**
- The component reproduces the Python controller on 10 recorded closed-loop episodes (3536 ticks). The largest
  target error is **7.7e-6 rad** against a 1e-4 tolerance, and **every discrete branch is equal on every tick**:
  the wall-reaction trigger, the stepping freeze, the stand calibration and the swing side.
- The candidate was also run on the CPU referee env with the C port computing its reference. On 3 scenarios ×
  8 seeds it gives **the same falls (1 of 24, the same seed, at the same time) and travel within 4 cm** of the
  pure-Python env.
- On the ESP32 the component is 6.0 KB of code and constants. The state is 104 bytes. One tick costs 32 libm
  calls (sin, cos, asin, atan2, sqrt, exp, fmod) and about 20 soft-double operations.
- It is **not wired into the main loop**. The firmware image's code is byte-identical with and without it.

## 1. What a tick does

The tick ports `wref_step3` with the v2–v7 extensions that are on at the recorded parameters, feedback on (the
candidate's `walk_ref_feedback`). In order:

| step | Python | what it does |
|---|---|---|
| command | `is_moving`, the `t_cmd` filter | the observed command, filtered by `1 - exp(-dt / t_cmd)`. Moving means any axis is above `stand_band` 0.05. |
| engagement | `eng_step` | two ramps: sway in first, then the step; out in the reverse order |
| IMU feedback | `fb_step2` (§12–13) | the tilt from the up vector, less a baseline that adapts at the stand and freezes while stepping, plus `Tc` × gyro. It goes to the stance ankles' pitch and roll and to the torso pitch. |
| wall reaction | `react_step` (§15–16, §22–23) | fires when either shoulder encoder is off its 1 s baseline by `ad_thr` 0.0061 rad (4 encoder ticks) while walking forward, at least `ad_arm` 4 s after the start. It then backs off 1 s and turns in place 1.5 s away from the pushed side. The level `h` ramps in over 0.08 s (v5) and out over 0.5 s. |
| gait | `ref_feet`, harmonics, `trap_wave` | LIPM sway, the sagittal sweep, the min-jerk swing with lift. Saturation: vx 0.15 / −0.10, vy 0.10, wz 0.50 (v7). |
| IK | `leg_ik` + sag + stance feedback | the 12 leg targets |
| stand calibration | `cal_step6` (§24) | after standing still for 0.3 s, the antisymmetric pitch-chain servo error integrates into `rock_hat` (τ 0.2 s, clip 0.105 rad). `q -= rock_hat × cal_w` is applied on every tick and frozen while walking. |

The policy's action is added afterwards, by a separate function. Python: `walker_env._action_to_ctrl` under
`walk_ref_residual`. C: `residual()`, which computes `target = clip(q_ref + scale_j · clip(a, −1, 1), lo_j, hi_j)`.
The scales are 0.05 on the pitch chain (hip pitch, knee, ankle) and 0.15 on the others (§19). The limits are the
env's actuator ctrl range. The recorder checks this formula against the env's own `_action_to_ctrl` on every
recorded tick: the difference is exactly 0.

## 2. Interface

`firmware/components/walkref/include/walkref/walkref.h`, namespace `walkref`:

```c++
void reset(State& s);                                   // an episode reset; on the robot, each (re)arm
void tick(State& s, const Input& in, Output& out);      // one 20 ms tick -> out.q, the reference
void residual(const float q_ref[12], const float action[12], float target[12]);
float measuredRock(const float leg_pos[12], const float leg_goal[12]);   // for the bench
```

| Input | unit | source on the robot |
|---|---|---|
| `cmd[3]` | vx, vy m/s, wz rad/s | the command the policy observes, after the link clamp and `cmdslew`, unsaturated |
| `phase`, `freq` | rad, Hz | `obs::GaitClock`, **before** this tick's advance. The candidate trained with `clock_stand_coast` π/2, which is the firmware's `StandClock::kCoast` (`coastTo`). `freq` is the deploy gait rate. |
| `up[3]`, `gyro[3]` | unit vector; rad/s | the IMU channels exactly as the policy observes them (body frame, x forward, y left) |
| `shoulder[2]`, `have_shoulders` | rad | L and R shoulder encoders (bus joints 16 and 14) in the policy's angle frame. With `have_shoulders` false, the detector and the reaction state hold (Python `arm=None`). |
| `leg_pos[12]`, `leg_goal[12]`, `have_legs` | rad | the leg encoders and the goal in force (what the last tick wrote), LEG_JOINTS order. Only the pitch chain is read: e = goal − reading. With `have_legs` false, `rock_hat` holds. |
| `dt` | s, **double** | the nominal period, 0.02 (see §4) |

| Output | |
|---|---|
| `q[12]` | the reference, rad, LEG_JOINTS order (L hip_yaw, hip_roll, hip_pitch, knee, ankle, ankle_roll, then R). This equals the policy's action order; the generator checks it against the env. |
| `flags` | Moving 1, Stepping 2, Walking 4, **Trigger 8** (the wall reaction fired this tick), **Reacting 16** (the reaction timer is running, which is the halt/back-off), Standing 32, CalActive 64, SwingL 128 |
| `h`, `rock_hat`, `swing_r` | the reaction level, v6's estimate, and whether the right foot is in swing |

The angles are in the frame the policy observes (`obs::busStepsToAngle` with the calibration). The component is
pure: no hardware, no clock, no heap, no global state, libm only.

## 3. State

The Python state has 29 floats (`wref_n` for v6/v7). The C state keeps the 19 that the recorded parameters use;
`sizeof(State)` is 104 bytes on the host and on the ESP32.

| Python index | C field | type | meaning |
|---|---|---|---|
| 0, 1 | `eng[2]` | double | engagement: sway, step (0..1) |
| 2–4 | `cmdf[3]` | float | the filtered command |
| 5, 6 | `base[2]` | float | the tilt baseline: pitch, roll (rad) |
| 7–10 | — | | the feedback's foot offsets. `fb_kx`, `fb_ky`, `cs_kx` and `cs_ky` are 0, so these stay 0. |
| 11, 12 | `cap[2]` | float | the capture tilt: pitch, roll (rad) |
| 13 | `fb_seeded` | bool | the baseline is seeded (the first tick takes the tilt) |
| 14 | `h` | float | the wall reaction's level, 0..1 |
| 15 | `tmr` | double | the reaction timer (s): 2.5 at a trigger, counting down |
| 16 | `side` | float | the turn's sign (+1 = turn left, the right shoulder was pushed) |
| 17, 18 | `sh_base[2]` | float | the shoulders' baselines (rad) |
| 19, 20 | — | | the elbow baselines. `ad_el` is 0. |
| 21 | `t_on` | double | time since the start (s), capped at `ad_arm` |
| 22 | `rx_seeded` | bool | the shoulder baselines are seeded |
| 23–26 | — | | v5's onset timers and stance trims. `on_*` and `st_k` are 0. |
| 27 | `rock_hat` | float | v6's per-leg tilt estimate (rad) |
| 28 | `t_stand` | double | time standing still (s) |

`tools/gen_walkref_params.py` refuses a parameter file that switches on one of the unported terms. Its
`OFF_TERMS` are `fb_kx`, `fb_ky`, `cs_kx`, `cs_ky`, `ad_el`, `pz_pitch`, `pz_x`, `rx_ramp`, `on_gate`, `on_t`, `on_a`
and `st_k`. A later reference that uses one of them needs that term ported first; the generator's test pins the
refusal.

## 4. Port decisions

- **Four doubles.** `eng`, `tmr`, `t_on` and `t_stand` step by dt or dt/T each tick and are compared with their
  clips. The ramps and the 2.5 s timer are exact multiples of the 20 ms tick, so the comparison at the end is a tie,
  and the Python breaks it by float64 rounding. Float32 breaks some of these ties the other way.
  - Measured: the reaction timer ends at tick 126 instead of 125, and `h` then ramps out one tick late (0.04 off
    for 0.5 s).
  - The sway ramp-out ties too.
  - With these four as double and `dt == 0.02` passed as a double, every branch matches the Python. This is why
    `Input::dt` is double. A float `0.02f` would re-open the ties.
  - The ESP32 has no double FPU, so these cost about 20 soft-float calls per tick (§7).
- **IK near the straight leg.** Python's `arccos` of the knee triangle has an infinite slope where the hip–ankle
  distance is clipped to L1 + L2 − 1e-9, which is the stand pose. In float32 that loses about 1e-3 rad. The C code
  uses the half-angle forms instead, with e = max(L1 + L2 − D, 1e-9):
  - γ = 2 asin √(e (L2 + D − L1) / (4 L1 D))
  - β = 2 asin √(e (L1 + L2 + D) / (4 L1 L2))

  These are exact rewrites, and well conditioned there. The worst remaining error is still at the straight-leg
  crossing at the sway start (tick 52 of most episodes).
- **Harmonics.** The 7-term lateral and sagittal series (ky 1, 3, …, 13; kx 1..7) use a rotation recurrence from one
  `sin/cos(phase)` instead of 28 transcendental calls. The generator checks the harmonic numbers.
- **Generated constants.** `include/walkref/params.h` holds 75 scalars plus the harmonic, calibration, scale and
  limit tables. It is written as float32 shortest round-trip literals from the npz and from the env built on the
  referee's b1 config (which supplies the residual scales, the ctrl range, the joint order and `cmd_stand_band`).
  Two tests pin it: `--check` regenerates the file byte for byte, and the constants equal the npz in float32.

## 5. Parity: the golden traces

`tools/gen_walkref_golden.py record` runs closed-loop referee episodes. It uses the CPU env, the candidate's
config (`analytic7`, residual 0.15 / pitch 0.05, feedback on, gait freq range 0.7–0.8, `clock_stand_coast` π/2)
and the `measured` servo chain. It captures every `wref_step` call's inputs, rounds them to float32, and replays
the Python from the stand on them to get the expected outputs. For policy episodes it also stores the action and
the env's target.

The file `firmware/host/vectors/walkref_golden.bin` is 681 KB: 10 episodes, 3536 ticks. It is regenerated with
`tools/gen_walkref_golden.py record`; `check` and `tests/test_walkref_firmware.py` re-derive it from today's Python.

The replay is checked against the closed loop: q matches within ≤ 7.8e-8 and every branch is equal in every
episode, so the replayed file is what the env ran.

`firmware/host/test_walkref.cpp` (`make -C firmware/host test`, and in ctest) replays every episode through
`tick` and `residual`. Exact checks: the flags (including bit 8, swing R) on every tick. Checks within 1e-4: q,
the target, `h`, `tmr` and `rock_hat`.

| episode | command | ticks | max \|q_C − q_Py\| (rad) | max \|target\| err | branches | events |
|---|---|---|---|---|---|---|
| z_stand | stand 4 s | 200 | 3.7e-9 | — | all equal | stand calibration (186 ticks) |
| z_start_walk_stop_012 | stand 1 s, 0.12 m/s 5 s, stop 2 s | 400 | 4.2e-6 | — | all equal | start ramp, stop |
| p_start_walk_stop_012 | same, policy | 400 | 4.2e-6 | 4.2e-6 | all equal | |
| p_walk_024 | stand 1 s, 0.24 m/s (saturates at 0.15) | 250 | 4.4e-6 | 4.4e-6 | all equal | |
| p_sidestep_L | stand 1 s, vy 0.08 | 250 | 2.9e-6 | 2.9e-6 | all equal | |
| p_turn_cap | stand 1 s, wz 0.6 (cap 0.5) | 250 | 6.3e-6 | 6.3e-6 | all equal | |
| z_wander_touch | lab_wander seed 207 (to trigger + 3.5 s) | 536 | 7.4e-6 | — | all equal | 32 trigger ticks, h to 1 |
| p_wander_touch | lab_wander seed 207, policy | 750 | 7.4e-6 | 7.4e-6 | all equal | 24 trigger ticks, h error 2.4e-7 |
| z_rock4 | rock = 4° draw: stand 1 s, 0.12 m/s | 250 | 7.7e-6 | — | all equal | rock_hat to 4.13°, error ≤ 2.2e-8 |
| p_rock4 | same, policy | 250 | 7.7e-6 | 7.7e-6 | all equal | rock_hat to 3.60° |

All 10 episodes total 3536 ticks; no episode falls. The trigger tick, the reaction's end, the stepping freeze, the
stand calibration's start and stop, and the swing side are bit-equal everywhere. The test prints this table
(`walkref 135 checks, 0 failures`). It also unit-tests:
- the residual's scales and both clips;
- the stand's symmetric pitch chain;
- the integrator's 10-tick step and its clip;
- the holds without shoulders or leg errors;
- a forced trigger's side, timer and first `h`.

## 6. The reference in the loop, and what the firmware SIL still lacks

**Done: the C reference in the referee's loop.**
- `firmware/host/walkref_sil.cpp` puts the component behind a C ABI: `make -C firmware/host walkref-sil` builds
  `build/libwalkref_sil.so`. `test_walkref` links the same file under the sanitizers and checks it equals the
  direct calls.
- `tools/walkref_sil_compare.py` runs the candidate (Python policy, the env's observation, the residual map,
  `measured` chain) with the env's `wref_step` replaced by the C call. The Python reference runs in the shadow on
  the same inputs, which records the per-tick difference and branch agreement along the C-driven trajectory.
- The same episodes are also run with the Python reference.
- Seeds 100 i + 7, i < 8. Log: `walkref_fw_2026-12-24_sil_compare.txt`.

| scenario | reference | falls / 8 | forward m (mean) | lateral m | wall triggers | max \|dq\| vs shadow | branch ticks |
|---|---|---|---|---|---|---|---|
| probe 0.12 m/s | Python | 0 | 1.004 | −0.101 | 0 | | |
| | C | 0 | 1.004 | −0.101 | 0 | 8.1e-6 | 0 |
| probe 0.24 m/s | Python | 0 | 1.251 | −0.240 | 0 | | |
| | C | 0 | 1.251 | −0.240 | 0 | 8.1e-6 | 0 |
| lab_wander | Python | 1 (seed 7, 25.42 s) | 0.728 | −0.102 | 206 | | |
| | C | 1 (seed 7, 25.42 s) | 0.733 | −0.101 | 199 | 8.2e-6 | 0 |

- Per seed, the fall outcome is equal on 24 of 24.
- |forward_Py − forward_C| is at most 1 mm on the probes. In the lab it is 39 mm at most (seed 307), with a
  median of 0.
- The lab's trigger counts differ (seed 607: 80 against 73) because the trajectories part after 30 s of chaotic
  contact dynamics. Along each trajectory the C and the Python agree on every branch (0 branch ticks).

**Not done: the firmware SIL (`--sil`, `libctrl_sil`, `firmware/host/sil_lib.cpp`).** That path runs the real
firmware stack (observation assembly, history, the policy net, the action map) and is profile-built from
`firmware/deployed/policies.txt`. To host a walk_ref run it needs:
1. **A policy profile for the v9 body.** No profile has `kPlantXml = bimo_biped_v6ar_meas_sole.xml` (today:
   `v6legs` and `v6ar_meas`), so `sil_profile_for` would fall back to a wrong spec. The candidate's obs layout (165
   inputs, 12 actions, IMU, command, clock) has to be generated as a profile. This is `make deploy RUN=… POLICY=…`,
   which changes `firmware/deployed/` and is a deploy decision, so it was not done here.
2. **`sil_tick` to call `walkref::tick` and `walkref::residual`** in place of the plain action map, with a
   `State` in the SIL context, reset in `sil_reset`.
3. **`SilSensors` to carry the shoulder angles and the leg goals.** Today it has q, dq, up, gyro and cmd. The C
   ABI and `sim/sil/harness.py` `make_sensors` must grow these, and the harness must pass the env's goal in force
   (the `measured` chain's lag).
4. **The gait clock in coast mode** (`StandClock::kCoast`, π/2) in the SIL context, matching the candidate's
   `clock_stand_coast`.
5. **`eval_precision.py --sil`** to drop the refusal (line ~3123) for a walk_ref config whose profile has the
   reference.

`walkref_sil_compare.py` covers the reference's share of that path: the C reference driving the same physics.
What it leaves out is the firmware's observation and net, which `--sil` already tests for the other profiles.

## 7. Cost

| | value | how |
|---|---|---|
| ESP32 code + constants | **5975 B** text (`tick` 4589 B, `residual` 89, `measuredRock` 77, `reset` 16, tables 332 B), 0 data, 0 bss | `xtensa-esp32-elf-g++` 14.2 (the IDF toolchain on this machine) `-O2 -mlongcalls -ffunction-sections`, `size -A` on the object. The firmware builds with `COMPILER_OPTIMIZATION_PERF` (-O2). |
| host object | 7.1 KB text | x86-64 g++ -O1 |
| State / Input / Output | **104** / 168 / 64 B | `sizeof`, host and xtensa |
| libm calls per tick | 4.9 `sinf`, 4 `cosf`, 6 `asinf`, 4 `atan2f`, 8 `sqrtf`, 1 `expf`, 5 `fmodf` (about 33) | counted by wrapping libm over a 550-tick stand–walk–stop run. The sin count drops at the stand. |
| float arithmetic | about 200 FP instructions in `tick`'s code; about 500–700 executed per tick (the harmonic loop ×7, the legs ×2), plus 21 software `__divsf3` call sites | static count from the xtensa disassembly; the dynamic count is estimated |
| soft double | about 20 calls per tick (`__adddf3`/`__subdf3`/`__muldf3`/`__divdf3`, compares, 4 `__truncdfsf2`) | relocations in `tick`: the four double timers and ramps |
| time | 0.21 µs per tick on the x86 host | best of 50 runs. **Not measured on the ESP32.** An estimate from newlib's float transcendentals on the LX6 is on the order of 100 µs, under 1 % of the 20 ms tick. Measure it with `esp_timer` at integration. |

## 8. Inert unless called: how it was checked

- **Nothing references it.** No file in `firmware/main/` includes `walkref/walkref.h`. The component's
  `CMakeLists.txt` is `idf_component_register(SRCS "walkref.cpp" INCLUDE_DIRS "include")`, and no component
  `REQUIRES` it.
- **ESP-IDF compiles it but the linker drops it.**
  - `make firmware` (offline, IDF on this machine) builds `libwalkref.a`. `nm bimo_firmware.elf | grep -i walkref`
    finds nothing.
  - A second build with `-DEXCLUDE_COMPONENTS=walkref` (in `build/firmware-nowalkref`) has a `.flash.text` section
    byte-identical to the normal build's.
  - Both images are 0x11ac60 bytes. The two `.bin` files differ in 76 bytes: the app descriptor's build
    time/ELF-hash bytes and the image's trailing hash.
- **The host suites are unchanged.** `make -C firmware/host test` runs every existing suite and the profiles, plus
  `test_walkref`. The repo's cppcheck gate is clean on the new files (two inline suppressions on branches whose
  conditions are generated constants: `fb_lp` 0, `k_back` 1). `clang-tidy` with the repo's config is clean on
  `walkref.cpp` and `test_walkref.cpp`.

## 9. Regenerating

```sh
E="CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl"
env $E .venv/bin/python tools/gen_walkref_params.py            # params.h from the npz (--check: compare only)
env $E .venv/bin/python tools/gen_walkref_golden.py record     # the golden file (needs sim/runs/cf7_r7_labc_s128r24d1)
env $E .venv/bin/python tools/gen_walkref_golden.py check      # re-derive the file from today's Python
make -C firmware/host build/test_walkref && firmware/host/build/test_walkref
make -C firmware/host walkref-sil && env $E .venv/bin/python tools/walkref_sil_compare.py --n 8
```

The policy episodes need the candidate's run directory `sim/runs/cf7_r7_labc_s128r24d1` (`config.json`,
`params.pkl`; gitignored, copied from the r13 worktree). `check` and `tests/test_walkref_firmware.py` replay the
stored inputs and do not need it.

## 10. What is NOT done

1. **Integration into the robot's main loop and the bipedd command path.** Nobody calls `tick`. Wiring it in
   needs these:
   - a walk_ref policy profile (§6 item 1);
   - `ctrl_task` to call `tick` then `residual` in place of the action map, with `State` reset at each arm;
   - the shoulder angles and the leg goals in force passed in. Check that the control task reads the arm servos'
     positions every tick, and note that the shoulder zero is still an estimate (`home_pose.h`, #368). The
     detector uses only the deviation from a 1 s baseline, so a zero error does not matter to it;
   - the gait clock in coast mode;
   - bipedd's command path sending (vx, vy, wz) as the policy observes it.
2. **The standing-log measurement before v6's estimator is trusted** (walk-ref record §25.6). Take about ten 3 s
   stands on the lab floor and log the six sagittal servo errors. If (L − R) / 2 changes from stand to stand by
   more than about 1°, v6's estimate is noise on the robot and the candidate's student should run on `analytic5`.
   This port has no v5 switch. `have_legs = false` from the reset holds `rock_hat` at 0, which takes the
   re-zeroing out of the reference. Whether that equals `analytic5` for the student's purposes is to be checked in
   the sim before relying on it.
3. **The shoulder encoder noise check for the wall trigger.** `ad_thr` is 0.0061 rad, which is 4 encoder ticks. If
   the shoulders' standing and walking jitter (servo backlash, arm swing from the gait) reaches that, the reaction
   fires on its own.
4. **The start-from-stand rule** (§25.6 item 3). Every walk must start from a stand of at least 1.2 s, so that
   `rock_hat` converges (`cal_t0` 0.3 s, τ 0.2 s; it reaches 97 % of a 4° rock in 1.2 s). Nothing in the component
   enforces this. The firmware's start sequence or bipedd must hold the zero command that long after an arm.
5. **The full firmware SIL** (§6).
6. **Time per tick measured on the ESP32** (§7).

## 11. Bench checklist for the first use on hardware

Robot on the stand or held, then on the lab floor. One step at a time, and read each number before going on.

1. **The build.** Flash a build where `ctrl_task` calls `walkref::tick` and logs `q` and `flags`, but does not
   send `q` to the servos. Check that `esp_timer` shows the tick's time is well under 1 ms, and that the control
   loop still holds 50 Hz.
2. **The frames.** With the robot standing and zero command, compare `q` with the stand pose the policy expects
   (the reference's stand). Check that left and right are mirrored and that the signs match the plant's joint axes.
   A wrong sign shows here, before anything moves.
3. **The clock.** Check that `phase` comes from `GaitClock` before its advance, and that at the stand it coasts to
   π/2 and holds. Check that `freq` is the deploy rate. Log `flags & SwingL` against `sin(phase) > 0`.
4. **Standing log (the v6 decision).** Do about ten 3 s stands, re-placing the robot between them. Read
   `measuredRock()` and `rock_hat`, and record the spread. Then decide: run as is, re-zero the servos, or freeze
   `rock_hat` with `have_legs = false` (§10 item 2).
5. **Shoulder noise.** Log both shoulders' angles standing and while walking in place. Check that the peak deviation
   from a 1 s moving average stays well under 0.0061 rad (4 ticks). Then push one shoulder by hand while walking
   forward more than 4 s after the start. Expect `Trigger`, then 1 s of back-off, then a 1.5 s turn away from the
   pushed side.
6. **The first walk.** Send `q` to the servos with the zero action, i.e. `residual` with a = 0. Hold the zero
   command ≥ 1.2 s after arming, then 0.05 m/s, then 0.12 m/s, on the floor with a catcher. Stop by returning the
   command to 0 and check the ramp-out back to the stand.
7. **Then the policy.** Add the candidate's action through `residual()`, at 0.12 m/s first.
