# The analytic walking reference in the firmware (2026-12-24)

*Wired into the control loop on 2026-12-30: [record](2026-12-30-walk-firmware.md).*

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

**2026-12-26: controller v9 (§12).** The component now runs `analytic9` (parameters `sim/walk_ref_v6ar_v9.npz`).
v9 adds one input, a forward range reading, which can also trigger the wall reaction. A range-triggered reaction
backs off for 0.3 s instead of 1 s.
- With the reading at 2.0 m (no return, no sensor, an invalid reading) it is the v7 port **bit for bit**, so it
  also serves the no-sensor deployment.
- The v7 golden file passes unchanged.
- On 6 new closed-loop episodes (3369 ticks) the largest target error is **5.6e-6 rad**, with every branch equal on
  every tick.
- In the referee loop with the simulated sensor, C and Python agree on falls (0 of 24 each) and on travel within
  4 cm.
- The cost on the ESP32 is 6.5 KB (+0.5 KB). State, Input and Output keep their sizes, and the libm calls per tick
  are the same.
- The component is still inert. The ESP-IDF build now compiles it with `-ffp-contract=off`, as the host does.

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
| `range` (v9, §12) | m | the forward range reading; `kRangeMax` 2.0 (the default) when there is no sensor, no return, a timeout or an invalid reading (§12.3) |

| Output | |
|---|---|
| `q[12]` | the reference, rad, LEG_JOINTS order (L hip_yaw, hip_roll, hip_pitch, knee, ankle, ankle_roll, then R). This equals the policy's action order; the generator checks it against the env. |
| `flags` (uint16 since v9) | Moving 1, Stepping 2, Walking 4, **Trigger 8** (the wall reaction fired this tick, either source), **Reacting 16** (the reaction timer is running, which is the halt/back-off), Standing 32, CalActive 64, SwingL 128, SwingR 256; v9: **RangeTrigger 512** (the range fired it), **RangeReact 1024** (the running reaction's source is the range), **BackOff 2048** (the reaction is in its back-off phase) |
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
| 29 (v9) | `rg_kind` | bool | the running reaction's source is the range (it picks v9's timing). Placed in the padding, so the size is unchanged. |

`tools/gen_walkref_params.py` refuses a parameter file that switches on one of the unported terms. Its
`OFF_TERMS` are `fb_kx`, `fb_ky`, `cs_kx`, `cs_ky`, `ad_el`, `pz_pitch`, `pz_x`, `rx_ramp`, `on_gate`, `on_t`, `on_a`
and `st_k`, and since v9 also `rg_side`, `rg_clear`, `rg_tlift` and `rg_slow` (§12.2). A later reference that uses
one of them needs that term ported first; the generator's test pins the refusal.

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
env $E .venv/bin/python tools/gen_walkref_golden.py record9    # the v9 file (needs sim/runs/cf9_r7_labc_s128r24d1)
env $E .venv/bin/python tools/gen_walkref_golden.py check9     # re-derive the v9 file
make -C firmware/host build/test_walkref && firmware/host/build/test_walkref
make -C firmware/host walkref-sil && env $E .venv/bin/python tools/walkref_sil_compare.py --n 8
env $E .venv/bin/python tools/walkref_sil_compare.py --ref v9 --n 8     # v9 with the simulated sensor
```

The policy episodes need the candidate's run directory `sim/runs/cf7_r7_labc_s128r24d1` (`config.json`,
`params.pkl`; gitignored, copied from the r13 worktree). The v9 episodes need `sim/runs/cf9_r7_labc_s128r24d1`: the
same `params.pkl`, with a config on `analytic9` and the range sensor at its defaults (copied from the
`sim/walk-v9-range-grade` worktree). `check`, `check9` and `tests/test_walkref_firmware.py` replay the stored inputs
and do not need either.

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
5. **The full firmware SIL** (§6). For v9 the SIL's `SilSensors` would also carry the range reading.
6. **Time per tick measured on the ESP32** (§7).
7. **v9: the range sensor itself** (§12.3). There is no sensor on the robot, no driver, and no mount. Until one is
   fitted and its driver passes readings in, `range` stays at `kRangeMax`, and the component runs v7.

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
6. **The range reading (v9, only when a sensor is fitted; §12.3).** Do this before `q` goes to the servos, with
   `range` logged next to the tick's `flags`.
   1. **Open floor.** Walk the robot in place and forward across the open floor, away from walls, held or on a
      catcher. Log the reading. At the assumed 15° tilt the floor reads about 1.8 m at a level torso and more than
      0.87 m in every upright simulated episode. It can never read below the mount height (about 0.46 m).
      - Count the readings below 0.25 m and the `RangeTrigger` ticks. Both must be 0.
      - Look for floor returns at the mounted tilt: readings that follow the gait's pitch rather than a target. If
        the floor reads well short of about 1.8 m, the tilt, the mount height or the field of view differs from
        §12.3's assumptions.
   2. **Toward a wall.** Walk toward a wall head-on from about 1.5 m, then at about 30°, with the reading logged and
      the command forward. Check that the reading falls smoothly with distance. Check that it matches a tape
      measure from the sensor face within about 2 cm at 1.0, 0.5 and 0.25 m. Check that a timeout or invalid status
      arrives as 2.0, never as 0.
      - Expect `RangeTrigger` once the reading crosses 0.25 m.
      - Then 0.3 s of back-off (`BackOff`, 15 ticks) and the 1.5 s turn toward the command's turn side (left when the
        command does not turn).
   3. **The lab's surfaces.** Repeat step 2 at the lab's dark, glossy and angled surfaces: furniture, the door,
      chair legs, cable runs. Note any surface the sensor misses or reads long. The model assumes none (walk-ref
      record §28.8).
   4. **Rate and latency.** Check the driver's rate (a new reading at 50 Hz, or the last one held for at most one
      tick) and its age when `tick` reads it.
7. **The first walk.** Send `q` to the servos with the zero action, i.e. `residual` with a = 0. Hold the zero
   command ≥ 1.2 s after arming, then 0.05 m/s, then 0.12 m/s, on the floor with a catcher. Stop by returning the
   command to 0 and check the ramp-out back to the stand. With a sensor, first walk with `range` held at 2.0 (v7).
   Pass the reading in only after step 6 is clean.
8. **Then the policy.** Add the candidate's action through `residual()`, at 0.12 m/s first.

## 12. Controller v9: the forward range reading (2026-12-26)

The walk-ref record's §28–§30 add a forward range sensor to the sim and two controllers that use it.
- **v8:** a reading under 0.35 m while walking forward is a second trigger for the wall reaction.
- **v9:** the threshold is 0.25 m, and a range-triggered reaction backs off for 0.3 s instead of 1 s.

§30.14's verdict: deploy `robot_v9_walk_r7_labc_s128r24d1` on `analytic9` if a range sensor is fitted, and on
`analytic7` if not. With the reading at its maximum, v9 is v7. Branch `fw/walk-ref-v9`, off `sim/walk-v9-range-grade`
(a1037657).

### 12.1 Structure: one component, the v9 parameters, v7 by feeding 2.0 m

There were two choices: one component generated from the v9 npz, or two selectable parameter sets. **One
component** was chosen, because v9 contains v7 exactly:
- **The parameters.** `sim/walk_ref_v6ar_v9.npz` carries every v7 constant at v7's value. The v9-only entries are
  the `rg_*` knobs and the version flags. `tools/gen_walkref_params.py` refuses a v9 file in which any v7 constant
  differs from `sim/walk_ref_v6ar_v7.npz`, and a test pins this.
- **The Python.** The Python v9 with the reading at 2.0 m, and with no reading at all (`rng=None`), was replayed on
  all 10 v7 golden episodes (3536 ticks). It gives v7's targets and v7's 29 state floats on **every tick, 0
  mismatches**. The new state float (index 29, the reaction's source) stays 0.
  `test_v9_without_a_near_reading_is_the_v7_file[max|absent|inert]` pins this. The third case feeds random
  readings at or above 0.25 m.
- **The C port.** At `range` = 2.0 the v9 port hashes equal to the previous v7 port on all 10 episodes, at -O1 and
  -O2. The hash covers q, the v7 flags, `h`, `rock_hat` and the timer on every tick. `test_walkref` replays the v7
  golden file through the v9 component twice:
  - at `kRangeMax`, against the unchanged file (same bytes, `WREFGLD1`);
  - with a random inert reading in [0.25, 2] on every tick.

  In the second run, 0 ticks differ from the first in any output bit.

Two sets would mean two headers, two golden suites, and a build or run-time switch that could pick the wrong one on
the robot. One set has no switch. The no-sensor robot passes 2.0, which is also what a failed sensor reads. That
fallback is §30.12's "with the sensor failed, the candidate on v9 is v7", now in the firmware.

### 12.2 What changed in the component

| | v7 port | v9 port |
|---|---|---|
| parameters | `walk_ref_v6ar_v7.npz` | `walk_ref_v6ar_v9.npz`, plus `kRangeMax` 2.0 from `sim/range_sensor.py`'s `max_range` |
| `Input` | 168 B | 168 B: `float range = kRangeMax` sits in former padding |
| `State` | 104 B | 104 B: `bool rg_kind` (Python index 29) sits in padding |
| `Output::flags` | uint8 bits 0–7, plus `swing_r` | uint16: bit 8 SwingR, 9 RangeTrigger, 10 RangeReact, 11 BackOff |
| `libwalkref_sil` | ABI 1 | ABI 2: adds `walkref_sil_tick_range(…, float range, …)`. `walkref_sil_tick` is kept and passes `kRangeMax`. |
| golden | `walkref_golden.bin` (`WREFGLD1`, 18 inputs) | unchanged, plus `walkref_golden_v9.bin` (`WREFGLD2`, 19 inputs, flag bits 9–11) |

**The tick** (Python `react_step9` and `range_trigger8`):
- The arm detector runs first, unchanged.
- Then the range trigger:
  `trig_r = !trig_arm && range < rg_x && walking && cmd_vx > rx_vmin && t_on >= rg_arm − dt/2 && timer <= 0`
  - `rg_x` is 0.25 m. The comparison is strict.
  - `rg_arm` is 0, so the trigger is armed from the start.
  - `rg_idle` 1: it never re-fires while a reaction runs. An arm touch can still override a running range reaction,
    as in Python.
  - An arm trigger on the same tick wins.
  - The side is the sign of the command's turn rate, left when it is 0 (`rg_side` 0).
- A range trigger sets the timer to `rg_back` + `rg_turn` = 0.3 + 1.5 = **1.8 s** and records the source
  (`rg_kind`). An arm trigger sets 2.5 s and clears the source.
- While a range reaction runs, the back-off/turn switch, the back-off speed and the brace come from `rg_turn` 1.5 s,
  `rg_ret` 0.05 m/s and `rg_lift` 0.5. These equal v7's `rx_turn`, `rx_ret` and `rx_lift`, so with today's
  parameters only the back-off length differs: **15 ticks of back-off, then 75 of turn** (90 ticks in all), against
  50 + 75 for an arm touch. `test_walkref` checks these counts.
- **Not ported:** `rg_side`, `rg_clear`, `rg_tlift` and `rg_slow`. They are 0 in v9, and the generator refuses a
  file that sets one, as for v7's unported terms.
- **Precision.** As in §4, the timer stays double, and the four constants it is compared with (`rg_x`, `rg_arm`,
  `rg_back`, `rg_turn`) are also emitted as float64 literals. Python's float64 ties at the back-off's end then
  break the same way.
  - The reading is compared as `(double)range < rg_x`. 0.25 is exact in float, so the compiler reduces this to a
    float compare with the same result.
  - NaN compares false, so a NaN reading is inert. The driver should still not send one (§12.3).
  - `have_shoulders` false holds the whole reaction state (Python `arm=None`), **so it also disables the range
    trigger**. This is Python's structure: `range_trigger8` runs inside the arm branch. A robot whose shoulder
    encoders fail gets no range reaction either.

### 12.3 The sensor input contract (what the firmware driver must deliver)

| | contract | why |
|---|---|---|
| quantity | the distance along the sensor's ray to the first surface, in **metres**, float | `range_sensor.py`: one ray, 1 mm quantum |
| range | 0 < reading < 2.0 for a valid return; **2.0** (`walkref::kRangeMax`) otherwise | the sim clips a return beyond 2 m to 2.0 and reads 2.0 for no return or a dropout |
| no return, timeout, invalid status, out of range, sensor absent or failed | **pass 2.0** | 2.0 is inert. So is any value ≥ 0.25: the controller is then exactly v7 (§12.1). |
| never pass | 0 or a negative value as an error code; a stale value held for more than one tick | anything below 0.25 m is a wall. A held near value re-triggers once the reaction ends (1.8 s later). |
| rate | **50 Hz**: one reading per 20 ms control tick | the sim samples the ray every control tick |
| latency | **one tick** (the reading used at tick k was measured at tick k − 1) | the training and grading envs deliver the reading one tick late (`_rs_deliv`). A driver that is fresher is slightly better than the model. One with a 33 ms timing budget is slightly worse; noise and dropout at that size cost nothing measurable (walk-ref record §28.8, §30.12). |
| noise | σ ≈ 5 mm + 1 % of the distance; bias within ±10 mm | the sim's defaults. v9 held its gain at twice the noise, 10 % dropout, a ±5° tilt error and a ±25 mm bias (§30.12). |

The mount below is **an assumption, not a measurement** (walk-ref record §28, "Assumptions for the owner"). The
robot has no range sensor, and these numbers were chosen for the analysis:
- **Type:** a VL53-class time-of-flight sensor, modelled as a single ray. The real sensor has a cone, which the
  model does not have.
- **Position:** 0.10 m in front of the torso origin, on the centre line, 0.07 m above the hip-yaw axis: chest
  height, below the shoulders, 0.46 m above the floor at the stand.
- **Tilt:** 15° down from the torso's forward axis, with a ±2° tilt error per episode in training.
- **Floor:** at this tilt the floor reads 1.78 m at a level torso, 1.35 m at 20° and 1.09 m at 25° of total
  downward pitch. It can never read below 0.46 m.
- **Arms:** they are not in the ray at the stand, or in a walk.

If a sensor is fitted, its real mount, tilt, field of view and readings in the lab replace these numbers. Then
re-run walk-ref record §28.7 (false triggers on the open floor) and §30.12 (sensitivity) on the fitted geometry
before trusting §30.14's gain. Bench checklist step 6 (§11) collects the readings.

### 12.4 Parity: the v9 golden episodes

`tools/gen_walkref_golden.py record9` runs closed-loop referee episodes in the same way as §5:
- the CPU env with the candidate's config on `analytic9` (`sim/runs/cf9_r7_labc_s128r24d1`) and the range sensor
  at its defaults;
- the `measured` chain, in the lab world without cables.

It captures each tick's `wref_step` inputs together with the delivered reading. It replays the Python from the stand
on the float32 inputs. The Python's range trigger is captured from `range_trigger8` itself, not inferred.

For the wall episodes the referee steers the robot toward a point 3 m ahead (`eval_precision._steer`), placed
facing the lab wall at y = 1.85 m. An unsteered zero-action robot drifts off heading before it reaches the wall. Each episode
is cut 3.5 s after its first trigger.

The file `firmware/host/vectors/walkref_golden_v9.bin` is 700 KB: 6 episodes, 3369 ticks. Together with the v7 file
it is 1.38 MB, under the 1.5 MB budget, which a test checks. Recording twice gives the same bytes. The replay matches
the closed loop within 8.1e-8 rad, with 0 branch differences, and the env's target equals `residual()`'s formula
exactly. No episode falls.

| episode | setup | ticks | max \|q_C − q_Py\| (rad) | branches | events |
|---|---|---|---|---|---|
| z9_wall_head | zero action, stand 1 s then 0.12 m/s, head-on, 0.75 m from the wall | 472 | 5.6e-6 | all equal | first trigger: range at 5.92 s. 2 range triggers, 30 back-off ticks, 167 range-reaction ticks |
| p9_wall_head | the same, policy | 459 | 5.6e-6 | all equal | first trigger: range at 5.66 s. 2 range triggers |
| p9_wall_angle | policy, 30° off the wall's normal, 0.8 m from it | 529 | 2.3e-6 | all equal | first trigger: range at 7.06 s. 2 range triggers, then 11 arm-trigger ticks; an arm touch overrides a running range reaction once |
| p9_wander_arm_first | policy, `lab_wander` seed 1807, sensor on | 959 | 5.4e-6 | all equal | first trigger: **arm at 15.66 s, before any range trigger**. 7 arm-trigger ticks, 0 range |
| z9_wall_dropout | zero action, head-on, dropout 0.3 | 451 | 4.4e-6 | all equal | 131 no-return ticks among the approach; 3 range triggers |
| p9_wall_absent | policy, head-on, sensor absent (every reading 2.0) | 499 | 2.9e-6 | all equal | arm at 6.46 s: v7's path. 64 arm-trigger ticks |

`test_walkref` replays every episode through `tick` and `residual`.
- **Exact checks:** all 12 flag bits on every tick. These are the range trigger tick, the arm trigger tick, the
  reaction's source and back-off phase, Reacting, the stepping freeze (Stepping / Walking), the stand calibration,
  and the swing sides.
- **Checks within 1e-4:** q, the target, `h`, the timer and `rock_hat`.
- **Results:** max \|dq\| = max \|dtarget\| = **5.6e-6 rad** over the v9 file (v7 file: 7.7e-6, unchanged), and max
  \|dh\| 2.4e-7.
- **Unit tests** (`testRangeTrigger`):
  - 120 standing ticks at 0.1 m do not trigger;
  - a trigger while walking gives side −1 for a right-turn command, and the timer at exactly 1.8 s;
  - there is no re-trigger during the reaction; it has 15 back-off ticks and 90 in all; it re-triggers after;
  - an arm touch overrides it (2.5 s, side from the arms, source cleared);
  - the threshold is strict at exactly 0.25 m;
  - NaN is inert;
  - `cmd_vx` = `rx_vmin` does not count as forward;
  - `have_shoulders` false disables it;
  - the side is left for a straight command.

The test prints the per-episode counts: `walkref 301 checks, 0 failures`.

### 12.5 The C reference in the loop, with the simulated sensor

`tools/walkref_sil_compare.py --ref v9` runs the candidate on `analytic9` with the sensor at its defaults. The
env's delivered reading goes both to the C port (`walkref_sil_tick_range`) and to the Python shadow. Same seeds as
§6 (100 i + 7, i < 8), `measured` chain. Log: `walkref_fw_2026-12-26_v9_sil_compare.txt`.

| scenario | reference | falls / 8 | forward m (mean) | lateral m | trigger ticks (of them range) | nearest reading | max \|dq\| vs shadow | branch ticks |
|---|---|---|---|---|---|---|---|---|
| probe 0.12 m/s | Python | 0 | 1.004 | −0.101 | 0 | 1.375 m | | |
| | C | 0 | 1.004 | −0.101 | 0 | 1.375 m | 8.1e-6 | 0 |
| probe 0.24 m/s | Python | 0 | 1.251 | −0.240 | 0 | 1.303 m | | |
| | C | 0 | 1.251 | −0.240 | 0 | 1.303 m | 8.1e-6 | 0 |
| lab_wander | Python | 0 | 0.637 | −0.021 | 111 (5) | 0.156 m | | |
| | C | 0 | 0.641 | −0.020 | 104 (5) | 0.156 m | 8.2e-6 | 0 |

- **Falls:** the outcome is equal per seed on 24 of 24.
- **Travel:** |forward_Py − forward_C| is at most 1 mm on the probes. In the lab it is at most 39 mm (seed 307),
  with a median of 0.
- **Range triggers:** the same in both (seed 7: 2, seed 207: 3).
- **Trigger ticks:** the lab totals differ only on seed 607 (80 against 73). These are arm touches after the
  trajectories part, as in §6.
- **Branches:** C and Python agree on every branch along each trajectory.
- **The probes:** they never come within 1.3 m of a return, so v9 equals v7 there (the same numbers as §6's
  table).
- **v7's one fall now holds:** `lab_wander` seed 7, which fell at 25.42 s on v7, stays up on v9. Two range
  reactions turn it away first. This is one seed, not a measurement of the gain; §30 has 128-seed numbers.

`--ref v7` (the default) was re-run against the v9 component, with the reading at `kRangeMax` and the new flag bits
masked off. It reproduces §6's table exactly.

### 12.6 Cost

| | v7 port | v9 port | how |
|---|---|---|---|
| ESP32 code + constants, as §7 (contraction on) | 5975 B (`tick` 4589 B) | **6471 B** (`tick` 5037 B, literals 876 B) | `xtensa-esp32-elf-g++` 14.2 `-O2 -mlongcalls -ffunction-sections`, `size` on the object |
| the same with `-ffp-contract=off`, as the component now builds (`libwalkref.a` from `make firmware`) | 6042 B (`tick` 4653 B) | **6538 B** (`tick` 5101 B) | as above |
| State / Input / Output | 104 / 168 / 64 B | **104 / 168 / 64 B** | `sizeof`: host, and xtensa `static_assert` |
| libm calls per tick | 32.9 | **32.9** (32.9 on the v9 file) | `-Wl,--wrap` over the golden files' 3536 and 3369 ticks: 4.9 `sinf`, 4 `cosf`, 6 `asinf`, 4 `atan2f`, 8 `sqrtf`, 1 `expf`, 5 `fmodf`. The range path calls none. |
| soft-double call sites in `tick` | 33 | **40** (2 more `__gedf2`, 2 `__gtdf2`, 2 `__muldf3`, 1 `__subdf3`) | relocations in the xtensa object. The extra sites are the range trigger's arming time and the back-off switch. About 25 executed per tick (was about 20). |

The 0.5 KB is the range trigger, the source-dependent timing and the 16-bit flags. Time per tick on the ESP32 is
still not measured (§7, §10 item 6).

**Contraction.** The host build that the golden files check compiles with `-ffp-contract=off`. The IDF component
did not: GCC's default `-ffp-contract=fast` fused 51 `a*b+c` into `madd.s`/`msub.s`, so the ESP32 would have
rounded differently from the verified port. This was true of the v7 port too. The component's `CMakeLists.txt` now
sets `-ffp-contract=off`, as `components/policy` does for `q8.cpp`, and the built `libwalkref.a` has 0
`madd.s`/`msub.s`. This makes the ESP32 code the same arithmetic as the host's. It is not a measurement on the
ESP32: newlib's `sinf`/`asinf` on the LX6 may round differently from glibc's. That difference is within the 1e-4
tolerance's margin, but it is unmeasured.

### 12.7 Inert: checked again

- No file in `firmware/main/` includes `walkref/walkref.h` or mentions walkref.
- `make firmware` (offline ESP-IDF, `build/firmware`) builds `libwalkref.a`, which has the four `T` symbols.
  `nm -C bimo_firmware.elf | grep -ci walkref` gives **0**.
- A second build with `-DEXCLUDE_COMPONENTS=walkref` (`build/firmware-nowalkref`, no `libwalkref.a`) was compared
  section by section with `objcopy -O binary`:
  - `.flash.text`: **711888 B, byte-identical**;
  - `.flash.rodata`: 318740 B, identical;
  - `.iram0.text`: 98199 B, identical;
  - `.dram0.data`: 27992 B, identical.
- Both `.bin` images are 1158240 B (0x11ac60). They differ in 68 bytes: the app descriptor's build time and ELF
  hash, and the image hash.
- The check was run both before and after the `-ffp-contract=off` change, with the same result.

### 12.8 Tests

- `make -C firmware/host test`: **ALL GREEN**. It includes `test_walkref` (301 checks) and its run of
  `libwalkref_sil`'s ABI on both golden files.
- `make cmake-check`: 21 of 21 ctest tests pass. ESP-IDF's cmake 3.30.2 must come first on PATH.
- `tests/test_walkref_firmware.py -n 4`: 15 passed. They cover:
  - the v9 header's constants and float64 literals;
  - the refusals: each unported term, and a moved v7 constant;
  - the v7 equivalence of the Python v9;
  - the v9 file re-derives from today's Python;
  - the scenario coverage and the size budget.
- `make cppcheck` is clean. The new inline suppressions are on conditions over generated constants: `rg_idle`, and
  the three source-dependent timing constants that equal v7's.
- `clang-tidy` with the repo's config is clean on `walkref.cpp`, `test_walkref.cpp` and `walkref_sil.cpp`.

### 12.9 Doubts

1. **The arm gate on the range trigger.** With `have_shoulders` false (a dropped arm bus), the range reaction is off
   too, because that is how the Python is structured. On the robot a failed shoulder read should not disable a
   working range sensor. Changing this means changing the Python and re-grading, not only the firmware.
2. **A reading of 0 is a wall.** The sim clips readings to [0, 2], so 0 is a valid near return in the model. A driver
   that reports errors as 0 would trigger a reaction on every one. The contract says to pass 2.0. The component
   does not guard against 0, because guarding would break parity with the trained model.
3. **The wall episodes are steered by the referee** toward a point ahead. They are realistic for the controller,
   but they are not the wander's free walk; the wander episode covers that. The `lab_wander` arm-first episode is
   cut at 3.5 s after its first trigger, so later range triggers in that episode are not in the file.
4. **The sensor model is §28's assumption** (§12.3). Parity shows that the C code equals the Python. It shows
   nothing about whether the Python's sensor resembles a real VL53 on this robot. Bench step 6 is where that gets
   checked.
5. **ESP32 numerics.** With contraction off the arithmetic matches the host's. libm still differs (newlib against
   glibc), and nothing ran on the target. The 1e-4 tolerance leaves about 12× margin over the host error, but the
   target error is unmeasured.
