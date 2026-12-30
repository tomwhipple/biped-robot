# Servo reference

Every joint on the robot is a Feetech **STS3215** (the 12 V class, part number
ST-3215-C018) except the two hip rolls, IDs 52 (right) and 51 (left), which are **STS3250s**:
same case, horn and connector ([DESIGN.md §4](../DESIGN.md)). All of them sit on one half-duplex TTL bus at 1 Mbaud off the General
Driver board's H5, which feeds power lite's J8; the servos' power and the
four branches they plug into are on power lite
([wiring.md](wiring.md#servo-bus)).

This page covers:

- ID assignment, and the ID → joint map;
- calibration, and how it is stored;
- the registers the robot depends on;
- what has been measured on the servo.

The robot's 17-servo ID map is in
[§2.1](#21-the-robot-the-map-as-assembled): the v6 legs **as assembled**
(2026-10-23), with each ID written on its servo's case. The firmware carries
it as its bus joint set; the compiled policy drives the 12 leg joints of the
v6 legs plant ([§2.2](#22-what-the-policy-drives-the-12-leg-joints)). The procedure from a bare board to the first arm is
[bringup.md](bringup.md). The bench-safety rules are in
[AGENTS.md](../AGENTS.md#bench-safety).

## 1. The bus and ID assignment

- **Every servo ships as ID 1.** Two servos with the same ID on the bus do not enumerate reliably.
- **Assign IDs one servo at a time.** Put exactly one servo on the bus, with the board powered off between swaps (do not hot-plug the bus). Set its ID, then label the case with the ID and the joint name on a face that stays readable after assembly.
- **Use the firmware CLI to set IDs.** Run it over the `USB` port at 115200, in bench mode:

  ```
  scan              # expect exactly one servo, at id 1
  reg 1 3 2         # Model_Number: 777 = STS3215 (an STS3250 reads 2825)
  reg 1 9 2         # min angle limit, expect 0
  reg 1 11 2        # max angle limit, expect 4095
  reg 1 33          # mode, expect 0 (position)
  gains 1           # position P / D / I (registers 21/22/23), factory 32/32/0
  id 1 <new>
  ```

- **What `id` does** (`cmdId` in `firmware/main/cli.cpp`):
  1. It refuses if `<new>` already answers.
  2. It unlocks the EEPROM (register 55 ← 0), writes register 5, and locks it again under the new ID.
  3. It waits 2 s for the EEPROM commit, then pings the new ID.
  4. On success it prints `ok, verified after commit -- safe to power down`. `WROTE BUT DID NOT VERIFY` means rescan before trusting it.
- **Checking the whole bus.**
  - `scan` names each ID's joint in the firmware's map.
  - `ping` with no argument checks every bus servo (IDs 1–17) against the fitted set in the calibration.
- **The duplicate-ID signature.** One servo answers intermittently, returns `bad-reply` and a nonsense 0.0 V, and another ID is missing. That is two servos answering to one ID. **Suspect a duplicate ID before suspecting the wiring.**
- **`tools/servo_tool.py` does not work with this firmware.**
  - It speaks the Feetech protocol through the stock firmware of Waveshare's *Servo Driver with ESP32*: its web UI at 192.168.4.1 and its `SERIAL_FORWARDING` USB↔bus bridge.
  - This repo's firmware owns the USB port as the CLI.
  - Its `setid` (unlock 55, write 5, lock), `info` and `fixrange` (mode 0, limits 0..4095) remain the register-level reference for these operations.
- **The CLI writes no arbitrary register.** `reg` is read-only by design. The
  register writes it has are named and gated: `id` (5), `middle` (40 ← 128),
  and `gains <id> <P> <D>` (21/22, [§4](#4-registers)).

## 2. ID → joint map

### 2.1 The robot: the map as assembled

> **The leg IDs are the ones on the robot (2026-10-23).** The v6 legs were
> assembled, and their IDs read off the robot on the stand
> (`tools/rom_sweep.py`, `hw_sessions/2026-10-23/legs/`); the owner wrote each
> ID on its servo's case. **Servos are not renumbered to fit this table: the
> table follows the robot.** The neck and arm IDs (13–17) are still a
> proposal until the neck and arms are fitted (issue #77). The branches are
> power lite's (J4–J7, below).

The robot has 17 servos: 12 in the legs, one in the neck, four in the arms.

![Front view of the robot with every joint marked: servo ID, joint name, bus port](img/servo_map.png)

About the map:

- **The left leg is 9, 51, 2, 3, 4, 12 and the right 10, 52, 6, 7, 8, 11**,
  pelvis outward.
- **The STS3250 hip rolls are 52 (right) and 51 (left).**
- **The ankle rolls are 11 (right) and 12 (left)**, as proposed.
- **New servos are appended, right before left:** the neck 13, then the arms,
  shoulder before elbow, which is also their chain order.
- **Every servo plugs into power lite**, into one of four branch headers
  ([pcb/power-lite/harness.md](../pcb/power-lite/harness.md#j4j8-servo-branches-and-the-data-line)):
  J4 the right leg, J5 the right upper chain, J6 the left leg, J7 the left
  upper chain. The General Driver's H5 takes one lead, to power lite's J8, which
  carries the data line only; H6 is not used
  ([assembly.md §12](assembly.md#12-cabling)). The four branches share one bus.
- **Each leg is one chain outward from the pelvis**, ending at the ankle roll.
  Every STS3215 has two paralleled ports, so a chain is a line. The neck rides
  the right arm's branch (J5).
- **History.** The plan before power lite (#207) put the servos on the General
  Driver's H5 (port A, the right side) and H6 (port B, the left side), each
  port feeding a passive bus splitter: one branch down the leg, one up to the
  shoulder girdle, with 9 and 8 servos on the two ports. The splitter was never
  selected. Which port each leg was plugged into was not checked on the
  2026-10-23 assembly.

| ID | joint | branch (power lite) | hop from power lite |
|---|---|---|---|
| 10 | `R_hip_yaw` | J4, right leg | 1 |
| 52 | `R_hip_roll` (STS3250) | J4, right leg | 2 |
| 6 | `R_hip_pitch` | J4, right leg | 3 |
| 7 | `R_knee` | J4, right leg | 4 |
| 8 | `R_ankle` (pitch) | J4, right leg | 5 |
| 11 | `R_ankle_roll` | J4, right leg | 6 |
| 13 | `neck_yaw` | J5, right upper | 1 |
| 14 | `R_shoulder` | J5, right upper | 2 |
| 15 | `R_elbow` | J5, right upper | 3 |
| 9 | `L_hip_yaw` | J6, left leg | 1 |
| 51 | `L_hip_roll` (STS3250) | J6, left leg | 2 |
| 2 | `L_hip_pitch` | J6, left leg | 3 |
| 3 | `L_knee` | J6, left leg | 4 |
| 4 | `L_ankle` (pitch) | J6, left leg | 5 |
| 12 | `L_ankle_roll` | J6, left leg | 6 |
| 16 | `L_shoulder` | J7, left upper | 1 |
| 17 | `L_elbow` | J7, left upper | 2 |

```
J4 ─ 10 R_hip_yaw ─ 52 R_hip_roll ─ 6 R_hip_pitch ─ 7 R_knee ─ 8 R_ankle ─ 11 R_ankle_roll
J5 ─ 13 neck_yaw ─ 14 R_shoulder ─ 15 R_elbow
J6 ─ 9 L_hip_yaw ─ 51 L_hip_roll ─ 2 L_hip_pitch ─ 3 L_knee ─ 4 L_ankle ─ 12 L_ankle_roll
J7 ─ 16 L_shoulder ─ 17 L_elbow

General Driver H5 ─ J8: the data line only, to all four
```

The figure above (`img/servo_map.png`) still labels each joint with the old
bus port, A or B. Read A as J4 or J5 and B as J6 or J7.

Open (issue #77):

- **Current.** Each branch lead carries its whole chain on a ~3 A-class
  connector ([wiring.md](wiring.md#servo-bus)): J4–J7 are Molex 22-03-5035 headers. The simulated budget is in
  [wiring.md](wiring.md#current-measured-budget-issue-77). The walk fits it.
  The prone get-up puts 7–8.5 A peaks on one leg's lead, and how to carry
  that is open.
- **Lead lengths** per hop are measured in
  [wiring.md](wiring.md#per-hop-lead-lengths-from-the-v6-cad-arms1): every hop
  fits the stock 150 mm lead with the fold loop folded in **except the
  shoulder→elbow hop, which needs ~380 mm** along its route (312 mm of route plus the fold loop) — it crosses the
  290° shoulder fold with no strain relief drawn. The shoulder lead itself
  exits the pod through the girdle's open-to-top notch, then runs aft through
  the elbow lead's slot in the aft tie and round the pod; the elbow servo
  rides the upper arm, so the lead does not cross the elbow.
  Source: `cad/v6/lead_lengths.py` (constants + an assembly-sweep
  crosscheck).

The joint names are the plant's: `build/v6/sim/bimo_biped_v6ar.xml`, with the arms from
`sim/gen_plant_v6.py`.

The map is compiled in, in places that must agree (the SIL suite's
`test_bus_map_is_one_map_everywhere` and the firmware's static_asserts check
it):

- `firmware/components/obs/include/obs/bus_map.h`, the firmware's **bus joint
  set**: calibration, the mechanical envelope, `pose`, `home`, the readback,
  the gain check, the telemetry joint block and the SIL arrays are all
  indexed by it, in **bus index order** (`kBusJointNames`). Bus index *b* is
  servo `kBusServoId[b]`, **not** ID *b* + 1: look a servo up with
  `obs::busIndexOfId` (C++) or `BUS_IDS.index` (Python);
- `BUS` in `tools/bus_cal.py`, what the bench tools read;
- `JOINT_NAMES` in `link/protocol.py`, the telemetry joint block (bus order);
- `ID_BY_ROLE` in `tools/gen_obs_spec.py`, so a policy's generated
  `kServoId` uses the same map;
- the gain table `firmware/main/servo_gains.h` (rows by servo ID).

If the map changes, those, this table, the figure (`make figures`), and the
rows of §3.3 and §4 change in one commit.

### 2.2 What the policy drives: the 12 leg joints

The **policy joint set** is the joints the compiled policy observes and
commands, a subset of the bus joints. Its source of truth is
the generated `obs/obs_spec.h` (`build/policy/<set>/`, `make policy`; `kJointNames`, `kServoId`):

- `tools/gen_obs_spec.py` generates it from the deployed run's config, the plant `build/v6/sim/bimo_biped_v6legs.xml`, and `ID_BY_ROLE`.
- `firmware/host/test_obs.cpp` pins it.

| servo ID | joint | action index | side (branch) |
|---|---|---|---|
| 10 | `R_hip_yaw` | 6 | right (J4) |
| 52 | `R_hip_roll` | 7 | right (J4) |
| 6 | `R_hip_pitch` | 8 | right (J4) |
| 7 | `R_knee` | 9 | right (J4) |
| 8 | `R_ankle` | 10 | right (J4) |
| 11 | `R_ankle_roll` | 11 | right (J4) |
| 9 | `L_hip_yaw` | 0 | left (J6) |
| 51 | `L_hip_roll` | 1 | left (J6) |
| 2 | `L_hip_pitch` | 2 | left (J6) |
| 3 | `L_knee` | 3 | left (J6) |
| 4 | `L_ankle` | 4 | left (J6) |
| 12 | `L_ankle_roll` | 5 | left (J6) |

- "Left" is the robot's own left: +Y in the plant, with the robot facing +X.

**The policy's action order is not bus-ID order.** The action vector is in sim
actuator order:

```
[L_hip_yaw, L_hip_roll, L_hip_pitch, L_knee, L_ankle, L_ankle_roll,
 R_hip_yaw, R_hip_roll, R_hip_pitch, R_knee, R_ankle, R_ankle_roll]
```

The firmware indexes `obs::kServoId = {9, 51, 2, 3, 4, 12, 10, 52, 6, 7, 8, 11}` by action
index, so action 0 (`L_hip_yaw`) drives servo ID 9. `obs::policyToBus(j)` is the bus joint of
policy joint *j*.

While armed, the loop reads every **fitted** bus servo, feeds the policy its
joints, and **holds every other fitted servo**: at the trained target when
the deployed run holds that servo (the robot's runs hold the neck at 0 and
the arms at their walking pose; `kHeldServoId`/`kHeldTarget` in
`obs_spec.h`), reached along the takeover ramp; otherwise where it was
measured at the takeover (under the deployed legs policy, which holds none:
the neck and arms, once fitted). `run` refuses unless every policy
joint is fitted.

## 3. Calibration: zero, direction, envelope

**Every joint is calibrated in the plant's frame**: angle 0 is the plant's 0.
For the legs and the neck that is the standing pose. Each joint has two
calibration values:

- `zero_steps`: the encoder ticks at the plant's 0;
- `dir`: the sign that maps the sim's joint angle onto servo ticks.

**The home pose** is where `home` drives every fitted servo and what `cal zero`
latches: one plant angle per joint in `firmware/main/home_pose.h` (`kHomeDeg`).
It is the stand (0) for the legs and the neck, with the arms folded: the
elbows at their −100° fold stop, the shoulders at −15° (an estimate, §3.2).
`tools/bus_cal.py` reads the same table, so a bench `pose` holds every joint it
does not name at home.

There are two zeroing mechanisms, and they are **not interchangeable**:

| | `middle <id>` | `cal …` |
|---|---|---|
| writes | the servo's own offset (register 40 ← 128 latches the current position as 2048) | the firmware's calibration in NVS |
| lives | in the servo's EEPROM. It travels with the servo and survives reflashing the board | on the board. It is bound to the servo map |
| sets | a coarse zero, and keeps the zero away from the 0/4095 encoder wrap | a fine zero trim, plus the direction sign, which the servo cannot express |
| side effect | leaves torque **off** | none |

1. Hold the assembled robot at the home pose: standing, the arms folded.
2. Run `middle` on each servo. Never run it on a bare servo: it defines 2048 wherever the horn happens to sit.
3. Run `cal zero` to absorb the residual. The horn seats on a 25-tooth spline, so a purely mechanical zero is never exact. `cal zero` stores `zero_steps` = the tick read − `dir` × the home angle, so set an arm's `dir` before zeroing it; it refuses a joint whose plant 0 would land off the encoder.
4. Run `cal save`.

A zero left near 0 or 4095 truncates the joint's range at the wrap. `cal zero`,
`cal set`, `cal dir` and `cal load` refuse one on a leg or the neck when the
joint's envelope (§3.3) would cross the wrap; `force` as the last word accepts
it. A blob that already holds such a zero is kept as stored at boot and by
`cal migrate`; the boot log, `cal show` and `stat` name its joints. `home` and
`run` (typed, or an arm over the link) refuse, before torque goes on, while a
fitted leg or neck joint crosses the wrap or reads farther from home than its
travel allows (`firmware/main/cal_guard.h`). `home force` and `run force`, on the
tether only, skip that check; a zero accepted with `force` needs them.

The `cal` subcommands, all in bench mode. Rows are the 17 bus joints; a
`<joint>` is a joint name (`L_knee`) or a servo ID (`7`):

```
cal show                          # per joint: id, zero, dir, fitted; and whether NVS was loaded
cal zero [joint] [force]          # latch the current position as the home pose (all joints, or one)
cal dir <joint> <1|-1> [force]
cal set <joint> <zero> <1|-1> [force]   # type a row in by hand, when the robot cannot be posed
cal fit <joint> <0|1>             # say by hand whether this robot carries the servo
cal save | load [force] | reset   # reset erases NVS: 2048 / +1, legs and neck fitted, arms NOT FITTED
cal migrate                       # explicit v1-blob path; see below
```

**Fitted.** Each bus joint is fitted (the robot carries it) or not. The loop,
`pose`, `home`, `ping`, `volt` and the gain check touch fitted servos only: a
SYNC READ that waits on an absent servo costs its whole timeout every tick.
`cal zero` with no joint named sets it from the bus: a servo that answers is
fitted, one that does not is marked `NOT FITTED` (the legs-only body comes
out as its 12 leg joints). `cal fit` sets it by hand.

**How calibration is stored.**

- The servo calibration is a versioned NVS blob (`firmware/main/cal_store.h`, magic "BMC1", version 4: every row in the plant's frame). It holds, for every bus joint:
  - the joint count (17);
  - `zero_steps`, `dir` and `fitted`;
  - the bus map (`kBusServoId`) it was measured under;
  - a CRC-32.
- The boot load rejects a blob in any of these cases, and the robot then boots uncalibrated:
  - it was measured under a different servo map (so every calibration saved before the 2026-10-23 as-assembled map is rejected: recalibrate the v6 body);
  - its joint count is different;
  - it is corrupt.
- An uncalibrated robot refuses `run` and `home`.
- **A version-2 blob migrates at boot, exactly, with no re-calibration.** v2 was the prototype's: indexed by its 10 policy joints, with their servo map. Boot checks that map, puts each value on its JOINT's bus index — by name, because the bus map's IDs changed with the v6 assembly (`kLegacyJointNames`) — marks those ten fitted and the rest not, and re-saves the result as v4 under the same NVS key. The boot log says `cal: migrated v2 -> v4`.
- **A version-3 blob migrates at boot: the legs and the neck exactly, the arms NOT FITTED** (#368). v3 has v4's layout, but its arm rows (14–17) were in the arms' home frame, and `home` drives a plant-frame angle, so an arm row of unknown frame is never driven. Boot keeps every value (`cal show` lists them), marks the four arms NOT FITTED, and re-saves as v4. The boot log says `cal: migrated v3 -> v4 (arms not fitted until re-calibrated in the plant frame, #368)`.
- **An arm is fitted only by `cal set`**, its plant-frame row typed in (§3.2), and stays fitted through `cal save` and boot. `cal zero` re-trims a fitted arm (held at its home pose) but skips an unfitted one, `cal fit <arm> 1` is refused on an unfitted arm, and `move` refuses an unfitted arm. The defaults have the arms NOT FITTED: an uncalibrated boot, and `cal reset`.
- A v1 blob cannot prove its map. It migrates automatically only if it exactly equals the compiled reference table, `firmware/main/asbuilt_cal.h`. Otherwise `cal migrate` loads it into the live calibration for a human to check against §3.1 before `cal save`.
- The IMU calibration (bias, mount, gyro scale) is a separate blob. It does not depend on the servo map.
- **Re-zero after any horn or mechanical work.** Horn screws work loose.

**Directions.**

- `dir` cannot be read from the encoder.
- To settle each one, drive the joint alone (`torque <id>`, then small `move` steps) and compare with the sim's prediction for that joint at +20°.
- **Never infer a sign from a compound motion.**

**Travel probes.**

- Set the goal to the present position *before* enabling torque.
- Drive one servo at a time, in small steps (20 ticks at 200 steps/s), watching load in `pos`.

**The mechanical envelope.**

- `firmware/main/mech_envelope.h` is the bench clamp that `move`, `pose` and `home` apply, one row per bus joint.
- It is deliberately separate from the policy range (`kJointLo`/`kJointHi` in `obs_spec.h`). Widening the policy range rescales the action map and invalidates trained runs.
- A `static_assert` requires the envelope to contain the policy range.
- Change the header and §3.3 in the same commit, and name the evidence for every widening.

### 3.1 As-built zero calibration

These are the prototype's values, in its servo map, compiled into
`firmware/main/asbuilt_cal.h` as the reference a v1 blob migrates against
(above). Keep the two the same. The robot's zeros are in §3.2.

| joint | ID | zero (ticks) | Δ from 2048 | dir |
|---|---|---|---|---|
| `L_hip_yaw` | 10 | 1692 | −356 | +1 |
| `L_hip_roll` | 5 | 2418 | +370 | **−1** |
| `L_hip_pitch` | 6 | 2001 | −47 | +1 |
| `L_knee` | 7 | 1581 | −467 | **−1** |
| `L_ankle` | 8 | 3535 | +1487 | +1 |
| `R_hip_yaw` | 9 | 1806 | −242 | +1 |
| `R_hip_roll` | 1 | 3532 | +1484 | **−1** |
| `R_hip_pitch` | 2 | 2479 | +431 | +1 |
| `R_knee` | 3 | 2063 | +15 | **−1** |
| `R_ankle` | 4 | 3437 | +1389 | +1 |

- The large offsets are horn clocking.
- `R_knee` and `L_hip_pitch` sit near 2048 because `middle` re-centred them at the standing pose, which keeps their range clear of the 4095 wrap.

### 3.2 Direction signs

This is where the toe moves at +20° in the plant, for each joint in
isolation:

| joint | sim-positive moves the toe |
|---|---|
| hip yaw | toward the robot's **left** (right leg toe-in, left leg toe-out) |
| hip roll | toward the robot's **left** (left leg abducts, right leg adducts) |
| hip pitch | **backward**: hip extension |
| knee | forward/up: hyperextension. **Flexion is negative** (knee axis `0 -1 0`) |
| ankle | **down**: plantarflexion |

- Roll and knee have `dir` −1 on both legs; yaw, pitch, ankle and ankle roll have +1. The servos are mounted the same way on each side, not mirrored.
- The neck, shoulder and elbow signs are derived on the robot when they are fitted. **Never carry a sign over from another body.**
- **The arms, derived 2026-11-16** on the bench (arms mounted upside down on a desk, wired to the old ESP32 controller on the Pi `biped.local`; video `~/arms/sweep_*.mp4` on the Pi). Each arm servo was a factory ID 1 (one had been set to 5) and was re-IDed alone on the bus, its joint identified by a ±100-tick wiggle on camera.
  - **Home is the owner's pose; zero is the plant's 0** (#368). Home: "elbows backward, forearms pulled up", the forearm folded as far as the mechanism allows. `middle` on each servo there (home = 2048, carried in the servo's EEPROM). The calibration rows are in the plant's frame, as on every joint, and `home` drives each arm to its home angle (`firmware/main/home_pose.h`), so the home pose is unchanged by the frame.
  - Signs, read from the fold: the elbow folds forward (plant −), so the side the folded forearm points to is the robot's front. Shoulder positive = back (plant convention). Elbow positive = opening from the fold stop.

  | joint | ID | zero (plant 0) | `dir` | home | measured travel from home (ticks → degrees) |
  |---|---|---|---|---|---|
  | `R_shoulder` | 14 | 1877 for the horn as fitted on 2026-11-16; about 3470 re-indexed (both estimates) | −1 | −15° (estimate) | +ticks swings forward: free to the encoder end (+179°); −ticks (back) reached the desk at −127° |
  | `R_elbow` | 15 | 3186 | +1 | −100° | +ticks opens: free through +179.3°; −ticks = the fold hard stop at home (23 % load 3.5° in) |
  | `L_shoulder` | 16 | 2219 for the horn as fitted on 2026-11-16; about 626 re-indexed (both estimates) | +1 | −15° (estimate) | ±31.6° probed only (objects near the bench); no contact |
  | `L_elbow` | 17 | 910 | −1 | −100° | −ticks opens: free through 179.3°; +ticks = the fold hard stop at home (26 % load 1.8° in) |

  The shoulder rows 1877 and 2219 belong to the horn position of 2026-11-16. The robot on torso v9 needs the shoulders re-indexed (below), and then neither is right; about 3470 and 626 are computed, not measured, so type in the ticks read on the bench ([the bench script](design-v6/2026-12-29-v9-bench-bringup.md)).

  Each zero is the home tick (2048) − `dir` × the home angle × 4096/360, rounded as the firmware rounds. On the robot's board, first check that `cal show` lists the four arms NOT FITTED (a board saved by a v3 build boots with `cal: migrated v3 -> v4 (arms not fitted ...)`; one never calibrated has them not fitted by default), then type the plant-frame rows in, which fits them. `<R>` and `<L>` are the ticks read with each arm hanging plumb after the re-indexing:

  ```
  cal set 14 <R> -1
  cal set 15 3186 1
  cal set 16 <L> 1
  cal set 17 910 -1
  cal save
  ```

  - **The elbows' home is measured.** The elbows at ±1138 ticks from home (≈ 100° open) put each forearm in line with its upper arm, the plant's 0, so the fold stop is the plant's −100° (`ARM_ROM` in `cad/v6/dimensions_v6.py`: −100 … +10). `R_elbow`: 2048 + 1138 = 3186 (`dir` +1); `L_elbow`: 2048 − 1138 = 910 (`dir` −1). The CAD's elbow range is far smaller than the 179° the bench elbows open freely.
  - **The shoulders' home is an estimate, to confirm on the robot.** Nobody has measured where the owner's home puts the upper arm in the plant's frame. −15° (15° forward of hanging) is the arms' folded rest pose in the CAD and the plant (`ARM_REST_SHOULDER`, Tom 2026-10-06; `HOLD_DEG` in `sim/mjx/robot_plant.py`; profile `v6ar`'s default pose), the folded pose the CAD sweeps clear of the legs. The other reading, the arm hanging (0, how [assembly.md §11d](assembly.md#11d-arms-a-mirror-pair) seats the upper arm on its horn), is one horn tooth (14.4°) away. Whatever the true value, `home` still lands on tick 2048 with these rows; only the meaning of a policy's shoulder angle depends on it. To confirm: with torque off, hang each arm plumb (plant 0) and read its tick (`pos 14`, `pos 16`): that tick is the shoulder's plant-0 zero. If it is not 1877 (R) or 2219 (L), `cal set` it, and change the shoulder's `kHomeDeg` entry to `dir` × (2048 − tick) × 360/4096 so `home` stays where it was.
  - **The shoulders' encoder does not fit an arm policy yet.** Their policy range, −20 … +270° (2026-12-18, #417: the forward get-up needs 255°; it was −90 … +200°), fits the encoder only with the plant-0 zero in 229 … 1022 (`dir` +1) or 3073 … 3866 (`dir` −1), that is with 2048 at plant +90 … +160°. With 2048 at home (about −15°) the encoder ends at plant +165°, short of the forward get-up's 255°. The design indexes the horn so 2048 sits at plant +125°, the middle of the range (`ARM_SERVO_CENTER` in `cad/v6/dimensions_v6.py`; the sims model the same window). Before an arm policy runs on the robot, re-centre each shoulder: torque off, the arm swung to about plant +125° (straight back, 90°, then 35° further up), `middle 14` (or 16), then hang the arm plumb and `cal set` the tick read there as its zero (`dir` unchanged; about 3470 for `R_shoulder`, 626 for `L_shoulder`). `home` then still folds the arm to its home angle; only the tick changes.

- **The v6 legs, derived 2026-10-23** (each joint moved alone, ±8° to ±35° from the standing pose, filmed from the front; `hw_sessions/2026-10-23/calibration/`); every pair agrees across the legs:

  | joint | left (ID, `dir`) | right (ID, `dir`) | how it was read |
  |---|---|---|---|
  | hip yaw | 9, +1 | 10, +1 | which side face of the leg comes into view at 35° |
  | hip roll | 51, −1 | 52, −1 | outward-only 8° moves, and the ROM sweep's inward crossing |
  | hip pitch | 2, +1 | 6, +1 | ±25°: the foot comes toward the camera (bigger, lower) in flexion |
  | knee | 3, −1 | 7, −1 | ±30°: flexion lifts the foot away; hyperextension kicks the sole toward the camera |
  | ankle | 4, +1 | 8, +1 | ±20°: toes up turns the sole to the camera |
  | ankle roll | 12, +1 | 11, +1 | ±15–22°: which end of the sole plate rises |

  Zeros, for the legs before torso v9 (on v9 the yaw servos are turned half round, so every zero is taken again: [the bench script](design-v6/2026-12-29-v9-bench-bringup.md)): `middle` on every leg servo in the owner's standing pose, then `cal zero` and `cal save`; restored from NVS on reboot. The neck and arms are not fitted. The zeros in NVS, re-latched with `cal zero` in the owner's standing pose with the left foot clamped to the desk (2026-10-24); the four roll zeros then set with `cal set` so the legs stand parallel under load at zero (measured on camera: leg axes against each other and the torso edges, 5.2° of convergence corrected to 0.3°):

  | joint | left (ID, zero) | right (ID, zero) |
  |---|---|---|
  | hip yaw | 9, 2153 | 10, 2184 |
  | hip roll | 51, 1991 | 52, 2082 |
  | hip pitch | 2, 2058 | 6, 1997 |
  | knee | 3, 1977 | 7, 2125 |
  | ankle | 4, 2091 | 8, 2045 |
  | ankle roll | 12, 1997 | 11, 2108 |

### 3.3 Mechanical envelope

The bench clamp in `mech_envelope.h`: `kMechLo` / `kMechHi`, one row per bus
joint. `move`, `pose` and `home` clamp to it, and so does a held servo's
trained target (the neck, the arms). Angles are in the sim joint frame.

| joint | envelope | evidence |
|---|---|---|
| hip yaw | ±45° | v6 legs plant range; the robot's stops are at ±86° (below) |
| hip roll | 45° abduction / 30° adduction | plant range; the legs touch from about 9° of adduction (below, §3.3a) |
| hip pitch | −120° … +90° | plant range; forward stop measured at −124° |
| knee | −130° … +5° | plant range; +5° is a policy cap, the mechanism hyperextends to ~95° |
| ankle | ±45° | plant ctrlrange; not a stop (free to ±78°) |
| ankle roll (11, 12) | ±25° | plant range; stop at +27.9 L / −26.9 R on the outer-edge-up side only |
| neck yaw (13) | ±90° | plant range (`build/v6/sim/bimo_biped_v6ar.xml`); never probed |
| shoulder (14, 16) | none (±360°, never clamps) | no software limit, by the owner's choice (2026-11-16); the encoder's 0…4095 is the only bound. Bench sweep, from home: 179° free one way (R), the desk stopped the other at −127° (R); L probed ±31.6° only (objects nearby) |
| elbow (15, 17) | −100° … +79° | measured 2026-11-16 (§3.2, arms): −100 = home = the fold hard stop; the open side is free through +79.3° (home +179.3°), the end of the encoder range from home. The policy range, −100 … +10°, sits inside it |

The arm rows are in the plant's frame, like the rest; the bench measured them
from home (§3.2, arms), which is the plant's −100° for the elbows.

The leg rows are the v6 legs plant's policy range, not the robot's stops; the
robot's **measured** stops lie outside every row and are below. The earlier
prototype's measured leg rows were a second table in the header until #81 folded it
away: no compiled policy had selected them since every policy set drives the
ankle rolls, and the header now refuses a policy that does not.

#### Measured on the robot, 2026-11-02 (v6 legs)

Every leg joint was swept in both directions: guarded sweeps (§3.3a), robot hanging,
sim angle conventions. The CAD was probed at the same angles and agrees with every row.
Source: `hw_sessions/2026-11-02/NOTES.md` ("ROM pass 3"). The sim carries these stops
in `build/v6/sim/bimo_biped_v6legs_meas.xml` / `_v6ar_meas.xml` (`gen_plant_v6.MEASURED_STOPS`).
The policy ranges there are unchanged.

| joint | measured (L / R) | CAD | was assumed | sim `_meas` stop |
|---|---|---|---|---|
| hip yaw | free to +85.9…86.7 / −86.5…86.7 | no stop (1.8 mm gap, constant) | ±45 | ±90 |
| hip roll | outward ≥ 57.7 (L; R start offset 51.3); inward −24.0 / +27.3 free with the other leg forward | clear to 55 | ±55 | ±58 |
| hip pitch | forward **stop −125.1 / −123.6**; backward +104.8 light touch (L) / +84 free (R) | wall meets flange from −118.4; clear to 90 back | −120 … +90 | −124 … +104 |
| knee | flexion ≥ 130.4; hyperextension ≥ 93.8 | ~132 hard / 95 | −130 … +95 (policy: +5) | −132 … +95 |
| ankle pitch | free to ±78 both legs (sweep ceiling) | no stop (32 mm clear at 76) | ±40 ("stops") | ±80 |
| ankle roll | outer edge up: **stop +27.9 / −26.9** (roll vs pitch servo cases); inner edge up free to −46.4 / +46.5 | cases 1.05 mm at 25, overlap at 27.9; 7 mm clear at 46.5 | ±25 | L −50 … +27.5, R −27.5 … +50 |

- Ankle pitch ±40 is a design range, not a stop.
- The knee's +5 is a policy cap. The mechanism hyperextends to ~95.
- Ankle roll has a stop on the outer-edge-up side only. The policy's ±25 stays 2.5° inside it.
- Leg-on-leg contact, from the CAD: with one hip rolled inward and the other leg at 0, the
  feet touch at 8° and the shins overlap from 9°. With the other leg pitched −70°, the
  thighs touch at ~27–30°.

**Resolved: the right hip pitch "block" at +23° on 2026-10-23 was the test stand.** It
was seen as about +23° of extension, load −168. On 2026-11-02 it showed up again at
+18.8°. With the leg straight, ID 6 stopped at +15.5° against the stand post. With the
right hip roll held out at −41°, the same joint went to +58.9° with no stop. The left
hip's backward "stop" at +52.6° was the stand too: +78.7° with the roll held out, and
+104.8° in pass 3. Clear the stand, with the roll held out, before any backward hip
motion on the stand.

Pose-dependent leg-on-leg contact is not in this table, because a per-joint clamp
cannot express it. The plant handles it with inter-leg collision geoms.

### 3.3a Powered sweeps: guards (after the 2026-11-02 hip break)

On 2026-11-02 a sweep stepped the right hip roll inward to +30° (the policy's limit) with
the robot hanging on the stand. The legs touch at about 9°, and the hip rolls (51/52) are
not on the firmware's clamp map, so nothing capped the move. The right leg drove into the
left and broke the hip. The only force check was |load| > 400–450, read after each step;
the load rose 0 → 8 → 64 → 144, then **fell** to 56 and 8 while the joint kept following,
which is the part yielding.

`tools/rom_sweep.py` and `tools/joint_goto.py` now apply `tools/sweep_guard.py` to every step:

- **Power, sampled during the move.** Power is |present current| (reg 69) × bus voltage,
  sampled during the move and after it. A step aborts above the last step's power plus its
  trend plus `--step-w` (0.35 W). That catches a contact landing on top of a hanging leg's
  smooth gravity load. A step also aborts above the at-rest baseline plus `--rise-w`
  (1.5 W), or above `--abs-w` (4 W).
- **Load drop while following.** |load| falling by more than half from ≥ 100 while the
  joint still follows aborts.
- **Torque limit.** The swept servo's RAM torque limit (reg 48, via `regw`) is
  `--torque-limit` (400/1000) for the sweep, and is restored afterwards, also on an abort.
- **Inward hip roll.** Inward hip roll is capped at 6°, short of leg-leg contact, unless
  `--allow-contact` is given, and that is only for when the other leg has been moved clear.
  The tool applies the cap because the firmware does not.

Never sweep to the policy's or the sim's limits: they are not the robot's collision-free
envelope.

### 3.4 Model-range sweep and measured knee ROM

These are prototype measurements.

`tools/bench_rom_sweep.py` swept every joint to 90 % of its model range on the
test stand. It uses single-servo torque, stepped waypoints, a webcam frame plus
position and load at each waypoint, and auto-release on any anomaly. Results:

- Every joint tracked. Following error was ≤ 8 ticks and loads ≤ 72/1000, at 33–35 °C, with no fault flags and a clean return to zero.
- Hip-roll adduction brings the legs into contact from about **−9°**. A torque-off leg rests at −7°, leaning on the other one.
  - The plant's inter-leg collision capsules are calibrated to these onsets.
  - The sweep tool caps inward roll at 6°.
- Yaw toe-in was clean to 20°, and the ankles to ±36°.

The knee drives cleanly to **−94.6° and +94.5°**:

- load ≤ 172/1000 (5.9 % of stall), 31 °C flat, over two continuous full-range sweeps at 400–450 steps/s;
- reaching +95° needed the encoder re-centred (`middle`), because the zero it had left only +11.4° before the 4095 wrap. That is an encoder-placement limit, not a mechanical one.


- The robot's plant (`build/v6/sim/bimo_biped_v6ar.xml`) allows −130° to +5°: flexion is negative, and hyperextension is capped at 5° (a policy cap; §3.3).

## 4. Registers

Addresses come from the Feetech ST3215 memory table v3.7. The firmware constants
are in `firmware/components/scsbus/include/scsbus/registers.h`, which also cites the
table's URL. Things to know about the table:

- Two-byte values are **little-endian**. The older SC series is big-endian.
- EEPROM writes stick only while the lock (register 55) is 0.
- The defaults below are the memory table's. That table was written against the 7.4 V part (its voltage-limit defaults, registers 14/15, are 8.0/4.0 V). **Read the registers on a C018; don't assume the defaults.**

| addr | name | bytes | default | notes |
|---|---|---|---|---|
| 3 | Model_Number (the table lists 3/4 as servo major/minor version, 9/3) | 2, read-only | 777 | STS3215 = **777**, STS3250 = **2825** (LeRobot's Feetech table). The check for a genuine part on arrival |
| 5 | ID | 1 | 1 | 0–253; 254 is broadcast |
| 9 / 11 | min / max angle limit | 2 | 0 / 4095 | must read 0 / 4095 in position mode |
| 21 | **position-loop P** | 1 | 32 | 0–254. The robot runs the factory 32 on every servo (per-ID table below) |
| 22 | position-loop D | 1 | 32 | factory 32 on every servo |
| 23 | position-loop I | 1 | 0 | the first fallback if a joint proves too soft (needs an integral term in the sim servo model first) |
| 26 / 27 | CW / CCW dead zone | 1 | 1 / 1 step | |
| 28 | protection current | 2 | 500 (× 6.5 mA) | |
| 33 | operating mode | 1 | 0 | 0 = position |
| 34 | protective torque | 1 | 20 % | output after overload protection trips |
| 35 | protection time | 1 | 200 (× 10 ms = 2 s) | how long the overload must last |
| 36 | overload torque | 1 | 80 % | the threshold that starts that timer |
| 38 | over-current protection time | 1 | 200 (× 10 ms) | |
| 40 | torque enable | 1 | 0 | 0 off, 1 on, **128 latches the current position as 2048** |
| 41 | acceleration | 1 | 0 | 100 steps/s² per LSB |
| 42 | goal position | 2 | | **a write auto-enables torque**: any goal write is a motion command |
| 46 | goal speed | 2 | | steps/s; 0 = unlimited |
| 48 | torque limit | 2 | | loaded from register 16 at power-on |
| 55 | EEPROM lock | 1 | | 0 = unlocked (writes persist), 1 = locked |
| 56 | present position | 2 | | sign in bit 15 |
| 58 | present speed | 2 | | steps/s, sign in bit 15 |
| 60 | present load | 2 | | 0.1 % duty, sign in bit 10 |
| 62 | present voltage | 1 | | 0.1 V. battguard and telemetry read this |
| 63 | present temperature | 1 | | °C |
| 65 | status | 1 | | error bits: voltage, sensor, temperature, current, angle, overload |
| 69 | present current | 2 | | 6.5 mA per LSB |

**Gains.** Every servo runs the factory P / D 32 / 32 (the per-ID table
below). The bench (issue #73, `experiments/plan-b-bench/`) found no raised P
worth its roughness: the STS3215 is smoothest at P 96 / D 0 (≈ 2.8× its P 32
stiffness), shakes at P 128 and limit-cycles at P 160; the STS3250
limit-cycles from P 96. A high P can buzz or limit-cycle through gear play.
LeRobot lowers the same register to 16 on its STS3215 arms for that reason.

**The measurement: `experiments/plan-b-bench/gain_bench.py`.** It drives this CLI over the tether,
one typed `go` per motion. Raw data goes to `hw_sessions/<date>/gain_bench/`;
the record goes in `experiments/plan-b-bench/`, with the rig and its dated sessions.

1. `scan`, then `read <id>`: which ID answers; P, D, I, the dead zones, the protection registers and the model number (777).
   - An ID on the bus map (1–17) has its `move` clamped to that joint's envelope, after it is sent. The motion steps take one only with `--allow-bus-id`, and then check every target against the envelope computed from the board's `cal show` and `mech_envelope.h`.
   - `park <id>` turns the bare horn into that band, and clear of the 0/4095 encoder wrap, before the lever goes on. It writes no EEPROM.
2. `stiffness <id> --goal <ticks> --rest <ticks>`: at each P the servo raises the bare lever from hanging straight down (REST) to straight out (GOAL), holds it there while the loads are hung, and lowers it back. Torque is released, and gains written, only at REST.
   - k is the slope of deflection on torque over the loaded points, with an intercept so the friction share drops out.
   - What passes is the ratio to P = 32.
   - The ladder is 32 / 64 / 96 / 128 / 160, with D raised with P. 128 is exactly 4 × 32, so a servo whose stiffness is proportional to P lands on the line there and a tick decides; 160 shows whether the trend carries on. A ratio within one standard error under a threshold reads MARGINAL.
3. `hold <id>`: the leg-like inertia, hanging down (the gear play floats) and horizontal (preloaded).
   - At each P: a quiet hold, then a 2° step out and back.
   - Quiet means ≤ 2 counts peak to peak and no protection bit.
   - If a raised P buzzes with D raised too, re-run it with D at 32 (`--ladder 128:32`). D differentiates a quantized encoder.
4. `stance`: step 1. It writes each P to whichever servo sits in the stance hip roll, runs `squat_bench.py --balance <side>:8:0 --balance-mode stance`, reads the roll's shortfall and restores the gains.
5. `report`: the tables and the verdict.

`--rehearse` runs the servo steps against a simulated servo, with no hardware.

**Writing the gains: `gains <id> <P> <D>`** (bench mode, one servo by ID,
never broadcast; `scsbus::writePositionGains`):

1. Reads register 40 and **refuses unless torque is off** on that servo (an
   unreadable torque state is a refusal too). `release <id>` first.
2. Unlocks the EEPROM (55 ← 0).
3. Writes P and D in one 2-byte write at 21.
4. Locks the EEPROM (55 ← 1). A failed step 2 or 3 still re-sends the lock.
5. Waits 2 s for the EEPROM commit, as `id` does.
6. Reads 21/22 back and prints `verified after commit -- safe to power down`,
   or `WROTE BUT READ BACK ...`.

It never writes a goal and never touches torque. P must be 1–254 and D 0–254.
`gains <id>` reads one servo's P, D and I against its expected row; `gains` with
no argument checks every servo. Power-cycle and `gains` again to prove the value
persisted.

**The arm gate.** A factory reset or a swapped spare silently returns to P = 32,
and the robot would then fall at its first crossover. So the firmware reads
registers 21/22 from every fitted servo **at boot and again before every
arm**, and compares them with the compiled expected table,
`firmware/main/servo_gains.h`:

- any difference, or a servo that does not answer, **refuses the arm** with
  `ArmResult` `REFUSED_GAINS` (10), which the `BENCH` beacon carries and every
  console prints ([control-channel.md](control-channel.md#saying-why-the-bench-diagnostic));
- the tether prints the failing rows (`expect P .. D ..  read P .. D ..`);
- a boot check that fails puts the same verdict on the beacon before anyone arms.
  A board powered from USB with the pack off reads no servo, so it says so; the
  arm re-reads once the pack is on.

The table is compiled in rather than stored in NVS: it is a design value with
evidence behind it, reviewed in git. Each row also carries the stiffness its
gains give **in the training sim's units** (`kSimKpScale`, the sim's
`servo_kp_scale`), and the table is checked at compile time against the
deployed policy: the run's per-servo factor (`kServoKpScale` in the generated
`obs_spec.h`, from its config.json `servo_kp_scale`) must equal its row's
factor on every plant servo (`--servo-kp-scale asbuilt`, the sim's copy of
this table; `tests/test_servo_gains_asbuilt.py` pins the two equal). The one
other contract that builds is the legacy one: every plant servo trained at 1.0
on a factory row (a pre-2026-10-30 policy on the model's uncalibrated stock
servo). Anything else, e.g. the sim's `robot` preset, does not build.
`gains <id> <P> <D>` changes a servo, not what the robot expects; writing a
value the table does not hold makes the next arm refuse, and the CLI says so.
**Change `servo_gains.h` and the table below in the same commit, and name the
measurement.**

**The factor is not P / 32.** The model's servo (kp 12 N·m/rad, §4 of
[DESIGN.md](../DESIGN.md)) is soft for a real P 32: an STS3215 at P 32
measured 34 ± 3 N·m/rad on the bench's bottles (2.8×,
[plan-b-bench 2026-10-01](../experiments/plan-b-bench/2026-10-01-plan-b-bench.md)),
and on the legs-only robot at P 32 the one-leg lift reads the stance ankle-roll
encoder at 1.0–1.5° where the model gives 1.3° at 2.8× and 4.5° at 1×; the
STS3250 hip roll reads 0.7–0.9° where the model gives 0.74° at 4×, 1.45° at 2×
(`sim/roll_compliance.py` against hw 2026-10-24,
[roll-compliance-2026-10-24.md](design-v6/roll-compliance-2026-10-24.md)).
The servo's own load register suggests less (≈ 17 N·m/rad, 1.4×, below), but
its N·m scale is unverified.

**Per-ID gains (2026-10-30).** Every servo runs the factory 32/32. No P is
raised: the STS3250 limit-cycles from P 96 and P 64 / D 32, its clean raised
gain, has no stiffness measurement
([plan-b-bench 2026-10-23](../experiments/plan-b-bench/2026-10-23-plan-b-bench.md));
the STS3215's P 96 / D 0 was never run on the robot. Raise a row only with its
measured factor.

| ID | joint | servo | P (21) | D (22) | I (23) | sim factor | evidence |
|---|---|---|---|---|---|---|---|
| 52 | `R_hip_roll` | STS3250 | 32 | 32 | 0 | 4.0 | factory; one-leg lift hip-roll encoder (hw 2026-10-24) |
| 6 | `R_hip_pitch` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 7 | `R_knee` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 8 | `R_ankle` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 51 | `L_hip_roll` | STS3250 | 32 | 32 | 0 | 4.0 | factory; one-leg lift hip-roll encoder |
| 2 | `L_hip_pitch` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 3 | `L_knee` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 4 | `L_ankle` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 10 | `R_hip_yaw` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 9 | `L_hip_yaw` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bench bottles at P 32 |
| 11 | `R_ankle_roll` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bottles, and the one-leg lift ankle-roll encoder |
| 12 | `L_ankle_roll` | STS3215 | 32 | 32 | 0 | 2.8 | factory; bottles, and the one-leg lift ankle-roll encoder |
| 13 | `neck_yaw` | STS3215 | 32 | 32 | 0 | 2.8 | factory (not on the legs-only body) |
| 14 | `R_shoulder` | STS3215 | 32 | 32 | 0 | 2.8 | factory gains, re-locked 2026-11-16 after the ID write; `middle`d at home |
| 15 | `R_elbow` | STS3215 | 32 | 32 | 0 | 2.8 | factory gains, re-locked 2026-11-16 after the ID write; `middle`d at home |
| 16 | `L_shoulder` | STS3215 | 32 | 32 | 0 | 2.8 | factory gains, re-locked 2026-11-16 after the ID write; `middle`d at home |
| 17 | `L_elbow` | STS3215 | 32 | 32 | 0 | 2.8 | factory gains, re-locked 2026-11-16 after the ID write; `middle`d at home |

The gate checks P and D; I is shown by `gains <id>` but not gated (it stays 0
until the integral fallback, which needs an integral term in the sim first).

**Protections** (C018 sheet §7-11; thresholds in registers 28 and 34–38):

- **Overload.** More than 80 % of stall held for 2 s drops the output to 20 % torque. A new position command clears the flag.
  - In the get-up, the shoulder runs at 74–78 % of stall, which is close. Watch it on the bench.
- **Over-current.** More than 2 A for 2 s turns the output off.
- **Voltage.** Above 14 V or below 4 V the servo protects itself and recovers automatically.
- **Temperature.** Above 70 °C, torque goes off.

## 5. Measured STS3215 behaviour

| quantity | value | source |
|---|---|---|
| stall torque | 30 kg·cm = **2.94 N·m** at 12 V (±10 %) | C018 sheet; `_STS_STALL_12V` in `sim/walker_env.py` |
| current | stall 2.7 A, no-load running 180 mA, stopped 30 mA | C018 sheet |
| no-load speed | **4.04 rad/s at 12 V**, measured: a ceiling of ~2700 steps/s at 12.3 V (4.14 rad/s), 14 % under the datasheet's 0.222 s/60° | `tools/measure_servo_speed.py`, `R_knee` free sweeps over 2140 ticks. `_STS_NOLOAD_12V` |
| speed tracking | commanded goal speeds of 500–2000 steps/s are exact to 0.5 %. Lifting a leg, the speed derates to ~1650 steps/s | same run |
| response | **≈ 85 ms of pure dead time plus a ≈ 30 ms first-order lag (5 Hz)**, independent of amplitude and load. No rate limit below 650 steps/s | clamped-foot step test, 16 traces at 3 loads. The referee uses `act_delay_ticks` 4 (80 ms) and training randomises dead time |
| static stiffness at P = 32 | stance hip roll 1.2° short at load 120 (≈ 0.35 N·m), i.e. **≈ 17 N·m/rad**. The deploy model fits 12 N·m/rad, on the soft side | [design record](design-v6/2026-09-13-design-record.md) §4.4 |
| powered friction | **≈ 0.235 N·m** (8 % of stall): load ≈ 80/1000 at a steady 200 steps/s, four servos | `move <id> 3600 0 200` while polling `pos` |
| unpowered backdrive friction | **not measured**. The sim assumes 0.35 N·m (`off_frictionloss`); 0.235 N·m is a lower bound | |
| gear backlash | ≤ 0.5° (datasheet). The deploy model uses 1° | C018 sheet |
| joint play, printed chains | 1–2° in the yaw/roll chains and 2–3° free at the hip roll, by tilt hysteresis. Pitch chains ≤ 1.5° once the horn screws were tightened | prototype. The robot's rule: ≤ 3° per roll joint, ≤ 1° targeted, measured before the first walk |
| resolution | 4096 steps/rev (0.088°/step); middle = 2048 | |
| mass | 55 ± 1 g | C018 sheet |

The measurements behind the speed, response and friction rows are in
`docs/archive/2026-07-to-09-prototype-design-log.md`,
`docs/archive/2026-09-04-joystick-roadmap.md` and
`docs/archive/2026-07-26-bringup-day1.md`.
