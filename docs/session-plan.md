# Session plan: the robot on torso v9

The order of the robot sessions once the rebuild on torso v9 is done. An agent on `mira` runs them, with Tom beside the
robot; Tom calls each session. **Nothing on this page has been run.** The commands were checked against the code and the
tools' `--help`, without a robot.

| session | what | needs | flash |
|---|---|---|---|
| [0](#0-the-power-board-while-the-torso-is-open) | power board, protection board, pack | the torso still open | none |
| [1](#1-calibration-the-v9-bench-script) | calibration, IMU, signs, arms, neck: [the v9 bench script](design-v6/2026-12-29-v9-bench-bringup.md) | 0 | `main` |
| [2](#2-power-stops-and-the-17-servo-bus) | power, stops and the 17-servo bus | 1 | none |
| [3](#3-the-first-march-the-new-baseline) | the first march: the new baseline | 2 | none |
| [4](#4-the-115-ms-stall) | the 115 ms stall: A/B, then PR #355, then PR #360 | 3 | #355, #360 |
| [5](#5-the-first-get-up) | the first get-up, profile `v6arkneel` | 1 and 2 | `v6arkneel`: **ask Tom** |

Session 5 does not need 3 or 4. Every session ends in a state where the robot can be left.

## Rules

- **One step per message.** Give the full wiring (from which pin to which pin) and what the reading decides. Send no
  motion command after hands-on work until Tom says go.
- **One change per run, mildest first, one motion per go.** Release torque between runs, with the torso held.
- **Film every step where the agent moves a servo**, from before the port opens until a few seconds after it closes.
  Images stay on the LAN.
- **Any bus write is a motion command.** Never check a calibration by writing to a servo.
- **Opening the USB port reboots the board** (rail off; RAM settings and learned trims lost). Open it once per session,
  through `board_bridge.py`, and keep it open.
- **After every boot, until session 1 is finished: `fall autohome off` on the tether.** See session 1.
- **`home`, and `torque` without an ID, switch every servo on**, the neck and arms too. Hands and cables clear.
- **Disarming does not lower the robot.** It stands on friction and can tip. The spotter holds the torso first.
- **After a fall:** look at the parts, `home`, then repeat session 3's march and compare the loads. A roll joint that has
  lost its load is a broken part: stop.
- **One commander.** `board_host` and `board_uart` stay commented out in the Pi's `/etc/biped.conf`.
- Never work around a `REFUSED` line. Read it and fix the cause.

| stop, fastest first | effect |
|---|---|
| the E-stop toggle (J11) | servo power off, the robot drops. Tom keeps a hand on it in every run |
| `tools/estop.py --button` in its own terminal, any key | torque off. `s` = soft: holds stiff. `q` quits |
| `track halt` | freezes the track, torque on |
| `track stop` | ends at the next step end, then rests |
| `release` | torque off; only with the torso held |
| `bench` | ends an armed run (limp), drops the rail |

The bench fall guard goes limp past 30° for 100 ms. It stays on.

`IMU LOST while armed` or `... while holding` on the tether: the IMU stopped answering, or repeats the same numbers, and
the robot went limp. It does not home itself. `imu`, `imu reinit`, then `home`. `REFUSED: no new reading from the IMU` at
an arm is the same fault. `... has answered for only N ms`: it is just back; arm again after a second. `REFUSED: no IMU
answered at boot`: `imu reinit`, then arm; never `run stub force` on the robot. `imu reinit` needs `bench` first.

## What may be flashed

| image | approved? |
|---|---|
| `main`, PR #355, PR #360 | **yes**: #297 decision 4 (Tom, 2026-11-12: whenever the USB tether is connected) and #362 |
| the get-up, `POLICY=v6arkneel`, or its fallback `POLICY=v6ar` | **ask Tom** |
| a walking policy, `LEG_ODOM=1`, the arm channel (PR #383), anything else | **ask Tom** |

**Every image for this robot is built with `POWER_LITE=1`.** The default image never closes the servo relay.

How to flash. Tom: robot on the stand or lying, pack out, E-stop at STOP, USB in the port marked `USB`. Agent: end the
bridge, then

```sh
cd <checkout>/build/<image> && sha256sum bimo_firmware.bin      # the sum noted at the build
sg dialout -c "$HOME/.espressif/python_env/idf5.4_py3.14_env/bin/python -m esptool --chip esp32 -p /dev/ttyUSB0 \
  -b 460800 --before default_reset --after hard_reset write_flash @flash_args"
```

Pass: `Hash of data verified` three times. Start the bridge, then: `stat` names the expected run; `imu reinit`;
`imu scan` finds 0x6B; `cal show` is unchanged; `bench`, `batt`, `rail` are clean.

## Before Tom calls (agent, no robot)

1. Merge `main` into PR #355 and then #355 into PR #360, pass the gate, push. Both predate the v9 firmware: flashed as
   they are, they would remove the checks that stop `home` and `run` on a wrong calibration.
   `git log --oneline origin/<branch>..origin/main -- firmware link` must print nothing for `fw/cli-no-stall-297` and
   `fw/posetick-task-297`.
2. Make three checkouts:
   `git -C ~/code/robot worktree add --detach ~/code/robot-session origin/main`, the same for `~/code/robot-s355`
   (`origin/fw/cli-no-stall-297`) and `~/code/robot-s360` (`origin/fw/posetick-task-297`). In each:
   `ln -s ../robot/.venv .venv`, then `make firmware POWER_LITE=1`. Note each image's `sha256sum`.
3. Print the v9 tags and prepare their config: [tools/vision](../tools/vision/README.md#get-up-and-walk-scoring-torso-v9).
4. Start the flight collector, `tools/flight_session.sh start v9`, and the camera:
   `setsid nohup $PY tools/vision/camd.py --source emeet --dir $CAMD >> ~/camd-emeet.log 2>&1 &`

```sh
cd ~/code/robot-session; PY=.venv/bin/python; CAMD=~/cam-segments-emeet; CFG=<the v9 vision.json>
W="$PY tools/wcli.py"                                      # one CLI line over Wi-Fi: $W stat
TH="$PY experiments/roll-balance/track_host.py"
S="--seed 3,3 --ankle-ff 3,3 --h 0.012 --shift-s 2.0 --lower-s 0.5"
G="$S --amp 0.75,0.75"
T6="--T 6 --raise-s 2.2"                                   # 6.5 s a step
T4="--T 4 --settle 0.3 --ss-s 2.2 --raise-s 1.5"           # 4.5 s a step
FWD="$T4 --ahead 1 --swing-tilt 3 --dir fwd --steps 8 --stride-mm 40"
[ -p /tmp/robot.fifo ] || mkfifo /tmp/robot.fifo           # the tether, in its own terminal:
$PY tools/board_bridge.py /tmp/robot.fifo <log> --port /dev/ttyUSB0
```

"Tether" means `echo '<line>' > /tmp/robot.fifo`; the reply is in the log.

## 0. The power board, while the torso is open

Tom, with a meter. The board's underside must be reachable, so do this before power lite goes on its carrier
([assembly.md §9b](assembly.md#9b-protection-board-power-lite-and-the-carrier-from-the-rear)). No servo goes into J4–J8
before step 1 passes.

1. J4–J8: [bringup.md 4.1](../pcb/power-lite/bringup.md#41-p4-the-servo-headers-before-any-servo). The first board has
   them turned round. If they still are:
   [the rework](../pcb/power-lite/assembly.md#rework-j4j8-seated-with-the-bevel-at-pin-3). Never swap contacts in a lead.
2. The protection board and the pack: [bringup.md Part 3](../pcb/power-lite/bringup.md#part-3-the-bms-and-the-pack-on-the-board).
   The protection board comes up **off**; press its button for a second after every pack swap.
3. Once the servo leads are in, and **J8 is still empty**: ten closures of the relay onto the servos,
   [bringup.md 4.2 and 4.3](../pcb/power-lite/bringup.md#42-set-up). If `RAIL_V` stays up with the E-stop at STOP, the
   contact is welded: unplug the pack at once.

## 1. Calibration: the v9 bench script

Follow [the v9 bench script](design-v6/2026-12-29-v9-bench-bringup.md). It is the only source for its steps. The image is
`~/code/robot-session/build/firmware-powerlite`. The one rule that must not slip: **`fall autohome off` on the tether after
every boot**, before anything else. Without it the robot homes itself on zeros that are not yet valid, with Tom's hands on
the legs (the script says how).

Do not type the shoulder rows 1877 and 2219 from [servo-map.md §3.2](servo-map.md#32-direction-signs): they belong to the
old horn position.

**Go on if** its step 9 ends with every joint read back, all signs match its table, and the lean test in its step 3 passed.
Then `cal save`, keep a copy of `cal show`, and `fall autohome on` if Tom wants it.

## 2. Power, stops and the 17-servo bus

On the stand, legs and arms free, filmed.

| step | do | pass |
|---|---|---|
| 1 | on a bench supply only: scope the servo rail while Tom back-drives a knee by hand with torque on (check T1, [harness.md](../pcb/power-lite/harness.md#a-bench-supply-instead-of-the-pack)) | below 13.5 V; above it, use the pack |
| 2 | USB out. `$W 'rail on'` twice, `$W stat` after each | `last reset` unchanged. If it resets, keep the USB in |
| 3 | `$W gains`; `$W 'sread 50'` | all servos at P 32 / D 32; every read answered. Record the time: 17 servos are estimated at 4.8 ms |
| 4 | `$W torque`, one 17-tick `pose` near home, then `$W home --wait 'home readback' --timeout 20` | all joints read back |
| 5 | `rail off` first, each time. `home`, then the E-stop toggle; toggle back, `bench`. `home`, then `tools/estop.py --soft`, then `release` | the relay drops at once; the soft stop holds, and `release` drops the relay |
| 6 | the pick-up: [README step 16](../pcb/power-lite/README.md#the-bench-check-with-the-esp32), first with `fall autohome off`, then `on` | off: nothing moves until `home`. On: it homes after 1 s |
| 7 | on the pack: `$W volt` at rest and with torque on, with and without the Pi | record it (#372, #87) |

Steps 14 and 15 of that README arm the robot. Leave them for session 5: the policy in the default image is for the old
legs-only body and must not be armed on this one.

## 3. The first march: the new baseline

Hard board, carpet away, spotter ready. This gait has never run on this body: it is heavier and its weight sits higher.
The runs of 2026-11-16 are **not** the reference; this session makes the new one. **Do not use their settings:** in
simulation `--amp 1.3 --ankle-ff 2` drops this body outward in 34 of 34 cases. The settings above fell in 0 of 34
([record](design-v6/2026-12-30-track-gait-v9.md)). `track_host.py` warns that the amplitude is under 1.3: expected here.

- The fall to guard is **outward, over the stance foot**: Tom's hand goes on that side. Stop if the outward lean grows from
  step to step.
- The hip-roll zeros matter most: 2° of error is worth 0.2 of amplitude. If every right stance leans in by more than 6°,
  check that foot (play in the ankle roll, sole, zero) and leave the gait alone.
- Never walk forward with `--amp` under 0.75.

**The run cycle**, for every march and walk:

1. Tom places the robot mid-board, feet parallel, one hand near it, the other on the E-stop, and says go.
2. `$PY tools/vision/where.py --config $CFG --camd-dir $CAMD --plan-dx-mm <0, or steps × stride> --min-margin 300` exits 0.
3. `$W 'rail on'`; `$W home --wait 'home readback' --timeout 20`; `$W torque`.
4. The `track_host.py` line without `--live`: the pre-check says PASS. Then with `--live`.
5. It stops by itself at a lean of 14° toward the swing foot or 6° outward. Anything odd: E-stop.
6. `$W home --wait 'home readback' --timeout 20`; `$W 'rail off'`.
7. `$PY tools/vision/run_report.py <track log> --config $CFG --video-dir $CAMD --frec-dir ~/code/robot/hw_sessions`.
   Read it before the next run.

| step | line | go on if |
|---|---|---|
| 0 | `$TH $S --amp 0.65,0.65 $T6 --dir march --steps 2 --live --note "v9 march T6 k0.65"`, then `--steps 6`, then the same at `--amp 0.70,0.70` | no stop, no gate hold, leans within the simulator's |
| 1 | `$TH $G $T6 --dir march --steps 6 --live --note "v9 march T6"` | the same |
| 2 | `$TH $G $T4 --dir march --steps 6 --live --note "v9 march T4"`, twice | the same, and the two runs agree. **These are the baseline** |
| 3 | `$TH $G $T4 --dir fwd --steps 8 --stride-mm 20 --td-pause 0.3 --live --note "v9 fwd 20"` | the same |
| 4 | `$TH $G $FWD --td-pause 0.3 --live --note "v9 fwd 40"` | the same |

Record per joint: loads and roll swing in single support, left against right, and the learned trims. If a step fails, stop
and compare with the simulator before changing a setting.

## 4. The 115 ms stall

**Why the test still holds on the new body.** The stall is in the firmware: plain `imu` reads the sensor 51 times, on the
loop that plays the track. `main` still does that, so `main` serves as the "old firmware". The gap in the loop does not
depend on the body.

**What changes.** The snap rates (55 % of left stances with the stall, about 0 % without) were measured on the old body and
are not predictions for this one. So the control is a fresh one, run on the same day, alternated with the test.

### 4a. On `main`: control against `--polls-in-ss`

Six runs, alternated C P C P C P, no `--td-pause`:

- C: `$TH $G $FWD --live --note "v9 stall C"`
- P: `$TH $G $FWD --polls-in-ss --live --note "v9 stall P"`. The stall now falls in single support: watch the raise.

Read them with `tip_causes.py --day <YYYYMMDD> --from <HHMM> --to <HHMM> extract`, the same with `table`, then
`stall_split.py robot <CSV>`, all in `experiments/roll-balance/`. Gaps:
`$PY ~/code/robot-s360/tools/flight_reader.py gaps <session>.frec --over 80`.

| result | then |
|---|---|
| C has gaps of about 115 ms after touchdowns and snaps; P has none in double support and does not snap | as expected. Go to 4b |
| C has the gaps but does not snap | the stall is real but harmless on this body. Go to 4b, judged by the gaps alone |
| P snaps as often as C | **stop.** The stall is not the cause here. Re-read the records before any flash |
| C has no gaps | **stop.** The explanation of the stall is wrong |

A snap is a roll of 2.5° or more, a line drawn on the old body: compare the degrees too. Until 4b passes, all other walks
use `--td-pause 0.3`.

### 4b. PR #355

1. Flash `~/code/robot-s355/build/firmware-powerlite`.
2. Benched: `imu` ends with `sample <n> ms old`; `imu time` prints a read time, and is refused while a track plays.
3. C's line twice, note `"v9 #355"`. Pass: no gap over 80 ms anywhere, and no more snaps than P had.
4. Record the median loop period. It is the reference for 4c.

Pass: #355 can land, and `--td-pause` is no longer needed for the stall. Fail: flash `main` again and stop here.

### 4c. PR #360

1. Flash `~/code/robot-s360/build/firmware-powerlite`.
2. The bench check in the PR's record, `docs/design-v6/2026-11-29-posetick-task.md` on its branch, steps 1 to 4. Its
   absolute times are for 12 servos. With 17 the recorder's read is longer: judge the period against 4b's.
3. Its step 5, the walk, with C's line. Pass: `gaps --fail-over 50` exits 0, the median period is within 2 ms of 4b's, and
   `stat` shows `sent under the lock 0`.

Pass: #360 can land, and #362 is done. Fail: go back to #355's image.

## 5. The first get-up

**Ask Tom before the flash** (#370). The image is profile `v6arkneel`: the hips fold over bent knees first, which overloads
them far less in simulation than the older motion. [Its record](design-v6/2026-12-31-kneel-getup-firmware.md); how the
firmware plays a get-up, and its guard: [the older motion's record](design-v6/2026-12-29-getup-firmware.md). It has only run
in simulation, 8 of 8 from the front and from the back.

**Known weak spot: extra weight, from the back.** With 1 kg extra on the torso the guard stopped 7 of its 10 simulated
get-ups from the back that would have stood, all in the roll off the back, about 7 s in. The simulated robot weighs 2.50 kg.

**Before arming, all of these:**

- Session 1 is complete: the lean test above all (a wrong IMU mount makes both the start check and the guard wrong), and
  the shoulders turn through −20° … +270° without passing the encoder's end.
- `sread` time (session 2) + `nettime` (tether, on this image) + 2 ms is under 18 ms. A tick over 40 ms drops torque.
- The pack is full, 12.0 V or more at rest. Not the bench supply: on its leads the servos would probably sag to the pack
  guard's 9.9 V, and the guard then cuts torque. In simulation this get-up peaks at 8 to 10 A on the lower current model and
  14 to 16 A on the upper ([record](design-v6/2027-01-01-kneel-getup-current.md)). The protection board is not proven at
  12 A: if it trips, the robot goes dead and limp. That is likeliest from the back, another reason to start face down.
- The robot is weighed, with everything on it that it will get up with. Well over 2.50 kg: expect the weak spot above in
  step 7.
- 0.5 m clear on each side: the robot moves about 0.4 m sideways getting up from its back. The camera is beyond its head
  ([where](../tools/vision/README.md#each-attempt)).

| step | do | pass |
|---|---|---|
| 1 | `make firmware POLICY=v6arkneel POWER_LITE=1` in `~/code/robot-session`; flash `build/firmware-v6arkneel-powerlite` | `stat` names `robot_getup_x10k_kneel_z_s1_s128r24an3`; `shape` says 10 Hz |
| 2 | tether `fall autohome off`; `estop.py --button` open; `rec`; `tools/flight_session.sh status` | the recorder is on and the collector runs: step 6 reads their record |
| 3 | robot upright on the stand: tether `run` | `GET-UP refused`, no torque. Else stop |
| 4 | robot face down, legs straight, both arms straight and pointing at the ceiling (shoulders +90°, elbows 0°), hands off, USB lead slack: Tom says go, tether `run` | it stands after about 38 s |
| 5 | Tom holds the torso, tether `bench`, then `home` | — |
| 6 | `tools/flight_session.sh rotate`, then `$PY tools/getup_flight.py` (the latest get-up on record: check the file and time it prints; [what it reads](flight-recorder.md#after-a-get-up)); `stat`; `tools/vision/getup_score.py` | it ends with `CLEAN` (exit 0): it stood, it ended by `bench` and nothing else, no late ticks, worst under 20 ms, the torso at most 27° from the recording (the most in simulation; the guard trips at 45° for 1 s), 4 joints never 13° off for 1 s. `NOT CLEAN` lists what to settle first |
| 7 | only after a clean step 6: the same from the back, legs straight, arms straight along the body | about 48 s; in simulation the angle passes 40° for a moment in the roll, 6 s in, and reached 46° |

- **Start face down:** in simulation it stays much closer to the recording than from the back.
- **Watch it, do not trust the guard.** Its limits come from simulation alone. With all torque lost 5 s in, face down, it
  stopped after another 6 s; one to three dead joints it may not see. E-stop if a limb stops following.
- **If the guard stops step 7 in the roll** (about 7 s in, the robot still on the floor), that is the weak spot. Do not just
  repeat it. Compare the flight record with the recording. The first thing to try is a hold of 1.5 s instead of 1 s
  ([why](design-v6/2026-12-31-kneel-getup-firmware.md#the-guard)): a firmware change, a new build, and Tom's go.
- **The fallback is `v6ar`**, the older motion (`robot_getup_x4k_s128r24an3`): step 1 with `POLICY=v6ar`, and ask Tom again.
  Use it if the kneeling part itself fails on the real floor. It does not help against a stop in the roll: with 1 kg
  extra the guard stopped 9 of its 9. Its times are about 40 s from the front and 49 s from the back.
- Use the tethered `run`, with no other sender. `link/arm_script.py` stops a robot that is lying down.
- Once it stands it keeps balancing until `bench`. The arms end hanging; `home` folds them.
- If the protection board stayed on, #371's 12 A check is done.

## Later, not in these sessions

| what | first needs |
|---|---|
| the plant's measurements (#82, #259): one-foot holds, frozen trim, `--id-wiggle`, 15-minute run | session 4. The predicted numbers on the issues are for the old body and the broken yoke: compute them again on v9 |
| no walking needed, any time: weights, sole friction, `reg <id> 13`, `19`, `34`–`36` (#82) | session 1 |
| faster steps and position hold (#363, PR #325) | session 4, and a v9 simulator margin per step time |
| the console through `bipedd`, telemetry and stops only (#87, robo-control #12) | session 2, and Tom. No arming while the image carries the old legs policy |
| the header UART (#395) | session 1's flash, and Tom for the pin check |
| leg odometry on board (#88) | session 4; **ask Tom** (its own image) |
| a walking policy (#137, #417, #263, #266) | the first march and the first get-up. The firmware plays the v9 walk (profile `v6arwalk`); its [bench checks](design-v6/2026-12-30-walk-firmware.md) come first |

## At the end of any session

`home`, `rail off`, `bench`. E-stop to STOP, then the main switch off, then the pack's XT60 out, then the balance plug.
`tools/flight_session.sh stop`. Keep the bridge log, the flight record and `cal show` together. Write one dated record in
`docs/design-v6/`, and update the issue.
