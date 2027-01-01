# Bench script: the robot on torso v9, first session (2026-12-29)

*#454. The order of work for the first bench session after the rebuild. It has not been run.
The general procedures are in [bringup.md](../bringup.md) and [servo-map.md §3](../servo-map.md#3-calibration-zero-direction-envelope);
this page gives the order and what is different on torso v9.*

**What changed on the body.** The hip-yaw servos are turned half round their axes. The General Driver, with the IMU
on it, is turned half round in its plane. The shoulders sit 50.6 mm higher, and the arms are fitted. So every stored
zero and the stored IMU mount are out of date.

**Do not arm (`run`) in this session.** The policy in the default image was trained for the legs-only body, and the
firmware cannot run the v9 walking policies yet (`make deploy` refuses them). The v9 get-up has an image
([profile `v6arkneel`](2026-12-31-kneel-getup-firmware.md); `v6ar` is the fallback), but it needs this session's
calibration first. It is flashed in [session 5](../session-plan.md#5-the-first-get-up), not here.

## Predicted values

None of these has been measured on the rebuilt robot. The bench decides.

| what | predicted | from |
|---|---|---|
| IMU mount (w x y z) | `0.4940 -0.4945 -0.4686 0.5402` | the earlier torso's measured mount, `0.5402 0.4686 -0.4945 -0.4940`, turned half round about the chip's z axis |
| the same, nominal | `0.5 -0.5 -0.5 0.5` | the CAD |
| upright, with the old mount still stored | about 172° of tilt | the same turn |
| hip-yaw reading at the stand, before `middle` | about 105 (`L`, ID 9) and 136 (`R`, ID 10) if the horn stayed on the carrier; near 2048 if it was re-centred | the old zeros 2153 and 2184, less 2048 |
| hip-yaw `dir` | +1 on both, unchanged | the CAD: the output axis still points the same way |
| shoulder zeros after re-indexing | about 3470 (`R`, ID 14) and 626 (`L`, ID 16) | tick 2048 at plant +125° |
| neck servo | ID 13, +1 | the ID map; never probed |

## Before power

1. Robot on the stand, feet free, pack out, someone at the E-stop.
2. Have the old calibration at hand: [servo-map.md §3.2](../servo-map.md#32-direction-signs).
3. **The power board is checked before any servo is on it:** the J4–J8 meter check and the pack bring-up, session 0 of
   [the session plan](../session-plan.md). Step 4 puts the pack in.
4. **After every boot in this session, type `fall autohome off` on the tether before anything else**; `fall` must then
   say `autohome OFF`. The switch is lost at a reboot, and opening the serial port reboots the board. Without it the robot
   moves by itself: with the old IMU mount it reads as fallen while it stands upright, and once step 3 corrects the mount,
   one second held upright and still counts as picked up. The firmware then powers the servos and homes the legs on the old
   zeros, with your hands on them.

## The steps

**1. Save what is stored.** Log the terminal to a file for the whole session. Run `cal show`, `imu`, `imu gscale` and
`stat`, and keep the output: `cal zero` and `imu mount` overwrite it.

**2. Flash** `main` built with `make firmware POWER_LITE=1` (`build/firmware-powerlite`), as in
[bringup.md §1](../bringup.md#1-flash-and-first-power); the default image has no `rail` command and never powers the servos.
Then `fall autohome off`, `imu reinit` and `imu scan`.
`cal show` must list the same leg zeros as before. The boot log says `cal: migrated v3 -> v4 (arms not fitted ...)` if
the old image was a v3 build. A joint that the boot log, `cal show` or `stat` names as crossing the encoder's 0/4095 seam
has a zero that step 4 must replace; until then `home` and `run` refuse.

**3. IMU, torque off.**

1. `release`. Then `fall`: it must say `autohome OFF`. If it does not, stop and type `fall autohome off`.
2. `imu mount 0.4940 -0.4945 -0.4686 0.5402`.
3. Hold the robot upright: `imu` must show `up` near `0 0 1`. Then `fall clear`: the old mount had latched a fall, and
   `move` is refused until it is cleared.
4. Lean it forward about 20° by hand: `projgrav.x` must be **negative** and `up.x` **positive**. Lean it to its left:
   `up.y` must be **positive**. Upright alone proves nothing: the same mount turned 180° about the vertical also reads
   level.
5. If a sign is wrong, stop and find the chip's axes with `imu raw` ([bringup.md §3](../bringup.md#imu-in-the-standing-pose)).
6. Hold the robot still in the standing pose: `imu bias`. Repeat it if `spread` is flagged.

**4. Leg zeros, torque off.** Check once more that `fall` says `autohome OFF`. Power the servos: pack in, `rail on`, then `scan`. It must find the 12 leg servos and the arms' 14–17.

1. Take the arms out of it: `cal fit 14 0`, `cal fit 15 0`, `cal fit 16 0`, `cal fit 17 0`. An old shoulder row would
   send the arm to the wrong place, and `home` does not check the arms.
2. Hold the robot at the stand. Read each leg servo with `pos <id>` and write the ticks down. The two hip-yaw readings
   show how their horns were refitted.
3. `middle <id>` on each leg servo: 9, 51, 2, 3, 4, 12 (left), 10, 52, 6, 7, 8, 11 (right).
4. Still at the stand: `cal zero`, then `cal show`. `cal zero` also fits every servo that answers, so if the neck
   answered, `cal fit 13 0` until step 10. Every leg zero must be near 2048. A refusal "across the encoder's
   0/4095 seam" means that servo's `middle` did not take.
5. `cal save`.

The hip-roll zeros were set by camera on the earlier body, so that the legs stand parallel under load. That has to be
done again once the robot stands.

**5. Signs, one joint at a time.** The feet are free. For each leg servo:

1. `pos <id>`, then `torque <id>`. Turning torque on must not move the joint.
2. `move <id> <zero + 114 × dir> 0 200`. That is +10° in the plant's frame, slowly. For the **right** hip roll use
   `<zero − 114 × dir>` and expect the opposite of the table: its +10° brings the leg inward, and the legs touch at about 9°.
3. Compare with the table. Then move back to the zero and `release <id>`.

| joint | `dir` | +10° moves the toe |
|---|---|---|
| hip yaw | +1 | toward the robot's left |
| hip roll | −1 | toward the robot's left |
| hip pitch | +1 | backward |
| knee | −1 | forward and up (past straight); the envelope stops it at +5° |
| ankle | +1 | down |
| ankle roll | +1 | nowhere: the sole's left edge rises, on both feet |

If a hip yaw goes the other way, the prediction was wrong: `cal dir <joint> -1`, `cal save`, and record it in #454
before anything else, because the simulator has the same axis.

**6. `home`.** It refuses if a leg's range crosses the seam or the leg reads too far from home, and names the joint: go
back to step 4 for that joint. Do not use `home force` here. It must end with `all N joints at their zeros -- torque RELEASED`.

**7. Shoulders.** For each side, torque off:

1. Swing the arm to about plant +125°: straight back, then 35° further up. `middle 14` (or 16).
2. Hang the arm plumb and read `pos 14` (or 16): that tick is the zero. Expect about 3470 (`R`) or 626 (`L`).
3. `cal set 14 <tick> -1`, `cal set 16 <tick> 1`.
4. Turn each arm by hand through −20° … +270° and watch the leads. The tick must not pass 0 or 4095.

**8. Elbows.** At the fold stop, `pos 15` and `pos 17` must read near 2048. Then `cal set 15 3186 1`,
`cal set 17 910 -1`, and `cal save`.

**9. `home` with the arms.** Keep the arms' path clear. The shoulders go to −15° and the elbows to the fold. The −15° is
itself an estimate: note whether the folded arm clears the leg.

**10. Neck.** `ping 13`. If it answers: torque off, head facing forward, `middle 13`, `cal zero 13`, `cal save`. Check its
sign as in step 5: positive turns the head to the robot's left.

## If there is time

- **Encoder noise:** `pos` about 20 times on a joint at rest with torque on; note the spread in ticks.
- **Weight and balance:** the whole robot on a scale, then the point along its length where it balances. The
  simulator's torso mass and centre of mass are from the CAD; its whole robot weighs 2.50 kg. The weight is needed
  before the first get-up: with 1 kg extra on the torso the guard of `v6arkneel` stopped 7 of its 10 simulated get-ups
  from the back that would have stood.
- **Foot-off sag** on both sides. The left value was measured on a yoke that has been replaced.
- **`experiments/roll-balance/track_host.py`'s trims** were tuned on the earlier body. Do not reuse them.

## Write down

The new zeros and signs go into [servo-map.md §3.2](../servo-map.md#32-direction-signs), the IMU mount into
[firmware-design.md](../firmware-design.md), and how the yaw horns were refitted into #454.
