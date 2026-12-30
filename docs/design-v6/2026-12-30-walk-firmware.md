# The v9 walk in the firmware (2026-12-30)

*#454. The run is `cf7_r7_labc_s128r24d1` (the R7 candidate on controller `analytic7`), profile `v6arwalk`.
Simulation only: nothing here has run on the robot, and no image was flashed.*

**Result.** The firmware now plays the walking reference the policy was trained around. With its own servo goals
driving the plant, it did not fall in 160 episodes of ten referee scenarios, and it walks, turns and stops like the
Python policy. How it works:
[firmware-design.md §5.10](../firmware-design.md#510-a-walk-around-the-walking-reference). The controller itself
was ported on 2026-12-24 ([record](2026-12-24-walk-ref-firmware.md)).

## What was wrong

The policy's action is a small correction (0.05 rad on hip pitch, knee and ankle, 0.15 rad on the other joints) on
a walking controller. The firmware ran no controller, so it would have applied each action over the joint's whole
range. The SIL column hid that: its harness turned the firmware's angles back into an action, and the Python env
added the reference.

The wiring turned up four more differences between the firmware and the training env:

- **The clock was one tick early.** The firmware advances its gait clock and then observes. The env observes,
  computes the reference, and then advances. A walk build uses the value from before the advance for both.
- **Two boot settings were not the run's.** The firmware boots with the clock running at a stand and the command
  shaper at 10 Hz. The run was trained with the clock coasting to rest at π/2 and 8 Hz. A walk build boots with
  the run's values; `robot_prep.py` sets the same ones.
- **The candidate names the wrong controller.** `robot_v9_walk_r7_labc_s128r24d1` has `walk_ref: analytic3` in its
  config. The version to deploy is `cf7_r7_labc_s128r24d1`: the same `params.pkl`, on `analytic7`. Deploy
  refuses the first and takes the second.
- **"The up vector as observed" is not enough.** The controller wants `up` with the heading removed. The robot's
  is; the env's observation turns with the heading. So the SIL removes the heading before it feeds the firmware.

## Through the firmware's own goals

The referee's scenarios, plant, seeds and verdict (`sim/sil/test_sil_walk.py`, 8 seeds a cell). *Plain* is the
referee's default servo model, *measured* the servo delay and lag measured on the robot. Each cell gives firmware /
Python.

| scenario | what is given | plain | measured |
|---|---|---|---|
| stand 10 s | passed | 8/8 / 8/8 | 8/8 / 8/8 |
| | drift, cm | 1.6 / 1.5 | 1.6 / 1.6 |
| line 1 m, then stop | passed (limit 8.0 s) | 2/8 / 2/8 | 1/8 / 1/8 |
| | time to 1 m, s | 8.3 / 8.1 | 8.5 / 8.3 |
| | travel after the stop command, cm | 4.6 / 3.6 | 5.5 / 5.3 |
| turn 180° | passed | 0/8 / 0/8 | 0/8 / 0/8 |
| | turned, degrees | 109 / 111 | 109 / 115 |
| square and return | passed | 8/8 / 8/8 | 8/8 / 8/8 |
| lab route, 5.3 m | passed | 8/8 / 8/8 | 8/8 / 8/8 |
| lab wander, with walls | passed | 8/8 / 7/8 | 8/8 / 7/8 |
| sidestep 0.5 m, left | passed (limit 6 s) | 0/8 / 1/8 | 0/8 / 2/8 |
| backward 1 m, reversal, speed ladder | passed | 0/8 / 0/8 each | 0/8 / 0/8 each |
| all ten | falls | 0/80 / 2/80 | 0/80 / 2/80 |

- **The failures are speed limits, not falls.** The controller caps the walk at 0.15 m/s forward and 0.5 rad/s, and
  these scenarios ask for more in a fixed time. The Python column fails them too.
- **The firmware is about 0.2 s behind** in the timed scenarios. That is the start hold (below): the referee sends
  its command at 1.0 s and the firmware lets it through at 1.2 s. With the hold off (plain
  servos), the line takes 8.1 s, 3/8 pass, and the turn reaches 123°. The sidestep then passes 2/8 on the plain and
  3/8 on the measured servos.
- **8 seeds do not separate 8/8 from 7/8.** Read the lab row as "the same", not as "better".
- **The walls.** The robot's arms touched something in 5 of the 8 lab wanders on each servo model, and the
  controller backed off and turned away.
- **As the robot runs it** (takeover ramp on; also with the heading hold on and the measured servos): stand 8/8,
  no fall in 48 episodes. The line takes 9.3 to 9.7 s, because the ramp delays the start by another second.
- **Without the reference** (what an old image would do): 24 of 24 fall, all within 1 s.

No guard stopped a run. While standing, the goals came at most 4.8° from the flail guard's stand pose; its limit
is 15°. One lab wander on the measured servos used the flail guard's walking recovery once and went on.

**Tick by tick.** Over a 14 s stand, walk, turn and stop, every goal the firmware wrote is within one encoder tick
(0.088°) of the one the env works out for itself. On identical inputs the reference agrees to 7.7e-6 rad. In that
closed loop it differs by up to 3.2e-4 rad (a fifth of a tick), because the env's own reference reads the torso
attitude one physics substep later than the observation.

## Decisions

- **The flail guard's stand pose is the reference's own stand**, not the home pose. The trained stand is the
  reference's stand plus the correction. The guard judges the pose only once the reference has finished its last
  step after a stop, about 0.9 s.
- **Start hold.** After the 1 s takeover ramp the command stays 0 for 1.2 s, as the controller's record asks.
- **What each input does during the ramp.** The shoulders and the stand calibration are ignored: the goals are
  still moving to the stand. The wall reaction therefore arms 4 s after the ramp.
- **Limp or a new arm** starts everything afresh: reference, hold, policy history and ramp.
- **The heading hold lets go during a wall reaction**, which turns the robot on purpose.
- **No range sensor is fitted**, so the reading is always "nothing near" and the controller is `analytic7`
  exactly. A run configured for `analytic9` expects a sensor and is refused.

## The image

`make firmware POLICY=v6arwalk` links: 1,172,768 bytes, 63 % of the app partition free. That is 9 KB more than the
deployed image. The controller takes 104 bytes of state.

The `deployed` and `v6ar` images were built before and after this change. They differ only in the build stamp and
the hashes. The generated headers of every other profile are unchanged.

**Tick time is not measured.** The controller's record estimates 0.1 ms per tick on the ESP32. The 12-joint image
used 13.2 ms of the 20 at worst, and this one reads 17 servos.

## Before the robot may be armed on it

`walkref` on the USB console shows the inputs and the state, `walkref time` the tick time.

1. The torso v9 bring-up ([script](2026-12-29-v9-bench-bringup.md)): zeros, signs, IMU mount. The reference
   balances with the IMU, so a wrong mount pushes the wrong way.
2. `walkref time` and `stat`: the tick's worst case with 17 servos stays under 20 ms.
3. `walkref`: the stand pose it prints matches the plant's, joint by joint, left and right.
4. The clock comes to rest at π/2 at a stand (`standclock`), and `shape` reads 8 Hz.
5. About ten 3 s stands, the robot re-placed between them: the spread of the stand calibration (`rock`). It takes
   any left-right offset in the servo zeros into the stance.
6. Shoulder noise, standing and walking on the spot: well under 0.0061 rad (4 encoder ticks). More than that starts
   a wall reaction with no wall.
7. `walkref zero on`: stand, then 0.05 and 0.12 m/s on the reference alone, with somebody to catch it.
8. Then the policy, at 0.12 m/s first.

## Not done

- `ctrl_task` itself has no host test. Its rules are in `walkref::Player`, which is tested, and the SIL library
  repeats the order of the calls. The limp and E-stop paths in `ctrl_task` were read, not run.
- `walkref/params.h` is still tracked. AGENTS.md says it moves to `build/` once the control loop uses it.
