# The v9 forward get-up in the firmware (2026-12-29)

*#454, #377. The run is `robot_getup_x4k_s128r24an3`, profile `v6ar`. Simulation only: nothing here has run on the
robot.*

**Result.** The firmware now plays the get-up as it was trained. With its own servo goals driving the plant, it stands
**8/8 from the back and 8/8 from the front**, the same as the Python referee. Until it stands it has its own guard,
which stopped none of the simulated get-ups that succeeded. How it works:
[firmware-design.md §5.9](../firmware-design.md#59-a-get-up-around-a-recorded-reference).

## What was wrong

The run's action is a correction of at most 0.15 rad on a recorded get-up. The firmware had no recording. It would
have applied each action over the joint's whole range, a different motion.

The SIL column still read 8/8. Its harness turned the firmware's angles back into an action, and the Python env then
added the recording. Three more things would have stopped it on the robot:

- the phase the policy reads (command channel 5) came from the link;
- the fall guard (45° from upright for 200 ms) trips on a robot lying down;
- the flail guard compares the pose with the walking stand, whose arms are folded. This get-up ends with them down.

One more turned up on the way. The robot's `up` vector has the heading removed. Past 90° of pitch that flips its
direction against the one the policy was trained on, and a get-up passes 90°. The student stood 8/8 and 8/8 in
simulation on the flipped vector too, but the firmware now feeds the trained one.

## Through the firmware's own goals

The referee's scenarios, plant, seeds and verdict (`sim/sil/test_sil_getup.py`, 8 seeds a cell unless noted). Nothing
in Python adds the recording or knows the phase.

| variant | back | front |
|---|---|---|
| as deployed | 8/8 | 8/8 |
| + takeover ramp, heading 2.0 rad | 8/8 | 8/8 |
| + takeover ramp, heading −2.5 rad, measured servo chain | 8/8 | 8/8 |
| + takeover ramp, factory servo chain | 8/8 | 8/8 |
| the action over the full range, no recording (the old image) | 0/3 | 0/3 |
| told it lies on its other side | 0/3 | 0/3 |

It counts as standing after about 48.7 s from the back and 39.6 s from the front. No guard tripped in the 64
get-ups that should stand. The get-up guard stopped all 12 of the others.

## The guard

Two rules, until the robot stands:

- gravity's direction in the torso is more than **45°** from the recording's for **1 s** without a break;
- the robot does not stand within **2 s** of the last frame.

They were checked on recorded simulated get-ups: 22 conditions, both starts, 8 seeds each, on the Python referee
(`experiments/policy/getup-guard/collect.py`, then `analyse.py`).

| get-ups | rule tripped |
|---|---|
| stood: nominal, both servo chains, pushes, sole friction 0.30 and 0.45, joint friction, a dead left shoulder, one knee dying late | none |
| never stood: torque released, dead elbows, knee or hip, 1 kg on the torso, pushes of 30 and 45 | all |
| stood, then fell | the fall guard's job, which is back by then |

**Margin.** The successful get-up farthest from the recording reached 54° and spent 0.24 s past 45°, a quarter of the
limit. That was from the back; from the front the worst was 25°.

**Limits of the rule.**

- It sees only the torso's attitude. A robot lying limp in the pose the recording also lies in is not stopped until
  the recording moves on: with torque lost early on the front, that was 37 s into the get-up.
- One condition stood and would have been stopped, 8 of 8: from the back with the phase of a start on the front. The
  firmware chooses the start itself, so it cannot reach this.

## The image

`make firmware POLICY=v6ar` links: 1,382,512 bytes, 56 % of the app partition free (about 200 KB more than with the
old test net, nearly all of it the recording). The other profiles' generated headers are byte-identical.

`make deploy` still refuses walking runs trained around a reference.

## Before the robot

- The torso v9 bench session ([script](2026-12-29-v9-bench-bringup.md)): the shoulders' zeros and the IMU mount. A
  wrong mount makes both the start check and the guard wrong.
- The time of a 17-servo tick is estimated at 15.6 ms of 20, not measured
  ([firmware-design.md §8](../firmware-design.md#8-open-questions)).
- The guard's limits come from simulation alone. The first recorded get-ups on the robot should be checked against
  them.
