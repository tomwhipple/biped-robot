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

Three rules, until the robot stands:

- gravity's direction in the torso is more than **45°** from the recording's for **1 s** without a break;
- the robot does not stand within **2 s** of the last frame;
- **4 or more joints** at once are more than **30°** from their goals for **1 s** without a break
  ([below](#the-joint-rule-2026-12-30)).

The first two were checked on recorded simulated get-ups: 22 conditions, both starts, 8 seeds each, on the Python referee
(`experiments/policy/getup-guard/collect.py`, then `analyse.py`).

| get-ups | rule tripped |
|---|---|
| stood: nominal, both servo chains, pushes, sole friction 0.30 and 0.45, joint friction, a dead left shoulder, one knee dying late | none |
| never stood: torque released, dead elbows, knee or hip, 1 kg on the torso, pushes of 30 and 45 | all |
| stood, then fell | the fall guard's job, which is back by then |

**Margin.** The successful get-up farthest from the recording reached 54° and spent 0.24 s past 45°, a quarter of the
limit. That was from the back; from the front the worst was 25°.

**Limits of these two rules.**

- They see only the torso's attitude. A robot lying limp in the pose the recording also lies in is not stopped until
  the recording moves on: with torque lost 5 s in on the front, that was 37 s into the get-up. The joint rule is for
  this.
- One condition stood and would have been stopped, 8 of 8: from the back with the phase of a start on the front. The
  firmware chooses the start itself, so it cannot reach this.

### The joint rule (2026-12-30)

**What it uses.** The recording moves the goals on; the joints of a limp robot stay where they are. The rule compares
each policy joint's position, read this tick, with the goal written on the tick before. Both are in memory already, so
it adds no bus traffic. The tick's one bus read brings position, speed, load, supply voltage, temperature, fault bits
and current from every servo. The torque-enable state is not in it and would cost a longer read or a second one, in a
tick already estimated at 15.6 ms of 20.

**Numbers.** The same method with more conditions: 44, both starts, 8 seeds, 704 get-ups, of which 337 stood
(`collect.py`, then `joints.py`). The new conditions are supply sag, more stiction, softer and weaker servos,
calibration offsets, mixtures of these, and torque lost at eleven different times. The *level* is the angle that would
just have tripped the rule: the largest error that 4 joints kept for 1 s. The limit is 30°.

| get-ups that stood | highest level | stopped |
|---|---|---|
| nominal, pushes, sole friction 0.30 and 0.45, joint friction 0.05 and 0.5 N·m | 3.3° | 0 |
| a dead left shoulder; one knee dying late | 2.9° | 0 |
| calibration offsets up to 2° and up to 4° | 3.1° | 0 |
| supply sag 0.11 Ω / 0.23 Ω / 0.44 Ω | 4.2° / 6.8° / 10.8° | 0 |
| measured servo chain / factory servo chain | 5.2° / 10.1° | 0 |
| joint friction 0.8 N·m | 9.4° | 0 |
| servo stiffness × 0.6 / × 0.4 | 6.3° / 9.6° | 0 |
| together: factory chain, sag 0.23 Ω, stiffness × 0.5, friction 0.6 N·m, offsets up to 4° | 12.8° | 0 |
| servos with 70 % of their torque | 25.1° | 0 |

| get-ups that failed | joint rule | attitude rules |
|---|---|---|
| all torque lost at 1, 3, 5 or 8 s, on the back | after 1.5 to 3.3 s | after 1.9 to 9.0 s |
| all torque lost at 1, 3, 5 or 8 s, on the front | after 3.9 to 7.0 s | after 4.3 to 31.8 s |
| all torque lost at 12 to 40 s, before standing | after 1.4 to 9.5 s | after 1.3 to 31.0 s |
| all leg servos dead from 5 s, back / front | 7.8 s / 12.3 s into the get-up | 7.9 s / 38.7 s |
| one or two dead joints, 1 kg on the torso, hard pushes | not stopped | stopped, except a few that stood and then fell |

With all torque lost, the first of the rules acts after 4.3 s in the median and 9.5 s at worst.

**Margin.** The limit is 3 times the factory chain's level and 2.3 times the worst mixture's. Weak servos come
closest: at 70 % torque it is 1.2 times, 5° to spare. In none of the 337 were 4 joints past 30° even for one tick (the
closest was 26.4°). A limit of 20° would catch a limp robot 0.4 s sooner in the median (5.8 s at most), but it would
have stopped 3 of the 12 weak-servo get-ups that stood. A late stop leaves a limp robot lying a few seconds longer, and a wrong stop drops one
that is rising, so the higher limit is the better one.

A wrong calibration does not make this error larger by itself: goal and reading carry the same offset. It does make
the get-up fail more often from the front: with offsets up to 2° it stood 5/8, up to 4° 4/8.

**Several joints, not one.** Single joints go far off in get-ups that stand: 20° in the nominal one from the front, 37°
with stiction, 279° for the dead shoulder. With two joints, a limit clear of all of these would be near 70°.

**Missing replies.** A joint that does not answer is judged on its last reading for 200 ms, then counts as off its
goal. A dropped reply so decides nothing, but four servos silent for 1.2 s end the get-up. It fails toward stopping
because silent servos have lost their supply or their bus, and then nothing says that the robot follows its goals.

**Through the firmware** (`test_sil_getup.py`; the servos lose their torque and the firmware is not told): with the
rule in, all four variants in the table above still stand 8/8 and 8/8. Torque lost at 5 s is stopped at 6.6 s on the
back and at 9.1 s on the front. In the full-range row the joint rule now stops the get-up, within 5 s; the wrong side
is still stopped by attitude.

**What it does not see.** One, two or three dead joints, nor both arms dead on the back, because the elbows' goals
hardly move there. Those are left to the attitude rules, and so is a get-up that follows its goals and tips over.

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
  them. For the joint rule, take from the flight record the fourth-largest |goal − position| of each tick, and
  the largest value it keeps for 1 s: a clean get-up should stay under about 13°, the worst mixture above. At 20° or
  more, find out why before going on.
- With torque off, see what the servos report as load. If it is zero on a limp servo and never on several joints at
  once in a get-up, it would show lost torque sooner than the angles do. The simulator has no such register, so this
  could not be tried.
