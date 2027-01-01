# The longer reach with a forward range sensor (2027-01-01)

*#263, #417, #137. Follows [controller v10](2026-12-31-walk-v10-reach.md) and sections 28–30 of
[the walking controller's record](2026-12-22-walk-ref-analytic.md). CPU simulation only, no training; nothing here has run
on the robot, and the robot has no such sensor. Students: the candidate `robot_v9_walk_r7_labc_s128r24d1` and seed 87's
`robot_v9_walk_r7_labc_s3_s128r24d2`, both as trained.*

**Verdict: the bar is missed. 17 of 18 probes hold (16 needed), but the candidate falls 34 times in 640 room episodes at
best (28 allowed).** v10r alone falls 61 times.

- **v9's range reaction, added to v10r as it was, is not enough:** 47 of 640. It fires at 0.25 m with the ray 15° down.
- **The ray's angle matters more than the trigger distance.** At 15° the ray passes over everything up to 0.30 m high once
  it is closer than 0.52 m, so the room's two boxes and its low furniture are never seen at 0.25 m. With the ray 30° down
  and the trigger at 0.35 m, the falls while wandering go back to what today's controller has: 30 of 512, against 41 on
  `analytic7` and 157 on v10r.
- **What is left is cables.** 88 of that setting's 137 falls start with a foot on a 7 mm cable, which a sensor at chest
  height does not see. v10r falls more often there than `analytic7`, with or without the sensor.
- **Is the sensor worth fitting?** For the longer reach, yes: without it v10r is not usable in the room, and with it the
  total is no longer measurably above `analytic7`'s (+16 ± 27 of 1024). It is not sufficient for the bar. It also halves the
  wandering falls of today's controller (41 to 20 of 512), at either angle. If it is fitted, it should be able to look 30°
  down.

The candidate stays on `analytic7`. The combined controller is `analytic11`, opt-in.

## What was built

`analytic11` is v10r's gait and reach with v9's range reaction: a reading under 0.25 m while walking forward starts a
0.3 s back-off and a 1.5 s turn. It adds no new term. With the range at 2.0 m (no sensor, or nothing in reach) its output is
v10r's bit for bit, on random states and over a 20 s walk (`tests/test_walk_ref_v11.py`). `analytic` to `analytic10`
and v10r are unchanged.

`sim/walk_room_falls.py` runs the referee's own scenarios and logs what each fall had touched. It repeats the counts of
the v10 record exactly (v10r 36 and 24, `analytic7` 12 and 16).

## The bar

32 robots per probe, servos as measured, 18 probes:

| | held | falls of 576 |
|---|---|---|
| candidate, `analytic11` | **17** | 0 |
| candidate, `analytic11`, ray 30° down, trigger 0.35 m | **17** | 0 |
| seed 87, `analytic11` | 14 | 2 |

Every episode is identical to v10r's: nothing comes near the sensor on the open floor, and the sensor never fires there
(also none in 1024 episodes of `push_gauntlet` and `line_1m`).

Falls in the room on the card's episodes (0–127), measured servos, 128 each:

| | wander | cables | route | push + line | sum |
|---|---|---|---|---|---|
| candidate, `analytic7` | 12 | 16 | 0 * | 0 * | **28** |
| candidate, `analytic9` (the sensor's effect alone) | 6 | 17 | 0 * | not run | 23 |
| candidate, v10r | 36 | 24 | 1 * | 0 * | **61** |
| candidate, `analytic11` | 21 | 25 | 1 | 0 | **47** |
| candidate, `analytic11`, trigger 0.35 m | 16 | 22 | not run | not run | 38 |
| candidate, `analytic11`, ray 30°, trigger 0.35 m | 7 | 26 | 1 | 0 | **34** |
| seed 87, `analytic7` | 12 | 21 | not run | not run | 33 |
| seed 87, `analytic9` | 7 | 22 | not run | not run | 29 |
| seed 87, v10r | 41 | 25 | not run | not run | 66 |
| seed 87, `analytic11` | 13 | 27 | 4 | 0 | 44 |
| seed 87, `analytic11`, trigger 0.35 m | 19 | 27 | not run | not run | 46 |
| seed 87, `analytic11`, ray 30°, trigger 0.35 m | 7 | 26 | 4 | 0 | 37 |

\* from the earlier records, not run again.

The candidate on the plain servos, wander + cables: `analytic7` 14 + 13, v10r 45 + 14, `analytic11` 24 + 16, with the
30° ray 10 + 16.

## The trigger distance and the ray's angle

0.25 m is too late for some falls. On `analytic11`, 10 falls in the card's wander began with an arm on a wall or
furniture; in 8 of them the reading was still above 0.25 m when the arm touched. So 0.35,
0.45 and 0.60 m were fixed as candidates before any was run, and v9's unused slow-down (trigger at 0.25 m, the forward speed
falling to zero from 0.60 m). The two 30° settings were added before those results were read, from the geometry: the clutter
falls were all legs on the two 0.30 m boxes.

Both students, fresh episodes 128–255, 256 per cell. The rule was the lowest sum:

| | wander | cables | sum of 512 | cables crossed, of 256 |
|---|---|---|---|---|
| 0.25 m | 37 | 39 | 76 | 204 |
| 0.35 m | 23 | 43 | 66 | 182 |
| 0.45 m | 13 | 54 | 67 | 149 |
| 0.60 m | 15 | 60 | 75 | 111 |
| slow-down from 0.60 m | 20 | 43 | 63 | 184 |
| **30° down, 0.35 m** | 16 | 44 | **60** | 187 |
| 30° down, 0.45 m | 10 | 55 | 65 | 157 |

A longer distance trades wander falls for cable falls, as it did on v9: the robot then reacts while it straddles a cable,
and refuses crossings that end near a wall.

**Confirmed on fresh episodes 256–383**, both students, 256 per cell. The choice among 60, 63, 65 and 66 above is within the
noise; this is not:

| | wander | cables | sum of 512 |
|---|---|---|---|
| `analytic7` | 17 | 38 | 55 |
| `analytic9` | 7 | 44 | 51 |
| v10r | 80 | 48 | 128 |
| `analytic11`, 0.35 m | 37 | 54 | 91 |
| **`analytic11`, 30° down, 0.35 m** | 16 | 50 | **66** |
| `analytic9`, 30° down, 0.35 m | 5 | 48 | 53 |

At today's reach (`analytic9`) the steeper ray changes nothing measurable: 53 against 51, net +2 ± 9.

Differences, episode by episode, card and confirmation together (both students, wander + cables, 1024 episodes; ± is the
95 % interval, p a sign test). The card's `analytic11` row has 512:

| | saved / lost | net falls | p |
|---|---|---|---|
| v10r against `analytic7` | 68 / 206 | +138 ± 31 | < 10⁻¹⁵ |
| `analytic9` against `analytic7` | 23 / 10 | −13 ± 11 | 0.035 |
| `analytic11` against v10r (512) | 52 / 12 | −40 ± 15 | < 10⁻⁶ |
| 30°, 0.35 m against v10r | 149 / 27 | −122 ± 25 | < 10⁻²⁰ |
| 30°, 0.35 m against 15°, 0.35 m | 70 / 27 | −43 ± 19 | < 10⁻⁴ |
| 30°, 0.35 m against `analytic7` | 88 / 104 | +16 ± 27 | 0.28 |
| … wander only (512) | 37 / 26 | −11 ± 16 | 0.21 |
| … cables only (512) | 51 / 78 | +27 ± 22 | 0.022 |

`analytic7` itself averages 28.5 on these two cards for the candidate, so the bar of 28 is a coin toss even for it. The
candidate's two counts at 30° (33 and 31 of 256) are both above it.

## What the falls are made of

The last thing touched in the 1.5 s before the robot tips, both students, card and confirmation together
(wander + cables, 1024 episodes; `analytic11` the card's 512 only):

| | arm on a wall | arm on furniture | leg on furniture or wall | leg on a box | cable | nothing | sum |
|---|---|---|---|---|---|---|---|
| `analytic7` | 13 | 15 | 6 | 13 | 69 | 0 | 116 |
| `analytic9` | 3 | 10 | 5 | 13 | 72 | 0 | 103 |
| v10r | 66 | 42 | 25 | 38 | 76 | 7 | 254 |
| `analytic11` (of 512) | 10 | 8 | 9 | 15 | 37 | 7 | 86 |
| `analytic11`, 0.35 m | 4 | 15 | 20 | 34 | 85 | 17 | 175 |
| `analytic11`, 30°, 0.35 m | 8 | 12 | 11 | 3 | 88 | 10 | 132 |

- **The longer reach adds solid contacts, not cable trips:** 171 against 47, cables 76 against 69.
- **The sensor at 15° takes the walls and tall furniture, and leaves the boxes.** At 30° the boxes go too, 34 to 3.
- **Of the 31 contacts with walls and furniture left at 30°,** 23 came with no reading under 0.35 m in the second before,
  and 28 are 29° or more off the centre line. One narrow ray cannot see them; a sensor with a wide field might.
- **Cables:** 20 of the 88 had a reaction running shortly before, against 4 of 69 on `analytic7`. The other 68 are about
  `analytic7`'s number, so part of the extra cable falls is the reaction's own.
- **Ten of these falls, and the five in the route, touch nothing.** Six of the ten come in a reaction or just after one;
  three of the five in a turn on the spot. Not looked into.

## Doubts

- **The sensor is assumed:** one ray, VL53 class, 10 cm in front of the hip axis and 7 cm above it, 50 Hz, one tick late.
  A real VL53L8CX sees 45° in 8 × 8 zones, which should cover both angles and some of the sides. That was not simulated.
- **The model's sensor sits 6 cm in front of the housing.** A mount flush with it reads 6 cm more at the same place.
- **The room has two boxes, and they account for much of the gain from the angle.** Another room has other heights. The
  geometry behind it is general: with this mount an object of height h is lost below (0.435 m − h) / sin(tilt).
- **The cause is the last contact, not a proof of it.**
- **Only two students,** seeds 84 and 87. They agree in direction on every comparison above except 0.25 m against 0.35 m.

Not run: the probes on the plain servos (v10r holds 15 there, and the sensor does not fire on the open floor), the plain
servos for seed 87, sensor faults at the new angle, and the slow-down together with the 30° ray.

## Run it again

```sh
make plant-data policy
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1 WORKERS=8
C=robot_v9_walk_r7_labc_s128r24d1; S=robot_v9_walk_r7_labc_s3_s128r24d2
GRADE_WALK_REF=analytic11 COMPASS=only RUNS=$C,$S .venv/bin/python experiments/policy/shaper-train/grade.py 32 /tmp/bar.json
F=".venv/bin/python sim/walk_room_falls.py"; V=walk_ref_v6ar_v10r.npz; T=analytic11@rg_x=0.35+tilt_deg=30
$F run /tmp/card.jsonl --runs $C,$S --refs analytic7,analytic9,$V,analytic11,$T                       # all five scenarios
$F run /tmp/tune.jsonl --runs $C,$S --scen lab_wander,lab_cables --seeds 128:256 \
   --refs analytic11,analytic11@rg_x=0.35,analytic11@rg_x=0.45,analytic11@rg_x=0.60,analytic11@rg_slow=0.60,$T,analytic11@rg_x=0.45+tilt_deg=30
$F run /tmp/confirm.jsonl --runs $C,$S --scen lab_wander,lab_cables --seeds 256:384 \
   --refs analytic7,analytic9,$V,analytic11@rg_x=0.35,$T,analytic9@rg_x=0.35+tilt_deg=30
$F compare /tmp/card.jsonl /tmp/confirm.jsonl --base analytic7                   # falls by cause, saved / lost, sign test
.venv/bin/python sim/walk_ref_analytic.py record --v11                           # the controller file
.venv/bin/python -m pytest tests/test_walk_ref_v11.py
```

To train at the better setting: `record --v11 --set rg_x=0.35 --out <file>` for the controller, and
`--range-sensor --range-sensor-set tilt_deg=30`.
