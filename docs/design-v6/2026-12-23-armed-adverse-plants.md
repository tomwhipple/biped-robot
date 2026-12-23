# grade.py's adverse plants on the armed body (2026-12-23, #417)

*Question: plants B to E carry numbers measured on the 1.5 kg legs-only bench robot. Which of them still
mean the same on the 2.5 kg armed v9 body? CPU only; no new robot data; nothing was trained.*

**In short:**
- **No number of B to E is changed for the armed body. The repo's data give no basis for it.** They are
  widths, an edge position and stiffnesses of the legs and feet. The one quantity that could scale, the
  give at the left hip, was only ever measured at one load (0.82-0.85 N m; the armed body puts 1.2 there).
- **One thing did break, and is fixed for armed plants:** a run trained with the foot-off sag, as every v9
  walker is, kept its own sag under B, C and E, on top of the plant's play or spring. Now the plant's model
  replaces the run's. The legs-only path has the same stacking and is **unchanged**, so old grades compare.
- **On six v9 students neither the fix nor the open question changes the falls.** Outside the 0.4 m/s kick,
  which fells everyone on every plant, there are almost none to compare.

## What each plant is

| plant | terms | where the numbers come from | on the armed body |
|---|---|---|---|
| A | none | grade.py's fit; the run's own trained sag, drawn per seed, stays on | as before |
| B | `play_L_hip=6, play_R_hip=8, play_L_ankle=3, play_R_ankle=0` (deg) | robot: the 2026-11-11 stepper sweeps replayed (weight-transfer gate, Round 5). The hip widths' upper ends are not pinned (L 4-12, R 6-10 fit as well) | a free width inside a servo: carries over |
| C | B + `sole_in_L=8, sole_in_R=-12` (mm) | robot, indirectly: chosen so the simulated march tips at the pelvis shifts where the robot tipped on 11-12 | an edge position in the foot: carries over as geometry. It stands in for a mechanism the record does not know, so no scaling can be derived |
| D | `sag_L=6.4, sag_R=2.9` (deg) | robot: the 11-16 walks' roll beyond the encoders after foot-off. The model's 60 N m/rad, gain 0.5 and 30 % ankle share were set in replay; the share is an inference, not a measurement | the rest angle and springs carry over. The value is no longer "the sag in degrees": the armed body sags a little further |
| E | `L_hip=10.3, L_ankle=11.3` (N m/rad) | robot: the give over 15 sessions against the plant's gravity torque; the right side rigid because the replay wants it so. Fitted to the left yoke that broke on 11-16 | a stiffness: carries over, and the give grows with the load by itself |

None of the terms is an absolute mass or inertia. Those (`torso_kg`, `com_y_abs`, `pack`) have been refused on
armed plants since PR #427.

## What they amount to under each body's weight

`experiments/policy/shaper-train/support_statics.py`: one foot down, torso level, the CoM over the stance
ankle-roll axis. Legs = grade.py's legs plant (1.372 kg, the fit's lighter torso); armed = v9
`bimo_biped_v6ar_meas_sole.xml` (2.499 kg). The robot's own reading was 4.65° left and 2.31° right.

| | legs L | legs R | armed L | armed R |
|---|---|---|---|---|
| stance hip-roll torque, N m | 0.79 | 0.74 | 1.18 | 1.20 |
| give beyond the encoders: B | 4.5° | 4.0° | 4.5° | 4.0° |
| D | 4.0° | 2.2° | 4.4° | 2.6° |
| E | 4.5° | 0 | **6.7°** | 0 |
| roll stiffness left over gravity's, N m/rad: rigid / D / E | 28.0 / 17.4 / 5.3 | 28.0 / 17.4 / 28.0 | 23.1 / 12.5 / **0.4** | 23.1 / 12.5 / 23.1 |

- **B, D and E are three models of one reading on the left.** They agree at the bench robot's load and
  part on the armed body: B and D say the give stays, E says it grows with the torque.
- **On E the armed robot's left leg is at the edge of holding the body on stiffness alone**, and E's own
  confidence interval spans the edge: the ankle's low end (8.4 N m/rad) gives −1.3, its high end (28.7) more than +6.

**Which law is right is not in the records.** `experiments/gear-compliance/load_law.py` refits the
sessions with the hip's part constant and with it proportional to the torque. Bar, set first: the better law
in ≥ 95 % of session resamples, and the other one outside the 95 % interval of the growing share.

| stance | sessions | hip torque | rms: grows / constant | growing share (0 = constant, 1 = spring) | |
|---|---|---|---|---|---|
| L | 15 | 0.82-0.85 N m | 1.04° / 1.02° | −23.9 to 4.8 | not identified |
| R | 17 | 0.74-0.85 N m | 0.25° / 0.25° | −4.2 to 2.7 | not identified |

The gear record's "it behaves like a spring" rests on the ankle torque's spread, not the hip's; Round 5's
trim sweeps point the other way, to play. So D is not scaled by load. Doing so would also only repeat what E
already assumes: B and D against E bracket the question.

**Not corrected either:** E's stiffnesses were fitted with a 1.50 kg plant while the robot weighed up to 1.62 kg,
so they may be about 8 % low. The armed CAD body may be light in the same way, and the battery's part
varied between sessions. With +8 % the leftover stiffness is 0.9 instead of 0.4.

## What changed: one yield model at a time

walker_env's sag, play and series spring are alternatives. A term of B, C or E took off only some of the
run's own, and never its sag. Every v9 walker trains with `--footoff-sag L=3.2:9.6,R=1.45:4.35`, so on seed 0:

| b1 d0, left stance on the armed body | give | stiffness left |
|---|---|---|
| B, before → now | 8.3° → 4.5° | 12.5 → 23.1 N m/rad |
| E, before → now | 10.5° → 6.7° | **−0.6** → 0.4 |

`grade.one_yield` now takes the run's own model off when an armed plant brings one. The table says so
(`ONE YIELD MODEL`), and A and D are not affected (D already replaced the sag).

**The legs-only grades have the same stacking** (HL 84 d1 on seed 0: B 8.1°, E 8.1° on the left, against the
robot's 4.65°). They stay bit for bit as they were, because the planner's ledger compares against them. What it does
there, HL 84's three students, guard trips of 24, no falls anywhere:

| probe | B, own sag on (today) / off | C, on / off | E, on / off |
|---|---|---|---|
| `stride1 0.24 refit` | 0 / 8 | **20 / 6** | 1 / 3 |
| `steps5 0.3 robot` | 18 / 23 | 23 / 23 | 24 / 24 |
| `walk 0.3 -> stop robot` | 20 / 24 | 23 / 24 | 24 / 24 |
| `x1.5` | 0 / 3 | 0 / 3 | 3 / 0 |

So it moves single verdicts in both directions. Whether to change it there is the planner's decision.

## Six v9 students, before and after

`a1 d1`, `b1 d0`, `b1 d1`, `b1r d2`, `b1r2 d1`, `d1 d0` (labels: the run and its student); 12 of grade.py's
probes × 8 seeds = 576 episodes per plant, `SHAPE_HZ=8`, on the v9 plant. "Before" is main 425e02c6's
grade.py. Bar, set first: a plant changes the grade if the paired falls differ at McNemar p < 0.01.

| plant | falls | falls without `push 0.4` | guard trips | paired falls against |
|---|---|---|---|---|
| A, before = now (episodes equal) | 49 | 1 | 152 | |
| B before → now | 48 → 48 | 0 → 0 | 149 → 155 | p 1 |
| C before → now | 49 → 55 | 1 → 7 | 160 → 169 | 1 against 7, p 0.07 |
| D, before = now (episodes equal) | 48 | 0 | 149 | |
| E before → now | 48 → 49 | 0 → 1 | 137 → 142 | p 1 |
| D scaled to the armed load (`sag_L=9.6,sag_R=4.8`) | 48 | 0 | 151 | D: p 1 |
| E, both at the CI's low ends (8.9, 8.4) | 51 | 3 | 135 | E: p 0.5 |
| E, both at the high ends (12.3, 28.7) | 49 | 1 | 150 | E: p 1 |

`push 0.4` fells 48 of 48 on every plant: a 0.4 m/s velocity kick carries 1.8 times the momentum it has on grade.py's legs plant. It
says nothing about a v9 policy.

The probes left almost no falls to compare, so a longer walk was added afterwards, with the same bar: 10 s at
0.24 m/s on the `robot` actuator. Forward travel, m, mean over 8 seeds; falls of 48:

| plant | a1 d1 | b1 d0 | b1 d1 | b1r2 d1 | b1r d2 | d1 d0 | falls |
|---|---|---|---|---|---|---|---|
| A | 1.67 | 1.24 | 1.23 | 1.08 | 1.05 | 1.11 | 0 |
| B before | 0.90 | 1.20 | 1.25 | 0.75 | 1.01 | 0.97 | 0 |
| B now | 1.56 | 1.12 | 0.60 | 0.96 | 1.01 | 1.07 | 0 |
| C before | 1.01 | 1.19 | 1.16 | 0.68 | 0.87 | 0.79 | 3 |
| C now | 1.51 | 0.91 | 0.85 | 0.79 | 1.06 | 0.90 | 0 |
| D | 1.67 | 1.25 | 1.22 | 1.08 | 1.02 | 1.11 | 0 |
| D scaled to the load | 1.65 | 1.22 | 1.19 | 1.05 | 1.12 | 1.05 | 0 |
| E before | 0.86 | 0.98 | 1.04 | 0.94 | 0.97 | 0.95 | 2 |
| E now | 1.58 | 1.13 | 1.20 | 1.02 | 0.96 | 1.07 | 0 |
| E low / high ends | 1.55 / 1.61 | 1.13 / 1.17 | 1.16 / 1.28 | 0.99 / 1.04 | 0.85 / 0.95 | 1.05 / 1.12 | 0 / 0 |

- **By the bar, nothing changes the falls.** C before against now has the largest difference, and the two
  probe sets point opposite ways.
- **Travel does move with the fix** (not tested, read after the fact): on E, `a1 d1` goes from last to first of
  the six. Armed B, C and E grades made before today should be made again, not compared with new ones.
- **The unknown load law does not matter for these policies:** D against D scaled, and E over its interval,
  agree within 0.12 m. The static edge on E does not fell them either: they do not stand on one leg long enough.
- **No plant A to E shows how v9 walkers fail in the referee.** There the falls follow the joint zero offsets
  ([v9 catch step](https://github.com/tomwhipple/biped-robot/blob/sim/walk-v9/docs/design-v6/2026-12-22-v9-catch-step.md),
  section 6), which grade.py holds at one fixed fit. A clean A to E sheet is not evidence against those falls.

## What would settle it

A one-foot hold of a few seconds per side on the armed robot, flight recorder on, then `gear_compliance.py body`:
1.2 N m against today's 0.84 separates 4.5° from 6.7° on the left. It also re-measures the reprinted left yoke, which
B to E have never seen.

## Reproduce

```bash
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES=
V9=<a sim/walk-v9 checkout>/build/v6/sim/bimo_biped_v6ar_meas_sole.xml     # the v9 body is not on main yet
ARMED_XML=$V9 .venv/bin/python experiments/policy/shaper-train/support_statics.py
.venv/bin/python experiments/gear-compliance/load_law.py
GRADE_XML=$V9 SHAPE_HZ=8 WORKERS=4 RUNS=robot_v9_walk_b1_labc_s128r24 GRADE_ROLL_SERIES=L_hip=10.3,L_ankle=11.3 \
  .venv/bin/python experiments/policy/shaper-train/grade.py 8 /tmp/E.json
```

**Checks:** legs-only, HL 84 d1, prec16 and the walk16 rows, 7 probes × 2 seeds on each of A to E: JSON and tables
byte-identical to main's. `tests/test_grade_armed.py` holds the replacement (armed) and the stacking (legs-only) per plant,
the statics above, and the load-law verdict. The 10 s walk, the comparison with main and the "own sag off" legs grades ran
from throwaway scripts; this record is what is kept of them.
