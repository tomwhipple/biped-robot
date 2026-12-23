# The slip penalty can read the sole (2026-12-23)

`w_feet_slip` charges each foot in contact for its speed. It takes that speed from `cvel`, which is the velocity of
the foot body at the robot's centre of mass, about 0.26 m above the floor ([how it was found](2026-12-22-subtree-com.md)).
A stance foot that only rocks is charged as if it slid. `--slip-at-sole` reads the sole instead. **It is off by default,
and no training run has used it.** Everything below is CPU work on stored policies. Issue #434.

## The option

`--slip-at-sole` (env parameter `slip_at_sole`, in `config.json` only when on). The charge per foot becomes the mean
horizontal speed of the foot at the undersides of its **lowest pads**, those within 1 mm of the foot's lowest one.

Why that point:

- **Not the sole's centre.** A foot tipped onto its edge lifts the centre, so rocking still moves it. It also reads zero for a
  foot that turns on the spot, which does slip: 1 rad/s about the vertical is 42 mm/s at the pads.
- **Not the solver's contact points.** Warp pools the contacts of all environments, so the trainer has no per-environment list.
  The pads give one rule for the CPU env, MJX and Warp.
- The CoM cancels, so the reading is the same with and without `--stale-subtree-mass`.

A foot sliding flat is charged as before. Limit: on a cable or a slope the lowest pad need not be the one that carries the foot.

Tests, on the CPU env, MJX and Warp (`tests/test_slip_at_sole.py`): sliding at 0.2 m/s reads 0.2 both ways; rocking on
the toes at 1 rad/s reads over 0.15 m/s at the CoM and under 0.001 at the sole. With the option off, the trainer's step
for the IL recipe (#137) traces to the same program as before the change, on both engines, and a 400-step CPU rollout gives
the same rewards and observations bit for bit.

## What the penalty charges today

Three stored teachers in the referee's env, five walking commands, 4 seeds of 5 s each, at the recipe's weight 0.25
(`experiments/policy/slip-at-sole/slip_readings.py`). Charge per control step. "Stance" and "swing" are the halves of the
gait clock; a foot is only charged while it touches the floor.

| teacher, plant | at the CoM (stance + swing) | at the sole (stance + swing) | swing half spent in contact |
|---|---|---|---|
| IL 131, D (as trained) | 0.039 (0.018 + 0.021) | 0.012 (0.005 + 0.007) | 0.66 |
| IL 130, D | 0.039 (0.019 + 0.020) | 0.012 (0.006 + 0.006) | 0.59 |
| IZ 106, D | 0.039 (0.018 + 0.020) | 0.011 (0.005 + 0.006) | 0.62 |
| IL 131, C (roll play + inset sole) | 0.042 (0.018 + 0.024) | 0.010 (0.004 + 0.006) | 0.75 |
| IL 130, C | 0.043 (0.020 + 0.023) | 0.011 (0.004 + 0.007) | 0.72 |
| IZ 106, C | 0.041 (0.018 + 0.023) | 0.010 (0.004 + 0.006) | 0.69 |

- **About 70 % of the charge is not slip**, in both halves of the clock. Standing costs under 0.001 either way.
- The feet are down for 59–75 % of the half in which they should swing, and about half of the real slip happens there.
- The whole term is small: the difference, 0.03 a step, is about 0.5 % of a reward of 5 to 6. **An arm may well show nothing.**
- Falls: 0, 0, 1 of 24 episodes on D and 0, 1, 2 on C.

## The training arm (pre-committed 2026-12-23, before any run)

**Hypothesis.** The CoM reading makes it cheap to keep a foot flat and dear to tip it at lift-off and touch-down. Charging only
real slip lets the feet clear the floor more, and they drag less in their swing.

**Runs.** The IL recipe with one flag added, at seeds **129, 130, 131**, 300M steps, three stock distils each (seeds 0, 1, 2).
Seed 132 is an extra: reported, not counted. The job line is the stored IL one (`..._i86s2_c129` to `c132`) with a new `--out` and

    --slip-at-sole

and nothing else. `BRANCH=main` once PR #433 and this change are on it. `--stale-subtree-mass` is not needed: the slip
penalty is the recipe's only reward that reads the CoM, and here the CoM cancels. (`walk_shift_err`, logged only, is not comparable.)

**Control.** The stored IL teachers 129–131 and their nine stock students, same seeds, no control night. They trained before
PR #433, which moved their slip charge by 0.0002 a step.

**Measures.** `foot_drag.py` on plant C with 3 seeds; the stock students' `scorecard_partial.json` (`foot_slip_mean`); the
11-29 student rule and the rate share, as in the [ledger](getup-campaign-2026-10.md). The control's numbers:

| | IL 129–131, 9 students |
|---|---|
| drag R / L | 0.38 / 0.37 (mean of both, by teacher: 0.40, 0.36, 0.37; teachers 132–134: 0.39, 0.26, 0.44) |
| clear R / L | 3.1 / 1.8 mm |
| foot slip | 1.89 cm/s (by teacher 1.91, 1.87, 1.88; teachers 132–134: 1.95, 1.78, 1.63) |

**Bars.**

- **(A) It helps** if the drag, mean of both feet over the 9 students, is **≤ 0.27** (control 0.37) and lower than the
  same-seed control on ≥ 2 of 3 teachers. The 0.10 is about twice the standard error of a three-teacher difference.
- **(N) It does no harm** if all hold: foot slip ≤ 2.2 cm/s; ≥ 4 of 9 students pass the 11-29 rule; at most one x1.5
  miss and one WALK miss; straight share ≥ 0.90; `steps5` body-rate trips on D ≤ 0.15 of walks.
- Reported, not judged: clear, median swing peak, rate share on C (IL 129–134: 0.62).

**How to read it.**

| (N) | (A) | then |
|---|---|---|
| holds | holds | repeat at three new seeds; if it holds again, the flag joins the recipe |
| holds | misses | the reading does not matter at this weight. The recipe stays as it is and the question in #434 is closed |
| misses on foot slip | either | the old charge on rocking was also holding real slip down. The flag stays off |
| misses otherwise | either | the flag stays off. No second flag is added to rescue it |

The arm changes two things at once: where the speed is read, and the size of the charge, which falls to about 30 %. A
miss therefore does not say that a heavier sole penalty would do nothing. That would be another arm, at a weight near 0.8, and
the trainer has no flag for the weight today. With fewer than three seeds the verdict waits.
