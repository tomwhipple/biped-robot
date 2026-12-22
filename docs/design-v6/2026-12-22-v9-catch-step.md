# The v9 walk's forward topple: the step is there, it lands behind the body (2026-12-22, #417)

Question from the planner (#137, 12-21): the torso-v9 walk topples forward from double support with "no catch
step", and raising the reference swing from 2 to 3 cm (V3) did not raise the swing the policy learns. Why?

Analysis only: stored traces, model files, reward code. No simulator batch ran (night rule, 21:45–07:00). Four
single episodes of 2.0–3.8 s ran, to instrument one fall and to test the probe's code. Script:
`sim/catch_step_v9.py`; branch `sim/417-catch-step`, on `sim/walk-v9` because the plant and the runs are there.
**Measured** = read from stored data or those episodes, **computed** = from the model or the reward code.

## 1. Finding

1. **The falling robot does step.** All 16 open-floor falls of the b1 teacher and its three students have a
   completed step 0.3–1.5 s before the end. The foot lands behind the body instead of ahead of it.
2. **What sets a fall apart is a forward lean that is there before the first step.** 0.5 s after the walk command
   the falling b1 episodes lean 9.9° (median), the others 6.8°.
3. **The lean belongs to the domain-randomisation draw, not to chance.** 12 of those 16 falls are one referee seed,
   707, and it falls in every one of its 12 episodes. The draws that go with the lean are the ankle zero offset,
   low servo gain and a heavy torso. Eight seeds cannot separate them.
4. **V3 could not work.** The recipe's joint-speed penalty puts the best-paid swing near 13 mm with the 2 cm
   reference and near 17 mm with the 3 cm one, and 14 mm is within 0.03 per step of the best in both (computed). The
   teachers swing 13–14 mm. The 3 cm reference also asks the knee for 281 deg/s; the servo's nominal no-load speed is 231.
5. **The low swing is not the cause of the falls.** The legs recipe has the same reference and the same penalty.

The evidence singles out the lean as what separates falls from walks. It does not yet show that removing the lean
removes the falls. The day probe (section 6) ran the same morning: **removing the joint zero offsets removes 94 % of the
falls and 2.4° of the lean; scripted catch steps save at most 9 %.** The night arm V4 (section 7) may run.

## 2. The falls (measured)

Stored traces of `robot_v9_walk_b1_labc` and its students `_s128r24`, `d1`, `d2`, `line_1m`
(`catch_step_v9.py traces`; the landing is the left sole relative to the torso, the only foot position the traces
hold; the margin is from the capture point to that foot's toe).

| referee seed | falls of 4 | lean 0.5 s after the command | left foot lands, ahead of the torso | capture margin at landing |
|---|---|---|---|---|
| 7 | 0 | 7.6° | +25 mm | +64 mm |
| 107 | 0 | 6.4° | +42 | +77 |
| 207 | 0 | 6.2° | +49 | +81 |
| 307 | 0 | 6.7° | +33 | +65 |
| 407 | 0 | 6.5° | +40 | +76 |
| 507 | 1 | 9.6° | +30 | +68 |
| 607 | 1 | 7.9° | +11 | +45 |
| **707** | **4** | **10.9°** | **−48** | **−7** |

- Fallers 9.4–12.2° (n 6), the rest 5.1–9.7° (n 26). On `walk_steps_L`: 9.1° (n 5) against 3.9° (n 27).
- The older arms show the same order with more overlap: a2 10.9° / 7.8°, a1 8.0° / 5.7°, a1_labc 7.6° / 6.7°.
- Open-floor falls (`line_1m`, `walk_steps_L/R`) by seed, b1: 707 12, 607 3, 507 1. So "1 of 8 falls", which
  most b1 cards show on `walk_steps`, is here one draw failing every time. A gate on eight seeds mostly asks
  whether seed 707 falls. The room falls (`lab_wander`, `lab_cables`) are spread over more seeds.

**One fall, instrumented** (b1 teacher, seed 707, `line_1m`; reproduces the stored 3.76 s fall):

| t, s | lean | event |
|---|---|---|
| 1.0 | 2.4° | walk command |
| 1.5 | 10° | still on both feet: the body has leaned before any step |
| 1.6–2.0 | 11 → 8° | right step, lands about +40 mm ahead of the CoM |
| 2.3–2.7 | 12 → 13° | left step, lands level with the CoM |
| 2.9 | 16° | the capture point passes the front toe |
| 3.0–3.3 | 16 → 18° | right step, on the clock, lands **53 mm behind** the CoM; the capture point is 30 mm past that toe |
| 3.4 | 21° | 94 mm past the toe; the next step on the clock (left) starts at 3.6 s |
| 3.5 | 22° | both feet off the floor |

## 3. The physics (computed; `catch_step_v9.py capture`)

| | legs | v9 |
|---|---|---|
| mass, CoM height, T_c | 1.508 kg, 255 mm, 0.161 s | 2.499 kg, 340 mm, 0.186 s |
| toe / heel from the CoM | 71 / 51 mm | 70 / 52 mm |
| kick a flat-footed stand can hold, forward / back | 0.44 / 0.31 m/s | 0.38 / 0.28 m/s |
| capture point past the toe when a step must start | 12–13 mm | 14–18 mm |

- The last row assumes 0.10 s of dead time, the hip at its no-load speed (201 deg/s) and a landing 60–140 mm past
  the old toe. The step then takes 0.27–0.39 s, 1.5–2 time constants.
- A catch step is possible on v9, and no harder than on the legs body. It has to start almost as the capture point
  reaches the toe. In the fall above, the step at 3.0 s started about then and landed too short.
  From 3.3 s on the capture point is past the limit in the last row, so by this model no step is fast enough.
- v8 differs little: T_c 0.178 s (12-18 record, 3.3). Its armed plant was not re-run here.
- **Lean moves the feet back.** The reference is in joint angles relative to the torso and has no lean term
  (`env_mjx.py` `_mimic_ref`). With the hip 296 mm up, a lean of 10° puts the same joint angles 51 mm further
  back, and 15° puts them 77 mm back. The reference itself reaches 80 mm ahead of the hip at 0.145 m/s.

## 4. The training (computed from the b1 and c1 `config.json`; `catch_step_v9.py reward`)

**Swing height.** Per step, tracking the reference gait at 0.145 m/s and 0.75 Hz with the swing raised to each peak:

| peak | height kernel b1 / c1 | joint reference b1 / c1 | joint speed | joint accel. | sum b1 / c1 | peak knee speed |
|---|---|---|---|---|---|---|
| 5 mm | 1.814 / 1.617 | 1.248 / 1.040 | 0 | −0.032 | 3.030 / 2.625 | 115 deg/s |
| 10 mm | 1.892 / 1.721 | 1.405 / 1.230 | −0.025 | −0.062 | 3.210 / 2.864 | 162 |
| **14 mm** | 1.941 / 1.797 | 1.469 / 1.337 | −0.090 | −0.085 | **3.235 / 2.959** | 192 |
| 20 mm | 1.988 / 1.892 | 1.500 / 1.442 | −0.243 | −0.121 | 3.124 / **2.970** | 229 |
| 30 mm | 1.988 / 1.988 | 1.442 / 1.500 | −0.618 | −0.180 | 2.632 / 2.690 | 281 |

- The best peak is 13.1 mm for b1 and 17.4 mm for c1; c1 loses 0.025 per step at 14 mm, 0.4 % of the ~5.7 it
  earns. Measured teacher swings: 14.4 mm (b1), 14.2 / 13.8 / 12.8 mm (c1).
- The cost is `--w-joint-speed 0.2 --joint-speed-soft 120`: the knee must bend and straighten inside one half cycle.
- Limits: exact tracking and the reference's sine profile are assumed. Power, single support and the fall risk are
  left out. In the instrumented episode the joint-speed term cost 0.07 per step, the size the table gives.

**Lean.**
- A steady lean of 10° costs 0.042 per step, 15° costs 0.094 (`w_upright`, `w_orientation`).
- Below the command, forward speed pays 0.138 per step for each 0.01 m/s (`w_track_v` 2.0, dense, mean command
  0.145 m/s). The policy walks well below the command, so 7 mm/s more speed pays for a 15° lean. The topple itself
  is forward speed and is paid as such until it reaches the command.

**Termination and discount.**
- The episode ends at `up_z` < 0.4 or height < 0.18 m, long after the last useful step, so termination does not
  hide a catch step from the policy.
- The discount 0.97 looks 0.67 s ahead. A fall 1.0 s ahead weighs 0.22 and 1.5 s ahead 0.10. The lean starts more
  than 2 s before the fall, so its cost reaches the policy only weakly.

**Kicks.**
- Training does contain states that need a step: 41 % of b1's kick range is above the flat-foot limit forward, 59 %
  backward. If only kicks fell the robot, one kick would fell it with probability 0.22 for b1 and 0.23 for the
  legs teacher. So recovery is learnt to some degree on both bodies (inferred; no trace of a kick recovery is stored).

## 5. Ranked causes

| | cause | for | against / missing |
|---|---|---|---|
| **1** | The body leans forward at the start of the walk on some draws, nothing pays it to stand back up, and the feet land behind it | sections 2 and 4 | observational; the lean may be a symptom of the same draw |
| 2 | Foot placement does not answer the lean or the speed: the last step lands short | the 53 mm step; 6 left landings before b1 falls, median 105 mm behind the torso | one instrumented fall; follows from 1 if the lean is the cause |
| 3 | The fixed clock forbids an extra step | after the short step the next one is 0.3 s away, 1.7 T_c | the step before it was on time and too short |

**Which draw makes the lean** (rank correlation with the b1 lean over the 8 seeds, resets only): ankle zero offset
−0.83, torso mass +0.67, floor friction −0.67, servo gain −0.60. Seed 707 has the most negative ankle offset (−1.8°),
the second-lowest gain (10.7 against 12 nominal) and the heaviest torso (1.44 kg). With 8 seeds and 10 draws these
are leads, not results. In the 2 s test episodes, seed 707 leaned 8.1° as drawn and 5.5° with its ankle offsets at
zero (one episode each, 0.24 m/s).

**Ruled out**
- A missing step as such (section 2), and a swing too low to be rewarded as the reason v9 falls (section 1, point 5).
- Termination before a catch step could be learnt.
- A body for which no catch step exists (computed, linear pendulum).

**Not determined**
- Whether removing the lean alone removes the falls. (Which draw drives it: the joint zero offsets, section 6.)
- Whether the legs body leans less on the same draws: no legs traces are stored.
- The falls in the room. They are on other seeds, some after contact, and this analysis does not cover them.
- Whether the robot has ankle zero errors of this size. The ±2° is a training assumption.

## 6. Day probe first (CPU, not a training run)

From this branch's worktree, after 07:00 (the script refuses at night). About 3 minutes on 4 processes, estimated
from 0.09 s of CPU per simulated second in the test episodes:

```
env JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1 nice -n 10 .venv/bin/python sim/catch_step_v9.py probe \
  --runs-dir /home/claw/code/robot-mjx/sim/runs --seeds 64 --workers 4 --out build/catch_step/probe.json \
  --run robot_v9_walk_b1_labc,robot_v9_walk_b1r_labc,robot_v9_walk_b1r2_labc,robot_legs_prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05_s1
```

64 draws × 4 teachers walk at 0.24 m/s for 8 s. Each draw that falls is repeated with one thing changed. Read the three
v9 teachers together, and the legs teacher alone.

| arm on the falling draws | cause 1 predicts | cause 2 predicts | cause 3 predicts |
|---|---|---|---|
| lean of fallers minus the rest, base episodes | ≥ 2° | < 1° | < 1° |
| `ankle0`, `zero0`, `mass0`, `kp0`, `imu0` (that draw at nominal) | at least one saves ≥ 70 % | no prediction | no prediction |
| `step60`, `step100`, `step140` (scripted step by the trailing leg as the capture point passes the toe) | no prediction | the best saves ≥ 50 % | the best saves ≥ 50 % |
| `clock` (the policy's own step, clock reset at that moment) | no prediction | ≤ 30 % | ≥ 50 % |

The causes do not exclude each other: a fall that starts with a lean may still be saved by a good step. If the step arms
save nothing, that does not prove a catch step impossible: it is one simple step, not the best one.
Its base fall rate over 64 draws is also a better number than the referee's eight seeds.

### Result (2026-12-22, 08:16; `probe`, 64 draws × 4 teachers, 56 s on 4 processes)

**By the rule in section 7 the probe gives cause 1, so V4 may run.** Causes 2 and 3 fail their own predictions.

| | v9, three teachers pooled | b1 | b1r | b1r2 | legs |
|---|---|---|---|---|---|
| base falls | 34 of 192 (18 %), on 18 of the 64 draws | 10 of 64 | 13 | 11 | 1 of 64 |
| lean, fallers minus the rest (bar ≥ 2°) | **2.7°** (8.1 against 5.4), 95 % bootstrap over draws 1.1–3.2° | 2.3° | 3.0° | 2.1° | one fall only |

| arm, on the 34 falling v9 episodes | saved | median change of the lean |
|---|---|---|
| `zero0` (all joint zero offsets off) | **32 (94 %)** | −2.4° |
| `ankle0` (ankle offsets only) | **24 (71 %)** | −1.5° |
| `mass0` | 18 (53 %) | −0.2° |
| `kp0` | 15 (44 %) | +0.1° |
| `imu0` | 7 (21 %) | +0.1° |
| `clock` (bar for cause 3: ≥ 50 %) | 4 (12 %) | acts after the window |
| `step60` / `step100` / `step140` (bar for cause 2: ≥ 50 %) | 3 / 0 / 0 (9 / 0 / 0 %) | acts after the window |

- **The draw that makes the lean is the joint zero offset**, the ankle's above all: rank correlation −0.57 with the lean
  and −0.43 with falling. Torso mass and servo gain do not correlate with the lean (+0.04, −0.13); that lead from the
  eight seeds (section 5) is gone.
- Falls rise with the lean on v9: 0 of 33 below 4°, 5 of 66 at 4–6°, 11 of 60 at 6–8°, 17 of 32 at 8–10°.
- The 56 draws that were not in the eight referee seeds say the same: gap 2.3°, `zero0` 29 of 31, `ankle0` 21 of 31 (68 %).

**What it does not show**
- The lean is not sufficient by itself. The legs teacher leans more (median 8.1°) and falls once in 64.
- Nor is it the only way out: `mass0` saves half of the falls and leaves the lean as it was. The arms remove a draw, not
  the lean, so an effect of the offset that bypasses the lean is not excluded. V4 is the test of the lean itself.
- The gap clears its bar on every teacher, but the interval reaches below 2°.
- That the scripted steps save nothing does not prove a catch step impossible (above).

## 7. The next experiment (pre-committed)

**Run it only if the probe gives cause 1: a lean gap ≥ 2° and one draw arm saving ≥ 70 %.** Otherwise no v9 training
job runs, and the next change is to foot placement (cause 2) or the clock (cause 3).

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| V4 | `robot_v9_walk_d1_labc` (+ `_s1`, `_s2`; seeds 84–86, `BRANCH=sim/walk-v9`, 300M, three stock distils each) | v9 b1 | `--w-pitch-hinge 20` (deadband at its default 5°) | a lean that costs something is corrected before the first step, so the feet land ahead of the body on the bad draws too |

The weight: the hinge costs 0.02 per step at 7° (where the upright walkers are), 0.22 at 11° and 0.61 at 15°, which is
the pay for 1.6 and 4.4 cm/s of speed. The flag exists in the trainer and both envs; no stored `config.json` has it set.

**V4 holds if all three are met** (the nine students against the nine b1-recipe students; referee with `--trace`):
- **Lean:** median ≤ 7.0° on seeds 507, 607 and 707 pooled (`traces`, `line_1m`). b1's three students: 9.6° (7.8–12.2°).
  The b1r and b1r2 students were graded without traces, so they are not in that number.
- **Falls:** ≤ 96 of 576 over the eight walking scenarios (b1 128, V3 165).
- **Gate:** ≥ 4 of 9 students pass the b1r gate (b1 2 of 9), its 0.85 m travel bar included.

**How to read a miss:**
- Lean met, falls not: the lean is not the cause, and cause 1 is closed.
- Lean not met: the policy cannot or will not correct it at this price. No second weight is tried.
- Falls met, travel not: it stands instead of walking, as PC did. Not held.

## 8. Found on the way

- **`data.subtree_com` is wrong under mass randomisation** in the CPU env and in Warp: both divide by the compiled
  `body_subtreemass`, which the mass draw does not update, so the CoM is scaled about the world origin. In the lab
  room the robot spawns metres from the origin. That is a likely reason why the logged `walk_shift_err` is
  0.14–0.16 m for the room runs against 0.085 m for the open-floor a1, and the 12-18 record's "twice the legs' lateral
  shift error" (5.11) should not be used. No v9 result rests on it: this recipe has no reward term on the CoM. It would
  corrupt `--w-walk-shift`, `--w-com-stance` and `--w-stand-com` in the room. `w_feet_slip` reads `cvel`, which is
  taken about that point, so it is affected too; I did not measure by how much. The fix is its own change.
- **`push_gauntlet` and `line_1m` nearly repeat each other's seeds** (12-18 record, 5.13), so the "eight walking
  scenarios" hold fewer than eight independent looks at a draw.
