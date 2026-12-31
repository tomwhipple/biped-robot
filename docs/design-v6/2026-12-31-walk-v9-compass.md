# How well the v9 walk follows a command (2026-12-31)

*#263, #417. The candidate `robot_v9_walk_r7_labc_s128r24d1` on controller `analytic7`, and the best student of each of
the other five R7 seeds. CPU simulation only.*

**Verdict: #263's bar is not met.** No student passes the compass probes. The candidate holds 7 of 18 and the other five
6 or 7; a pass is 16. They do not fail by falling: the candidate did not fall in 576 episodes. They walk the right way,
too slowly, and turn too little.

- **Most of it is the walking controller, not the policy.** In 10 of the 18 probes the controller itself aims below half
  of what is asked, and half is the least that counts. The policy's correction is too small to make that up.
- **There is a dead band.** A command with every axis at 0.05 or less is a stand: nothing moves below 0.05 m/s straight
  ahead or sideways, below 0.07 m/s on a diagonal, or below 0.05 rad/s. This is a setting, not a skill the policy lacks.
- **At about half the bar's speed it follows well** (0.08 m/s, 0.2 rad/s): all eight straight headings hold, and 13 and
  14 of 18 in all for the two students tried. What is left is turning while stepping sideways.

## What was wrong with the grader

grade.py ran this policy without complaint, and 13 of 14 trial episodes fell, most about 2 s after the walk command. The
cause was the grader. It keeps the gait clock itself and sets the env's gait frequency to 0, and the walking controller
plans its steps by that frequency. With only that put right, 8 of 8 episodes stay up.

A run with a walking controller is now graded on the referee's env, the one the walking record was measured on: its own
plant (`bimo_biped_v6ar_meas_sole.xml`), 8 Hz shaper, controller and randomisation, with the servo response measured on
the robot. Commands go through the firmware's clamp. The probes and the bar are unchanged.

**Check against the record** ([section 27.6](2026-12-22-walk-ref-analytic.md)), 10 s straight ahead:

| | falls | travel at 0.12 / 0.18 / 0.24 m/s |
|---|---|---|
| candidate, record, measured servos | 0 of 8 each | 1.00 / 1.25 / 1.25 m |
| candidate, grade.py | 0 of 8 each | 1.01 / 1.25 / 1.25 m |
| candidate, record, plain servos | 0 of 8 each | 1.04 / 1.29 / 1.29 m |
| candidate, grade.py | 0 of 8 each | 1.04 / 1.29 / 1.29 m |
| seed 87 d2, record, measured servos | 0 / 1 / 0 of 64 | 1.01 / 1.32 / 1.33 m |
| seed 87 d2, grade.py | 0 / 1 / 0 of 64 | 1.01 / 1.32 / 1.34 m |

grade.py counts one more tick of travel (2.4 mm) than the record's probe. The controller alone reads 1 fall of 64 and
0.96 m at 0.12 m/s; the record says 2 and 0.93 m, on the body before #453's screws. The record's own probe gives
1 fall and 0.95 m today.

## The bar: 0.15 m/s, turning at 0.4 rad/s to the left

Measured servos, 32 randomised robots per probe. A probe holds on a robot when the walk is within 30° of the asked
direction at 0.5–1.5 times the speed, and of the turn rate, without a fall. A student holds a probe at 75 % of the
robots. Cells: robots that hold, then the share of the asked speed (/ of the asked turn). For the last two rows the
shares are those after the change of heading.

| probe | controller aims at | candidate | seed 87 d2 | six students, holds | controller alone |
|---|---|---|---|---|---|
| F | 1.00 | **32** 0.96 | **32** 1.00 | 32–32 | **31** 0.97 |
| FL | 0.56 | 11 0.47 | 12 0.48 | 3–15 | 0 0.33 |
| L | 0.67 | **26** 0.54 | 12 0.48 | 5–29 | 0 0.25 |
| BL | 0.48 | 2 0.42 | 0 0.37 | 0–3 | 0 0.23 |
| B | 0.67 | **32** 0.63 | **32** 0.61 | 32–32 | **25** 0.56 |
| BR | 0.48 | **25** 0.58 | **24** 0.55 | 21–25 | 7 0.43 |
| R | 0.67 | **32** 0.71 | **32** 0.71 | 31–32 | 23 0.54 |
| FR | 0.56 | **30** 0.63 | **30** 0.63 | 30–32 | 19 0.52 |
| F + turn | 0.56 / 0.56 | 23 0.52 / 0.59 | 12 0.55 / 0.44 | 10–31 | 2 0.53 / 0.39 |
| FL + turn | 0.40 / 0.35 | 0 0.34 / 0.17 | 0 0.34 / 0.24 | 0–0 | 0 0.26 / 0.03 |
| L + turn | 0.47 / 0.36 | 0 0.44 / 0.28 | 0 0.40 / 0.29 | 0–0 | 0 0.18 / 0.16 |
| BL + turn | 0.36 / 0.31 | 0 0.37 / 0.46 | 0 0.34 / 0.43 | 0–0 | 0 0.17 / 0.22 |
| B + turn | 0.43 / 0.43 | 0 0.38 / 0.75 | 0 0.38 / 0.59 | 0–0 | 0 0.36 / 0.32 |
| BR + turn | 0.36 / 0.31 | 0 0.36 / 0.26 | 0 0.38 / 0.19 | 0–0 | 0 0.33 / −0.05 |
| R + turn | 0.47 / 0.36 | 0 0.52 / 0.26 | 0 0.54 / 0.20 | 0–0 | 0 0.37 / 0.06 |
| FR + turn | 0.40 / 0.35 | 11 0.50 / 0.50 | 0 0.52 / 0.40 | 0–11 | 0 0.40 / 0.24 |
| F, then L | 0.67 | **31** 0.72 | **30** 0.67 | 27–31 | 14 0.44 |
| F, then BR | 0.48 | 14 0.49 | 8 0.43 | 3–14 | 0 0.22 |
| **held of 18** | | **7** | **6** | 6–7 | 2 |
| **falls of 576** | | **0** | **0** | 0–3 | 8 |

- **Read as in the ledger** (8 robots, 6 to hold), the six students hold 6 to 8.
- **On the plain servos** the candidate holds 5, seed 87 d2 6 and the controller alone 3, with 0, 0 and 8 falls.
- **The six falls** (of 3456 policy episodes, in three students) are all in "F, then L", 1 to 2 s after the stop, on
  robots 107, 1807 and 1907. The controller alone falls on the same three: stopping out of a left sidestep is its weak spot.

## What the controller limits, and what the policy adds

The controller tops out at 0.15 m/s forward, 0.10 back and sideways, and 0.5 rad/s. It adds up the fractions of these
that a command uses, and slows the whole command when the sum passes 1. So 0.15 m/s back with 0.4 rad/s becomes
0.065 m/s with 0.17 rad/s. To aim at half of every probe, it would need up to 1.6 times its present combined reach.

Commands held for 8 s, measured after the start (16 robots each, no fall in 4320 episodes):

- **The policy's gain is sideways.** At 0.10 m/s left and right the controller alone walks 0.044 and 0.037 m/s, the
  candidate 0.094 and 0.090. Straight ahead the controller alone is as good: 0.97 of the command at every speed, where
  the candidate gives 0.71 at 0.06 m/s and 0.95 at 0.15.
- **Turns in place** from 0.2 to 0.5 rad/s reach 0.7–0.95 of the command either way, with or without the policy. At
  0.1 rad/s it is 0.3–0.7.
- **Diagonals turn by themselves.** The controller alone turns right at 0.09–0.11 rad/s on FL and BR, and left at
  0.09–0.11 on BL and FR. The candidate still turns at 0.03–0.09. So a turn that agrees with this is followed and one
  against it mostly is not: at 0.08 m/s and 0.2 rad/s, FR reaches 1.04 of a left turn and 0.09 of a right one.
- **Pure sidesteps barely turn:** 0.2–0.4 of the asked rate, either way.

**At 0.08 m/s and 0.2 rad/s** (compass probes, 32 robots each; a diagnosis, not the bar) the candidate holds 13, seed
87 d2 14, the controller alone 8. The candidate misses the left turn on FL (3 of 32), L (12), BR (2) and R (6), and
"F, then L" (21 of 32: too fast sideways).

## The dead band

| asked | robot, stand band 0.05 (as trained) | the same policy, band set to 0.0005 |
|---|---|---|
| 0.02 m/s, eight headings | 0 | 0.24–1.30 of the speed |
| 0.04 m/s | 0 | 0.42–1.63 |
| 0.06 m/s, diagonals | 0 | 1.07–1.22 |
| ±0.04 rad/s in place | 0 | left +0.033; right +0.027: it turns the wrong way |

The right-hand column is the candidate, 16 robots per command; it and seed 87 d2 did not fall in 832 such episodes. Slow
walking therefore works without retraining, but not accurately: backward at 0.02–0.04 m/s it gives 0.24–0.42 of the
speed, and a slow turn loses to its own drift to the left. Seed 87 d2 turns the right way at 0.04 rad/s, at 0.3 of the rate.

## What R7 was trained on

From its `config.json`: 20 % stands, 15 % turns in place, the rest walks drawn from the whole volume (`cmd_volume` 1.0)
up to 0.24 m/s forward, 0.4 back, 0.25 sideways and 1.0 rad/s, 60 % of them turning, a new command every 2.5–4.5 s.
The backward and sideways limits are code defaults that the config does not name.

- **Every compass and follow command is inside that volume.** Diagonals and turns while walking were asked for in training.
- **85 % of the walks were more than the controller can do** (83 % on `analytic3`, which it trained on), and 61 % more
  than twice that. For those the reference is the same slow walk whatever was asked, and full tracking reward was out of reach.
- **Slow commands were never walked.** 9 % of the walk draws fall in the stand band and were rewarded as stands.

## What the next recipe would have to change

One at a time, in this order. The first two need no training. *(Both were measured later the same day:
[2026-12-31-walk-v10-reach.md](2026-12-31-walk-v10-reach.md). They bring the candidate to 17 of 18, at twice the falls against
furniture.)*

1. **The controller's reach on combined commands.** Without it I do not expect any training to pass the bar: the
   policy's correction adds at most about 0.1 to the share of the speed the controller aims at. Each axis's limit
   was measured alone, and the adding rule is a guess on the safe side. Measure what the knee allows for diagonals and
   turns. If the body cannot give up to 1.6 times more, this bar is out of reach on v9, and whether to change it is Tom's decision.
2. **The controller's own turning on diagonals.** Cancel it with a yaw term from vx and vy, tested at zero action.
3. **`--cmd-stand-band 0.0005`**, so slow commands are walked and rewarded.
4. **Commands the robot can reach.** Draw them from the controller's reach, so that the command means a speed. The
   firmware's clamp follows the config, so full stick would then be full speed; today everything past about 0.15 m/s
   does nothing. The backward and sideways ranges have no trainer flag yet. An earlier recipe that capped training
   commands at 0.15 m/s (R2B) fell 139 times in 192, on the first controller, so this one needs its own control run.

## Not covered

- The firmware path: these are the Python policy and env. The firmware matched them in ten scenarios on
  [2026-12-30](2026-12-30-walk-firmware.md), which did not include these probes.
- The lab room, pushes beyond the referee's own, and controller v9.
- The flail guard is not judged on this env.
- R17 was not graded. Nothing here has run on the robot.

## Run it again

```sh
make plant-data policy
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1 WORKERS=7 GRADE_WALK_REF=analytic7
R=robot_v9_walk_r7_labc; CAND=${R}_s128r24d1; S87=${R}_s3_s128r24d2
ALL=$CAND,${R}_s1_s128r24d2,${R}_s2_s128r24d1,$S87,${R}_s4_s128r24d1,${R}_s5_s128r24
G="$HOME/code/claude-runs/bin/mem-cap 24 .venv/bin/python experiments/policy/shaper-train/grade.py"
COMPASS=only RUNS=$ALL,zero:$CAND $G 32 /tmp/bar.json                                  # the bar, 9 min
GRADE_SERVO_CHAIN=off COMPASS=only RUNS=$CAND,$S87,zero:$CAND $G 32 /tmp/bar_off.json   # plain servos
COMPASS=follow RUNS=$CAND,$S87,zero:$CAND $G 16 /tmp/follow.json                        # held commands, 8 min
COMPASS=only COMPASS_V=0.08 COMPASS_W=0.2 RUNS=$CAND,$S87,zero:$CAND $G 32 /tmp/slow.json
```

Runs are found in `sim/runs`, the main checkout's or the night clone's. The dead-band column is the `follow` line on
copies of the two run directories with `"cmd_stand_band": 0.0005` in `config.json`, for the commands up to 0.06 m/s and
±0.04 rad/s. The sanity check is `tests/test_grade_walk_ref.py`, on two of the record's robots.
