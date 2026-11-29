# The right-stance slope with the trim in the loop (#259, #297)

*A dated record of an offline analysis (2026-11-29, night run, CPU only, no hardware touched; the robot is down since
11-16). It follows [Round 8](2026-11-27-left-hip-trim-compliance.md) and [the gear-compliance
record](2026-11-28-gear-compliance.md). Round 8 found that the robot's right-stance roll grows with the previous left
stance's trim hike (+0.48 deg per deg), while `grade` gives −0.35. No open-loop replay plant reproduced that without
the sag plants' false left tips, and the record called it "a closed-loop coupling that an open-loop replay can't show".
The best plant so far is the left-side spring pair (L hip 10.3, L ankle 11.3 N m/rad, the right side rigid; called
E here, `grade` is D). The question here: with the firmware's own stance trim run in the loop on the plant's roll,
does E (or D) give the slope?*

## Pre-commitment (written and committed before the runs)

**The signature.** S is the walk-fixed-effects slope of the right double support's roll toward the coming swing foot
(`ds_roll_peak`) on the previous left stance's hike at its touchdown (`prev_hike_td`). It is taken on the right
stances with the stall on the shift's fast part, normal timing, early shift start, k ≥ 2, as in Round 8. On a
closed-loop row the hike is the plant's own, since its trim made it. On the robot, S is +0.48 ± 0.05 (11-16 evening).
The slope on the robot's hike is reported too (Round 8's column).

**Closed-loop E reproduces the slope** if all of these hold on the evening set:
1. S_E ≥ +0.34 (the robot's value less 2 SE of a difference, about 0.14), and S_E > 0 by at least 3 SE;
2. the left side is kept: left snap share ≥ 35 % (E open loop 42 %, robot 53 %), left stall increment ≥ +1.4 deg,
   at most 10 false left tips (the sag plants had about 100);
3. the right level is no worse than a stiff plant's: the right stall steps' mean `ds_roll_peak` is within 0.6 deg of
   the robot's 2.59 deg.

**Falsified** if S_E ≤ +0.15 (where the open-loop low-authority plants sat, −0.06 to +0.10), or if closing the loop
breaks the left side (left snaps under 25 %, or more than 20 false left tips). Between +0.15 and +0.34, with the left
kept: **partial** (the loop makes part of the slope).

**Reading D (`grade`) in the loop.**
- If D also reaches S ≥ +0.34, the slope comes from the loop for any plant, and E is not needed for it.
- If D stays at S ≤ +0.15 while E reproduces, the slope needs both E's left-side give and the loop.
- If neither reaches +0.15, the loop is not the missing piece either, and the slope stays unexplained.

**Brackets (not part of the verdict).**
- E with the left hip's live correction reaching the joint at 0.5 (`cl_c0.5@L`).
- E with the stall filled (`cl_fill`). The robot keeps its slope on the stall-free steps (+0.61).
- The frozen-trim arms of the #297 list on D and E (ki 0, T held at A = L 5.2 / R 3.4 and B = L 6.8 / R 1.2). These
  give the walk's predictions: per degree of held T L, (B − A), the left touchdown's error and the right stall
  steps' roll. Round 8's open-loop pairs predicted about −1.0 / −0.2 to −0.3 for D, and +0.1 / +0.1 for a left
  spring at k 11.
- The control `olk`: the same harness, with the kernel fed the robot's own roll. It must give the open-loop numbers
  (D −0.35, E +0.01 on the robot's hike), or the harness is wrong.

## Method

- **The loop.** `experiments/roll-balance/closed_loop_replay.py` (new; tests `tests/test_closed_loop_replay.py`).
  - Each step is placed and read as `snap_replay.py` does it. The plant is placed in the double support before the
    previous single support, then driven through that single support, its touchdown, this double support and this
    single support. The rows are read by `tip_causes.run_rows` on the spliced record.
  - The track's part of the goals is replayed: the record's `nominal`, held over the record's ticks, so the ~115 ms
    stalls stay where they were. The 11-16 timeline is open loop. The lift gate held on 0 of 1466 evening steps
    and on 1 of 802 replication steps, so the nominal is what the track player would have played on any plant.
  - The trim is the firmware's code (`balance::StanceTrim` + `TrimDriver`) through libctrl_sil's `sil_trim_*`. It
    ticks on every record row with the firmware's dt (cli.cpp `trimDt`: the row spacing, clamped to 10-100 ms).
    Its support state is the robot's: the stance from the record's chains, the lowering at HOLD, and the raise
    progress read from the record's ramp (hike = r T + kp s e), which is the track's clock. The kernel takes a
    phase, so `phase_for()` writes the phase that `gaitplay::supportFromPhase` maps back to that support state.
  - Up to the placement, the kernel runs on the robot's own trim roll from the start of the run, with the run's
    `trim T` seeds and T limit. At the placement it holds the robot's state: a fading correction, the residual,
    and both learned T. From the placement on it gets the plant's roll, one control tick old (as `sil_gait.py`),
    and its two hip-roll corrections go into the plant on top of the nominal, rounded to bus steps as `balTicks`.
  - On a closed-loop row, the trim's err, T and hike and the hip-roll goals are the plant's own. The trim's state
    column stays the record's, so each step is read at the robot's ticks. `abort_sim` counts the plant's own trim
    aborts.
- **The kernel against the record** (`closed_loop_replay.py check`, the kernel on the robot's roll alone, from each
  run's first chain on). On the evening set (134 runs), per run, the median of the max |hike − record| is 0.09 deg
  (p99 0.075) and the median of the max |T − record| is 0.007 deg. 96 % of the hip-roll goal steps are equal, and
  the rest are off by one step. Three runs miss by more than 0.3 deg in T or 0.5 deg in hike (143224, 145355,
  145441), and those are left out. On the replication set, 4 of 72 are left out.
- **Scoring.** `trim_compliance.py`, with a new line per right-stance row: the slopes on the plant row's own hike and
  T L. On an open-loop row those are the robot's, so the new line repeats the old one.

## Result

**Partial on the pre-committed test, and not the robot's mechanism.**
- On the evening set, closed-loop E's slope is +0.18 ± 0.15 on its own hike (robot +0.48 ± 0.05). That is in the
  pre-committed "partial" band (+0.15 to +0.34). It does not meet the 3-SE condition, and it sits 1.9 SE under the
  robot. The left side is kept and the right level is close (criteria 2 and 3 hold).
- `grade` in the loop gives the same, +0.17 ± 0.20, so whatever the loop adds is not E's.
- On the held-out replication sessions, E reaches +0.60 ± 0.14 (robot +0.33 ± 0.05). Pooled over both sets it is
  +0.39 ± 0.11, against the robot's +0.41 ± 0.04.
- **The mechanism is not the robot's.**
  - On the robot, the slope rides on the trim's answer to the lean, u = hike − T L (+0.61 / +0.76 deg per deg). The
    robot's left touchdown error also rises with the hike (+0.73 / +0.75): it leans toward the right foot, the
    trim's P term answers, and the lean stays.
  - In the loop, E's error falls with its own hike (−0.16 / −0.08), and so does `grade`'s (−0.75 / −0.66). E's
    slope rides on the learned T L instead (+0.18 / +0.55, u −0.12 ± 0.56).
  - Holding T L at two values gives E a causal derivative of only +0.15 deg per deg. The rest of E's observational
    slope on T L is the record's own goals drifting with T L: open-loop E already has +0.17 on T L.
- **Only the sag plant has the robot's coupling in the loop.**
  - Its left touchdown error rises +0.73 with its hike (the robot +0.73), its slope rides on u (+0.99), and S is
    +0.53 ± 0.05.
  - The trim answering its own lean does not cure its false left tips: 102 (88 open loop), and it keeps half the
    left stall response (+0.95).
  - So Round 8's dilemma survives the loop. The right-stance coupling needs a plant that leans more at the left
    touchdown under more trim, and the one plant that does it tips falsely.

## Results

The 11-16 evening, normal timing, early shift start, k ≥ 2, scored by `trim_compliance.py`. 131 of 134 runs: left
stances n 380, right n 337. "S own" is the right stall steps' `ds_roll_peak` on the plant's own `prev_hike_td` (walk
fixed effects), then the same on the steps without the stall. "e_td on hike" is the left touchdown error's slope on
that hike. "T L / u" is the stall steps' roll on the learned T L and on hike − T L together.

| plant, mode | L snaps | L incr | L lean | L false tips | R snaps | R stall mean | S own (stall / none) | e_td on hike | T L / u |
|---|---|---|---|---|---|---|---|---|---|
| **robot** | **53 %** | **+1.97** | **3.69** | — | **29 %** | **2.59** | **+0.48 ± 0.05 / +0.61** | **+0.73** | **+0.37 / +0.61** |
| D (`grade`), `olk` | 48 % | +1.96 | 1.34 | 0 | 9.8 % | 1.99 | −0.34 ± 0.05 / −0.15 | −0.83 | −0.31 / −0.37 |
| D, **closed loop** | 46 % | +2.17 | 1.02 | 0 | 26 % | 2.62 | +0.17 ± 0.20 / −0.09 | −0.75 | (hike 2.8, ill-set) |
| E, `olk` | 42 % | +1.83 | 2.71 | 1 | 35 % | 2.78 | +0.01 ± 0.05 / −0.15 | −0.52 | +0.17 / −0.19 |
| **E, closed loop** | **41 %** | **+1.99** | **2.37** | **1** | **39 %** | **2.92** | **+0.18 ± 0.15 / +0.07** | **−0.16** | **+0.18 / −0.12 ± 0.56** |
| E, loop, left correction × 0.5 | 41 % | +1.99 | 3.48 | 1 | 18 % | 2.42 | +0.17 ± 0.09 / +0.08 | +0.43 | +0.16 / +0.56 ± 0.42 |
| E, loop, stall filled | 0 % | +0.17 | 2.13 | 2 | 0 % | 1.68 | +0.25 ± 0.06 / +0.40 | −0.20 | +0.25 / +0.37 |
| E, loop, roll 0 / 3 ticks old (right stances only) | — | — | — | — | 38 / 39 % | 2.92 / 2.92 | +0.17 ± 0.15 (both) | −0.10 / −0.24 | +0.17 / −0.12 (both) |
| sag (L 6.4, R 2.9), `olk` | 12 % | +0.96 | 5.97 | 88 | 10 % | 2.14 | +0.27 ± 0.04 / +0.46 | +0.67 | +0.10 / +0.49 |
| sag, closed loop (not pre-committed) | 13 % | +0.95 | 6.01 | 102 | 46 % | 3.29 | +0.53 ± 0.05 / +0.57 | +0.73 | +0.03 / +0.99 |

- `olk` (the kernel on the robot's roll) reproduces Round 8's open-loop rows. D gives −0.34 (Round 8 −0.35), with
  48 % / 9.8 % snaps. E gives +0.01, with 42.4 % / 34.7 % (the gear-compliance replay: +0.01, 42.4 % / 34.7 %). So
  the harness changes nothing but the loop.
- With the loop closed, `grade` needs less trim than the robot learned. Its left lean drops, and its hike at the
  left touchdown is 2.8 deg against the robot's 5.7. That is why its right level comes up to the robot's (2.62
  against 2.59). Round 8 read the stiff plant's right-side shortfall as taking the robot's large left trim at face
  value, and this confirms it.
- No plant tripped the trim's 15 deg abort. Falls: E 1, sag 2, `grade` 0.

**Held out: the replication sessions** (11-13, and 11-16 before 14:15; 68 of 72 runs, left n 326, right n 277),
closed loop:

| | L snaps | L incr | L lean | R snaps | R stall mean | S own (stall / none) | e_td on hike | T L / u |
|---|---|---|---|---|---|---|---|---|
| robot | 50 % | +1.89 | 3.34 | 21 % | 2.49 | +0.33 ± 0.05 / +0.41 | +0.75 | +0.04 / +0.76 |
| D | 43 % | +2.30 | 0.96 | 31 % | 2.68 | +0.29 ± 0.21 / −0.15 | −0.66 | — |
| E | 40 % | +2.10 | 2.22 | 42 % | 2.98 | +0.60 ± 0.14 / +0.36 | −0.08 | +0.55 / +0.05 ± 0.57 |

Pooled over both sets, S own: robot +0.41 ± 0.04, E +0.39 ± 0.11, D +0.23 ± 0.15.

**The frozen-trim walk, in the loop** (evening; ki 0, A = T L 5.2 / T R 3.4, B = 6.8 / 1.2 from the placement on;
`closed_loop_replay.py frozen`). Per degree of held T L, B − A on the same steps (95 % walk-resampled intervals all
within ±0.06, except the sag's):

| per deg of held T L | D (`grade`) | E | sag | Round 8's open-loop guess (D / k 11) |
|---|---|---|---|---|
| the left touchdown's error toward the right foot (`prev_e_td`) | −0.77 | −0.35 | +1.44 [1.33, 1.54] | about −1.0 / +0.1 |
| the right stall steps' `ds_roll_peak` | −0.21 | +0.15 | +0.08 [0.02, 0.15] | −0.2 to −0.3 / +0.1 |
| the left stances' lean (`lean_sim`) | −0.17 | −0.24 | +2.21 [1.89, 2.51] | — |

## Verdict

| pre-committed item | evening | replication (held out) |
|---|---|---|
| 1. S_E ≥ +0.34 and > 0 by 3 SE | **no**: +0.18 ± 0.15 | yes: +0.60 ± 0.14 |
| 2. left kept (≥ 35 %, ≥ +1.4, ≤ 10 false) | yes: 41 %, +1.99, 1 | yes: 40 %, +2.10, 0 |
| 3. right stall mean within 0.6 of the robot | yes: 2.92 against 2.59 | yes: 2.98 against 2.49 |
| reading | **partial** (+0.15 < S < +0.34) | reproduces, by size |
| D in the loop | +0.17 ± 0.20: also partial, so the loop's share is not E's | +0.29 ± 0.21 |

**Closed-loop E does not reproduce the robot's coupling.** The slope's size is reached only on the held-out set and
on the pool. Its sign structure is not the robot's: the left touchdown error falls with the hike instead of rising,
and the slope rides on T L, not on u. "A closed-loop coupling that an open-loop replay can't show" (Round 8) is half
right. Closing the loop moves every plant's slope up by about 0.2-0.5 (D −0.34 → +0.17, E +0.01 → +0.18 on the
evening). The robot's part, the lean the trim answers but does not remove, appears only on a plant whose lean grows
with the trim (the sag), and that plant tips falsely in the loop as it did open loop. *Inferred:* the term is a left
side whose lean at the touchdown grows with the hip trim, without the sag's preload release that tips the late
stances. Nothing here identifies it.

## What this changes

- **For #259:** no plant term and no default changed. The open item narrows. The right-stance slope is not a
  harness artefact, and closing the loop does not give the robot's sign of the hike–lean coupling on D or E. It
  needs a left side that leans more at the touchdown under more trim (sag-like in that respect) but does not release
  into tips. E (`L_hip=10.3,L_ankle=11.3`) stays the best plant for the left side and the right level, in the loop
  as open loop. It does not explain the slope.
- **For #297: the frozen-trim walk is still needed, and it is now the deciding run.** Its sharpest readout is no
  longer the right roll but the left touchdown's error per degree of held T L:
  - D-like −0.77, E-like −0.35, sag-like +1.44 deg per deg. Over the arms' 1.6 deg that is −1.2, −0.6 and
    +2.3 deg. With the 11-27 record's SE of about 0.27 deg on the difference of the means, D and E are 2.5 SE
    apart (not the 4-6 SE Round 8's open-loop pairs gave), and either is about 10 SE from the sag-like value.
  - The left lean per degree separates the same way (D −0.17, E −0.24, sag +2.2 deg per deg).
  - The right stall steps' roll separates D (−0.21) from E (+0.15) by about 2.3 SE, but not E from the sag (+0.08).
  - **What it predicts, if the robot keeps its observational coupling (e_td rising +0.73 with the hike):** a
    positive left touchdown error per degree of held T L. That would put the robot on the sag side of the coupling,
    and the missing term would be a give that grows with the trim. A negative value (−0.35 or below) would mean the
    observational +0.73 is the trim answering a lean from elsewhere, and E stands.
  - Run it after the re-baseline march, as before. The new left yoke is still the confound.
- **For grading and training:** nothing changes. `closed_loop_replay.py` is a study tool. `trim_compliance.py` gains
  an "own hike" line, which repeats the old one on open-loop rows.

## Data and method, verified against inferred

- Verified:
  - the kernel against the record (`check`, above);
  - the `olk` control against Round 8's open-loop numbers;
  - every number in the tables (`trim_compliance.py`, `closed_loop_replay.py frozen`);
  - the roll-lag insensitivity (0 / 1 / 3 ticks).
- Inferred:
  - that the robot's coupling is a left-side give growing with the trim (from the sign pattern; no plant without
    false tips has it);
  - the frozen-walk SE (scaled from the 11-27 record's spread, not from a closed-loop noise model).
- Not modelled: the lift gate's own decisions (it held on 0 of 1466 evening steps on the robot; the plant's
  roll rate before each lift-off is in `gate_rate_sim`); the IMU's fusion lag beyond one tick.
- Each plant-mode pass over the 131 evening runs, both sides, took about 1.5 min on 8 processes (memory under 15 GB).

```bash
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1 MUJOCO_GL=disabled
make -C firmware/host sil          # libctrl_sil.so (sil_trim_*)
cd experiments/roll-balance
python tip_causes.py extract --day 20261116 --day 20261113
EV="--day 20261116 --from 1415 --to 2010"; RP="--day 20261113 --day 20261116 --from 0000 --to 1414"
E="E=grade+x_ser_L_hip=10.3,x_ser_L_ank=11.3"; SAG="sag=grade+sag_L=6.4,sag_R=2.9"
python closed_loop_replay.py check $EV
python closed_loop_replay.py run $EV --plants "grade=grade;$E" --modes olk,cl --workers 8 --name ev_cl
python closed_loop_replay.py run $EV --plants "$E" --modes cl_fill,cl_c0.5@L,frzA,frzB --workers 8 --name ev_br
python closed_loop_replay.py run $EV --plants "grade=grade;$SAG" --modes frzA,frzB --workers 8 --name ev_frzD
python closed_loop_replay.py run $EV --plants "$SAG" --modes cl,olk --workers 8 --name ev_sag
python closed_loop_replay.py run $EV --side R --plants "$E" --modes cl_lag0,cl_lag3 --workers 8 --name ev_lag
python closed_loop_replay.py run $RP --plants "grade=grade;$E" --modes cl --workers 8 --name rp_cl
python trim_compliance.py results/closed_loop/ev_cl.csv results/closed_loop/ev_br.csv   # (and each CSV alone)
python trim_compliance.py results/closed_loop/ev_cl.csv results/closed_loop/rp_cl.csv   # pooled
python closed_loop_replay.py frozen results/closed_loop/ev_br.csv results/closed_loop/ev_frzD.csv --plants grade,E,sag
```
