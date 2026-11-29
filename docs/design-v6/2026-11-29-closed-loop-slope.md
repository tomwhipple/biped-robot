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

## Results

*(to be filled from the runs)*

## Verdict

*(to be filled)*

## What this changes

*(to be filled)*
