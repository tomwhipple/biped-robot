# The flail guard's pose criterion during the closing step of a stop (2026-12-28, #266)

**Result.** A normal closing step holds a written target more than 15° off the stand for 0.3–0.4 s, which is the
`pose` criterion's own 0.3 s hold, so where in the gait a stop lands decides whether it trips. The firmware has a
bench setting, `flail stopgrace <ms>`, that makes `pose` alone wait for the coasting gait clock, for at most that
long. It is **off (0) at every boot**: a robot session decides. 600 ms is the value to try at a 0.75 Hz gait.

## What the guard compares

On every armed tick at the stand command (after the 1 s takeover ramp): each joint's *written* target (after the
shaper, ramp, trim and limiter) against the trained stand pose, joint zero. One joint past 15° on 16 ticks in a row
(300 ms from the first) trips it. It does not look at the measured joints, the body or the gait clock.

The stand gate opens on the first tick the slewed command is inside the stand band. The clock then coasts to the
stand phase (`standclock coast`), up to one full cycle, and the policy, which reads that clock, finishes the swing.

A pose trip within 2 s of a walk command does not hold the robot. It uses up the run's one walk recovery: the command
is latched to the stand until the next arm (it already is the stand), and rate, chatter and pose are not judged for
2 s. So a false trip at a stop gains nothing, ends the walking and switches off two real criteria for 2 s.

## Evidence

**Simulation** (`stop_guard.py sim`: the 15 IL students of 2026-12-25, 8 seeds, plant D, 0.75 Hz; 480 stops, no
falls). It reproduces that day's `grade.py` counts exactly. The firmware's own count is lower: `grade.py` trips one
tick early (15 ticks where the firmware needs 16), and these runs end within a tick or two of the line.

| stop | longest run over 15° (median / max) | clock at the stand phase | pose trips, `grade.py` | pose trips, firmware rule | with 600 ms |
|---|---|---|---|---|---|
| one stride | 0.16 / 0.32 s | +1.32 s | 1 | 1 | 0 |
| one stride, slew 0.5, 0.4, 1.5 | 0.32 / 0.36 s | +0.92 s | 72 | 62 | 0 |
| walk 0.3 → stop | 0.26 / 0.40 s | +0.32 s | 33 | 27 | 0 |
| walk 0.3 → stop, slew | 0.24 / 0.34 s | +1.16 s | 41 | 10 | 0 |

(of 120 each; no other criterion trips under the firmware's limits)

**The robot** (`stop_guard.py real`, every flight record in `hw_sessions/` with a walk that ends in a stand: ten stops,
2026-11-06 to 11-11).

- The two policies' closing steps are over 15° for 3–15 ticks (omni5) and 15, 19 and 20 ticks (prec16, knee
  47–56°, until +0.46 … +0.50 s, with the clock arriving at +0.46 … +0.48 s). The 19- and 20-tick stops trip `pose` on their own;
  on the day a rate trip during the walk had already paused the guard. Neither trips with 600 ms.
- Two stops went wrong for real: the targets left the stand again at +1.16 s (tilt 40°) and at +1.34 s (`pose` held
  it, 2026-11-06 22:23Z). The clock had arrived long before, so the grace was over: the trips are on the same tick at
  0, 600 and 1000 ms. That is why the grace ends with the clock and is capped at 1000 ms.

**The policy broken at the stop** (`stop_guard.py faults`, 5 students, 8 seeds, walk → stop with the slew; 600 ms
against none).

| fault from the stop on | effect of 600 ms |
|---|---|
| action frozen at five points of the stop | the 63 trips a frozen target causes all stay, first trip and hold at most 0.34 s later; two trips of a normal closing step before the freeze go |
| 2 Hz swing on every joint | the same number of holds, at most 0.02 s later |
| loop gain × 3 (all 40 fall) | 30 holds before the fall instead of 33; in the other three the rate trip comes first and recovers |
| loop gain × 2 (25 of 40 fall) | 17 holds in the 8 s run instead of 27; the first pose trip comes at about +1.1 s instead of +0.34 s |

Rate, tilt and chatter are judged on every tick of the grace. One coupling had to be closed: without the pose trip
the run's recovery is unspent, so a real tip-over's tilt trip would recover instead of holding. A pose run that would
have tripped is therefore remembered, and a later tilt trip holds at once, as it does today.

## What it costs, and what is not known

- A policy that is wrong in `pose` alone just after a stop is caught later: by at most the grace when the target
  stays out, and by up to 0.94 s in the × 2 gain case, where it swings back and forth.
- The replay is open loop, and the faults are invented. The robot data is ten stops of two old policies at 1.5 and
  0.75 Hz, none with the slew.
- The closing step is as long as the gait is slow. At 0.4–0.5 Hz it may outlast 600 ms: run `stop_guard.py sim`
  with `RUNS=` on the policy to be deployed before choosing a value.
- It does nothing with `standclock run` (the boot state) or `freeze`: there is no step end to wait for.

**On the robot:** `standclock coast`, `flail stopgrace 600` (tether; lost at a reboot), then stops as in #362. Read
the pose trips and the over-15° runs from the flight record with `stop_guard.py real`.

## A dithering stick (2026-12-29)

As first built, one tick of walk refilled the whole grace, so a stick dithering between walk and stand every
700 ms kept `pose` from ever tripping. Walking now pays the grace back ms for ms: a walk as long as the grace earns
all of it, a tick does not. The single stops graded above come after longer walks and are judged as before. Pinned by
`test_flailguard` and `tests/test_stop_pose_guard.py`.
