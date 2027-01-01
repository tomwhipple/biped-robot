# The kneeling get-up in the firmware (2026-12-31)

*#454, #137. Profile `v6arkneel`, around the recording `sim/getup_ref_v6ar_fwdk_*.npz`. Simulation only: nothing here
has run on the robot.*

**Result.** The firmware can play the second motion of the forward get-up, in which the hips fold over bent knees
first. With its own servo goals driving the plant, both students graded here stand **8/8 from the back and 8/8 from the
front**, as in Python.

**The profile holds KZ_s1**, the student chosen on six seeds
([the ledger](getup-campaign-2026-10.md), "Night of 2026-12-30"). It is the image for the robot's first get-up
([session plan](../session-plan.md#5-the-first-get-up)). Its known weak spot: with 1 kg extra on the torso the guard
stops 7 of its 10 get-ups from the back that would have stood ([below](#the-guard)).

`v6ar` is unchanged and is the fallback. It keeps the older motion, and its generated headers are byte-identical.

| student | run | correction |
|---|---|---|
| KR | `robot_getup_x9k_kneel_r05` | 0.05 rad |
| KR_s1 | `robot_getup_x9k_kneel_r05_s1` | 0.05 rad |
| KZ | `robot_getup_x10k_kneel_z` | 0.15 rad |
| KZ_s1 | `robot_getup_x10k_kneel_z_s1` | 0.15 rad |
| KRZ_s1 | `robot_getup_x11k_kneel_r05z_s1` | 0.05 rad |

Each stands for its `_s128r24an3` student.

## Using it

- **Grade a student:** `eval_precision.py --run-name <student> --sil`. No deploy is needed. The harness finds the
  profile that plays the run's recording and runs the student's weights and its own residual in it.
- **Put a student in the image:** `make deploy RUN=<student> POLICY=v6arkneel`, then
  `make firmware POLICY=v6arkneel`.

The recording, its length, the frame a start on the front begins at (493 of 2523) and the residual are generated from
the run's config and recording. No firmware source on the robot changed for this profile.

**What is refused.** In the SIL: a run whose recording the profile does not play, a residual other than the one in
use, a run whose reference was not held, and a library built for the profile's previous run. At a deploy: a recording
that is not a forward get-up that starts on the back and rolls onto its front.

## Through the firmware's own goals

`sim/sil/test_sil_getup.py`, 8 seeds a cell unless noted.

| variant | KR_s1 back / front | KZ_s1 back / front |
|---|---|---|
| firmware | 8/8, 8/8 | 8/8, 8/8 |
| Python | 8/8, 8/8 | 8/8, 8/8 |
| firmware + takeover ramp, heading 2.0 rad | 8/8, 8/8 | 8/8, 8/8 |
| + takeover ramp, heading −2.5 rad, measured servo chain | 8/8, 8/8 | 8/8, 8/8 |
| + takeover ramp, factory servo chain | 8/8, 8/8 | 8/8, 8/8 |
| 30 N pushes, 32 seeds, firmware | 26/32, 24/32 | 23/32, 25/32 |
| 30 N pushes, 32 seeds, Python | 27/32, 23/32 | 23/32, 23/32 |
| told it lies on its other side | 0/3, 0/3 | 0/3, 0/3 |
| no recording, the action over the full range | 0/3, 0/3 | not run |
| all torque lost at 5 s | 0/8, 0/8 | 0/8, 0/8 |

With KZ_s1 deployed to the profile, the first, third, fourth and fifth rows were run again on its own build: 8/8 and
8/8 in each.

KR, KZ and KRZ_s1 also stand 8/8 and 8/8, with the ramp and heading 2.0 rad. It counts as standing after 47.6 s
from the back and 38.1 s from the front.

**Same goals.** On the same observations the firmware's goals equal the env's to 1 servo tick over the whole get-up,
from both sides, for this profile and for `v6ar`.

## The guard

Its limits are those of [the older motion](2026-12-29-getup-firmware.md#the-guard) and were **not changed**. They were
replayed over Python get-ups of both students: the same 44 conditions, both starts, 8 seeds, 704 get-ups each. Four
conditions were then run with 32 seeds, on the older motion's student (`x4k`) too.

**Joints not following (4 joints past 30° for 1 s).** It stopped none that stood. The highest level is 12.5° (KR_s1)
and 12.8° (KZ_s1), so the limit is 2.3 times that.

**Off the reference (45° for 1 s).** From the front there is ample margin: at most 27°. **From the back it stops some
get-ups that would have stood**, on both motions. The older record saw none because its 8 seeds held no such case.

| from the back, 32 seeds | KR_s1 | KZ_s1 | x4k (older motion) |
|---|---|---|---|
| nominal: farthest from the recording | 42.6° | 46.2° | 48.9° |
| nominal: stopped of those that stood | 0 of 32 | 0 of 32 | 0 of 32 |
| calibration offsets up to 4°: stopped | 0 of 32 | 0 of 32 | 0 of 31 |
| the worst mixture (`bench_worse`): stopped | **2 of 32** | 0 of 31 | 0 of 31 |
| 1 kg on the torso: stopped | **1 of 1** | **7 of 10** | **9 of 9** |

They are all the same event. The robot is late in the roll off its back: it leaves the recording 6.2 s in (6.8 s on
the older motion), and the guard trips 1 s later. Even the nominal get-up lags by more than 40° there for a moment.

**Why the limit stays.** A longer hold is the obvious remedy, but it does not clear all of them. With 1.5 s, 1 of 32
(KR_s1, worst mixture) and 2 of 10 (KZ_s1, 1 kg) are still stopped. Failures are caught 0.5 s later, and one of
KZ_s1's 26 s later. A wrong stop here comes while the robot is still rolling on the floor, so it has no height to fall from. The choice is open. If the first get-ups on the robot trip during the roll, 1.5 s is the first thing
to try. The limits are shared, so changing them changes the `v6ar` image too.

One of the 128 pushed firmware get-ups (KR_s1, back) was stopped by this rule where the Python one stood.

**Torque lost.** With all torque gone before standing, 168 get-ups per student, every one is stopped. The first rule
acts after 3.1 s (KR_s1) and 3.7 s (KZ_s1) in the median, 7.2 and 7.5 s at worst. Through the firmware, torque lost at
5 s is stopped at 7.3 s on the back and 10.7 s on the front, by the joint rule.

## The image

| build | bytes | app partition free | static DRAM left |
|---|---|---|---|
| `make firmware POLICY=v6arkneel` | 1,381,520 | 56 % | 19,768 B |
| `make firmware POLICY=v6arkneel POWER_LITE=1` | 1,396,880 | 56 % | 19,584 B |

With KZ_s1. The static DRAM is the same as with `v6ar`. The pre-push hook builds the second one and fails it under 8 KB
(`make firmware-v6arkneel-powerlite`).

## Open

- What the older motion's record lists [before the robot](2026-12-29-getup-firmware.md#before-the-robot) holds here too.
- A student's phase: the Python referee gives a get-up policy phase 0 in the newest frame, where training and the
  firmware give the real one. Under pushes the two differ by at most two of 32. The Python row above uses the real
  phase.
- The start on the front uses the referee's heading (about 0 rad). In training the recording has about −2.6 rad at
  that frame. The older motion has the same difference, and both stand.
