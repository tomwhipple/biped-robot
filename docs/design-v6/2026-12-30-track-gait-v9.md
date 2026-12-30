# The track gait on the torso v9 body: what the first march should use (2026-12-30)

**Question.** The dwell gait of `track_host.py` walked the legs-only robot in November. Which sway amplitude, roll-trim
seeds, lift and timing should the rebuilt robot (torso v9, head, folded arms) start with? Issue #362, session 3 of the
session plan. Everything here is simulation on the CPU; nothing ran on the robot.

## Answer

- **Do not use the November values.** With `--amp 1.3,1.3 --ankle-ff 2,2` the v9 body falls outward in the first weight
  shift, with both feet still down, in 34 of 34 cases, at T 4 and at T 6. The body's centre of mass is 81 mm higher and
  moves 49 mm per unit of amplitude (legs only: 40), and the old stop rule never sees this fall: it reads the leans the
  firmware reports per single support.
- **Use `--amp 0.75,0.75 --ankle-ff 3,3 --seed 3,3 --h 0.012 --shift-s 2.0`** with a slow raise. No case of the
  robustness set falls. One case does not walk (below).
- **T 4 as scheduled (4.0 s a step) is not recommended.** With the new amplitude, lift and
  feed-forward it does not fall either, but 6 of 34 cases leave a foot on the floor. The step that holds is **4.5 s** (4.8 s with the 0.3 s touchdown pause).
- **The window is narrow and one-sided.** Above it (0.85) two of the three models of the robot's roll yield fall
  outward, which nothing catches. Below it (0.65) the body leans back onto the foot that should lift: in place, that is no
  fall. So approach from below, in the march only. Walking forward at 0.65 to 0.70 can fall, over the dragged foot.
- `--td-pause 0.3` or none makes no difference here, with or without the firmware's 115 ms loop stall. A stall in the raise,
  as `--polls-in-ss` places it, does not fall either (32 of 34 walked, 2 contained).

## The settings

All have amplitude 0.75, ankle feed-forward 3, seed 3, lift 12 mm, shift 2.0 s, lower 0.5 s.

| gait | rest of the setting | step |
|---|---|---|
| march, slow | `--T 6 --raise-s 2.2` | 6.5 s |
| march | `--T 4 --settle 0.3 --ss-s 2.2 --raise-s 1.5` | 4.5 s |
| forward 40 mm, 8 steps | as the march, `--ahead 1 --swing-tilt 3`, `--td-pause 0.3` or none | 4.8 / 4.5 s |

**Margins.** The margin is the angle the body can still roll about an edge of the stance sole before its capture point is
past that edge, the smallest over the run (`sil_gait.Margins`). 34 cases each. "Contained" cases leave a foot on the
floor and do not fall. "Worst" is over all 34 cases, except inward: there it is over the cases that walked.

| gait | walked | fell | contained | outward: nominal / worst | inward: nominal / worst | reported lean in / out, cases that walked |
|---|---|---|---|---|---|---|
| march 6.5 s | 33 | 0 | 1 | 6.5 / 1.0 | 2.9 / 0.0 | ≤ 3.2 / ≤ 3.7 |
| march 4.5 s | 32 | 0 | 2 | 5.6 / 2.0 | 1.1 / −1.4 | ≤ 3.4 / ≤ 4.6 |
| forward 20 mm, pause | 32 | 0 | 2 | 5.6 / 1.6 | 0.9 / −1.4 | ≤ 3.4 / ≤ 4.9 |
| forward 40 mm, pause | 33 | 0 | 1 | 5.9 / 1.8 | 1.0 / −7.8 | ≤ 3.9 / ≤ 4.2 |
| forward 40 mm, no pause | 33 | 0 | 1 | 5.9 / 1.8 | 0.9 / −7.4 | ≤ 3.5 / ≤ 4.1 |
| forward 40 mm with the 115 ms stall, either | 33 | 0 | 1 | 5.9 / 1.8 | 0.9 / −7.8 | ≤ 3.9 / ≤ 4.2 |

A negative inward margin on a case that walked is a body that rocked back over the lifted foot's side and was caught
when that foot landed. The worst outward case is always the `play` model. The nominal case reports leans of 1.3 to 2.2° in and
1.3 to 3.1° out on every step.

**The amplitude ladder** (feed-forward 3; the march over 34 cases, or over 5: nominal, play, inset, sag 1.5/1.5 and 9.6/9.6):

| amplitude | march 6.5 s | march 4.5 s | forward 40 mm |
|---|---|---|---|
| 0.65 | 0 of 34 fall, 5 contained | 0 of 34, 5 contained | **4 of 34 fall**, 3 contained |
| 0.70 | 0 of 34, 3 contained | 0 of 34, 4 contained | **2 of 34 fall**, 2 contained |
| **0.75** | 0 of 34, 1 contained | 0 of 34, 2 contained | 0 of 34, 1 contained |
| 0.80 | **2 of 5 fall** | 0 of 34, 1 contained | **1 of 34 falls** |
| 0.85 | **2 of 5 fall** | **2 of 5 fall** | not run |
| 1.0 | not run | **3 of 5 fall** | not run |

**What moved the result:** a slow raise first, then a lower lift (12 for 22 mm), then moving support from the amplitude to
the ankle feed-forward, which only acts in single support, then the longer shift. The seeds (0 to 6) hardly matter.
The two-stage shift (`--k-ds`) was no better than the feed-forward. `--pre-hike` ended every run in the lift gate's
timeout.

**The case that does not walk: the `inset` sole.** In this model the right foot carries no load on its inner 12 mm. The body
leans 6 to 10° toward the left foot in every right stance and the left foot does not lift. Right amplitudes up to 0.95 and
right feed-forward up to 5 did not cure it; past that it goes over outward. If the robot does this, change the foot
(play in the ankle roll, sole, zero) and not the gait.

## The robustness set

`track_gait_v9.ROBUST`: one thing off nominal at a time. Nominal is the foot-off sag 6.4° left, 2.9° right. The others: the
two older models of the same roll yield (`play`, `inset`); the sag at 1.5 and 9.6° in all four side combinations; torso
mass ±25 %; centre of mass ±15 mm sideways and fore-aft; friction 0.3 and 0.8; a zero error of ±2° on each hip roll, ankle
roll, ankle and hip pitch, and on both ankles; 60 ms more loop delay. The arms are held at shoulder −15°, elbow −95°.

## How far to trust it

The old plant is unchanged: four legs-only runs give byte-identical results before and after the port. About 120 of
the November walks were then replayed on the legs-only plant from their logs (`track_gait_v9.py validate`):

- **Reported leans.** On steps that did not tip, simulator minus robot, per walk and side: toward the swing foot −0.2 to
  +0.1° (rms 0.6 to 0.9); **outward −1.0 to −1.5°** (rms 1.5 to 1.8). The simulator reads too little outward lean.
- **What held, held.** The walks at 1.3, feed-forward 2, T 4 to 5 are clean in both, apart from a few left tips on the sag
  plant. The threshold is right too: the simulated legs body leans inward from 1.2 down, the robot did below 1.25 to 1.30.
- **Outward limit.** The simulated legs body falls outward from 1.5. The robot did once at 1.35. **So the simulator is
  about 0.1 to 0.15 too generous in amplitude, on the side that falls.**
- **Not reproduced:** the robot's right-stance tips (T 3.4, sidesteps right, some first steps). The sag plant tips left.

Read for the v9 body: nominal and most cases keep 4 to 6° outward, which covers that error. The `play` and
left-ankle-zero cases (1 to 3°) do not clearly cover it: a robot like those could fall outward at 0.75. That is
the reason to start at 0.65.

## What it cannot tell

- Nothing here was compared with the v9 robot; no walk of it exists. The nominal sag was fitted on the legs-only robot, and
  how it scales with the 1 kg heavier body is an assumption (the 9.6° cases cover a scaling by weight).
- Which of the three models the robot is. The first march shows it: a lean toward the swing foot over 6° in every right
  stance is `inset`; an outward lean that grows step by step on the left foot is `play`.
- Two things wrong at once. A hip-roll zero error of 2° alone is worth about 0.2 of amplitude, as much as the whole window,
  so two of them need not hold.
- Heading: the simulated runs have no heading hold and turn 10 to 20° over a walk.
- Cables, the tether's pull, servo heating. The stance hip roll peaks at 1.5 N m in single support.

## Again

    python experiments/roll-balance/track_gait_v9.py validate
    python experiments/roll-balance/track_gait_v9.py sweep --T 6 --amps 0.75 --ffs 3 --seeds 3 --hs 0.012 --shift-ss 2.0 --raise-ss 2.2 --lower-ss 0.5
    python experiments/roll-balance/track_gait_v9.py sweep --T 4 --amps 0.75 --ffs 3 --seeds 3 --hs 0.012 --shift-ss 2.0 --settles 0.3 --ss-ss 2.2 --raise-ss 1.5 --lower-ss 0.5 --dir fwd --stride 40 --tilts 3 --steps 8 --td-pauses 0.3

A sweep over the 34 cases takes about 20 s on 8 processes. `validate` needs the November logs, which are on mira only.
