# Why walking students fall on the open floor (2027-01-01)

*#137 (addendum of 2026-12-31), #417. Simulation only, on the CPU referee with the measured servo chain. Tools:
`sim/walk_v9_openfloor.py` (new) and `sim/walk_v9_onset.py`.*

**Result.** The falls come from one kind of body draw: the **zero errors of the roll joints splay the feet**. Side-to-side
sway then grows over the strides, a swing foot is dragged, and the robot turns and tips over.

- **Shown:** with the hip-roll and ankle-roll zero errors set to 0, and nothing else changed, 22 falls in 114 episodes
  become 0.
- **Shown:** the policy's correction amplifies the sway. At half the correction the 22 become 3.
- **Likely, not shown:** R7's students tolerate splay because they were *trained* on `analytic3`. R12 and R19 are R7's
  recipe with only the controller changed (`analytic6`, `analytic7`), and both lose that tolerance. With little splay,
  every arm falls equally seldom.
- **Ruled out:** the new body, the newer training code, distillation, the 0.4 m/s command, a command change, saturation.

**For training:** keep `--walk-ref analytic3` in training and run the student under `analytic7`, which is what R7 does
now. No replacement for R7 seed 84 d1 comes out of R19.

## The counts in the addendum

They come from the same cards and the same draws, so they can be compared. They overstate the evidence in two ways:

- **Each fall is often counted twice.** `push_gauntlet` and `line_1m` use the same draws, commands and shoves until the
  1 m line is crossed. R19's 15 falls are 8 student-and-draw pairs.
- **Students of one teacher fall together.** The unit is the teacher seed, not the episode.

Replaying R19 seed 84 gave the saved cards' counts exactly. Below, `push_gauntlet` only, three students per teacher
seed. "Card" is the cards' 128 draws; "fresh" is the next 128, which no one had looked at.

| arm | trained on | graded on | card | fresh | falls per teacher seed (both) |
|---|---|---|---|---|---|
| R7 | `analytic3` | `analytic7` | 5/2304 (0.22 %) | 8/2304 (0.35 %) | 1, 0, 0, 4, 2, 6 |
| R12 | `analytic6` | `analytic7` | 11/1152 (0.95 %) | 7/384 | 13, 3\*, 2\* |
| R17 | `analytic3`, wider foot-off sag | `analytic7` | 18/2304 (0.78 %) | 9/1152 (0.78 %) | 8, 13, 0, 0\*, 3\*, 3\* |
| R19 | `analytic7` | `analytic7` | 13/1152 (1.13 %) | 11/1152 (0.95 %) | 12, 5, 7 |
| R18 | v10r recording | v10r | 8/1152 (0.69 %) | – | 7\*, 1\*, 0\* |
| R20 | v10r, pitch 0.075 rad | v10r | 22/2304 (0.95 %) | – | 6\*, 1\*, 3\*, 1\*, 6\*, 5\* |
| zero action | – | `analytic7` / v10r | 5/128 / 4/128 | – | |

\* card draws only. R18's seeds 84 and 85 are from the saved cards.

**Is it chance?** Probably not. Shuffling teacher seeds between arms gives p = 0.024 for R19 against R7 and 0.027 for
R20. R19's rate held on the fresh draws. R7's seeds 87–89 fall more than its seeds 84–86 (12 against 1), so the
addendum's 3 in 1536 flattered the recipe. **R20 does it too**, at R19's rate.

## When and how they fall

- **Which draws:** the same few. 224 of the 256 draws never fell in any arm. Seed 6407 fell in 11 of 75 students, 6507
  in 9, and 23507 in 7 of 35.
- **When:** in steady walking, median 8.7 s (4.5 to 14 s). Only 3 of 97 came before 5 s. No start, stop or command
  change precedes them.
- **Which way:** 68 to the side, 20 back, 9 forward.
- **The seconds before** (traces of seeds 8007, 6407 and 1307): the roll sway grows from stride to stride, the torso
  leans too far over one foot, and the other foot starts its swing still loaded. It drags, the robot yaws 80–100° in
  about 0.5 s, and it tips.
- **Over all falls traced by then (77):** 50 had a dragged swing (foot never 3 mm up) in the last 2.5 s. Roll sway was
  4.1° (standard deviation) in falling episodes and 1.7° in the others.

## The cause: splayed roll zeros

Every joint's zero is drawn within ±2°. **Splay** is (left − right hip-roll zero) + (left − right ankle-roll zero). It
was the best predictor of falling among 45 draw quantities (rank correlation 0.33). I found it on the card draws;
on the fresh draws R19 fell 0/801 below 1°, 5/171 at 1–2.5° and 6/180 above.

**One change at a time**, six falling students on 19 draws chosen *because* they fall (114 episodes). Any small change
reshuffles these falls, so the fair baseline is the noise row, not the first.

| changed | falls | roll sway, median | dragged swings |
|---|---|---|---|
| nothing | 22 | 3.9° | 36 % |
| noise of 0.02 on the action, three streams | 15, 17, 11 | 3.8–4.0° | 35–36 % |
| **hip-roll and ankle-roll zeros → 0** | **0** | 1.9° | 10 % |
| all zeros → 0 | 0 | 1.6° | 3 % |
| **correction × 0.5** | **3** | 2.2° | 8 % |
| hip-pitch, knee and ankle-pitch zeros → 0 | 9 | 2.2° | 18 % |
| centre of mass → nominal | 9 | 3.6° | 35 % |
| no shoves | 14 | 3.9° | 34 % |
| hip-yaw zeros → 0 | 16 | 3.6° | 34 % |
| foot-off sag → nominal | 16 | 3.6° | 32 % |
| servos → nominal | 19 | 3.7° | 31 % |
| correction × 0 (controller alone) | 18 | 2.3° | 3 % |

- The last row is the same 3 falls counted for each of six students. The controller alone also falls on these draws,
  without the large sway, so **a full-size policy correction is not simply bad**: it rescues some draws and loses others.
- On unselected fresh draws, half the correction gave 1/384 falls against 4/384 for the same three students. That
  agrees, but is too few to show it. What half the correction costs elsewhere (turning, the lab world) was not measured.

## Why R7 falls less

The arms differ only where splay is large (card and fresh draws together):

| splay | R7 | R12 | R17 | R19 | R20 |
|---|---|---|---|---|---|
| below 1° | 6/3042 (0.2 %) | 3/987 (0.3 %) | 7/2241 (0.3 %) | 2/1521 (0.1 %) | 2/1440 (0.1 %) |
| 1–2.5° | 4/792 (0.5 %) | 2/282 (0.7 %) | 8/621 (1.3 %) | 6/396 (1.5 %) | 2/450 (0.4 %) |
| **above 2.5°** | **3/774 (0.4 %)** | **13/267 (4.9 %)** | 12/594 (2.0 %) | **16/387 (4.1 %)** | **18/414 (4.3 %)** |

Above 2.5°, five of R7's six teacher seeds never fell. By teacher seed, p = 0.024 for R19, 0.003 for R20 and 0.014 for
R12 with R19. I chose this split after seeing the data, so read these as strong hints.

**What changed in training.** Apart from options that are off, `config.json` differs from R7's only in `walk_ref` for
R12 and R19. R12 was trained in December on R7's body, which rules out newer code as the common cause. So the training
controller is the leading explanation. Two things keep it from being shown:

- R17 kept `analytic3` and sits between, mostly through two of its six teacher seeds. Its foot-off sag range is wider
  and it trained on the new body. So the controller is not the only way to lose the tolerance.
- I do not know the mechanism. `analytic6` and `analytic7` calibrate out the *pitch* lean that zero errors cause.
  Perhaps a policy trained without that help learns to cope with zero errors in general. This is untested.

## Ruled out

| candidate | test | result |
|---|---|---|
| the student disagrees with the controller | R19 students on `analytic3` | worse: 10 and 8 of 128 |
| distillation | R19's teachers | they fall too: 4, 0, 2 of 128. R7's seed 84–86 teachers: 0, 0, 0 |
| the new body (#453 screws) | two R19 students on R7's body | 4 and 4 of 128; on their own 4 and 3 |
| the command (0.4 m/s; trained to 0.24) | policy shown 0.24; walked at 0.24; at 0.15 | 6, 6 and 7 falls, against 10 |
| saturation of the correction | share of ticks at the limit | 0 % |
| the legs touching | contact between them | in 3 of 77 falls |

## What to do

1. **Training: keep `analytic3` in training, `analytic7` at run time.** This needs no new job.
2. **If a run must train on another controller** (v10r, as R18 and R20), make one change: draw large roll splay more
   often, as R11's `--zero-offset-rock-*` options do for pitch. The option does not exist yet for the roll joints, and
   the idea is untested. A stand calibration of the roll joints in the controller is the alternative.
3. **Grading:** count one open-floor card, not two; use 256 draws; compare teacher seeds, not episodes. Report the
   draws above 2.5° of splay separately, since that is where the arms differ.
4. **On the robot:** set the hip-roll and ankle-roll zeros with care. Splay below 1° makes these falls rare in every arm.

## Limits

- R12's fresh draws cover seed 84 only (the run was stopped for time). R18 and R20 have no fresh draws.
- R18 and R20 were graded under v10r, the others under `analytic7`.
- The one-change tests pool three R19 students and one each of R12, R17 and R20, on draws selected for falling.

## Re-running

The run directories must be linked into `sim/runs/`, and `build/v6` built. Run from the worktree root with
`export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1`; the cell grammar is in the script's header.

```bash
P="nice -n 10 .venv/bin/python sim/walk_v9_openfloor.py"
# the card's draws, then the fresh ones
$P run card.jsonl  r19_labc{,_s1,_s2}_s128r24{,d1,d2} r7_labc{,_s1,_s2,_s3,_s4,_s5}_s128r24{,d1,d2}@a7
$P run fresh.jsonl r19_labc{,_s1,_s2}_s128r24{,d1,d2} r7_labc{,_s1,_s2,_s3,_s4,_s5}_s128r24{,d1,d2}@a7 --i0 128
# one change, on draws that fall
S=6407,6507,3807,6007,8207,4707,8007,1307
$P run one.jsonl r19_labc_s128r24d2{,+noise=0.02:1,+scale=0.5,+set:zero_j=hip_roll.and.ankle_roll} --seeds $S
$P table card.jsonl fresh.jsonl one.jsonl
```
