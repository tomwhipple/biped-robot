# The CoM was wrong wherever the masses were changed after the compile (2026-12-22)

MuJoCo and MuJoCo Warp compute `data.subtree_com` as Σ m·x divided by the model's `body_subtreemass`. The compiler
derives that field once. Our mass randomisation, and the card's robot plant, rewrote `body_mass` without it. The CoM
therefore came out as r × the true CoM, about the **world origin**, with r = actual mass / compiled mass.

The checks below are short single-process CPU runs (Warp on its CPU device, through the `mjx` path the trainer uses).

## Per engine

64 mass draws at each recipe's ranges; horizontal CoM error, median / p95, by distance from the world origin.

| engine | wrong? | legs (torso ±40 %), 0 / 1 / 3 m | v9 (torso ±25 %), 0 / 1 / 3 m |
|---|---|---|---|
| CPU MuJoCo | **yes** | 0.2 / 60 / 179 mm; p95 0.8 / 125 / 373 | 0.3 / 61 / 183 mm; p95 0.8 / 115 / 345 |
| Warp | **yes** | the same to every printed digit | the same |
| MJX, jax pipeline | no | < 0.001 mm: it sums `body_mass` itself | < 0.001 mm |

The height is off by 15 mm (legs) and 20 mm (v9) at the median, wherever the robot is. r has a standard deviation of
0.07 in both recipes.

## The dynamics

**The stale CoM does not change them.** It is only the point `cdof`, `cvel` and `cinert` are taken about, and it
cancels. `qacc` with and without the refresh agrees to 1e-15 (CPU), 3e-7 (Warp, float32) and exactly (jax). In a 4 s
referee walk the joint positions agree to 2e-10. In Warp, float32 rounding grows through the contacts to 1–14 mm or
mrad within 1–2 s in the worst of 8 envs, so a repeated run is not bit-identical.

**`body_invweight0` and `dof_invweight0` are stale too, in all three engines, and that does change them.** They set the
softness of contacts, joint limits and friction loss, and stay at the compiled masses (median error 5 % / 0.5 %, p95
15 % / 15 % on the legs body). Refreshing them moves `qacc` by 0.1 % at the median (0.6 % at most) and joint positions
by up to 10 mm or mrad after 1 s on the CPU. It is a slightly different contact softness, not a wrong mass. It is
**left alone**: a refresh would change the plant of every recipe. `dof_M0` and `actuator_acc0` are stale as well;
nothing in these plants reads them.

## What reads it

| use | weight in the IL recipe (#137) / v9 b1 | effect |
|---|---|---|
| `w_feet_slip` (`cvel`, read at the CoM) | **0.25 / 0.25** | open floor: 0.0362 per step against 0.0360. At the room's spawn points: 0.046 against 0.040 on average, up to 0.079 on one draw. The reward is 5–6 per step |
| `walk_shift_err` (logged) | logged only | open floor: 50 against 49 mm. **In the room: 92 against 40 mm**, 38–191 mm between draws |
| `w_walk_shift`, `w_march_unload`, `w_march_both`, `w_com_stance`, `w_stand_com`; logged `com_stance` | 0 / 0 | the CoM error above |
| referee `com_off` | reported only | the same |
| the card's `shift_when_up`, `shift_frac`, `march_shift_*`, `march_shift_ok` (`grade.py`), and `walk_dL_300ms` | **a graded bar, \|shift\| ≥ 0.6** | `shift_when_up` off by up to 0.5, see below |
| CoM margins in `simfit_sim.py`, `roll-balance/testbed.py`, `sil_gait.py` | reported | r − 1 times the CoM's distance from the origin; not re-run |

The slip and `walk_shift_err` numbers come from three 5 s referee walks per body (students `c131_s128r24` and v9
`b1_labc_s128r24`, 0.24 m/s), evaluated over 256 mass draws; for the room, the same walks placed at its spawn points.

No observation, no termination, no fall criterion and nothing exported to the firmware reads it. The referee's
`foot_slip` differences the sole's position, so it is right. `sway_sim.py` already called `mj_setConst`.

**The slip penalty has a second fault, not fixed here.** `cvel` is the velocity of the point of the foot that
coincides with the CoM, not of the sole. With a correct CoM a stance foot that rocks is still charged for it: 0.036 per
step against 0.014 at the sole on the legs student, 0.040 against 0.010 on v9. The reference point does not cancel.
Moving the term to the sole is a reward change and needs its own arm.

## The card's weight shift

`grade.py` scales the torso × 0.702 (r = 0.910). With `MASS_SYM` or `REFIT3` the plant is 1621 g (r = 1.076). On the
split XML r is 1.000. The CoM fraction between the feet therefore drifts with the distance walked. One seed each,
`shift_when_up` L-up / R-up:

| student, probe | plant | before the fix | true |
|---|---|---|---|
| prec37 steps5 0.3 robot | grade | −0.44 / +0.59 | −0.49 / +0.36 |
| prec37 stride1 0.3 robot | grade | −0.30 / +0.30 | −0.47 / +0.32 |
| prec82 stride1 0.3 robot | grade | −0.41 / +0.14 | −0.58 / +0.32 |
| prec16 steps5 0.3 robot | `MASS_SYM` | −0.79 / +0.78 | −0.38 / +0.30 |
| prec37 steps5 0.3 robot | `MASS_SYM` | −0.88 / +0.96 | −0.55 / +0.55 |
| prec37 stride1 0.3 robot | `MASS_SYM` | −0.71 / +0.59 | −0.55 / +0.44 |
| prec16 steps5 0.3 robot | split | −0.37 / +0.29 | −0.37 / +0.29 |

The error has either sign, so an old number cannot be corrected without a re-grade. Lifts, tilts, falls, yaw and
distance do not use the CoM and stand.

## Published numbers that rest on it

Listed, not rewritten.

- [2026-11-29-mass-split.md](2026-11-29-mass-split.md), the `shift_when_up` table, and the same rows in the
  weight-transfer gate's README: "0.15–0.45 smaller on the split" is this error. On the true CoM `MASS_SYM` and the
  split agree within 0.02 on the four probes checked.
- [getup-campaign-2026-10.md](getup-campaign-2026-10.md), the ledger: every `shift` column and shift verdict from 11-10
  on (prec16, prec32–prec93), the march bar's shift half, and the decisions that cite them: "walk-shift not held",
  "no recipe variable moves the shift", "the clock-reference line is finished" (prec91 seed 14 as the only seed past
  0.6). The same claims are in `sim/runs/night_summary.html` (nights 26–30).
- The weight-transfer gate's `wt_grade`, `rp_grade` and `split364` tables, except those on the split XML.
- The ledger's `walk_shift_err / walk_swing_w` 7.0 → 6.7 cm (prec42–45): open floor, a few per cent.
- The v9 walk record (branch `sim/walk-v9`), 5.11: "weight-shift error 0.065 against 0.032". The v9 run trained in the
  room, so the comparison does not hold.
- Rewards: `w_walk_shift` (prec42–45, prec49), `w_march_unload` / `w_march_both` (prec73–75, 88–90, 93) and
  `w_com_stance` (the bal and march runs) were paid on the wrong CoM.
- `walk_dL_300ms` in the friction-DR record; the CoM margins in the one-leg sim fit and the roll-balance README, where
  the plant's torso was scaled.

## Re-grade of the weight-shift verdicts (2026-12-22, daytime)

115 stored students, main 425e02c6 against this fix: the same probes, plants and 8 seeds as the planner's cards, CPU
only. The old code gives the ledger's steps5 numbers for prec91 back to the digit. Every run:
[subtree_com_regrade.md](../../experiments/policy/weight-transfer-gate/results/subtree_com_regrade.md).

**No verdict changes. The numbers behind them do.**

| verdict | published on | on the true CoM |
|---|---|---|
| the clock-reference line is finished (prec91, 11-20) | 1 of 3 seeds ≥ 0.6 on both feet (s14, −0.64 / +0.73 on D) | **stands, more clearly: 0 of 8** (s14 −0.49 / +0.44; best weaker foot of the 24 DW / DS / GD students 0.44) |
| dwell against sway (11-21: by ≥ 0.10 on both feet, 8 seeds, D) | +0.10 / +0.01 | **stands, not held:** +0.03 / +0.08 |
| "no recipe variable moves the shift" (inset sole, 11-17) | 0.3–0.6 on C | **stands against the 0.6 bar:** 0 of 28 walking students (prec72–84) reach it on both feet, on C or D. One is at the bar on D: prec83 s2, −0.63 / +0.60 rounded |
| walk-shift not held (prec42–51, as trained) | best weaker foot 0.58 (prec49, steps5) | **stands:** best 0.46 (prec48); prec49 is −0.56 / +0.42 |
| the march's shift half (prec52–60, 68–75, 88–90, 93) | 0.53–0.81 on the one foot that lifts | **stands:** 0.56–0.94 (as trained). Every march is still one-sided, which the CoM never touched |

- The seed-to-seed scatter on D was partly this error: over GD's eight seeds the R-up shift ran 0.34–0.68, and runs 0.27–0.40 now.
- On D the sway and the dwell do raise the shift a little over GD (median L-up / R-up 0.36 / 0.32 → 0.43 / 0.33 → 0.46 / 0.42),
  well below the bar.
- **What a re-grade cannot settle:** the runs whose reward read the CoM (`w_walk_shift`, `w_march_unload`, `w_march_both`)
  were also trained on the wrong one. "That reward term does not move the shift" is therefore not tested on a correct
  term. Their cards are right now; the hypothesis is open.
- **No fall flips. On the foot-off sag plant and the plain one the walks are the same but for the CoM columns. On the plants
  with roll play they are not:** 156 of 192 walks on C (prec86 / 91 / 92) end at another yaw, by 3.9° at the median and 56°
  at most. That is rounding, not physics: `qacc` agrees to 4e-14 on 400 states of a walk on C, and adding 1e-12 rad to the
  joints once under the *old* code moves 159 of 192 walks by 3.7° at the median (1 of 192 on D). So one walk's yaw on a
  play plant is not a repeatable number across builds, and the C columns above carry that scatter as well as the fix.
- The probes command 0.3 m/s, above the trained band, as the published ones did.

## The fix

- `walker_env.refresh_subtree_mass(model)` at every CPU reset, after the last mass edit. The compiled masses come back
  bit for bit, so a nominal env is unchanged. `gate_common.apply_terms` calls it as well, because it edits after the reset.
- `env_mjx.domain_randomize` batches `body_subtreemass` from the drawn masses.
- `tests/test_subtree_com_dr.py`: CPU and Warp fail without it. The jax case passes both ways, because it was right.

**It changes the training reward of every Warp run with mass randomisation**, through `w_feet_slip` alone in the
current recipes. `--stale-subtree-mass` keeps the old behaviour, to finish a comparison across nights; `config.json`
then records `dr_subtree_mass: false`.
