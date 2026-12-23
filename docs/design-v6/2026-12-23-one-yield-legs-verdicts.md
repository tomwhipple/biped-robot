# Which legs-only verdicts rest on two yield models at once (2026-12-23, #137, #417)

*Question: grade.py's plants B, C and E stack on the foot-off sag a run was trained with, about 8.1° of give on the left where the
robot measured 4.65° ([the armed record](2026-12-23-armed-adverse-plants.md)). Does a standing legs-only verdict change when the plant's model
replaces the run's? CPU only; no new robot data; nothing was trained.*

**In short:**
- **No pre-committed verdict flips.** YK, PC, DC and the arms of the mornings 12-09 to 12-20 stay not held or held as they are.
- **The yaw-spin finding changes: about half of the spin on plant C came from the stacking.** The recipe's rate share (17 IL teachers) falls from 0.61 to
  **0.34**, under the 0.40 the planner had set for a remedy. By the rule below, "the recipe spins on C" no longer stands as written. A
  third of the walks still trip.
- **Its cause stands:** the right foot's drag. On the six policies that spin: 18 of 24 trips as is, **0 of 24** with the right foot slippery,
  21 of 24 with the left.
- **The candidate stands, with a new weakness.** IZ 106 d2 has 0 body-rate trips in 64 walks (4 before), but falls in 4 of 24 at x1.5 on C
  (0 before). It passes the rule at its limit, 2 of 8.
- **DC reads worse:** distilling on plant C does harm (0.45 against 0.25 for the stock twins) where the ledger saw no difference.
- **For tonight's arms (SL3, L3, SL):** the replaced control is 0.34 to 0.40, not 0.62, so a rate share of 0.30 says little there. Details below.

`GRADE_ONE_YIELD=1` turns the replacement on for legs-only grades. It is off by default, and then byte for byte the old grade.

## The verdicts

"Stacked" is the ledger's grade, "replaced" is `GRADE_ONE_YIELD=1`; same runs, probes and seeds. Rate share = the share of `steps5 0.3 robot` and
`walk 0.3 -> stop robot` walks on C with a body-rate trip.

| verdict (morning) | rests on C through | stacked | replaced | |
|---|---|---|---|---|
| YK not held (12-21) | rate share ≤ 0.40; 2 of 3 teachers ≤ 0.30 | 0.71; 0.31 / 0.81 / 1.00 | 0.49; 0.21 / 0.42 / 0.85 | **stands**; and it is still above IL |
| PC not held (12-21) | rate share, x1.5 | 0 trips, does not walk | the same: its own play was already replaced | **stands** (fails on D) |
| DC not held (12-22) | rate share ≤ 0.20 | 0.45 | 0.45, the same for the same reason | **stands** |
| | ≥ 4 of 5 triplets no worse than stock | 4 of 5 | **1 of 5** | this bar flips |
| | stock twins, for comparison | 0.45 | **0.25** | |
| | out of sample, plant-C / stock students | 0.69 / 0.62 | 0.69 / 0.40 | |
| W, LG, H, HL, K, KL, SH, IL, IZ, MW, M3, VC, TR (12-09 to 12-20) | x1.5 and `stride1 0.24 refit` falls in the student rule | | five students change pass or miss; no arm by more than one | **stand** |
| candidate M3 112 over HL 84 (12-19) | `stride1 0.24 refit` trips of 72, any kind | 0 against 50 | 0 against 21 (body rate: 5) | **stands**, by less |
| candidate IZ 106 d2 over M3 112 d1 (12-20) | body-rate trips of 64, seeds 8 to 23 | 4 against 33 | 0 against 30 | **stands** |

- **Passes that change:** H 84 d2 and X2 `_s73` d1 now pass; H 85 d0, X2 `_s71` d0 and TR 126 d1 now miss. H stays at 4 of 9; X2 goes 4 → 3 (12-11) and
  4 → 5 (12-12); TR's 5 of the 9 graded on 12-20 become 4. H, HL, K and TR failed on plant D's turn numbers, so nothing follows. IL's adoption (7 of 9 against 2 of 9) is unchanged.
- **"HL 84 d1 trips in 8 of 8 strides on C" (12-19) was the stacking:** on 16 fresh seeds its body-rate trips on `stride1 0.24 refit` go from 16 to 1.

## The yaw spin

| | stacked | replaced |
|---|---|---|
| IL, 17 teachers, 51 students: rate share | 0.61 | **0.34** (95 % over teachers 0.20-0.48) |
| teachers at or below 0.30 | 1 of 17 | 8 of 17 |
| IL seeds 129-134, 18 students | 0.62 | 0.40 |
| the 29 stored IL and IZ teachers themselves | 0.63 | 0.40 |
| teachers with at most 2 trips of 16 ("clean") | 5 | 11 |
| all 243 students of 12-11 to 12-20 | 0.69 | 0.37 |
| of them with no body-rate trip on both probes / and passing the rule | 9 / 3 | **64 / 36** |
| `steps5 0.24 robot`, IL 129-134, trips of 144 | 91 | 69 |

- **The drop is not noise:** of IL's 69 students 53 trip less and 2 more. That 0.34 is *below 0.40* is not separated from chance (interval above).
- **What the 0.61 led to:** PC, YK and DC were tried against a baseline twice as bad as the plant was meant to give. None would have held either way.
- **M3 (0.74) and KL (0.92) still spin nearly as before.** The stacking explains part of the spin, not all of it.
- **It still takes the play and the inset sole together.** The six students of 12-20 on the play alone trip in 0 / 0 / 1 / 2 / 0 / 0 of 8; the one
  exception then (IL 126 d2, 7 of 8 on the play alone) is gone: 1.

`foot_drag.py`, plant C, `steps5 0.24 robot`:

| | stacked | replaced |
|---|---|---|
| six policies that spin, as is: trips / travel | 21 of 24 / 0.30 m | 18 of 24 / 0.33 m |
| right foot slippery in its swing | 0 of 24 / 0.42 m | **0 of 24 / 0.43 m** |
| left foot slippery in its swing | 22 of 24 / 0.28 m | 21 of 24 / 0.28 m |
| IL 129-134: drag R / L | 0.38 / 0.36 | 0.30 / 0.30 |
| IL 129-134: clear R / L, mm | 2.8 / 1.4 | 2.6 / 2.0 |
| drag against rate share, 18 students, rank correlation | 0.82 | 0.59 |

The feet do not clear the floor on either plant, so the reason for tonight's higher and slower step stands.

## Reading tonight's arms (night of 12-22)

Their bars were set on the stacked plant, with IL at 0.62. Read the pre-committed verdict there. If the replaced plant is reported beside it, compare
with its own control: IL 129-134 at 0.40, drag 0.30 / 0.30, clear 2.6 / 2.0 mm. The bar "≤ 0.30 on 2 of 3 teachers" separates nothing there, since 8 of 17 untreated
teachers meet it. The clearance bars (drag ≤ 0.20, clear ≥ 8 mm) still do.

**Whether to grade C this way from now on is the planner's decision.** The replaced plant gives the 4.5° it was built to give. Switching needs
the controls above and new bars.

## The candidate

16 fresh seeds (8 to 23), plant C; body-rate trips / any trip over four probes, 64 walks; no falls. x1.5: falls of 24, seeds 0 to 23.

| student | stacked | replaced | x1.5 falls, stacked → replaced |
|---|---|---|---|
| **IZ 106 d2** (candidate) | 4 / 4 | 0 / 6 | 0 → **4** |
| M3 112 d1 | 33 / 33 | 30 / 30 | 0 → 0 |
| HL 84 d1 | 51 / 52 | 35 / 51 | not run at 24 seeds |
| IL 134 plant-C d2 (runner-up) | 1 / 2 | the same | 0 → 0 |
| IL 133 plant-C d1 | 0 / 48 | the same | 0 → 0 |

Seen after the fact: 36 stored students now pass the rule with no body-rate trip on C, against 3 on 12-20, eleven of them with at most 1 fall
at G 1.5 (IZ 106 d2: 11). **The candidate was picked from a field the stacking had emptied**; a new pick needs fresh seeds, as on 12-20. The runner-up's edge at x1.5 is
also after the fact.

## The rule, set before measuring

Written before any grade of this record was run. Plant C only: no verdict of the last two weeks uses B or E, and D already
replaces the run's sag. "Stacked" = as in the ledger; "replaced" = `GRADE_ONE_YIELD=1`. Same runs, probes and seeds as the ledger's.

1. **A pre-committed verdict (YK, PC, DC, and the 12-11 to 12-20 arms) changes** if HELD / NOT HELD flips when its plant-C numbers
   are replaced and every plant-D number is kept. A single bar that flips without flipping the verdict is reported as that.
2. **The candidate changes** if the order by body-rate trips on C (four probes, seeds 8 to 23, 64 walks) flips, or if IZ 106 d2 no longer
   passes the plant-C part of the 11-29 rule (x1.5 falls at most 2 of 8, `stride1 0.24 refit` no falls).
3. **The yaw spin** has no pre-committed bar, so these are mine:
   - *the recipe spins on C* stands if IL's pooled rate share stays above 0.40, the planner's 12-20 bar for a remedy. At or below it the
     untreated recipe would have counted as cured;
   - *the right foot's drag causes it* stands if the six policies still trip in at least 12 of 24 walks as is, the slippery right
     foot takes away at least three quarters of those trips, and the slippery left foot at most one quarter.
4. Runs whose own yield model is a roll play (PC, the plant-C distils) lose nothing under C: the plant's play already replaces theirs.
   One of each is run both ways to check that the episodes are equal.

**How it read:** 1, no flip. 2, no change. 3, *spins* does not stand (0.34), *the right foot causes it* stands (18, 0, 21 of 24; the left foot
takes none away). 4, equal: PC 129 d0, IL c113's plant-C d0 and the two plant-C runner-ups were run both ways, and every episode is equal.

## Not checked

- Plants B and E, which no verdict of these two weeks uses, and any verdict from before the morning of 12-09 (prec1xx selection nights, X2's adoption).
- Clearance on D, the phase of the yaw peak and `NOSCUFF` on more than the six policies.
- The new students of the night of 12-22, which was still running.

## Reproduce

The "stacked" numbers are the planner's stored grades (`/tmp/plan1209` to `/tmp/plan1222` on mira). IL c123 d0, IL c113's plant-C d0 and PC 129 d0, re-graded today with the option off, gave the same episodes.

```bash
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= SHAPE_HZ=8 GRADE_XML=bimo_biped_v6legs_meas_sole.xml WORKERS=5 RUNS=<run,run,...>
export GRADE_PLANT_TERMS="play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0,sole_in_L=8,sole_in_R=-12" GRADE_ONE_YIELD=1
ONLY="steps5 0.3 robot,walk 0.3 -> stop robot" .venv/bin/python experiments/policy/shaper-train/grade.py 8 /tmp/C.json
NOSCUFF=R .venv/bin/python experiments/policy/foot-drag/foot_drag.py 4 /tmp/drag.json
```

**Checks:** option off, HL 84 d1 and the walk16 rows, 4 probes × 2 seeds on each of A to E: JSON and tables byte-identical to the parent commit's.
`tests/test_grade_armed.py` holds the replacement per plant with the option on, the unchanged episode with it off, and the caveat line.
