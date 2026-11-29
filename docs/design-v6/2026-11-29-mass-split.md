# Mass split of the legs-only robot: a best estimate (2026-11-29)

*A dated record for #364, on #259's gate. Nothing was weighed for it. Tom, on #271: "Make your best guess on the
weight." The estimate goes into an opt-in plant, `build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml` (`make plant`;
`sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write`). Nothing trains or
grades on it unless asked. The measured-sole plant and every other plant are byte-identical, so tonight's training is
unchanged. CPU only.*

**In short:** one leg from the yaw carrier down is **558 ± 20 g**, of which one foot with its sole is **136 ± 5 g**.
The torso frame with the board, the yaw servos and the pack is **505 ± 40 g**. That is 31 % of the 1621 g in the torso
and 69 % in the legs, about the split the CAD sums already had (30 / 70 %). Against the gate's 1621 g plant
(`MASS_SYM`: the CAD sums plus 31 g in the torso and the 83 g pack), it moves 63 g from the torso into the legs:
torso × 0.89, each leg × 1.06. This is much less than Round 1's probe (torso × 0.6, legs × 1.2). On the gate's tables (§3) it moves no check toward the robot by more than 0.1 deg, and it leaves the yaw sign and the stride's tilt where they were. What it does move is grade.py's `shift_when_up`: about 0.15-0.45 smaller on every student and probe, because more of the body's mass now rides in the swing leg. The planner's |shift| ≥ 0.6 bar therefore depends on a split that nobody has weighed.

## 1. Basis

Two weighings of the whole robot, both on the kitchen scale:

- 1621 g with the pack (2026-11-10, `experiments/policy/weight-transfer-gate/2026-11-10-robot/README.md`);
- 1538 g without it (2026-11-01, `hw_sessions/2026-11-01/NOTES.md`).

The 83 g between them is the pack as carried. Tom (2026-11-06) says it is the first v5 pack, a Tattu 850 mAh 3S at 70 g;
the listing gives 60 × 30 × 23 mm and 80 g. The other 13 g (strap, leads) is put with the pack.

Every other mass is the CAD sum of `sim/build_v6_inertia.py` with three corrections. That sum was 1507.8 g for the
legs-only body: the printed parts' STL volumes × PETG 1.27 g/cm³ × a print factor of 0.90, the servos at catalogue mass,
the bearings as weighed, the board, and a wiring lump.

1. **Fasteners**, from the counts in [bom.md §6](../bom.md) for the legs-only build. Masses are computed from their
   sizes and were not weighed: M2.5 × 8 flat-head self-tapper 0.32 g, × 5 0.23 g, M2.5 × 6 pan 0.25 g; ISO 7380 M3
   button heads × 5 / × 6 / × 8 at 0.40 / 0.44 / 0.53 g. Each disc's four M3 screws ride the link that clamps the disc.
   Each case screw rides the servo's body. Per leg: 32 M2.5 × 8 and 44 M3, **29.0 g**. In the torso: housing 5, front
   cover 4, yaw stators 8 × M2.5 × 5, and the board's 4 (assumed), **5.7 g**.
2. **Servo leads.** Each leg is one chain on stock 150 mm 5264-3P leads ([wiring.md](../wiring.md)): board → hip yaw →
   roll → pitch → knee → ankle → ankle roll, 6 leads at about 2.0 g each (estimate). A lead between two servos is split
   between their bodies. The torso takes the first lead and half the next; each leg takes 4.5 leads, **9.0 g**.
3. **The torso's wiring as built.** It is 3 leads plus the pack's power lead to the board (~4 g), **10 g**. This replaces
   the CAD's 40 g lump. The lump was a full-robot estimate, and on the legs-only robot the servo cables run down the
   legs.

The catalogue and weighed parts total 799 g: 10 STS3215 at 55 g (the datasheet: 55 ± 1 g, metal horn fitted, no
accessories), 2 STS3250 at 74.5 g, and the bearings at 2 × 50 g. The rest are estimates: the General Driver at 30 g
(`GD_MASS`, not weighed), the silicone soles at 2 × 25.8 g (outline × 2 mm × 1.21 g/cm³), and the pieces above. With the
prints at 0.90 the whole comes to 1642.7 g, 21.7 g over the scale. **The PETG prints take up the difference**, because the
print factor is a guess and they are the largest estimated mass (587 g). They come out at × 0.963, an effective factor of
0.867 (3 perimeters at 30-40 % infill on the thick parts). The scale is solved in the code (`split_print_scale`), so the
plant weighs 1621.0 g by construction and 1538.0 g without the pack.

**Where the extras sit.** Fasteners and leads are spread like their body: at its CoM, with its inertia scaled. They sit at
the joints and along the links, so a point at the CoM would be no better. The pack is a 30 × 60 × 23 mm box on the
battery bay's floor, centred on the CAD's cells (x −12.5 mm, y 0, z 50.8 mm in the torso frame). Where the v5 pack
actually rides on the robot is not recorded. The gate's `pack` term used the same bay, 7.7 mm higher.

## 2. The split

| body (per side) | CAD sums (meas-sole plant) | **estimate** | of which added | uncertainty |
|---|---|---|---|---|
| torso: pelvis + torso + front cover + housing prints, 2 yaw servos, outer bearing halves, board, wiring, pack | 454.6 | **505.1** | pack 83, screws 5.7, wiring 10 (lump 40 out), prints −8.3 | ± 40 (the total minus two legs) |
| hip yaw: carrier, hip-roll STS3250, inner bearing half | 126.8 | 132.0 | 6.2 | |
| hip: the glued yoke | 28.8 | 35.0 | 7.2 (16 disc screws) | |
| thigh: leg link, hip-pitch servo | 83.6 | 89.8 | 7.3 | |
| shin: leg link, knee servo | 83.6 | 89.8 | 7.3 | |
| ankle block: ankle link, ankle servo | 68.6 | 75.3 | 7.1 | |
| foot: foot print, silicone sole, ankle-roll servo | 135.1 | **136.1** | 2.9 (prints −2.0) | ± 5 |
| **one leg, yaw carrier down** | 526.5 | **558.0** | 38.0 fasteners and leads, prints −6.7 | **± 20** |
| **whole** | 1507.8 | **1621.0** | | measured |

For comparison, at 1621 g:

| plant | torso g | one leg g | whole-body CoM above the yaw horn face, zero pose |
|---|---|---|---|
| `MASS_SYM` (gate round 3: torso 485.5 g at the XML's CoM + 83 g pack) | 568.5 | 526.5 | −103 mm |
| **split** | **505.1** | **558.0** | −132 mm |
| Round 1's probe `torso=0.6,legs=1.2` (on 1507.8 g) | 272.8 | 631.8 | |

The ± figures are judgement, not statistics. The leg is 320 g of catalogue and weighed parts (5 servos and the bearing
half), 175 g of prints (± 10 %), 26 g of sole (± 10 %) and 38 g of fasteners and leads (± 25 %). If the 21.7 g excess
were all in the torso's estimates (board, wiring) instead of the prints, the torso would be 492 g. If it were all in
the legs, 527 g.

**What would replace this:** one leg weighed, unscrewed at the yaw horn (carrier down), and one foot weighed off the
ankle-roll horn. Each would take 5 minutes with the robot on the bench, and they are #259's "a weighed leg".

## 3. The gate on it

`sh experiments/policy/weight-transfer-gate/run_split364.sh` produces three sets of the gate's tables, each on 8 CPU workers:

- the measured-sole plant as is;
- the same plant with `MASS_SYM` (1621 g, the CAD split plus the pack);
- the split plant with `SPLIT` (`torso_kg=0.5051,zoff_La=0`: the XML's torso back from grade's × 0.702, and the zero
  error removed as in `MASS_SYM`).

`MASS_SYM` against `SPLIT` changes only the split, so that pair is the comparison. The as-is rows reproduce Rounds 1
and 3 exactly. The tables are in `experiments/policy/weight-transfer-gate/results/split364/`, and the gate README has
them as Round 9.

**Check 1, the one-leg protocol** (`check1_*.md`): 30 mm tip, err peak polled, deg, at a 62 mm shift (R stance), then
80.6 mm R / L stance; clamp tilt is the 30 mm lift with the R foot lifted.

| plant | train | train:lash2.0 | grade | clamp tilt train / lash2.0 / grade |
|---|---|---|---|---|
| robot | −5.21 / −3.17 / +4.05 | | | 5.2 (10-24); 9.4 (11-10) |
| as is | −1.24 / −1.66 / +1.44 | −1.16 / −2.23 / +2.05 | −1.54 / −1.39 / +2.60 | 4.17 / 4.99 / 2.33 |
| `MASS_SYM` | −1.23 / −1.68 / +1.47 | −1.20 / **falls** / +2.12 | −1.56 / −1.36 / +2.74 | 4.47 / 5.32 / 2.94 |
| **split** | −1.26 / −1.71 / +1.48 | −1.22 / −2.31 / +2.15 | −1.59 / −1.41 / +2.70 | 4.41 / 5.25 / 2.90 |

The split moves every number by 0.1 deg or less. The robot's shift dependence, −5.2 deg at 62 mm and roughly half that
at 80.6 mm, is still absent. The one difference in kind is `train:lash2.0` at 80.6 mm R stance: it falls with
`MASS_SYM` (heavier, higher torso) and stands with the split.

**Check 2, the 11-09 prec16 stride** (`check2_*.md`), closed loop under the robot's command, 8 seeds: lift L / R mm,
yaw at +2 s deg, gz peak rad/s, guard-rate peak.

| plant | grade | train |
|---|---|---|
| robot | FK 16.9 / 13.0; −45.0; −7.2; 3.5 | |
| as is | 13.9 / 20.3; +13.0; +1.9; 0.9 | 20.8 / 21.4; +3.8; −0.4; 0.6 |
| `MASS_SYM` | 17.0 / 20.2; +6.3; +1.2; 0.6 | 20.5 / 21.1; +3.9; −0.3; 0.6 |
| **split** | 16.9 / 19.9; +4.5; +1.0; 0.6 | 20.5 / 20.9; +3.5; −0.4; 0.7 |

The robot's measured joints imposed on the bare split XML yaw +45.5 deg at +2 s (gz +4.6), against +45.5 (gz +4.0) on
the measured-sole XML and −45 on the robot. **The yaw sign is not a mass-split effect.**

**The 2026-11-10 scale ladder** (`ladder_*.md`), L-foot share over 16 both-feet-down poses, rms against the robot:

| | grade + mass | grade + mass + the Round 3 springs | train (1621 g) |
|---|---|---|---|
| `MASS_SYM` | **0.017** | 0.043 (86.8 mm toward L: 0.947) | 0.052 |
| **split** | 0.022 | **0.031** (0.887) | 0.058 |

The robot reads 0.793 at 86.8 mm toward L. The split fits the bare ladder slightly worse: the right-side rungs read
0.02-0.04 high. With the springs it fits better, because the heavier legs and lower body unload the far right foot
less.

**The 2026-11-10 stride** (`stride3_*.md`), prec16 closed loop, 8 seeds: torso tilt at +0.3 / +0.5 / +0.6 s, robot
5.6 / 11.3 / 14.4 deg. `MASS_SYM` gives 4.1 / 8.0 / 8.4, the split 4.1 / 8.0 / 8.3. With the springs they give
4.1 / 7.8 / 8.0 and 4.1 / 7.7 / 7.9. R lift is 20.4 and 20.2 mm; yaw at +2 s is +8.3 and +7.4 (robot −43.6). **The late
tilt is not a mass-split effect either.**

**grade.py's weight-transfer columns** (`wt_grade.md`, 8 seeds): lift L / R cm, then shift_when_up L-up / R-up.

| student, probe | `MASS_SYM` | **split** | `REFIT3` | split + the springs |
|---|---|---|---|---|
| prec16 stride1 0.3 robot | 3.21 / 2.34; −0.56 / +0.29 | 3.20 / 2.31; **−0.37 / +0.22** | 2.89 / 1.41; −0.60 / +0.48 | 2.89 / 1.36; **−0.40 / +0.26** |
| prec16 steps5 0.3 robot | −0.80 / +0.77 | **−0.37 / +0.29** | −0.85 / +0.73 | **−0.40 / +0.30** |
| prec37 stride1 0.3 robot | 4.57 / 3.28; −0.73 / +0.60 | 4.49 / 3.25; **−0.54 / +0.43** | 3.70 / 2.23; −0.68 / +0.64 | 3.61 / 2.15; **−0.48 / +0.40** |
| prec37 steps5 0.3 robot | −0.86 / +0.96 | **−0.54 / +0.53** | −0.82 / +0.85 | **−0.50 / +0.38** |

The lifts, tilts, guard rates and falls are within 0.1 cm, 0.2 deg and 0.05 (0 falls everywhere). shift_when_up is
not: it is the whole-body CoM's place between the feet while a foot is up. With 63 g more in the legs, the lifted leg
holds more of that CoM on its own side. On the split, no student reaches Round 3's |shift| ≥ 0.6 on any probe. On
`REFIT3`, prec37 reached it on stride1 and both students on steps5. Until a leg is weighed, read that column as
±0.2-0.4 uncertain.

**What this changes.**

- **Nothing in training or grading by default.** The measured-sole plant every recipe trains on (`--xml
  bimo_biped_v6legs_meas_sole.xml`) and the planner's `GRADE_XML` are byte-identical. The split plant is one more file
  that `make plant` (and so the night's `plant-data`) builds.
- **For #259:** the split is not the missing term in check 1, check 2's yaw or the stride's late tilt. It changes the
  ladder by about 0.005-0.012 rms. It makes the weight-transfer metric's bar uncertain. Grade on both plants when
  `shift_when_up` decides a ranking.
- **The measurement that settles it** is §2's: one leg weighed, carrier down, and one foot.

## Reproduce

```bash
make plant policy                                   # the split plant: build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml
.venv/bin/python sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split   # the table
sh experiments/policy/weight-transfer-gate/run_split364.sh   # §3, results/split364/, ~15 min on 8 CPU workers
.venv/bin/python -m pytest tests/test_plant_split.py -q
```

Train or grade on it: `--xml bimo_biped_v6legs_meas_sole_split.xml` / `GRADE_XML=bimo_biped_v6legs_meas_sole_split.xml`
(with `GRADE_PLANT_TERMS=torso_kg=0.5051,zoff_La=0`: grade's fit scales the torso × 0.702). Run the gate on it with
`GATE_XML=bimo_biped_v6legs_meas_sole_split.xml`.
