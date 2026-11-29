Check 1, one-leg protocol on the walking plant (bimo_biped_v6legs_meas_sole_split.xml), terms {'torso_kg': 0.5051, 'zoff_La': 0.0}

| test | stage | robot err peak (polled) / settled, deg | robot clearance | train: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm | train:lash2.0: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm | grade: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm |
|---|---|---|---|---|---|---|
| floorR2 (62.0 mm, R stance) | l10 | -2.73 / -0.09 | no (Tom: did NOT clear at 10 mm) | -1.24 / -1.28 / -0.32; 0.0 / -0.0 | -1.20 / -1.23 / -0.32; 0.0 / -0.0 | -1.56 / -1.60 / -0.25; 1.0 / -0.0 |
| floorR2 (62.0 mm, R stance) | l30 | -5.21 / -0.17 | yes (frame: lifted foot visibly higher) | -1.26 / -1.28 / -0.40; 20.1 / +17.9 | -1.22 / -1.23 / -0.42; 18.8 / +17.4 | -1.59 / -1.63 / -0.44; 20.6 / +18.0 |
| clrR (80.6 mm, R stance) | l10 | -1.25 / -0.52 | not stated (NOTES' YES is the 30 mm hold) | -1.41 / -1.42 / -0.65; 0.0 / -0.0 | -1.49 / -1.51 / -0.67; 0.0 / -0.0 | -1.35 / -1.38 / -0.70; 1.5 / -0.0 |
| clrR (80.6 mm, R stance) | l30 | -3.17 / -0.31 | yes, ~1-2 cm (pixel est.) | -1.71 / -1.71 / -0.64; 19.7 / +16.9 | -2.31 / -2.33 / -0.60; 17.4 / +16.3 | -1.41 / -1.41 / -0.71; 21.3 / +18.0 |
| clrL (80.6 mm, L stance) | l10 | +1.27 / +0.35 | not stated (as R) | +1.40 / +1.41 / +0.65; 0.0 / -0.0 | +1.47 / +1.48 / +0.67; 0.0 / -0.0 | +1.85 / +1.86 / +0.55; -0.0 / -0.0 |
| clrL (80.6 mm, L stance) | l30 | +4.05 / -0.07 | yes, clear gap | +1.48 / +1.49 / +0.52; 20.0 / +16.8 | +2.15 / +2.15 / +0.67; 17.5 / +16.5 | +2.70 / +2.81 / +0.26; 15.5 / +14.7 |

Unloading tilt, latR (R stance, 5 mm lift, no feedback): roll change, deg, by shift x 62 mm

| shift x | robot | train (swing-foot share of the load before the lift) | train:lash2.0 (swing-foot share of the load before the lift) | grade (swing-foot share of the load before the lift) |
|---|---|---|---|---|
| 0.50 | -1.91 | -2.42 (0.36) | -2.67 (0.37) | -1.66 (0.28) |
| 0.75 | -1.85 | -1.62 (0.30) | -1.60 (0.27) | -1.54 (0.24) |
| 1.00 | -1.69 | -1.62 (0.36) | -1.80 (0.36) | -1.42 (0.21) |
| 1.10 | -1.67 | -1.62 (0.34) | -1.79 (0.32) | -1.42 (0.20) |
| 1.20 | -1.45 | -1.59 (0.32) | -1.75 (0.28) | -1.40 (0.18) |
| 1.30 | -1.30 | -1.57 (0.29) | -1.83 (0.25) | -1.36 (0.17) |
| 1.40 | -1.42 | -1.65 (0.27) | -1.85 (0.22) | -1.36 (0.16) |

Unloading tilt, latL (L stance, 5 mm lift, no feedback): roll change, deg, by shift x 62 mm

| shift x | robot | train (swing-foot share of the load before the lift) | train:lash2.0 (swing-foot share of the load before the lift) | grade (swing-foot share of the load before the lift) |
|---|---|---|---|---|
| 0.50 | +1.90 | +2.41 (0.35) | +2.73 (0.36) | +1.75 (0.49) |
| 0.75 | +1.75 | +1.61 (0.30) | +1.56 (0.26) | +1.66 (0.42) |
| 1.00 | +1.62 | +1.64 (0.35) | +1.80 (0.36) | +1.60 (0.34) |
| 1.10 | +1.56 | +1.61 (0.34) | +1.77 (0.31) | +1.59 (0.31) |
| 1.20 | +1.53 | +1.59 (0.31) | +1.73 (0.28) | +1.60 (0.28) |
| 1.30 | +1.35 | +1.58 (0.28) | +1.82 (0.24) | +1.58 (0.25) |
| 1.40 | +1.34 | +1.65 (0.26) | +1.84 (0.21) | +1.62 (0.22) |

Clamped-foot 30 mm lift, no shift (10-24): steady torso tilt toward the lifted side, deg (stance ankle / hip roll encoder deg; foot rise mm)

| lifted | robot | train | train:lash2.0 | grade |
|---|---|---|---|---|
| R | 5.2 (1.0-1.5 / 0.7-0.9) | 4.41 (1.65 / 0.88; 23.6) | 5.25 (1.71 / 0.87; 22.4) | 2.90 (1.57 / 0.91; 25.7) |
| L | 5.0 (1.0-1.5 / 0.7-0.9) | 4.46 (1.68 / 0.88; 23.6) | 5.29 (1.74 / 0.87; 22.5) | 2.63 (1.45 / 0.83; 26.1) |
