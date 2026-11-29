Check 1, one-leg protocol on the walking plant (bimo_biped_v6legs_meas_sole.xml), terms {'torso_kg': 0.4855, 'pack': 0.083, 'zoff_La': 0.0}

| test | stage | robot err peak (polled) / settled, deg | robot clearance | train: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm | train:lash2.0: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm | grade: err peak polled / cont. / settled, deg; lifted-sole clearance max / hold median, mm |
|---|---|---|---|---|---|---|
| floorR2 (62.0 mm, R stance) | l10 | -2.73 / -0.09 | no (Tom: did NOT clear at 10 mm) | -1.23 / -1.27 / -0.32; 0.0 / -0.0 | -1.18 / -1.22 / -0.30; 0.0 / -0.0 | -1.54 / -1.57 / -0.27; 1.0 / -0.0 |
| floorR2 (62.0 mm, R stance) | l30 | -5.21 / -0.17 | yes (frame: lifted foot visibly higher) | -1.23 / -1.25 / -0.38; 20.2 / +17.9 | -1.20 / -1.22 / -0.40; 18.8 / +17.4 | -1.56 / -1.60 / -0.46; 20.7 / +18.0 |
| clrR (80.6 mm, R stance) | l10 | -1.25 / -0.52 | not stated (NOTES' YES is the 30 mm hold) | -1.43 / -1.43 / -0.66; 0.0 / -0.0 | -1.49 / -1.49 / -0.66; 0.0 / -0.0 | -1.31 / -1.34 / -0.70; 1.6 / -0.0 |
| clrR (80.6 mm, R stance) | l30 | -3.17 / -0.31 | yes, ~1-2 cm (pixel est.) | -1.68 / -1.68 / -0.62; 19.9 / +17.0 | -5.46 / -5.46 / -5.46; 94.0 / +86.3 FELL | -1.36 / -1.37 / -0.68; 21.4 / +18.3 |
| clrL (80.6 mm, L stance) | l10 | +1.27 / +0.35 | not stated (as R) | +1.42 / +1.42 / +0.66; 0.0 / -0.0 | +1.47 / +1.48 / +0.66; 0.0 / -0.0 | +1.85 / +1.87 / +0.54; -0.0 / -0.0 |
| clrL (80.6 mm, L stance) | l30 | +4.05 / -0.07 | yes, clear gap | +1.47 / +1.47 / +0.49; 20.2 / +16.9 | +2.12 / +2.13 / +0.66; 17.6 / +16.5 | +2.74 / +2.80 / +0.21; 15.7 / +14.8 |

Unloading tilt, latR (R stance, 5 mm lift, no feedback): roll change, deg, by shift x 62 mm

| shift x | robot | train (swing-foot share of the load before the lift) | train:lash2.0 (swing-foot share of the load before the lift) | grade (swing-foot share of the load before the lift) |
|---|---|---|---|---|
| 0.50 | -1.91 | -2.42 (0.35) | -2.69 (0.36) | -1.66 (0.28) |
| 0.75 | -1.85 | -1.58 (0.30) | -1.52 (0.26) | -1.52 (0.24) |
| 1.00 | -1.69 | -1.62 (0.35) | -1.78 (0.35) | -1.40 (0.20) |
| 1.10 | -1.67 | -1.60 (0.34) | -1.77 (0.31) | -1.41 (0.19) |
| 1.20 | -1.45 | -1.58 (0.31) | -1.75 (0.27) | -1.38 (0.18) |
| 1.30 | -1.30 | -1.57 (0.28) | -1.84 (0.23) | -1.34 (0.16) |
| 1.40 | -1.42 | -1.66 (0.25) | -1.87 (0.20) | -1.35 (0.15) |

Unloading tilt, latL (L stance, 5 mm lift, no feedback): roll change, deg, by shift x 62 mm

| shift x | robot | train (swing-foot share of the load before the lift) | train:lash2.0 (swing-foot share of the load before the lift) | grade (swing-foot share of the load before the lift) |
|---|---|---|---|---|
| 0.50 | +1.90 | +2.41 (0.35) | +2.75 (0.36) | +1.75 (0.49) |
| 0.75 | +1.75 | +1.56 (0.31) | +1.50 (0.26) | +1.66 (0.41) |
| 1.00 | +1.62 | +1.63 (0.35) | +1.79 (0.35) | +1.60 (0.34) |
| 1.10 | +1.56 | +1.60 (0.34) | +1.75 (0.30) | +1.59 (0.30) |
| 1.20 | +1.53 | +1.57 (0.30) | +1.73 (0.27) | +1.61 (0.27) |
| 1.30 | +1.35 | +1.57 (0.27) | +1.83 (0.23) | +1.58 (0.24) |
| 1.40 | +1.34 | +1.67 (0.24) | +1.84 (0.20) | +1.62 (0.21) |

Clamped-foot 30 mm lift, no shift (10-24): steady torso tilt toward the lifted side, deg (stance ankle / hip roll encoder deg; foot rise mm)

| lifted | robot | train | train:lash2.0 | grade |
|---|---|---|---|---|
| R | 5.2 (1.0-1.5 / 0.7-0.9) | 4.47 (1.68 / 0.89; 23.5) | 5.32 (1.74 / 0.88; 22.4) | 2.94 (1.58 / 0.92; 25.7) |
| L | 5.0 (1.0-1.5 / 0.7-0.9) | 4.51 (1.70 / 0.89; 23.5) | 5.35 (1.76 / 0.88; 22.4) | 2.66 (1.46 / 0.83; 26.0) |
