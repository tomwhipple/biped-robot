# steps5 / stride1 / march5 weight shift, before and after the CoM fix (2026-12-22, #434)

Means over 8 grade seeds, SHAPE_HZ=8, measured-sole plant, `shift_when_up` L-up/R-up. old = main 425e02c6, new = 52bb7acd.
On the play plants (C, and A for prec57-75) rounding alone also moves single walks; see the record.
Plants: A as trained; C play + inset sole; D foot-off sag (6.4 / 2.9). nan: that foot never lifts. Record: docs/design-v6/2026-12-22-subtree-com.md

```
## clock D old L/R | new L/R
prec86_walk_sagdr                    steps5 0.3 robot   -0.57/+0.39 | -0.38/+0.40
prec86_walk_sagdr_s1                 steps5 0.3 robot   -0.50/+0.34 | -0.33/+0.35
prec86_walk_sagdr_s2                 steps5 0.3 robot   -0.43/+0.53 | -0.35/+0.34
prec86_walk_sagdr_s3                 steps5 0.3 robot   -0.47/+0.46 | -0.36/+0.27
prec86_walk_sagdr_s4                 steps5 0.3 robot   -0.55/+0.43 | -0.34/+0.38
prec86_walk_sagdr_s5                 steps5 0.3 robot   -0.52/+0.68 | -0.40/+0.31
prec86_walk_sagdr_s6                 steps5 0.3 robot   -0.60/+0.61 | -0.34/+0.28
prec86_walk_sagdr_s7                 steps5 0.3 robot   -0.52/+0.48 | -0.43/+0.30
prec91_walk_sagdr_dw                 steps5 0.3 robot   -0.64/+0.73 | -0.49/+0.44
prec91_walk_sagdr_dw_s1              steps5 0.3 robot   -0.54/+0.39 | -0.55/+0.41
prec91_walk_sagdr_dw_s2              steps5 0.3 robot   -0.57/+0.54 | -0.41/+0.44
prec91_walk_sagdr_dw_s3              steps5 0.3 robot   -0.53/+0.65 | -0.42/+0.42
prec91_walk_sagdr_dw_s4              steps5 0.3 robot   -0.59/+0.53 | -0.57/+0.40
prec91_walk_sagdr_dw_s5              steps5 0.3 robot   -0.59/+0.77 | -0.44/+0.52
prec91_walk_sagdr_dw_s6              steps5 0.3 robot   -0.58/+0.51 | -0.45/+0.41
prec91_walk_sagdr_dw_s7              steps5 0.3 robot   -0.44/+0.52 | -0.48/+0.40
prec92_walk_sagdr_sw75               steps5 0.3 robot   -0.53/+0.29 | -0.47/+0.19
prec92_walk_sagdr_sw75_s1            steps5 0.3 robot   -0.44/+0.53 | -0.44/+0.29
prec92_walk_sagdr_sw75_s2            steps5 0.3 robot   -0.49/+0.35 | -0.44/+0.27
prec92_walk_sagdr_sw75_s3            steps5 0.3 robot   -0.47/+0.52 | -0.39/+0.33
prec92_walk_sagdr_sw75_s4            steps5 0.3 robot   -0.56/+0.54 | -0.43/+0.40
prec92_walk_sagdr_sw75_s5            steps5 0.3 robot   -0.44/+0.59 | -0.41/+0.36
prec92_walk_sagdr_sw75_s6            steps5 0.3 robot   -0.45/+0.65 | -0.36/+0.34
prec92_walk_sagdr_sw75_s7            steps5 0.3 robot   -0.51/+0.45 | -0.44/+0.33
pass both feet >=0.6: old 1 new 0 of 24 ; best weaker foot old 0.64 new 0.44
old medians DW [0.5775 0.5375] DS [0.476875 0.5225  ] GD [0.516875 0.466875]
new medians DW [0.461875 0.41625 ] DS [0.434375 0.33125 ] GD [0.35875  0.321875]
## clock C old L/R | new L/R
prec86_walk_sagdr                    steps5 0.3 robot   -0.22/+0.32 | -0.26/+0.35
prec86_walk_sagdr_s1                 steps5 0.3 robot   -0.17/+0.33 | -0.26/+0.36
prec86_walk_sagdr_s2                 steps5 0.3 robot   -0.27/+0.19 | -0.37/+0.31
prec86_walk_sagdr_s3                 steps5 0.3 robot   -0.26/+0.22 | -0.40/+0.26
prec86_walk_sagdr_s4                 steps5 0.3 robot   -0.20/+0.22 | -0.16/+0.32
prec86_walk_sagdr_s5                 steps5 0.3 robot   -0.21/+0.20 | -0.31/+0.28
prec86_walk_sagdr_s6                 steps5 0.3 robot   -0.29/+0.33 | -0.29/+0.33
prec86_walk_sagdr_s7                 steps5 0.3 robot   -0.39/+0.31 | -0.58/+0.33
prec91_walk_sagdr_dw                 steps5 0.3 robot   -0.39/+0.27 | -0.29/+0.28
prec91_walk_sagdr_dw_s1              steps5 0.3 robot   -0.40/+0.37 | -0.41/+0.41
prec91_walk_sagdr_dw_s2              steps5 0.3 robot   -0.19/+0.31 | -0.26/+0.37
prec91_walk_sagdr_dw_s3              steps5 0.3 robot   -0.18/+0.36 | -0.28/+0.39
prec91_walk_sagdr_dw_s4              steps5 0.3 robot   -0.44/+0.33 | -0.35/+0.36
prec91_walk_sagdr_dw_s5              steps5 0.3 robot   -0.35/+0.38 | -0.32/+0.47
prec91_walk_sagdr_dw_s6              steps5 0.3 robot   -0.39/+0.30 | -0.28/+0.33
prec91_walk_sagdr_dw_s7              steps5 0.3 robot   -0.21/+0.13 | -0.30/+0.25
prec92_walk_sagdr_sw75               steps5 0.3 robot   -0.32/+0.14 | -0.46/+0.27
prec92_walk_sagdr_sw75_s1            steps5 0.3 robot   -0.28/+0.20 | -0.47/+0.31
prec92_walk_sagdr_sw75_s2            steps5 0.3 robot   -0.24/+0.29 | -0.42/+0.31
prec92_walk_sagdr_sw75_s3            steps5 0.3 robot   -0.24/+0.24 | -0.31/+0.30
prec92_walk_sagdr_sw75_s4            steps5 0.3 robot   -0.35/+0.23 | -0.35/+0.26
prec92_walk_sagdr_sw75_s5            steps5 0.3 robot   -0.25/+0.40 | -0.39/+0.38
prec92_walk_sagdr_sw75_s6            steps5 0.3 robot   -0.21/+0.34 | -0.39/+0.34
prec92_walk_sagdr_sw75_s7            steps5 0.3 robot   -0.26/+0.60 | -0.48/+0.45
pass both feet >=0.6: old 0 new 0 of 24 ; best weaker foot old 0.37 new 0.45
old medians DW [0.370625 0.3225  ] DS [0.254375 0.264375] GD [0.236875 0.265625]
new medians DW [0.295   0.36625] DS [0.40375  0.305625] GD [0.299375 0.321875]
## inset D old L/R | new L/R
prec72_walk_ppsi                     steps5 0.3 robot   -0.62/+0.43 | -0.63/+0.42
prec72_walk_ppsi_s1                  steps5 0.3 robot   -0.44/+0.29 | -0.49/+0.51
prec72_walk_ppsi_s2                  steps5 0.3 robot   -0.64/+0.45 | -0.49/+0.35
prec76_walk_ppsi_trim                steps5 0.3 robot   -0.43/+0.34 | -0.52/+0.39
prec76_walk_ppsi_trim_s1             steps5 0.3 robot   -0.49/+0.31 | -0.48/+0.40
prec76_walk_ppsi_trim_s2             steps5 0.3 robot   -0.43/+0.51 | -0.44/+0.45
prec77_walk_si_l3_full               steps5 0.3 robot   -0.41/+0.44 | -0.61/+0.46
prec77_walk_si_l3                    steps5 0.3 robot   -0.51/+0.48 | -0.50/+0.57
prec77_walk_si_l3_s1                 steps5 0.3 robot   -0.38/+0.40 | -0.49/+0.40
prec77_walk_si_l3_s2                 steps5 0.3 robot   -0.43/+0.32 | -0.65/+0.45
prec78_walk_si_side                  steps5 0.3 robot   -0.50/+0.34 | -0.56/+0.44
prec78_walk_si_side_s1               steps5 0.3 robot   -0.54/+0.26 | -0.68/+0.48
prec78_walk_si_side_s2               steps5 0.3 robot   -0.47/+0.39 | -0.55/+0.32
prec79_walk_si_slow                  steps5 0.3 robot   -0.51/+0.35 | -0.55/+0.53
prec79_walk_si_slow_s1               steps5 0.3 robot   -0.39/+0.40 | -0.62/+0.50
prec79_walk_si_slow_s2               steps5 0.3 robot   -0.47/+0.40 | -0.64/+0.45
prec80_walk_si_l3_scratch_p200       steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch_s1         steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch_s2         steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch               steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch_s1            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch_s2            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec82_walk_si_sw75                  steps5 0.3 robot   -0.54/+0.26 | -0.55/+0.36
prec82_walk_si_sw75_s1               steps5 0.3 robot   -0.49/+0.32 | -0.46/+0.38
prec82_walk_si_sw75_s2               steps5 0.3 robot   -0.50/+0.38 | -0.60/+0.39
prec82_walk_si_sw75_s3               steps5 0.3 robot   -0.49/+0.31 | -0.54/+0.42
prec83_walk_si_l3_sw75               steps5 0.3 robot   -0.48/+0.37 | -0.55/+0.47
prec83_walk_si_l3_sw75_s1            steps5 0.3 robot   -0.46/+0.51 | -0.48/+0.40
prec83_walk_si_l3_sw75_s2            steps5 0.3 robot   -0.41/+0.44 | -0.63/+0.60
prec83_walk_si_l3_sw75_s3            steps5 0.3 robot   -0.48/+0.26 | -0.57/+0.51
prec84_walk_si_slow_sw75             steps5 0.3 robot   -0.59/+0.38 | -0.65/+0.55
prec84_walk_si_slow_sw75_s1          steps5 0.3 robot   -0.49/+0.35 | -0.57/+0.57
prec84_walk_si_slow_sw75_s2          steps5 0.3 robot   -0.47/+0.44 | -0.58/+0.55
prec84_walk_si_slow_sw75_s3          steps5 0.3 robot   -0.46/+0.64 | -0.65/+0.56
pass both feet >=0.6: old 0 new 0 of 35 ; best weaker foot old 0.48 new 0.60
## inset C old L/R | new L/R
prec72_walk_ppsi                     steps5 0.3 robot   -0.48/+0.57 | -0.56/+0.43
prec72_walk_ppsi_s1                  steps5 0.3 robot   -0.42/+0.42 | -0.50/+0.39
prec72_walk_ppsi_s2                  steps5 0.3 robot   -0.52/+0.38 | -0.46/+0.36
prec76_walk_ppsi_trim                steps5 0.3 robot   -0.36/+0.50 | -0.52/+0.40
prec76_walk_ppsi_trim_s1             steps5 0.3 robot   -0.46/+0.40 | -0.53/+0.40
prec76_walk_ppsi_trim_s2             steps5 0.3 robot   -0.31/+0.39 | -0.44/+0.38
prec77_walk_si_l3_full               steps5 0.3 robot   -0.40/+0.60 | -0.57/+0.42
prec77_walk_si_l3                    steps5 0.3 robot   -0.45/+0.54 | -0.46/+0.48
prec77_walk_si_l3_s1                 steps5 0.3 robot   -0.35/+0.64 | -0.54/+0.50
prec77_walk_si_l3_s2                 steps5 0.3 robot   -0.34/+0.56 | -0.55/+0.46
prec78_walk_si_side                  steps5 0.3 robot   -0.44/+0.51 | -0.54/+0.51
prec78_walk_si_side_s1               steps5 0.3 robot   -0.58/+0.28 | -0.63/+0.32
prec78_walk_si_side_s2               steps5 0.3 robot   -0.42/+0.43 | -0.48/+0.31
prec79_walk_si_slow                  steps5 0.3 robot   -0.51/+0.43 | -0.56/+0.49
prec79_walk_si_slow_s1               steps5 0.3 robot   -0.36/+0.41 | -0.62/+0.42
prec79_walk_si_slow_s2               steps5 0.3 robot   -0.47/+0.28 | -0.57/+0.28
prec80_walk_si_l3_scratch_p200       steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch_s1         steps5 0.3 robot   +nan/+nan | +nan/+nan
prec80_walk_si_l3_scratch_s2         steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch               steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch_s1            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec81_walk_si_scratch_s2            steps5 0.3 robot   +nan/+nan | +nan/+nan
prec82_walk_si_sw75                  steps5 0.3 robot   -0.43/+0.44 | -0.57/+0.38
prec82_walk_si_sw75_s1               steps5 0.3 robot   -0.38/+0.39 | -0.46/+0.39
prec82_walk_si_sw75_s2               steps5 0.3 robot   -0.44/+0.45 | -0.53/+0.40
prec82_walk_si_sw75_s3               steps5 0.3 robot   -0.40/+0.59 | -0.51/+0.42
prec83_walk_si_l3_sw75               steps5 0.3 robot   -0.49/+0.39 | -0.55/+0.45
prec83_walk_si_l3_sw75_s1            steps5 0.3 robot   -0.39/+0.34 | -0.52/+0.41
prec83_walk_si_l3_sw75_s2            steps5 0.3 robot   -0.34/+0.67 | -0.57/+0.53
prec83_walk_si_l3_sw75_s3            steps5 0.3 robot   -0.38/+0.58 | -0.55/+0.49
prec84_walk_si_slow_sw75             steps5 0.3 robot   -0.64/+0.35 | -0.53/+0.47
prec84_walk_si_slow_sw75_s1          steps5 0.3 robot   -0.36/+0.63 | -0.47/+0.52
prec84_walk_si_slow_sw75_s2          steps5 0.3 robot   -0.36/+0.42 | -0.48/+0.40
prec84_walk_si_slow_sw75_s3          steps5 0.3 robot   -0.38/+0.36 | -0.59/+0.43
pass both feet >=0.6: old 0 new 0 of 35 ; best weaker foot old 0.48 new 0.53
## ws A old L/R | new L/R
prec16_f075_js20                     stride1 0.3 robot  -0.22/+0.16 | -0.35/+0.17
prec16_f075_js20                     steps5 0.3 robot   -0.39/+0.50 | -0.35/+0.28
prec42_ws1                           stride1 0.3 robot  -0.30/+0.27 | -0.40/+0.29
prec42_ws1                           steps5 0.3 robot   -0.49/+0.49 | -0.40/+0.39
prec43_ws2                           stride1 0.3 robot  -0.35/+0.25 | -0.51/+0.24
prec43_ws2                           steps5 0.3 robot   -0.53/+0.71 | -0.51/+0.34
prec44_sh35_ws1                      stride1 0.3 robot  -0.38/+0.23 | -0.47/+0.25
prec44_sh35_ws1                      steps5 0.3 robot   -0.52/+0.64 | -0.50/+0.46
prec45_ws1_only                      stride1 0.3 robot  -0.33/+0.26 | -0.45/+0.28
prec45_ws1_only                      steps5 0.3 robot   -0.52/+0.52 | -0.46/+0.37
prec46_sw35                          stride1 0.3 robot  -0.27/+0.28 | -0.51/+0.31
prec46_sw35                          steps5 0.3 robot   -0.35/+0.58 | -0.51/+0.43
prec47_sw50                          stride1 0.3 robot  -0.24/+0.20 | -0.42/+0.20
prec47_sw50                          steps5 0.3 robot   -0.35/+0.54 | -0.42/+0.43
prec48_s2t_sw35                      stride1 0.3 robot  -0.34/+0.34 | -0.50/+0.36
prec48_s2t_sw35                      steps5 0.3 robot   -0.44/+0.66 | -0.55/+0.46
prec49_ws2_sw35                      stride1 0.3 robot  -0.39/+0.37 | -0.56/+0.39
prec49_ws2_sw35                      steps5 0.3 robot   -0.58/+0.58 | -0.56/+0.42
prec50_sw35_s1                       stride1 0.3 robot  -0.25/+0.23 | -0.40/+0.25
prec50_sw35_s1                       steps5 0.3 robot   -0.41/+0.51 | -0.40/+0.34
prec51_sw35_lead0                    stride1 0.3 robot  -0.29/+0.28 | -0.42/+0.30
prec51_sw35_lead0                    steps5 0.3 robot   -0.44/+0.36 | -0.42/+0.36
pass both feet >=0.6: old 0 new 0 of 22 ; best weaker foot old 0.58 new 0.46
## march A old L/R | new L/R
prec52_march                         march5 robot       +nan/+0.63 | +nan/+0.60
prec53_march_noref                   march5 robot       +nan/+nan | +nan/+nan
prec54_march6                        march5 robot       +nan/+nan | +nan/+nan
prec55_march_s1                      march5 robot       -0.65/+nan | -0.66/+nan
prec56_march_s2                      march5 robot       -0.69/+nan | -0.79/+nan
prec57_march_rs                      march5 robot       +nan/+nan | +nan/+nan
prec59_march_rs_s1                   march5 robot       -0.75/+nan | -0.84/+nan
prec60_march_rs_s2                   march5 robot       +nan/+0.53 | +nan/+0.56
prec68_march_pp                      march5 robot       -0.71/+nan | -0.82/+nan
prec68_march_pp_s1                   march5 robot       -0.63/+nan | -0.70/+nan
prec68_march_pp_s2                   march5 robot       -0.78/+nan | -0.87/+nan
prec69_slow_pp                       march5 robot       -0.81/+nan | -0.94/+nan
prec69_slow_pp_s1                    march5 robot       -0.67/+nan | -0.76/+nan
prec69_slow_pp_s2                    march5 robot       -0.70/+nan | -0.80/+nan
prec70_slowlift_pp                   march5 robot       -0.69/+nan | -0.75/+nan
prec70_slowlift_pp_s1                march5 robot       -0.76/+nan | -0.86/+nan
prec70_slowlift_pp_s2                march5 robot       -0.64/+nan | -0.74/+nan
prec71_mir_pp                        march5 robot       +nan/+0.61 | +nan/+0.67
prec71_mir_pp_s1                     march5 robot       +nan/+0.55 | +nan/+0.62
prec71_mir_pp_s2                     march5 robot       +nan/+0.61 | +nan/+0.69
prec73_march_ul                      march5 robot       +nan/+0.64 | +nan/+0.69
prec73_march_ul_s1                   march5 robot       +nan/+0.61 | +nan/+0.67
prec73_march_ul_s2                   march5 robot       +nan/+0.61 | +nan/+0.67
prec74_march_both                    march5 robot       +nan/+0.63 | +nan/+0.69
prec74_march_both_s1                 march5 robot       +nan/+nan | +nan/+nan
prec74_march_both_s2                 march5 robot       -0.60/+nan | -0.67/+nan
prec75_mboth_si                      march5 robot       +nan/+nan | +nan/+nan
prec75_mboth_si_s1                   march5 robot       +nan/+nan | +nan/+nan
prec75_mboth_si_s2                   march5 robot       +nan/+0.68 | +nan/+0.72
prec88_march_both_sagdr              march5 robot       +nan/+0.68 | +nan/+0.76
prec88_march_both_sagdr_s1           march5 robot       +nan/+0.64 | +nan/+0.67
prec88_march_both_sagdr_s2           march5 robot       +nan/+0.72 | +nan/+0.76
prec88_march_both_sagdr_s3           march5 robot       +nan/+0.59 | +nan/+0.64
prec89_march_ul_sagdr                march5 robot       +nan/+0.63 | +nan/+0.66
prec89_march_ul_sagdr_s1             march5 robot       +nan/+0.64 | +nan/+0.67
prec89_march_ul_sagdr_s2             march5 robot       +nan/+0.60 | +nan/+0.67
prec89_march_ul_sagdr_s3             march5 robot       +nan/+0.62 | +nan/+0.67
prec90_march_both_sagdr_i86          march5 robot       +nan/+0.58 | +nan/+0.58
prec90_march_both_sagdr_i86_s1       march5 robot       +nan/+0.65 | +nan/+0.68
prec90_march_both_sagdr_i86_s2       march5 robot       +nan/+0.67 | +nan/+0.71
prec90_march_both_sagdr_i86_s3       march5 robot       +nan/+0.61 | +nan/+0.64
prec93_march_both_sagdr_dw           march5 robot       +nan/+0.67 | +nan/+0.71
prec93_march_both_sagdr_dw_s1        march5 robot       +nan/+0.75 | +nan/+0.79
prec93_march_both_sagdr_dw_s2        march5 robot       +nan/+0.75 | +nan/+0.79
prec93_march_both_sagdr_dw_s3        march5 robot       +nan/+0.68 | +nan/+0.72
## march D old L/R | new L/R
prec52_march                         march5 robot       +nan/+0.65 | +nan/+0.56
prec53_march_noref                   march5 robot       +nan/+nan | +nan/+nan
prec54_march6                        march5 robot       +nan/+nan | +nan/+nan
prec55_march_s1                      march5 robot       -0.61/+nan | -0.65/+nan
prec56_march_s2                      march5 robot       -0.67/+nan | -0.76/+nan
prec57_march_rs                      march5 robot       +nan/+nan | +nan/+nan
prec59_march_rs_s1                   march5 robot       -0.73/+nan | -0.80/+nan
prec60_march_rs_s2                   march5 robot       -0.11/+0.61 | -0.13/+0.66
prec68_march_pp                      march5 robot       -0.64/+nan | -0.74/+nan
prec68_march_pp_s1                   march5 robot       -0.57/+nan | -0.63/+nan
prec68_march_pp_s2                   march5 robot       -0.69/+nan | -0.76/+nan
prec69_slow_pp                       march5 robot       -0.68/+nan | -0.75/+nan
prec69_slow_pp_s1                    march5 robot       -0.59/+nan | -0.66/+nan
prec69_slow_pp_s2                    march5 robot       -0.61/+nan | -0.69/+nan
prec70_slowlift_pp                   march5 robot       -0.64/+nan | -0.68/+nan
prec70_slowlift_pp_s1                march5 robot       -0.67/+nan | -0.72/+nan
prec70_slowlift_pp_s2                march5 robot       -0.65/+nan | -0.71/+nan
prec71_mir_pp                        march5 robot       -0.31/+0.55 | -0.43/+0.58
prec71_mir_pp_s1                     march5 robot       +nan/+0.48 | +nan/+0.49
prec71_mir_pp_s2                     march5 robot       +nan/+0.50 | +nan/+0.52
prec73_march_ul                      march5 robot       -0.20/+0.73 | -0.33/+0.77
prec73_march_ul_s1                   march5 robot       -0.14/+0.87 | -0.25/+0.76
prec73_march_ul_s2                   march5 robot       -0.06/+0.82 | -0.13/+0.71
prec74_march_both                    march5 robot       -0.02/+0.80 | -0.09/+0.85
prec74_march_both_s1                 march5 robot       +nan/+nan | +nan/+nan
prec74_march_both_s2                 march5 robot       -0.62/+nan | -0.70/+nan
prec75_mboth_si                      march5 robot       +nan/+nan | +nan/+nan
prec75_mboth_si_s1                   march5 robot       +nan/+nan | +nan/+nan
prec75_mboth_si_s2                   march5 robot       -0.00/+1.07 | -0.10/+0.77
prec88_march_both_sagdr              march5 robot       +nan/+0.69 | +nan/+0.77
prec88_march_both_sagdr_s1           march5 robot       +nan/+0.64 | +nan/+0.68
prec88_march_both_sagdr_s2           march5 robot       +nan/+0.72 | +nan/+0.76
prec88_march_both_sagdr_s3           march5 robot       +nan/+0.60 | +nan/+0.64
prec89_march_ul_sagdr                march5 robot       +nan/+0.64 | +nan/+0.66
prec89_march_ul_sagdr_s1             march5 robot       +nan/+0.65 | +nan/+0.69
prec89_march_ul_sagdr_s2             march5 robot       +nan/+0.60 | +nan/+0.67
prec89_march_ul_sagdr_s3             march5 robot       +nan/+0.63 | +nan/+0.68
prec90_march_both_sagdr_i86          march5 robot       +nan/+0.57 | +nan/+0.59
prec90_march_both_sagdr_i86_s1       march5 robot       +nan/+0.64 | +nan/+0.68
prec90_march_both_sagdr_i86_s2       march5 robot       +nan/+0.68 | +nan/+0.72
prec90_march_both_sagdr_i86_s3       march5 robot       +nan/+0.61 | +nan/+0.64
prec93_march_both_sagdr_dw           march5 robot       +nan/+0.68 | +nan/+0.71
prec93_march_both_sagdr_dw_s1        march5 robot       +nan/+0.75 | +nan/+0.79
prec93_march_both_sagdr_dw_s2        march5 robot       +nan/+0.75 | +nan/+0.79
prec93_march_both_sagdr_dw_s3        march5 robot       +nan/+0.68 | +nan/+0.73
```
