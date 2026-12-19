# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); MEASURED servo lag 2.65 Hz (3-stage act-lag cascade); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); servo dead time 40 ms (2 ticks); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 7/8  | up in 45.9s        |   0.24 |  16.4 |                               - |
| recover_prone_fwd | 7/8  | up in 35.0s        |   0.17 |  13.9 |                               - |

**overall 14/16 seed-pass** (0/2 scenarios clean); falls 0%; wobble 0.20 rad/s; watts 15.2 W; slip 0.6 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_supine_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 40.82 s (reference t 40.82 s, "rise 1")
- recover_prone_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 29.90 s (reference t 40.84 s, "rise 1")
