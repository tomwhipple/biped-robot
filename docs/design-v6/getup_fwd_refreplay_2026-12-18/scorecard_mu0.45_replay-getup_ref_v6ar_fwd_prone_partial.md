# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); REFERENCE REPLAY getup_ref_v6ar_fwd_prone.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_prone_fwd | 4/8  | up in 36.3s        |   0.19 |  10.9 |                               - |

**overall 4/8 seed-pass** (0/1 scenarios clean); falls 0%; wobble 0.19 rad/s; watts 10.9 W; slip 0.8 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_prone_fwd seed 7 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 31.26 s (reference t 31.26 s, "rise 1")
- recover_prone_fwd seed 107 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 31.26 s (reference t 31.26 s, "rise 1")
- recover_prone_fwd seed 607 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 31.26 s (reference t 31.26 s, "rise 1")
- recover_prone_fwd seed 707 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 31.28 s (reference t 31.28 s, "rise 1")
