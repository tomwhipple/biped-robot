# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); joint frictionloss 0.05 N*m (not the run's own); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 1/8  | up in 45.7s        |   0.34 |  15.7 |                               - |
| recover_prone_fwd | 4/8  | up in 34.8s        |   0.20 |  10.8 |                               - |

**overall 5/16 seed-pass** (0/2 scenarios clean); falls 0%; wobble 0.27 rad/s; watts 13.3 W; slip 0.9 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_supine_fwd seed 7 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 107 (no stand, end height 0.066 m): pelvis +10 cm off the reference at t 7.34 s (reference t 7.34 s, "roll k3")
- recover_supine_fwd seed 207 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 307 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 507 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 607 (no stand, end height 0.065 m): pelvis +10 cm off the reference at t 7.36 s (reference t 7.36 s, "roll k3")
- recover_supine_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 40.72 s (reference t 40.72 s, "rise 1")
- recover_prone_fwd seed 207 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.80 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 307 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.80 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 507 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.80 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 29.78 s (reference t 40.72 s, "rise 1")
