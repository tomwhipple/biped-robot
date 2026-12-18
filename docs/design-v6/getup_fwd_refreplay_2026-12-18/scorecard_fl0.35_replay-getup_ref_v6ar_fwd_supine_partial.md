# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); joint frictionloss 0.35 N*m (not the run's own); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 3/8  | up in 45.7s        |   0.25 |  15.9 |                               - |
| recover_prone_fwd | 5/8  | up in 34.8s        |   0.18 |  13.4 |                               - |

**overall 8/16 seed-pass** (0/2 scenarios clean); falls 0%; wobble 0.22 rad/s; watts 14.7 W; slip 0.8 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_supine_fwd seed 7 (no stand, end height 0.047 m): pelvis +10 cm off the reference at t 7.50 s (reference t 7.50 s, "roll k3")
- recover_supine_fwd seed 107 (no stand, end height 0.117 m): pelvis -10 cm off the reference at t 16.60 s (reference t 16.60 s, "headpike 2")
- recover_supine_fwd seed 207 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 307 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_supine_fwd seed 507 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 40.74 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 7 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.80 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 207 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.80 s (reference t 40.74 s, "rise 1")
- recover_prone_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 29.84 s (reference t 40.78 s, "rise 1")
