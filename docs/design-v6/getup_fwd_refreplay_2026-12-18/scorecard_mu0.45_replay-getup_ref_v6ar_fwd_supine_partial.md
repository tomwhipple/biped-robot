# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 7/8  | up in 45.7s        |   0.26 |  15.2 |                               - |
| recover_prone_fwd | 6/8  | up in 34.8s        |   0.18 |  11.2 |                               - |

**overall 13/16 seed-pass** (0/2 scenarios clean); falls 0%; wobble 0.22 rad/s; watts 13.2 W; slip 0.7 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_supine_fwd seed 7 (no stand, end height 0.047 m): pelvis +10 cm off the reference at t 7.50 s (reference t 7.50 s, "roll k3")
- recover_prone_fwd seed 7 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.76 s (reference t 40.70 s, "rise 1")
- recover_prone_fwd seed 107 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 29.76 s (reference t 40.70 s, "rise 1")
