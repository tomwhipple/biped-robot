# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); MEASURED servo lag 2.65 Hz (3-stage act-lag cascade); REFERENCE REPLAY getup_ref_v6ar_fwd_prone.npz (zero action, hold); servo dead time 40 ms (2 ticks); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_prone_fwd | 6/8  | up in 36.5s        |   0.17 |  13.8 |                               - |

**overall 6/8 seed-pass** (0/1 scenarios clean); falls 0%; wobble 0.17 rad/s; watts 13.8 W; slip 0.6 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_prone_fwd seed 7 (no stand, end height 0.047 m): pelvis -10 cm off the reference at t 31.36 s (reference t 31.36 s, "rise 1")
- recover_prone_fwd seed 707 (no stand, end height 0.046 m): pelvis -10 cm off the reference at t 31.40 s (reference t 31.40 s, "rise 1")
