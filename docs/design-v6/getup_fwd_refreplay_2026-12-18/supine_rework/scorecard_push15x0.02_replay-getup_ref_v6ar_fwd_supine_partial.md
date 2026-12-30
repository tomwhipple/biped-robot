# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); push stress 15 N @ 0.02/tick (not the hardware claim); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 7/8  | up in 48.7s        |   0.20 |  15.4 |                               - |
| recover_prone_fwd | 8/8  | up in 38.3s        |   0.15 |  14.3 |                               - |

**overall 15/16 seed-pass** (1/2 scenarios clean); falls 0%; wobble 0.18 rad/s; watts 14.8 W; slip 0.6 cm/s

## Reference replay: where the failed seeds left the reference

_first tick the pelvis is > 10 cm off the reference's height at the same phase, and the reference keyframe there_

- recover_supine_fwd seed 607 (up at 48.7 s, end height 0.069 m): pelvis -12 cm off the reference at t 58.98 s (reference t 58.98 s, "straight")
