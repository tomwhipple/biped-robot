# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 8/8  | up in 48.7s        |   0.18 |  13.8 |                               - |
| recover_prone_fwd | 8/8  | up in 38.3s        |   0.14 |  11.9 |                               - |

**overall 16/16 seed-pass** (2/2 scenarios clean); falls 0%; wobble 0.16 rad/s; watts 12.8 W; slip 0.7 cm/s
