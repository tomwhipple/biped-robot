# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); MEASURED servo lag 2.65 Hz (3-stage act-lag cascade); REFERENCE REPLAY getup_ref_v6ar_fwd_supine.npz (zero action, hold); servo dead time 40 ms (2 ticks); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_supine_fwd | 8/8  | up in 48.9s        |   0.18 |  15.3 |                               - |
| recover_prone_fwd | 8/8  | up in 38.5s        |   0.14 |  14.7 |                               - |

**overall 16/16 seed-pass** (2/2 scenarios clean); falls 0%; wobble 0.16 rad/s; watts 15.0 W; slip 0.6 cm/s
