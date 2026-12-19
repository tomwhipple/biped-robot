# Precision scorecard - diag_refreplay_fwd [reference replay]
_claim: **reference replay**; hardware-claim (no payload (camera in the modelled head), 4 ms latency, 0.7 deg backlash, DR, IMU obs); joint frictionloss 0.35 N*m (not the run's own); REFERENCE REPLAY getup_ref_v6ar_fwd_prone.npz (zero action, hold); 8 seeds/scenario; plant bimo_biped_v6ar_meas.xml_

| scenario       | pass | headline           | wobble | watts | swings >= 3 cm / median peak cm |
|----------------|------|--------------------|--------|-------|---------------------------------|
| recover_prone_fwd | 8/8  | up in 39.8s        |   0.14 |  14.6 |                               - |

**overall 8/8 seed-pass** (1/1 scenarios clean); falls 0%; wobble 0.14 rad/s; watts 14.6 W; slip 0.5 cm/s
