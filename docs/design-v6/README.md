# Design records and evidence

The dated records behind the current design, and the raw logs and figures its
numbers come from. [DESIGN.md](../../DESIGN.md) is the current design; these
records say how each part of it was decided and measured, as of their dates.
The directory name matches the CAD's (`cad/v6/`); it is the current design,
not a version among others.

## Records

| record | what it decided or measured |
|---|---|
| [2026-09-13-design-record.md](2026-09-13-design-record.md) | the validation record: requirements, kinematics sweeps, Gates A–D, servo choice, body revisions, fall-recovery studies, and **§14 Plan B** (STS3215 everywhere with raised P). Code comments cite its sections |
| [experiments/plan-b-bench/](../../experiments/plan-b-bench/) | the Plan B bench (#73), in its own folder: `gain_bench.py`, the rig (CAD and figures) and its dated sessions -- session 1, the bench servo's registers and the unloaded P ladder; gain-write ack loss (#101) |
| [experiments/stepper/](../../experiments/stepper/README.md) | the host-side quasi-static stepper (an experiment and measuring instrument over the Wi-Fi CLI, not the control path): how a step works, the camera loop, the guards, how to run it safely |
| [experiments/stepper/2026-11-11-robot/](../../experiments/stepper/2026-11-11-robot/README.md) | the first free-standing forward steps (#288): timeline, hip trim and shift per side, landing miss with and without the camera loop, pace ladder, turning, shift and play sweeps, ten falls with causes, what the sim refit concluded, tonight's training queue, and what is not verified |
| [getup-decision-2026-09-17.md](getup-decision-2026-09-17.md) | the get-up decision (two elbowed arms) and **every dead end with its measured reason**, so none is retried |
| [getup-noappendage-2026-09-14.md](getup-noappendage-2026-09-14.md) | the no-appendage get-up search (kip, bear, crow, bridge, skid, bumper): negative, and the hip −90…−100° crouch finding; figures in `figs/` |
| [getup-overload-2026-09-29.md](getup-overload-2026-09-29.md) | the documented STS overload cutoff (regs 34–36) modelled (`sim/sts_servo_model.py`) and run on the scripted seat push: never fires on the 90 → 0 push; a slower tuck and push cut the peak load from 78 % to 66 % |
| [getup-overload-2026-11-10.md](getup-overload-2026-11-10.md) | the cutoff re-run on the current get-up references (`prone_ikc`, `supine_ik`) and plant (STS3250 hip rolls, STS3215 knees, 11.1 V and the 12 V refit): never fires at full strength, but the shoulder peaks at 79 % of stall nominal (83 % worst) and now binds before weakness with weakened servos |
| [study-shoulder-arms.md](study-shoulder-arms.md) | the arm study behind that decision: reach threshold, elbow, mount position |
| [shoulder-girdle.md](shoulder-girdle.md) | shoulders into the torso in the hip plane; assembly order; §11 the get-up re-run on the robot as drawn |
| [arms.md](arms.md) | the arm parts in CAD, their ROM and open items |
| [elbow-servo-upper-arm-2026-10-07.md](elbow-servo-upper-arm-2026-10-07.md) | the elbow servo's case moves from the forearm to the upper arm; both arm links take the leg link's open-U section with end walls; before/after on every gate |
| [2026-11-02-hip-yoke-roll-failure.md](2026-11-02-hip-yoke-roll-failure.md) | the first glued hip yoke's roll horn arm broke on the robot: the fracture read, FEM of the yoke under the servos' stall torques and two leg forces in the print frame, the redesign (toe, fin, webs, idler plate), its swept-clearance checks and its costs |
| [failure_sweep_2026-10-07.md](failure_sweep_2026-10-07.md) | failure modes of the kinematic walk on the robot plant: 434k random walks; roll play, lift height, actuation lag and swing time decide falls and lift |
| [foot_outline_2026-10-07.md](foot_outline_2026-10-07.md) | the printed foot sat 12 mm outboard of the spec; at the spec the feet touch at 2.1° of mutual hip-roll adduction. Gate D margin vs adduction clearance at three sole placements (open, for Tom) |
| [study-yaw-bearing.md](study-yaw-bearing.md) | hip-yaw bearing options A / C / E and their checks; A selected 2026-10-06 (#75) |
| [2026-10-06-power-circuit.md](2026-10-06-power-circuit.md) | the Power circuit milestone (#106–#109): a custom power board (BQ76922 protection and monitor, TPS48111 servo-rail E-stop switch, servo distribution), the Pi on the General Driver's 5 V, the auto-off sequence, telemetry and the bench checks; proposed, with Tom's 2026-10-06 decisions |
| (removed in #327) | the records of the dropped custom power board (rev A and rev B verification, whole-board simulation, pin audit, layout review, quotes) are in git history at fff467f; power lite replaced it |
| [2026-10-24-power-board-off-the-shelf-survey.md](2026-10-24-power-board-off-the-shelf-survey.md) | is anything off the shelf similar and cheaper than the custom power board (Pi HATs, robot power boards, FPV modules, BMS modules, eFuse boards, combinations)? No: the closest four-module set is about $120–125 a robot and misses per-cell telemetry and the servo breaker; the BQ76922EVM is back in stock for bench bring-up |
| [2026-10-24-compute-board-survey.md](2026-10-24-compute-board-survey.md) | Pi-form-factor boards against the Pi 4B: the Pi 5 is the only drop-in; the ROCK 5C V2.1 adds an NPU but not the IMX708 camera; keep the Pi 4B until the vision workload exists |
| [2026-11-02-power-lite-options.md](2026-11-02-power-lite-options.md) | a cheaper power system after the rev B quote (Tom: over $300 and 30+ days for 2): off-the-shelf 3S BMS, manual switch, E-stop dropping a relay on the servo rail, a hand-soldered 2-layer through-hole board; about $128 for 2 robots (about $76 lean) against rev B's $218.54 before shipping; no 3S BMS with both a maker spec and a 12 A rating exists, so the pick needs a bench characterisation |
| [2026-11-04-sole-friction.md](2026-11-04-sole-friction.md) | the sole friction measured on the robot (one foot clamped, the other at half weight): the foot slides at μ ≈ 0.45–0.55 and rotates under hip yaw with ≤ 0.10–0.15 N·m of grip; `sim/sole_friction.py` puts the legs plant at 0.34 N·m (2.3–3.4×), and the measured-sole plant `bimo_biped_v6legs_meas_sole.xml` (μ 0.5, no torsion, pad priority, flat pads) at 0.155 |
| [2026-12-18-lab-world.md](2026-12-18-lab-world.md) | a simulated lab world for the biped from the rover's 12-12 map (#419): a 4.05 x 3.55 m room closed by walls, a 0.55 m doorway into an assumed hallway, 43 collision primitives (footprints measured, heights from a label table), 5 cables as 7 mm capsules, 5.26 m2 of spawn floor; the 12-10 map does not register within 0.15 m; not in the simulator yet |
| [2026-12-18-leg-odometry.md](2026-12-18-leg-odometry.md) | leg odometry (#88) against the overhead tracker on 63 held-out robot walks: 17.9 mm RMS net error, against 55.6 for the commanded strides (40.6 calibrated); the hip servos' load has to correct the roll encoders (32.8 → 12.7 mm sideways), by one value that holds only while both hips give alike; slow track-player walks only |
| [2026-12-18-walk-v9.md](2026-12-18-walk-v9.md) | walking on the torso-v9 armed body (#417): the body against the legs plant every walking policy trains on (upper CoM +34 mm, pitch inertia 5.6×); the open-loop walk studies re-run with the arms held at the rest (robot set sweep 16/18 on v8 → 11/18 on v9, no arm-leg contact, check_assembly clear); the RL set-up on the new `bimo_biped_v6ar_meas_sole.xml` (warm start shape-compatible, held arms steady, torso CoM z/x DR); the legs candidate falls on the armed plant in every walking scenario; three jobs prepared |
| [2026-12-20-leg-odometry-on-board.md](2026-12-20-leg-odometry-on-board.md) | the leg odometry in the firmware (#88), behind `LEG_ODOM=1`, off by default and then byte for byte main's code: where it ticks, the yaw's axes and signs, `stat odom` and the `odom` flight events, its frame on the link, and the commands for the robot session (cost on the ESP32, then walks under the overhead tracker) |
| [2026-12-22-subtree-com.md](2026-12-22-subtree-com.md) | the CoM was scaled about the world origin wherever masses were changed after the compile (CPU and Warp, not MJX's jax pipeline): the dynamics were right, the slip penalty, the walk-shift metric and the card's weight-shift numbers were not; what was published on them |
| [2026-12-22-v9-catch-step.md](2026-12-22-v9-catch-step.md) | why the v9 walk topples forward (#417): it does step, but the foot lands behind a body that leaned before the first step, on particular randomisation draws; the joint-speed penalty is what keeps the swing near 14 mm; a day probe and one pre-committed arm (`sim/catch_step_v9.py`) |
| [2026-12-22-walk-ref-analytic.md](2026-12-22-walk-ref-analytic.md) | an analytic walking reference for the v9 body (#417; `sim/walk_ref_analytic.py`): LIPM weight shift, swing lift, leg IK. It walks open loop on the referee's randomised env: 59/64 draws stand at 0.12 m/s, 48/64 (75 %) also travel ≥ 0.8 m, 81–86 % once the measured servo dead time the referee leaves out is added; with a simple IMU feedback 61–63/64. It tops out at 0.15 m/s (knee speed). `--walk-ref` puts a residual policy on it in both envs. The zero-action referee baseline against b1: better on the open floor, worse in the room; the R1 arm and its gate. §11: the referee's `--servo-chain` (the dead time, act-lag and goal speed training uses, as measured on the robot); under it no subject falls more, students walk ~10 % less in range, and b1's 2 of 9 gate passes become 0 of 9 |
| [2026-12-23-slip-at-sole.md](2026-12-23-slip-at-sole.md) | the slip penalty reads the foot at the CoM, so about 70 % of its charge on the walking teachers is rocking, not slip; `--slip-at-sole` (off by default) reads the lowest pads instead; the training arm for it, pre-committed and not run |
| [2026-12-23-armed-adverse-plants.md](2026-12-23-armed-adverse-plants.md) | grade.py's plants B to E on the armed v9 body (#417): what each number is and where it comes from; none is rescaled, because the give at the hip was only measured at one load; on armed plants B, C and E now replace the sag a run trained with instead of adding to it; six v9 students graded before and after (falls unchanged) |
| [2026-12-23-one-yield-legs-verdicts.md](2026-12-23-one-yield-legs-verdicts.md) | the legs-only verdicts of 12-09 to 12-22 re-read with plant C replacing the sag a run trained with (`GRADE_ONE_YIELD=1`): no pre-committed verdict flips; the recipe's yaw-spin rate share on C falls from 0.61 to 0.34, and the right foot's drag stays its cause |
| [2026-12-23-v9-seed707-yaw.md](2026-12-23-v9-seed707-yaw.md) | why R6 falls on referee seed 707 with a 70° yaw spin (#417; `sim/walk_v9_yaw707.py`, log `walk_v9_seed707_yaw_2026-12-23.txt`). The spin is the forward topple of the residual's lean, pivoting on one toe-corner pad that has no yaw grip, driven by the other foot's sliding friction. Pitch-chain zero offsets at 0, a halved residual or a pitch-free residual remove the fall. No contact-model change does (floor μ never reaches the feet; torsion, `noslip` and elliptic cones were tried). R6's heading drift (30°/m against v3's 11.5) is foot yaw slip on 1–2 pad contacts, not hip yaw. Ranked: training, then calibrate before accepting it, then a heading hold, then the contact model |
| [2026-12-24-walk-ref-firmware.md](2026-12-24-walk-ref-firmware.md) | the analytic walking reference `analytic7` in the firmware (#417; `firmware/components/walkref`, generated from `sim/walk_ref_v6ar_v7.npz`): the tick, its state (19 values, 104 bytes), the residual map. Parity with the Python on 10 golden episodes (stand, 0.12/0.24 m/s, sidestep, turn at the cap, a wall reaction, a rock draw): max 7.7e-6 rad, every branch equal. In the CPU referee's loop for the candidate on 3 × 8 seeds: the same falls and travel within 4 cm. ESP32 code 6.0 KB. Not wired into the main loop; what the firmware SIL still lacks; a bench checklist |
| [2026-12-29-getup-firmware.md](2026-12-29-getup-firmware.md) | the v9 forward get-up in the firmware (#454, #377; `firmware/components/getup`, profile `v6ar`): it plays the recorded reference plus the policy's correction and makes its own phase. With the firmware's own servo goals on the plant it stands 8/8 from the back and 8/8 from the front. The guard that replaces the fall guard until it stands, and the simulated get-ups it was checked against. Not run on the robot |

Records here describe what was true on their date; where one disagrees with
DESIGN.md, DESIGN.md is current. Evidence logs for options not taken (legs-only
and tail get-ups, short arms, the split hip yoke, the first arm brackets) were
removed from the tree on 2026-09-29 and remain in git history.

## Evidence

Logs (`*.txt`, `*.json`) are the verbatim output of the scripts named in their
headers; figures (`*_strip.png`) are filmstrips of the runs. `figs/` holds the
other figures the notes and records show, CAD renders among them (a part
render there is copied by hand from `build/v6/renders`). The ones DESIGN.md
leans on:

| evidence | backs |
|---|---|
| `gateA_geometry_sweep.txt`, `gateB_mixed.txt`, `gateAB_v7.txt` | kinematics and actuator envelope (Gates A, B) |
| `gateCD_sweep*.txt`, `gateD_*.txt` | the open-loop walk across the adversity matrix |
| `no3250_{walk,sweep,envelope,arms_walk,getup}.txt`, `no3250_{walk,arms_walk}_plant17.txt`, `no3250_*_elbow_upper.txt` | Plan B: every gate with STS3215s and raised P; the walk on the regenerated 17-actuator plant; the elbow-servo move against main |
| `getup_search_r6_asdrawn*.txt`, `getup_search_r5_asdrawn*.txt`, `getup_search_shoulder_*.txt`, `getup_search_girdle_*.txt`, `getup_search_hipplane_*.txt`, `getup_search_legroll*.txt` | the get-up on the as-drawn robot, the arm choice, the prone roll |
| `cad_rom_check.txt`, `girdle_check_assembly.txt`, `yaw_bearing_check*.txt`, `yaw_bearing_options_2026-09-29.txt` | the CAD interference gates (`make check-cad` writes each run's output to `build/v6/reports/cad_rom_check.txt`); the A / C / E comparison for #75 (A selected) |
| `getup_overload.txt`, `getup_overload_search.txt`, `getup_overload_r5_2026-11-10.txt`, `getup_overload_2026-11-10.txt` | the get-up against the STS overload cutoff (the two overload records) |
| `current_budget_2026-11-16_refs.txt`, `current_budget_2026-11-16_dwell.txt` | the bus-current budget per power-lite branch: the get-up references and the dwell walk on the robot's servo set (`docs/wiring.md`, #77) |
| `deep_flexion_sweep.txt` | knee 130° / hip flexion limits |

The part masses and the print rollup are written by `make cad` to
`build/v6/reports/parts_v6_rollup.txt`.
