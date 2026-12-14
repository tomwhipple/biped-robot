# The track player's arm channel (#84 step 2), 2026-11-30

> Dated record. Host, SIL and simulation only: no hardware was touched,
> nothing was flashed. Builds on step 1
> ([2026-11-30-getup-track-playback.md](2026-11-30-getup-track-playback.md),
> PR #382), which specified this channel. Code: `gaitplay/track.h`,
> `firmware/main/cli.cpp` (`track`), `firmware/host/sil_gait.cpp`,
> `tools/getup_track.py --arms`; tests: `firmware/host/test_gaitplay.cpp`,
> `tests/test_getup_track.py`; the run's report:
> [getup-arm-channel-2026-11-30.json](getup-arm-channel-2026-11-30.json).

## What was built

The spec of step 1, as written, plus the lead-in guard.

| | |
|---|---|
| frame | 54 hex digits: the 42 of a leg frame, then `R_shoulder R_elbow L_shoulder L_elbow` goal ticks (`gaitplay::kArmJointNames`). The first 42 digits of an arm frame are the leg frame of the same goals |
| opt-in | a track is all leg frames or all arm frames, decided by its first frame (rest frames included); `track add` refuses the other kind ("a leg-only frame on an arm track"), `track clear` forgets it |
| unfitted arms | `track add` refuses any arm frame while an arm joint is NOT FITTED in `cal` (#368: blob v4 migrates them NOT FITTED until `cal set` in the plant frame); `track play` of an arm track checks all 4 again, and torque on each |
| playing | the arms are interpolated (Catmull-Rom), held, stopped and rested exactly like the legs, in the same `Track` |
| envelope | every arm tick is clamped to `mech_envelope.h` (`clampTicks`) each tick, like the legs; the tool clamps the goals first in degrees and reports it (shoulder ±360 never clamps; elbow −100 … +79) |
| lead-in | the arms join the legs' min-jerk lead-in from where they are (`startSmooth`); see the guard below |
| line | 3 arm frames a `track add` line (175 characters; the CLI line is 192) |
| memory | `sizeof(Track)` 5.3 → 6.5 KB (5444 → 6656 bytes), heap, at the first `track` command |
| SIL | `sil_gait_add` takes either form (−3 = a mix), `sil_gait_arms` returns the arms of the last tick, `sil_gait_is_arms` |

**Leg tracks are unchanged.** The leg path interpolates, samples and clamps
12 joints exactly as before (the arm slots of a leg track are not touched;
`testLegTrackUnchangedByTheArmChannel`). The existing gaitplay host tests,
every SIL gait test (`tests/test_{getup_track,lift_gate,cmd_*,ankle_learner,
moving_lift,mimic_volume_ref,pre_hike,td_pause,polls_in_ss}.py`, 246 tests
through the rebuilt `libctrl_sil`) pass, and `tools/getup_track.py`'s
legs-only sessions (the whole get-up, `--motion tuck`) are byte-identical to
step 1's tool. The tool's legs-only program is also the same whether the arms
are fitted or not (tested).

## The lead-in hazard, and how it is handled

The reference starts with the arms overhead (shoulder +180°, elbow 0°). The
robot's arms rest folded (home: shoulder −15°, elbow −100°). `track play`
leads every joint from where it is to the first frame in joint space, so from
the fold each shoulder swings 195° **backwards through +90°**: on a robot
lying on its back, into the floor.

No converter preamble can avoid it. The other way round (forward, through
−90° to −180°) arrives at the same physical pose as +180°, but the reference
then goes on 180 → 60 → 0 → 60, so the encoder would have to hold both −180°
and +180°: 360°, more than the servo's one turn of position (0 … 4095).
So:

- **firmware:** `track play` of an arm track reads each arm's position and
  refuses while any arm is more than **20°** (`kTrackArmLeadTicks`, 228
  ticks) from its first goal, naming the arm, its position and its goal. A
  leg track is not affected. `track play ... armlead` allows the swing on
  purpose (bench, arms free, robot upright);
- **procedure:** before a floor go the operator places the arms at the
  first frame (overhead) and then plays; never `armlead` lying down;
- **tool:** `--arms` prints the first frame's arm angles ("ARM START") and,
  when the swing from home passes +90°, says so; the session never contains
  `armlead`.

## The tool: `tools/getup_track.py --arms`

- Refused while the given `cal show` lists any arm NOT FITTED (#368).
- Refused while the reference's arm angles run off an arm's encoder under
  that calibration. As mounted (home −15° at tick 2048) a shoulder's encoder
  reaches −195 … +165°, so the reference's 0 … 180° is refused, with the
  reason: re-centre the shoulder (servo-map.md §3.2) and `cal set` its row.
  With the encoder's middle at plant +82.5° (reach −97.5 … +262.4°) it plays.
- **Tolerance.** 16 goals a frame need more frames: at the legs' 0.5° the
  whole get-up is 131-160 frames, past the 128-frame queue. With `--arms` the
  legs fit within **0.6°** (`--tol-deg`; every leg hold still gets its four
  flat frames) and the arms within **2°** (`--arm-tol-deg`; the arms' holds
  get no frames of their own): **124 frames**, the whole 28.3 s still
  queued before play, no link needed. A tighter fit plays the get-up a
  motion range at a time (`--motion`).

## Validation (CPU only)

Calibration: the dry-run leg rows, every arm fitted, shoulders re-centred as
above (the test's `_arm_cal`).

**Through the firmware's own code** (`libctrl_sil`, `sil_gait_*`): the
firmware plays bit for bit what the host predicts, arms included. Against the
reference: legs max 0.53°, arms **max 1.76°, rms 0.12°** over 1417 ticks; lag
0; the last frame holds. A mixed track and a 53-digit frame are refused.

**On the plant, open loop** (`--validate --plant 216`,
`sim/getup_track_replay.py`): the legs AND the arms as
the firmware played them (124 frames, legs 0.6°, arms 2°), the 216-condition
grid, standing judged 2 s after the last target (5 min on 6 CPU workers):

| servo set | reference (all 17 joints) | track legs + track arms | track legs, arms held at home |
|---|---|---|---|
| design | 144/216 (fric 0.05: 24/72, 0.35: 60/72, 0.5: 60/72) | **144/216**, the same conditions | 0/216 |
| as built | 60/216 (0/72, 24/72, 36/72) | **61/216** (0/72, 24/72, 37/72) | 0/216 |

The played program stands everywhere the reference stands, on both servo
sets; it differs in one condition only, where it stands and the reference
does not (as built, fric 0.5, μ 0.5, play 4, stall 0.85, mass 110 %, tilt
10°). The looser fit (legs 0.6°, arms 2°) costs nothing on the plant. Report:
[getup-arm-channel-2026-11-30.json](getup-arm-channel-2026-11-30.json).

## Conflicts with the flash-pending PRs

- **#355** (`fw/cli-no-stall-297`) and **#360** (`fw/posetick-task-297`) both
  rewrite `track steps` (one buffered reply) in `cmdTrack`, and #360 moves
  the pose tick into its own task. This PR leaves `track steps`, `clear`,
  `stop`, `halt`, `rest`, the status reply and the pose tick alone. Its
  `cli.cpp` hunks: the `s_track_bus` declaration, `trackTick`'s clamp loop,
  a helper before `cmdLiftgate`, `track add`'s frame loop, `track play`'s
  token and joint loops, the usage line. None overlaps their hunks; `git
  merge-tree` of this branch with each reports no conflict (checked
  2026-11-30). Under #360 `trackTick` runs in the bench loop task under the
  bench lock; the arm channel adds no state outside the existing `s_track_*`
  block, so it follows the same rule.
- `track play`'s new position reads (4 arms) take the bus from the
  housekeeping task like `startSmooth`'s; on an arm track only.

## Left

- The arms calibrated in the plant frame on the robot (#368) and the
  shoulders re-centred (servo-map.md §3.2): until then every arm frame is
  refused on the robot, as intended.
- The bench check of an arm track (upright, arms free; `armlead` allowed
  there) before any floor go; then step 3 as in the step-1 record.
- Flash: this changes the firmware; it rides the next flash after #355 /
  #360.
