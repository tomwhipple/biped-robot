# The get-up on the track player (#84 step 1), 2026-11-30

> Dated record. Simulation and host tests only: no hardware was touched, nothing
> was flashed. Tool: `tools/getup_track.py`; plant replay:
> `sim/getup_track_replay.py`; tests: `tests/test_getup_track.py`; the run's
> report: [getup-track-2026-11-30.json](getup-track-2026-11-30.json).

## Verdict

The existing track player (`track add` / `track play`, `gaitplay::Track`, #297
B2 / #300) **carries the legs of the supine get-up as it is**, with no firmware
change: the whole 28.3 s reference fits the 128-frame queue (122 frames at
0.5° tolerance), so it is uploaded before `track play` and plays on the robot's
clock with no link at all. It **cannot carry the arms**: a frame holds the 12
leg joints only (`gaitplay::kJoints`), and the seat push is an arm push. The
legs alone do not get up: 0/216 in the plant with the arms held at home, against
144/216 for the reference. So:

- step 2 (the bench hip tuck) can run on today's firmware with this program;
- step 3 (the floor replay) needs an arm channel in the track, the arms
  calibrated (#368), and the shoulders' encoders re-centred (below). No arm
  channel was added in this step: the arms cannot be driven before #368, and
  the reference's arm path does not fit the shoulders' encoder as they are
  mounted, so the channel is specified here instead.

## What the track player does with the get-up

| question | answer |
|---|---|
| joints | the 12 legs (`kLegJoints` order). No neck, no arms. `track play` refuses unless all 12 are fitted and torqued |
| length | 128 frames queued; frames are dropped as they pass, so a longer program can be appended while it plays (track_host.py's rolling upload). The get-up needs 122 frames, so it is all queued before play |
| timing | frames on integer ms (12-bit gap, ≤ 4095 ms); Catmull-Rom between frames at the 50 Hz pose tick; the get-up's frames sit on the reference's own 20 ms grid, so the played clock is the reference's clock (lag 0) |
| phase / trim | phase 0, no `kLift`: the stance trim never engages; the session plays `notrim` (open loop) |
| ending | each motion's last frame carries `kStepEnd` and no `kRest` frame is sent: the track ends holding the last frame (`kDone`), and `track stop` finishes the motion in progress and holds its end pose (tested through the firmware's own Track) |
| envelope | every tick is clamped to `mech_envelope.h` (`clampTicks`); the tool clamps the goals first, in degrees, and reports each clamped frame |
| shaper / motion limiter | NOT on this path: `obs::CommandShaper` and `obs::MotionLimiter` act in the armed act path (ctrl_task) only. The bench pose stream writes each goal with a closed-loop goal speed capped at 3400 steps/s (299°/s) |
| torque | `track play` refuses any leg with torque off (`torqueGate`); nothing in the track releases torque |
| abort | `track halt` (freeze where it is, torque on); the soft E-stop (`tools/estop.py --soft`: the stream stops, torque on); the hard E-stop (torque off); any `pose`/`move`/`home` ends the track. The bench fall guard ends it and goes limp past 30° of tilt (below) |
| link loss | no effect: the whole program is on the robot. It plays to its end and holds |

**The fall guard and a supine start.** Lying on its back the robot is past the
bench fall line (30° for 100 ms): the guard latches FALLEN, turns torque off and
refuses `track play` (`fallLocked`). A floor get-up therefore needs `fall off`
(tether only) for the session, and then the get-up itself has no automatic
abort: the E-stops and `track halt` are the aborts. On the bench (step 2) the
torso is upright and the guard stays on.

## The program

`tools/getup_track.py` reads `sim/getup_ref_v6ar_ik.npz` (the supine seat push
with the analytic rise, the ledger's supine reference), clamps the 12 leg goals
to the envelope, converts them to ticks with the robot's calibration (`--cal-show`,
a saved `cal show` reply), picks keyframes and prints the CLI session:
`track clear`, 31 `track add` lines (4 frames each), `track play 2000 notrim`.

Keyframes: each motion's end sample; four frames at every hold (its first two
and last two samples, so the Catmull-Rom across it has zero tangents and plays
it flat); then greedily the sample where the firmware's interpolation (replayed
exactly, in integer ticks) is furthest from the reference, until every joint is
within 0.5° at every 20 ms tick; then every greedy frame the fit does not need
is dropped. Result: **122 frames, 28.32 s, within 0.44°**.

The holds matter. Without the hold frames the same tolerance needs 108 frames,
but the hold's end frames take their tangents from the moves on either side,
and the goals swing by a fraction of a degree through the crouch hold, the
get-up's balance-critical pose (CoM 48 mm behind the sole centre): that alone
lost 24 of the 144 conditions the reference stands (all at sole μ 1.0, mass
100 %). Played flat, it loses none (below).

`--motion tuck` (or a range, `--motion "sit up..tuck"`) builds one motion: it
starts at the previous motion's end pose, on its own timeline.

## Validation (CPU only)

**Through the firmware's own code.** The frames go through `gaitplay::parseFrame`
and `gaitplay::Track` in the SIL library (`libctrl_sil`, `sil_gait_*`), sampled
every 20 ms:

- the firmware plays exactly (bit for bit) what the host predicts;
- against the reference: **max 0.439°, rms 0.054°** over all 12 legs and 1417
  ticks (hip pitch, knee and ankle move; the rolls and yaws hold 0); every motion
  end and every hold exact; lag 0 ms; after the last frame the goals hold;
- `track stop` in mid-tuck: the tuck plays to its end and holds the tuck pose.

**On the plant, open loop** (`sim/getup_track_replay.py`, the get-up ledger's
method: `getup_ref_analytic.make_env`, `bimo_biped_v6ar.xml`, settled supine,
the 216-condition grid, standing judged 2 s after the last target):

| servo set | reference (all 17 joints) | track legs + reference arms | track legs, arms held at home |
|---|---|---|---|
| design (STS3250 rolls and knees) | 144/216 (fric 0.05: 24/72, 0.35: 60/72, 0.5: 60/72) | **144/216**, the same conditions | 0/216 |
| as built (STS3250 hip rolls only, STS3215 knees) | 60/216 (0/72, 24/72, 36/72) | **60/216**, the same conditions | 0/216 |

The played legs stand in exactly the conditions the reference stands in, on
both servo sets. The legs alone never get up.

**The reference has lost margin on today's plant.** The issue body and the
ledger give the supine reference 216/216 (design servos, October plant). On
today's plant the ledger's own check (`getup_ref_analytic.py verify --seq
supine_ik`, judged at the end of the sequence) gives **144/216**: 24/72 at
friction 0.05, 24/72 at μ 1.0 and 48/108 at mass 110 %. On the as-built servos
it is 60/216 (judged 2 s after the last target). Step 3's "sim margin first" therefore starts from a
reference that is marginal on the robot's servo set; re-run it on the measured
plant (#82) and, if it holds there no better, re-plan the seat push before the
floor.

## Clamps

- **Envelope: none.** The tuck goes to hip −120° and knee −130°, exactly the
  leg rows' limits (`kMechLo`), so it sits on the envelope with no margin; the
  ankle reaches −40 of ±45. No frame is clamped, in degrees or in ticks. (A goal
  past a limit is clamped and reported: tested with the tuck deepened to −132°.)
- **The shaper and the motion limiter** are not on the track path. Were the
  limiter on (`limit on`: 200°/s, 2000°/s²), it would hold the reference back by
  2.1° (hip pitch, sit-up), 4.8° (knee, tuck) and 10.5° (shoulder, brace): the
  reference's peaks are 112°/s (hip), 162°/s (knee), 225°/s (shoulder).
- **The goal speed cap** (3400 steps/s, 299°/s) is above every leg's peak.
- **The shoulders' encoder** (not played; for the arm channel): with home
  (−15°) at tick 2048, as the arms are mounted, the encoder reaches plant
  −195 … +165°; the reference holds the arms at 180° from the start through the
  sit-up. `docs/servo-map.md` §3.2 already says the shoulders must be re-centred
  before an arm policy runs; the get-up's arms need the same.

## The arm channel (for step 3, not built)

Smallest form that leaves every existing track byte-for-byte as it is: a frame
of 54 hex digits (the 42 of today plus `R_shoulder R_elbow L_shoulder L_elbow`
goal ticks) accepted beside the 42-digit one; a track is all one or all the
other (`add` refuses a mix); arms interpolated like the legs, held through a
rest; `track play` of an arm track refuses any arm NOT FITTED (#368) or with
torque off and clamps each arm tick to the envelope like the legs; 3 arm frames
per `track add` line (the 192-character limit). `tools/getup_track.py --arms`
is refused until then, and refuses unfitted arms on its own.

The arms' start needs planning too. `track play` moves every joint from where
it is to the first frame over the lead-in, in joint space. The reference starts
with the arms overhead (shoulder 180°); from the robot's folded arms (−15°) that
move swings the shoulder backwards through +90°, into the floor of a robot lying
on its back. Either the arms are placed overhead by hand before the go, or the
program gets an arm preamble that goes the other way (forward, through −90°,
which the re-centred encoder must then reach).

## Robot procedure

**Step 2: the hip tuck on the bench** (today's firmware; legs only)

1. Robot on the bench, torso held upright, feet free; tether connected; film
   from before the port opens (`tools/cam_record.sh`); the fall guard stays ON.
2. `cal show` → save the reply as `cal.txt`. `torque` check on all 12 legs
   (servos have been found with torque dropped).
3. `tools/getup_track.py --motion "sit up..tuck" --cal-show cal.txt --out tuck.trk`
   (legs 0 → hip −90 → −110 → tuck hip −120 / knee −130: 47 frames, 8.0 s). Read the
   header: frames, fit, "envelope clamp" lines (expect none).
4. Send `tuck.trk` line by line; `track` must report the frames queued. Go:
   `track play 2000 notrim`. Abort: `track halt` (holds, torque on).
5. Readback: the flight recorder's goal/present per joint (and `pos`); does the
   hip reach −120 and the knee −130, both legs, and at what load? A shortfall
   against the stop (−125.1 / −123.6 measured) is the answer to "hip −120".
6. End: `track halt`, then `home` (2.5 s smooth, readback, release; the legs
   hang free on the bench). The shoulder's seat-push torque is #366 / #367
   (needs the arms).

**Step 3: the floor replay, one motion per go** (after #368, the arm channel,
the shoulders re-centred, and the sim margin on the measured plant #82)

1. State the sim margin first: the replay above on the measured plant with the
   robot's servos, per motion prefix. No go below a stated margin.
2. Carpet, spotter in position, cameras; tether; `fall off` (FALLEN would
   otherwise lock motion) and `fall clear`; torque on; `fall on` again after.
3. Go k plays the get-up from supine up to the end of motion k and holds there
   (`--motion "lie..<motion k>"`): sit up, fold, brace, tuck, push, crouch hold,
   then the rise. Each go starts from the same supine pose, so no go starts from
   a pose another go left under load. One go per motion; a "go" from Tom each.
4. Abort: `track halt` or the soft E-stop (hold, torque on); the hard E-stop
   only if holding is worse than dropping (carpet falls are fine).
5. Between goes: lay it back supine, torque released only with nothing loaded
   on a lever; reset servos after any fall.
6. Record each go: flight recorder (goals, positions, loads, IMU) and video.
   If the tuck is marginal, the next lever is more arm push, not more hip.
