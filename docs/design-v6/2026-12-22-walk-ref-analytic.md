# An analytic walking reference for the v9 body, and a residual policy on it (#417, 2026-12-22)

**Question.** The get-up on this body was solved by "an analytic solution to get started, then RL in the
simulator to improve and make more robust": an analytic keyframe sequence that stands open loop, then a
residual policy on top (`--rise-ref-residual`). Walking was not done that way. The b1 recipe imitates a joint
sinusoid that does not walk open loop (8/8 falls), and 2 of 9 students pass the bar at about 0.1 m/s. Is there
an analytic gait that walks open loop under the referee's deploy chain? Can the trainer put a residual policy
on it?

**Answer.**
- **The gait.** `sim/walk_ref_analytic.py` plans the walk in task space: a LIPM lateral weight shift, a
  sagittal sweep, a swing foot with real lift, leg IK. It walks open loop on the referee's randomised env.
  - **Open loop, forward 0.12 m/s, the referee as built for b1:** 59/64 draws walk 10 s without falling, and
    48/64 (75 %) also travel at least 0.8 m. That is under the 80 % target.
  - **With the measured servo response added:** 52–55/64 (81–86 %) meet it. The response is 60 ms dead time
    on the STS3215s, with or without the lag pole the training uses. The b1 referee leaves both out (§5.1).
  - **With a simple IMU feedback** (stance ankles and torso pitch from tilt and gyro, gains 0.25): 61–63/64
    (95–98 %) on every one of those chains, 0.92–1.18 m.
  - **The feedback fails at the harsh lag end** (a 3-stage 2.65 Hz cascade): 35/64, against 40/64 open
    loop.
- **Speed limit.** The gait tops out at 0.15 m/s. The knee's 180 deg/s budget binds first. 0.24 m/s is not
  reachable within the limits; section 3 says why.
- **The trainer.** `--walk-ref analytic --walk-ref-residual 0.15` is the get-up's residual structure for the
  loco family. It is in both envs (parity R30) and bit-identical when off.
- **Zero-action baseline.** On the CPU referee the reference alone falls 0/8 on line_1m, walk_steps and push,
  where b1 d0 falls 1–2. In range it falls 0/8 and walks 0.94–1.14 m in 10 s (b1 d0: 1/8, 0.93–1.04 m). It
  is worse in the room: lab_wander 3/8 passes against b1 d0's 6/8, lab_cables 2/8 against 5/8. The room is
  what the RL arm R1 (three seeds) is for.
- **The referee with the servo chain** (`--servo-chain`, §11; added the same evening). This is the dead
  time, lag and goal speed as measured on the robot.
  - No subject falls more.
  - The students walk about 10 % less in range.
  - b1's 2 of 9 gate passes become 0 of 9, both lost at the edge.
  - V4 stays not held.
  - The reference keeps its open-floor 0/8 open loop.

Everything below is measured on CPU unless marked *computed* (closed-form, from the plant) or *assumed*.
Seeds: tuning 1000–1063, validation 2000–2063, the reported grids 3000–3063 (fresh draws). The referee's
8 seeds are its own (100 i + 7).

## 1. What was built

| piece | where |
|---|---|
| gait generator, CLI `nominal / limits / grid / lean / record / film / audit` | `sim/walk_ref_analytic.py` |
| recorded reference (parametric constants + per-bin cycles) | `sim/walk_ref_v6ar.npz` |
| referee config used for every grid (the b1 run's config.json, verbatim) | `sim/walk_ref_referee_b1_config.json` |
| outputs | `docs/design-v6/walk_ref_2026-12-22_{grid_open,grid_feedback,grid_chain,limits,lean,audit,film,referee_baseline}.txt`, filmstrips in `walk_ref_2026-12-22/` |
| env option (both envs), trainer flags, preflight | `walker_env.py`, `mjx/env_mjx.py` (`walk_ref*`), `mjx/train_mjx.py` (`--walk-ref*`), `infra/night/preflight.sh.py` |
| referee option | `mjx/eval_precision.py --walk-ref-replay [REF] [--walk-ref-feedback]` |
| referee servo chain (§11) | `mjx/eval_precision.py --servo-chain …`; `walker_env` `act_delay_type_ticks` / `act_lag_stages` / `goal_speed_slew`; `tests/test_servo_chain.py`, parity R31; `walk_ref_2026-12-22_servo_chain.txt` |
| in-range straight-walk probe (5.4 of the walk-v9 record, now in git) | `sim/walk_speed_probe.py` |
| tests | `tests/test_walk_ref_analytic.py` (11), `tests/test_walk_ref_env.py` (11, incl. parity R30) |

## 2. The gait

In plain words: the robot first shifts its weight over one foot with a smooth side-to-side sway sized by the
inverted pendulum. Only then does it lift the other foot 2–3 cm and swing it forward while the stance foot
sweeps back under the body. Both feet are on the floor for a short moment at each hand-over. The legs are bent
2 cm while walking. The torso stays upright, the arms stay at the folded rest, and the stance soles stay flat
(ankles from IK).

The gait is indexed by the env's own gait clock. The phase and frequency are those of `--gait-freq 0.7,0.8`,
and the left foot swings while sin(phase) > 0, the env's convention. So a policy observing the clock is
phase-locked to it. The command is the env's (vx, vy, wz).

**Timing.** Each half cycle is one step. Double support (DS) takes `ds` of it, centred on phase 0 and π, and
the swing takes (1 − ds)/(2f) s, 0.6 s at 0.75 Hz.

**Lateral.** The single-support ZMP sits `zmp_in` inboard of the stance sole centre and moves across in DS, a
trapezoid in time. The CoM is the periodic LIPM response to it, harmonic by harmonic:
com_k = zmp_k / (1 + (k ω Tc)²), with Tc = √(z_com/g) = 0.181 s *computed*. The pelvis carries com/κ_y, where
κ_y = 0.787 *computed* is the CoM shift per pelvis shift with the feet planted. So the CoM is over the stance
foot before the swing foot unloads. That is a quasi-static shift with the LIPM's dynamic refinement.

**Sagittal.** The stance foot sweeps back at the commanded speed. Half (`zmp_x_beta` 0.5) of the LIPM
correction that would hold the ZMP on the stance sole centre in single support is added. The swing foot
returns on a minimum-jerk profile.

**Lift.** The swing foot follows sin² of swing progress. The apex is 30 mm at a slow command and 20 mm at the
speed limit, falling with the cube of the command's fraction. The knee's speed budget is shared by lift and
stride (section 3).

**Ankles.** Ankle pitch and roll come from IK, so the stance sole is flat. In swing the ankle is capped at
±38° (the ±40° policy range less 2°), which tips the toe down 4–7°. The stance foot never needs the cap: its
demand is at most 37.3° (*computed*, `limits`).

**Foot-off sag.** The measured sag (walker_env `footoff_sag` L 3.2°, R 1.45°) is fed forward on the stance
leg's roll joints by load share.

**Sidestep and turn.** In a sidestep, the leading foot steps out and the trailing foot closes to the nominal
width, never across. In a turn, each sole yaws about the body centre (hip yaw).

**Start and stop.** An engagement state (sway, step) ramps in as sway, then step (0.7 s, then 0.5 s), and out
as step, then sway (0.3 s, 0.6 s). The command is first-order filtered (0.25 s). Saturation scales (vx, vy, wz)
by one factor, so the command's direction is kept.

**Arms.** The env holds them at the folded rest (shoulder −15°, elbow −95°). The reference's statics (z_com,
trunk offset, κ) are solved with them there. The hanging-arms quirk of `static_gait.run_walk` is not used, and
the old studies are untouched.

| parameter | value | reason |
|---|---|---|
| `ds` | 0.10 | short DS keeps swing time (lift without knee speed); tuned on seeds 1000–1063. ds 0 gives the highest top speed (0.175 m/s, §3) |
| `drop` (walking crouch) | 22.5 mm | knee flex ≥ 35° at every command (reach and speed headroom) with the stance ankle ≤ 37.3° |
| `stand_drop` | 0 | the stand is the policy's default (straight) pose: a stand command is action 0 on both maps |
| `com_x` (sagittal CoM at stand, ahead of the sole centre) | 0 mm | §4: the zero-offset lean is ≤ 19 mm against ±61 mm of pad; −5 / +5 mm both did worse on the tuning seeds |
| `pitch` (torso) | 0 | upright, as asked; not tuned |
| `zmp_in` | 12 mm | single-support ZMP inside the sole centre, toward the other foot; tuned on seeds 1000–1063 |
| `sway_gain` | 0.85 | × the LIPM sway; tuned on seeds 1000–1063 |
| `zmp_x_beta` | 0.5 | between uniform trunk speed (0) and a ZMP pinned to the sole centre (1); tuned on seeds 1000–1063 |
| `lift` / `lift_slow` | 20 / 30 mm | target 20–25 mm at the sole; the knee's 180 deg/s at speed |
| `sag_L` / `sag_R` | 3.0 / 0 deg | the measured foot-off sag model (L side larger) |
| `ankle_max` | 38° | the ±40 policy range less 2° |
| `vx_max` / `vx_back` / `vy_max` / `wz_max` | 0.15 / 0.10 m/s, 0.10 m/s, 0.70 rad/s | §3 limits |
| engagement ramps | 0.7 / 0.5 / 0.3 / 0.6 s | the weight is over the foot before the first lift (the first-step falls of the RL runs) |
| feedback `fb_ka` / `fb_kr` / `fb_kh` | 0.25 / 0.25 / 0.25 | §5.1: 0.5 was best on the b1 referee (64/64) but went unstable with the measured dead time and lag; 0.25 holds on every realistic chain. Foot placement `fb_kx` / `fb_ky` 0: it made every grid worse |

**The stored form.** The npz is parametric: 59 scalar constants plus five 7-term harmonic tables. It also
stores per-bin cycles: 9 command bins × 64 phases × 12 joints, at 0.75 Hz, for inspection and plotting. It
holds the metadata too (gait-frequency convention, phase convention, joint order, parameters). The envs
evaluate the closed form, not the table, for three reasons:
- the command is continuous, and so is the per-episode frequency (0.7–0.8 Hz);
- transitions and saturation are state, not a lookup;
- a table interpolated in (vx, vy, wz, f, φ) would be 5-D.

## 3. Limits (computed from the plant and the gait; `walk_ref_2026-12-22_limits.txt`)

| constraint | binding where |
|---|---|
| joint speed ≤ 180 deg/s (servo ~231 nominal) | knee: 169 deg/s at 0.12 m/s, 178 at 0.15 (f 0.75) |
| policy range with 2° margin | margin ≥ 2.0° at every command and frequency in the table |
| stance ankle ≤ 38° | 36.6° at 0.12, 37.3° at 0.15 |
| knee flex ≥ 15° (reach) | ≥ 35° at every command |
| swing toe tip ≤ 8° | ≤ 6.7° |

Largest command per axis (f 0.70–0.80, 20 mm lift):

| axis | max | what binds past it |
|---|---|---|
| vx forward | 0.151 m/s | knee speed |
| vx backward | 0.151 m/s (reference capped at 0.10) | knee speed |
| vy | 0.107 m/s | knee speed |
| wz | 1.37 rad/s (capped at 0.70) | hip-yaw speed |

**Why not 0.24 m/s.**
- At 0.75 Hz, 0.24 m/s is a 160 mm step: the stance foot sweeps ±80 mm about the hip.
- The ankle needs more than its ±40° range to keep the stance sole flat at the back of that sweep at a
  walking crouch.
- A deeper crouch buys ankle range but costs knee speed. The swing foot has 0.6 s to travel 320 mm over the
  ground and lift.
- Searching ds and crouch, the best top speed was ≈ 0.175 m/s at ds 0, bound by the knee.
- A 3 cm lift costs speed: at a 30 mm lift the top speed is 0.093 m/s. That is the conflict the 3 cm
  sinusoid hit, at 281 deg/s.
- So the gait saturates at 0.15 m/s. A 0.24 command walks at 0.15.
- On the body, the levers are more ankle range and a faster knee: a servo or ratio with more speed than the
  STS3215's ~231 deg/s no-load. The 180 deg/s budget keeps a margin under that no-load figure, which falls
  further under load. The servo settings cannot raise it.

**Swing clearance** (measured, lowest sole pad, clean plant):

| command | L / R apex |
|---|---|
| 0.08 m/s | 18.3 / 22.2 mm |
| 0.12 m/s | 14.6 / 20.2 mm |
| 0.15 m/s | 10.7 / 15.1 mm |
| sidestep | 6–29 mm |
| turn | 14–15 mm |

The 20–25 mm target is met only at ≤ 0.08 m/s. Above the 7 mm cables everywhere but one sidestep swing
(6.3 mm). Under the referee's DR at 0.12 the sole-centre peak is 13.6–15.8 mm median, 8 draws.

**Load** (overload meter, `walk_ref_2026-12-22_grid_open.txt`, |torque|/stall per draw's peak, median /
max over 64):

| joint | walking | stand |
|---|---|---|
| hip roll | 33–45 % / ≤ 64 % | 15 % / 38 % |
| ankle roll | 62–65 % / 78–81 % | 17 % / 34 % |

- **Ankle roll is above the ~60 % guidance on its peaks.** These are short peaks: the longest time any servo
  is above 80 % duty is ≤ 0.28 s, inside the 1 s rule.
- **With feedback (0.25)** the ankle-roll peaks reach 73–79 %, and some servo reaches 89 % in sidestep L.
  The time above 80 % is still ≤ 0.28 s.

## 4. The zero-offset lean and the sagittal CoM placement

Static CoM ahead of the sole centre, both legs offset (mm, soles flat; `walk_ref_2026-12-22_lean.txt`):

| offset | stand | walking crouch | walk 0.12 on the clean plant with only this offset |
|---|---|---|---|
| ankle ∓2° | ±9.5 | ±8.9 | 1.05–1.06 m |
| hip pitch ∓2° | ±3.5 | ±3.5 | 1.08–1.09 m |
| knee ±2° | ±6.4 | ±6.1–6.2 | 1.06–1.07 m |
| all pitch ∓2° | ±6.6 | ±6.2–6.3 | 1.05–1.09 m |

- **The 11.5 mm per 2° estimate overstates it.** The whole body does not lean by the ankle offset: a 2°
  ankle offset moves the CoM 9.5 mm. The worst sign combination of three joints is about 19 mm.
- **The sole absorbs it.** The pads span ±61 mm about the sole centre, so a centred CoM keeps over 40 mm of
  margin each way. Moving the nominal CoM back would only help the forward-lean draws and cost the others.
  −5 mm and +5 mm were both worse on the tuning seeds, so `com_x` = 0.
- **The open-loop falls are dynamic, not static.** On the failing draws, an ablation that zeroes one DR
  group at a time saves every draw only when the pitch-joint zero offsets are zeroed. Every single-group
  offset walks 1.0 m or more on the clean plant. It is the combination, through the gait's dynamics, that
  topples them.
- **An open loop cannot correct a lean, so the gait has a feedback mode** (section 5).

## 5. Robustness grids (CPU referee env, b1 config, 64 draws, seeds 3000–3063)

All runs use the b1 config:
- as-built gains, quantised commands, act lag and delay, firmware shaper and goal speed;
- measured sole pads, backlash, joint friction;
- the referee's DR, incl. ±2° zero offsets, torso mass ±25 % and CoM shifts.

The pads' friction priority makes the CPU floor-μ draw ineffective, so the grids set pad and sole μ = U(0.3,
0.7) per draw. A run is 1 s of stand, then the command.

ok means no fall and, by kind:
- forward: ≥ 0.8 m travelled (planar distance; the "fwd" column is the projection on the start heading);
- stop: still after ≥ 0.25 m;
- back, side, turn: ≥ 2/3 of the commanded (saturated) travel or yaw.

| scenario (10 s) | open loop: falls / ok | fwd / lat / yaw | feedback 0.25: falls / ok | fwd / lat / yaw |
|---|---|---|---|---|
| stand | 0 / 64 | 0.02 m | 0 / 64 | 0.02 m |
| forward 0.12 | **5 / 48** | 0.81 m | **0 / 63** | 0.97 m |
| forward 0.18 (walks at 0.15) | 8 / 55 | 0.99 m | 1 / 63 | 1.14 m |
| forward 0.24 (walks at 0.15) | 8 / 55 | 0.99 m | 1 / 63 | 1.14 m |
| start → walk 0.12 → stop | 5 / 58 | 0.32 m | 0 / 64 | 0.37 m |
| backward 0.08 | 6 / 23 | −0.43 m | 7 / 40 | −0.50 m |
| sidestep L 0.08 | 0 / 0 | +0.28 m | 0 / 1 | +0.31 m |
| sidestep R 0.08 | 0 / 0 | −0.15 m | 1 / 0 | −0.17 m |
| turn L 0.5 rad/s | 3 / 19 | +143° | 1 / 45 | +189° |
| turn R | 3 / 22 | −145° | 2 / 36 | −177° |

- **Forward, open loop: below target on this env.** No fall in 59/64 at 0.12, but only 48/64 (75 %) also
  travel 0.8 m, against the 80 % target.
  - The five falls are seeds 3015, 3029, 3039, 3047 and 3056: three backward, one left, one right.
  - The draws that stand but travel less than 0.8 m yaw off (median |yaw| 24°) or walk slowly.
  - With the measured servo response the target is met (§5.1).
- **Forward with feedback: target met at every in-range command**, 63/64. Gains 0.5 gave 64/64 here, but
  §5.1 rules them out.
- **Backward** falls 6–7/64 either way. The fall seeds overlap the forward ones (3049, 3053, 3056): the same
  draws.
- **Sidestep tracking is weak.** 20–40 % of the commanded travel, with no falls, and R is weaker than L.
  Sidestep does not meet its own ok rule. Why it falls short is not analysed; it is open for the residual.
- **Turn** reaches 50–70 % of the commanded yaw. With feedback 36–45/64 reach 2/3.
- **Foot placement from the capture tilt** (`fb_kx`, `fb_ky`, implemented) made every grid worse and is off.
  A probable reason, not verified: the servo chain (shaper, lag, delay) puts the foot down 0.1 s or more after
  the target, so the correction is stale by touchdown.

### 5.1 The servo response the referee leaves out (measured; `walk_ref_2026-12-22_grid_chain.txt`)

(Superseded in part by §11: the CPU env now has env_mjx's per-type dead time, first-order lag and goal
speed, and the referee takes them with `--servo-chain`. On that faithful chain the open loop is 75 % on
the robot's fast servo setting, and feedback 0.25 holds everywhere.)

The referee as it graded b1 (`eval_precision.make_env`, no `--act-lag-hz`) leaves out several parts of the
servo response:
- make_env pins the act-lag pole to 0;
- the CPU env has no per-type dead time (`act_delay_types` is MJX-only);
- it has no `fw_goal_speed`;
- its lag is a 3-stage cascade with no first-order option.

The training recipe models a 40–80 ms dead time on the STS3215s and a first-order pole of 2.65–8 Hz.
`walk_ref_analytic.py grid --chain` adds the nearest CPU equivalent:
- **sts2026:** 3 ticks (60 ms) of dead time on every STS3215, 0 on the STS3250 hip rolls (the 2026-11-01
  fits);
- **optionally a 3-stage lag pole,** with the hip rolls ×4. 8 Hz matches the training's slowest 2.65 Hz
  first-order in group delay, 24 Hz its fastest. 2.65 Hz 3-stage is three times the training's slowest, the
  harsh end.

Forward 0.12 m/s, 64 draws, falls / ok:

| servo chain | open loop | feedback 0.5 | feedback 0.25 (chosen) |
|---|---|---|---|
| the b1 referee (no dead time, no lag) | 5 / 48 | 0 / 64 | 0 / 63 |
| + 60 ms dead time | 5 / 53 | 4 / 60 | 2 / 62 |
| + dead time + lag 24 Hz (≈ training's fastest) | 5 / 52 | 5 / 58 | 2 / 62 |
| + dead time + lag 8 Hz (≈ training's slowest) | 4 / 55 | 10 / 53 | 3 / 61 |
| + dead time + lag 2.65 Hz 3-stage (harsh) | 2 / 40 | 47 / 7 | 14 / 35 |

- **The open loop meets the 80 % target on every realistic chain:** 52–55/64, 81–86 %. It falls less with
  more lag, but travels less at the harsh end, where the steps shorten.
- **Feedback 0.5 was tuned on the b1 referee** and goes unstable as the dead time and lag grow. Feedback 0.25
  holds 61–63/64 on every realistic chain. The default is 0.25, and every feedback number in this record uses
  it.
- **At the harsh end both lose.** Feedback 0.25 falls 14/64, open loop 2/64. A firmware feedback would need
  its gain set against the real servo response.
- **The full grids under each chain** (forward 0.18, start-stop, backward, turn) are in the file. The forward
  0.18 and start-stop pattern is the same on the realistic chains: open loop 55–60 ok, feedback 61–63.
- **The CPU twin of the training distribution** is the b1 config.json fed to `BimoWalkerEnv`. The env cannot
  take the act-lag maximum or order, so it runs a 3-stage lag at 2.65 Hz: the harsh case. It falls 4/32 open
  loop and 15/32 with feedback 0.5. That is the same instability.

## 6. Filmstrip and collision audit (bare floor)

`walk_ref_analytic.py film` shows two gait cycles at 0.12 m/s on the clean plant, side and front views
(`walk_ref_2026-12-22/film_{side,front}_0.12.png`, CPU llvmpipe EGL). Looked at:
- the steps alternate, with visible lift on both feet;
- the pelvis sways over the stance foot before each lift;
- the torso stays upright;
- the feet land flat, heel-first by 3.0–3.8° (`_film.txt`), with no scuffing;
- the feet do not cross;
- the forearms stay clear of the thighs.

The side view is closer to three-quarter at the end because of the heading drift (+12° over the walk).

Audit (`walk_ref_2026-12-22_audit.txt`; proxy collision geoms, as the get-up audit):
- **Self-penetration beyond design:** 0 mm on every forward, back and sidestep reference. The turn reference
  (wz ±0.5) is 2.6 mm, foot plate on foot plate, under the 3 mm bar. Simulated, the turn is 0.7 mm.
- **Arm-leg clearance:** ≥ 24.0 mm.

## 7. The trainer option

`--walk-ref analytic` (or an npz path), `--walk-ref-residual 0.15`, `--walk-ref-feedback`. The options are
for the loco family and need the gait clock.

- **The map.** Each tick, before the action is mapped, the reference advances: `walk_ref_analytic.wref_step`.
  This is one function written for numpy and jax.numpy, used by the CPU env, the MJX env and this module's
  runs. Its inputs are the command the policy sees (vx, vy, wz), the gait clock (phase, frequency) before
  this tick's advance, and, for the feedback, the IMU (mount misalignment and gyro bias, no per-tick noise).
  With a residual, the leg targets are clip(q_ref + 0.15 · a, policy range). Action 0 is the reference open
  loop.
- **The state.** It lives in `State.wref` in MJX: 14 floats (engagement 2, command filter 3, feedback 9).
  It is `(0,)` when off. On the CPU it is in env attributes. The constants are Python floats, which jit
  inlines. The per-tick cost alone is 0.3 ms for 1024 envs on CPU, jitted.
- **The mimic.** With `--walk-ref` set, `--w-mimic` tracks the analytic reference instead of `_mimic_ref`.
  `--mimic-lift`, `--mimic-volume-ref` and the other `_mimic_ref` options then no longer shape the
  imitation target.
- **Shapes.** Observation 165, action 12, unchanged.
- **Warm start: none.** A free policy's action means "fraction of the joint range from the default pose".
  Under the residual map it means "0.15 rad correction", so a b1 checkpoint would drive the reference
  15–40° off. The job files train a fresh policy.
  - Zero-initialising the last layer would not make the start benign. With brax's initial exploration
    (tanh-normal, scale ≈ softplus(0) = 0.69) the reference at 0.12 m/s falls in 14/16 draws.
  - At scale 0.2 it falls in 4/16; at 0 (the reference alone) in 1/16 (`/tmp` probe, referee env).
  - The get-up started the same way and learned. A lower initial std is a possible follow-up arm, not
    implemented.
- **Loop-gain DR** (`--loop-gain-range`, MJX only) scales the residual action's deviation from its 0.5 s
  mean, not the reference. It models the robot's stronger response to the policy's feedback corrections, and
  under the residual map those corrections are the residual.
- **Parity.** `parity_test.py --walk-ref` (R30) passes:
  - the tick, numpy vs jitted jax over random states with feedback, agrees to 1.1e-12;
  - airborne residual walk with feedback and the mimic, IMU in the loop: qpos 9.6e-12, qvel 7.3e-10,
    reward 1.9e-9, obs 7.5e-9 (gates 1e-8 / 1e-6 / 1e-5 / 1e-5);
  - the reference state and targets step for step: 9e-17 / 9e-16;
  - liveness: action 0 equals the reference; off carries an empty state and pays differently.
- **Off is bit-identical.** The b1 config's CPU referee env (DR on, 3 seeds × 250 steps) and its MJX env (15
  jitted steps), stepped with fixed actions, hash identically on this commit and on its parent.
- **Zero action reproduces section 5.** The CPU env's own `--walk-ref` at action 0 (`grid --via-env`) gives
  the same falls on the same seeds as the generator's rollout: forward 0.12 5/64, 0.18 8/64, start-stop 5/64;
  with feedback 0 / 1 / 0.
- **MJX at action 0.** The b1 training config (jax impl on CPU, no world, kicks and pushes off), 32 DR
  models, the command fixed at 0.12:
  - From the reset: 9/32 fall open loop and 9/32 with feedback 0.5.
  - After a 1 s stand: 8/32 fall open loop (the standing ones walk 0.90 m) and 9/32 with feedback 0.25 (1.00
    m).
  - On the nominal model: 0/4.
  - Pinning the referee's latency and backlash: 9/32.
  This is more than on the CPU referee. Two candidate reasons are not separated: the training DR is wider
  (kp 0.6–1.2, kd 0.12–1.0, gyro gain, dead time 40–80 ms with a first-order lag), and the contact pipeline
  differs. It is the training distribution's baseline, not the referee's.
- **Distill and referee.**
  - `distill_student.env_kwargs` rebuilds the teacher's env from its config.json, so the student's
    rollouts run the same residual map. The student's config.json carries `walk_ref*`.
  - This was verified end to end on CPU with a throwaway teacher: a 1-round distill, then the referee on
    the student.
  - The referee's `make_env` passes `walk_ref*` from config.json.
  - `--sil` refuses a walk_ref run: the firmware has no reference.
- **Preflight** resolves the npz as the env does, checks `--walk-ref-residual` / `--walk-ref-feedback` need
  `--walk-ref`, and builds the env with them.
- **Env speed**, CPU, 8 envs, jax impl, the r1 flag line with the lab world: 44 env-steps/s with
  `--walk-ref`, 38 without (sequential runs, 59 steps after compile). There is no slowdown; the residual
  path skips the volume reference's evaluation.

## 8. Zero-action referee baseline vs b1

`eval_precision.py --run-name robot_v9_walk_b1_labc --walk-ref-replay [--walk-ref-feedback]`: the b1 run's
plant, observation and config, every action 0, 8 seeds, hardware-claim conditions. In-range straight walk:
`walk_speed_probe.py`. The probe re-run on b1_labc's own policy reproduces the record's 1 / 0.87, 1 / 0.97,
1 / 1.03. The raw lines are in `walk_ref_2026-12-22_referee_baseline.txt`.

Falls of 8 (passes in brackets):

| run | stand | line_1m | steps L | steps R | turn_180 | push | lab_wander | lab_route | lab_cables |
|---|---|---|---|---|---|---|---|---|---|
| b1_labc d0 (best student, walk-v9 5.13) | 0 (8) | 2 | 1 | 1 | 0 | 2 | 2 (6) | 1 (7) | 3 (5) |
| b1_labc (teacher) | 0 (8) | 1 | 1 | 1 | 0 | 1 | 4 (4) | 1 (7) | 3 (4) |
| **analytic reference, open loop** | 0 (8) | **0** (1) | **0** | **0** | 1 | **0** | 5 (3) | 1 (7) | 6 (2) |
| **analytic reference + feedback (0.25)** | 0 (8) | **0** (2) | **0** | **0** | 1 | **0** | 4 (4) | **0 (8)** | 6 (2) |

| run | line_1m | push d | lab_route | cables crossed | turn_180 hErr | swing peak (referee median) |
|---|---|---|---|---|---|---|
| b1 d0 | — | 1.06 m | 89 % | — | 49° | 1.4 cm |
| reference, open loop | t = 8.6 s | 1.5 m | 95 % | 50 % | 113° | 0.9–1.1 cm |
| reference + feedback | t = 8.2 s | 1.7 m | 100 % | 62 % | 98° | 0.9–1.1 cm |

(With the earlier feedback gains 0.5 the room numbers were wander 5 (3), route 1 (7), cables 2 (5). The cable
card swings 2 ↔ 6 falls between two gains that differ little elsewhere. At 8 seeds it is a noisy card.)

In-range straight walk, 10 s after a 1 s stand (falls of 8, mean forward travel):

| run | 0.12 m/s | 0.18 | 0.24 |
|---|---|---|---|
| b1_labc (teacher, re-run) | 1, 0.87 m | 1, 0.97 | 1, 1.03 |
| b1 d0 (record) | 1, 0.93 | 1, 1.02 | 1, 1.04 |
| **reference, open loop** | **0, 0.94** | **0, 1.14** | **0, 1.14** |
| **reference + feedback** | **0, 1.00** | **0, 1.26** | **0, 1.26** |

What the cards say:
- **Open floor: the reference is better than any b1 policy.** It has no falls on line_1m, walk_steps or
  push. line_1m and push command 0.40 m/s and walk_steps 0.30; the reference walks them at its 0.15 cap.
- **The passes on those cards are low** (line_1m 1–2/8, walk_steps 0/8, push 0/8), for two reasons:
  - **Speed:** line_1m needs 1 m in ≤ 8 s; the reference takes 8.1–8.6 s on average. push needs 2 m in 13 s;
    the reference walks 1.5–1.7 m.
  - **Clearance:** walk_steps wants every swing ≥ 3 cm at the sole centre. The reference's first and last
    small swings and its 1–1.5 cm swings at the cap miss that. b1's card lists no walk_steps passes either.
- **The room is worse.**
  - lab_wander falls 4–5/8. It is 30 s of random vx 0.05–0.24, vy ±0.05, wz ±0.5 with no steering.
  - On the open floor, the same command draws fall 2/16 open loop and 0/16 with feedback (gains 0.5; `/tmp`
    probe).
  - So the room's falls are the room: bumps (0.9 primitives touched per episode) and cables crossed with a
    1 cm swing at the 0.15 m/s cap.
  - The reference walks faster than b1 (0.145 m/s mean in lab_wander; b1 walks 0.09–0.10 m/s in range), so
    it covers more of the room in the 30 s.
- **turn_180** heading error is large (98–113°): the reference turns at most 0.7 rad/s and tracks 50–70 % of
  that.
- **It does not pass the bar.** lab_wander is 3–4/8 against ≥ 6/8. That is the residual's job.

## 9. Firmware implication

- **What the firmware would hold.** The reference is a closed form of 59 scalar constants and five 7-term
  harmonic tables: **94 floats, 376 bytes** as float32. A per-bin cycle table instead would be 9 bins × 64
  phases × 12 joints × 2 bytes (int16 ticks) = 13.8 KB, and it would not cover a continuous command or
  frequency.
- **What it computes at 50 Hz, per tick:**
  - the engagement and command filters: 5 first-order updates;
  - the saturation: 3 divisions;
  - the gait clock it already has;
  - two harmonic sums (lateral 7 odd terms, sagittal 7 terms; sin/cos by recurrence from one sin/cos of the
    phase);
  - the swing and lift profiles: polynomials;
  - two-leg IK: per leg, 2 atan2, 1 acos, 2 sqrt and a few sin/cos.
  That is on the order of 100 flops and 20 transcendental calls *computed*, tens of microseconds on the
  ESP32-S3's FPU *assumed* (not measured).
- **The feedback** adds a tilt from the IMU's up vector the firmware already has, a baseline filter and 3
  gains.
- **Residual deployment needs the reference in the firmware's loop, bit-compatible with the env's:**
  `target = clip(q_ref(φ, cmd) + 0.15 · policy(obs))`. The SIL referee refuses walk_ref runs until that
  exists. No firmware was written.

## 10. The RL arm: R1 (job files in `build/jobs/`, not queued)

| job | flags |
|---|---|
| `1223220001-robot_v9_walk_r1_labc` | b1's flag line verbatim, minus `--init-from robot_v9_walk_a2_labc`, plus `--walk-ref analytic --walk-ref-residual 0.15 --stale-subtree-mass`; `--seed 84` |
| `1223220005-robot_v9_walk_r1_labc_s1` | the same, `--seed 85` |
| `1223220009-robot_v9_walk_r1_labc_s2` | the same, `--seed 86` |
| `…02–04, 06–08, 10–12-distill_…` | three stock distills each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

Choices:
- **BRANCH `sim/walk-v9-ref`, 300M steps.**
- **Reference feedback off.** The policy sees the IMU and can learn that correction. With it off, the
  firmware needs only the reference and the gait clock.
- **`--stale-subtree-mass`** keeps b1's CoM reward terms, as d1 did (#434), so the one variable against b1 is
  the reference.
- **The lab world, cables and kick range 0.06–0.6** are as b1.

**Hypothesis.** Starting from a gait that already walks the open floor, the residual learns the room without
losing the open floor.

**Gate** (students, CPU referee, 8 seeds):
- the b1r gate: stand_10s 8/8; line_1m, walk_steps_L/R and push_gauntlet falls ≤ 2/8; lab_wander upright
  ≥ 6/8; lab_route ≥ 6/8; in-range travel ≥ 0.85 m in 10 s;
- **and** it beats the zero-action baseline: lab_wander + lab_route + lab_cables passes > 12 of 24, in-range
  travel ≥ 0.94 / 1.14 / 1.14 m, and no open-floor scenario above 2 falls.

**Pre-flight** (`NIGHT_DIR` = a temp queue with the 12 files, `PREFLIGHT_CODE` = this worktree,
`NO_NOTIFY=1`):
- the three teacher jobs PASS (env built with the reference, nq 24);
- the nine distills FAIL only on "infra/night_distill.sh is not on origin/sim/walk-v9-ref", as expected until
  the branch is pushed.

**Trainer smoke** (each flag line through `make_parser` / `build_env_kw` / `BimoMJXEnv` / `BatchedEnv`, jax
impl on CPU, 8 DR models): reset plus 60 steps. Observation 165, action 12, obs finite. The reference
engaged under the training commands: the engagement (sway, step) averages 0.75 / 0.75 over the 8 envs after
1.2 s.

## 11. The referee with the servo chain (`--servo-chain`; measured, 2026-12-22 evening)

**Question.** The referee grades every policy, and the reference, with no servo dead time, no act-lag and
no firmware goal speed. Training randomises all three. Are the v9 verdicts optimistic?

**Answer.**
- **Falls do not rise.** With the servo response as measured on the robot (`measured`, below), the
  walking falls go down, not up:
  - b1 recipe: 130 → 119 of 576 (nine students);
  - V4: 106 → 84;
  - the reference: 13 → 13 open loop, 11 → 12 with feedback.
- **Travel drops.** The students' in-range travel falls about 10 % under `measured`: b1 d0 at 0.12 m/s goes
  from 0.93 m to 0.83 m. It falls 27–47 % under the factory servo setting or the training's slow end. The
  act-lag is the larger part of the loss (11.5).
- **b1's 2 of 9 becomes 0 of 9 under `measured`.**
  - Both passes are lost at the edge. b1 d0 loses one `lab_wander` episode (upright 6 → 5) and travels
    0.83 m against the 0.85 m bar. b1 d1 gains one fall each on `line_1m`, `push_gauntlet` and
    `lab_wander`.
  - At 8 seeds a one-episode change is inside the card's noise.
  - At the training's fast end (`train-fast`), b1 d0 passes and b1 d1 does not.
  - "Two b1 students pass the bar" holds only on the chain-less referee.
- **V4 stays not held.**
  - The gate is 0 of 9 with or without the chain.
  - The falls bar would be met under `measured`: 84 against the bar of 96, and −29 % against the b1
    recipe's 119 on the same chain (the bar is −25 %).
  - The lean was not re-measured.
  - The verdict stands on the lean and the gate.
- **The reference's open-floor 0/8 holds open loop** on `measured`, `factory` and `train-slow`. At
  `train-fast` it falls once on `line_1m` and once on `push_gauntlet`.
  - With feedback 0.25 it is lost on `measured` (one fall each on `line_1m`, `walk_steps_L`, `push`) and
    on `factory` (2 / 2).
  - The room is unchanged: it fails the bar on every chain.
- **§5.1's chain verdicts, re-run on the faithful chain** (64 draws, forward 0.12):
  - Open loop on `measured`: 48/64 ok (75 %), the same as without the chain. The record's "81–86 % on
    every realistic chain" came from 60 ms of dead time (the `sts2026` preset, from the factory-setting
    fit).
  - With the CPU env's own chain, `train-fast` gives 52/64, `train-slow` 53/64 and `factory` 55/64:
    81–86 % needs 40 ms or more of dead time.
  - Feedback 0.25: 60–61/64 on `measured`, `train-fast` and `factory`, 58/64 on `train-slow`. It is
    stable on every chain the robot can have. The unstable case of §5.1 was a 3-stage 2.65 Hz cascade,
    which no servo setting matches.

### 11.1 What each env models of the servo chain

| element | measured on the robot | MJX training (b1 and V4 recipe) | CPU referee before this section | `--servo-chain measured` |
|---|---|---|---|---|
| firmware shaper | 3 × first-order at 10 Hz (`obs::CommandShaper`; `shape` sets it) | `--fw-shaper 8`: 8 Hz, fixed | inherited from config.json: 8 Hz | 8 Hz |
| integer goal ticks | yes (SYNC WRITE) | `--quantize` | yes | yes |
| goal speed (register 46) | written with every shaped goal: 1.25 × \|goal − present\| / 20 ms, 50–3400 steps/s (firmware-design §5.3) | `--fw-goal-speed` | **none** (`fw_goal_speed` is not a CPU parameter) | on |
| bus / compute latency | not separated from the dead time | 0–8 ms per episode + 1 ms jitter | 4 ms fixed | 4 ms |
| STS3215 dead time | fast setting (`servocfg fast`, reg 85 = 0 / 81 = 1, applied at every arm since #195): 18–27 ms on +30-tick steps (2026-11-02, `stepresp_fast_fit.json`); 40 ms fitted for stride-size steps (2026-11-03 refit). Factory setting: 66–87 ms (2026-11-01), ~85 ms (2026-09-05 bench) | `--act-delay-types sts3215=2:4`: 2–4 control ticks (40–80 ms) per servo per episode | **0** (`act_delay_types` is MJX-only) | 1 tick (20 ms) + 4 ms latency |
| STS3250 dead time (hip rolls) | 12 ms (2026-11-02); 12–18 ms (2026-11-01). `servocfg` does not touch them | `sts3250=0:1`: 0–20 ms | **0** | 0 ticks + 4 ms latency |
| STS3215 lag | fast: τ 30–60 ms (t63 less the dead time), median 37.5 ms = 4.24 Hz; factory: τ ≈ 51–72 ms | first-order (`--act-lag-order 1`), pole uniform 2.65–8 Hz (τ 20–60 ms) per episode | **none**: make_env pins the pole to 0, and the CPU env had only a 3-stage cascade | first-order 4.24 Hz |
| STS3250 lag | τ 18–21 ms (≈ 8 Hz) | the pole × 4 (`--act-lag-scale sts2026`): 10.6–32 Hz | none | 8 Hz (× 1.89) |

The units of `--act-delay-types` are 20 ms control ticks.

Two comparisons with the training recipe:
- **Dead time.** The robot's fast STS3215 dead time on small steps (18–27 ms) is *below* the training
  range of 40–80 ms. Only the stride-size refit (40 ms) reaches its fast end. `measured` is therefore
  faster than anything the policies trained on, in dead time.
- **Hip-roll lag.** The training's hip-roll pole (10.6–32 Hz) is faster than the measured STS3250 (8 Hz).

The other training DR outside the chain (loop gain 1.0–1.45, servo kp/kd ranges) stays out of the
referee, as before.

### 11.2 What was built

- **`walker_env`: three env_mjx elements, each under a name of its own.** `eval_precision.make_env`
  passes every config.json key the CPU signature knows, so these names keep a referee from inheriting the
  training values:
  - `act_delay_type_ticks` = env_mjx `act_delay_types`. Each servo draws its integer dead time per episode
    over its type's range, with env_mjx's type rule. The draw comes after every other draw, and a fixed
    range draws nothing. It adds to `act_delay_ticks` + `act_delay_extra` in the existing dead-time ring.
  - `act_lag_stages` 1 | 3 = env_mjx `act_lag_order`.
  - `goal_speed_slew` = env_mjx `fw_goal_speed`:
    - the gap law from the written goal and the encoder's present position (shaft offsets included);
    - the limiter's velocity law under `fw_limit`;
    - the set point slews within the tick (after the sub-step latency) and carries over to the next tick.
  - The existing per-episode pole draw (`act_lag_dr_max`) and `act_lag_scale` were already there.
- **`eval_precision.py --servo-chain off|measured|factory|train-fast|train-slow|train`**, default off. Its
  scorecard is `scorecard_chain-<name>*`, and the conditions line names the chain.
  - `measured` and `factory` are the constants in 11.1 (`SERVO_CHAINS`, with the sources in the comment).
  - `train-*` read the run's own config.json: the fast end, the slow end, or the per-episode draws.
  - The goal speed is on wherever the run has the firmware shaper.
  - `make_env(..., servo_chain=)` is also used by `walk_speed_probe.py --servo-chain` and
    `walk_ref_analytic.py grid --chain <name>`. The old `--chain sts2026[:HZ]` approximation is kept, so
    §5.1's file reproduces.
- **Tests:**
  - `tests/test_servo_chain.py` (10):
    - off, and not inherited from a config that trained with the chain;
    - the presets;
    - the three laws (per-type dead time, the draw and its untouched RNG stream, the first-order lag, the
      goal-speed slew);
    - a smoke run with the limiter;
    - R31.
  - `parity_test.py --servo-chain` (R31): the b1 chain against env_mjx in float64. That is the 8 Hz
    shaper, ticks, 6 ms latency, per-type dead time drawn over 1–3 / 0–1 ticks, a first-order pole drawn
    over 2.65–8 Hz with the hip rolls × 4, and the goal speed. The draws and the chain state are synced
    like the rest.
    - a, airborne: qpos 1.9e-10, qvel 2.6e-8, reward 1.1e-7, obs 2.4e-7 (gates 1e-8 / 1e-6 / 1e-5 /
      1e-5).
    - b, step for step: served set point 8.4e-9, lag state 1.2e-8, dead-time ring 0 rad (gate 1e-6;
      env_mjx keeps float32 leaves in the chain).
    - c, liveness: the hip rolls move on tick 0 while the STS3215s wait. The goal speed leaves the set
      point short of the target on 179 of 180 ticks. Both envs draw per servo.
- **Not covered:**
  - The goal speed's limiter branch is smoke-tested only. No v9 run uses `fw_limit`.
  - `train` draws from the CPU env's own RNG: the same distributions as MJX, not the same values. It also
    shifts the push sequence against off.

**Off is bit-identical.**
- `make_env` on the b1 d0 config (random actions), on the b1 config with the reference and feedback, and
  on b1 d0 in the lab world: DR on, 3 seeds × 250 steps. The hashes over qpos, qvel, obs and reward are
  equal on the parent commit and on this one.
- b1 d0's `line_1m` card block is identical before and after the change.
- Re-graded with off:
  - the reference's nine rows and its probe equal `walk_ref_2026-12-22_referee_baseline.txt` line for line;
  - b1 d0 and d1 equal walk-v9 §5.13;
  - V4 s2 d0 and d2 equal the V4 record's 9.2;
  - the nine V4 students sum to 106 (106);
  - the nine b1-recipe students sum to 130. The V4 record counts 129 at 4ebeee99, on another branch, and
    its per-student b1r and b1r2 numbers are not recorded. The collector's cards differed by one
    `lab_wander` episode too.
- The runner's stored quick card for b1 d0 matches in falls and passes, and its metrics to 1e-14. It was
  graded in another process.

### 11.3 The six subjects under five chains (`walk_ref_2026-12-22_servo_chain.txt`)

Falls of 8 (passes in brackets). "Walking" is the eight scenarios without stand (of 64). In range is the
0.12 / 0.18 / 0.24 m/s probe, mean forward travel in 10 s. Every probe cell falls 0–1 of 8, except the
reference + feedback on `factory`, which falls 1–2.

| run | chain | line_1m | steps L / R | push | lab_wander | lab_route | lab_cables | walking falls | in range, m | b1r gate |
|---|---|---|---|---|---|---|---|---|---|---|
| reference, open loop | off | 0 (1) | 0 / 0 | 0 | 5 (3) | 1 (7) | 6 (2) | 13 | 0.94 / 1.14 / 1.14 | – |
| | measured | 0 (1) | 0 / 0 | 0 | 6 (2) | 1 (7) | 5 (3) | 13 | 0.93 / 1.16 / 1.16 | – |
| | train-fast | 1 (2) | 0 / 0 | 1 | 5 (3) | 1 (7) | 4 (4) | 13 | 0.96 / 1.09 / 1.09 | – |
| | factory | 0 (1) | 0 / 0 | 0 | 5 (3) | 0 (8) | 5 (3) | 11 | 0.93 / 1.16 / 1.16 | – |
| | train-slow | 0 (1) | 0 / 0 | 0 | 5 (3) | 0 (8) | 5 (3) | 11 | 0.91 / 1.14 / 1.14 | – |
| reference + feedback 0.25 | off | 0 (2) | 0 / 0 | 0 | 4 (4) | 0 (8) | 6 (2) | 11 | 1.00 / 1.26 / 1.26 | – |
| | measured | 1 (3) | 1 / 0 | 1 | 4 (4) | 1 (7) | 3 (3) | 12 | 0.90 / 1.09 / 1.09 | – |
| | train-fast | 1 (2) | 0 / 0 | 1 | 3 (5) | 2 (6) | 3 (5) | 11 | 0.92 / 1.08 / 1.08 | – |
| | factory | 2 (0) | 0 / 0 | 2 | 4 (4) | 3 (5) | 4 (4) | 16 | 0.77 / 1.03 / 1.03 | – |
| | train-slow | 0 (0) | 0 / 0 | 0 | 5 (3) | 3 (5) | 1 (5) | 10 | 0.77 / 1.16 / 1.16 | – |
| b1 d0 | off | 2 | 1 / 1 | 2 | 2 (6) | 1 (7) | 3 (5) | 12 | 0.93 / 1.02 / 1.04 | **PASS** |
| | measured | 2 | 1 / 1 | 2 | 3 (5) | 1 (7) | 2 (5) | 12 | 0.83 / 0.94 / 0.99 | no: wander, travel |
| | train-fast | 2 | 1 / 1 | 2 | 2 (6) | 1 (7) | 2 (6) | 11 | 0.85 / 0.97 / 1.01 | **PASS** |
| | factory | 2 | 1 / 1 | 2 | 2 (6) | 1 (6) | 3 (4) | 12 | 0.58 / 0.67 / 0.70 | no: travel |
| | train-slow | 1 | 1 / 1 | 1 | 3 (5) | 1 (4) | 2 (6) | 10 | 0.56 / 0.65 / 0.68 | no: wander, route, travel |
| b1 d1 | off | 2 | 1 / 1 | 2 | 2 (6) | 1 (7) | 4 (3) | 13 | 0.88 / 0.93 / 0.99 | **PASS** |
| | measured | 3 (4) | 1 / 1 | 3 | 3 (5) | 1 (7) | 3 (5) | 15 | 0.85 / 0.97 / 1.03 | no: line, push, wander |
| | train-fast | 3 (4) | 1 / 1 | 3 | 3 (5) | 1 (7) | 3 (5) | 15 | 0.85 / 0.98 / 1.06 | no: line, push, wander |
| | factory | 3 | 1 / 1 | 3 | 4 (4) | 1 (6) | 1 (6) | 14 | 0.64 / 0.71 / 0.73 | no: line, push, wander, travel |
| | train-slow | 3 | 1 / 1 | 3 | 4 (4) | 2 (6) | 1 (5) | 15 | 0.62 / 0.70 / 0.72 | no: line, push, wander, travel |
| V4 s2 d0 | off | 1 | 0 / 0 | 1 | 3 (5) | 1 (7) | 2 (5) | 8 | 0.77 / 0.84 / 0.88 | no: wander, travel |
| | measured | 1 | 0 / 0 | 1 | 2 (6) | 1 (6) | 1 (5) | 6 | 0.65 / 0.75 / 0.76 | no: travel |
| | train-fast | 1 | 0 / 0 | 1 | 2 (6) | 1 (7) | 1 (6) | 6 | 0.70 / 0.80 / 0.81 | no: travel |
| | factory | 0 | 0 / 0 | 0 | 2 (6) | 1 (0) | 2 (2) | 5 | 0.43 / 0.51 / 0.50 | no: route, travel |
| | train-slow | 0 | 0 / 0 | 0 | 2 (6) | 0 (0) | 1 (2) | 3 | 0.41 / 0.49 / 0.48 | no: route, travel |
| V4 s2 d2 | off | 1 | 1 / 1 | 1 | 1 (7) | 1 (6) | 1 (7) | 7 | 0.81 / 0.85 / 0.90 | no: travel |
| | measured | 0 | 1 / 0 | 0 | 2 (6) | 1 (7) | 3 (5) | 7 | 0.73 / 0.81 / 0.84 | no: travel |
| | train-fast | 1 | 1 / 0 | 1 | 2 (6) | 1 (7) | 1 (5) | 7 | 0.79 / 0.88 / 0.89 | no: travel |
| | factory | 2 | 0 / 1 | 2 | 2 (6) | 1 (0) | 1 (4) | 9 | 0.45 / 0.57 / 0.57 | no: route, travel |
| | train-slow | 2 | 0 / 1 | 2 | 1 (7) | 1 (0) | 1 (3) | 8 | 0.43 / 0.54 / 0.54 | no: route, travel |

Every subject stands 8/8 and falls on `turn_180` as before on every chain: the reference 1, the students
0.

### 11.4 All eighteen students, off against `measured`

| | walking falls of 576, off → measured | gate passes, off → measured | students within 3 cm or one episode of a pass under `measured` |
|---|---|---|---|
| b1 recipe (b1, b1r, b1r2 × d0–d2) | 130 → 119 | **2 → 0** of 9 | b1 d0 (wander 5/8, 0.83 m), b1 d2 (0.82 m), b1r d2 (0.81 m) |
| V4 (d1_labc, _s1, _s2 × d0–d2) | 106 → 84 | 0 → 0 of 9 | none: the closest, d1_labc d2, is 0.06 m short at 0.12 m/s and one `lab_wander` episode short |

- Under `measured`, every gate miss but b1 d1's includes the travel bar. 9 of the 18 misses are the travel
  bar alone.
- In-range travel at 0.12 m/s goes down for 15 of 18 students. The median change is −0.075 m. The three
  that gain are b1r d0, b1r d2 and b1r2 d1.
- The per-student table is in the txt file.

### 11.5 Which element costs the travel (`walk_speed_probe`, one element at a time)

| element added to the referee | b1 d0, 0.12 / 0.24 m/s | V4 s2 d0 | reference + feedback |
|---|---|---|---|
| none (off) | 0.93 / 1.04 m | 0.77 / 0.88 | 1.00 / 1.26 |
| goal speed | 0.89 / 1.03 | 0.76 / 0.87 | 0.97 / 1.22 |
| dead time, STS3215 1 tick | 0.94 / 1.08 | 0.77 / 0.90 | 0.95 / 1.13 |
| first-order lag 4.24 Hz (hip rolls 8 Hz) | 0.86 / 1.04 | 0.67 / 0.80 | 0.92 / 1.19 |
| all three (`measured`) | 0.83 / 0.99 | 0.65 / 0.76 | 0.90 / 1.09 |
| dead time, STS3215 4 ticks | 0.77 / 0.93 | 0.63 / 0.73 | 0.97 / 1.20 |
| first-order lag 2.9 Hz | 0.79 / 0.96 | 0.58 / 0.69 | 0.95 / 1.23 |
| all three (`factory`) | 0.58 / 0.70 | 0.43 / 0.50 | 0.77 / 1.03 |

- **The policies lose most of their travel to the lag.** One tick of dead time alone costs nothing.
- **The elements add up.** For b1 d0 at 0.12 m/s the factory elements cost 0.16 m (dead time), 0.14 m
  (lag) and 0.04 m (goal speed) alone, and 0.35 m together. The measured ones cost 0.07, −0.01 and 0.04 m
  alone, and 0.10 m together.
- **The reference** loses little to any single element and 0.10–0.23 m to all three.
- **The falls barely move** in any variant (0–1 of 8 per cell; the reference with feedback falls 1–2 of 8
  on `factory`).
- **Caveat on the lag.** The measured τ is the step response's t63 less its dead time, as the training
  recipe took it. That τ includes the loaded joint's own rise, which the plant's PD produces again. So
  `measured` probably overstates the lag, and with it the travel loss. The 2026-11-01 fit through a
  plant put the lag at 17.2 Hz (3-stage), far faster. That fit was on a different plant (stiffness × 1.4,
  D × 0.27), so it was not used here.

### 11.6 What changes in the earlier conclusions

- **"b1: 2 of 9 students pass" (walk-v9 5.13, V4 record 9):** holds only on the chain-less referee.
  - Under the robot's measured servo response it is 0 of 9. The falls are no worse; the passes are lost
    on travel, and on one or two `lab_wander` / `line_1m` episodes.
  - The bar's travel term (0.85 m at 0.12 m/s) is where the chain bites. Several students sit 2–4 cm under
    it.
  - Read the b1 passes as marginal, not as a robust pass.
- **"V4 is not held":** unchanged. Gate 0 of 9 on both referees, and the lean was not re-measured. The
  falls bar alone would flip to met under `measured`.
- **"The reference falls 0/8 on the open floor":** holds open loop on `measured`, `factory` and
  `train-slow`. With feedback 0.25 it becomes 1/8 on `line_1m`, `walk_steps_L` and `push` (`measured`).
  The room verdict (it fails the bar) is unchanged.
- **§5.1** ("open loop meets 80 % on every realistic chain; feedback 0.5 unstable, 0.25 holds"):
  - Open loop is 75 % on the robot's fast servo, the same as without the chain. It is 81–86 % only with
    40 ms or more of dead time (`train-fast`, `train-slow`, `factory`).
  - Feedback 0.25 holds (58–61/64) on every chain here.
  - The 0.25 choice stands. §5.1's harsh case (3-stage 2.65 Hz) is not a chain any servo setting gives.
- **For the R1 gate (§10) and later cards:** grade with `--servo-chain measured` as a second column. The
  default stays off, so old cards stay comparable.

## 12. R1 result (graded 2026-12-22 evening, as the runs arrived)

*In progress: written family by family. The seed-84 family is graded; seeds 85, 86 and the feedback arm follow.*

### 12.0 Seed 84 (`robot_v9_walk_r1_labc`, students `_s128r24`, `d1`, `d2`), first read

| student | chain | line | steps L / R | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| d0 | off | 2 | 1 / 2 | 2 | 5 (3) | 1 (7) | 3 (5) | 16 | 15 | 0.77 / 0.76 / 0.69 | no: wander, travel | no: travel |
| d1 | off | 2 | 1 / 2 | 2 | 3 (5) | 1 (7) | 3 (5) | 14 | 17 | 0.78 / 0.80 / 0.70 | no: wander, travel | no: travel |
| d2 | off | 2 | 1 / 2 | 2 | 4 (4) | 2 (6) | 2 (6) | 15 | 16 | 0.77 / 0.71 / 0.70 | no: wander, travel | no: travel |
| d0 | measured | 2 | 2 / 1 | 2 | 6 (2) | 2 (6) | 4 (4) | 19 | 12 | 0.76 / 0.75 / 0.71 | no: wander, travel | no |
| d1 | measured | 3 | 2 / 1 | 2 | 6 (2) | 2 (6) | 4 (4) | 20 | 12 | 0.76 / 0.78 / 0.75 | no: line, wander, travel | no |
| d2 | measured | 2 | 2 / 1 | 2 | 4 (4) | 2 (6) | 4 (4) | 17 | 14 | 0.76 / 0.78 / 0.82 | no: wander, travel | no |

Zero action on the R1 run's own config reproduces the reference rows (line_1m 1/8, t = 8.6 s; lab_route 7/8,
route 95 %). Seeds 507 and 707 fall forward at 2.4–3.0 s on every open-floor card; the reference does not fall
on them. The policy leans 8.9 / 9.1° on them at 1.4–1.6 s, the reference 0.3 / 1.1°.

### 12.0b Seed 85 (`robot_v9_walk_r1_labc_s1`), first read

| student | chain | line | steps L / R | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| d0 | off | 2 | 2 / 1 | 2 | 3 (5) | 1 (7) | 4 (4) | 15 | 16 | 0.76 / 0.88 / 0.85 | no: wander, travel | no: travel |
| d1 | off | 2 | 2 / 1 | 2 | 4 (4) | 2 (6) | 3 (5) | 16 | 15 | 0.75 / 0.88 / 0.85 | no: wander, travel | no: travel |
| d2 | off | 2 | 2 / 1 | 2 | 2 (6) | 2 (6) | 5 (3) | 16 | 15 | 0.77 / 0.84 / 0.82 | no: travel | no: travel |
| d0 | measured | 2 | 1 / 1 | 2 | 4 (4) | 2 (6) | 3 (5) | 15 | 15 | 0.74 / 0.85 / 0.82 | no: wander, travel | no: travel |
| d1 | measured | 1 | 1 / 1 | 1 | 4 (4) | 2 (6) | 4 (3) | 14 | 13 | 0.74 / 0.83 / 0.80 | no: wander, travel | no: travel |
| d2 | measured | 1 | 2 / 1 | 1 | 3 (5) | 2 (6) | 4 (3) | 14 | 14 | 0.75 / 0.86 / 0.81 | no: wander, travel | no: travel |

## Still open

- **Open-loop forward at 0.12 is 75 % on the b1 referee and 81–86 % with the measured servo response**
  (§5.1). The falls are on draws whose pitch-joint zero offsets combine. The feedback (0.25) reaches 95–98 %
  on every realistic chain but loses at the harsh lag end. Its gain must be checked against the real servo
  before a firmware runs it.
- **The referee's servo chain is now a column** (`--servo-chain`, §11). Under `measured`, b1's 2 of 9
  passes become 0 of 9, on travel. The falls do not rise.
  - The measured lag (τ from step responses) probably double-counts the joint's own rise.
  - The fast servo's dead time is amplitude-dependent (18–27 ms on small steps, 40 ms fitted on stride
    steps). One integer tick models neither exactly.
  - A plant-level refit of the fast setting would pin both.
- **Top speed 0.15 m/s** (§3). The recipe's 0.24 m/s range is not reachable by this reference within 180
  deg/s and the ±40° ankle. The residual can add speed only within ±0.15 rad.
- **Clearance at speed:** 10–15 mm at 0.15 m/s, against the 20–25 mm target and 7 mm cables. The lab cards'
  falls are mostly the room.
- **Sidestep (20–40 % tracking) and turn (50–70 %) are weak**, and ankle-roll peaks reach 75–81 % of stall
  (some servo 89 % with feedback) for ≤ 0.3 s.
- **The MJX training distribution at action 0 falls 8–9/32** against the CPU referee's 5/64, with or without
  a stand second, open loop or feedback. Which DR term accounts for it is not separated.
- **Exploration noise** at brax's initial scale knocks the reference down (14/16). If R1 learns slowly, an
  arm with a lower initial policy std is the next thing to try.
- **The reference is untested on hardware.** The gait clock and the reference would need to run in the
  firmware (§9) before a residual policy can be deployed. The SIL path does not exist.
- **`walk_ref: analytic` resolves at run time** to `sim/walk_ref_v6ar.npz` in the checkout. A later re-record
  changes what an old run's config means. Record a new npz under a new name.
