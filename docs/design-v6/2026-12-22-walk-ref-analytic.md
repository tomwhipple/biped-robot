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
    implemented. (Implemented in §13: `--policy-zero-init --policy-init-std`, arm R3.)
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

**Question.** Does the residual policy on the analytic reference (§8, §10) learn the room without losing the
open floor, and does it pass the gate?

**Answer.**
- **No.** No student passes the b1r gate on either chain: 0 of 9 under `off`, 0 of 9 under `measured`, 0 of 9
  under `train-slow`. One student (`_s1` d2) meets the card terms under `off` and misses only the travel bar.
  None beats the zero-action reference: every student walks less in range than the reference does.
- **It lost the reference's open floor.** The reference alone falls 0 of 8 on `line_1m`, `walk_steps` and
  `push`. The nine students fall 21, 15 + 16 and 21 times there (of 72 each).
  - Walking falls are 154 of 576 under `off` and 168 under `measured`. The b1 recipe has 130 → 119 and V4
    106 → 84. The zero-action reference, counted as nine copies, would have 117 → 117.
  - Of the three arms, R1 is the only one whose falls *rise* with the servo chain.
- **The room gained a little, in the cables.** Room passes are 133 of 216 under `off`, 14.8 per student
  against the reference's 12. The gain is in `lab_cables`: 4.4 passes per student against 2. Under
  `measured` it is 116 (12.9 per student; the reference 12).
- **R1 converged to the b1 gait, not to the reference.** On `line_1m` the students walk 0.091–0.104 m/s
  along their heading. They lean 8.0° (median, seeds 507/607/707) 0.4–0.6 s after the walk command, and they
  fall on the same two draws as b1. b1 d0: 0.103 m/s, 9.6 / 9.5° on 507 / 707, falls on 507 and 707. The
  reference: 0.138 m/s, 0.3 / 1.1°, no fall on either draw.
- **The residual is not saturated.** Mean |a| is 0.42 of the 0.15 rad authority (0.063 rad). 7–8 % of
  samples are at ≥ 0.8 of it, none at ≥ 0.95 (largest 0.93). Falling episodes in their last second: 0.49
  and 11 %. Much of the residual is a steady offset (12.4).
- **The feedback arm R1f (12.5; one seed, 223M) is the best of the arm.** Gate 0 of 3 on both chains. Under
  `measured` all three students meet the travel bar (0.91–0.93 m at 0.12 m/s) and fall 36 times of 192.
  Seed 84's R1 students fell 56. R1f misses `lab_wander` (upright 3–5 of 8), and d2 also misses
  `walk_steps_L`. Its wander falls are
  backward, after walking into a wall. Seed 707 still falls on every open-floor card.
- **Recommendation (12.6):**
  1. reference feedback on: R1f on seeds 85 and 86 at the full 300M;
  2. then a lower initial exploration noise on top of it;
  3. continuing training is a cheap aside;
  4. a faster reference and an unchanged repeat come later;
  5. a larger residual comes last.

### 12.1 What was graded

- **Runs.** The teachers are `robot_v9_walk_r1_labc`, `_s1`, `_s2` (seeds 84–86, 300M steps each, 2048 envs,
  `--walk-ref analytic --walk-ref-residual 0.15 --stale-subtree-mass`, the lab world, kicks 0.06–0.6). Each
  has three stock distils (`_s128r24`, `d1`, `d2`). The feedback arm `robot_v9_walk_r1f_labc` is 12.5. All
  config.json files carry `walk_ref: analytic`, `walk_ref_residual: 0.15` and plant
  `bimo_biped_v6ar_meas_sole.xml`.
- **Referee.** `eval_precision.py` at 28e9d275 (this branch) on copies of the run dirs: the nine scenarios,
  8 seeds, `--trace`, `--servo-chain off | measured`. The students are also graded on `train-slow`. The
  in-range probe is `sim/walk_speed_probe.py --servo-chain` (0.12 / 0.18 / 0.24 m/s, 10 s after a 1 s
  stand).
- **Scripts** are in `/tmp/r1grade/` (not in git):
  - `grade.py` wraps `eval_precision.main()` and `walk_speed_probe.main()` unchanged. It logs the policy's
    action per episode, and the tick of each world contact, without changing the action. Each card
    reproduced to the episode when re-run.
  - `r1table.py`, `doctable.py`, `fails.py`, `roomcat.py`, `tilt.py`, `gait.py` and `probe_seeds.py` do the
    counting. It follows `/tmp/v4grade/v4table.py` (the V4 record, catch-step §9): falls = `fall_count` over
    the eight walking scenarios; swing peak = the median over them of `swing_peak_med`; lean =
    `catch_step_v9.trace_row` on `line_1m` (tilt from `up_z`, 1.4–1.6 s); fall direction = planar motion in
    the last 0.4 s.
- **The residual map is built from the run's config.** The run's own config was graded with the policy
  replaced by a zero action, and no `--walk-ref-replay`. It reproduces the zero-action baseline rows of
  `walk_ref_2026-12-22_referee_baseline.txt` exactly: `line_1m` 1/8, t = 8.6 s, wobble 0.34, 14.4 W, falls
  0 %; `lab_route` 7/8, route 95 %, falls 12 %. Graded on all nine scenarios and the probe, it gives the
  reference's §11 rows on `off` and `measured` (13 / 13 walking falls; 0.94 / 1.14 / 1.14 and
  0.93 / 1.16 / 1.16 m).
- **Gate terms.**
  - The b1r gate is as §10: stand 8/8; `line_1m`, `walk_steps_L/R` and `push` ≤ 2 falls; `lab_wander`
    upright ≥ 6/8; `lab_route` ≥ 6/8; in-range travel ≥ 0.85 m at each of the three speeds.
  - "Beats the reference" has three terms:
    - room passes (`lab_wander` + `lab_route` + `lab_cables` successes) > 12 of 24;
    - in-range travel ≥ the reference's on the same chain (off 0.94 / 1.14 / 1.14 m, measured
      0.93 / 1.16 / 1.16, train-slow 0.91 / 1.14 / 1.14);
    - no open-floor scenario (stand, line, steps L/R, turn, push) above 2 falls.

### 12.2 Per student (falls of 8; upright or passes of 8 in brackets)

The in-range cell is mean forward travel at 0.12 / 0.18 / 0.24 m/s, with falls of 8 in brackets. "mean abs a"
is the mean |action| over the eight walking scenarios, in units of the 0.15 rad authority, and the share of
samples at ≥ 0.8 of it. No sample of any student reaches 0.95. Every student stands 8/8 and falls 0 on
`turn_180`, on every chain.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r1_labc d0 | off | 2 | 1 / 2 | 0 | 2 | 5 (3) | 1 (7) | 3 (5) | 16 | 15 | 69 % | 1.26 | 0.77 / 0.76 / 0.69 (1/2/2) | 8.9 / 6.0 / 9.1° | 0.40, 5 % | no: wander, travel | no: travel |
| r1_labc d0 | measured | 2 | 2 / 1 | 0 | 2 | 6 (2) | 2 (6) | 4 (4) | 19 | 12 | 79 % | 1.19 | 0.76 / 0.75 / 0.71 (1/1/1) | 8.3 / 5.8 / 9.0° | 0.40, 4 % | no: wander, travel | no: room 12, travel |
| r1_labc d0 | train-slow | 1 | 1 / 1 | 0 | 1 | 4 (4) | 3 (5) | 5 (3) | 16 | 12 | 81 % | 0.95 | 0.69 / 0.69 / 0.67 (1/1/1) | 8.0 / 6.4 / 9.0° | 0.40, 3 % | no: wander, route, travel | no: room 12, travel |
| r1_labc d1 | off | 2 | 1 / 2 | 0 | 2 | 3 (5) | 1 (7) | 3 (5) | 14 | 17 | 86 % | 1.34 | 0.78 / 0.80 / 0.70 (1/1/2) | 9.1 / 5.9 / 9.3° | 0.40, 5 % | no: wander, travel | no: travel |
| r1_labc d1 | measured | 3 | 2 / 1 | 0 | 2 | 6 (2) | 2 (6) | 4 (4) | 20 | 12 | 80 % | 1.19 | 0.76 / 0.78 / 0.75 (1/1/1) | 8.2 / 5.7 / 9.1° | 0.40, 4 % | no: line, wander, travel | no: room 12, travel, open > 2 |
| r1_labc d1 | train-slow | 1 | 2 / 2 | 0 | 1 | 4 (4) | 3 (5) | 4 (4) | 17 | 13 | 94 % | 0.94 | 0.68 / 0.78 / 0.78 (1/1/2) | 7.6 / 6.1 / 8.7° | 0.39, 3 % | no: wander, route, travel | no: travel |
| r1_labc d2 | off | 2 | 1 / 2 | 0 | 2 | 4 (4) | 2 (6) | 2 (6) | 15 | 16 | 80 % | 1.26 | 0.77 / 0.71 / 0.70 (1/2/2) | 8.5 / 6.1 / 9.9° | 0.40, 5 % | no: wander, travel | no: travel |
| r1_labc d2 | measured | 2 | 2 / 1 | 0 | 2 | 4 (4) | 2 (6) | 4 (4) | 17 | 14 | 82 % | 1.19 | 0.76 / 0.78 / 0.82 (1/1/1) | 8.0 / 6.3 / 9.6° | 0.40, 4 % | no: wander, travel | no: travel |
| r1_labc d2 | train-slow | 1 | 2 / 2 | 0 | 1 | 4 (4) | 3 (5) | 3 (5) | 16 | 14 | 88 % | 1.00 | 0.67 / 0.80 / 0.79 (1/1/1) | 7.8 / 6.6 / 9.3° | 0.40, 3 % | no: wander, route, travel | no: travel |
| r1_labc_s1 d0 | off | 2 | 2 / 1 | 0 | 2 | 3 (5) | 1 (7) | 4 (4) | 15 | 16 | 87 % | 1.24 | 0.76 / 0.88 / 0.85 (1/1/1) | 7.6 / 5.1 / 8.4° | 0.46, 12 % | no: wander, travel | no: travel |
| r1_labc_s1 d0 | measured | 2 | 1 / 1 | 0 | 2 | 4 (4) | 2 (6) | 3 (5) | 15 | 15 | 87 % | 1.27 | 0.74 / 0.85 / 0.82 (1/1/1) | 6.6 / 4.7 / 7.4° | 0.46, 12 % | no: wander, travel | no: travel |
| r1_labc_s1 d0 | train-slow | 5 | 2 / 3 | 0 | 5 | 4 (4) | 3 (4) | 4 (3) | 26 | 11 | 92 % | 1.05 | 0.70 / 0.57 / 0.50 (1/2/2) | 6.7 / 5.6 / 8.1° | 0.45, 12 % | no: line, steps R, push, wander, route, travel | no: room 11, travel, open > 2 |
| r1_labc_s1 d1 | off | 2 | 2 / 1 | 0 | 2 | 4 (4) | 2 (6) | 3 (5) | 16 | 15 | 94 % | 1.30 | 0.75 / 0.88 / 0.85 (1/1/1) | 7.8 / 4.6 / 8.0° | 0.45, 12 % | no: wander, travel | no: travel |
| r1_labc_s1 d1 | measured | 1 | 1 / 1 | 0 | 1 | 4 (4) | 2 (6) | 4 (3) | 14 | 13 | 79 % | 1.34 | 0.74 / 0.83 / 0.80 (1/1/1) | 6.6 / 4.3 / 7.3° | 0.46, 12 % | no: wander, travel | no: travel |
| r1_labc_s1 d1 | train-slow | 4 | 2 / 3 | 0 | 4 | 3 (5) | 3 (4) | 5 (2) | 24 | 11 | 96 % | 1.05 | 0.68 / 0.55 / 0.58 (1/1/2) | 7.2 / 5.7 / 8.4° | 0.44, 12 % | no: line, steps R, push, wander, route, travel | no: room 11, travel, open > 2 |
| r1_labc_s1 d2 | off | 2 | 2 / 1 | 0 | 2 | 2 (6) | 2 (6) | 5 (3) | 16 | 15 | 88 % | 1.30 | 0.77 / 0.84 / 0.82 (1/1/1) | 6.6 / 3.7 / 7.0° | 0.47, 13 % | no: travel | no: travel |
| r1_labc_s1 d2 | measured | 1 | 2 / 1 | 0 | 1 | 3 (5) | 2 (6) | 4 (3) | 14 | 14 | 93 % | 1.28 | 0.75 / 0.86 / 0.81 (1/1/1) | 5.7 / 3.3 / 6.4° | 0.47, 13 % | no: wander, travel | no: travel |
| r1_labc_s1 d2 | train-slow | 4 | 2 / 3 | 0 | 4 | 4 (4) | 3 (5) | 6 (2) | 26 | 11 | 92 % | 0.97 | 0.72 / 0.56 / 0.58 (1/1/2) | 6.0 / 4.3 / 7.2° | 0.45, 12 % | no: line, steps R, push, wander, route, travel | no: room 11, travel, open > 2 |
| r1_labc_s2 d0 | off | 2 | 2 / 2 | 0 | 2 | 6 (2) | 1 (7) | 4 (4) | 19 | 13 | 84 % | 1.34 | 0.71 / 0.87 / 0.87 (0/1/2) | 10.8 / 7.7 / 11.0° | 0.41, 5 % | no: wander, travel | no: travel |
| r1_labc_s2 d0 | measured | 4 | 2 / 2 | 0 | 4 | 4 (4) | 2 (6) | 6 (2) | 24 | 12 | 88 % | 1.27 | 0.73 / 0.87 / 0.84 (0/1/2) | 9.3 / 6.3 / 9.5° | 0.42, 5 % | no: line, push, wander, travel | no: room 12, travel, open > 2 |
| r1_labc_s2 d0 | train-slow | 5 | 2 / 3 | 0 | 5 | 5 (3) | 3 (5) | 2 (6) | 25 | 14 | 96 % | 1.18 | 0.70 / 0.78 / 0.74 (0/1/1) | 8.8 / 6.4 / 9.3° | 0.41, 5 % | no: line, steps R, push, wander, route, travel | no: travel, open > 2 |
| r1_labc_s2 d1 | off | 4 | 2 / 2 | 0 | 4 | 5 (3) | 1 (7) | 2 (5) | 20 | 15 | 90 % | 1.26 | 0.70 / 0.85 / 0.84 (0/1/2) | 9.3 / 5.8 / 9.3° | 0.42, 5 % | no: line, push, wander, travel | no: travel, open > 2 |
| r1_labc_s2 d1 | measured | 4 | 1 / 1 | 0 | 4 | 6 (2) | 3 (5) | 4 (4) | 23 | 11 | 87 % | 1.18 | 0.72 / 0.87 / 0.85 (0/1/2) | 8.1 / 4.9 / 8.3° | 0.42, 5 % | no: line, push, wander, route, travel | no: room 11, travel, open > 2 |
| r1_labc_s2 d1 | train-slow | 4 | 1 / 2 | 0 | 4 | 4 (4) | 3 (5) | 3 (5) | 21 | 14 | 90 % | 1.10 | 0.66 / 0.78 / 0.73 (0/2/3) | 7.3 / 4.9 / 8.1° | 0.42, 5 % | no: line, push, wander, route, travel | no: travel, open > 2 |
| r1_labc_s2 d2 | off | 3 | 2 / 3 | 0 | 3 | 5 (3) | 2 (5) | 5 (3) | 23 | 11 | 87 % | 1.36 | 0.71 / 0.84 / 0.82 (0/1/2) | 10.6 / 7.3 / 11.2° | 0.42, 6 % | no: line, steps R, push, wander, route, travel | no: room 11, travel, open > 2 |
| r1_labc_s2 d2 | measured | 4 | 2 / 1 | 0 | 4 | 5 (3) | 1 (7) | 5 (3) | 22 | 13 | 86 % | 1.23 | 0.72 / 0.85 / 0.81 (0/1/2) | 9.0 / 6.3 / 9.6° | 0.41, 5 % | no: line, push, wander, travel | no: travel, open > 2 |
| r1_labc_s2 d2 | train-slow | 5 | 2 / 1 | 0 | 5 | 4 (4) | 3 (5) | 3 (4) | 23 | 13 | 91 % | 1.08 | 0.70 / 0.78 / 0.74 (0/1/1) | 8.1 / 6.0 / 9.0° | 0.42, 5 % | no: line, push, wander, route, travel | no: travel, open > 2 |

**The nine students per chain**, with the comparison arms:

| | walking falls of 576 | b1r gate | card terms only | beats ref | forward share | lean 507/607/707 (median) | in range, mean m | room passes of 216 | line / steps L / steps R / push / wander / route / cables falls | swing peak (median) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R1, off** | **154** | **0 of 9** | 1 | 0 | 85 % | 8.0° | 0.75 / 0.83 / 0.79 | 133 | 21 / 15 / 16 / 21 / 37 / 13 / 31 | 1.30 cm |
| **R1, measured** | **168** | **0 of 9** | 0 | 0 | 85 % | 7.3° | 0.74 / 0.83 / 0.80 | 116 | 23 / 15 / 10 / 22 / 42 / 18 / 38 | 1.23 |
| R1, train-slow | 194 | 0 of 9 | 0 | 0 | 92 % | 7.3° | 0.69 / 0.70 / 0.68 | 113 | 30 / 16 / 20 / 30 / 36 / 27 / 35 | 1.05 |
| b1 recipe, off → measured (§11.4) | 130 → 119 | 2 → 0 of 9 | | | 84 % (off) | 9.55° (off) | | | 21 / 20 (L+R) / 22 / 26 / 11 / 29 (off, V4 record) | 1.31 |
| V4, off → measured (§11.4) | 106 → 84 | 0 → 0 of 9 | 2 (off) | | 69 % (off) | 9.2° (off) | | | 13 / 15 (L+R) / 14 / 29 / 12 / 23 (off) | 1.11 |
| zero-action reference, off / measured (one subject × 9) | 117 / 117 | – | – | – | 23 % / 15 % | 1.1° / 1.4° | 0.94 / 1.14 / 1.14; 0.93 / 1.16 / 1.16 | 108 / 108 | 0 / 0 / 0 / 0 / 5 / 1 / 6 per subject (off) | 0.96 / 0.84 |

- **Distance to the gate under `measured`.** Every student misses the travel bar, by 0.09–0.13 m at
  0.12 m/s (best 0.76 m; under `off` best 0.78 m). All nine also miss `lab_wander` (upright 2–5 of 8). The
  seed-86 students miss `line_1m` and `push` too. No student is within one episode and 3 cm of a pass.
- **The chain.** `measured` adds 14 falls over `off`, mostly in the room (wander +5, route +5, cables +7).
  `train-slow` adds 40, mostly on the open floor (line +9, push +9). For the b1 recipe and V4 the falls went
  down with the chain.
- **By seed.** Seed 84's students have 45 walking falls (off), seed 85's 47, seed 86's 62. The seed-86 family
  leans most (10.6–10.8° on 507 and 707) and falls 3–4 times on `line_1m` and `push`.

**Teachers** (training eval: deterministic policy, MJX, kicks and the world on):

| teacher | eval episode length, last (range over evals 2–12) | reward per step | walking falls off / measured | wander up / route pass (off) | room passes off / measured | in range m, off | in range m, measured | lean 507/607/707 (off) |
|---|---|---|---|---|---|---|---|---|
| r1_labc | 311.9 (177–340) | 5.62 | 20 / 20 | 2 / 6 | 11 / 11 | 0.73 / 0.73 / 0.69 | 0.75 / 0.80 / 0.82 | 8.9 / 6.1 / 9.6° |
| r1_labc_s1 | 319.3 (193–336) | 5.46 | 15 / 15 | 5 / 6 | 15 / 14 | 0.75 / 0.89 / 0.86 | 0.73 / 0.85 / 0.83 | 9.0 / 6.2 / 9.4° |
| r1_labc_s2 | 315.5 (176–349) | 5.58 | 21 / 22 | 4 / 5 | 14 / 13 | 0.71 / 0.88 / 0.80 | 0.74 / 0.88 / 0.83 | 10.3 / 7.2 / 11.6° |
| *b1_labc (V4 record)* | *311 (301–362)* | *5.89* | *12* | *4 / 7* | | *0.87 / 0.97 / 1.03* | | *8.4 / 7.0 / 10.2°* |

- **The first eval** (the untrained network, deterministic) lasts 158 / 152 / 141 steps and falls in 98 %
  of episodes. b1, warm-started from a2, began at 339.
- **Episode length plateaus from about 83M** (290–340 steps). Reward per step rises from 5.2 to 5.6.
  The exploration std (`policy_dist_mean_std`) is 0.40 at 27M and 0.116 at the end.
- **The teachers grade no better than their students.** They have 15–21 walking falls; their students have
  14–23.

### 12.3 Where it fails

**Two draws carry two thirds of the falls.** Under `off`, 103 of the 154 falls are on seeds 707 (63) and 507
(40).
- **Seed 707** falls in every student, on all seven walking cards but `turn_180` (9 of 9 each), and on both
  chains. Seed 507 falls on `line_1m` and `push` in 9 of 9 students.
- **On the open floor every fall is forward** (73 of 73 under `off`). On `line_1m` and `push` the median is
  2.7 s (2.1–12.8 s), about 1.7 s after the walk command, at the first steps. On `walk_steps` it is 2.5–5.9 s.
- **The same draws under the reference** (the run's config, zero action): no fall, a lean of 0.3° (507) and
  1.1° (707) at 1.4–1.6 s. The students lean 6.6–10.8° and 7.0–11.2° there (`off`). The falls are the residual's, not the draw's
  alone. These are the draws of the catch-step record's lean (its §6; seed 707 is its worst), and b1 d0 falls
  on the same two.

**The open-floor falls and the command** (`probe_seeds.py`, `off`: a straight walk at a fixed command, per
seed, the tilt at 1.4–1.6 s):

| command, m/s | students falling on 707 | on 507 | others | student tilt at 1.4–1.6 s, seeds 507 / 707 | reference |
|---|---|---|---|---|---|
| 0.12 | 2 of 5 tried (seed 84 and 85 d0 fall; the three seed-86 students do not) | 0 of 5 | 0 | 3.1–3.8 / 3.5–5.3° | no falls; 0.3 / 1.1° |
| 0.15 (the cap) | 8 of 9 | 0 of 9 | 0 | 3.5–4.5 / 4.1–6.1° | no falls |
| 0.30 (`walk_steps`) | 9 of 9 | 6 of 9 (seeds 84 and 86) | 0 | 5.9–8.3 / 6.4–9.1° | no falls |
| 0.40 (`line_1m`, `push`) | 5 of 5 tried | 5 of 5 tried | 1 (607) | 7.6–10.8 / 8.4–11.2° | no falls; tilt unchanged |

- **Seed 707 falls at the cap and, for two of five students, below it.** Above the cap, seed 507 joins, and
  the lean grows with the command. The reference saturates the command at 0.15 m/s, so its tilt does not
  change with the command. The policy sees the raw command, which on these cards is outside its 0.05–0.24
  training range.
- **The tilt alone does not decide the fall.** At 0.12 m/s the seed-86 students tilt 5.1–5.3° on 707 and
  stay up, while seed 85's d0 tilts 3.5° and falls.
- **The 0.15 m/s cap limits passes, not falls.**
  - `line_1m` passes need 1 m in ≤ 8 s after the command. The reference at the cap takes 8.1–8.6 s and
    passes 1–2 of 8.
  - `push_gauntlet` passes need 2 m in 13 s: a 0.154 m/s mean, above the cap. No gait that keeps to the
    reference's speed can pass it.
  - The students pass neither (0 of 72 each). They walk 0.10 m/s along their heading and reach 0.79 m
    furthest on `line_1m`, under the cap, so the cap is not what limits R1 now.
  - The gate counts falls on these cards (≤ 2), not passes, and the falls do not come from the cap.

**The room** (`roomcat.py`; world-contact ticks logged by the wrapper):

| room falls, nine students | off | measured | what they look like |
|---|---|---|---|
| early, < 4 s, no contact | 22 (all seed 707) | 24 (707) | the open-floor fall: forward at 3.0–3.3 s |
| `lab_cables`, after touching the episode's cable | 23 (20 forward) | 29 (26 forward) | cable contact for 1–2 s, then a forward fall. In 17 of 22 (`off`) and 28 of 29 (`measured`) of the cable falls after 4 s, it comes 0.1–0.3 s after the base passes the crossing mark: a trip while stepping over (cable 7 mm, swing peak 1.2–1.3 cm) |
| `lab_wander`, within 1.5 s of a wall or furniture contact | 22 (13 back, 7 side) | 25 (19 back) | wander has no steering: the robot walks into a wall (`wn5`, `we8`, `ws2`, `ww15`) and pushes for 1–4 s, then falls backward |
| `lab_wander` / `lab_route`, no recent contact | 13 (forward) | 20 (forward) | seeds 107, 407, 507 at wander's 0.05–0.24 m/s draws, and 507 on the route |

- **Against the reference.** The reference's cable falls are backward or sideways, 0.2–1 s after the cable
  contact. Its wander falls are backward, several with no contact at all (seeds 107, 507, 707 at 3–15 s).
  The residual turned the cable falls forward and got more robots over the cable: 40 passes against the
  reference's 18 (nine copies).
- **`lab_route`** is 58 of 72 passes (`off`) against the reference's 63. Its falls are seed 707 (9) and
  seed 507 (3).

**What the residual does in the failures.**
- **Not saturated.** In the last second before a fall, mean |a| is 0.49 with 11 % of samples at ≥ 0.8
  (`off`). Upright episodes: 0.43 and 7.5 %. No sample is at ≥ 0.95 in any episode. The falls are not a
  correction running out of authority.
- **What it is doing.** In the 707 and 507 falls the last second is the same pattern as in ordinary
  walking:
  - hip pitch +0.4 to +0.8 of the authority and knees +0.3 to +0.8 on both legs;
  - hip roll +0.3 to +0.45 (L) and −0.4 (R);
  - ankle roll −0.2 to −0.5 (L) and +0.3 to +0.4 (R).
  The size of the residual differs by family: 5 % of samples at ≥ 0.8 for seeds 84 and 86, 12 % for 85.

### 12.4 The residual: offset, not feedback (measured)

- **Standing** (`stand_10s`), the residual is almost constant (per-joint std 0.01–0.02). It sits at hip
  pitch −0.3 to −0.35 and ankle pitch +0.25 to +0.4 on both legs, and hip roll L +0.1 to +0.15: a posture
  change of about 0.05 rad. The knee offset differs in sign between families (+0.1 to +0.2 for seed 84,
  −0.1 to −0.15 for seed 85).
- **Walking**, each joint has a mean of ±0.3 to ±0.55 (hip pitch, knees, hip and ankle roll, L hip yaw) and a
  varying part of about the same size (std 0.17–0.42). Mean |a| is 0.40–0.47.
- **Scaling the residual at grading** (counterfactual on seed 84's three students, `off`; the policy
  trained at 1×):

| action × | walking falls (of 64 each) | line / push falls | room passes | in range, m | lean 507 / 607 / 707 |
|---|---|---|---|---|---|
| 0 (the reference) | 13 | 0 / 0 | 12 | 0.94 / 1.14 / 1.14 | 0.3 / 1.8 / 1.1° |
| 0.5 | 17–19 | 2–3 / 2–3 | 13 | 0.82–0.87 / 1.03–1.08 / 0.96–1.03 | 3.6–3.7 / 2.2–2.4 / 4.9–5.3° |
| 1 (as trained) | 14–16 | 2 / 2 | 15–17 | 0.77–0.78 / 0.71–0.80 / 0.69–0.70 | 8.5–9.1 / 5.9–6.1 / 9.1–9.9° |
| 1.5 | 92–97 % of all episodes fall | | 0–5 passes of 72 card episodes | 8 of 8 fall at every speed | |

  - Half the residual gives back much of the travel (most of it at 0.18 m/s) and halves the lean. The room passes fall back to the
    reference's, and the 707 / 507 falls stay.
  - So the residual's walking component buys the cable passes and costs travel. Something in it that
    survives halving also topples those two draws. The two parts cannot be told apart by scaling.
- **Speed.** On `line_1m` the students' speed along their heading is 0.091–0.104 m/s (`off`); the
  reference's is 0.138 m/s. The median heading change over the walk is 4–51° per student against the
  reference's 12°, so it is not consistently larger. In the probe at 0.12 m/s two students walk
  0.085–0.093 m/s along their heading against the reference's 0.107. The travel loss is slower walking, not
  only drift.

### 12.5 The feedback arm (`robot_v9_walk_r1f_labc`)

- **The run.** R1's flag line with `--walk-ref-feedback` (the reference's IMU feedback, gains 0.25), seed 84.
  It ran 223M of the planned steps (the job asked for 217M to fit the window), not 300M. It has three stock
  distils.
- **Zero action** on its config reproduces the reference-with-feedback rows of
  `walk_ref_2026-12-22_referee_baseline.txt`: `line_1m` 2/8, t = 8.2 s, wobble 0.25, 12.6 W; `lab_route` 8/8,
  route 100 %.
- **Two baselines.** Its own zero action is the reference + feedback (§11.3: room passes 14 on `off` and
  `measured`; in range 1.00 / 1.26 / 1.26 and 0.90 / 1.09 / 1.09 m). It is graded against both that and the
  §8 terms.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref (either) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r1f d0 | off | 2 | 2 / 1 | 0 | 1 | 4 (4) | 2 (6) | 3 (5) | 15 | 15 | 33 % | 1.56 | 0.90 / 0.85 / 0.99 (1/2/1) | 6.7 / 4.4 / 8.9° | 0.37, 3 % | no: wander | no: travel |
| r1f d0 | measured | 1 | 1 / 1 | 0 | 1 | 4 (4) | 1 (7) | 2 (6) | 11 | 17 | 64 % | 1.40 | 0.93 / 1.07 / 0.94 (0/1/1) | 6.9 / 4.7 / 8.8° | 0.37, 3 % | no: wander | no: travel |
| r1f d0 | train-slow | 2 | 1 / 2 | 0 | 2 | 3 (5) | 2 (6) | 4 (4) | 16 | 15 | 88 % | 1.15 | 0.73 / 0.85 / 0.89 (1/2/3) | 6.5 / 4.7 / 8.3° | 0.37, 3 % | no: wander, travel | no: travel |
| r1f d1 | off | 2 | 2 / 2 | 0 | 2 | 4 (4) | 1 (7) | 3 (5) | 16 | 16 | 44 % | 1.62 | 0.90 / 0.83 / 0.87 (1/2/2) | 7.2 / 4.3 / 9.4° | 0.37, 3 % | no: wander, travel | no: travel |
| r1f d1 | measured | 1 | 1 / 1 | 0 | 1 | 3 (5) | 1 (7) | 3 (5) | 11 | 17 | 73 % | 1.49 | 0.92 / 1.06 / 0.98 (0/1/1) | 6.9 / 4.5 / 9.0° | 0.37, 2 % | no: wander | no: travel |
| r1f d1 | train-slow | 2 | 1 / 2 | 0 | 2 | 3 (5) | 1 (7) | 4 (4) | 15 | 16 | 87 % | 1.23 | 0.77 / 0.92 / 0.89 (1/2/2) | 6.3 / 4.4 / 8.3° | 0.37, 3 % | no: wander, travel | no: travel |
| r1f d2 | off | 1 | 2 / 1 | 0 | 1 | 5 (3) | 2 (6) | 3 (5) | 15 | 14 | 53 % | 1.40 | 0.88 / 0.87 / 0.96 (1/2/2) | 6.1 / 4.8 / 8.9° | 0.37, 3 % | no: wander | no: travel (and room 14 against the feedback reference) |
| r1f d2 | measured | 1 | 3 / 1 | 0 | 1 | 4 (4) | 1 (7) | 3 (5) | 14 | 16 | 57 % | 1.46 | 0.91 / 1.07 / 0.96 (0/1/1) | 6.2 / 4.7 / 8.4° | 0.37, 3 % | no: steps L, wander | no: travel, open > 2 |
| r1f d2 | train-slow | 1 | 1 / 1 | 0 | 1 | 4 (4) | 2 (6) | 4 (4) | 14 | 14 | 79 % | 1.20 | 0.75 / 0.89 / 0.86 (0/2/2) | 5.9 / 4.3 / 7.7° | 0.37, 3 % | no: wander, travel | no: travel |

**Against R1 on the same seed** (the three seed-84 students each; walking falls of 192):

| | R1 off | R1f off | R1 measured | R1f measured | R1 train-slow | R1f train-slow |
|---|---|---|---|---|---|---|
| walking falls | 45 | 46 | 56 | **36** | 49 | 45 |
| line / steps L / steps R / push | 6 / 3 / 6 / 6 | 5 / 6 / 4 / 4 | 7 / 6 / 3 / 6 | 3 / 5 / 3 / 3 | 3 / 5 / 5 / 3 | 5 / 3 / 5 / 5 |
| wander / route / cables falls | 12 / 4 / 8 | 13 / 5 / 9 | 16 / 6 / 12 | 11 / 3 / 8 | 12 / 9 / 12 | 10 / 5 / 12 |
| room passes of 72 | 48 | 45 | 38 | **50** | 39 | 45 |
| in range, m (mean of three students) | 0.77 / 0.76 / 0.70 | **0.89 / 0.85 / 0.94** | 0.76 / 0.77 / 0.76 | **0.92 / 1.07 / 0.96** | 0.68 / 0.76 / 0.75 | 0.75 / 0.89 / 0.88 |
| forward share of falls | 78 % | 43 % | 80 % | 64 % | 88 % | 84 % |
| lean 507/607/707, median | 8.9° | 6.7° | 8.2° | 6.9° | 7.8° | 6.3° |
| mean abs a, share ≥ 0.8 | 0.40, 5 % | 0.37, 3 % | 0.40, 4 % | 0.37, 3 % | 0.40, 3 % | 0.37, 3 % |
| swing peak, median | 1.26 cm | 1.56 | 1.19 | 1.46 | 0.95 | 1.20 |

- **Gate: 0 of 3 on either chain, but the nearest any arm has come under `measured`.**
  - Every student meets the travel bar under `measured` (0.91–0.93 / 1.06–1.07 / 0.94–0.98 m). Under `off`
    two of three meet it (d1 is at 0.83 m at 0.18 m/s).
  - All three miss `lab_wander` (upright 3–5 of 8 against 6); d2 also misses `walk_steps_L` (3 falls) under
    `measured`.
  - `measured` d1 is one `lab_wander` episode from a b1r pass, with nothing else missing; d0 is two.
  - The nearest before was b1 d0: one `lab_wander` episode and 2 cm of travel short (§11.4).
- **It does not beat its own zero action.**
  - The reference + feedback walks 0.90 / 1.09 / 1.09 m on `measured`. R1f is above it at 0.12 m/s and
    below it at 0.18 and 0.24.
  - The open-loop reference is 0.93 / 1.16 / 1.16, so the §8 travel term fails too.
  - Room passes, 14–17 per student, beat both baselines (12, 14) except d2 under `off`.
- **Falls under `measured`: 36 of 192**, 12 per student. R1 had 18.7 per student, the b1 recipe 13.2 and V4
  9.3 (§11.4).
  - It falls fewer times under `measured` than under `off` (46), as b1 and V4 did and R1 did not.
  - The teacher has 16 walking falls on `off` and 13 on `measured`. It walks 0.87 / 0.90 / 0.92 m (`off`)
    and 0.91 / 1.05 / 0.96 m (`measured`) in range, with room passes 18 / 15. Its training eval: episode
    length 313 at 223M (168–325 over evals 2–12), first eval 158 (98 % falls) as R1's.
- **Where it still fails.**
  - **Seed 707:** 3 of 3 students on every open-floor card and on the route (early, < 4 s). In the probe
    (d0), 707 falls at every command from 0.12 to 0.40 m/s, leaning 5.6–8.9° at 1.4–1.6 s.
  - **Seed 507 no longer falls** in the probe at any command. Its lean is 3.9–6.7°. On the cards it falls on
    `walk_steps_L` only under `off` (3 times), and on `lab_cables` (3) and `walk_steps_L` (1) under
    `measured`.
  - **`lab_wander`:** every fall under `off` (13 of 13) and 9 of 11 under `measured` is backward, within
    1.5 s of a wall or furniture contact.
    - 19 of 24 wander episodes touch the world, and all 13 falls (`off`) are among them.
    - b1 d0 touches in 6 of 8 and survives 5 of the 6. R1f d0 touches in 6 and survives 2.
    - So the wander miss is the wall, not the floor. R1f walks further in 30 s (3.7 m against b1 d0's 2.7 m),
      so it meets walls more often, and it does not survive them.
  - **`lab_cables`:** 6 (`off`) and 5 (`measured`) falls after touching the cable. Under `off` they are
    backward or sideways (5 and 1), as the reference's are. Under `measured` they are forward (4 of 5), as
    R1's are.
- **The residual is smaller:** mean |a| 0.37, 2–3 % of samples at ≥ 0.8, none at ≥ 0.95. In falls it is the
  same, 0.41 in the last second with 1.8 % at ≥ 0.8. With the reference correcting the tilt, the policy uses
  less of its authority.
- **Read with care.**
  - This is one seed, at 223M against R1's 300M, and the referee's eight seeds again.
  - The gain is clearest under `measured`. Under `off` the falls are level with R1 seed 84 (46 against 45).
  - The travel gain is large under both chains.

### 12.6 Recommendation for the next arm (from this evidence only)

Ranked:

1. **Reference feedback on: replicate R1f on seeds 85 and 86 at the full 300M.**
   - *For* (12.5), against R1 on the same seed under `measured`:
     - falls 56 → 36 of 192; in-range travel 0.76 → 0.92 m at 0.12 m/s; room passes 38 → 50;
     - seed 507's open-floor falls gone; a smaller residual (0.37, 3 % ≥ 0.8);
     - every student meets the travel bar, and one is a single `lab_wander` episode from a pass.
   - *Against:* one seed, cut to 223M. Under `off` the falls are level with R1 (46 against 45). Seed 707
     still falls everywhere.
   - *Firmware:* the feedback must then run on the robot too (§9: a tilt, a baseline filter, three gains),
     and its gain needs checking against the real servo response (§5.1, §11).
   - *Missing:*
     - two more seeds, to tell a recipe from a lucky seed;
     - why it does not survive wall contact in `lab_wander` (b1 d0 survives 5 of 6 such episodes, R1f d0 2
       of 6).
2. **Lower initial exploration noise, with a zero-mean start (zero-initialised last layer),** best on top
   of the feedback.
   - *For:*
     - The untrained network falls in 98 % of training-eval episodes in R1 and R1f alike (§7 measured 14/16
       at brax's initial std, 1/16 with the reference alone).
     - R1 then converged to the b1 gait, not to a correction of the reference: the same speed, onset lean and
       failure draws (12.3). It lost the open floor and the speed the reference had.
     - The residual is not authority-limited (12.3, 12.5), so the start, not the authority, is the lever left
       in the action map.
   - *Against:* §7's MJX baseline at action 0 already falls 8–9/32 on the training DR, so even a quiet start
     is not benign. The reward may pull any start to the same gait.
   - *Missing:* a run, or a short MJX check that a std ~0.2 start keeps the reference's open floor through
     the first ~30M steps.
3. **Continue training from the checkpoint** (r1, or better r1f from 223M to 300M+).
   - *Against:* episode length plateaued from about 83M in R1 and about 100M in R1f (290–340 steps). The
     teachers grade no better than their students. Seeds 84–86 agree on the failure (two draws, a forward
     onset fall).
   - *For:* it is cheap. For r1f it would also close the gap to the 300M the other arms had.
   - Expected gain: small. It does not touch the onset lean.
4. **A faster reference** (relaxing the knee-speed budget).
   - R1's students walk 0.10 m/s, under the 0.15 cap, so a higher cap does not help them. R1f's walk
     0.105–0.118 m/s on `line_1m` and 0.92 m at 0.12 m/s, closer to the reference.
   - It is the only route to `push_gauntlet` passes, which need more than the cap (12.3), and to robust
     `line_1m` passes. The gate does not count those passes.
   - Worth it once an arm keeps the reference's speed, which R1f nearly does.
5. **Training with kicks and the world as is** (R1 unchanged, more seeds). Three seeds already agree. No
   evidence it changes the verdict.
6. **Larger residual 0.25.**
   - *Against:* nothing is saturated (largest |a| 0.93, 7–8 % of samples ≥ 0.8, none ≥ 0.95).
     - At 1.5× the trained residual 92–97 % of episodes fall; at 0.5× travel returns.
     - More authority means more departure from the reference and, at the same std, 1.7× the exploration
       disturbance on it.
   - Last.

Not on the list, but the evidence points at it:
- **The command the policy sees.** The policy reads the raw command, while the reference saturates it at
  0.15 m/s. The onset lean grows with the command and seed 507 falls only above the cap (12.3). Two options:
  - give the policy the reference's saturated, filtered command;
  - or cap `--cmd-v-range` at 0.15.
  Either would remove the 507 falls on the cards that command 0.30–0.40. It would not remove 707's. Not
  tested.
- **Keep the residual small** (an L2 cost on the action, or a higher `--w-mimic`). Halving the trained
  residual at grading gave back 0.08 m of travel and half the lean (12.4). Not tested in training.

**Evidence missing for any of these:**
- why the residual leans at the walk onset: which reward term pays for it (the lean is in pitch or roll? the
  traces hold only `up_z`);
- whether the 707 fall survives a residual that keeps the reference's posture at the onset;
- the referee's eight seeds again put most of the falls on one or two draws (707, 507). A 64-draw probe
  (`catch_step_v9.py probe` style) would give the fall rate per arm with less noise.

## 13. Starting at the reference (2026-12-22 night; arm R3, job files only)

**Question.** R1 and R1F start from a fresh brax policy, whose initial exploration knocks the reference over
(§7, §12.6 item 2). Can training start *at* the reference, a mean action of exactly 0 with a small noise, and
how large may that noise be?

**Answer.**
- **brax's default init** (measured on the R1F job's network, seed 84, at the reset observations of 64 MJX
  draws, normalizer at its init state): the mean is not zero but small, |loc| 0.020 on average (largest
  0.07, about 0.01 rad). The exploration scale is 0.66–0.74, mean 0.70: a raw output of 0.012 ± 0.037 through
  softplus + 0.001. Sampled actions average |a| = 0.45, i.e. about 0.07 rad of white noise per leg joint per
  20 ms tick.
- **Three default-off trainer options** (below): `--policy-zero-init`, `--policy-init-std S`, `--w-residual W`.
  Off, the initial params and one PPO update hash identically to the parent commit.
- **What the initial policy does** (128 draws on the CPU referee env of §5, 64 MJX draws of the R1F training
  DR; forward 0.12 m/s for 10 s, the reference's feedback on as in R1F):
  - brax's init, sampled as PPO collects: 113 of 128 fall (88 %). The reference alone falls 1. On the MJX
    training DR the init falls 63 of 64, the reference 17.
  - zero mean with brax's scale (0.70) is no better: 105 of 128, 62 of 64. The noise does the damage, not
    the mean.
  - zero mean with S = 0.15: 3 of 128 (`measured` chain: 4, against the reference's 3), 25 of 64 on MJX.
    S = 0.2 doubles the CPU falls (9, 8); S = 0.3 falls 22 / 21 and 45 of 64.
- **Recommended: `--policy-zero-init --policy-init-std 0.15`**, the largest S within about 2× the
  zero-action fall rate on all three columns. Entropy unchanged. In a tiny CPU PPO the bonus did not grow
  the std back: the mean went 0.150 → 0.148 over 2048 Adam steps with it, and 0.150 → 0.141 without it
  (13.4).
- **Correction to §12.2.** The untrained network's deterministic action is not what made R1's first training
  eval fall in 98 % of episodes. It falls 6 of 128 on the CPU referee and 24 of 64 on the MJX DR, close to the
  reference. The training env is the cause: with the lab world and the kicks of the job line (0.06–0.6 m/s,
  p = 0.01 per tick, about five per episode), the zero-action reference falls 60 of 64 in 10 s (median fall
  3.2 s). R1F's trained teacher still ends 67 % of its eval episodes in a fall. So a start at the reference
  removes the policy's own falls (open floor) but not the kicks'.
- **Arm R3** (job files, not queued): R1F's flag line plus `--policy-zero-init --policy-init-std 0.15`, seeds
  84–86, and R3C (seed 84) that adds `--w-residual 1.0`.

### 13.1 What was built

| piece | where |
|---|---|
| `--policy-zero-init`, `--policy-init-std S` (train_mjx only; mac_train refuses them) | `train_mjx.make_network_factory`, `shape_policy_init`, `policy_init_check` |
| `--w-residual W`: reward −= W · mean(a²) over the 12 policy joints, every tick | `walker_env`, `mjx/env_mjx.py` (`w_residual`), `train_mjx` → config.json |
| preflight: S > 0.001, W ≥ 0, no `--init-from` with the init flags, the flags exist in the night clone's train_mjx, `w_residual` into the env test | `infra/night/preflight.sh.py` |
| the initial-policy probe (MJX on CPU, or `--cpu` on the referee env of §5) | `sim/mjx/policy_init_probe.py`; `walk_ref_analytic.rollout(act_fn=)` |
| parity R32 (`parity_test.py --residual-cost`) and 12 tests | `sim/mjx/parity_test.py`, `tests/test_policy_init.py` |

- **The map.** brax's tanh-normal policy is one MLP whose last layer emits 2 × 12 values: the Gaussian's
  loc, then its raw scale; scale = softplus(raw) + min_std (0.001), action = tanh(loc + scale · N(0, 1)),
  deterministic action tanh(loc). `--policy-zero-init` zeroes the loc half of that layer (weights and bias).
  `--policy-init-std S` zeroes the scale half's weights and sets its bias to softplus⁻¹(S − 0.001). So at
  step 0 the scale is S for every observation and joint. Both remain ordinary parameters: they train from
  there, and the scale may become state-dependent again. The hidden layers and the value net keep brax's
  init. The param tree, its shapes and the exported format are unchanged.
- **What S means.** S is the Gaussian's scale *before* the tanh, in action units. With a zero mean and a
  small S the tanh is nearly linear, so S is also the action's std (0.15 → a sampled |a| of 0.118 measured
  against 0.8 · 0.15 for a Gaussian). Under the residual map it is S × 0.15 rad of noise on each leg target:
  0.15 → 0.0225 rad (1.3°) per tick, against brax's ~0.07 rad. brax's default is 0.70 (softplus(0) + 0.001,
  spread 0.66–0.74 by the obs).
- **`--w-residual`** prices the clipped policy action, before the loop-gain DR, as `--w-action-rate` does.
  Nothing existing did this: `--w-action-rate` / `--w-action-acc` price the action's differences, and
  env_mjx's `w_stand_zero` prices mean(a²) only at a stand command (and is MJX-only).
- **Refused combinations.** `--init-from` replaces the policy with the checkpoint, so either init flag with it
  is a SystemExit in train_mjx and an error in preflight. S must exceed min_std 0.001.

### 13.2 Off is bit-identical (measured)

- **The trainer.** Off, `make_network_factory` returns the parent's own
  `functools.partial(make_ppo_networks, policy/value sizes)`. `train_mjx.main()` was run on the R1F flag line
  (jax impl on CPU, 8 envs, evals off) in this tree and in an export of the parent 96d7b6b4, and the saved
  params.pkl hashed (sha256 over the leaves):
  - `--steps 0` (the initial params): normalizer 11700363…, policy ee2aac36…, value ee7131cf… in both;
  - `--steps 64` (one PPO update: 8 envs × unroll 4 × 2 minibatches, the env stepped with the policy):
    normalizer 3b567a7d…, policy 7b01304c…, value 69a5a8f4… in both.
- **The CPU env.** The referee env from the b1 config (DR on), with and without the reference + feedback,
  3 seeds × 250 steps of fixed actions: the hash over qpos, qvel, obs and reward is a1ac0193… on both trees.
- **Liveness.** With the flags on, loc is exactly 0 and the scale exactly S (to float32) for random
  observations; R32-b: reward(W) − reward(0) = −W mean(clip(a)²) to 1.2e-7 in both envs.
- **Parity R32** (`parity_test.py --residual-cost`) passes. a, the airborne residual walk with feedback and
  the cost at W 2: qpos 9.6e-12, qvel 7.3e-10, reward 3.1e-8, obs 6.0e-8. b, the term as above, and the env
  without the option equals W 0 over 20 steps. A rollout with actions past ±1 is not a parity case: the CPU
  env keeps the unclipped action as `prev_action` (obs, action rate) and env_mjx the clipped one. That is
  older than this change; a tanh policy never leaves ±1.
- **Tests.** `tests/test_policy_init.py` (12) and every test file importing train_mjx, env_mjx, walker_env
  or distill (75 files, `-n 5 -p no:cacheprovider`): 768 passed, 11 skipped, 0 failed.

### 13.3 The initial policy's falls (measured)

Forward 0.12 m/s for 10 s, the R1F job's network for seed 84 (brax's key split), normalizer at its init
state (what the first rollouts and the first eval use).
- **CPU referee:** the §5 grid env, i.e. the b1 config with the env's own reference, residual 0.15 and
  feedback; 1 s stand first; seeds 3000–3127; pad μ drawn per seed; ok = no fall and ≥ 0.8 m. Columns
  `--servo-chain` none (as §5) and `measured` (§11).
- **MJX open floor:** the R1F flag line through make_parser / build_env_kw (jax impl), the world and the kicks
  dropped, the command pinned (`cmd_fixed`); 64 per-env DR models (BatchedEnv's), env keys 0–63, from the
  reset. The same draws for every row.
- "sampled" is tanh(loc + scale · ε), one noise key per row; "det" is tanh(loc). Zero mean, deterministic is
  action 0 exactly, the reference row.

| initial policy | CPU, none: falls / ok of 128, fwd m | CPU, `measured`: falls / ok, fwd | MJX open floor: falls of 64, fwd m (upright) | mean \|a\| (MJX) |
|---|---|---|---|---|
| **reference + feedback (action 0)** | **1 / 125**, 0.97 | **3 / 120**, 0.93 | **17**, 0.73 (0.94) | 0 |
| zero mean, S 0.04 | 2 / 125, 0.97 | 3 / 122, 0.93 | 17, 0.73 (0.93) | 0.032 |
| zero mean, S 0.08 | 2 / 126, 0.96 | 4 / 120, 0.92 | 15, 0.77 (0.89) | 0.063 |
| zero mean, S 0.10 | 2 / 126, 0.96 | 5 / 117, 0.92 | 20, 0.75 (0.93) | 0.079 |
| **zero mean, S 0.15** | **3 / 124**, 0.94 | **4 / 117**, 0.92 | **25**, 0.65 (0.93) | 0.118 |
| zero mean, S 0.20 | 9 / 115, 0.91 | 8 / 113, 0.87 | 33, 0.59 (0.90) | 0.155 |
| zero mean, S 0.30 | 22 / 102, 0.80 | 21 / 98, 0.79 | 45, 0.41 (0.83) | 0.227 |
| zero mean, brax's scale (0.70) | 105 / 16, 0.23 | 100 / 19, 0.27 | 62, 0.10 (0.68) | 0.444 |
| brax's init, sampled (R1, R1F) | 113 / 11, 0.16 | 109 / 11, 0.20 | 63, 0.12 (0.65) | 0.446 |
| brax's init, det (the training eval's) | 6 / 111, 0.88 | 8 / 105, 0.82 | 24, 0.65 (0.91) | 0.046 |

With the world and the kicks of the job line (MJX, the training env itself, the same 64 draws and command):

| initial policy | falls of 64 | fwd m (upright) | median fall |
|---|---|---|---|
| reference + feedback (action 0) | 60 | 0.22 (0.63) | 3.2 s |
| zero mean, S 0.15 | 61 | 0.20 (0.73) | 3.2 s |
| brax's init, sampled | 64 | 0.03 (–) | 1.8 s |

- **In the training env S 0.15 is the reference** (61 against 60 falls, the same median time); brax's init
  falls in every draw and 1.4 s sooner. What differs is the 3 s of walking before the fall, not the fall.
- **The noise topples the reference, from S ≈ 0.2 up.** At S ≤ 0.15 the falls are within the noise of
  the zero-action rate on the CPU referee (1–5 of 128 against 1–3). At 0.2 they triple; at 0.3 one draw in
  six falls. brax's 0.70 leaves 12–15 % of the robots up.
- **The mean does not matter at init.** Zeroing it alone changes nothing (105 against 113 falls), and
  brax's deterministic action is nearly harmless (6 of 128). The R1 / R1F start was a noise problem.
- **The MJX DR is harsher than the referee** (§7: 8–9 of 32 at action 0; here 17 of 64), but the ordering
  is the same: S 0.15 adds 8 falls of 64 to the reference's 17, S 0.3 adds 28.
- **The 2× rule.** The largest S with falls within about 2× the zero-action rate: 0.15 (CPU none 3 against
  1, a 1-fall baseline; `measured` 4 against 3; MJX 25 against 17). S 0.2 fails on the CPU columns (9 / 8),
  and on MJX it reaches 33 against 17, the 2× edge.
- **Sampling noise.** One noise key per row; at 128 draws a difference of 2–3 falls is not resolved.

### 13.4 The entropy bonus and the std

- **The recipe's entropy is 0.005, not 1e-2.** `build_env_kw` turns the default `--entropy 1e-2` into 0.005
  under `--precision` (and would turn an explicit 1e-2 into 0.005 too). R1 and R1F trained at 0.005.
- **What R1 and R1F did with it** (progress.jsonl, `policy_dist_mean_std`): from brax's 0.70 the std fell to
  0.44 by 20M, 0.22 by 41M and 0.12 by 200M, and stayed at 0.116–0.119 to the end. The PPO surrogate pulled
  it down against the bonus all the way. In raw terms that is −0.59 over the first ~4000 Adam steps (31
  batches × 32 minibatches × 4 passes), about half of Adam's lr · steps bound. The late equilibrium with the
  bonus on is 0.12.
- **The loss.** Per joint, the bonus pushes the raw scale up with gradient 0.005 · d log(scale)/d raw =
  0.005 · sigmoid(raw) / scale (0.0047 at S = 0.15). At a ratio of 1 the surrogate's push on the same raw is
  E[Â (ε² − 1)] times the same factor, where Â is the normalised advantage. So an advantage correlated with
  ε² − 1 (std √2) by more than about 0.0035 outweighs the bonus. So the bonus wins only where the noise costs nothing.
  At S = 0.15 the noise still costs falls (13.3), and the trained policies settle at 0.12. So the std
  should drift down toward 0.12 rather than back up toward 0.7. Adam bounds the drift to ±lr per step:
  over the first 20M (≈ 4000 steps) at most ±1.2 in raw, i.e. 0.05–0.43 from S = 0.15.
- **Tiny CPU PPO** (R1F flag line, open floor, jax impl, 16 envs, unroll 20, 32 minibatches × 4 passes =
  the recipe's 128 Adam steps per batch, on minibatches of 320 samples instead of 20 480; S 0.15, 16
  batches = 2048 Adam steps, about the recipe's first 10M steps in Adam steps):

  | batch (Adam steps) | 1 (128) | 4 (512) | 8 (1024) | 12 (1536) | 16 (2048) |
  |---|---|---|---|---|---|
  | `--entropy 0.005` (the recipe's): mean std (min–max) | 0.150 (0.14–0.16) | 0.150 (0.12–0.20) | 0.150 (0.12–0.21) | 0.148 (0.12–0.20) | 0.148 (0.11–0.22) |
  | `--entropy 0`: mean std (min–max) | 0.149 (0.14–0.16) | 0.148 (0.13–0.18) | 0.146 (0.12–0.19) | 0.144 (0.11–0.19) | 0.141 (0.10–0.19) |

  - The std does not grow back. With the bonus it drifts down slowly; without it, about four times faster.
    The surrogate pulls it down, and the bonus cancels about three quarters of that pull at S = 0.15.
  - The scale turns state-dependent within the first batch (min–max widening). That is the scale half's
    weights learning from zero.
  - Not the recipe's gradient. Minibatches 64× smaller make Adam's steps less consistent, so the real drift
    is likely faster, presumably in the same direction. The first 20M of R3's `policy_dist_mean_std` will
    say.
- **Recommendation: keep the entropy at 0.005.** It stays part of "the recipe" rather than becoming a second
  variable, and it is the value R1/R1F settled at 0.12 with. If R3's std is seen climbing past ~0.25 in the
  first 40M (`policy_dist_mean_std`), the follow-up is S 0.15 with `--entropy 0.0025`. That was not run.

### 13.5 Distill

- **The student's init does not matter** (read, not changed): `distill_student` builds a fresh stock
  `make_ppo_networks` student and regresses its deterministic action tanh(loc) onto the teacher's (MSE in
  tanh space, DAgger). The student's scale half is never trained or used; the referee and the firmware export
  read the mean only.
- **What carries over.** The student's config.json is the teacher's plus `distill`, so it carries
  `w_residual` (an env kwarg, used in the distill rollouts' reward, which the regression ignores) and the
  teacher's `train.policy_zero_init` / `policy_init_std` as provenance. `distill_student.env_kwargs` and
  `eval_precision.make_env` accept `w_residual` (tested).

### 13.6 Arm R3 (job files in `build/jobs/`, not queued)

| job | flags (against R1F, 1222200025) |
|---|---|
| `1223230001-robot_v9_walk_r3_labc` | R1F's line verbatim, `--out` renamed, plus `--policy-zero-init --policy-init-std 0.15`; `--seed 84` |
| `1223230005-robot_v9_walk_r3_labc_s1` | the same, `--seed 85` |
| `1223230009-robot_v9_walk_r3_labc_s2` | the same, `--seed 86` |
| `1223230013-robot_v9_walk_r3c_labc` | R3 seed 84 plus `--w-residual 1.0` |
| `…02–04, 06–08, 10–12, 14–16-distill_…` | three stock distills each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-init`, 300M steps** (as the R1F line; R1F itself ran 223M).
- **One variable, "start at the reference":** the initial policy only. The entropy stays at the recipe's
  0.005.
- **The R3C weight.** W = 1.0 against the recipe's per-step income of 5.6–5.9:
  - R1/R1F's trained residual has mean |a| 0.37–0.47 and per-joint means of ±0.3–0.55 (§12.4), so mean(a²)
    is about 0.15–0.25 (*estimated*, not measured). At W = 1.0 that costs 0.15–0.25 per step, 3–4 % of
    the income.
  - The mimic kernel already charges for that offset: 1.5 · (1 − exp(−Σ (0.15 a)² / 0.72)) ≈ 0.1 per step
    (*computed* at mean(a²) = 0.2, unit joint weights). The progress logs do not carry the mimic term, so its
    trained value is not known.
  - The exploration noise at S = 0.15 costs 1.0 × 0.022 per step (the smoke: 3.896 against 3.917).
  - A fall costs `fall_cost` 10 plus the lost income (5.6 per remaining step), so corrections that keep
    the robot up stay cheap. A steady posture offset of R1's kind (§12.4) is no longer free.
- **Hypothesis.** Starting at the reference, PPO's first batches are of a robot that walks until the world
  or a kick topples it, not one that falls by itself. The residual then learns corrections to the reference
  instead of rediscovering the free gait. It keeps the reference's open floor (0/8 on line, steps and push),
  its speed and its small onset lean (1.1° against R1F's 6.7°), and gains the room.
- **Gate** (students, CPU referee, 8 seeds, graded on `--servo-chain off` and `measured`; `measured`
  decides):
  - the b1r gate: stand_10s 8/8; `line_1m`, `walk_steps_L/R` and `push_gauntlet` falls ≤ 2/8;
    `lab_wander` upright ≥ 6/8; `lab_route` ≥ 6/8; in-range travel ≥ 0.85 m at 0.12 / 0.18 / 0.24 m/s;
  - **and** it beats the zero-action reference + feedback on the same chain (§11.3, §12.5): room passes
    > 14 of 24; in-range travel ≥ 0.90 / 1.09 / 1.09 m (`measured`), 1.00 / 1.26 / 1.26 m (off); no
    open-floor scenario above 2 falls.
  - Read against R1F on the same seed: 36 walking falls of 192 under `measured`, onset lean 6.7°. R3C is
    read against R3 seed 84.
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 16 files, `PREFLIGHT_CODE` = this worktree,
  `NO_NOTIFY=1`): the four teacher jobs PASS (env built, nq 24). The twelve distills FAIL only on
  "infra/night_distill.sh is not on origin/sim/walk-v9-init", as expected until the branch is pushed.
- **Trainer smoke** (each teacher line through make_parser / build_env_kw / BimoMJXEnv / BatchedEnv and
  `make_network_factory`, jax impl on CPU, the world on, 8 DR models, 60 steps driven by the initial policy
  sampled): observation 165, action 12, all finite. loc is 0.0 and the scale 0.150000 on every observation.
  The engagement averages 0.75 / 0.75. R3C's env carries `w_residual` 1.0 and pays 0.021 per step less
  (3.896 against 3.917): the noise's 1.0 × 0.15².

**Doubts.**
- **The kicks.** In the training env the zero-action reference itself falls 60 of 64 (13.3). R3 removes the
  falls the policy causes, not those the kicks and the world cause, so PPO's first batches still end in a
  fall. A kick curriculum (the kick range ramped up over the first tens of millions of steps) would be the
  next lever. It is a second variable and was not added.
- **The std's course is measured only at the start.** 13.4 covers the first 2048 Adam steps, on tiny
  minibatches. R1/R1F say where it settles with this entropy (0.12).
- **The reward may pull any start to the same gait** (§12.6 item 2, *against*). R3 tests exactly that.

## 14. R1F replicates, R2A, R2B (graded 2026-12-23 night)

(Section 13, the R3 trainer options, was written on `sim/walk-v9-init` in parallel with this section; the two branches are merged here.)

**Question.** Does R1F's seed-84 promise (12.5) hold on seeds 85 and 86 at 300M? Does half the residual
authority (R2A, `--walk-ref-residual 0.08`) keep the reference's lean and speed? Does a training command
range inside the reference's cap (R2B, `--cmd-v-range 0.05,0.15`) remove the command-driven onset lean?

**Answer.**
- **No student of any arm passes the gate.** b1r gate and "beats the reference + feedback" are 0 of 9 (R1F),
  0 of 3 (R2A) and 0 of 3 (R2B), under `off` and under `measured`.
- **R1F does not replicate.** Seeds 85 and 86 fall 51 and 54 times of 192 under `measured` (seed 84, at
  223M: 36). The arm of nine has 154 → 141 walking falls of 576 (`off` → `measured`). R1 had 154 → 168, the
  b1 recipe 130 → 119, V4 106 → 84, the zero-action reference 117 → 117, and the reference + feedback
  99 → 108. The travel gain of seed 84 is not there on 85 / 86: 0.71–0.80 m at 0.12 m/s under `measured`.
- **R2A is the best arm graded so far, but not for the hypothesis's reason.** Under `measured` all three
  students meet every card term (`lab_wander` upright 6/8 each), with 37 walking falls of 192 (12.3 per
  student, the reference + feedback's 12). They miss only the travel bar at 0.12 m/s: 0.69–0.74 m against
  0.85. Their lean (6.1° median) and their travel (0.71 / 0.97 / 0.94 m) are not the reference's
  (1.4°; 0.90 / 1.09 / 1.09). Against R1F on the same seed the falls are level (37 against 36).
- **R2B fails badly.** 140 → 139 walking falls of 192, lean 12.6–15.0°. It falls on every card that
  commands above 0.15 m/s, and also at its own top speed: 6–7 of 8 at a straight 0.15 m/s.
- **Recommendation (14.6).** Neither setting should go into R3 / R4 / R4K / R3C as scheduled.
  - Residual 0.08 has one seed of evidence, level with R1F on that seed; replicate R2A before adopting it.
  - The 0.15 training cap is refuted. A grading-time cap on what the policy *sees* (vx ≤ 0.15) helps R1F a
    little (141 → 129 falls). That is a code change for a later arm, not a flag.

### 14.1 What was graded

- **Runs** (copied from `robot-mjx/sim/runs`, all trained 300M, `--walk-ref analytic --walk-ref-feedback`,
  plant `bimo_biped_v6ar_meas_sole.xml`, kicks 0.06–0.6, each with three stock distils `_s128r24`, `d1`,
  `d2`):
  - `robot_v9_walk_r1f_labc_s1` (seed 85) and `_s2` (seed 86): residual 0.15, `cmd_v_range` 0.05–0.24;
  - `robot_v9_walk_r2a_labc` (seed 84): residual 0.08;
  - `robot_v9_walk_r2b_labc` (seed 84): residual 0.15, `cmd_v_range` 0.05–0.15.
  - The R1F arm of nine adds 12.5's seed-84 family (223M, graded then; its numbers are reused unchanged).
- **Referee and scripts as 12.1** (`/tmp/r1grade/`, this branch's code, unchanged since 28e9d275): the nine
  scenarios, 8 seeds, `--trace`, `--servo-chain off | measured`, the in-range probe, `doctable.py` /
  `r1table.py` / `fails.py` / `roomcat.py` / `teachers.py` / `probe_seeds.py`.
  - "Beats the reference" is graded against the reference + feedback (`REFSET=fb`): room passes > 14,
    travel ≥ 1.00 / 1.26 / 1.26 (`off`) or 0.90 / 1.09 / 1.09 m (`measured`), no open-floor card above 2.
    Every student also fails the open-loop terms of §10.
  - Zero-action check: R2B's config with the policy replaced by 0 reproduces §11.3's reference + feedback
    rows on both chains, card for card (11 / 12 walking falls; 1.00 / 1.26 / 1.26 and 0.90 / 1.09 / 1.09 m;
    lean 0.3 / 1.8 / 1.1°). The residual size and the command range do not touch the zero action.
  - New in `/tmp/r1grade/`: `psjob.sh` and `pssum.py` (probe_seeds at 0.12 / 0.15 / 0.30 / 0.40 m/s, `off`),
    `wallsurv.py` (`lab_wander` contact survival from the wrapper's contact log), `obsidx.py`, and
    `grade.py CMD_CAP=v`. That option clips the commanded vx the policy observes (obs 48 / 103 / 158, the
    three history frames, found by `obsidx.py`) to ≤ v. The env, the reference and the scorer still get the
    referee's command. Unset, `grade.py` is as before.
- **"mean abs a"** is in units of the run's own authority: 0.15 rad for R1F and R2B, 0.08 rad for R2A.

### 14.2 Per student (falls of 8; upright or passes of 8 in brackets)

Columns as 12.2. The seed-84 R1F rows are in 12.5. Every student stands 8/8 and falls 0 on `turn_180`.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r1f_labc_s1 d0 | off | 1 | 2 / 1 | 0 | 1 | 4 (4) | 1 (7) | 3 (5) | 13 | 16 | 46 % | 1.35 | 0.78 / 0.78 / 0.74 (1/2/1) | 9.6 / 6.6 / 9.6° | 0.39, 7 % | no: wander, travel | no: travel |
| r1f_labc_s1 d0 | measured | 1 | 2 / 1 | 0 | 1 | 5 (3) | 3 (5) | 4 (4) | 17 | 12 | 76 % | 1.27 | 0.78 / 0.94 / 0.93 (1/1/1) | 8.9 / 6.4 / 9.7° | 0.39, 7 % | no: wander, route, travel | no: room 12, travel |
| r1f_labc_s1 d1 | off | 2 | 2 / 1 | 0 | 2 | 5 (3) | 2 (6) | 5 (3) | 19 | 12 | 68 % | 1.35 | 0.77 / 0.75 / 0.74 (1/1/2) | 9.9 / 6.7 / 9.8° | 0.39, 7 % | no: wander, travel | no: room 12, travel |
| r1f_labc_s1 d1 | measured | 2 | 2 / 1 | 0 | 2 | 5 (3) | 1 (7) | 4 (4) | 17 | 14 | 82 % | 1.31 | 0.80 / 0.93 / 0.92 (1/1/1) | 8.6 / 6.5 / 9.7° | 0.39, 7 % | no: wander, travel | no: room 14, travel |
| r1f_labc_s1 d2 | off | 2 | 2 / 1 | 0 | 2 | 4 (4) | 1 (7) | 4 (4) | 16 | 15 | 69 % | 1.34 | 0.78 / 0.81 / 0.83 (1/1/1) | 10.0 / 7.0 / 10.0° | 0.38, 7 % | no: wander, travel | no: travel |
| r1f_labc_s1 d2 | measured | 2 | 2 / 1 | 0 | 2 | 5 (3) | 1 (7) | 4 (4) | 17 | 14 | 65 % | 1.33 | 0.78 / 0.93 / 0.92 (1/1/1) | 8.5 / 6.5 / 9.9° | 0.38, 7 % | no: wander, travel | no: room 14, travel |
| r1f_labc_s2 d0 | off | 1 | 1 / 1 | 0 | 1 | 6 (2) | 2 (6) | 6 (2) | 18 | 10 | 72 % | 1.14 | 0.73 / 0.58 / 0.67 (1/2/2) | 4.9 / 4.0 / 7.1° | 0.38, 3 % | no: wander, travel | no: room 10, travel |
| r1f_labc_s2 d0 | measured | 1 | 1 / 1 | 0 | 1 | 6 (2) | 3 (5) | 5 (3) | 18 | 10 | 78 % | 1.11 | 0.73 / 0.88 / 0.86 (1/1/1) | 5.0 / 4.1 / 7.1° | 0.38, 3 % | no: wander, route, travel | no: room 10, travel |
| r1f_labc_s2 d1 | off | 2 | 2 / 1 | 0 | 2 | 6 (2) | 4 (4) | 5 (3) | 22 | 9 | 73 % | 1.18 | 0.72 / 0.64 / 0.69 (1/5/2) | 4.6 / 3.9 / 7.3° | 0.39, 3 % | no: wander, route, travel | no: room 9, travel |
| r1f_labc_s2 d1 | measured | 2 | 1 / 1 | 0 | 1 | 6 (2) | 3 (5) | 4 (4) | 18 | 11 | 78 % | 1.07 | 0.71 / 0.80 / 0.83 (1/2/1) | 4.6 / 3.9 / 7.2° | 0.38, 3 % | no: wander, route, travel | no: room 11, travel |
| r1f_labc_s2 d2 | off | 2 | 2 / 1 | 0 | 2 | 6 (2) | 2 (5) | 5 (3) | 20 | 10 | 70 % | 1.15 | 0.75 / 0.61 / 0.58 (1/3/2) | 4.4 / 3.2 / 6.2° | 0.39, 3 % | no: wander, route, travel | no: room 10, travel |
| r1f_labc_s2 d2 | measured | 1 | 1 / 1 | 0 | 1 | 6 (2) | 3 (5) | 5 (3) | 18 | 10 | 78 % | 1.17 | 0.75 / 0.83 / 0.86 (1/1/1) | 4.2 / 3.2 / 6.2° | 0.38, 3 % | no: wander, route, travel | no: room 10, travel |
| r2a_labc d0 | off | 2 | 3 / 1 | 0 | 2 | 5 (3) | 1 (7) | 4 (4) | 18 | 14 | 39 % | 1.23 | 0.76 / 1.01 / 0.99 (1/1/1) | 6.3 / 4.8 / 7.3° | 0.49, 7 % | no: steps L, wander, travel | no: room 14, travel, open > 2 |
| r2a_labc d0 | measured | 2 | 1 / 1 | 0 | 2 | 2 (6) | 1 (7) | 4 (4) | 13 | 17 | 69 % | 1.08 | 0.74 / 0.96 / 0.92 (0/1/1) | 6.1 / 4.3 / 7.1° | 0.50, 7 % | no: travel | no: travel |
| r2a_labc d1 | off | 2 | 2 / 1 | 0 | 2 | 3 (5) | 1 (7) | 4 (4) | 15 | 16 | 53 % | 1.24 | 0.81 / 1.02 / 1.00 (1/1/1) | 6.3 / 5.4 / 8.1° | 0.49, 7 % | no: wander, travel | no: travel |
| r2a_labc d1 | measured | 2 | 2 / 1 | 0 | 2 | 2 (6) | 1 (7) | 4 (4) | 14 | 17 | 50 % | 1.08 | 0.69 / 0.98 / 0.95 (0/1/1) | 6.3 / 4.9 / 7.9° | 0.50, 7 % | no: travel | no: travel |
| r2a_labc d2 | off | 2 | 3 / 1 | 0 | 2 | 4 (4) | 1 (7) | 4 (4) | 17 | 15 | 59 % | 1.28 | 0.79 / 1.00 / 0.98 (1/1/1) | 5.5 / 4.9 / 7.4° | 0.49, 7 % | no: steps L, wander, travel | no: travel, open > 2 |
| **r2a_labc d2** | **measured** | 1 | 1 / 1 | 0 | 1 | 2 (6) | 1 (7) | 3 (5) | **10** | 18 | 50 % | 1.14 | 0.71 / 0.96 / 0.94 (0/1/1) | 5.4 / 4.3 / 7.0° | 0.50, 7 % | no: travel | no: travel |
| r2b_labc d0 | off | 7 | 8 / 6 | 0 | 7 | 6 (2) | 7 (1) | 8 (0) | 49 | 3 | 80 % | 1.55 | 0.71 / 0.49 / 0.45 (2/6/6) | 15.0 / 12.7 / 18.4° | 0.35, 2 % | no: line, steps L, steps R, push, wander, route, travel | no: room 3, travel, open > 2 |
| r2b_labc d0 | measured | 7 | 5 / 6 | 0 | 7 | 5 (3) | 6 (2) | 7 (1) | 43 | 6 | 79 % | 1.23 | 0.69 / 0.41 / 0.42 (0/5/6) | 12.6 / 12.1 / 14.9° | 0.35, 2 % | no: line, steps L, steps R, push, wander, route, travel | no: room 6, travel, open > 2 |
| r2b_labc d1 | off | 7 | 8 / 6 | 0 | 7 | 4 (4) | 7 (1) | 5 (3) | 44 | 8 | 93 % | 1.29 | 0.74 / 0.40 / 0.34 (2/6/6) | 12.8 / 11.6 / 16.8° | 0.35, 3 % | no: line, steps L, steps R, push, wander, route, travel | no: room 8, travel, open > 2 |
| r2b_labc d1 | measured | 8 | 7 / 6 | 0 | 8 | 6 (2) | 7 (1) | 5 (2) | 47 | 5 | 89 % | 1.30 | 0.79 / 0.46 / 0.41 (1/6/6) | 11.4 / 10.8 / 15.7° | 0.35, 2 % | no: line, steps L, steps R, push, wander, route, travel | no: room 5, travel, open > 2 |
| r2b_labc d2 | off | 8 | 7 / 7 | 0 | 8 | 4 (4) | 7 (1) | 6 (2) | 47 | 7 | 96 % | 1.31 | 0.74 / 0.28 / 0.39 (2/7/7) | 15.8 / 13.8 / 18.8° | 0.34, 2 % | no: line, steps L, steps R, push, wander, route, travel | no: room 7, travel, open > 2 |
| r2b_labc d2 | measured | 8 | 6 / 7 | 0 | 8 | 7 (1) | 7 (1) | 6 (1) | 49 | 3 | 90 % | 1.29 | 0.76 / 0.42 / 0.39 (1/6/6) | 13.1 / 11.8 / 15.5° | 0.34, 2 % | no: line, steps L, steps R, push, wander, route, travel | no: room 3, travel, open > 2 |

**Per arm and chain**, with the comparison arms (walking falls of 64 per student; "card terms" = the b1r gate
without the travel bar):

| arm (students) | chain | walking falls | per student | b1r gate | card terms | beats ref + fb | lean 507/607/707, median | in range, mean m | room passes | line / steps L / steps R / push / wander / route / cables falls | mean abs a (rad), share ≥ 0.8 | forward share |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R1F (9)** | off | **154** of 576 | 17.1 | **0** | 0 | 0 | 6.7° | 0.80 / 0.75 / 0.79 | 117 of 216 | 15 / 17 / 10 / 14 / 44 / 17 / 37 | 0.38 (0.057), 4 % | 60 % |
| **R1F (9)** | measured | **141** | 15.7 | **0** | 0 | 0 | 6.5° | 0.81 / 0.95 / 0.91 | 121 | 12 / 14 / 9 / 11 / 44 / 17 / 34 | 0.38 (0.057), 4 % | 73 % |
| R1F seed 84 (3, 223M; 12.5) | off / measured | 46 / 36 of 192 | 15.3 / 12.0 | 0 / 0 | 0 / 0 | 0 / 0 | 6.7 / 6.9° | 0.89 / 0.85 / 0.94; 0.92 / 1.07 / 0.96 | 45 / 50 of 72 | | 0.37, 3 % | |
| R1F seeds 85 + 86 (6, 300M) | off / measured | 108 / 105 of 384 | 18.0 / 17.5 | 0 / 0 | 0 / 0 | 0 / 0 | 6.8 / 6.5° | 0.76 / 0.69 / 0.71; 0.76 / 0.89 / 0.89 | 72 / 71 of 144 | | 0.39, 5 % | |
| **R2A (3)** | off | **50** of 192 | 16.7 | **0** | 0 | 0 | 6.3° | 0.79 / 1.01 / 0.99 | 45 of 72 | 6 / 8 / 3 / 6 / 12 / 3 / 12 | 0.49 (0.039), 7 % | 50 % |
| **R2A (3)** | measured | **37** | **12.3** | **0** | **3** | 0 | 6.1° | 0.71 / 0.97 / 0.94 | 52 | 5 / 4 / 3 / 5 / 6 / 3 / 11 | 0.50 (0.040), 7 % | 57 % |
| **R2B (3)** | off | **140** of 192 | 46.7 | **0** | 0 | 0 | 15.0° | 0.73 / 0.39 / 0.39 | 18 of 72 | 22 / 23 / 19 / 22 / 14 / 21 / 19 | 0.35 (0.052), 2 % | 89 % |
| **R2B (3)** | measured | **139** | 46.3 | **0** | 0 | 0 | 12.6° | 0.75 / 0.43 / 0.41 | 14 | 23 / 18 / 19 / 23 / 18 / 20 / 18 | 0.35 (0.052), 2 % | 86 % |
| R1 (9; 12.2) | off → measured | 154 → 168 | 17.1 → 18.7 | 0 → 0 | 1 → 0 | 0 → 0 | 8.0 → 7.3° | 0.75 / 0.83 / 0.79 → 0.74 / 0.83 / 0.80 | 133 → 116 | | 0.42 (0.063) | 85 % |
| b1 recipe (9; §11.4) | off → measured | 130 → 119 | 14.4 → 13.2 | 2 → 0 | | | 9.55° (off) | | | | | 84 % |
| V4 (9; §11.4) | off → measured | 106 → 84 | 11.8 → 9.3 | 0 → 0 | 2 (off) | | 9.2° (off) | | | | | 69 % |
| reference, zero action (× 9) | off → measured | 117 → 117 | 13 → 13 | – | | – | 1.1 / 1.4° | 0.94 / 1.14 / 1.14; 0.93 / 1.16 / 1.16 | 12 per subject | 0 / 0 / 0 / 0 / 5 / 1 / 6 (off) | 0 | |
| reference + feedback, zero action (× 9) | off → measured | 99 → 108 | 11 → 12 | – | | – | 1.1 / 1.4° | 1.00 / 1.26 / 1.26; 0.90 / 1.09 / 1.09 | 14 per subject | 0 / 0 / 0 / 0 / 4 / 0 / 6 (off) | 0 | |

**Gate counts** (b1r gate; beats the reference + feedback; both), `off` → `measured`:
- R1F: 0 → 0 of 9; 0 → 0; 0 → 0. No student meets the card terms on either chain.
- R2A: 0 → 0 of 3; 0 → 0; 0 → 0. Card terms 0 → **3 of 3**; the only miss under `measured` is travel.
- R2B: 0 → 0 of 3; 0 → 0; 0 → 0. Every card term but stand and turn fails.
- For comparison: R1 0 → 0 of 9 (154 → 168 falls), the b1 recipe 2 → 0 (130 → 119), V4 0 → 0 (106 → 84).

**Teachers** (as 12.2):

| teacher | eval episode length, last (range over evals 2–12), steps | reward per step | walking falls off / measured | wander up / route pass (off) | room passes off / measured | in range m, off | in range m, measured | lean 507/607/707 (off) |
|---|---|---|---|---|---|---|---|---|
| r1f_labc (12.5) | 313.3 (168–325), 223M | 5.54 | 16 / 13 | 5 / 7 | 18 / 15 | 0.87 / 0.90 / 0.92 | 0.91 / 1.05 / 0.96 | 6.5 / 4.8 / 9.5° |
| r1f_labc_s1 | 311.6 (212–327), 303M | 5.44 | 17 / 19 | 3 / 7 | 15 / 12 | 0.75 / 0.79 / 0.82 | 0.77 / 0.93 / 0.90 | 10.1 / 7.6 / 11.0° |
| r1f_labc_s2 | 309.9 (182–328), 303M | 5.52 | 17 / 15 | 2 / 5 | 11 / 13 | 0.71 / 0.70 / 0.72 | 0.71 / 0.85 / 0.85 | 5.2 / 5.0 / 8.1° |
| r2a_labc | 329.6 (241–343), 303M | 5.41 | 18 / 13 | 3 / 7 | 13 / 17 | 0.76 / 1.00 / 0.97 | 0.74 / 1.02 / 0.93 | 5.7 / 4.7 / 7.5° |
| r2b_labc | 318.4 (182–325), 303M | 5.61 | 46 / 48 | 4 / 1 | 7 / 5 | 0.80 / 0.41 / 0.35 | 0.72 / 0.53 / 0.47 | 14.8 / 14.4 / 19.2° |

- The teachers grade like their students, R2B's included: R2B's failure is the recipe, not the distil.
- R2A's training eval has the longest episodes of any R arm (329.6, low end 241). On the referee that shows
  only as fewer falls under `measured`.

### 14.3 The three hypotheses

- **R1F replicates** ("reference feedback on is the better arm", 12.6 item 1): **partly.** Over nine
  students it falls less than R1 under `measured` (141 against 168, −16 %) and walks further in range
  (0.81 / 0.95 / 0.91 against 0.74 / 0.83 / 0.80 m). Seed 84's result does not replicate:
  - seeds 85 and 86 fall 51 and 54 times of 192 under `measured`, seed 84 36;
  - they miss the travel bar (0.71–0.80 m at 0.12 m/s; seed 84 0.91–0.93);
  - the lean is that of R1: seed 85 leans 8.5–10.0° on 507 and 707, seed 86 4.2–5.0 / 6.2–7.3°.
  The arm is still above the b1 recipe (119) and the zero-action reference + feedback (108).
- **R2A** ("half the authority keeps the reference's lean and speed"): **no.**
  - Lean 6.1° median under `measured` (5.4–6.3° on 507, 7.0–7.9° on 707), against R1F's 6.5° and the
    reference + feedback's 1.4°.
  - Travel 0.71 / 0.97 / 0.94 m under `measured`, below the reference + feedback's 0.90 / 1.09 / 1.09 at
    every speed, and below R1F seed 84 at 0.12 m/s (0.92).
  - The policy uses more of the smaller authority: mean |a| 0.50 of 0.08 rad = 0.040 rad, against R1F's
    0.057 rad. That is 30 % less residual, not 47 %. 7 % of samples are at ≥ 0.8, none at ≥ 0.95
    (largest 0.949).
  - What it did buy: under `measured` it has the fewest falls of any R arm (37; 12.3 per student) and
    `lab_wander` upright 6/8 in all three students, so all card terms are met. On the same seed R1F fell 36
    and stood 4–5/8 in wander. So the falls gain is the seed's. The wander gain is the arm's, but only under
    `measured` (wander falls 6 against 11; under `off` 12 against 13; 14.4).
- **R2B** ("commands inside the reference's cap remove the command-driven lean"): **no, the opposite.**
  The lean doubles (12.6–15.0° median) and the falls triple (139 of 192).
  - *Where the referee commands above 0.15 m/s* (`line_1m` and `push` at 0.40, `walk_steps` 0.30, the
    steered `lab_route` / `lab_cables` at `LAB_V` 0.18, `lab_wander` draws 0.05–0.24, the probe's 0.18 /
    0.24):
    - `line_1m` / `push` fall 22–23 of 24, forward, median 2.2–2.5 s, at the walk onset;
    - `walk_steps` falls 18–23 of 24 per side; `lab_route` 20–21 of 24; `lab_cables` 18–19;
    - in the probe at 0.18 / 0.24 m/s it falls 5–7 of 8 and walks 0.28–0.49 m.
    The policy never saw these commands. It leans further the higher the command: probe_seeds tilt on 507 /
    707 of 5.4–5.8 / 7.2–7.4° at 0.12, 7.0–7.3 / 8.4–8.6° at 0.15, 11.1–12.6 / 13.6–14.5° at 0.30, 12.8–15.8 /
    16.8–18.8° at 0.40.
  - *Inside its range* it is not good either. At 0.12 m/s it falls 2 of 8 in probe_seeds (seeds 207, 707;
    R1F and R2A fall 1, on 707) and 0–2 of 8 in the graded probe, walking 0.69–0.79 m. At 0.15 m/s, its own
    top, it falls 6–7 of 8.
  - *Computed:* with `cmd_volume 1.0` the forward command is `u_r · cos θ · 0.15`. Only 2.8 % of R2B's walk
    draws ask for ≥ 0.12 m/s and 1.0 % for ≥ 0.135 m/s. With R1F's 0.24 axis, 12.4 % ask for ≥ 0.12 and
    7.7 % for ≥ 0.15. So R2B rarely trained near its own top speed, and never above it.
  - *Capping what it sees does not rescue it* (14.5): with the observed vx clipped to 0.15, the lean halves
    (to 6.0–7.2°) but it still falls 126 / 127 times of 192.

### 14.4 Where the misses are

**By draw** (`fails.py`, `measured`):
- **Seed 707 falls in every student of every arm** on `line_1m`, `walk_steps_L/R`, `push`, `lab_route` and
  `lab_cables` (15 of 15), and on `lab_wander` in 14 of 15 (one R1F seed-84 student stays up). The reference
  + feedback does not fall on it in the probe at any speed (0.3 / 1.1° tilt on 507 / 707).
  - In the 0.12 m/s probe, R1F seeds 85 / 86 fall on it at 3.3–3.6 s (forward, at the onset). R2A falls
    later, at 5.5–6.8 s, and after 4 s in the room. R1F seed 84 falls at 7.8–9.2 s. At 0.15 m/s and above,
    R1F and R2A fall on it at 3.1–3.8 s and R2B at 1.9–3.5 s.
- **Seed 507:** R1F seeds 85 / 86 on `walk_steps_L` (3), `line_1m` / `push` (2 / 2), `lab_cables` (6) and
  `lab_route` (3). R2A on `line_1m` / `push` (2 / 2) and `lab_cables` (2).
- R1F seeds 85 / 86 also fall on 207 (`lab_wander` 6, `lab_route` 4) and 407 (`lab_wander` 6, `lab_cables`
  5).

**The room** (`roomcat.py`, `wallsurv.py`; `measured`, `off` in brackets):

| | R1F seed 84 (3) | R1F seeds 85 + 86 (6) | R2A (3) | R2B (3) |
|---|---|---|---|---|
| `lab_wander` falls | 11 (13) of 24 | 33 (31) of 48 | **6** (12) of 24 | 18 (14) of 24 |
| – within 1.5 s of a wall / furniture contact | 9 (13), backward | 18 (19), 16 backward | 3 (10), seed 207, backward | 8 (7) |
| – no recent contact, or early | 2 (0), seed 707 | 15 (12), forward: 407, 607, 707 | 3 (2), seed 707, forward | 10 (7), forward |
| wander episodes touching the world: survived / touched | 9 / 18 (6 / 19) | 15 / 33 (17 / 36) | **12 / 15** (11 / 21) | 3 / 11 (10 / 19) |
| untouched wander episodes that fall | 2 of 6 | 15 of 15 | 3 of 9 | 10 of 13 |
| mean wander path, m | 3.21 | 2.37 | 3.17 | 2.13 |
| `lab_cables` falls after touching the cable | 5 (6) | 20 (22), 17 forward | 9 (10), 5 forward | 8 (6) |
| `lab_route` falls | 3 (5): 707 early | 14 (12): 707 early 6, then 207 / 507 / 607 later, forward | 3 (3): 707, after 4 s | 20 (21), forward |

- **R2A survives the wall.** It touches a wall or furniture in 15 of 24 wander episodes under `measured` and
  survives 12, while walking as far as R1F seed 84 (3.2 m in 30 s). b1 d0 survived 5 of 6 (12.5); R1F seed
  84 survives 9 of 18.
- **R1F seeds 85 / 86 fall on the open floor of the room.** Every wander episode that does not touch the
  world falls (15 of 15), forward: seeds 407, 607, 707. That is the onset-lean fall of 12.3, not the wall.
- **Cables** are the main room miss left for R1F and R2A. The fall comes after touching the 7 mm cable,
  mostly forward: the trip of 12.3.

**The best student and a full pass.** R2A d2 under `measured`: 10 walking falls of 64 (line 1, steps 1 / 1,
push 1, wander 2, route 1, cables 3), room passes 18 of 24, every card term met.
- What it misses:
  - the b1r travel bar at 0.12 m/s: 0.71 m against 0.85 (−0.14 m);
  - the reference + feedback's travel at every speed: 0.71 / 0.96 / 0.94 against 0.90 / 1.09 / 1.09.
- Under `off` it also misses `walk_steps_L` (3 falls) and `lab_wander` (upright 4/8). So the card pass is
  not robust across chains.
- Its lean is 5.4 / 4.3 / 7.0°, and it falls on seed 707 everywhere.
- A full pass (b1r and the reference + feedback) needs +0.19 m of travel at 0.12 m/s, +0.13 at 0.18 and
  +0.15 at 0.24, and the `off` card terms back. The travel is there one step up: in the `off` probe_seeds,
  R2A walks 1.04–1.16 m at 0.15 m/s but 0.55–0.98 m at 0.12, with seeds 207 / 307 at 0.55–0.81. It also
  needs the 707 onset fall gone.

### 14.5 Counterfactual: the policy sees the command capped at 0.15 (`grade.py CMD_CAP=0.15`)

The policy observes min(vx, 0.15); the env, the reference and the scorer keep the referee's command. Graded
on `measured` (R2B also on `off`). No retraining.

| | chain | walking falls (as graded) | lean median (as graded) | room passes (as graded) | in range, mean m (as graded) | gate |
|---|---|---|---|---|---|---|
| R1F (9) | measured | **129** of 576 (141) | 5.6° (6.5) | 129 of 216 (121) | 0.81 / 0.94 / 0.94 (0.81 / 0.95 / 0.91) | 0 of 9 |
| – seed 84 (3) | measured | 35 (36) | 3.9–4.1 / 2.5–2.7 / 5.7–6.1° on 507 / 607 / 707 (6.2–6.9 / 4.5–4.7 / 8.4–9.0) | 50 (50) | 0.91–0.93 / 1.02–1.04 / 1.02–1.04 | 0 of 3 |
| – seeds 85 + 86 (6) | measured | 94 (105) | 5.6–6.1 / 4.2–4.8 / 7.3–7.8° (4.2–8.9 / 3.2–6.5 / 6.2–9.9) | 79 (71) | 0.71–0.80 / 0.82–0.94 / 0.82–0.94 | 0 of 6 |
| R2B (3) | off | 126 of 192 (140) | 7.2° (15.0) | 20 (18) | 0.73 / 0.47 / 0.47 | 0 of 3 |
| R2B (3) | measured | 127 (139) | 6.0° (12.6) | 14 (14) | 0.75 / 0.48 / 0.48 | 0 of 3 |

- For R1F, which trained up to 0.24 m/s, the observed cap is inside its range. It takes 12 falls off
  (−9 %): 9 in the room (wander 44 → 40, route 17 → 13, cables 34 → 33) and 3 on the open floor (line /
  steps / push 46 → 43). It also takes about a degree of lean off. 707 still falls everywhere. It does not
  move a student into the gate.
- For R2B it halves the lean but leaves the falls: R2B falls at 0.15 m/s too (14.3).

### 14.6 Recommendation (for R3 / R4 / R4K / R3C, scheduled on `sim/walk-v9-init`)

1. **Do not add the 0.15 command cap (`--cmd-v-range 0.05,0.15`) to any of them.**
   - R2B: 139 walking falls of 192 under `measured` (R1F seed 84: 36), lean 12.6°, room passes 14 of 72.
   - It falls 6–7 of 8 at 0.15 m/s, inside its own range. The volume draw leaves 2.8 % of walk draws at
     ≥ 0.12 m/s, so the top of the range is barely trained.
   - The referee commands 0.18–0.40 m/s on five of the nine cards. A policy trained to 0.15 is off its
     distribution on all of them.
   - What the evidence does support is the observation-side cap: the policy sees the reference's saturated
     command (R1F: 141 → 129 falls without retraining).
     - Trained in, it would mean saturating the command at 0.15 after the draw, keeping the 0.05–0.24
       draw, so that the cap is well trained. That needs a code change (no flag does it).
     - It is a later arm, not a change to today's runs.
2. **Do not switch R3 / R4 to residual 0.08 today; replicate R2A first.**
   - *For 0.08:*
     - the only arm whose students meet every card term under `measured` (3 of 3);
     - the fewest falls (12.3 per student);
     - wall survival in `lab_wander` 12 of 15;
     - the longest training-eval episodes.
   - *Against:*
     - one seed, and it is seed 84, the seed that made R1F look good and did not replicate (36 against
       51 / 54);
     - against R1F on seed 84 the falls are level (37 / 36) and the travel at 0.12 m/s is worse (0.71
       against 0.92 m);
     - the lean, the hypothesis, is unchanged (6.1 against 6.9°).
   - *Interaction with R3:* R3's `--policy-init-std 0.15` is in action units. At residual 0.08 it is
     0.012 rad of start noise, against 0.0225 rad at 0.15. R3 already tests the start, and changing the
     authority too would confound the two.
   - *If a GPU slot is free:* R2A on seeds 85 / 86 (the R1F replicate test), or one R3 run at 0.08 on seed
     84 next to R3 seed 84. Adopt 0.08 only if seeds 85 / 86 keep wander ≥ 6/8 under `measured`.
3. **Keep R3 / R4 / R4K / R3C as scheduled** (residual 0.15, `cmd_v_range` 0.05–0.24, feedback on). The
   failure they target is the one this section confirms in every arm: the onset lean and the seed-707 fall.
   - 707 falls in 15 of 15 students here.
   - The lean is 4–10° against the reference's ~1°.
   - The kicks (60 of 64 zero-action falls in the training env) are a credible cause of a policy that
     learns to lean.
   Neither setting graded here touched it.

**Evidence missing:**
- R2A on a second and third seed;
- why R2A is slow at 0.12 m/s but not at 0.15 (seeds 207 / 307 walk 0.55–0.81 m);
- whether the observation-side cap trained in removes the 507 / 707 onset falls;
- the referee's eight seeds again put the open-floor falls on one draw (707). A 64-draw probe would separate
  the arms with less noise.

## 15. Analytic controller v2 (2026-12-23; `--walk-ref analytic2`)

**Question.** v1 + feedback at a zero action is the best walker measured (§11–§14), and its gate misses are
specific: `lab_wander` 4/8 (walks into walls, pushes 1–4 s, falls backward), cables (swing clearance 10–15 mm),
1/8 open-floor falls with feedback under `measured`, top speed 0.15 m/s, turn and sidestep tracking 20–70 %,
backward falls 6–7/64. Can a version 2 of the closed-form controller, with only the signals the policy has
(IMU up vector and gyro, observed joints, previous actions, command, gait clock), pass the b1r gate under
`--servo-chain measured` and `off`?

**Answer: no.** v2 as committed passes the same gate terms as v1 and misses the same one: `lab_wander`.
Each work item was measured and the reason it stops is below:
- **A (walls).** No reaction built from these signals fixes it.
  - With a perfect contact detector, which the robot does not have, a halt plus back-off would pass:
    wander falls 10–13/64.
  - From the IMU, the wall shows up 0.3–1.3 s late, and under `measured` a lean that size also happens on the
    open floor.
  - The best IMU halt took wander from 33 to 18–28 falls of 64. It also added cable falls (+6 to +7 of 32)
    and cost in-range travel under `measured` (0.88 → 0.84 m at 0.12 m/s).
  - It is in the code and off by default.
- **B (feedback).**
  - **Open floor.** On 32 seeds the feedback already falls less than the open loop on every open-floor card
    (the 1/8-vs-0/8 of the 8 seeds was the sample). On the 64-draw grids it is at or under the open loop on
    `measured` and `factory`. On `train-slow` it is 4 falls over the open loop.
  - **Kicks.** No foot-placement or catch-step variant helped. They made the training env's kick falls
    worse (54 → 61 of 64).
- **C (clearance and speed).** Not reachable within the knee's speed: ≥ 20 mm of real clearance needs about a
  30 mm lift, and that caps the walk at about 0.10 m/s. 0.20–0.24 m/s is past the knee and the ankle at any
  lift.
- **D (tracking).** Sidestep travel rose from 20–40 % to 55–63 % (`k_vy` 1.3), capped by `vy_max`, i.e. the
  knee. Turn and backward gains bought travel only with more falls and are left at 1.

v1 is untouched and bit-identical (§15.8).

### 15.1 What was built

- **`sim/walk_ref_analytic.py` version 2.**
  - **Name and file.** `resolve_walk_ref("analytic2")` = `sim/walk_ref_v6ar_v2.npz`. The K carries `v2 = 1`
    plus `V2_PARAMS`. `record --v2` writes it, and `--v2` works on every subcommand (`grid`, `audit`, `film`,
    `limits`).
  - **Step function.** `wref_step` dispatches on `K["v2"]` to `wref_step2`: one numpy / jax.numpy function
    shared by `walker_env` and `env_mjx`, as v1.
  - **State.** `wref_n(K)` = 14 + 7 = 21 floats for v2.
  - **Envs.** Both size the state from `wref_n` (`walker_env` `_wref`, `env_mjx` `_wref0`).
  - **v1 left alone.** v1's K has no `v2` key and runs v1's code.
  - **Pieces:**
    - `halt_step`: the halt;
    - `fb_step2`: v1's feedback plus a dead-banded catch step, off;
    - tracking gains on the walked command;
    - the halt's brace: a lift scale, applied in `ref_feet` only when the feedback outputs carry it, so v1's
      outputs never do.
- **Plumbing.**
  - `train_mjx --walk-ref analytic2`, the preflight (the npz check knows the name),
    `eval_precision --walk-ref-replay analytic2`, `walk_speed_probe --walk-ref-replay analytic2`.
  - Default-off everywhere: nothing changes unless a job names `analytic2`.
- **Tests:**
  - `tests/test_walk_ref_analytic.py`: 7 v2 tests:
    - state size and dispatch;
    - the committed default never halts;
    - numpy == jax over random states, feedback off and on;
    - the committed npz is current;
    - the halt's state machine: trigger, arming, hold and retry, release on a command change, never on a
      backward command;
    - back-off and brace targets, and h = 0 equals v1;
    - a short walk on the referee env.
  - `tests/test_walk_ref_env.py`: 5 v2 tests:
    - the 21-float state in both envs;
    - trainer, preflight and referee resolve the name;
    - zero action == the rollout, open loop and with feedback;
    - R30v2 in a subprocess.
  - **The suite.** Every test file that imports the envs or eval_precision (82 files) plus
    test_walk_ref_analytic, `-n 8 -p no:cacheprovider`: 799 passed, 11 skipped, 2 failed. Both failures
    were bugs in the new tests: one assumed the halt on, one read the MJX state via `.info`. Fixed and
    re-run (the two walk-ref files): 34 passed.
  - `parity_test.py --walk-ref2` (R30v2: a numpy vs jax tick, b airborne residual walk, c state and targets
    step for step, d liveness): PASS, worst 5e-12 tick, 9.6e-12 qpos, 9e-17 state.

### 15.2 A: the wall reaction (`lab_wander`)

**Diagnosis (v1 + feedback, 64 wander seeds, traces of world contacts and the CoM).**
- **Falls.** 33/64 fall on both chains (open loop 39–40):
  - 32 fall within 1.5 s of a contact;
  - 25 survive a contact;
  - 6 are never touched;
  - 1 falls with no contact: seed 707, at the walk onset, the draw every RL student also loses.
- **What hits first.** The folded forearm, 0.39–0.42 m up, is the most forward part. A wall pushes it back
  with 10–14 N for 0.1–0.3 s.
- **The fall, in the traces:**
  - the gyro pitch rate goes from +9 to −26 deg/s within 40 ms;
  - the planned swing foot lands in front;
  - the CoM goes behind both heels (past the 61 mm pad edge);
  - the robot falls backward within about 1 s.
  - A sustained push over 1–2 s ends the same way.
- **Low contacts survive.** Foot and thigh contacts (low obstacles) are mostly survived.

**What would work: an oracle.** The halt below, triggered by the TRUE contact (diagnosis only; the robot has
no contact sensor), wander falls of 64:

| trigger | off | measured |
|---|---|---|
| none (v1 + feedback) | 33 | 33 |
| true contact, step in place 2 s | 22 | – |
| true contact, step in place + back off 0.05 m/s, 2 s | 10–11 | 10–13 |
| the same, 0.2 s after the contact | 21 | 11 |
| the same, 0.4 s after (+ brace: lift × 0.3) | 24 (15) | 19 (13) |
| the same, 0.7 s after | 25 | 22 |

- **Speed matters.** The reaction buys the gate only if it comes within about 0.2 s of the contact, and
  backing off is what works. Stepping in place alone halves the gain.
- **A catch step makes it worse,** even triggered by the oracle (29–41/64): the swing foot placed further
  back, 40–80 mm.

**Detecting the wall from the robot's signals (offline, 512 open-floor and 128 wander episodes, both chains;
121–167 contact events).**
- **Tilt and capture tilt.** v1's capture tilt (tilt from the stand baseline + Tc × rate) is noisy while
  walking:
  - std 2.4° on `off`, 3.4–3.6° on `measured`;
  - its 0.1 s low-pass dips to −4.5° (median) and −12.9° (worst) on the open floor under `measured`.
  - The wall's dip is the same size.
- **Other detectors.** A one-step moving average, low-passes with and without the gyro, a 4 s walking
  baseline, an adaptive phase-synchronous model of the pitch (LMS, 2 harmonics) and the hip-pitch tracking
  error (the stance load) were tried, alone and summed:
  - best realistic: 22 of 512 open-floor episodes triggered with 109 of 167 contacts missed (median delay
    0.6 s); or few misses and nearly every open episode triggered.
  - Even an ideal phase-detrended pitch (the per-episode mean gait removed, which a firmware cannot know)
    gives 40/512 open triggers for 49 % of the contacts caught within 1 s.
  - The hip error adds no separation.
- **The physical reason.** The wall's 10–14 N for 0.1–0.3 s moves the torso about as much as the gait's own
  pitch excursions under the measured servo lag. Half the contacts that matter are caught only once the
  body is already leaning back, 0.3–1.3 s late.

**The IMU halt, closed loop** (tested setting: pitch from the stand baseline, low-passed 0.3 s, below −3.0°,
walking forward, armed after 3 s of stepping; then back off at 0.05 m/s with the lift × 0.3 for 1 s, retried
while the lean lasts, released by a command change):

| v2 variant (64 wander / 32 others) | wander falls off / meas | cables falls off / meas | route falls off / meas | probe 0.12 m meas (32) |
|---|---|---|---|---|
| v1 + feedback | 33 / 33 | 17 / 11 | 5 / 9 | 0.88 |
| halt, tested setting | 28 / 28 | 23 / 18 | 6 / 8 | 0.84 |
| halt, no brace | 27 / 27 | 23 / 22 | 5 / 10 | 0.84 (16 seeds) |
| halt, no brace, no back-off | 33 / – | 20 / – | 5 / – | 0.92 off |
| halt, hold 3 s, arm 4 s, −2.5° | 24 / 18 | – | – | 0.79 |
| halt, gyro in the detector (capture tilt) | 26 / 21 | – | – | 0.40 (16 seeds) |
| + forward trunk shift with speed (0.1 m per m/s), 16 seeds open floor: line_1m 2 falls on both chains | 24 / 21 | – | – | 0.95 (16 seeds) |
| catch step instead (always on, dead band 0.05 rad, k 1.5, ≤ 80 mm) | 52 / – | – | – | – |

- **False triggers on the open floor** (episodes with any halt, tested setting, 32 seeds):
  - `off`: 0 on line_1m, walk_steps L/R, push_gauntlet, turn_180 and the probes;
  - `measured`: line_1m 6, push_gauntlet 6, probe 0.12 / 0.18 / 0.24 7 / 6 / 6, walk_steps 0, turn_180 0.
  - Without the 3 s arming they also fire at the walk onset under `measured` (2–3 s after the start: the
    onset lean).
  - In the room: wander 41–45 of 64 episodes, cables 21–25 of 32, route 2–9 of 32.
- **Why it is off.**
  - It moves falls from the walls to the cables: room falls summed (wander + route + cables) go 55 → 57
    `off` and 53 → 54 `measured`.
  - It costs travel under `measured`.
  - On the referee's 8 seeds it gives `measured` wander 5/8 and route 5/8, against v1's 4/8 and 7/8.
  - The back-off steps backward over cables and the halt triggers on cable trips. That is the cable cost.
- **Kept but off.** It stays in the code (`hb_on = −1` rad = never). `hb_on −0.052` turns it on.

**Best achievable with these signals: wander about 28/64 falls (56 % upright; the gate needs 75 %), at a
cost in cables.** What would fix it is a contact sense the robot does not have, e.g. forearm bump
switches, foot load cells, or a forward range sensor. Steering, i.e. not walking into walls, is the residual
policy's or the planner's job.

### 15.3 B: the feedback, open floor and kicks

**The referee's open-floor cards on 32 seeds (falls of 32; zero action, feedback 0.25 vs open loop):**

| card | open loop off | feedback off | open loop measured | feedback measured |
|---|---|---|---|---|
| line_1m | 6 | 2 | 6 | 4 |
| walk_steps_L | 4 | 2 | 6 | 3 |
| walk_steps_R | 5 | 2 | 5 | 2 |
| push_gauntlet | 6 | 2 | 6 | 4 |

The criterion (falls with feedback ≤ open loop) is met on every card. The 8-seed 1/8 against 0/8 was the
sample.

**The 64-draw grids** (seeds 3000–3063, the `grid` scenarios; falls summed over fwd 0.12/0.18/0.24,
start-stop, back 0.08, turn L/R):

| chain | open loop | feedback 0.15 | feedback 0.20 | feedback 0.25 (v1, kept) |
|---|---|---|---|---|
| `measured` | 30 | 13 | 11 | 13 |
| `factory` | 22 | 16 | 17 | 22 |
| `train-slow` | 21 | 21 | 25 | 25 |

- **Gain 0.25 is kept.** `train-slow` is 4 over the open loop, in fwd 0.18/0.24: 7 against 5.
- **Gain 0.15** is at or under the open loop on all three chains (per scenario within ±2 of 64). It costs
  `measured` forward: fwd 0.12 ok 55 against 60 of 64, and turn L 179° against 186°.
- **The MJX training env** at action 0 does not move with the gain either: 19/64 open floor and 54/64 kicked,
  for both 0.15 and 0.25.
- So the retune is noise-level on the referee and nil in training. v2 keeps v1's 0.25.

**Kicks, in the training env** (`env_mjx`, jax on CPU, the R5 flag line through `build_env_kw`, 64 per-env DR
draws, action 0, 0.12 m/s for 10 s; falls of 64, median fall time):

| reference | open floor | kicks 0.03–0.3 m/s | kicks 0.06–0.6 m/s |
|---|---|---|---|
| v1 + feedback (= v2) | 19, 2.9 s | 34, 3.4 s | 54, 2.8 s |
| + catch step (k 1.0, dead band 0.05 rad, ≤ 60 mm) | – | 50 | 61 |
| + catch step (k 0.5 both axes, dead band 0.03, ≤ 40 mm sagittal) | – | – | 61 |
| feedback gains 0.4 | – | – | 55 |
| feedback clip 0.25 rad | – | – | 54 |
| feedback gains 0.15 | 19 | – | 54 |

- **Capture-point placement and the discrete catch step make kicks worse.** That confirms §5 with the
  measured chain and lower gains.
- **The physics.**
  - A kick of v m/s moves the capture point v × Tc = v × 0.18 s, i.e. 54 mm at 0.3 m/s and 109 mm at
    0.6 m/s.
  - The pad's 61 mm half-length holds the first only at the edge. The second needs a step of 0.1 m placed
    within about 0.2 s.
  - The servo chain's dead time plus lag (0.1 s or more) and the knee's speed budget leave neither, so a
    late, shorter step lands the CoM further out.
  - What the open loop survives is what the ankle strategy holds. The record's 60 of 64 with kicks and the
    world (§13) is mostly this.

### 15.4 C: clearance and speed (trade table)

Largest forward command whose steady cycle keeps every joint under the budget, the stance ankle ≤ 38°, the
knee bent ≥ 15° and the swing toe tipped ≤ 8°, at f = 0.70/0.75/0.80 Hz (`command_max`). The STS3215 at 12 V:
no-load 4.04 rad/s = 231 deg/s measured (`docs/servo-map.md`). Torque at speed: envelope 2.94 N·m × (1 − ω/231).

| commanded lift | budget | top speed | binding past it | torque left at the knee's peak |
|---|---|---|---|---|
| 20 mm (v1) | 180 deg/s | 0.151 m/s | joint speed (knee) | 0.65 N·m (22 % of stall) |
| 20 mm | 200 deg/s | 0.165 | joint speed | 0.40 N·m (14 %) |
| 25 mm | 180 | 0.127 | joint speed | 0.65 |
| 25 mm | 200 | 0.145 | toe tip | 0.45 |
| 30 mm | 180 | 0.093 | joint speed | 0.65 |
| 30 mm | 200 | 0.106 | toe tip | 0.56 |

- **Lower gait frequency does not help.** f 0.60 / 0.65 Hz at 20 mm gives 0.143–0.150 / 0.147–0.160: the
  longer step needs the same joint speed. The gait clock is the env's (`--gait-freq 0.7,0.8`) and not the
  controller's anyway.
- **Real clearance is 5–9 mm under the commanded lift** (servo lag and the toe tip). v2's filmstrip at
  0.15 m/s: L 11.7–11.8 mm, R 14.7–14.9 mm apex at 20 mm commanded, as §3. So ≥ 20 mm of real clearance
  needs about 30 mm commanded, i.e. ≤ 0.10 m/s at 200 deg/s.
- **A 200 deg/s budget would buy 0.165 m/s at the same 10–15 mm clearance**, with 0.40 N·m left at the
  knee's peak speed (0.32 N·m at an 11.7 V sag, the stall torque and no-load speed scaled by V/12).
  - The swing knee's load was not measured. An *assumed* 0.25 kg of shank and foot with its CoM 0.1 m from
    the knee needs up to 0.25 N·m against gravity (shank horizontal), plus inertia, so the margin is thin.
    The budget is not relaxed.
  - The gate counts falls, not speed. The in-range probe passes at 0.15 m/s (0.90 / 1.09 / 1.09 m
    `measured`, 1.00 / 1.26 / 1.26 `off`).
- **Chosen: unchanged** (20 mm, 0.15 m/s, 180 deg/s). Cables remain the clearance's: 11–17 falls of 32 with
  v1 and v2.

### 15.5 D: turn, sidestep, backward (64-draw grids, `measured`; falls, travel of the commanded 10 s)

| gains | side L | side R | turn L | turn R | back 0.08 |
|---|---|---|---|---|---|
| 1 (v1) | 0 falls, 0.34 m (42 %) | 0, 0.16 m (20 %) | 0, 186° (65 %) | 3, 177° (62 %) | 3, 0.50 m (62 %) |
| `k_vy` 1.3 (v2) | 0, 0.47 m (59 %) | 0, 0.44 m (55 %) | = | = | = |
| `k_vy` 1.6, `k_wz` 1.4, `k_back` 1.3 | 0, 0.47 m | 0, 0.44 m | 3, 203° (71 %) | 11, 179° | 5, 0.60 m (75 %) |
| `k_vy` 1.3, `k_wz` 1.15 | = | = | 1, 189° | 4, 188° | – |

- **Sidestep is capped by `vy_max`** (0.107 m/s, the knee). 0.08 × 1.3 = 0.104 already walks at it, and
  1.6 buys nothing more.
  - On `factory` and `train-slow`, 0.50 / 0.44–0.45 m (55–63 %).
  - The cost: hip-roll peak load 66 → 90 % of stall in side R, ankle roll 80–81 → 83–85 %, for ≤ 0.30 s.
- **Turn gains add travel only with more falls** (turn R 3 → 11).
- **Backward falls 1–3 of 64 on every chain with the feedback.** The record's 6–7/64 was the pre-chain b1
  referee. The ≤ 2/64 target is met on `factory` and `train-slow`, not on `measured` (3).
- **≥ 70 % is not met on any axis.** Sidestep is bound by the knee. Turn and backward could reach it only at
  the cost of falls.

### 15.6 Gate table (CPU referee, b1_labc's config, zero action, feedback on, 8 seeds; falls / passes of 8)

| card | v1 off | v1 meas | v2 off | v2 meas | v2 + halt off | v2 + halt meas |
|---|---|---|---|---|---|---|
| stand_10s (8/8) | 8 | 8 | 8 | 8 | 8 | 8 |
| line_1m falls (≤ 2) | 0 | 1 | 0 | 1 | 0 | 1 |
| walk_steps_L falls | 0 | 1 | 0 | 1 | 0 | 1 |
| walk_steps_R falls | 0 | 0 | 0 | 0 | 0 | 0 |
| push_gauntlet falls | 0 | 1 | 0 | 1 | 0 | 1 |
| **lab_wander upright (≥ 6)** | **4** | **4** | **5** | **4** | **4** | **5** |
| lab_route (≥ 6) | 8 | 7 | 8 | 7 | 8 | **5** |
| in-range 0.12 / 0.18 / 0.24 m (≥ 0.85) | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | – | 0.84–0.86 (wide) |
| (lab_cables passes, not gated) | 2 | 3 | 2 | 3 | 1 | 3 |
| **gate** | FAIL | FAIL | FAIL | FAIL | FAIL | FAIL |

- **"v2" is the committed default**, halt off. "v2 + halt" is the tested halt setting
  (`scorecard_*wref-analytic2_fb` of that run, overwritten since).
- **v2's forward cards are v1's bit for bit.** The gain multiplies vy only, and the halt never fires.
- **The wide sample** (64 wander, 32 route/cables): v2 wander 32 / 36 falls `off` / `measured` against v1's
  33 / 33. Route 5 / 9 and cables 17 / 11, the same as v1.
- **In-range** (`walk_speed_probe`, 8 seeds): v2 = v1. **Audit** (proxy self-collision, nominal and simulated
  poses incl. the sidestep at 1.3×): v2 = v1. 0 mm beyond design except the turn's 2.6 mm reference /
  0.6 mm simulated foot-plate touch §6 reports. Arm-leg clearance ≥ 24.0 mm.
- **Filmstrips** (`docs/design-v6/walk_ref_2026-12-23_v2/`): bare floor, 2 cycles.
  - Side at 0.15 m/s: alternating steps, both feet visibly lifted, upright.
  - Front at sidestep 0.08: the legs abduct and alternate without crossing.

### 15.7 Parameters, state, firmware cost

- **State.** v1's 14 floats plus the halt's 7: level h, timer, the command at the trigger (3), the detector's
  low-pass, the arming time. With the halt off, a firmware needs none of the 7.
- **Parameters (`V2_PARAMS`, 22 floats):**
  - halt (12): `hb_on` −1 = off (tested −0.052 rad), `hb_lp` 0.3 s, `hb_kg` 0, `hb_vmin` 0.02 m/s, `hb_arm`
    3 s, `hb_t` 1 s, `hb_rise` 0.2 s, `hb_fall` 0.5 s, `hb_ret` 0.05 m/s, `hb_lift` 0.7, `hb_cmd_band` 0.03;
  - catch step (7, off): `cs_kx` 0, `cs_ky` 0, `cs_dead_x/y` 0.10 rad, `cs_dx_max` 0.06 m, `cs_dy_max`
    0.03 m, `cs_halt` 0;
  - tracking (3): `k_vy` 1.3, `k_back` 1, `k_wz` 1.
- **Cost per 50 Hz tick on top of v1** (§9: ~100 flops and ~20 transcendental calls):
  - as committed: 1 multiply (vy × `k_vy`);
  - with the halt on: ≈ 30 flops (a low-pass, the arming and hold timers, 4 compares, the command-change
    sum, the h ramp, the walked-vx blend, the lift scale), no transcendental call, 7 floats of state.
  - Closed form, fixed state, no run-time optimisation.

### 15.8 v1 bit-identical (measured)

`/tmp` hash script, v1 (`analytic`) at the parent commit `16a5c4b1` (a `git archive` export) and at this
branch:
- `wref_step` numpy over 256 random states, feedback off and on: `504aea405f84e4bf` both;
- the same under jit jax: `74ca89277c0a30b7` both;
- the CPU referee env (b1 config, reference + feedback, DR, 3 seeds × 250 steps of fixed random actions; qpos,
  qvel, obs, reward, the reference state and targets): `bd63562b33a949e6` both;
- `sim/walk_ref_v6ar.npz` unchanged: `07d3e7f78e82b14a`.

### 15.9 Arm R5 (job files in `build/jobs/`, not queued)

- **What they are.** `1223240001-robot_v9_walk_r5_labc`, `…0005-…_s1`, `…0009-…_s2` (seeds 84–86) are R3's
  flag line with `--walk-ref analytic2`, each with three stock distills (`…_s128r24`, `d1`, `d2`;
  `BRANCH=sim/walk-v9-ref2`).
- **Checks.**
  - Preflight on a temp queue (`NIGHT_DIR`, `PREFLIGHT_CODE` = this worktree): the 3 teachers PASS, env
    built.
  - The 9 distills fail only on `infra/night_distill.sh is not on origin/sim/walk-v9-ref2`: the branch is
    not pushed. R3's distills failed the same way before its push.
  - The CPU trainer smoke (`build_env_kw` → `BimoMJXEnv` → `BatchedEnv`, 8 DR models, the initial policy
    for 60 steps): OK for all three (obs 165, act 12, loc 0, scale 0.15, finite, no done in 60 steps,
    the world and the feedback on).
- **What they test.** As committed, v2 differs from v1 only in the sidestep gain, so R5 tests that and
  little else. With the halt turned on (`hb_on −0.052`) it would test whether a residual can use, or undo, a
  wall reaction. Re-record the npz under a new name first (`walk_ref: analytic2` resolves at run time, as
  v1's does).

## 16. Arm deflection as the wall signal (2026-12-23; `--walk-ref analytic3`)

**Question.** §15 constrained the controller to the policy observation. The robot has more: the four arm
servos (STS3215, shoulder and elbow, position-held at the folded rest) report their present position, and load,
in the same 50 Hz SYNC READ as the legs. The folded forearm is what touches a wall first (§15.2). Does it deflect
its servos measurably, early and without false alarms, and does v2's halt + back-off, triggered by it, pass the
gate?

**Answer: yes, on the referee's 8 seeds, with a thin margin on 64.** v3 (= v2 + the arm-triggered reaction)
passes the b1r gate under both `off` and `measured`: `lab_wander` 7/8 upright on both, every other term as v2.
- **The 64-seed wander sample** is 48/64 upright on both chains (v2: 32/64 and 28/64). That is 75 %, the gate's
  own 6-of-8 rate, so a fresh 8-seed draw passes wander about 2 times in 3.
- **`lab_route` is unchanged from v2.** Under `measured` it is 45/64 (70 %), below the gate's rate. The arms
  never fire there: it is not a wall problem.
- **False triggers:** none on the upright robot in 512 open-floor and kicked episodes on the two chains.
- **The policy observation is unchanged** (165 inputs). v1 and v2 are bit-identical.

### 16.1 The arm model in the env (checked first)

- **The arms are servos in the plant.** In the b1 config (`walk_ref_referee_b1_config.json`) they are
  `held_joints`: the shoulders at −15°, the elbows at −95°, and the neck at 0.
- **They run through the same servo model as the legs.** Every actuator is in `walker_env`'s servo vector, which
  runs the target chain, the PD law clamped to the torque–speed envelope, and the backlash deadzone (0.7° in the
  referee).
- **Their gain is the legs'.** `servo_kp_scale` 2.8 is applied to the arms as to the legs (`asbuilt`: the arms
  run at the factory P 32 like the rest).
- **The chain changes nothing for a constant target.** `--servo-chain`'s dead time and lag act on the target,
  and a held joint's target never changes. Under any chain the hold is the PD on a constant goal, with backlash.
- **No quantised reading existed for them.** The arms are not in the policy observation. v3 reads them as the
  observation reads the legs: the joint less the calibration offset, at encoder ticks (`_wref_arm`, both
  envs; 0.088°/tick).
- **Two differences from the robot:**
  - **The elbow rest.** The firmware's home is −100°, the fold hard stop (`firmware/main/home_pose.h`), where
    the plant holds −95°. On the robot a push from the front loads the elbow's stop, not its servo. So v3 does
    not use the elbows (below).
  - **The shoulder rest** (−15°) is itself an estimate on the robot (#368).
- **The MJX training env** (R3's flags, `--floor-contacts feet`): one forearm collider (contype 6) per arm can
  touch all 43 world geoms. So the reaction can fire in training.

### 16.2 Measured: deflection, baseline, detection (CPU env, 64 wander seeds, 288 open-floor episodes, both chains)

The open-floor episodes are line_1m, walk_steps L/R, push_gauntlet, probe 0.12/0.24 and turn_180 on 32 seeds,
plus probe 0.12 under velocity kicks of 0.03–0.3 and 0.06–0.6 m/s (training-style `push_kick`, p 0.02/tick).
The baseline is the encoder reading less an EMA of itself, τ 1 s, after the arms have settled (t ≥ 4 s).

- **Walking baseline** (no world contact within 1 s; `off` and `measured` alike, kicks included):
  - shoulder: std 0.02°, p99 0.07–0.08°, max 0.20–0.30° (2–3 ticks);
  - elbow: std 0.03°, p99 0.14–0.17°, max 0.25°.
  - The arms do not swing with the gait: they are held, and the torso's accelerations move them less than a
    tick or two.
- **Settling after a reset.** The arms drop about 2° in the first 0.1 s and the elbows creep 0.7° over about
  3 s, inside the backlash. With the detector armed at 3 s, a 3-tick threshold fired on 50 of 288 open-floor
  episodes, all at t = 3–4 s. Armed at 4 s: none.
  - The robot holds its arms long before it walks. The firmware arms the detector a few seconds after the arm
    goal is set.
- **At a wall** (first arm contacts after ≥ 1 s without any contact):
  - contact force median 11–14 N, lasting 0.04–0.1 s: the forearm taps and bounces;
  - the hit side's shoulder moves 0.34–0.51° (median) within 0.1 s, p25 0.10–0.22°, up to 2.6°;
  - the elbow moves about 0.1°.
  - The force is mostly backward and sideways (median 8 N and 7 N). The shoulder's pitch axis sees the
    backward part; a glancing, sideways tap barely moves it.
  - Contacts load one arm: requiring both shoulders catches 1–3 of 60.
- **Modelled servo torque** (shoulder):
  - walking 0.075 N·m, the gravity hold (3 % of stall), p99 0.095 N·m;
  - contacts median 0.42 N·m (14 %).
  - The real servo's Present Load (register 60, 0.1 % duty, sign in bit 10) is its own P law on goal − present:
    0.8 % × (|e| + 1) for |e| ≥ 2 steps, a ±1-step dead band (§ gear-compliance 2026-11-28, 2.18 M holds).
    It carries nothing that the position error does not, so v3 reads the position.

**Detection** (fire when the rule's deflection ≥ the threshold for `per` ticks, while walking with a forward
command, t ≥ 4 s). *Arm events* are the first arm contacts after ≥ 1 s free, detected within 0.5 s.
*False triggers* are counted on the open floor, per 10 s of walking, and in the room as fires with no world
contact in [−0.3, +0.1] s. Rule *|shoulder|* is either shoulder, either direction, `per` 1:

| threshold (ticks) | off: detected / median / p90 delay | off: false open (episodes of 288) / room | meas: detected / median / p90 | meas: false open / room |
|---|---|---|---|---|
| 0.18° (2) | 42/59, 0.02 s, 0.20 s | 0.031/10 s (6) / 0.039 | 46/60, 0.02, 0.10 | 0.036 (7) / 0.027 |
| 0.26° (3) | 39/59, 0.02, 0.22 | 0 / 0.026 | 44/60, 0.02, 0.17 | 0 / 0.014 |
| **0.35° (4, chosen)** | **37/59, 0.02, 0.22** | **0 / 0.007** | **39/60, 0.02, 0.21** | **0 / 0** |
| 0.44° (5) | 34/59, 0.02, 0.23 | 0 / 0 | 35/60, 0.04, 0.26 | 0 / 0 |
| 0.53° (6) | 33/59, 0.04, 0.29 | 0 / 0 | 33/60, 0.04, 0.24 | 0 / 0 |
| 0.70° (8) | 28/59, 0.04, 0.32 | 0 / 0 | 28/60, 0.04, 0.35 | 0 / 0 |

- **Variants at 4 ticks:**
  - `per` 2: +0.02 s of delay, 0–1 event fewer.
  - Shoulder pushed back only: 34–36 of 60.
  - Elbows added: 40–41 of 60, but the robot's elbow sits on its stop (§16.1). Closed loop, the elbows bought
    nothing (wander 11/12 falls without them, 12/13 with, of 64 tuning draws).
  - Both arms required: 1–2 of 60.
- **Not detected:** about a third of first arm contacts never move a shoulder 4 ticks (glancing taps). Most are
  caught at a later, firmer contact.

**Threshold, 4 ticks (0.35°): one tick above the largest walking excursion the model shows.** 3 ticks sits at it:
it detects more and closed loop gave 7–11/64 falls, but leaves no margin for the real encoder's noise, which the
model does not have.

### 16.3 v3: what was built

- **`sim/walk_ref_analytic.py` version 3.**
  - **Name and file.** `resolve_walk_ref("analytic3")` = `sim/walk_ref_v6ar_v3.npz`. The K is
    `make_consts() + V2_PARAMS + V3_PARAMS` with `v3 = 1`. `record --v3` writes it, and `--v3` works on every
    subcommand.
  - **Step function.** `wref_step(..., arm=None)` dispatches to `wref_step3`. It is one numpy / jax function, as
    before. `arm` is the four arm servos' readings in `WREF_ARM_SERVOS` order (L shoulder, R shoulder, L elbow,
    R elbow). v1 and v2 ignore it.
  - **Envs.** `walker_env._wref_arm` and `env_mjx._wref_arm(state)` read the joints less `zero_off`, at ticks,
    and pass them only for a v3 K. The policy observation does not change.
- **Detector (`react_step`).**
  - Each servo's reading less its EMA baseline (`ad_tau` 1 s, frozen while reacting).
  - Fire when either shoulder is beyond `ad_thr` 0.0061 rad (4 ticks), either direction (`ad_abs` 1), elbows
    off (`ad_el` 0).
  - Only while stepping with a forward command (`rx_vmin` 0.02 m/s), and from `ad_arm` 4 s after the start.
- **Reaction.**
  - The timer runs `rx_back` + `rx_turn` = 2.5 s down from each fire.
  - **Back off:** `rx_ret` 0.05 m/s for 1 s, the swing lift × (1 − `rx_lift` 0.5).
  - **Turn in place** at `rx_wz` 0.5 rad/s for 1.5 s, away from the side whose shoulder moved more (right pushed
    → turn left).
  - **Then resume** the operator's command. A wall still there fires it again.
  - **Smoothing.** Blended in by a level h (0.2 s) and out (0.5 s). Back-off cross-fades to turn over 0.2 s
    (`rx_blend`). No target jumps.
  - **Stop.** A command with no forward speed ends it at once.
  - **Unlike v2's halt, a command change does not release it.** In the room the next command often walks
    straight back into the same wall: releasing on every change was the main way the prototype still fell
    (§16.4).
- **Plumbing:** `train_mjx --walk-ref analytic3`, the preflight's npz names, `eval_precision` /
  `walk_speed_probe --walk-ref-replay analytic3`. Default-off: nothing changes unless a job names it.

### 16.4 Tuning (seeds 6407–12707, i.e. 100 i + 7 for i = 64–127, disjoint from the 64 test seeds; wander falls of 64, off / measured)

| variant | falls |
|---|---|
| v2 (no reaction) | 33 / 33 |
| prototype: shoulder back ≥ 7 ticks sets v2's halt timer (released by a command change) | 31 / 31 |
| the same, ≥ 4 ticks, τ 1 s, armed 3 s, 3 s hold | 22 / 24 |
| v3 reaction (back + turn), shoulder back ≥ 4 ticks | 20 / 24 |
| + brace (lift × 0.5) | 17 / 19 |
| + either direction | 11 / 13 |
| + elbows (either direction) | 11 / 13 |
| + elbows, armed 4 s (candidate A) | 12 / 13 |
| **shoulders either direction, armed 4 s, no elbows (committed)** | **11 / 12** |
| A at 3 ticks | 11 / 11 |
| A at 3 ticks, armed 3 s | 7 / 8 |

- **Other variants, all within noise or worse:**
  - turn 0.8 or 1.2 rad/s; turn 2.5 s; back-off 2 s; back-off 0.10 m/s: 19–26.
  - No back-off (step in place): 23 / 28.
  - Lift × 0.2: 18 / 19.
  - A catch step during the reaction (`cs_halt`, k 1–2, dead band 0.03–0.06 rad): 22–31 (worse, as in §15).
- **Noise.** Re-runs of near-identical variants move ±3 of 64.
- **Mechanism of the remaining falls** (traces):
  - the impact itself: detected within 0.02–0.04 s, back-off under way, and the body still topples backward
    within about 1 s;
  - leg-first contacts with low furniture that never reach the arms.

### 16.5 Gate table (CPU referee, b1_labc's config, zero action, feedback on, 8 seeds; falls / passes of 8)

| card | v2 off | v2 meas | **v3 off** | **v3 meas** |
|---|---|---|---|---|
| stand_10s (8/8) | 8 | 8 | 8 | 8 |
| line_1m falls (≤ 2) | 0 | 1 | 0 | 1 |
| walk_steps_L falls | 0 | 1 | 0 | 1 |
| walk_steps_R falls | 0 | 0 | 0 | 0 |
| push_gauntlet falls | 0 | 1 | 0 | 1 |
| **lab_wander upright (≥ 6)** | 5 | 4 | **7** | **7** |
| lab_route (≥ 6) | 8 | 7 | 8 | 7 |
| in-range 0.12 / 0.18 / 0.24 m (≥ 0.85) | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 |
| (lab_cables passes, not gated; falls) | 2; 6 | 3; 3 | 2; 4 | 3; 3 |
| (turn_180 falls) | 1 | 1 | 1 | 1 |
| **gate** | FAIL | FAIL | **PASS** | **PASS** |

**64-seed samples** (test seeds 100 i + 7, i < 64; falls of 64, v2 → v3):

| | wander off | wander meas | route off | route meas | cables off | cables meas |
|---|---|---|---|---|---|---|
| v2 | 32 | 36 | 11 | 18 | 29 | 20 |
| v3 | **16** | **16** | 11 | 18 | 26 | 20 |

- **The remaining wander falls,** 16 per chain:
  - `off`: 11 arm-first, all detected (the body toppled after the impact or later in the room); 4 leg-first
    (the arms never touched); 1 untouched (seed 707, the walk onset).
  - `measured`: 9 arm-first, all detected; 6 leg-first; 1 untouched.
- **Cables:** the reaction fires on 15–16 of 64 cable episodes (a trip jolts the shoulders). Cable falls go 29 →
  26 (`off`) and stay 20 (`measured`), unlike v2's IMU halt, which added cable falls.

**Nothing else moved:**
- **Open floor (32 seeds).** Falls on line_1m, walk_steps L/R, push_gauntlet, the three probes and turn_180 are
  v2's. There were 0 triggers on `off`.
- **The one trigger on `measured`** (probe 0.12, seed 2307) came during a fall already under way: pitch 52°,
  roll 47°, base 0.185 m, the arm hitting the floor 0.14 s before the episode ends.
- **Kicks (probe 0.12 / 0.24 × 32, both ranges).** Falls are v2's. The three triggers, all on `measured`, are
  the same: arm on the floor mid-fall.
- **Upright false triggers: 0 of 512** episodes on the two chains.
- **The 64-draw grids** (seeds 3000–3063, 10 scenarios, `measured` / `factory` / `train-slow`): v3's tables equal
  v2's line for line. The arms never fire there.
- **In-range** (`walk_speed_probe`, 8 seeds): v3 = v2 on both chains.
- **Not re-run:** the self-collision audit and the filmstrip. The reaction only walks commands inside v1's
  audited bins (back 0.05 m/s with less lift, turn 0.5 rad/s).

### 16.6 Is it useful in the room, not just upright? (wander, 64 test seeds, final v3)

| | off | measured |
|---|---|---|
| episodes with a reaction | 39 | 42 |
| reactions (median / max per episode with one) | 99 (2 / 10) | 123 (2 / 8) |
| re-fires within 0.3 m of an earlier fire's spot | 56 | 72 |
| heading change per full reaction, median (p25–p75) | 33° (22–50) | 34° (19–52) |
| path walked after the first fire, median | 1.87 m | 1.89 m |
| net displacement from the first fire's spot, median | 0.34 m | 0.34 m |
| episodes that got ≥ 0.5 m from that spot | 15/39 | 16/42 |
| path walked per episode, median (v2: 3.71 m) | 4.10 m | 4.12 m |

The robot stays up and keeps walking, about 0.4 m further per 30 s than v2, which falls. But it mostly works
along the same wall: more than half the reactions re-fire at a spot it already hit. The wander commands are
random every 3 s and often point it back in.

**The rule matters** (tuning seeds; that run used candidate A's detector, the same for every rule):

| rule | wander falls off / meas | reactions | re-fires at the same spot | heading change per reaction | got ≥ 0.5 m away |
|---|---|---|---|---|---|
| back off only, then resume | 15 / 14 | 139 / 129 | 97 / 88 | 10° / 10° | 7 / 7 of 39 |
| back off + turn 0.5 rad/s × 1.5 s, away from the hit side (committed) | 12 / 13 | 92 / 86 | 48 / 41 | 33° / 31° | 9 / 14 |
| back off + turn 0.8 × 2.0 s | 12 / 15 | 68 / 73 | 25 / 28 | 46° / 44° | 14 / 15 |
| back off + turn 1.0 × 2.5 s | 13 / 16 | 72 / 69 | 30 / 26 | 48° / 54° | 9 / 16 |

- **The turn halves the re-approaches** (97 → 48 at the same spot) and saves 2–3 falls.
- **A larger turn** (about 45°) halves them again, at no clear cost in falls `off` and +2–3 `measured`
  (noise-level).
- **The committed 33° is the conservative choice.** Turning toward open space would need a map or a range
  sensor. Which way is open is not in these signals.

### 16.7 Firmware, parameters, state

- **Signals.**
  - The arm servos are bus joints 14–17 (R shoulder, R elbow, L shoulder, L elbow; `obs/bus_map.h`,
    `home_pose.h`).
  - Their Present Position (register 56, 2 B) is in the 15-byte feedback block (registers 56–70) that
    `ctrl_task.cpp` `readJoints` already SYNC-READs every 50 Hz tick for every fitted servo (`g_qbus[b]`).
  - v3 needs the two shoulders' angles, plant frame (`obs::busStepsToAngle` with the cal), handed to the
    reference each tick. No new bus traffic if the arms are fitted in the cal.
  - The load register is not needed (§16.2).
- **Rate.**
  - Every tick: the median detection is 1 tick after contact.
  - At 25 Hz it would add 20 ms. The oracle (§15.2) shows the gain fades past about 0.2 s.
- **Hold.** The arm goal must be constant while walking (the hold), and the detector armed ≥ 4 s after the goal
  is set or changed.
- **State.** 9 floats on top of v1's 14 (23):
  - level h, timer, turn side;
  - 4 baselines (2 used with the elbows off);
  - time since start, seeded.
- **Parameters (`V3_PARAMS`, 15 incl. the `v3` flag):**
  - detector: `ad_thr` 0.0061 rad, `ad_abs` 1, `ad_el` 0, `ad_tau` 1 s, `ad_arm` 4 s;
  - reaction: `rx_vmin` 0.02 m/s, `rx_back` 1 s, `rx_turn` 1.5 s, `rx_ret` 0.05 m/s, `rx_wz` 0.5 rad/s,
    `rx_lift` 0.5, `rx_rise` 0.2 s, `rx_fall` 0.5 s, `rx_blend` 0.2 s.
  - v2's IMU halt stays off (`hb_on` −1).
- **Cost per tick on top of v2:** about 45 flops, no transcendental call, closed form.
  - 4 subtractions, abs, max and compare;
  - the timers;
  - the h ramp;
  - 4 EMA updates;
  - the cross-fade and the 3-axis command blend.

**A bumper instead? (note for the owner, not a design.)** A contact switch or a force-sensing strip on each
forearm's front face would beat this signal in three ways:
- It closes within milliseconds at a few newtons in its normal's direction. It catches the glancing and sideways
  taps that leave the shoulder's pitch axis unmoved: about a third of first contacts here.
- It does not depend on the hold's backlash, the encoder's noise or a settling time.
- It needs no threshold sitting one tick above the gait's own excursions.

It costs wiring to the controller and a mechanical part on the forearm, and it sees only what touches the forearm.
The leg-first falls (low furniture, 4–6 of the remaining 16) would need a shin bumper or a forward range sensor.
The arm signal is free and in the model already reaches the gate's rate. Its real-robot noise floor (encoder
jitter, backlash flop while walking) is the first thing to measure before trusting 4 ticks.

### 16.8 Tests, parity, bit-identity, job files

- **Tests.**
  - `tests/test_walk_ref_analytic.py`, 6 v3 tests:
    - state size, dispatch and names, and v1/v2 ignoring `arm`;
    - numpy == jax with the arm input;
    - the committed npz is current;
    - the reaction's state machine: fire on the tick, the turn side from the pushed arm, either direction,
      under the threshold nothing, elbows nothing, before arming nothing, a backward command nothing, a stop
      ends it, a slow 1° drift never fires;
    - the reaction's targets: h 0 = v2; the back phase walks −`rx_ret` with the lift cut; the turn phase walks
      `side × rx_wz`;
    - a referee-env walk equal to v2's.
  - `tests/test_walk_ref_env.py`, 6 v3 tests:
    - the 23-float state and the arm reading in both envs, the observation unchanged;
    - a 15 N push on the right forearm while walking fires the reaction within 0.2 s and turns it left, and
      without the push nothing fires;
    - trainer, preflight and referee resolve the name;
    - zero action == the rollout, with and without the feedback;
    - R30v3 in a subprocess.
  - **The suite.** Every test file that imports the envs or eval_precision (82 files, incl. both walk-ref
    files), `-n 8 -p no:cacheprovider`: 814 passed, 11 skipped, 0 failed.
- **`parity_test.py --walk-ref3` (R30v3): PASS.**
  - tick numpy vs jax worst 1.5e-12, with the arm input past the threshold in half the states;
  - airborne qpos 9.6e-12;
  - state 2.2e-16;
  - the two envs' arm readings equal (0.0).
  - R30v3 is in the full suite.
- **v1 and v2 bit-identical** (`/tmp` hash scripts, a `git archive` of the parent `e05b461e` against this tree;
  numpy tick, jit jax tick, 3 × 250 referee-env steps, the npz):
  - v1 `504aea405f84e4bf / 74ca89277c0a30b7 / bd63562b33a949e6 / 07d3e7f78e82b14a`;
  - v2 `53a329b913ba0e1d / 728627e3c030380b / 5bd251e203adb407 / 0e2d40f081782762`;
  - equal at both.
- **Arm R6** (`build/jobs/1223250001-…12`, not queued).
  - **What they are.** `robot_v9_walk_r6_labc`, `_s1`, `_s2` (seeds 84–86) are R3's flag line with only
    `--walk-ref analytic3` changed, each with three stock distills.
  - **Preflight** on a temp queue: 12 of 12 PASS.
  - **The CPU trainer smoke:** OK for the three teachers (obs 165, act 12, loc 0, scale 0.15, no done in 60
    steps, the world and the feedback on).
  - **Before queueing,** the commits must be on `origin/sim/walk-v9-ref2`: the runner checks it out, and
    `analytic3` exists only from this section on.

## 17. Clean start: R3, R4, R3C, R4K (graded 2026-12-23, as the runs arrived)

**Runs.** Every run is `--walk-ref analytic --walk-ref-feedback --walk-ref-residual 0.15` on the lab world, 300M
steps, with §13's clean start `--policy-zero-init --policy-init-std 0.15`. Each is a teacher plus the three stock
distils `_s128r24`, `d1`, `d2`.
- **R3** (`robot_v9_walk_r3_labc`, `_s1`, `_s2`; seeds 84–86): training kicks 0.06–0.6 m/s, as R1 / R1F.
- **R4** (`robot_v9_walk_r4_labc`, `_s1`, `_s2`): no training kicks (`--kick-range 0,0`). The two configs differ
  in `kick_range` only.
- **R3C** (`robot_v9_walk_r3c_labc`, seed 84): R3 plus `--w-residual 1.0`.
- **R4K** (`robot_v9_walk_r4k_labc`): R4 seed 84 continued with kicks 0.03–0.3.

Stage 1 (17.1) graded the two seed-84 families as soon as they were done. The rest follows as the runs complete.

### 17.1 Stage 1: R3 and R4, seed 84 (graded 09:46–10:00)

**Answer.**
- **Gate.**
  - **R3: 0 of 3 on the b1r gate under both chains.** Every student meets every card term but `lab_wander`
    (upright 4–5 of 8). It beats the reference + feedback in 0 of 3 under `off` and 1 of 3 under `measured`
    (d0).
  - **R4: 1 of 3 under `off`, 0 of 3 under `measured`.** Under `off`, d2 passes the b1r gate *and* beats the
    reference + feedback, the first full pass of any R arm. Its `lab_wander` is exactly 6/8. Under `measured`
    it is 2/8.
  - Under `measured`, which decides, no student passes.
- **Falls.**
  - **R3 has the fewest walking falls of anything graded:** 18 → 24 of 192 (`off` → `measured`), 6.0 / 8.0 per
    student. R1F seed 84 had 46 → 36, the reference + feedback at zero action 11 / 12 per subject, and V4
    11.8 / 9.3 per student.
  - **R3 is the first arm whose students do not fall on seed 707 on the open floor under `off`** (0 of 3; every
    student of every earlier arm did, §14.4). Under `measured` it falls there in 1 of 3 students per card (2 on
    `walk_steps_R`).
  - **R4 has 32 → 41 falls.** Seed 707 still topples all three R4 students on all four open-floor cards on both
    chains (12 of 12), mostly sideways at 3.5–4.9 s.
- **The residual stays small.** Mean |a| is 0.13 of the authority in R3 (0.020 rad) and 0.16 in R4. R1F had 0.38.
  The largest sample is 0.74, and no sample reaches 0.8.
  - The onset lean is smaller (median 5.0 / 5.1°; R1F 6.5°, the reference 1.4°) but not the reference's.
  - R4 holds a posture offset while standing: |a| 0.135, against R3's 0.047.
- **Travel.**
  - R3 walks the reference + feedback's speed: 0.95 / 1.10 / 1.11 m in range under `measured`, against
    0.90 / 1.09 / 1.09.
  - R4 walks faster than any earlier arm and than the reference: 1.07 / 1.30 / 1.31.
- **On 32 seeds (`measured`) the trained residual is level with the analytic baseline it sits on, not better.**
  - R3 d0 falls 39 of 160 episodes on the five cards. The zero-action v1 reference + feedback falls 44, and the
    v3 controller 35.
  - R3's gain over v1 is `lab_route` (4 against 9 of 32). v3's gain over both is `lab_wander` (8 against 15–16).
  - The R4 students fall 57 and 60.
- **The kicks.**
  - Training with kicks buys kick robustness: R3 falls 21 of 96 (three students) under 0.03–0.3 m/s kicks at
    0.12 m/s. R4 falls 32 of 96 there, and the zero-action reference 13 of 32.
  - Without training kicks R4 is *worse than the bare reference* at 0.24 m/s (17–20 against 13 of 32).
  - Kicks of 0.06–0.6 topple everything, trained or not (27–32 of 32).
  - The referee's `push_gauntlet` cannot show any of this: its shoves are the 5 N, 1 % ones of every other card
    (below).
- **The wall.** R3's remaining miss is the wall that v3 fixes: 8 of its 11 `lab_wander` falls under `measured`
  are backward, within 1.5 s of a wall or furniture contact. Wall survival does not separate R3 from R4: on 32
  seeds d0 survives 12 of 26 contacts and R4 d0 14 of 26.

**For the next arm (the same recipe on the v3 controller), should training use no kicks, kicks 0.03–0.3, or
0.06–0.6?** Use kicks. Take 0.06–0.6 (R3's) unless R4K shows that 0.03–0.3 gets R3's robustness and keeps R4's
travel. No kicks is out.
- The evidence for kicks, R4 against R3 under `measured`:
  - falls 41 against 24 of 192;
  - seed 707's open-floor fall back, 12 of 12;
  - 0.03–0.3 kick falls 32 against 21 of 96, and worse than the zero-action reference at 0.24 m/s;
  - room passes 43 against 51 of 72.
- What no kicks buys: about +0.12–0.20 m of travel and the one `off` pass, which is not robust (d2 is the worst
  student on 32 seeds, wander 19 of 32).
- **What R4K must show to prefer 0.03–0.3:**
  - under `measured`, walking falls ≤ ~24 of 192 (R3's);
  - seed 707's open-floor falls gone (≤ 1 per card);
  - 0.03–0.3 kick-probe falls at 0.12 m/s ≤ ~7 of 32 per student (R3's 6–8);
  - in-range travel ≥ 1.05 m at 0.12 m/s (R4's, not R3's 0.95).
  - R4K is a continuation from R4, not a fresh start, so a pass there is a hint for 0.03–0.3, not proof.

#### 17.1.1 What was graded

- **Runs.** Copied from `robot-mjx/sim/runs` into this worktree's `sim/runs`. 303M steps each.
- **Referee and scripts as 12.1 / 14.1.** The scripts are copied to `/tmp/r3grade/` (not in git) and pointed at
  this worktree; the code is this branch at b152157f.
  - The referee runs the nine scenarios × 8 seeds with `--trace` and `--servo-chain off | measured`, plus the
    in-range probe.
  - `doctable.py` / `r1table.py` (`REFSET=fb`), `fails.py`, `roomcat.py`, `wallsurv.py` and `teachers.py` do the
    counting.
- **New scripts.**
  - **`kickprobe.py`:** the in-range probe's env, command and 11 s on 32 seeds, with the training's velocity
    kicks switched on in the referee env (`push_kick`, the range, p 0.02 per tick), as §16's `h.py KICK=` did.
  - **`mk_e32.sh` / `e32sum.py`:** the 32-seed samples. Each subject and card runs in its own copy of the run
    dir, `eval_precision --episodes 32 --servo-chain measured --trace`. The baselines run `--walk-ref-replay
    analytic | analytic3 --walk-ref-feedback` on R4 d0's config.
- **Zero-action check.** R4 d0's config with the policy replaced by 0 reproduces §11.3's reference + feedback
  rows card for card on both chains:
  - 11 / 12 walking falls;
  - 1.00 / 1.26 / 1.26 and 0.90 / 1.09 / 1.09 m;
  - lean 0.3 / 1.8 / 1.1° (`off`).
- **Cross-checks against §16's harness.**
  - The v3 baseline on the 32 seeds equals §16's `h.py` numbers (b1 config) card for card: wander 8, route 9,
    cables 10, line 4, push 4.
  - The zero action under kicks equals §16's: 13 / 32 at 0.12 and 0.24 under 0.03–0.3, 30 / 32 under 0.06–0.6.
- **Gate terms as 13.6.**
  - The b1r gate: stand 8/8; line, steps L/R and push ≤ 2 falls; wander upright ≥ 6/8; route ≥ 6/8; in-range
    travel ≥ 0.85 m at 0.12 / 0.18 / 0.24 m/s.
  - "Beats the reference + feedback": room passes > 14 of 24; travel ≥ 1.00 / 1.26 / 1.26 m (`off`) or
    0.90 / 1.09 / 1.09 m (`measured`); no open-floor card above 2 falls.

#### 17.1.2 Per student (falls of 8; upright or passes of 8 in brackets)

Columns as 12.2. "mean abs a" is in units of the 0.15 rad authority. Every student stands 8/8 and falls 0 on
`turn_180`.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r3_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 4 (4) | 0 (8) | 3 (5) | 7 | 17 | 29 % | 1.60 | 0.99 / 1.19 / 1.16 (0/0/0) | 4.2 / 3.1 / 6.2° | 0.13, 0 % | no: wander | no: travel |
| **r3_labc d0** | **measured** | 0 | 1 / 0 | 0 | 0 | 3 (5) | 1 (7) | 1 (6) | **6** | 18 | 50 % | 1.37 | 0.93 / 1.12 / 1.15 (0/0/0) | 4.4 / 3.4 / 6.4° | 0.13, 0 % | no: wander | **yes** |
| r3_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 2 (6) | 5 | 19 | 20 % | 1.52 | 0.99 / 1.14 / 1.05 (0/0/0) | 5.0 / 3.8 / 7.0° | 0.13, 0 % | no: wander | no: travel |
| r3_labc d1 | measured | 1 | 0 / 1 | 0 | 1 | 4 (4) | 1 (7) | 2 (5) | 10 | 16 | 50 % | 1.36 | 0.96 / 1.08 / 1.12 (0/1/1) | 5.0 / 3.9 / 7.0° | 0.13, 0 % | no: wander | no: travel |
| r3_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 4 (4) | 1 (7) | 1 (7) | 6 | 18 | 33 % | 1.54 | 0.99 / 1.10 / 1.13 (0/0/0) | 5.2 / 3.7 / 7.0° | 0.13, 0 % | no: wander | no: travel |
| r3_labc d2 | measured | 0 | 0 / 1 | 0 | 0 | 4 (4) | 1 (7) | 2 (6) | 8 | 17 | 50 % | 1.38 | 0.95 / 1.09 / 1.06 (0/1/0) | 5.2 / 3.8 / 7.1° | 0.13, 0 % | no: wander | no: travel |
| r4_labc d0 | off | 1 | 1 / 1 | 0 | 1 | 3 (5) | 1 (7) | 2 (6) | 10 | 18 | 40 % | 1.50 | 1.09 / 1.28 / 1.26 (1/1/1) | 5.4 / 4.8 / 8.2° | 0.16, 0 % | no: wander | **yes** |
| r4_labc d0 | measured | 1 | 1 / 1 | 0 | 1 | 5 (3) | 1 (7) | 3 (5) | 13 | 15 | 38 % | 1.40 | 1.10 / 1.29 / 1.28 (1/1/1) | 5.2 / 4.3 / 7.6° | 0.16, 0 % | no: wander | **yes** |
| r4_labc d1 | off | 1 | 1 / 1 | 0 | 1 | 3 (5) | 1 (7) | 3 (5) | 11 | 17 | 45 % | 1.50 | 1.07 / 1.28 / 1.30 (1/1/1) | 4.3 / 3.7 / 7.4° | 0.16, 0 % | no: wander | **yes** |
| r4_labc d1 | measured | 1 | 1 / 1 | 0 | 1 | 6 (2) | 1 (7) | 3 (5) | 14 | 14 | 29 % | 1.52 | 1.04 / 1.26 / 1.33 (1/1/1) | 4.5 / 3.5 / 7.2° | 0.16, 0 % | no: wander | no: room 14 |
| **r4_labc d2** | **off** | 1 | 1 / 1 | 0 | 1 | 2 (6) | 1 (7) | 4 (4) | 11 | 17 | 73 % | 1.50 | 1.12 / 1.33 / 1.31 (0/1/1) | 5.1 / 4.7 / 8.0° | 0.16, 0 % | **PASS** | **yes** |
| r4_labc d2 | measured | 1 | 1 / 1 | 0 | 1 | 6 (2) | 1 (7) | 3 (5) | 14 | 14 | 29 % | 1.40 | 1.08 / 1.35 / 1.33 (1/1/1) | 5.1 / 4.5 / 7.5° | 0.16, 0 % | no: wander | no: room 14 |

**Per arm and chain** (walking falls of 64 per student; "card terms" = the b1r gate without the travel bar):

| arm (students) | chain | walking falls | per student | b1r gate | card terms | beats ref + fb | both | lean 507/607/707, median | in range, mean m | room passes | line / steps L / steps R / push / wander / route / cables falls | mean abs a (rad), largest | forward share |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R3 (3)** | off | **18** of 192 | 6.0 | **0** | 0 | 0 | 0 | 5.0° | 0.99 / 1.14 / 1.11 | 54 of 72 | 0 / 0 / 0 / 0 / 11 / 1 / 6 | 0.13 (0.020), 0.72 | 28 % |
| **R3 (3)** | measured | **24** | **8.0** | **0** | 0 | **1** | 0 | 5.0° | 0.95 / 1.10 / 1.11 | 51 | 1 / 1 / 2 / 1 / 11 / 3 / 5 | 0.13 (0.020), 0.72 | 50 % |
| **R4 (3)** | off | **32** of 192 | 10.7 | **1** | 1 | 3 | **1** | 5.1° | 1.09 / 1.30 / 1.29 | 52 | 3 / 3 / 3 / 3 / 8 / 3 / 9 | 0.16 (0.024), 0.73 | 53 % |
| **R4 (3)** | measured | **41** | 13.7 | **0** | 0 | 1 | 0 | 5.1° | 1.07 / 1.30 / 1.31 | 43 | 3 / 3 / 3 / 3 / 17 / 3 / 9 | 0.16 (0.024), 0.74 | 32 % |
| R1F seed 84 (3, 223M; 12.5) | off / measured | 46 / 36 | 15.3 / 12.0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 6.7 / 6.9° | 0.89 / 0.85 / 0.94; 0.92 / 1.07 / 0.96 | 45 / 50 | | 0.37 | |
| R2A (3; 14.2) | off / measured | 50 / 37 | 16.7 / 12.3 | 0 / 0 | 0 / 3 | 0 / 0 | 0 / 0 | 6.3 / 6.1° | 0.79 / 1.01 / 0.99; 0.71 / 0.97 / 0.94 | 45 / 52 | | 0.49 (0.039) | |
| R1F (9; 14.2) | off / measured | 154 / 141 of 576 | 17.1 / 15.7 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 6.7 / 6.5° | 0.80 / 0.75 / 0.79; 0.81 / 0.95 / 0.91 | 117 / 121 of 216 | | 0.38 (0.057) | |
| reference + feedback, zero action (per subject) | off / measured | 11 / 12 | 11 / 12 | – | – | – | – | 1.1 / 1.4° | 1.00 / 1.26 / 1.26; 0.90 / 1.09 / 1.09 | 14 / 14 | 0 / 0 / 0 / 0 / 4 / 0 / 6; 1 / 1 / 0 / 1 / 4 / 1 / 3 | 0 | |

**Teachers** (as 12.2; the training eval's episodes are 500 steps, with the run's own kicks):

| teacher | eval episode length, first / last (range over evals 2–12) | reward per step | walking falls off / measured | wander up / route pass (off) | room passes off / measured | in range m, off | in range m, measured | lean 507/607/707 (off) | `policy_dist_mean_std` 28M → end |
|---|---|---|---|---|---|---|---|---|---|
| r3_labc | 318 / 327 (303–348) | 5.50 | 6 / 8 | 4 / 7 | 18 / 16 | 0.97 / 1.16 / 1.14 | 0.93 / 1.14 / 1.11 | 5.3 / 4.6 / 7.5° | 0.130 → 0.085 |
| r4_labc (no kicks) | 422 / 447 (414–469) | 6.09 | 13 / 13 | 3 / 7 | 15 / 15 | 1.12 / 1.33 / 1.32 | 1.13 / 1.35 / 1.34 | 4.3 / 4.1 / 7.0° | 0.129 → 0.070 |

- **The clean start shows from the first eval.** R3's first eval lasts 318 steps; R1 / R1F's lasted 141–158 and
  fell in 98 % of episodes.
- **The std did not climb** (§13.4's watch item). It fell from 0.15 to 0.13 by 28M and settled at 0.085 (R3) and
  0.070 (R4), below R1 / R1F's 0.12. No `--entropy` follow-up is needed.
- **The teachers grade like their students.**

#### 17.1.3 32 seeds, `measured`: the trained residual against the analytic baselines

Falls of 32 (passes in brackets). The baselines are the zero action with feedback on R4 d0's config. Seeds are
100 i + 7, i < 32, the referee's 8 plus 24 more.

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched the world / of those fell |
|---|---|---|---|---|---|---|---|
| R3 d0 | 4 (0) | 4 (0) | 15 (17) | **4** (28) | 12 (19) | **39** | 26 / 14 |
| R4 d0 | 7 (14) | 7 (0) | 16 (16) | 10 (22) | 17 (15) | 57 | 26 / 12 |
| R4 d2 | 7 (10) | 7 (1) | 19 (13) | 10 (22) | 17 (15) | 60 | 28 / 17 |
| v1 reference + feedback, zero action | 4 (10) | 4 (0) | 16 (16) | 9 (23) | 11 (19) | 44 | – |
| v3 controller (`analytic3`), zero action | 4 (10) | 4 (0) | **8** (24) | 9 (23) | 10 (20) | **35** | – |

- **R3 is level with v1, not better than it.**
  - The 8-seed referee made R3 look twice as good as its baseline (6–10 falls per student against 11–12). On 32
    seeds it is 39 against 44, and the whole gap is `lab_route`.
  - On line and push R3 falls on other draws than the reference (2307, 2407, 2607, 2907 against 107, 1807,
    2307, 2607), but just as often.
  - Its wander (15) and cables (12) are v1's (16, 11).
- **v3 beats R3** by its wall reaction alone (wander 8 against 15). Everything else is v1's.
- **R4 loses to both baselines** on every card but wander: 57–60 falls.
- **`line_1m` passes:** R3 never makes 1 m in 8 s (0 of 32). R4 d0 does in 14 of 32, the zero action in 10.
- **Wall survival** is no different between R3 and R4 d0 (12 / 14 of 26 contacts survived). Over the three
  students on 8 seeds: R3 12 of 20, R4 7 of 20, the zero action 2 of 5 (`measured`).

**`push_gauntlet` is `line_1m` again.**
- The card's `ENV_EXTRA` asks for `push_prob` 0.08 and `kick_range` (0.6, 1.4). `make_env` applies `extra`
  first (line 439) and then pins the hardware-claim push over it (lines 452–454: `push_kick` False, 5 N force,
  p 0.01).
- So `push_gauntlet` is `line_1m` with the same 5 N, 1 % shoves every card has, run for 14 s instead of 10.
- Its falls equal `line_1m`'s seed for seed in every stage-1 subject here. Every row of §12–§14 has line = push
  too. Later subjects differ by at most one fall per card (§18: the R6 arm has 6 line and 5 push falls under
  `measured`; on 64 seeds one draw differs). The cause of the difference was not looked into.
- So the gate's "push ≤ 2" counts the line falls twice, and no card grades a shove that matters. Code read, not
  changed.

**Velocity kicks** (`kickprobe.py`, `measured`, the training's kick model at p 0.02 per tick, about 11 kicks in
11 s; falls of 32):

| subject | 0.03–0.3 m/s, at 0.12 m/s | 0.03–0.3, at 0.24 | 0.06–0.6, at 0.12 | 0.06–0.6, at 0.24 |
|---|---|---|---|---|
| R3 d0 / d1 / d2 (trained with 0.06–0.6) | **7 / 8 / 6** | 10 (d0) | 28 / 28 / 27 | 30 (d0) |
| R4 d0 / d1 / d2 (no kicks) | 10 / 10 / 12 | 17 / – / 20 | 29 / 30 / 30 | 32 / – / 29 |
| reference + feedback, zero action (v1 = v3 here) | 13 | 13 | 30 | 30 |

- **Kicks in training buy robustness to moderate kicks.**
  - At 0.12 m/s: R3 21 of 96, R4 32 of 96, the bare reference 13 of 32.
  - At 0.24 m/s: R4 falls more often than the bare reference (17–20 against 13); R3 falls 10.
- **0.06–0.6 at this rate is unsurvivable for every subject** (27–32 of 32), including R3, which trained on it
  at p 0.01. Most of those kicks are past what any of these gaits can catch. That matches §13.3: the zero action
  falls 60 of 64 in R3's own training env.

#### 17.1.4 Where the misses are (`fails.py`, `roomcat.py`, `wallsurv.py`)

- **R3 `lab_wander`** is the only gate miss.
  - Under `measured`, 8 of its 11 falls are backward within 1.5 s of a wall or furniture contact: seeds 7
    (`we8`), 207 (`wn5` / `f8`) and 507 (`f9` / `f7`), in all students alike. The other 3 are forward, on seed
    707, with no contact.
  - Under `off`: 9 wall falls (seeds 7, 207, and 407 on the furniture `f4`) and 2 on 707.
  - That is the failure v3's arm reaction removes (wander 16 → 8 of 32 at zero action).
- **R3 `lab_cables`:** 4 of 5 falls (`measured`) come after touching the cable, mixed in direction. That is
  better than R1's forward trips.
- **R3 `lab_route`:** 3 falls, all seed 707, late (25–44 s).
- **R4's open floor:** seed 707 falls on line, steps L/R and push in all three students on both chains (12 of
  12 each), 11 of 12 sideways under `measured` (8 of 12 under `off`), at 3.5–4.9 s. 707 is also the one probe
  fall (1 of 8 at each speed, all students but d2 at 0.12 `off`) and the route falls (early, 3.5–6.1 s).
  - R3 under `off` does not fall on 707 on the open floor. Under `measured` it falls on 707 on 1 of 3 students
    per card (steps R 2), forward, at 4–6 s.
  - The 707 lean is the same in both arms (R3 6.2–7.1°, R4 7.2–8.2°; the reference 1.1°). The lean alone does
    not decide the fall.
- **R4 `lab_wander` under `measured`:** 17 falls.
  - 13 come within 1.5 s of a contact (10 backward), on seeds 7, 107, 207, 407, 507, 607 and 707.
  - 4 come forward with no contact, at 5.6–6.6 s, on seeds 107 and 407: an onset-type fall on wander's slow
    draws.
- **R4 `lab_cables`:** 6 falls after touching the cable, 5 of them forward trips 0.8–1.3 s after the last cable
  contact (seeds 307, 507), and 3 on 707 against the furniture `f10`.

### 17.2 R3C: R3 plus `--w-residual 1.0` (seed 84; graded 10:45–10:50)

**Answer: the residual cost did not shrink the residual, and the arm is worse than R3 on falls but walks
further.**
- **Gate.** b1r 0 of 3 on both chains: every student misses `lab_wander` only (upright 4 of 8 `off`, 5 of 8
  `measured`). It beats the reference + feedback in 0 of 3 under `off` (travel at 0.18 / 0.24 m/s) and **3 of 3
  under `measured`**.
- **Falls: 26 → 31 of 192**, against R3's 18 → 24.
  - The difference is seed 707 on the open floor. It is back in all three students on `line_1m` and `push`, and
    in 1–3 of 3 on the steps (`measured`: line 3, steps 2 / 3, push 3).
  - R3 had kept 707 up on the open floor.
- **The residual is the same size as R3's:** mean |a| 0.13 of the authority, no sample ≥ 0.8. The std ends at
  0.083 (R3 0.085). Measured on the referee, mean(a²) is 0.029 for R3C d0 and 0.028 for R3 d0. So W = 1.0 costs
  about 0.03 per step, ~0.5 % of the 5.5 income. That is too little to move a residual that the clean start
  already kept this small (§13.6 estimated 0.15–0.25 from R1's residual).
- **What it gained.**
  - Travel: 1.06 / 1.15 / 1.19 m in range under `measured` (R3 0.95 / 1.10 / 1.11).
  - `lab_route`: 2 falls of 24 (R3 3).
  - Room passes 53 of 72 (R3 51).
- **What it lost.**
  - The onset lean grew: 7.0° median, 7.7–8.7° on 707 (R3 5.0°; 6.4–7.1° on 707).
  - 74 % of falls are forward (R3 50 %).
- **Kicks** (0.03–0.3 at 0.12 m/s, 32 seeds): 7 / 6 / 6, as R3's 7 / 8 / 6. The kick robustness is the kicks',
  not the cost's.
- **The wall.** Under `measured`, 6 of 9 `lab_wander` falls are backward within 1.5 s of a contact (seeds 207,
  407, 607), and 3 are seed 707's forward onset fall. 14 of 20 touching episodes survive (R3 12 of 20).

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r3c_labc d0 | off | 1 | 1 / 1 | 0 | 1 | 4 (4) | 0 (8) | 1 (7) | 9 | 19 | 56 % | 1.64 | 1.07 / 1.17 / 1.19 (0/1/1) | 7.3 / 5.8 / 8.6° | 0.13, 0 % | no: wander | no: travel |
| r3c_labc d0 | measured | 1 | 0 / 1 | 0 | 1 | 3 (5) | 0 (8) | 3 (5) | 9 | 18 | 78 % | 1.42 | 1.07 / 1.13 / 1.16 (0/0/1) | 7.0 / 5.5 / 8.3° | 0.13, 0 % | no: wander | **yes** |
| r3c_labc d1 | off | 1 | 1 / 0 | 0 | 1 | 4 (4) | 0 (8) | 2 (6) | 9 | 18 | 44 % | 1.57 | 1.07 / 1.19 / 1.23 (0/1/1) | 7.0 / 5.2 / 8.1° | 0.13, 0 % | no: wander | no: travel |
| r3c_labc d1 | measured | 1 | 1 / 1 | 0 | 1 | 3 (5) | 1 (7) | 3 (5) | 11 | 17 | 64 % | 1.42 | 1.07 / 1.14 / 1.17 (0/1/1) | 6.5 / 4.9 / 7.7° | 0.13, 0 % | no: wander | **yes** |
| r3c_labc d2 | off | 1 | 0 / 0 | 0 | 1 | 4 (4) | 0 (8) | 2 (6) | 8 | 18 | 50 % | 1.62 | 1.06 / 1.17 / 1.21 (0/1/0) | 8.4 / 6.6 / 9.2° | 0.13, 0 % | no: wander | no: travel |
| r3c_labc d2 | measured | 2 | 1 / 1 | 0 | 1 | 3 (5) | 1 (7) | 2 (6) | 11 | 18 | 82 % | 1.47 | 1.05 / 1.19 / 1.23 (0/1/0) | 7.6 / 6.0 / 8.7° | 0.13, 0 % | no: wander | **yes** |

| arm (students) | chain | walking falls of 192 | b1r gate | card terms | beats ref + fb | lean median | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls |
|---|---|---|---|---|---|---|---|---|---|
| R3C (3) | off | 26 | 0 | 0 | 0 | 7.3° | 1.07 / 1.18 / 1.21 | 55 | 3 / 2 / 1 / 3 / 12 / 0 / 5 |
| R3C (3) | measured | 31 | 0 | 0 | **3** | 7.0° | 1.06 / 1.15 / 1.19 | 53 | 4 / 2 / 3 / 3 / 9 / 2 / 8 |
| R3 (3; 17.1) | off / measured | 18 / 24 | 0 / 0 | 0 / 0 | 0 / 1 | 5.0 / 5.0° | 0.99 / 1.14 / 1.11; 0.95 / 1.10 / 1.11 | 54 / 51 | 0 / 0 / 0 / 0 / 11 / 1 / 6; 1 / 1 / 2 / 1 / 11 / 3 / 5 |

Teacher `r3c_labc`:
- training-eval episode 349 steps at 303M (299–351 over evals 2–12), reward per step 5.45;
- walking falls 6 / 9 (`off` / `measured`), room passes 20 / 18;
- in range 1.06 / 1.13 / 1.13 and 1.07 / 1.15 / 1.20 m, lean 9.1 / 6.5 / 9.2° (`off`).

### 17.3 R4K: R4 continued with kicks 0.03–0.3 (graded 11:42–11:50)

**The run.** `robot_v9_walk_r4k_labc`: `--init-from robot_v9_walk_r4_labc`, kicks 0.03–0.3, 300M more steps
(600M in all), seed 84. The flags are otherwise R4's. It has the three stock distils.

**Answer: the best open floor of any arm, but it meets two of the four terms 17.1 set for preferring 0.03–0.3.**
- **Gate.** b1r 0 of 3 on both chains: `lab_wander` upright 4–5 of 8 is the only miss. It beats the reference +
  feedback in 0 of 3 under `off` (travel) and 3 of 3 under `measured`.
- **Falls: 24 → 24 of 192.** Under `measured` there is not one open-floor fall in three students (line, steps,
  push: 0). Under `off` there are 3, all on `walk_steps`, all seed 707.
- **The onset lean is nearly the reference's:** 2.3° median, 4.0–4.4° on 707 (R4 5.1°, R3 5.0°, the reference
  1.4°). The residual is the largest of the clean-start arms: mean |a| 0.18, still no sample at 0.8.
- **17.1's terms for preferring 0.03–0.3** (all under `measured`):
  - walking falls ≤ ~24 of 192: **met** (24);
  - seed 707's open-floor falls gone: **met** (0);
  - 0.03–0.3 kick falls at 0.12 m/s ≤ ~7 of 32: **not met**. It falls 10 / 11 / 11, between R4's 10–12 and R3's
    6–8, and 15 of 32 at 0.24 m/s (R3 10, R4 17, the reference 13).
  - travel ≥ 1.05 m at 0.12 m/s: **not met**, 1.00 (0.97–1.03). It is 1.22 / 1.23 at 0.18 / 0.24, above R3 and
    R3C.
- **On 32 seeds (d0, `measured`): 43 of 160** (R3 d0 39, the v1 reference + feedback 44, v3 35).
  - Line / push 2 / 2: the fewest of any subject.
  - `lab_wander` 19: the most, with 29 episodes touching the world and 18 of them falling.
  - Route 6, cables 14.
- **Where it fails** (`measured`):
  - `lab_wander`: 10 of 13 falls are backward within 1.5 s of a wall contact (seeds 7, 207, 407, 507), and 3 are
    707.
  - The cables: 5 after the cable (seeds 7, 507), 3 on 707 at the furniture.
  - The route: 3, all on 707, early (3.3 s).
- **What it says about the kick range.** Kicks put back on after a no-kick start recover R3's falls and remove
  the 707 open-floor fall. They keep most of R4's travel and give the smallest lean of any arm. But at 0.03–0.3
  they buy less kick robustness than training on 0.06–0.6 from the start. It is a continuation at 600M, so it
  does not separate the range from the history.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r4k_labc d0 | off | 0 | 1 / 0 | 0 | 0 | 3 (5) | 1 (7) | 3 (5) | 8 | 17 | 50 % | 1.51 | 1.05 / 1.17 / 1.22 (1/1/1) | 2.4 / 1.4 / 4.8° | 0.19, 0 % | no: wander | no: travel |
| r4k_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 4 (4) | 1 (7) | 3 (5) | 8 | 16 | 50 % | 1.35 | 0.99 / 1.24 / 1.24 (0/1/1) | 2.2 / 1.4 / 4.0° | 0.18, 0 % | no: wander | **yes** |
| r4k_labc d1 | off | 0 | 1 / 1 | 0 | 0 | 4 (4) | 1 (7) | 2 (6) | 9 | 17 | 56 % | 1.52 | 1.02 / 1.00 / 1.20 (1/1/1) | 2.4 / 1.4 / 4.9° | 0.19, 0 % | no: wander | no: travel |
| r4k_labc d1 | measured | 0 | 0 / 0 | 0 | 0 | 5 (3) | 1 (7) | 2 (6) | 8 | 16 | 38 % | 1.43 | 1.03 / 1.19 / 1.22 (1/1/1) | 2.4 / 1.4 / 4.4° | 0.18, 0 % | no: wander | **yes** |
| r4k_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 4 (4) | 1 (7) | 2 (6) | 7 | 17 | 29 % | 1.57 | 0.98 / 1.19 / 1.17 (0/1/1) | 2.3 / 1.6 / 4.7° | 0.18, 0 % | no: wander | no: travel |
| r4k_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 4 (4) | 1 (7) | 3 (5) | 8 | 16 | 25 % | 1.51 | 0.97 / 1.24 / 1.22 (0/1/1) | 2.3 / 1.5 / 4.0° | 0.18, 0 % | no: wander | **yes** |

| arm (students) | chain | walking falls of 192 | b1r gate | card terms | beats ref + fb | lean median | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | 0.03–0.3 kick falls at 0.12, of 96 |
|---|---|---|---|---|---|---|---|---|---|---|
| R4K (3) | off | 24 | 0 | 0 | 0 | 2.4° | 1.02 / 1.12 / 1.20 | 51 | 0 / 2 / 1 / 0 / 11 / 3 / 7 | |
| R4K (3) | measured | 24 | 0 | 0 | **3** | 2.3° | 1.00 / 1.22 / 1.23 | 48 | 0 / 0 / 0 / 0 / 13 / 3 / 8 | 32 |
| R4 (3; 17.1) | measured | 41 | 0 | 0 | 1 | 5.1° | 1.07 / 1.30 / 1.31 | 43 | 3 / 3 / 3 / 3 / 17 / 3 / 9 | 32 |
| R3 (3; 17.1) | measured | 24 | 0 | 0 | 1 | 5.0° | 0.95 / 1.10 / 1.11 | 51 | 1 / 1 / 2 / 1 / 11 / 3 / 5 | 21 |

Teacher `r4k_labc`:
- training-eval episode 450 of 500 steps (419–459), reward per step 6.07;
- walking falls 9 / 8 (`off` / `measured`), room passes 16 / 16;
- in range 1.04 / 1.14 / 1.21 and 1.05 / 1.15 / 1.17 m, lean 2.8 / 1.6 / 5.2° (`off`).

### 17.4 Arm summary (R3, R4, R3C, R4K, with the earlier arms and R6)

The R3 replicates (`r3_labc_s1`, `_s2`) and the R4 replicates were dropped from the queue, superseded by R6
(§18). So R3 is one seed of three students, not nine.

| arm | students | b1r gate off → measured | walking falls off → measured | of | beats ref + fb off / measured |
|---|---|---|---|---|---|
| R1 (§12) | 9 | 0 of 9 | 154 → 168 | 576 | |
| R1F (§12) | 9 | 0 of 9 | 154 → 141 | 576 | |
| R2A (§14) | 3 | 0 of 3 | 50 → 37 | 192 | |
| b1 | | 2 → 0 | 130 → 119 | | |
| V4 | | 0 | 106 → 84 | | |
| reference + feedback, zero action | | | 99 → 108 | | |
| v3, zero action (§16, 18.1) | per subject | PASS / PASS | 6 → 9 per subject | 64 per subject | room passes 17 |
| R3 (17.1) | 3 | 0 → 0 | 18 → 24 | 192 | 0 / 1 |
| R4, no kicks (17.1) | 3 | 1 → 0 | 32 → 41 | 192 | 3 / 1 |
| R3C, + w-residual 1.0 (17.2) | 3 | 0 → 0 | 26 → 31 | 192 | 0 / 3 |
| R4K, R4 + kicks 0.03–0.3 (17.3) | 3 | 0 → 0 | 24 → 24 | 192 | 0 / 3 |
| **R6, R3 on v3 (18.4)** | **9** | **9 → 9** | **21 → 42** | **576** | 3 / **8** |

**Verdict lines:**
- **R3:** fails the gate on `lab_wander` on both chains. It beats ref + fb once. Kicks in training buy
  0.03–0.3 kick robustness (7 / 8 / 6 of 32 against 13).
- **R4:** without kicks it walks farther but falls more (41 under `measured`). Seed 707 falls on every open
  card, and the kick probe falls 10–12.
- **R3C:** the residual price does not help: 31 falls and a 7.0° lean.
- **R4K:** kicks added late remove the open-floor falls under `measured`, but not the wander falls (13). The kick
  probe is 10–11.
- **Where the remaining misses are:** for every v1 arm, `lab_wander` (11–17 falls of 24 per arm). The v1
  reference has no wall reaction. That is what R6 fixed (§18: wander 2–5 falls of 24 per family).

**Ranked recommendation for the v1 arms:**
1. **None of them goes forward.** R6 (§18) supersedes them all: 9 of 9 on the gate under both chains, against 0
   for every v1 arm under `measured`.
2. **Keep the stage-1 kick answer** (17.1): train with kicks; 0.06–0.6 from a clean start. R4K did not meet its
   terms, and R6K (18.5) confirms 0.03–0.3 does not beat 0.06–0.6 on the v3 controller either.
3. **Keep the `push_gauntlet` caveat** (17.1.3): the card is line_1m run 14 s, not a shove test, until the referee
   is fixed.

## 18. R6: the R3 recipe on the v3 controller (graded 2026-12-23, as the runs arrived)

**The arm.** `robot_v9_walk_r6_labc` (seed 84), `_s1`, `_s2` are R3's flag line with only `--walk-ref analytic3`
changed:
- feedback on, residual 0.15, kicks 0.06–0.6, the clean start `--policy-zero-init --policy-init-std 0.15`;
- 300M steps on the lab world, `BRANCH=sim/walk-v9-ref2`;
- each with three stock distils.

The config carries `walk_ref: analytic3`. The question: does a trained residual on top of v3 (the arm-deflection
wall reaction, §16) pass the gate, and does it fight or help that reaction?

### 18.1 Seed 84 (graded 12:33–12:50)

**Answer.**
- **Gate: 3 of 3 students pass the b1r gate on both chains.** This is the first R arm to pass under `measured`.
  - Two of three (d1, d2) also beat the zero-action reference + feedback under `measured`, so two full passes.
  - Under `off` none beats it. Every student is 0.01–0.04 m short of 1.26 m at 0.24 m/s; every other term is
    met.
  - The zero-action v3 has the same travel and fewer room passes (17), so "beats v3" gives the same counts.
- **Walking falls: 4 → 13 of 192** (`off` → `measured`). The fewest of any arm: R3 18 → 24, R4K 24 → 24, the
  zero-action v3 6 / 9 per subject.
- **`lab_wander`:** 0 falls of 24 under `off` and 2 under `measured`. Every episode that touches the world
  survives (22 of 22, 19 of 19). The 2 falls are seed 707's forward onset fall, with no contact.
- **On 32 seeds (`measured`) the residual now beats the analytic baseline it sits on.**
  - R6 d1 falls 20 and d0 22 of 160 episodes on the five cards. The zero-action v3 falls 35, R3 d0 39, and the
    v1 reference + feedback 44.
  - The gain is in the room: wander 2 against v3's 8, route 2–4 against 9, cables 8 against 10.
  - Line and push are level (4 / 4 each).
- **The reaction runs as designed; the residual neither fights it nor drives it.**
  - It fires as often as at zero action.
  - The commanded turn is achieved as well (0.31–0.34 rad/s against v3's 0.30, for a 0.5 command).
  - The back-off is about a third slower (−0.028 to −0.031 m/s against −0.045; the command is −0.05).
  - The residual's size does not change while the reaction is engaged (|a| 0.19–0.20 engaged and not).
  - What changes is the outcome: 26–28 of 28–29 touching wander episodes survive, against v3's 18 of 25. The
    residual makes the robot survive the impact that §16.4 found the reaction alone could not.
- **Kicks** (0.03–0.3): 6 / 4 / 7 of 32 at 0.12 m/s and 8 at 0.24 (d0, d1). That is the best of any subject (R3 6–8
  and 10, the zero action 13 and 13). At 0.06–0.6: 26–27, unsurvivable as for everything else.
- **What is left:**
  - seed 707 on line / push (3 of 3 students under `measured`, forward, 3.5–6.7 s; 1 under `off`);
  - cable trips on 507 and 707 (5 under `measured`, forward, 0.3–0.9 s after the cable contact);
  - the onset lean (6.0° median; R3 5.0°, v3 1.4°).

**Zero-action check** (R6's config, the policy replaced by 0): the referee builds v3 from the config.
- §16.5's v3 columns are reproduced card for card on both chains:
  - `off`: line 0, steps 0 / 0, push 0, wander upright 7, route 8, cables 4 falls (2 passes), turn 1;
  - `measured`: 1, 1 / 0, 1, 7, 7, 3 (3), 1;
  - in range 1.00 / 1.26 / 1.26 and 0.90 / 1.09 / 1.09 m.
  - Gate PASS on both, as §16.5.
- The 32-seed zero action reproduces §16's `h.py` numbers and 17.1's `--walk-ref-replay analytic3`: line 4,
  push 4, wander 8, route 9, cables 10.
- The zero action under kicks equals §16's (13 / 13 / 30 of 32).

**Method.** As 17.1.1: 8 seeds, both chains, `--trace`, probe, `REFSET=fb`, the 0.03–0.3 kick probe.
- `grade.py RXDIR=` logs, read-only, at every control tick of the lab scenarios:
  - the v3 reaction's level h, timer and turn side (`env._wref[14:17]`);
  - the base's forward speed along its heading and its yaw rate;
  - the action.
- **`rxsum.py`** counts from those logs:
  - fires (any rise of the timer);
  - falls within 3 s of a fire;
  - the achieved back-off speed (h > 0.5, timer > 1.6 s) and turn rate signed by the turn side (h > 0.5, timer
    0.1–1.4 s);
  - mean |a| engaged against not.
- Touches are the wrapper's world-contact log.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6_labc d0 | off | 1 | 0 / 0 | 0 | 1 | 0 (8) | 0 (8) | 1 (7) | 3 | 23 | 100 % | 1.56 | 1.05 / 1.26 / 1.22 (0/0/0) | 7.1 / 5.5 / 9.0° | 0.16, 0 % | **PASS** | no: travel |
| r6_labc d0 | measured | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 2 (6) | 5 | 21 | 100 % | 1.35 | 1.05 / 1.15 / 1.07 (0/0/0) | 6.9 / 5.3 / 8.5° | 0.16, 0 % | **PASS** | no: travel |
| r6_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 100 % | 1.56 | 1.04 / 1.27 / 1.25 (0/0/0) | 6.1 / 4.5 / 7.4° | 0.16, 0 % | **PASS** | no: travel |
| **r6_labc d1** | **measured** | 1 | 0 / 0 | 0 | 1 | 0 (8) | 0 (8) | 1 (7) | **3** | 23 | 67 % | 1.38 | 1.05 / 1.23 / 1.17 (0/0/0) | 6.0 / 4.4 / 7.5° | 0.16, 0 % | **PASS** | **yes** |
| r6_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 0 (7) | 0 | 23 | – | 1.54 | 1.06 / 1.26 / 1.23 (0/0/0) | 5.9 / 4.5 / 7.6° | 0.16, 0 % | **PASS** | no: travel |
| **r6_labc d2** | **measured** | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 2 (6) | 5 | 21 | 100 % | 1.38 | 1.04 / 1.15 / 1.09 (0/0/0) | 5.8 / 4.3 / 7.5° | 0.16, 0 % | **PASS** | **yes** |

(d2 `off`, cables: 0 falls and 7 passes of 8; one episode neither fell nor crossed.)

| arm (students) | chain | walking falls of 192 | b1r gate | card terms | beats ref + fb | both | lean median | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a (rad) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R6 (3)** | off | **4** | **3** | 3 | 0 | 0 | 6.1° | 1.05 / 1.26 / 1.23 | 69 | 1 / 0 / 0 / 1 / 0 / 0 / 2 | 0.16 (0.024) |
| **R6 (3)** | measured | **13** | **3** | 3 | **2** | **2** | 6.0° | 1.05 / 1.18 / 1.11 | 65 | 3 / 0 / 0 / 3 / 2 / 0 / 5 | 0.16 (0.024) |
| R3 (3; 17.1) | off / measured | 18 / 24 | 0 / 0 | 0 / 0 | 0 / 1 | 0 / 0 | 5.0 / 5.0° | 0.99 / 1.14 / 1.11; 0.95 / 1.10 / 1.11 | 54 / 51 | 0 / 0 / 0 / 0 / 11 / 1 / 6; 1 / 1 / 2 / 1 / 11 / 3 / 5 | 0.13 (0.020) |
| v3 zero action (per subject) | off / measured | 6 / 9 | PASS / PASS | | – | – | 1.1 / 1.4° | 1.00 / 1.26 / 1.26; 0.90 / 1.09 / 1.09 | 17 / 17 | 0 / 0 / 0 / 0 / 1 / 0 / 4; 1 / 1 / 0 / 1 / 1 / 1 / 3 | 0 |

**32 seeds, `measured`** (falls of 32, passes in brackets; seeds 100 i + 7, i < 32):

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell |
|---|---|---|---|---|---|---|---|
| **R6 d1** | 4 (7) | 4 (0) | **2** (30) | **2** (30) | 8 (24) | **20** | 28 / 2 |
| R6 d0 | 4 (5) | 4 (0) | **2** (30) | 4 (28) | 8 (22) | 22 | 29 / 1 |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7 |
| R3 d0 (17.1) | 4 (0) | 4 (0) | 15 (17) | 4 (28) | 12 (19) | 39 | 26 / 14 |
| v1 reference + feedback, zero action (17.1) | 4 (10) | 4 (0) | 16 (16) | 9 (23) | 11 (19) | 44 | – |

- **R6 d1's line / push falls** are seeds 707, 2307, 2607 and 2907, R3 d0's draws but 707 for 2407. v3's are
  107, 1807, 2307 and 2607.
- **The room gain** is the residual's on top of the reaction. On the same 32 seeds, wander falls go 16 (v1) → 8
  (v3) → 2 (R6). R3, the same residual training without the reaction, got 15.

**The wall reaction with and without the residual** (`lab_wander`, `measured`; the 8-seed rows are per student):

| subject | wander falls | touching episodes: survived / touched | episodes with a reaction | fires | falls ≤ 3 s after a fire | back-off speed, m/s (command −0.05) | turn rate × side, rad/s (command 0.5) | mean abs a engaged / not |
|---|---|---|---|---|---|---|---|---|
| R6 d0, 32 seeds | 2 / 32 | 28 / 29 | 26 | 59 | 2 | −0.031 | +0.31 | 0.198 / 0.192 |
| R6 d1, 32 seeds | 2 / 32 | 26 / 28 | 23 | 58 | 1 | −0.028 | +0.34 | 0.194 / 0.192 |
| v3 zero action, 32 seeds | 8 / 32 | 18 / 25 | 19 | 60 | 5 | −0.045 | +0.30 | – |
| R6 d0 / d1 / d2, 8 seeds | 1 / 0 / 1 | 6/6, 7/7, 6/6 | 5 / 4 / 4 | 13 / 14 / 12 | 1 / 0 / 0 | −0.036 / −0.035 / −0.029 | +0.26 / +0.31 / +0.28 | 0.19–0.20 / 0.19 |
| v3 zero action, 8 seeds | 1 / 8 | 6 / 6 | 5 | 21 | 0 | −0.018 | +0.26 | – |

- **The residual does not suppress the reaction.**
  - On 32 seeds it fires as often as the zero action does (58–59 against 60), in more episodes (23–26 against
    19), because more robots are still walking.
  - On 8 seeds it fires less (12–14 against 21). v3's seed 207 alone re-fires 7 times along one wall.
  - The turn is achieved at least as well. A residual that fought the reaction would show
  fewer completed turns or a reversed back-off. Neither is seen.
- **It does slow the back-off** by about a third on 32 seeds. In the cables, where the reaction fires 14–16
  times on a trip, the back-off is near zero (−0.017 / +0.003 m/s; v3 +0.014). So the policy partly holds its
  ground rather than stepping back.
- **The residual is not reacting to the reaction:** its |a| is the same engaged and not.
- **Read with care:** "survived" counts episodes. One contact episode can contain several fires. The 8-seed v3
  row's back-off speed rests on 5 episodes.

**Kicks** (`kickprobe.py`, `measured`; falls of 32):

| subject | 0.03–0.3 at 0.12 m/s | 0.03–0.3 at 0.24 | 0.06–0.6 at 0.12 |
|---|---|---|---|
| R6 d0 / d1 / d2 | **6 / 4 / 7** | 8 / 8 (d0, d1) | 27 / 26 (d0, d1) |
| R3 d0 / d1 / d2 | 7 / 8 / 6 | 10 (d0) | 28 / 28 / 27 |
| v3 zero action | 13 | 13 | 30 |

**Teacher** `r6_labc`:
- training-eval episode 327 steps at 303M (first eval 327, range 300–360), reward per step 5.47;
- `policy_dist_mean_std` 0.130 at 28M → 0.087;
- walking falls 2 / 4 (`off` / `measured`), wander upright 8, route 8 (`off`), room passes 21 / 21;
- in range 1.04 / 1.23 / 1.13 and 1.05 / 1.19 / 1.10 m, lean 6.7 / 5.2 / 8.1° (`off`);
- b1r gate PASS on both chains.

**Verdict, seed 84: R6 passes.** The b1r gate is 3 of 3 on both chains. Two of three students also beat the
reference + feedback under `measured`. On 32 seeds R6 halves v3's falls (20–22 against 35 of 160) and is the
first trained residual to beat the analytic baseline it sits on. One seed: `_s1` and `_s2` decide whether it is
the recipe.

### 18.2 Seed 85 (`robot_v9_walk_r6_labc_s1`; graded 13:33–13:40)

**It replicates.**
- **Gate.** The b1r gate is 3 of 3 on both chains. Beats the reference + feedback: 2 of 3 under `off` (d0 is 0.01 m
  short at 0.24 m/s) and **3 of 3 under `measured`**. Full passes: 2 (`off`) and 3 (`measured`) of 3.
- **Walking falls: 7 → 16 of 192.** Seed 84 had 4 → 13.
- **`lab_wander`:** 3 / 2 falls of 24. Every touching episode survives under `measured` (20 of 20); 20 of 21
  under `off`. The 2 `measured` falls are seed 707's forward fall, with no contact.
- **The rest:**
  - `lab_cables` is the main miss: 8 falls under `measured`, 6 of them after touching the cable, on five
    different seeds.
  - Seed 707 falls on line, steps L and push in 2 of 3 students (5–6 s).
- **The lean is larger than seed 84's:** 9.0° median, 10.1–11.1° on 707 (seed 84 6.0°). The residual is smaller
  (|a| 0.14).
- **Kicks** (0.03–0.3 at 0.12 m/s): 8 / 8 / 8 of 32 (seed 84: 6 / 4 / 7; the zero action 13).
- **The reaction.** It fires 14–17 times per student on 8 seeds (`measured`). The achieved back-off is slower
  than seed 84's (−0.016 to −0.026 m/s) and so is the turn (0.13–0.25 rad/s). |a| is again unchanged while
  engaged (0.166 against 0.160). Seed 85's residual damps the reaction's motion more than seed 84's, with no
  wall fall.

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6_labc_s1 d0 | off | 0 | 0 / 0 | 0 | 1 | 2 (6) | 0 (8) | 1 (7) | 4 | 21 | 0 % | 1.55 | 1.05 / 1.27 / 1.25 (0/0/0) | 9.6 / 8.0 / 11.1° | 0.14, 0 % | **PASS** | no: travel |
| r6_labc_s1 d0 | measured | 0 | 1 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (4) | 4 | 19 | 50 % | 1.36 | 1.01 / 1.22 / 1.22 (0/0/0) | 9.6 / 7.8 / 10.9° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s1 d1 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 0 % | 1.41 | 1.05 / 1.27 / 1.27 (0/0/0) | 9.5 / 7.4 / 10.4° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s1 d1 | measured | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 5 (3) | 8 | 18 | 75 % | 1.33 | 1.00 / 1.23 / 1.24 (0/0/0) | 8.9 / 7.1 / 10.2° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s1 d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 100 % | 1.55 | 1.06 / 1.29 / 1.28 (0/0/0) | 9.6 / 7.3 / 10.7° | 0.14, 0 % | **PASS** | **yes** |
| **r6_labc_s1 d2** | **measured** | 1 | 1 / 0 | 0 | 1 | 0 (8) | 0 (8) | 1 (7) | 4 | 23 | 50 % | 1.41 | 1.02 / 1.25 / 1.16 (0/0/1) | 9.0 / 7.1 / 10.1° | 0.14, 0 % | **PASS** | **yes** |

(The forward share counts falls with a trace: under `off`, d0 and d1's only falls are "side" or "back".)

| family | chain | walking falls of 192 | b1r gate | beats ref + fb | both | lean median | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls |
|---|---|---|---|---|---|---|---|---|---|
| R6 seed 85 | off | 7 | 3 | 2 | 2 | 9.6° | 1.05 / 1.28 / 1.27 | 66 | 0 / 0 / 0 / 1 / 3 / 0 / 3 |
| R6 seed 85 | measured | 16 | 3 | 3 | 3 | 9.0° | 1.01 / 1.23 / 1.21 | 60 | 2 / 2 / 0 / 2 / 2 / 0 / 8 |
| R6 seed 84 (18.1) | off / measured | 4 / 13 | 3 / 3 | 0 / 2 | 0 / 2 | 6.1 / 6.0° | 1.05 / 1.26 / 1.23; 1.05 / 1.18 / 1.11 | 69 / 65 | |

Teacher `r6_labc_s1`:
- training-eval episode 332 at 303M (305–380), reward per step 5.30;
- walking falls 6 / 7, wander upright 7, route 8 (`off`), room passes 22 / 19;
- in range 1.04 / 1.29 / 1.27 and 1.00 / 1.22 / 1.07 m, lean 8.9 / 7.5 / 10.1°.

### 18.3 Seed 86 (`robot_v9_walk_r6_labc_s2`; graded 14:31–14:40)

**It replicates again.**
- **Gate.** The b1r gate is 3 of 3 on both chains. Beats the reference + feedback: 1 of 3 under `off` (d1, d2 a
  little short at 0.18 m/s) and **3 of 3 under `measured`**.
- **Walking falls: 10 → 13 of 192.**
- **The open floor:** no fall under `off` and one under `measured` (seed 707 on `line_1m` at 10.6 s, not at the
  onset).
- **Travel is the highest of any arm:** 1.10 / 1.28 / 1.32 m in range under `measured`.
- **`lab_wander`:** 2 / 5 falls of 24. This is the one family where the wall still costs something: under
  `measured` 3 falls come within 1.5 s of a contact (seeds 7 and 707, backward), and 19 of 23 touching episodes
  survive.
- **The cables:** 5 falls after the cable under `measured` (seeds 207, 507, 707).
- **The lean:** 6.8° median, 8.3–9.7° on 707.
- **Kicks:** 8 / 8 / 8 of 32 at 0.12 m/s.
- **The reaction.** It fires 18–29 times per student on 8 seeds (`measured`). The back-off is −0.016 to −0.042
  m/s and the turn 0.21–0.24 rad/s. |a| is unchanged while engaged (0.15–0.16 against 0.17).

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6_labc_s2 d0 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 1 (7) | 3 (5) | 5 | 19 | 60 % | 1.55 | 1.12 / 1.27 / 1.27 (0/0/0) | 8.2 / 5.9 / 10.2° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s2 d0 | measured | 1 | 0 / 0 | 0 | 0 | 2 (6) | 1 (7) | 2 (6) | 6 | 19 | 50 % | 1.46 | 1.11 / 1.33 / 1.32 (0/0/0) | 7.9 / 5.9 / 9.7° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s2 d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 1 (7) | 1 (7) | 2 | 22 | 100 % | 1.47 | 1.12 / 1.25 / 1.29 (0/0/0) | 6.9 / 5.4 / 8.6° | 0.14, 0 % | **PASS** | no: travel |
| r6_labc_s2 d1 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 1 (7) | 2 (5) | 4 | 19 | 50 % | 1.43 | 1.09 / 1.32 / 1.33 (0/0/0) | 6.6 / 5.0 / 8.3° | 0.14, 0 % | **PASS** | **yes** |
| r6_labc_s2 d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (6) | 3 | 21 | 33 % | 1.54 | 1.10 / 1.21 / 1.28 (0/1/0) | 7.3 / 5.1 / 8.6° | 0.14, 0 % | **PASS** | no: travel |
| **r6_labc_s2 d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | 3 | 21 | 67 % | 1.44 | 1.09 / 1.19 / 1.30 (0/1/0) | 6.8 / 5.2 / 8.6° | 0.14, 0 % | **PASS** | **yes** |

Teacher `r6_labc_s2`:
- training-eval episode 325 at 303M (293–367), reward per step 5.48;
- walking falls 2 / 4, wander upright 7, route 8 (`off`), room passes 22 / 20;
- in range 1.10 / 1.32 / 1.30 and 1.10 / 1.25 / 1.33 m, lean 6.7 / 4.4 / 8.7°.

### 18.4 R6 arm verdict (nine students, three seeds)

**Verdict: R6 is held.**
- **The b1r gate is 9 of 9 on both chains.**
- **Beats the zero-action v3 / reference + feedback: 3 of 9 under `off` and 8 of 9 under `measured`.**
  - The two baselines have the same travel. v3's room term (> 17) is met by every student.
  - Every miss is the in-range travel term, 0.01–0.05 m short at 0.18 or 0.24 m/s.
  - So 8 of 9 students are full passes under `measured`, the chain that decides.
- **Walking falls: 21 → 42 of 576** (`off` → `measured`), 2.3 / 4.7 per student. Every earlier arm had 11–17
  per student; the zero-action v3 has 6 / 9 per subject.
- **On 64 seeds the margin is real.** The three seeds' best students fall 38 / 49 / 59 of 320 card episodes
  under `measured`, against v3's 64, and 38 / 41 / 47 under `off`, against 58.
- **Where the margin is.**
  - All of the gain is in the room: wander 5–12 against 16, route 6–10 against 18, cables 15–23 against 20.
  - On the open floor R6 is slightly *worse* than v3: line 6–9 against 5 under `measured`, 4–5 against 3 under
    `off`.

**Arm totals** (per chain):

| arm (students) | chain | walking falls of 576 | per student | b1r gate | beats ref + fb (= beats v3) | both | lean median | in range, mean m | room passes of 216 | line / steps L / steps R / push / wander / route / cables falls | wander: touching episodes survived | 0.03–0.3 kick falls at 0.12, of 288 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R6 (9)** | off | **21** | 2.3 | **9** | 3 | 3 | 7.4° | 1.07 / 1.26 / 1.26 | 197 | 1 / 0 / 0 / 2 / 5 / 2 / 11 | 63 of 65 | |
| **R6 (9)** | measured | **42** | 4.7 | **9** | **8** | **8** | 7.5° | 1.05 / 1.23 / 1.21 | 184 | 6 / 2 / 0 / 5 / 9 / 2 / 18 | 58 of 62 | 65 |
| v3, zero action (per subject) | off / measured | 6 / 9 | 6 / 9 | PASS / PASS | – | – | 1.1 / 1.4° | 1.00 / 1.26 / 1.26; 0.90 / 1.09 / 1.09 | 17 / 17 | | | 13 of 32 |

- **Remaining falls are on two draws.** Under `measured`, seed 707 has 30 of the 42 (line 6, push 5, steps 2,
  wander 7, route 2, cables 8), and the cable trips on 507 / 207 have another 8. Under `off`, 707 has 13 of
  21.
- **The lean is v3 plus 6°** (7.5° median against 1.4°). It does not cost the gate: 707 is the only draw that
  falls on the open floor.
- **Kicks:** 65 of 288 at 0.12 m/s (7.2 per student; R3 7.0; the zero action 13 of 32).

**The 64-seed margin** (best student of each seed by the `measured` grade: seed 84 d1, seed 85 d2, seed 86 d2;
seeds 100 i + 7, i < 64; falls of 64, passes in brackets; probe = falls of 64 and mean travel at 0.12 / 0.18 /
0.24 m/s):

| subject | chain | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | card falls of 320 | probe 0.12 | probe 0.18 | probe 0.24 |
|---|---|---|---|---|---|---|---|---|---|---|
| v3, zero action | measured | 5 (18) | 5 (0) | 16 (48) | 18 (45) | 20 (39) | 64 | 4, 0.90 m | 5, 1.12 | 5, 1.12 |
| R6 seed 84 d1 | measured | 6 (16) | 6 (0) | **5** (59) | **6** (58) | 15 (48) | **38** | 0, 0.98 | 3, 1.17 | 2, 1.14 |
| R6 seed 85 d2 | measured | 7 (7) | 6 (0) | 7 (57) | 10 (54) | 19 (43) | 49 | 2, 0.87 | 3, 1.12 | 5, 1.11 |
| R6 seed 86 d2 | measured | 9 (21) | 7 (0) | 12 (52) | 8 (56) | 23 (37) | 59 | 2, 0.98 | 7, 1.15 | 5, 1.14 |
| v3, zero action | off | 3 (13) | 2 (0) | 16 (48) | 11 (52) | 26 (33) | 58 | 3, 0.94 | 2, 1.16 | 2, 1.16 |
| R6 seed 84 d1 | off | 5 (14) | 4 (0) | 7 (57) | 5 (58) | 17 (43) | **38** | 1, 0.97 | 2, 1.18 | 3, 1.15 |
| R6 seed 85 d2 | off | 4 (6) | 4 (0) | 6 (58) | 10 (54) | 17 (40) | 41 | 1, 0.97 | 3, 1.18 | 3, 1.16 |
| R6 seed 86 d2 | off | 5 (23) | 4 (0) | 12 (52) | 11 (52) | 15 (47) | 47 | 0, 1.00 | 2, 1.18 | 2, 1.16 |

The zero-action v3 rows equal §16's 64-seed samples (wander 16 / 16, route 18 / 11, cables 20 / 26).

**What the margin means for a fresh 8-seed grade** (*estimated*: binomial from the 64-seed rates, terms
independent; line and push are mostly the same draws, so this undercounts their correlation):
- P(line, push ≤ 2 falls; wander ≤ 2 falls; route ≤ 2 non-passes), all four together:

  | subject | `measured` | `off` |
  |---|---|---|
  | R6 seed 84 d1 | 0.89 | 0.90 |
  | R6 seed 85 d2 | 0.78 | 0.84 |
  | R6 seed 86 d2 | 0.67 | 0.68 |
  | the zero-action v3 | 0.39 | 0.58 |

- v3's risk is wander (25 % per episode) and route. R6's is spread thin over the cards: wander 8–19 %, line
  9–14 %, route 9–16 %.
- **The thin term is the travel at 0.12 m/s for seed 85:** 0.87 m on 64 seeds under `measured` against the 0.85
  bar. The other two have 0.98.

**The wall** (64 seeds, `measured`):

| subject | wander falls | touching episodes survived / touched | fires | falls ≤ 3 s after a fire | back-off speed m/s | turn rate × side rad/s | mean abs a engaged / not |
|---|---|---|---|---|---|---|---|
| v3, zero action | 16 | 40 / 55 | 143 | 9 | −0.030 | +0.32 | – |
| R6 seed 84 d1 | 5 | 53 / 58 | 111 | 2 | −0.029 | +0.34 | 0.194 / 0.191 |
| R6 seed 85 d2 | 7 | 46 / 53 | 116 | 3 | −0.020 | +0.29 | 0.165 / 0.160 |
| R6 seed 86 d2 | 12 | 44 / 55 | 141 | 9 | −0.022 | +0.29 | 0.165 / 0.167 |

- **On 64 seeds the residual does not fight the reaction.** The turn is achieved as at zero action (0.29–0.34
  against 0.32 rad/s). The back-off is equal (seed 84) or a third slower (85, 86). The residual's size does not
  change while the reaction runs.
- **It helps the robot survive the contact,** most clearly for seeds 84 / 85: 91 % / 87 % of touching episodes
  survive against v3's 73 %. Seed 86 survives 80 % and keeps v3's 9 falls within 3 s of a fire. It is the
  weakest wall family and the worst of the three on 64 seeds.

**Ranked, for what follows R6:**
1. **Adopt R6's recipe** (`--walk-ref analytic3`, kicks 0.06–0.6, clean start) as the walking arm. Seed 84 d1 is
   the best single student: 38 of 320 on both chains, wander 5 / 7, travel 0.98 m.
2. **The remaining work is seed 707's onset fall and the cable trips.** They are 38 of the 42 `measured` falls.
   The open floor is where R6 is no better than v3, and the lean (+6°) is the residual's.
3. **Fix the referee's `push_gauntlet`** (17.1.3) before any arm is credited with shove robustness. The kick
   probe is the only shove measure here.

### 18.5 R6K: R6 with training kicks 0.03–0.3 (graded 15:31–16:02)

**The run.** `robot_v9_walk_r6k_labc`, seed 84: R6's recipe with `--kick-range 0.03,0.3` instead of 0.06–0.6.
**The day window capped it at about 210M steps** (config `steps` 209.94M; saved at 216M), not R6's 300M. So
every comparison below is 216M against 303M.

**Hypothesis:** catchable-range kicks remove the onset lean and seed 707's fall without losing the 0.03–0.3
kick-probe result.

**Verdict: not supported.**
- **The lean is not removed:** 7.0° median under `measured` (R6 6.0°), 8.3–8.9° on 707 (R6 7.5–8.5°).
- **Seed 707 still falls:**
  - 13 of R6K's 21 `measured` falls (R6 seed 84: 11 of 13).
  - 4 of them on the open floor: line, steps L, steps R and push, one each, 6.0–7.7 s (R6: 6, line / push 3 / 3).
  - Under `off`, 707 has 10 of 15 (R6: 3 of 4).
- **The kick probe is a little worse:** 0.03–0.3 at 0.12 m/s 7 / 8 / 7 of 32 (R6 6 / 4 / 7), at 0.24 m/s 11 / 11
  (R6 8 / 8), at 0.06–0.6 30 / 30 (R6 27 / 26).
- **What it gains is travel:** 1.12 / 1.29 / 1.30 m in range under `measured` (R6 1.05 / 1.18 / 1.11). That
  makes it 3 of 3 full passes on both chains (R6 0 / 2).
- **What it loses is falls:**
  - 15 → 21 of 192 on 8 seeds (R6 4 → 13).
  - On 32 seeds, d0 has 27 and d2 33 of 160 (R6 d1 20, d0 22; v3 35).
  - The loss is in the room: route 7–8 against 2–4, cables 12 against 8, wander 4 against 2.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6k_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (6) | 3 | 21 | 67 % | 1.41 | 1.10 / 1.30 / 1.34 (0/1/0) | 6.4 / 5.7 / 9.2° | 0.16, 0 % | **PASS** | **yes** |
| **r6k_labc d0** | **measured** | 0 | 1 / 0 | 0 | 0 | 1 (7) | 1 (7) | 4 (4) | 7 | 18 | 71 % | 1.40 | 1.12 / 1.26 / 1.27 (0/1/0) | 7.0 / 5.7 / 8.9° | 0.16, 0 % | **PASS** | **yes** |
| r6k_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 1 (7) | 2 (5) | 5 | 18 | 80 % | 1.39 | 1.11 / 1.34 / 1.33 (0/1/1) | 6.0 / 5.2 / 8.6° | 0.15, 0 % | **PASS** | **yes** |
| r6k_labc d1 | measured | 0 | 0 / 1 | 0 | 0 | 2 (6) | 1 (7) | 3 (5) | 7 | 18 | 71 % | 1.35 | 1.11 / 1.34 / 1.29 (0/0/1) | 6.8 / 5.4 / 8.3° | 0.15, 0 % | **PASS** | **yes** |
| r6k_labc d2 | off | 1 | 1 / 0 | 0 | 1 | 2 (6) | 1 (7) | 1 (7) | 7 | 20 | 57 % | 1.46 | 1.12 / 1.35 / 1.34 (0/0/0) | 6.7 / 5.1 / 8.7° | 0.16, 0 % | **PASS** | **yes** |
| r6k_labc d2 | measured | 1 | 0 / 0 | 0 | 1 | 2 (6) | 1 (7) | 2 (6) | 7 | 19 | 43 % | 1.42 | 1.12 / 1.26 / 1.34 (0/1/0) | 7.4 / 5.3 / 8.5° | 0.16, 0 % | **PASS** | **yes** |

**Against R6 seed 84** (8 seeds; seed 707's falls counted separately):

| arm (students) | chain | steps | walking falls of 192 | of which seed 707 | b1r gate | beats ref + fb | lean median | lean 707, range | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R6K (3)** | off | 216M | 15 | 10 | 3 | 3 | 6.4° | 8.6–9.2° | 1.11 / 1.33 / 1.34 | 59 | 1 / 1 / 0 / 1 / 5 / 2 / 5 |
| **R6K (3)** | measured | 216M | 21 | 13 | 3 | 3 | 7.0° | 8.3–8.9° | 1.12 / 1.29 / 1.30 | 55 | 1 / 1 / 1 / 1 / 5 / 3 / 9 |
| R6 seed 84 (3) | off | 303M | 4 | 3 | 3 | 0 | 6.1° | 7.4–9.0° | 1.05 / 1.26 / 1.23 | 69 | 1 / 0 / 0 / 1 / 0 / 0 / 2 |
| R6 seed 84 (3) | measured | 303M | 13 | 11 | 3 | 2 | 6.0° | 7.5–8.5° | 1.05 / 1.18 / 1.11 | 65 | 3 / 0 / 0 / 3 / 2 / 0 / 5 |

**32 seeds, `measured`** (falls of 32, passes in brackets):

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s |
|---|---|---|---|---|---|---|---|---|
| R6K d0 | 2 (18) | 2 (1) | 4 (28) | 7 (25) | 12 (17) | 27 | 27 / 3; 70; 2 | −0.025; +0.26 |
| R6K d2 | 5 (18) | 4 (1) | 4 (28) | 8 (23) | 12 (20) | 33 | 28 / 3; 90; 3 | −0.017; +0.26 |
| R6 d1 (18.1) | 4 (7) | 4 (0) | 2 (30) | 2 (30) | 8 (24) | 20 | 28 / 2; 58; 1 | −0.028; +0.34 |
| R6 d0 (18.1) | 4 (5) | 4 (0) | 2 (30) | 4 (28) | 8 (22) | 22 | 29 / 1; 59; 2 | −0.031; +0.31 |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30 |

- R6K's route falls on 32 seeds are all forward (7 / 8). On 8 seeds they are seed 707's, with no recent contact.
- Its line_1m passes are higher: 18 against 5–7. That is the travel.

**Kicks** (`kickprobe.py`, `measured`; falls of 32):

| subject | 0.03–0.3 at 0.12 m/s | 0.03–0.3 at 0.24 | 0.06–0.6 at 0.12 |
|---|---|---|---|
| R6K d0 / d1 / d2 | 7 / 8 / 7 | 11 / – / 11 | 30 / – / 30 |
| R6 d0 / d1 / d2 (18.1) | 6 / 4 / 7 | 8 / 8 / – | 27 / 26 / – |
| v3, zero action | 13 | 13 | 30 |

**The wall (8 seeds, `measured`).**
- 19 of 21 touching wander episodes survive (R6 19 / 19).
- The reaction fires 17–28 times per student. Back-off is −0.019 to −0.025 m/s and the turn 0.21–0.30 rad/s.
- |a| is the same engaged and not (0.18 / 0.18).

**Teacher** `r6k_labc`:
- training-eval episode 440 steps at 216M (385–454), reward per step 5.87; `policy_dist_mean_std` 0.072 at the end;
- walking falls 5 / 8, wander upright 7, route 7 (`off`), room passes 19 / 19;
- in range 1.10 / 1.36 / 1.35 and 1.11 / 1.29 / 1.31 m, lean 7.6 / 5.6 / 9.6°.

- **The training-eval episode is longer than R6's (440 against 327 steps).** The 0.03–0.3 kicks in its own eval
  are easier to survive than 0.06–0.6, so that number does not compare across the two.
- **R6K is a faster, less careful walker than R6** at two-thirds of the steps. Whether 300M would close the room
  gap is not known from this run.

### 18.6 R6L: R6 continued +300M (graded 16:49–17:12)

**The run.** `robot_v9_walk_r6l_labc`: `--init-from robot_v9_walk_r6_labc`, R6's recipe, 300M more steps (303M in
its own log, about 606M in all), then new students.

**Hypothesis:** more steps reduce the remaining falls.

**Verdict: not supported. The falls go up and the residual grows.**
- **Walking falls: 11 → 18 of 192** (R6 seed 84: 4 → 13).
- **The b1r gate drops to 3 / 2 of 3:** d0 has 3 wander falls under `measured`. Beats the reference + feedback
  1 / 3.
- **On 32 seeds:** d1 falls 30 and d2 34 of 160 (R6 d1 20, d0 22; v3 35).
- **What it does reduce:**
  - **The lean** falls by 1.3°: 4.7° median under `measured`, 6.4–7.5° on 707 (R6 6.0°, 7.5–8.5°).
  - **Seed 707's open-floor falls** go from R6's 6 to 2 (line and push, both at 8.9 s, not at the onset).
- **What it adds:**
  - **Cable trips:** 10 under `measured` against R6's 5, all after touching the cable, on five seeds. On 32
    seeds, 12–16 against 8.
  - **Line falls on 32 seeds:** 5–6 against 4.
- **The residual grows:** mean |a| 0.22 (R6 0.16).
  - It now rises while the reaction is engaged: 0.27–0.28 against 0.25–0.26 not engaged. R6's was flat.
  - The achieved turn drops to 0.18–0.22 rad/s on 32 seeds (R6 0.31–0.34, v3 0.30).
  - So the longer-trained residual has begun to lean against the reaction's turn. Wall survival still holds: 57
    of 63 touching episodes on 32 seeds.
- **Kicks are unchanged:** 0.03–0.3 at 0.12 m/s 6 / 7 / 6, at 0.24 m/s 8 / 8, at 0.06–0.6 26 / 27 (R6 6 / 4 / 7,
  8 / 8, 27 / 26).
- **Travel rises:** 1.16 / 1.36 / 1.27 m in range under `measured` (R6 1.05 / 1.18 / 1.11).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6l_labc d0 | off | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 2 (5) | 5 | 20 | 80 % | 1.42 | 1.15 / 1.27 / 1.17 (0/0/0) | 4.1 / 3.4 / 7.4° | 0.22, 0 % | **PASS** | no: travel |
| r6l_labc d0 | measured | 1 | 0 / 0 | 0 | 1 | 3 (5) | 0 (8) | 3 (4) | 8 | 17 | 75 % | 1.37 | 1.16 / 1.34 / 1.24 (0/0/0) | 3.9 / 3.1 / 6.4° | 0.22, 0 % | no: wander | **yes** |
| r6l_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 1 (7) | 3 (5) | 4 | 20 | 75 % | 1.55 | 1.17 / 1.34 / 1.32 (0/0/0) | 4.6 / 4.4 / 8.1° | 0.23, 0 % | **PASS** | **yes** |
| **r6l_labc d1** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 1 (7) | 2 (6) | 4 | 20 | 75 % | 1.46 | 1.16 / 1.38 / 1.36 (0/0/0) | 4.7 / 4.1 / 7.5° | 0.22, 0 % | **PASS** | **yes** |
| r6l_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (6) | 2 | 20 | 50 % | 1.42 | 1.17 / 1.32 / 1.21 (0/0/0) | 5.6 / 4.2 / 8.1° | 0.22, 0 % | **PASS** | no: travel |
| r6l_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 1 (7) | 5 (3) | 6 | 18 | 50 % | 1.33 | 1.17 / 1.35 / 1.20 (0/0/0) | 4.8 / 3.2 / 7.0° | 0.22, 0 % | **PASS** | **yes** |

**Against R6 seed 84** (8 seeds):

| arm (students) | chain | steps | walking falls of 192 | of which seed 707 | b1r gate | beats ref + fb | lean median | lean 707, range | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R6L (3)** | off | 606M | 11 | 7 | 3 | 1 | 4.6° | 7.4–8.1° | 1.16 / 1.31 / 1.23 | 60 | 1 / 0 / 0 / 1 / 3 / 1 / 5 | 0.22 |
| **R6L (3)** | measured | 606M | 18 | 8 | 2 | 3 | 4.7° | 6.4–7.5° | 1.16 / 1.36 / 1.27 | 55 | 1 / 0 / 0 / 1 / 4 / 2 / 10 | 0.22 |
| R6 seed 84 (3) | off | 303M | 4 | 3 | 3 | 0 | 6.1° | 7.4–9.0° | 1.05 / 1.26 / 1.23 | 69 | 1 / 0 / 0 / 1 / 0 / 0 / 2 | 0.16 |
| R6 seed 84 (3) | measured | 303M | 13 | 11 | 3 | 2 | 6.0° | 7.5–8.5° | 1.05 / 1.18 / 1.11 | 65 | 3 / 0 / 0 / 3 / 2 / 0 / 5 | 0.16 |

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not |
|---|---|---|---|---|---|---|---|---|
| R6L d1 | 6 (10) | 4 (0) | 4 (28) | 4 (28) | 12 (18) | 30 | 31 / 4; 85; 3 | −0.020; +0.20; 0.277 / 0.253 |
| R6L d2 | 5 (6) | 5 (0) | 2 (30) | 6 (26) | 16 (16) | 34 | 32 / 2; 87; 2 | −0.019; +0.22; 0.270 / 0.252 |
| R6 d1 (18.1) | 4 (7) | 4 (0) | 2 (30) | 2 (30) | 8 (24) | 20 | 28 / 2; 58; 1 | −0.028; +0.34; 0.194 / 0.192 |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30; – |

**Kicks** (`measured`; falls of 32):

| subject | 0.03–0.3 at 0.12 m/s | 0.03–0.3 at 0.24 | 0.06–0.6 at 0.12 |
|---|---|---|---|
| R6L d0 / d1 / d2 | 6 / 7 / 6 | – / 8 / 8 | – / 26 / 27 |

**Teacher** `r6l_labc`:
- training-eval episode 332 steps at +303M (319–366), reward per step 5.53; `policy_dist_mean_std` 0.096 at the
  end (R6 0.087);
- walking falls 6 / 7, wander upright 7, route 7 (`off`), room passes 20 / 18;
- in range 1.16 / 1.33 / 1.31 and 1.16 / 1.36 / 1.32 m, lean 5.5 / 3.8 / 8.0°.

The training eval's episode length is flat from R6 (327 → 332 steps). The extra 300M bought speed and a smaller
lean, not survival.

### 18.7 R6H: R6 with a pitch hinge (graded 17:52–18:12)

**The run.** `robot_v9_walk_r6h_labc`, seed 84: R6's recipe plus `--w-pitch-hinge 20`, a price on torso pitch
beyond 5°. 300M steps.

**Hypothesis:** a price on pitch beyond 5° removes the 6° of lean the residual adds, and seed 707's forward onset
falls.

**Verdict: the hypothesis is not supported, but R6H is the best seed-84 variant on falls.**
- **The lean is not removed.**
  - Referee lean on 507 / 607 / 707: 6.7° median under `measured`, 9.0–9.3° on 707 (R6 6.0°, 7.5–8.5°).
  - The 1.4–1.6 s pitch of the drift script below: 5.0° (R6 d1 4.0°, v3 −1.4°).
  - So the hinge at 5° barely binds. The teacher's reward per step drops (5.08 against 5.47), so it is paid
    somewhere. Where was not measured.
- **Seed 707 still falls at the onset.**
  - Under `measured`, 8 of R6H's 10 falls are 707's: line 1, steps L 1, push 1, wander 2 (both forward at
    3.3 s, the onset fall), route 1, cables 2.
  - Under `off`, 7 of 10: line 3, push 3, wander 1.
  - R6 seed 84 had 11 of 13 (line 3, push 3, wander 2, cables 3) and 3 of 4.
- **The falls drop:** 10 → 10 of 192, against R6's 4 → 13. d0 has **0 falls and 24 of 24 room passes under
  `measured`**, the only clean `measured` card set of any student. On 32 seeds, d0 has 20 and d2 25 of 160
  (R6 d1 20, d0 22).
- **The cost is travel:** 1.01 / 1.11 / 1.10 m in range under `measured` (R6 1.05 / 1.18 / 1.11).
  - Beats the reference + feedback: 0 of 3 under `off` and 2 of 3 under `measured`. d1 misses at 0.18 m/s by
    0.01 m.
  - On 32 seeds, line_1m passes drop to 0–2 of 32 (R6 5–7).
- **Kicks are slightly worse at speed:** 0.03–0.3 at 0.12 m/s 6 / 8 / 8 (R6 6 / 4 / 7), at 0.24 m/s 12 / 14
  (R6 8 / 8), at 0.06–0.6 28 / 27.
- **Heading drift on line_1m** (16 seeds, |yaw| per metre walked, mean): 28.7 / 26.7 / 25.6°/m for d0 / d1 / d2
  (R6 d1 30.2, v3 11.8). It now turns right: left turns in 4 / 2 / 7 of 16 walks (R6 d1 14).
- **The wall:** every touching wander episode survives on 8 seeds (19 / 19 `measured`, 22 / 22 `off`). On 32
  seeds, 27 / 29 and 26 / 28 survive. The turn is achieved as at zero action (0.30 rad/s). |a| is the same engaged
  and not.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6h_labc d0 | off | 1 | 0 / 0 | 0 | 1 | 0 (8) | 0 (8) | 1 (6) | 3 | 22 | 67 % | 1.26 | 1.07 / 1.28 / 1.24 (0/0/0) | 7.1 / 5.7 / 9.6° | 0.13, 0 % | **PASS** | no: travel |
| **r6h_labc d0** | **measured** | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 0 (8) | **0** | **24** | – | 1.23 | 1.02 / 1.11 / 1.13 (0/1/0) | 6.7 / 5.4 / 9.0° | 0.14, 0 % | **PASS** | **yes** |
| r6h_labc d1 | off | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 1 (6) | 4 | 21 | 75 % | 1.42 | 1.06 / 1.29 / 1.15 (0/0/1) | 6.5 / 5.6 / 9.5° | 0.13, 0 % | **PASS** | no: travel |
| r6h_labc d1 | measured | 1 | 1 / 0 | 0 | 1 | 1 (7) | 1 (7) | 3 (5) | 8 | 19 | 75 % | 1.29 | 1.02 / 1.10 / 1.07 (0/1/0) | 6.5 / 5.5 / 9.0° | 0.14, 0 % | **PASS** | no: travel |
| r6h_labc d2 | off | 1 | 0 / 0 | 0 | 1 | 0 (8) | 0 (8) | 1 (6) | 3 | 22 | 0 % | 1.40 | 1.05 / 1.21 / 1.12 (0/1/1) | 7.1 / 6.0 / 9.8° | 0.14, 0 % | **PASS** | no: travel |
| r6h_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (6) | 2 | 21 | 100 % | 1.26 | 1.00 / 1.13 / 1.10 (0/1/1) | 6.8 / 5.7 / 9.3° | 0.14, 0 % | **PASS** | **yes** |

(The "in range" falls are on the 11 s probe at 0.18 / 0.24 m/s. The b1r term is travel ≥ 0.85 m, so it is still
met.)

**Against R6 seed 84** (8 seeds):

| arm (students) | chain | walking falls of 192 | seed 707: line / steps / push / wander / route / cables (total) | b1r gate | beats ref + fb | lean median; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a |
|---|---|---|---|---|---|---|---|---|---|---|
| **R6H (3)** | off | 10 | 3 / 0 / 3 / 1 / 0 / 0 (7) | 3 | 0 | 7.1°; 9.5–9.8° | 1.06 / 1.26 / 1.17 | 65 | 3 / 0 / 0 / 3 / 1 / 0 / 3 | 0.14 |
| **R6H (3)** | measured | 10 | 1 / 1 / 1 / 2 / 1 / 2 (8) | 3 | 2 | 6.7°; 9.0–9.3° | 1.01 / 1.11 / 1.10 | 64 | 1 / 1 / 0 / 1 / 2 / 1 / 4 | 0.14 |
| R6 seed 84 (3) | off | 4 | 1 / 0 / 1 / 0 / 0 / 1 (3) | 3 | 0 | 6.1°; 7.4–9.0° | 1.05 / 1.26 / 1.23 | 69 | 1 / 0 / 0 / 1 / 0 / 0 / 2 | 0.16 |
| R6 seed 84 (3) | measured | 13 | 3 / 0 / 3 / 2 / 0 / 3 (11) | 3 | 2 | 6.0°; 7.5–8.5° | 1.05 / 1.18 / 1.11 | 65 | 3 / 0 / 0 / 3 / 2 / 0 / 5 | 0.16 |

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not |
|---|---|---|---|---|---|---|---|---|
| R6H d0 | 4 (2) | 4 (0) | 2 (30) | 3 (29) | 7 (23) | **20** | 29 / 2; 77; 1 | −0.024; +0.30; 0.151 / 0.158 |
| R6H d2 | 6 (0) | 5 (0) | 3 (29) | 4 (27) | 7 (22) | 25 | 28 / 2; 74; 2 | −0.021; +0.30; 0.150 / 0.157 |
| R6 d1 (18.1) | 4 (7) | 4 (0) | 2 (30) | 2 (30) | 8 (24) | 20 | 28 / 2; 58; 1 | −0.028; +0.34; 0.194 / 0.192 |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30; – |

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 6 / 8 / 8; at 0.24 m/s d0 / d2 12 / 14; at
0.06–0.6 28 / 27.

**Teacher** `r6h_labc`:
- training-eval episode 353 steps at 303M (302–355), reward per step 5.08; `policy_dist_mean_std` 0.100 at the
  end;
- walking falls 6 / 4, wander upright 7, route 8 (`off`), room passes 21 / 22;
- in range 1.04 / 1.21 / 1.11 and 0.99 / 1.09 / 1.15 m, lean 7.8 / 6.3 / 10.2°.

**Heading-drift method** (for R6H, R6A and the ranked table, 18.9): `sim/walk_v9_yaw707.py` from the seed-707
diagnosis (`robot-walk-v9-film`, `2026-12-23-v9-seed707-yaw.md` §6), copied to scratch and run read-only on this
worktree's runs. Its `batch` runs line_1m, `measured`, seeds 100 i + 7 for i < 16. The measure is the |yaw change|
from the walk command's start to its stop, over the path length walked, averaged over the walks.
- It reproduces the diagnosis: R6 d1 30.2°/m (there 30.0), the zero action 11.8°/m (there 11.5).

### 18.8 R6A: R6 with residual authority 0.10 (graded 18:52–19:08)

**The run.** `robot_v9_walk_r6a_labc`, seed 84: R6's recipe with `--walk-ref-residual 0.10` instead of 0.15. 300M
steps.

**Hypothesis:** less authority keeps the wall survival and removes part of the added lean.

**Verdict: not supported.**
- **The wall survival is mostly kept, but the lean is not reduced, and the falls rise.**
- **Lean:** 6.1° median under `measured`, 7.3–7.9° on 707 (R6 6.0°, 7.5–8.5°). The 1.4–1.6 s pitch is 4.0 / 4.4
  / 3.7° (R6 d1 4.0°). The policy fills the smaller range: mean |a| 0.15 of a 0.10 range, against R6's 0.16 of
  0.15.
- **Seed 707 falls more and earlier.**
  - Under `measured`, 14 of R6A's 18 falls are 707's: line 2, steps L 1, steps R 1, turn 2, push 2, wander 3
    (all forward at 3.3 s, the onset fall), cables 3.
  - Under `off`, 16 of 19: line 2, steps 2 / 2, turn 2, push 2, wander 3, cables 3.
  - 707 now falls on turn_180 too, the only variant where it does.
- **Walking falls: 19 → 18 of 192** (R6 4 → 13).
  - b1r gate 3 / 3. Beats the reference + feedback 1 / 3.
  - On 32 seeds, d2 has 37 and d0 35 of 160 (R6 d1 20; v3 35): no better than the zero action.
- **The wall:**
  - On 8 seeds, 20 of 21 touching wander episodes survive under `measured` and 21 of 21 under `off`.
  - On 32 seeds, 22 of 27 and 26 of 29 survive (R6 d1 26 of 28; v3 18 of 25).
  - The turn is achieved fully: 0.29–0.34 rad/s on 8 seeds, 0.31–0.32 on 32.
- **Heading drift:** 34.2 / 23.8 / 21.4°/m (d0 / d1 / d2; R6 49.9 / 30.2 / 22.6). The medians are lower, 10–12°
  against R6's 17–37°. It still turns left in 10–12 of 16 walks.
- **Kicks:** 0.03–0.3 at 0.12 m/s 7 / 9 / 8, at 0.24 m/s 13 / 11, at 0.06–0.6 28 / 28.
- **Travel:** 1.00 / 1.22 / 1.24 m in range under `measured`.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r6a_labc d0 | off | 1 | 0 / 1 | 0 | 1 | 1 (7) | 0 (8) | 1 (7) | 5 | 22 | 40 % | 1.35 | 1.02 / 1.27 / 1.26 (0/0/0) | 5.7 / 4.7 / 7.6° | 0.15, 0 % | **PASS** | **yes** |
| r6a_labc d0 | measured | 1 | 0 / 0 | 1 | 1 | 1 (7) | 1 (7) | 1 (5) | 6 | 19 | 100 % | 1.11 | 1.00 / 1.26 / 1.26 (0/0/0) | 5.5 / 4.3 / 7.3° | 0.15, 0 % | **PASS** | **yes** |
| r6a_labc d1 | off | 1 | 1 / 1 | 1 | 1 | 1 (7) | 0 (8) | 3 (5) | 9 | 20 | 78 % | 1.37 | 1.01 / 1.26 / 1.25 (0/0/0) | 6.2 / 5.1 / 8.3° | 0.15, 0 % | **PASS** | no: travel |
| r6a_labc d1 | measured | 0 | 1 / 1 | 1 | 0 | 2 (6) | 1 (7) | 2 (5) | 8 | 18 | 88 % | 1.18 | 1.00 / 1.18 / 1.22 (0/0/0) | 6.2 / 4.7 / 7.9° | 0.15, 0 % | **PASS** | **yes** |
| r6a_labc d2 | off | 0 | 1 / 0 | 1 | 0 | 1 (7) | 0 (8) | 2 (5) | 5 | 20 | 60 % | 1.25 | 1.01 / 1.26 / 1.25 (0/0/0) | 6.4 / 4.1 / 7.7° | 0.15, 0 % | **PASS** | no: travel |
| **r6a_labc d2** | **measured** | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 1 (7) | 4 | 22 | 50 % | 1.14 | 1.00 / 1.23 / 1.24 (0/0/0) | 6.1 / 4.0 / 7.5° | 0.15, 0 % | **PASS** | **yes** |

| arm (students) | chain | walking falls of 192 | seed 707: line / steps L+R / turn / push / wander / route / cables (total) | b1r gate | beats ref + fb | lean median; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / turn / push / wander / route / cables falls |
|---|---|---|---|---|---|---|---|---|---|
| **R6A (3)** | off | 19 | 2 / 4 / 2 / 2 / 3 / 0 / 3 (16) | 3 | 1 | 6.2°; 7.6–8.3° | 1.01 / 1.26 / 1.25 | 62 | 2 / 2 / 2 / 2 / 2 / 3 / 0 / 6 |
| **R6A (3)** | measured | 18 | 2 / 2 / 2 / 2 / 3 / 0 / 3 (14) | 3 | 3 | 6.1°; 7.3–7.9° | 1.00 / 1.22 / 1.24 | 59 | 2 / 1 / 1 / 2 / 2 / 4 / 2 / 4 |

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not |
|---|---|---|---|---|---|---|---|---|
| R6A d2 | 7 (9) | 7 (0) | 6 (26) | 6 (25) | 11 (20) | 37 | 27 / 5; 70; 4 | −0.021; +0.32; 0.183 / 0.190 |
| R6A d0 | 7 (11) | 6 (0) | 4 (28) | 7 (24) | 11 (17) | 35 | 29 / 3; 81; 2 | −0.022; +0.31; 0.181 / 0.190 |

**Teacher** `r6a_labc`:
- training-eval episode 345 steps at 303M (293–356), reward per step 5.40; `policy_dist_mean_std` 0.090;
- walking falls 3 / 2, wander upright 7, route 8 (`off`), room passes 20 / 22;
- in range 1.03 / 1.20 / 1.17 and 1.02 / 1.27 / 1.23 m, lean 5.7 / 4.0 / 7.5°.

The teacher is better than its students: 2 walking falls under `measured`. The distilled students lose it.

### 18.9 The five seed-84 R6 variants, ranked

All seed 84, 8 seeds × nine cards unless marked. Falls are `off` → `measured`. "707" is seed 707's share of the
`measured` falls. Drift is line_1m |yaw| per metre walked, `measured`, 16 seeds: the per-student means, then the
mean of the three. The 32-seed column is the best student's five-card falls of 160 under `measured`.

| rank | variant | change | walking falls of 192 | 707 (of measured) | b1r gate off / meas | beats ref + fb off / meas | lean median (meas); 707 | 1.4–1.6 s pitch, 3 students | drift °/m, students; mean | wander touches survived (meas, 8 seeds) | 32 seeds, best student | 0.03–0.3 kicks at 0.12, of 96 | in range m (meas) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **1** | **R6** | – | 4 → 13 | 11 | 3 / 3 | 0 / 2 | 6.0°; 7.5–8.5° | 4.9 / 4.0 / 4.1° | 49.9 / 30.2 / 22.6; 34.2 | 19 / 19 | **20** (d1) | **17** | 1.05 / 1.18 / 1.11 |
| 2 | R6H | pitch hinge 20 | 10 → **10** | 8 | 3 / 3 | 0 / 2 | 6.7°; 9.0–9.3° | 5.0 / 5.0 / 5.1° | 28.7 / 26.7 / 25.6; 27.0 | 19 / 19 | **20** (d0) | 22 | 1.01 / 1.11 / 1.10 |
| 3 | R6K | kicks 0.03–0.3, **216M** | 15 → 21 | 13 | 3 / 3 | **3 / 3** | 7.0°; 8.3–8.9° | 5.2 / 5.1 / 4.9° | 17.2 / 13.3 / 22.7; **17.7** | 19 / 21 | 27 (d0) | 22 | 1.12 / 1.29 / 1.30 |
| 4 | R6L | +300M (606M) | 11 → 18 | 8 | 3 / 2 | 1 / 3 | **4.7°**; 6.4–7.5° | 2.9 / 3.4 / 3.3° | 38.3 / 26.0 / 45.2; 36.5 | 20 / 23 | 30 (d1) | 19 | 1.16 / 1.36 / 1.27 |
| 5 | R6A | residual 0.10 | 19 → 18 | 14 | 3 / 3 | 1 / 3 | 6.1°; 7.3–7.9° | 4.0 / 4.4 / 3.7° | 34.2 / 23.8 / 21.4; 26.5 | 20 / 21 | 35 (d0) | 24 | 1.00 / 1.22 / 1.24 |
| – | v3, zero action | – | 6 / 9 per subject | – | PASS / PASS | – | 1.4° | −1.4° | 11.8 | 6 / 6 | 35 | 13 of 32 | 0.90 / 1.09 / 1.09 |

**Verdict lines (one per hypothesis):**
- **R6K:** catchable-range kicks do not remove the lean or seed 707's fall (7.0°, 707 13 of 21). The kick probe is
  a little worse (22 against 17 of 96). The run was capped at 216M.
- **R6L:** more steps do not reduce the falls (13 → 18 `measured`; 32 seeds 30 against 20). They shrink the lean
  by 1.3° and grow the residual, which starts to resist the reaction's turn.
- **R6H:** a pitch price beyond 5° does not remove the lean (6.7°) or 707's onset fall (2 wander falls at 3.3 s).
  It does give the fewest `measured` falls (10) and the only clean `measured` student (d0: 0 falls, 24 of 24 room
  passes), at the cost of travel.
- **R6A:** less authority keeps most of the wall survival but does not reduce the lean (6.1°). 707 falls on
  seven cards, and on 32 seeds it is no better than the zero action (35–37).

**Recommendation: none of the four replaces R6 as the recipe.** Spend the overnight replicate slots on R7
(`--walk-ref-residual-pitch 0.05`), which targets the diagnosed cause: the residual's pitch channels make the
lean, 707's falls and the left drift (`2026-12-23-v9-seed707-yaw.md`).
- **No variant moved the lean or seed 707.** Not a hinge on the torso pitch (R6H), not less total authority
  (R6A), not more steps (R6L, −1.3°), not catchable kicks (R6K). All four keep 707's falls (8–14 of the
  `measured` falls).
- **R6H is the only variant level with R6.** It ties R6 on the best student's 32 seeds (20 against 20) and has
  fewer 8-seed `measured` falls (10 against 13). That is within R6's own seed spread (13 / 16 / 13 for seeds
  84 / 85 / 86), and R6H gives up travel (0.18 / 0.24 m/s 1.11 / 1.10 m against 1.18 / 1.11).
  - If a slot remains after R7, R6H seeds 85 / 86 are the one replicate worth running. They would show whether
    the 8-seed falls stay at 10 or under.
- **R6K's one distinct effect is the heading drift.**
  - Its drift is half of R6's: 17.7 against 34.2°/m, with no left bias (9 of 16 left turns, against 14). This
    is at 216M steps.
  - Its falls (21 `measured`, 27 on 32 seeds) rule it out as the recipe. Still, 0.03–0.3 kicks are a candidate
    to combine with R7 if R7 leaves drift behind.
- **R6L and R6A are dropped.** R6L's extra steps raise the falls and make the residual resist the turn. R6A is no
  better than v3 on 32 seeds.

## 19. Per-joint residual authority (R7) (2026-12-23 evening; job files only)

**Question.** The seed-707 diagnosis ([2026-12-23-v9-seed707-yaw.md](2026-12-23-v9-seed707-yaw.md), §4 and §6)
found that R6's remaining open-floor falls and most of its heading drift come from the residual's *pitch*
channels: they lean the robot 7–10° forward. Holding the residual's hip pitch, knee and ankle pitch at 0 at
grading time brought the lean to 1.5°, kept 707 up and cut the drift to 13.7°/m. Can training be given
little pitch authority? And does R6's room benefit over the zero-action v3 survive that? Put differently: does
the wall-impact survival come from the pitch channels or from the roll and yaw channels?

**Answer.**
- **The option.** `--walk-ref-residual-pitch S`, default off. The residual scale for both legs' hip pitch, knee
  and ankle pitch is S instead of `--walk-ref-residual`; hip yaw, hip roll and ankle roll keep it. The policy
  still has 12 actions and the same 165 observations. S = 0 is allowed: the pitch channels then do nothing.
  Both envs, the trainer, config.json, preflight, the referee and the distil have it. Off, it is
  bit-identical to the parent 30444ce6 (19.2).
- **The counterfactual** (19.3; R6's students, trained at 0.15 everywhere, graded with a smaller pitch scale):
  - **Seed 707 stays up on the open floor at every restricted scale**, on both students (as trained it falls on
    `line_1m` in both).
  - **The lean goes from 4.1 / 6.3° (median of 32) to 1.3 / 1.4° at 0.05 and 1.5 / 2.6° at 0.075.** On 707 it
    goes from 7.5 / 10.1° to 3.4 / 4.3° (0.05) and 1.3 / 1.6° (0).
  - **`line_1m` falls drop to v3's own draws** (2307, 2607).
  - **The room benefit is split.**
    - `lab_route` keeps all of it at every scale, including 0: 2–3 falls of 32 against v3's 9. That is not the
      pitch channels.
    - The wall survival in `lab_wander` needs some pitch authority. Touching episodes survived go from 93 / 92 %
      as trained to 86 / 88 % at 0.05, 82 / 80 % at 0.075 and 68 / 83 % at 0. v3 is at 72 %. So wander falls
      go 2 / 2 → 5 / 3 at 0.05 → 10 / 5 at 0, against v3's 8.
    - So roughly half to two-thirds of R6's wall survival over v3 is carried by the roll and yaw channels. The
      rest needs pitch.
  - **The drift falls only to about 15°/m.** d1 goes 29 → 16 (0.05) → 15.5°/m (0), still turning left in
    most walks. d2 (16°/m, turning right) barely changes. This is not the diagnosis's 13.7°/m without a
    left bias; see 19.3 for the method difference.
- **S = 0.05** (19.4). The literal rule ("the largest scale with the lean under ~3° and 707 up") gives 0.075.
  0.05 does at least as well in the counterfactual and leaves more margin to the 3° gate. The room benefit
  does partly need pitch authority, so 0.05 is a compromise, not a free lunch.
- **Arm R7** (job files in `build/jobs/`, not queued): R6's line plus `--walk-ref-residual-pitch 0.05`, seeds
  84–86, and **R7Z** (seed 84) at pitch scale 0. Each has three stock distils. `BRANCH=sim/walk-v9-r7`.

### 19.1 What was built

| piece | where |
|---|---|
| the per-joint scale (`RESIDUAL_PITCH_JOINTS` = hip_pitch, knee, ankle; `residual_scale()`: the scalar when off, else a 12-vector) | `sim/walk_ref_analytic.py` |
| `walk_ref_residual_pitch` (None = off), `_wr_scale` in the residual map | `sim/walker_env.py`, `sim/mjx/env_mjx.py` |
| `--walk-ref-residual-pitch S` (needs `--walk-ref-residual` > 0, S ≥ 0) → env_kw → config.json `walk_ref_residual_pitch` | `sim/mjx/train_mjx.py` |
| preflight: needs `--walk-ref-residual`, S ≥ 0, the flag exists in the night clone's train_mjx, the env built with it | `infra/night/preflight.sh.py` |
| the referee and the distil inherit it from config.json | no change needed: `eval_precision.make_env` passes every env parameter of config.json, `distill_student.env_kwargs` every key |
| parity R33 (`parity_test.py --residual-pitch`) and 12 tests | `sim/mjx/parity_test.py`, `tests/test_residual_pitch.py` |

- **Off** keeps the parent's expression: `_wr_scale` is the python float `walk_ref_residual`, so the map is
  `clip(ref + 0.15 · a)` as before.
- **On**, the CPU env casts the 12-vector to the action's dtype before the product, as numpy does with the python
  scalar. So S = `walk_ref_residual` gives the off targets bit for bit (tested). env_mjx holds it as a float32
  vector.
- **The mirror loss** (`--w-mirror-loss`, R6's line) is unaffected: the scale is the same on both legs.

### 19.2 Off is bit-identical, and the parity (measured)

Compared against an export of the parent 30444ce6 (`git archive`; the same venv and build/). Hashes are sha256
over the arrays, first 12 hex digits.
- **The CPU referee env.** R6 d1's config.json (analytic3, residual 0.15, feedback), DR on, chains `off` and
  `measured`. 3 seeds × 250 steps of uniform random actions at amplitude 0.3 (every episode runs all 250 steps)
  and at 1.0. Hashed over obs, reward, qpos, qvel. Identical: amplitude 0.3 `off` a51e64e37a5c / 140a9afc2c26 /
  b08291d36e29, `measured` f51cfbbec122 / 9472e139e1d6 / b35afbcd7f05.
- **The MJX env.** R6's flag line through make_parser / build_env_kw (jax impl, the lab world on). 2 keys ×
  40 steps of random actions, hashed over qpos, qvel, obs, reward. Identical: 0ecb615de59f / 677aeb99ef15.
- **The trainer.** `train_mjx.main()` on R6's flag line, jax impl, 8 envs, batch 8, unroll 4, 2 minibatches:
  - `--steps 0` (the initial params): normalizer 117003636379, policy a111c37368a9, value ee7131cf673d in both;
  - `--steps 64` (one PPO update: 8 envs × unroll 4 × 2 minibatches, the env stepped with the policy):
    normalizer e65f07a2372b, policy d2492c6ac9e8, value 4bba755d4bd8 in both.
  - config.json's env keys are the same: `walk_ref_residual` 0.15 and no `walk_ref_residual_pitch`. The `train`
    block gains `walk_ref_residual_pitch: null` (provenance, as every new flag).
- **Parity R33** (`parity_test.py --residual-pitch`) passes.
  - a: the airborne residual walk on v3 with the sagittal chain at 0.05 (feedback on, cmd 0.12, 120 steps):
    qpos 9.6e-12, qvel 7.3e-10, reward 1.4e-9, obs 1.5e-8.
  - b: the CPU map against clip(ref + scale · a): 1.2e-8 rad (the product is in the action's float32, as the
    scalar map's is). MJX against CPU on one synced step: 0 (the quantised target in force). At S 0 the pitch
    targets are the reference for any action, and the other channels move.
  - c: an env without the option and one at S = 0.15 give identical targets, rewards and qpos over 20 steps.
- **Liveness** is the counterfactual itself (19.3): the scale reaches the referee from config.json and changes
  every outcome column.
- **Tests.** `tests/test_residual_pitch.py` (12), plus every test file importing walker_env, env_mjx, train_mjx,
  eval_precision or distill_student (82 files, `-n 4 -p no:cacheprovider`; 4 workers to stay within 6
  processes next to the trainer hash runs): 829 passed, 11 skipped, 0 failed.

### 19.3 The counterfactual on R6's students (measured)

**What it is.** R6's students were trained with 0.15 rad on every joint. Here they are graded with the pitch
channels' scale cut: the run dir copied and `walk_ref_residual_pitch` added to config.json, so the referee
builds the new map. This says what the trained R6 residual's roll and yaw channels do without its pitch
channels. It does not say what a policy trained with little pitch authority will do (that is R7).

- **Method.** The CPU referee, `--servo-chain measured`, seeds 100 i + 7 (i < 32).
  - The R3/R6 grading wrapper (`grade.py`, action log with world-contact ticks), 32 seeds per scenario.
  - Lean: the median over 32 `line_1m` episodes of the tilt at 1.4–1.6 s (`tilt.py`'s window).
  - Drift: the non-falling `line_1m` walks, |yaw change while the walk command is on| per metre walked.
  - The in-range probe (`probe_seeds.py`): 8 seeds at 0.12 / 0.24 m/s; falls and mean travel.
  - Wall survival: wander episodes with any world contact, and how many of those did not fall.
- **The "as trained" rows reproduce §18.1's 32-seed d1 row exactly:** line 4, wander 2 (28 touched, 2 fell),
  route 2, cables 8.

| student | pitch scale | line_1m falls (707) | lab_wander falls | wander: survived / touched | lab_route falls (pass) | lab_cables falls (pass) | falls of 128 | lean median (707) | drift deg/m mean / median; signed mean, left turns | probe 0.12 / 0.24: falls, mean m |
|---|---|---|---|---|---|---|---|---|---|---|
| R6 d1 (s84) | **0.15, as trained** | 4 (**F**) | 2 | 26 / 28 | 2 (30) | 8 (24) | 16 | 4.1° (7.5°) | 29.2 / 22.9; +47°, 24 of 28 | 0, 1.05 / 0, 1.17 |
| R6 d1 | 0.075 | 3 (up) | 6 | 23 / 28 | 2 (30) | 6 (25) | 17 | 1.5° (4.4°) | 18.2 / 16.1; +24°, 26 of 29 | 0, 1.01 / 0, 1.23 |
| R6 d1 | **0.05** | 2 (up) | 5 | 24 / 28 | 2 (30) | 10 (22) | 19 | 1.3° (3.4°) | 16.0 / 15.2; +22°, 27 of 30 | 0, 1.00 / 0, 1.22 |
| R6 d1 | 0 | 3 (up) | 10 | 19 / 28 | 3 (29) | 6 (24) | 22 | 2.1° (1.3°) | 15.5 / 15.0; +22°, 23 of 29 | 0, 0.99 / 0, 1.20 |
| R6 d2 (s85) | **0.15, as trained** | 5 (**F**) | 2 | 23 / 25 | 5 (27) | 9 (21) | 21 | 6.3° (10.1°) | 16.0 / 13.5; −26°, 5 of 27 | 0, 1.02 / 1, 1.16 |
| R6 d2 | 0.075 | 2 (up) | 6 | 20 / 25 | 3 (27) | 6 (24) | 17 | 2.6° (5.7°) | 14.7 / 13.2; −21°, 5 of 30 | 0, 0.99 / 0, 1.25 |
| R6 d2 | **0.05** | 2 (up) | 3 | 23 / 26 | 2 (30) | 7 (24) | 14 | 1.4° (4.3°) | 15.7 / 14.6; −23°, 5 of 30 | 0, 0.97 / 0, 1.25 |
| R6 d2 | 0 | 2 (up) | 5 | 19 / 23 | 2 (30) | 11 (19) | 20 | 1.9° (1.6°) | 15.7 / 14.0; −22°, 6 of 30 | 0, 0.94 / 0, 1.21 |
| v3, zero action (§18.1; drift from the diagnosis, 16 seeds) | – | 4 (up) | 8 | 18 / 25 | 9 (23) | 10 (20) | 31 | 1.4° (8 seeds) | 11.5 / 7.2; random sign | in range 0.90 / 1.09 m (§18, `measured`) |

Falls by seed:
- `line_1m`: as trained 707, 2307, 2607, 2907 (+2407 for d2). Restricted: 2307 and 2607 in every row, plus 2907
  (d1 0.075) and 907 (d1 0). v3's are 107, 1807, 2307, 2607.
- `lab_wander`: the card's seed 707 is a different draw from line's (its world spawn draws first). It survives
  as trained and falls in all six restricted rows. 2807 falls in every row.
- `lab_route`: 2307 and 2607 in every restricted row.

**Reading.**
- **The open floor is fixed by the restriction.** 707 never falls on `line_1m` or `lab_route` once the pitch
  scale is ≤ 0.075. The remaining line falls are draws v3 falls on too.
- **The lean scales with the pitch authority.** On 707 it goes 7.5–10.1° → 4.4–5.7° (0.075) → 3.4–4.3° (0.05)
  → 1.3–1.6° (0). The 32-seed median is under 3° at every restricted scale.
- **The route gain over v3 is not from pitch.** 2–3 route falls at every scale, including 0, against v3's 9.
  The 4-card total stays at 14–22 of 128 against v3's 31.
- **The wander wall survival is partly pitch.** At 0, d1's survival (68 %) is v3's (72 %). d2 keeps 83 %. At 0.05
  both keep 86–88 % against 92–93 % as trained. Per touching episode, R6's gain over v3 is about 20 points. The
  roll and yaw channels alone keep about 15 of them at 0.05 and 0–10 at 0. This is the part of the room
  benefit that a pitch-restricted policy has to re-earn some other way.
- **Cables are noise-level** (6–11 against 8–9 as trained, v3 10). d1 at 0.05 has 10.
- **Travel is unchanged** (probe 0.94–1.05 / 1.20–1.25 m, no falls; the gate's in-range bars are 0.85 m).
- **The drift reaches only the gate's 15°/m**, and d1's left bias stays (signed +22°, 23–27 of ~29 walks turn
  left).
  - The diagnosis had 13.7°/m with no bias (9 of 16 left), on 16 seeds with the pitch actions *held at 0 in the
    policy loop*. The policy's observation then carries 0 for those channels as its previous action.
  - Here the env scales them, so the policy still sees its own raw action (as an R7 policy will).
  - Which of the two differences (the observation, or 16 against 32 seeds) explains the bias was not checked.
  - d2 drifts right as trained, and restriction leaves its rate at about 15°/m.

### 19.4 The choice of S

- **The literal rule gives 0.075.** The lean median is 1.5 / 2.6° and 707 stays up on both students.
- **0.05 is chosen.** Against 0.075 in this counterfactual:
  - lean median 1.3 / 1.4° against 1.5 / 2.6° (d2 at 0.075 is 0.4° from the 3° gate); 707's lean 3.4 / 4.3°
    against 4.4 / 5.7°;
  - wall survival 47 / 54 touching episodes against 43 / 53; wander falls 5 / 3 against 6 / 6;
  - falls of 128: 19 / 14 against 17 / 17 (33 against 34); the cost is d1's cables (10 against 6);
  - the same travel and drift.
- **A trained policy can rebuild the lean at either scale.** R6's students hold their pitch channels at mean
  actions of about ±0.1 (hip pitch −0.10, knee +0.09…+0.15, ankle −0.01…−0.11 on `line_1m`), i.e. about
  0.015 rad. At 0.05 rad per unit the same offset needs about 0.3. The restriction makes pitch noise smaller
  (0.15 × 0.05 = 0.0075 rad at the init std) and pitch changes dearer in the action-rate and action-acc terms
  (priced in action units). It does not forbid an offset. The smaller scale leaves more margin; R7Z
  (S = 0) is the arm that forbids it.
- **The room benefit needs some pitch authority** (19.3), so S = 0.05 is a compromise. R7Z measures the other
  end.

### 19.5 Arm R7 (job files in `build/jobs/`, not queued)

| job | flags (against R6) |
|---|---|
| `1223270001-robot_v9_walk_r7_labc` | R6's line (1222000017) verbatim, `--out` renamed, plus `--walk-ref-residual-pitch 0.05`; `--seed 84` |
| `1223270005-robot_v9_walk_r7_labc_s1` | the same on R6 s1's line, `--seed 85` |
| `1223270009-robot_v9_walk_r7_labc_s2` | the same on R6 s2's line, `--seed 86` |
| `1223270013-robot_v9_walk_r7z_labc` | R6 seed 84's line plus `--walk-ref-residual-pitch 0` |
| `…02–04, 06–08, 10–12, 14–16-distill_…` | three stock distils each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-r7`, 300M steps**, everything else R6's (analytic3, feedback, kicks 0.06–0.6, clean start,
  lab world).
- **Hypothesis.** Training with little pitch authority keeps R6's room robustness and removes the added lean,
  seed 707's falls and the left drift.
- **Gate** (students, CPU referee, 8 seeds, graded on `--servo-chain off` and `measured`):
  - the b1r gate on both chains;
  - beats the zero-action v3 (reference + feedback) on the same chain (§16.5 / §18 terms);
  - lean ≤ 3° (`line_1m` median, 1.4–1.6 s);
  - seed 707 open-floor falls ≤ 1 of 3 students per card;
  - heading drift ≤ 15°/m (`line_1m`, 32 seeds, `measured`).
  - R7 is read against R6 on the same seeds; R7Z against R7 seed 84.
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 16 files, `PREFLIGHT_CODE` = this worktree,
  `NO_NOTIFY=1`): the four teacher jobs PASS (env built with the option, nq 24). The twelve distils FAIL only on
  "infra/night_distill.sh is not on origin/sim/walk-v9-r7", as expected until the branch is pushed. The message
  also notes, as information, that their teacher trains earlier the same night.
- **Trainer smoke.** Each teacher line goes through make_parser / build_env_kw / BimoMJXEnv (jax impl on CPU,
  the world on), then `train_mjx.main()` at `--steps 0` with 8 envs, then 2 DR keys × 60 jitted steps of the
  initial policy's noise (tanh N(0, 0.15)).
  - All four lines: observation 165, action 12, residual 0.15.
  - The scale vector is 0.05 (R7 ×3) or 0 (R7Z) on L/R hip pitch, knee and ankle, and 0.15 elsewhere.
  - config.json carries `walk_ref_residual_pitch` 0.05 / 0.0 and `walk_ref` analytic3. The initial params are
    finite. Every step is finite (mean reward 3.26 / 3.28).
  - A full PPO update on the R7 lines was started and stopped: it compiles for more than 15 minutes on CPU with
    the world. The `--steps 64` update on R6's own line is the trainer's identity check (19.2).

**Doubts.**
- **The counterfactual is not the arm.** A policy trained at 0.05 can rebuild R6's 0.015 rad pitch offsets with
  actions of 0.3 (19.4). Whether it does depends on what the reward pays for the lean, which this does not
  measure. R7Z is the bound.
- **The wall survival may drop.** The counterfactual loses 5–7 points of touching-episode survival at 0.05 and
  more at 0. A trained policy may recover it through roll and yaw, or may not.
- **The drift gate (15°/m) is at the counterfactual's own level.** d1 keeps a left bias without its pitch
  channels' effect on the lean, and d2 drifts right. Half the students may miss that term even if the lean is
  fixed. A heading hold (the diagnosis's rank (c)) is the lever for it.
- **32 seeds:** differences of 2–3 falls per card between scales are not resolved.

## 20. R7 result (graded 2026-12-23 evening and night, as the runs arrived)

**The arm** (19.5): R6's line plus `--walk-ref-residual-pitch 0.05` (`robot_v9_walk_r7_labc`, seed 84; `_s1`, `_s2`,
seeds 85 / 86), and R7Z at pitch scale 0 (`robot_v9_walk_r7z_labc`, seed 84). Each has three stock distils.

**Method.** As §18 (the R6 grade), in this worktree (the option exists only on `sim/walk-v9-r7`):
- 8 seeds × nine cards, `--trace`, chains `off` and `measured`, the in-range probe, `REFSET=fb`; `grade.py`
  with `RXDIR` (the v3 reaction's state, the action) and `ACTLOG`; `doctable.py`, `fails.py`, `wallsurv.py`,
  `rxsum.py`, `teachers.py`; the 0.03–0.3 kick probe at 0.12 m/s (`kickprobe.py`, 32 seeds) for every student.
- **Lean, the gate's term:** the median over the grade's `line_1m` episodes of the tilt at 1.4–1.6 s
  (`tilt.py`, as 19.3). The cards' "lean 507 / 607 / 707" column is the same tilt on those three seeds only
  (§18's column; its median is over the three worst-leaning draws, so it reads higher).
- **Drift:** `walk_v9_yaw707.py batch` from the seed-707 diagnosis, 16 seeds of `line_1m`, `measured`, as 18.7
  (it reproduces R6 d1's 30.2°/m on this worktree). It also gives the 1.4–1.6 s torso pitch (signed).
- **|a| per channel group:** the grade's action log, all nine cards, episode-length weighted. "Pitch" = both
  legs' hip pitch, knee, ankle pitch; "roll / yaw" = hip yaw, hip roll, ankle roll. In rad = × the run's scale.
- **The best student** (by the 8-seed `measured` grade; ties by the 32-seed sample) gets the 32-seed five-card
  sample under `measured` (seeds 100 i + 7, i < 32) and the kick probes at 0.24 m/s and 0.06–0.6.
- CPU only, every worker pinned to 16 cores, ≤ 12 processes.

**The referee builds the per-joint scale from an R7 run's config** (checked on the teacher's config.json before
grading; `make_env` as the referee calls it, both chains): `walk_ref_residual_pitch` 0.05 in the config, and the
env's scale vector is 0.050 on L/R hip pitch, knee and ankle, 0.150 on hip yaw, hip roll, ankle roll. The
students' config.json carry the same key.

### 20.1 R7 seed 84 (`robot_v9_walk_r7_labc`; graded 20:10–20:25)

**Answer.**
- **The lean and seed 707's open-floor falls are gone; the wall survival is lost.**
- **Lean:** `line_1m` median 1.7–2.0° under `measured` (R6 seed 84, same measure: 3.3–4.1°). On 707, 5.4–5.8°
  (R6 7.5–8.5°). The 1.4–1.6 s pitch is 2.3–2.5° (R6 4.0–4.9°, v3 −1.4°).
- **Seed 707 does not fall on any open-floor card** on either chain (R6 seed 84: 6 under `measured`). It falls
  only in `lab_wander`, all three students under `measured` (two under `off`), *backward* at 3.8–3.9 s with no
  contact (R6's was forward at 3.3 s).
- **Walking falls: 5 → 7 of 192** (R6 seed 84: 4 → 13). **Every one is in `lab_wander`.** Line, steps, turn,
  push, route and cables have 0 falls on both chains (cables 0, R6 5).
- **The wall:** 14 of 18 touching wander episodes survive under `measured` (R6 seed 84 19 of 19). Every wander
  fall is backward; 4 come within 1.5 s of a contact.
- **Gate (b1r):** 3 of 3 under `off`, **2 of 3 under `measured`** (d0 has 3 wander falls). Beats v3: 0 of 3 under
  `off` (travel, 0.01–0.04 m short at 0.18 / 0.24 m/s), 3 of 3 under `measured`.
- **The policy did not rebuild R6's pitch offset** (19.4's doubt). Its pitch-chain |a| is 0.124 (R6 0.145), i.e.
  0.006 rad against R6's 0.022. On `line_1m` its mean hip-pitch action is −0.04 / +0.01 (R6 −0.10 / −0.08). The
  knee keeps R6's +0.11 in action units, a third of the radians.
- **Drift:** 16.4 / 13.0 / 22.6°/m (R6 seed 84: 49.9 / 30.2 / 22.6). The left bias is gone: 2 / 6 / 4 of 16 walks
  turn left; signed mean −26 / −14 / −8°.
- **32 seeds (`measured`):** d1 19 and d2 24 of 160 (R6 d1 20, R6H d0 20, v3 35). Cables 3 (R6 8) and line 3
  (R6 4) are better. Wander 7 (R6 2, v3 8) is worse.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r7_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | 3 | 21 | 33 % | 1.42 | 1.00 / 1.23 / 1.22 (0/0/0) | 3.9 / 2.7 / 5.8° | 0.14, 0 % | **PASS** | no: travel |
| r7_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 0 (7) | 3 | 20 | 0 % | 1.22 | 0.98 / 1.21 / 1.20 (0/0/0) | 4.2 / 2.8 / 5.8° | 0.14, 0 % | no: wander | **yes** |
| r7_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (8) | 1 | 23 | 0 % | 1.27 | 1.02 / 1.26 / 1.25 (0/0/0) | 4.0 / 2.4 / 5.5° | 0.14, 0 % | **PASS** | no: travel |
| **r7_labc d1** | **measured** | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (7) | **2** | 21 | 0 % | 1.13 | 0.98 / 1.23 / 1.21 (0/0/0) | 3.9 / 2.4 / 5.4° | 0.15, 0 % | **PASS** | **yes** |
| r7_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (8) | 1 | 23 | 0 % | 1.32 | 1.01 / 1.24 / 1.21 (0/0/0) | 4.1 / 2.7 / 5.7° | 0.14, 0 % | **PASS** | no: travel |
| r7_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (8) | 2 | 22 | 0 % | 1.17 | 0.97 / 1.21 / 1.20 (0/0/0) | 4.2 / 2.8 / 5.7° | 0.15, 0 % | **PASS** | **yes** |

(d0 `measured` cables: 0 falls and 7 passes of 8; one episode neither fell nor crossed.)

**Against R6 seed 84** (8 seeds; "707" = seed 707's falls; lean = `line_1m` 1.4–1.6 s median over the 8 seeds,
per student):

| arm (students) | chain | walking falls of 192 | 707: open floor / wander / route / cables | b1r gate | beats ref + fb | lean, 3 students; 707 | lean 507/607/707 median | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R7 (3)** | off | 5 | 0 / 2 / 0 / 0 | 3 | 0 | 1.6 / 1.6 / 1.7°; 5.5–5.8° | 4.0° | 1.01 / 1.24 / 1.23 | 67 | 0 / 0 / 0 / 0 / 4 / 0 / 1 | 0.122 / 0.144 (0.006 / 0.022) |
| **R7 (3)** | measured | 7 | 0 / 3 / 0 / 0 | 2 | 3 | 1.9 / 1.7 / 2.0°; 5.4–5.8° | 4.2° | 0.98 / 1.22 / 1.20 | 63 | 0 / 0 / 0 / 0 / 7 / 0 / 0 | 0.124 / 0.145 (0.006 / 0.022) |
| R6 seed 84 (3) | off | 4 | 2 / 0 / 0 / 1 | 3 | 0 | – | 6.1° | 1.05 / 1.26 / 1.23 | 69 | 1 / 0 / 0 / 1 / 0 / 0 / 2 | 0.147 / 0.161 (0.022 / 0.024) |
| R6 seed 84 (3) | measured | 13 | 6 / 2 / 0 / 3 | 3 | 2 | 4.1 / 3.5 / 3.3°; 7.5–8.5° | 6.0° | 1.05 / 1.18 / 1.11 | 65 | 3 / 0 / 0 / 3 / 2 / 0 / 5 | 0.144 / 0.158 (0.022 / 0.024) |

Falls by seed, `measured`: wander 707 ×3 (backward, 3.8–3.9 s, no contact), 7, 107, 207, 407 (backward, each
within 1.5 s of a contact, 13–25 s). `off`: wander 707 ×2, 7, 507; cables 507.

**Line_1m, mean signed action per joint** (`measured`, L / R; action units): R7 hip pitch −0.04 / +0.01, knee
+0.10 / +0.12, ankle −0.02 / −0.14. R6 seed 84 hip pitch −0.10…−0.13 / −0.08…−0.11, knee +0.10…+0.11 / +0.08…+0.10,
ankle −0.10…−0.12 / −0.06…−0.09. The roll / yaw channels are a little smaller than R6's (0.145 against 0.158).

**Heading drift and pitch** (`walk_v9_yaw707.py`, `line_1m`, `measured`, 16 seeds):

| student | falls of 16 | abs yaw per m, mean / median | signed walk yaw, mean; left turns | 1.4–1.6 s pitch, median | 707 |
|---|---|---|---|---|---|
| R7 d0 | 0 | 16.4 / 12.1 | −25.5°; 2 of 16 | 2.5° | up, 4.2°/m |
| **R7 d1** | 0 | **13.0** / 8.8 | −14.0°; 6 of 16 | 2.3° | up, 4.1°/m |
| R7 d2 | 1 | 22.6 / 13.3 | −8.0°; 4 of 16 | 2.5° | up, 4.5°/m |
| R6 d0 / d1 / d2 (18.9) | – | 49.9 / 30.2 / 22.6 | d1 +45°; 14 of 16 | 4.9 / 4.0 / 4.1° | d1 falls |
| v3, zero action (18.9) | – | 11.8 | random sign | −1.4° | – |

- **The mean is carried by a few walks:** the medians are 8.8–13.3°/m. 707 itself now walks straight (4.1–4.5°/m;
  R6 d1 spun on it).
- The bias has flipped to a mild right turn rather than vanished (2–6 of 16 left).

**32 seeds, `measured`** (falls of 32, passes in brackets):

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R7 d1** | 3 (3) | 3 (0) | 7 (25) | 3 (29) | **3** (26) | **19** | 26 / 6; 70; 3 | −0.032; +0.28; 0.162 / 0.161 | 2.2° (5.4°) |
| R7 d2 | 4 (1) | 4 (0) | 5 (27) | 4 (28) | 7 (23) | 24 | 25 / 4; 66; 4 | −0.030; +0.27; 0.165 / 0.162 | 2.4° (5.7°) |
| R6 d1 (18.1) | 4 (7) | 4 (0) | **2** (30) | 2 (30) | 8 (24) | 20 | 28 / 2; 58; 1 | −0.028; +0.34; 0.194 / 0.192 | 4.1° (7.5°; 19.3) |
| R6H d0 (18.7) | 4 (2) | 4 (0) | 2 (30) | 3 (29) | 7 (23) | 20 | 29 / 2; 77; 1 | −0.024; +0.30; 0.151 / 0.158 | – |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30; – | 1.4° (8 seeds) |

- **Line / push falls:** d1 2307, 2607, 2907 (R6 d1's 707 is gone; the other three are its draws too); d2 adds 907.
- **Wander falls are all backward**, on 707 at 3.9 s and otherwise at 10–28 s: d1 107, 707, 807, 1807, 2207, 2607,
  2807. 77–84 % of touching episodes survive (R6 d1 93 %, v3 72 %). This is the counterfactual's prediction at
  0.05 (86–88 %, 19.3), a little worse.
- **The turn is achieved a little less** (0.27–0.28 rad/s against R6's 0.34 and v3's 0.30); the back-off is R6's.
  |a| is the same engaged and not: the residual neither fights nor drives the reaction.
- **Cables improve** (3–7 against 8; d1's 3 are 807, 2307, 2407, all forward).
- d1 is the family's best on 32 seeds (19 against d2's 24), so it is the seed-84 student for the margin (20.6).

**Kicks** (`kickprobe.py`, `measured`; falls of 32):

| subject | 0.03–0.3 at 0.12 m/s | 0.03–0.3 at 0.24 | 0.06–0.6 at 0.12 |
|---|---|---|---|
| R7 d0 / d1 / d2 | 10 / 7 / 9 | – / – / 6 | – / – / 27 |
| R6 d0 / d1 / d2 (18.1) | 6 / 4 / 7 | 8 / 8 / – | 27 / 26 / – |
| v3, zero action | 13 | 13 | 30 |

The slow-walk kick probe is worse than R6's (26 against 17 of 96) and better than v3's. At 0.24 m/s d2 is better
than R6 (6 against 8).

**Teacher** `r7_labc`:
- training-eval episode 341 steps at 303M (300–365), reward per step 5.39; `policy_dist_mean_std` 0.093 at the end
  (R6 327 steps, 5.47, 0.087);
- walking falls 2 / 3, wander upright 6, route 8 (`off`), room passes 21 / 21;
- in range 1.02 / 1.23 / 1.21 and 0.98 / 1.22 / 1.19 m, lean 4.7 / 3.3 / 6.4° (`off`).

**R7 gate, seed 84** (section 19's terms; students meeting the term of 3):

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 3 | 2 (d0: 3 wander falls) | `off` yes, `measured` 2 of 3 |
| beats the zero-action v3 | 0 (travel 0.01–0.04 m short) | 3 | `measured` yes, `off` no (as R6 seed 84: 0 / 2) |
| lean ≤ 3° (`line_1m` median, 1.4–1.6 s) | 3 (1.6–1.7°) | 3 (1.7–2.0°; 32 seeds 2.2 / 2.4°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** (707 falls in wander 2 / 3) |
| drift ≤ 15°/m (16 seeds, `measured`) | – | 1 (d1 13.0; d0 16.4, d2 22.6) | **1 of 3** |
| all five | – | **1 (d1)** | |

**Verdict, seed 84: R7 does what it was built for on the open floor and pays for it at the wall.** The lean is
halved to v3 + 0.5°, 707 stands on every open-floor card, cables drop to 0, and the left drift is gone. But the
falls move into `lab_wander` (7 of 7, all backward), the b1r gate is 2 of 3 under `measured`, and on 32 seeds the
wander falls are v3's (7 against 8; R6 2). On 32 seeds the total is R6's (19 against 20): the room has traded
wander for cables. One full pass of five terms (d1).

### 20.2 The pitch chain at a wall contact: R6 (survives) against R7 (falls)

**Question** (for a follow-up arm that would give the pitch channels more authority only while the wall reaction
is engaged): in the second after a contact, what does R6's pitch chain do that R7's does not?

**Method.** The 64-seed `lab_wander` samples under `measured` (20.6) of R6 seed 84 d1 and R7 seed 84 d1, the same
draws. `contact.py` reads the grade's per-tick action log (`RXDIR`) and its touch log. An event is the first tick
t0 at which a given wall or furniture object is touched, after the first second. "Fell" = the episode ended in a
fall within 2 s of t0. Per event: the mean action of each joint over [t0, t0 + 1 s) and over the second before, and
the peak |a| in the second after. rad = action × the scale (R6 0.15 on every joint; R7 0.05 on the pitch chain).
Sign convention: the joint axes as the env applies them. R6's `line_1m` lean comes with hip pitch −0.10, so
**negative hip pitch is the forward-lean direction**.

| subject, events | hip pitch L / R, rad (before → after) | knee L / R, rad | ankle pitch L / R, rad | peak \|a\| in the second after, pitch chain (rad) | hip roll / ankle roll L / R, rad after | reaction engaged within 1 s |
|---|---|---|---|---|---|---|
| R6 d1, survived (85) | **−0.032 / −0.031 → −0.028 / −0.030** | +0.010 / +0.020 → +0.012 / +0.018 | −0.021 / −0.004 → −0.023 / −0.005 | 0.04–0.06 | +0.036 / −0.034; −0.026 / +0.044 | 50 of 85 |
| R6 d1, fell within 2 s | – (0 events) | | | | | |
| R7 d1, survived (71) | −0.002 / −0.000 → −0.002 / −0.001 | +0.005 / +0.006 → +0.005 / +0.006 | −0.002 / −0.009 → −0.003 / −0.010 | 0.013–0.019 | +0.027 / −0.032; −0.035 / +0.025 | 47 of 71 |
| R7 d1, fell within 2 s (6) | −0.002 / +0.001 → −0.002 / **+0.004** | +0.005 / +0.005 → +0.006 / +0.005 | −0.002 / −0.010 → −0.003 / −0.005 | 0.010–0.015 | +0.021 / −0.024; −0.021 / +0.024 | **3 of 6** |

**Answer.**
- **R6 does not react in pitch at a contact.** Its pitch-chain actions change by less than 0.005 rad between the
  second before and the second after (hip pitch +0.004 / +0.001, knee +0.002 / −0.002, ankle −0.002 / −0.001 rad).
  Its peak |a| in that second is 0.04–0.06 rad, the same as its walking transients.
- **What R6 has and R7 lacks is a standing offset it carries through the contact:** hip pitch −0.03 rad on both
  legs (the forward-lean direction) and L ankle −0.02 rad. R7 holds hip pitch at −0.002…0 rad, so its torso stands
  about 2° more upright (20.1's 1.4–1.6 s pitch, 2.4° against 4.0–4.9°).
- **R7's wall falls are all backward** (20.1: 7 of 7 on 8 seeds, 5–7 of 5–7 on 32). In the falling events the
  right hip pitch moves *backward*, +0.003 rad (+0.06 in action), and the right ankle +0.005 rad. This is small
  against R6's −0.03 rad offset, and n = 6.
- **R7 never uses its pitch range at a contact:** peak |a| 0.21–0.37 of 1.0, i.e. 0.010–0.019 rad of its 0.05.
  So the falls are not authority-limited in the sense of a saturated channel. The trained R7 policy has no
  forward-pitch posture to take into the contact, and does not make one in the second after.
- **The roll / yaw channels behave alike in R6 and R7** (hip roll ±0.03 rad, ankle roll ±0.03–0.04 rad, no change at
  the contact). That is the part of the wall survival the counterfactual (19.3) kept.
- **For the follow-up arm:**
  - Gating extra pitch authority on the reaction covers only half of R7's falling contacts: the reaction was
    engaged within 1 s in 3 of the 6 (against 47 of 71 survived events).
  - The R6 evidence says the helpful thing is a forward hip-pitch posture of about 0.03 rad held *before* the
    contact, not a transient response after it. A gate opened by the reaction arrives after the contact.
  - The open-floor cost of that posture is the lean that R7 removed (707's falls). A gate on "near a wall", which
    the robot cannot sense before the arm deflects, does not exist in this observation set.

### 20.3 R7Z: pitch scale 0 (`robot_v9_walk_r7z_labc`, seed 84; graded 22:17–22:30)

**The run.** R7 seed 84's line with `--walk-ref-residual-pitch 0`: the residual's hip pitch, knee and ankle do
nothing; the sagittal motion is v3's alone. **The day window capped it at 262.7M steps** (saved at 267M), against
R7's 303M. The referee's scale vector is 0 on the six pitch joints and 0.15 elsewhere (checked from its
config.json, as R7's).

**Answer.**
- **R7Z is v3 with a trained roll / yaw residual, and it grades like it.**
- **The open floor is clean and straight:** 0 open-floor falls on either chain; lean 1.9° (`line_1m` median, both
  chains), 1.3° on 707, and the 1.4–1.6 s pitch is −1.4°, v3's own. Drift 14.0 / 12.9 / 12.4°/m with no bias (7 /
  9 / 7 of 16 walks turn left). Every student meets the drift term.
- **Travel is the best of the R arms:** 1.02 / 1.29 / 1.30 m in range under `measured`, so it beats v3 on
  both chains (3 / 3 each).
- **The room is v3's at the wall and worse in the cables.**
  - Walking falls 10 → 11 of 192 (R7 5 → 7). Wander 6 / 7 and cables 4 / 4.
  - On 32 seeds: wander 8 of 32 for every student (v3 8, R7 d1 7, R6 2); touching episodes survived 20–21 of
    27–28 (74 %; v3 72 %).
  - Cables 8–11 of 32 (R7 d1 3, R6 8, v3 10). Its cable falls are mostly *backward* (7 of 10 for d0), 6–9 s in,
    after the cable; R6's and R7's were forward.
  - Route keeps R6's gain: 2–4 of 32 (v3 9), as the counterfactual found at scale 0 (19.3).
- **b1r gate 2 of 3 on both chains** (a different student each: 3 wander falls).
- **On 32 seeds the best student (d0) falls 22 of 160** (R7 d1 19, R6 d1 20, v3 35). Line 1 and push 1 are the
  fewest of any subject: only 2307 (backward), and R6's 707 / 2607 / 2907 stand.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r7z_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 1 (6) | 4 | 19 | 25 % | 1.57 | 1.04 / 1.31 / 1.32 (0/0/0) | 0.4 / 1.8 / 1.1° | 0.12, 0 % | no: wander | **yes** |
| **r7z_labc d0** | **measured** | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | **3** | 21 | 0 % | 1.36 | 1.02 / 1.29 / 1.30 (0/0/0) | 0.4 / 1.6 / 1.3° | 0.12, 0 % | **PASS** | **yes** |
| r7z_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (6) | 2 | 21 | 50 % | 1.62 | 1.04 / 1.31 / 1.32 (0/0/0) | 0.4 / 1.7 / 1.0° | 0.12, 0 % | **PASS** | **yes** |
| r7z_labc d1 | measured | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 1 (7) | 4 | 20 | 0 % | 1.33 | 1.02 / 1.29 / 1.30 (0/0/0) | 0.3 / 1.6 / 1.3° | 0.12, 0 % | no: wander | **yes** |
| r7z_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 2 (6) | 4 | 20 | 25 % | 1.53 | 1.04 / 1.30 / 1.31 (0/0/0) | 0.6 / 1.8 / 1.1° | 0.13, 0 % | **PASS** | **yes** |
| r7z_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 2 (6) | 4 | 20 | 0 % | 1.39 | 1.01 / 1.28 / 1.29 (0/0/0) | 0.6 / 1.6 / 1.3° | 0.13, 0 % | **PASS** | **yes** |

(The cables' missing passes are episodes that neither fell nor crossed. "mean abs a" includes the pitch channels,
which the policy still emits — 0.097 in action units — but which move nothing.)

**Against R7 seed 84** (8 seeds):

| arm (students) | chain | steps | walking falls of 192 | 707: open floor / wander / route / cables | b1r gate | beats ref + fb | lean, 3 students; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R7Z (3)** | off | 267M | 10 | 0 / 3 / 0 / 0 | 2 | 3 | 1.9 / 1.9 / 1.9°; 1.0–1.1° | 1.04 / 1.31 / 1.32 | 60 | 0 / 0 / 0 / 0 / 6 / 0 / 4 | 0.097 / 0.146 (0 / 0.022) |
| **R7Z (3)** | measured | 267M | 11 | 0 / 3 / 0 / 0 | 2 | 3 | 1.9 / 1.9 / 1.9°; 1.3° | 1.02 / 1.29 / 1.30 | 61 | 0 / 0 / 0 / 0 / 7 / 0 / 4 | 0.097 / 0.145 (0 / 0.022) |
| R7 seed 84 (3) | off / measured | 303M | 5 / 7 | 0 / 2–3 / 0 / 0 | 3 / 2 | 0 / 3 | 1.6–2.0°; 5.4–5.8° | 1.01 / 1.24 / 1.23; 0.98 / 1.22 / 1.20 | 67 / 63 | 0 / 0 / 0 / 0 / 4 / 0 / 1; 0 / 0 / 0 / 0 / 7 / 0 / 0 | 0.124 / 0.145 (0.006 / 0.022) |

Falls by seed, `measured`: wander 707 ×3 (backward, 3.7 s, no contact), 7 ×3 and 107 (backward, within 1.5 s of a
contact); cables 207 ×3, 307 (backward, after the cable).

**Heading drift and pitch** (`walk_v9_yaw707.py`, 16 seeds, `measured`): d0 / d1 / d2 14.0 / 12.9 / 12.4°/m mean
(medians 9.8 / 8.0 / 6.4); signed −13 / −16 / −18°; left turns 7 / 9 / 7 of 16; no fall; 1.4–1.6 s pitch −1.4°
(v3 −1.4°); 707 walks at 3.3–6.0°/m.

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R7Z d0** | **1** (12) | **1** (0) | 8 (24) | 2 (30) | 10 (22) | **22** | 27 / 7; 66; 5 | −0.033; +0.28; 0.139 / 0.137 | 2.0° (1.3°) |
| R7Z d1 | 2 (14) | 2 (0) | 8 (24) | 3 (29) | 8 (24) | 23 | 27 / 7; 64; 5 | −0.041; +0.27; 0.138 / 0.136 | 1.9° (1.3°) |
| R7Z d2 | 1 (12) | 1 (0) | 8 (24) | 4 (28) | 11 (21) | 25 | 28 / 7; 60; 5 | −0.035; +0.34; 0.144 / 0.138 | 2.0° (1.3°) |
| R7 d1 (20.1) | 3 (3) | 3 (0) | 7 (25) | 3 (29) | 3 (26) | 19 | 26 / 6; 70; 3 | −0.032; +0.28 | 2.2° (5.4°) |
| R6 d1 (18.1) | 4 (7) | 4 (0) | 2 (30) | 2 (30) | 8 (24) | 20 | 28 / 2; 58; 1 | −0.028; +0.34 | 4.1° (7.5°) |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30 | 1.4° |

- **Wander falls are all backward** (8 of 8 per student; 707 at 3.7 s, the rest 6–31 s).
- **Line passes are the most of any R subject** (12–14 of 32 against R7's 1–3 and R6's 5–7): that is the travel.

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 10 / 10 / 11 (R7 10 / 7 / 9, R6 6 / 4 / 7, v3
13); d0 at 0.24 m/s 9, at 0.06–0.6 28.

**Teacher** `r7z_labc`:
- training-eval episode 344 steps at 267M (296–358), reward per step 5.33; `policy_dist_mean_std` 0.092;
- walking falls 4 / 4, wander upright 5, route 8 (`off`), room passes 19 / 20;
- in range 1.04 / 1.30 / 1.31 and 1.02 / 1.29 / 1.30 m, lean 0.4 / 1.7 / 1.1° (`off`).

**R7Z gate** (students meeting the term, of 3):

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 2 (d0: 3 wander falls) | 2 (d1: 3 wander falls) | 2 of 3 on each |
| beats the zero-action v3 | 3 | 3 | **yes** |
| lean ≤ 3° | 3 (1.9°) | 3 (1.9°; 32 seeds 1.9–2.0°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** (707 falls in wander 3 / 3) |
| drift ≤ 15°/m | – | 3 (12.4–14.0) | **yes** |
| all five | – | **2 (d0, d2)** | |

**Verdict, R7Z (read against R7 seed 84).** Removing the pitch channels entirely gives the cleanest open floor
(line / push 1–2 of 32, drift 12–14°/m, v3's posture) and the most travel. It gives up the wall (wander 8 of 32
= v3's) and the cables (8–11 against R7's 3). R7 at 0.05 sits between: the same wall as R7Z (7 against 8), much
better cables (3 against 8–11), slightly more line falls and drift. **So R6's wall survival needs pitch authority
above 0.05, and R7's cable gain needs it above 0** — which brackets R7B (0.075). On 32 seeds R7Z's best student is
level with R7 and R6 (22 against 19 and 20).

### 20.4 R7 seed 85 (`robot_v9_walk_r7_labc_s1`; graded 23:17–23:30)

**It replicates seed 84's open floor; the room is a little worse at the cables.**
- **Open floor: 0 falls on both chains** (R6 seed 85: 1 / 6, 707 on line, steps L and push in 2 of 3 students).
- **Lean 1.7–1.9°** under `measured` (`line_1m` median; R6 seed 85 5.7–6.4°, same measure), 4.9–5.2° on 707 (R6
  10.1–10.9°). 1.4–1.6 s pitch 2.0–2.3°.
- **Drift 14.2 / 10.4 / 11.4°/m**, no bias (10 / 8 / 10 of 16 left). All three meet the term.
- **Walking falls 10 → 15 of 192** (R6 seed 85 7 → 16). All in the room: wander 5 / 6, cables 5 / 9.
  - Wander: 707 ×3 (backward, 3.6–3.7 s, no contact) and 107 / 207 (backward, within 1.5 s of a contact).
  - Cables: 9 under `measured`, all after touching the cable, 6 backward and 3 sideways, on 107, 207, 507, 607,
    707. R6 seed 85 had 8 cable falls, forward.
- **Gate:** b1r 3 of 3 under `off`, 2 of 3 under `measured` (d0: 3 wander falls). Beats v3 3 of 3 on both chains
  (travel 1.03 / 1.28 / 1.29 m, the R6 seed-85 deficit at 0.24 m/s is gone).
- **This seed's policy did rebuild part of the hip-pitch offset in action units:** −0.11 / −0.15 on `line_1m`
  (R6 seed 84 −0.10), which at 0.05 rad is −0.006 / −0.008 rad. It still stands at 1.7–1.9°.
- **32 seeds:** d2 17, d0 18, d1 25 of 160 (R6 seed 85 d2 on 64 seeds: 49 of 320). d2's wander is 4 of 32 with 24
  of 27 touching episodes surviving (89 %).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r7_labc_s1 d0 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 2 (5) | 4 | 19 | 0 % | 1.24 | 1.03 / 1.28 / 1.29 (0/0/0) | 3.5 / 2.1 / 5.0° | 0.14, 0 % | **PASS** | **yes** |
| r7_labc_s1 d0 | measured | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 3 (4) | 6 | 17 | 0 % | 1.12 | 1.03 / 1.29 / 1.29 (0/0/0) | 3.5 / 2.1 / 4.9° | 0.14, 0 % | no: wander | **yes** |
| r7_labc_s1 d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 2 (5) | 4 | 19 | 25 % | 1.25 | 1.03 / 1.27 / 1.28 (0/0/0) | 3.8 / 2.4 / 5.2° | 0.14, 0 % | **PASS** | **yes** |
| r7_labc_s1 d1 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 5 (3) | 7 | 17 | 0 % | 1.03 | 1.03 / 1.28 / 1.29 (0/0/0) | 3.8 / 2.4 / 5.2° | 0.14, 0 % | **PASS** | **yes** |
| r7_labc_s1 d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (5) | 2 | 20 | 50 % | 1.27 | 1.03 / 1.27 / 1.27 (0/0/0) | 3.7 / 2.2 / 5.0° | 0.14, 0 % | **PASS** | **yes** |
| **r7_labc_s1 d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (6) | **2** | 21 | 0 % | 1.06 | 1.02 / 1.28 / 1.28 (0/0/0) | 3.6 / 2.1 / 5.0° | 0.14, 0 % | **PASS** | **yes** |

**Against R6 seed 85** (8 seeds):

| family | chain | walking falls of 192 | 707: open floor / wander / cables | b1r gate | beats ref + fb | lean, 3 students; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R7 seed 85** | off | 10 | 0 / 3 / 0 | 3 | 3 | 2.1 / 2.2 / 2.1°; 5.0–5.2° | 1.03 / 1.27 / 1.28 | 58 | 0 / 0 / 0 / 0 / 5 / 0 / 5 | 0.129 / 0.134 (0.006 / 0.020) |
| **R7 seed 85** | measured | 15 | 0 / 3 / 2 | 2 | 3 | 1.7 / 1.9 / 1.7°; 4.9–5.2° | 1.03 / 1.28 / 1.29 | 55 | 0 / 0 / 0 / 0 / 6 / 0 / 9 | 0.129 / 0.136 (0.006 / 0.020) |
| R6 seed 85 (18.2) | off / measured | 7 / 16 | – / – / – (measured: line / steps L / push in 2 of 3) | 3 / 3 | 2 / 3 | 6.4 / 5.9 / 5.7° (`measured`); 10.1–11.1° | 1.05 / 1.28 / 1.27; 1.01 / 1.23 / 1.21 | 66 / 60 | 0 / 0 / 0 / 1 / 3 / 0 / 3; 2 / 2 / 0 / 2 / 2 / 0 / 8 | – |

**Heading drift** (16 seeds, `measured`): d0 / d1 / d2 14.2 / 10.4 / 11.4°/m mean (medians 10.1 / 8.7 / 9.9); signed
−6 / −0 / +3°; left turns 10 / 8 / 10 of 16; no fall; 1.4–1.6 s pitch 2.0 / 2.3 / 2.1°; 707 walks at 9.8–13.3°/m.

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R7 s85 d2** | 3 (9) | 2 (0) | **4** (28) | 3 (29) | 5 (26) | **17** | 27 / 3; 87; 2 | −0.024; +0.30; 0.175 / 0.177 | 2.0° (5.0°) |
| R7 s85 d0 | 2 (9) | 2 (0) | 6 (26) | 2 (30) | 6 (23) | 18 | 26 / 5; 65; 4 | −0.034; +0.30; 0.171 / 0.175 | 2.0° (5.3°) |
| R7 s85 d1 | 3 (11) | 3 (0) | 6 (26) | 2 (30) | 11 (21) | 25 | 26 / 5; 50; 4 | −0.028; +0.33; 0.173 / 0.175 | 2.2° (5.7°) |
| v3, zero action | 4 (10) | 4 (0) | 8 (24) | 9 (23) | 10 (20) | 35 | 25 / 7; 60; 5 | −0.045; +0.30 | 1.4° |

- Line / push falls: 2307 and 2607 (both backward, v3's draws), plus 2407 or 2907 for one student. 707 stands.
- Wander falls: backward except one; 707 at 3.6–3.7 s in every student, 2807 at 5.9 s in every student.

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 8 / 10 / 10 (R6 seed 85 8 / 8 / 8); d2 at
0.24 m/s 11, at 0.06–0.6 28.

**Teacher** `r7_labc_s1`: training-eval episode 354 steps at 303M (298–374), reward per step 5.32; walking falls 6 /
4, wander upright 5, route 8 (`off`), room passes 17 / 19; in range 1.03 / 1.28 / 1.29 and 1.03 / 1.30 / 1.30 m;
lean 3.4 / 2.0 / 5.0°.

**R7 gate, seed 85:**

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 3 | 2 (d0: 3 wander falls) | `off` yes, `measured` 2 of 3 |
| beats the zero-action v3 | 3 | 3 | **yes** |
| lean ≤ 3° | 3 (2.1–2.2°) | 3 (1.7–1.9°; 32 seeds 2.0–2.2°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** (wander 3 / 3) |
| drift ≤ 15°/m | – | 3 (10.4–14.2) | **yes** |
| all five | – | **2 (d1, d2)** | |

### 20.5 R7 seed 86 (`robot_v9_walk_r7_labc_s2`; graded 00:31–00:45)

**It replicates again: clean open floor, the least lean of the three, the wall still the miss.**
- **Open floor: 0 falls on both chains** (R6 seed 86: 0 / 1, 707 on `line_1m`).
- **Lean 1.0–1.1°** under `measured` (`line_1m` median; R6 seed 86 4.5–5.7°), 3.7–4.0° on 707 (R6 8.3–9.7°). The
  1.4–1.6 s pitch is 0.7–0.9°.
- **Walking falls 7 → 12 of 192** (R6 seed 86 10 → 13). All in the room: wander 7 / 6, cables 0 / 6.
  - Wander: 707 ×3 (backward, 3.7–3.8 s), 7 and 107 ×2 (backward, within 1.5 s of a contact).
  - Cables (`measured`): 6, after the cable, 5 backward, on 107, 207 ×3, 607, 707.
- **Gate:** b1r 2 of 3 on both chains (`off` d0, `measured` d2: 3 wander falls each). Beats v3 3 of 3 on both.
- **Drift 12.5 / 14.9 / 15.5°/m.** d2 misses the 15°/m term by 0.5. All three turn right in 12 of 16 walks
  (signed −13 / −17 / −23°), a right bias like seed 84's (R6 seed 86's drift was not measured).
- **32 seeds:** d0 18, d1 19, d2 19 of 160 (v3 35). Line / push 1 each (2307), wander 6–7, cables 7–8.

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r7_labc_s2 d0 | off | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 0 (8) | 3 | 21 | 0 % | 1.22 | 1.04 / 1.28 / 1.27 (0/0/0) | 2.6 / 0.8 / 3.9° | 0.13, 0 % | no: wander | **yes** |
| **r7_labc_s2 d0** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (6) | **3** | 21 | 0 % | 1.05 | 1.02 / 1.27 / 1.27 (0/0/0) | 2.7 / 0.9 / 4.0° | 0.14, 0 % | **PASS** | **yes** |
| r7_labc_s2 d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (7) | 2 | 21 | 0 % | 1.23 | 1.06 / 1.30 / 1.29 (0/0/0) | 2.2 / 0.6 / 3.7° | 0.13, 0 % | **PASS** | **yes** |
| r7_labc_s2 d1 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | 3 | 21 | 0 % | 1.08 | 1.03 / 1.28 / 1.27 (0/0/0) | 2.4 / 0.7 / 3.8° | 0.13, 0 % | **PASS** | **yes** |
| r7_labc_s2 d2 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (8) | 2 | 22 | 0 % | 1.24 | 1.05 / 1.29 / 1.28 (0/0/0) | 2.2 / 0.6 / 3.5° | 0.13, 0 % | **PASS** | **yes** |
| r7_labc_s2 d2 | measured | 0 | 0 / 0 | 0 | 0 | 3 (5) | 0 (8) | 3 (5) | 6 | 18 | 17 % | 1.07 | 1.03 / 1.28 / 1.28 (0/0/0) | 2.5 / 0.8 / 3.7° | 0.14, 0 % | no: wander | **yes** |

(d0 and d1 tie on the 8-seed `measured` grade; d0 is the best on 32 seeds, 18 against 19.)

**Against R6 seed 86** (8 seeds):

| family | chain | walking falls of 192 | 707: open floor / wander / cables | b1r gate | beats ref + fb | lean, 3 students; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R7 seed 86** | off | 7 | 0 / 3 / 0 | 2 | 3 | 1.1 / 1.1 / 1.2°; 3.5–3.9° | 1.05 / 1.29 / 1.28 | 64 | 0 / 0 / 0 / 0 / 7 / 0 / 0 | 0.110 / 0.147 (0.006 / 0.022) |
| **R7 seed 86** | measured | 12 | 0 / 3 / 1 | 2 | 3 | 1.0 / 1.0 / 1.1°; 3.7–4.0° | 1.03 / 1.28 / 1.27 | 60 | 0 / 0 / 0 / 0 / 6 / 0 / 6 | 0.112 / 0.148 (0.006 / 0.022) |
| R6 seed 86 (18.3) | off / measured | 10 / 13 | 0 / – / – ; 1 / – / – | 3 / 3 | 1 / 3 | 5.7 / 4.5 / 4.6° (`measured`); 8.3–10.2° | 1.11 / 1.24 / 1.28; 1.10 / 1.28 / 1.32 | 62 / 59 | 0 / 0 / 0 / 0 / 2 / 2 / 6; 1 / 0 / 0 / 0 / 5 / 2 / 5 | – |

**Heading drift** (16 seeds, `measured`): d0 / d1 / d2 12.5 / 14.9 / 15.5°/m mean (medians 9.2 / 11.8 / 11.1); signed
−13 / −17 / −23°; left turns 4 / 4 / 4 of 16; no fall; 1.4–1.6 s pitch 0.9 / 0.7 / 0.7°; 707 walks at 0.8–4.6°/m.

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R7 s86 d0** | 1 (8) | 1 (0) | 6 (26) | 2 (30) | 8 (24) | **18** | 28 / 5; 66; 4 | −0.031; +0.34; 0.172 / 0.166 | 1.1° (4.0°) |
| R7 s86 d1 | 1 (8) | 1 (0) | 7 (25) | 2 (30) | 8 (23) | 19 | 28 / 6; 70; 5 | −0.036; +0.35; 0.173 / 0.166 | 1.2° (3.8°) |
| R7 s86 d2 | 1 (4) | 1 (0) | 7 (25) | 3 (29) | 7 (24) | 19 | 29 / 6; 69; 3 | −0.028; +0.32; 0.175 / 0.167 | 1.2° (3.7°) |

- Line / push: 2307 only. Wander: backward except one; 707 (3.7–3.8 s) and 2807 (5.8–6.3 s) in every student.
- Cables split forward / backward (5 / 3 for d0).

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 9 / 8 / 6 (R6 seed 86 8 / 8 / 8); d0 at
0.24 m/s 7, at 0.06–0.6 27.

**Teacher** `r7_labc_s2`: training-eval episode 338 steps at 303M (294–376), reward per step 5.35; walking falls 2 /
4, wander upright 6, route 8 (`off`), room passes 20 / 20; in range 1.05 / 1.28 / 1.28 and 1.03 / 1.28 / 1.27 m;
lean 2.6 / 0.7 / 3.7°.

**R7 gate, seed 86:**

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 2 (d0: 3 wander falls) | 2 (d2: 3 wander falls) | 2 of 3 on each |
| beats the zero-action v3 | 3 | 3 | **yes** |
| lean ≤ 3° | 3 (1.1–1.2°) | 3 (1.0–1.1°; 32 seeds 1.1–1.2°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** (wander 3 / 3) |
| drift ≤ 15°/m | – | 2 (d2 15.5) | 2 of 3 |
| all five | – | **2 (d0, d1)** | |

### 20.6 R7 arm verdict (nine students, three seeds)

**Verdict: R7 is better than R6 on the open floor, in the cables and on 64 seeds, and worse at the wall.**
- **The b1r gate is 8 of 9 under `off` and 6 of 9 under `measured`** (R6 9 / 9). Every miss is the same term,
  `lab_wander` with 3 falls of 8, and every one of those three falls includes seed 707's backward onset fall.
- **Beats the zero-action v3: 6 of 9 under `off` and 9 of 9 under `measured`** (R6 3 / 8). Full passes (both): 5 /
  6 of 9 (R6 3 / 8).
- **Walking falls: 22 → 34 of 576** (`off` → `measured`), against R6's **21 → 42**. Every R7 fall is in `lab_wander` or
  `lab_cables`: no line, steps, turn, push or route fall on any student or chain.
- **The section-19 gate, all five terms under `measured`: 5 of 9 students** (seed 84 d1; seed 85 d1, d2; seed 86 d0,
  d1). Per term: b1r 6 of 9, beats v3 9, lean 9, 707 open floor 9, drift 6.
- **On 64 seeds every seed's best student beats R6's same seed:** 30 / 38 / 34 of 320 under `measured` (R6 38 /
  49 / 59) and 23 / 30 / 25 under `off` (R6 38 / 41 / 47); v3 64 / 58.

**Per term** (students meeting it, of 9):

| term | `off` | `measured` | R6 (`off` / `measured`) | met? |
|---|---|---|---|---|
| b1r gate | 8 | 6 | 9 / 9 | no: 3 students with 3 wander falls (each: 707 + 2) |
| beats the zero-action v3 | 6 | 9 | 3 / 8 | yes under `measured` |
| lean ≤ 3° (`line_1m` median, 1.4–1.6 s) | 9 (1.1–2.2°) | 9 (1.0–2.0°) | – / 0 (3.3–6.4°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 of 3 | every card 0 of 3 | `measured`: 707 on line / steps / push in 13 of R6's 42 falls | **yes** |
| drift ≤ 15°/m (16 seeds, `measured`) | – | 6 (mean 14.5°/m; 10.4–22.6) | – (seed 84: 22.6–49.9) | 6 of 9 |
| all five | – | **5** | – | |

**Arm totals** (per chain):

| arm (students) | chain | walking falls of 576 | per student | b1r gate | beats ref + fb (= beats v3) | both | lean, `line_1m` median (507/607/707 median) | in range, mean m | room passes of 216 | line / steps L / steps R / push / wander / route / cables falls | wander: touching episodes survived | 0.03–0.3 kick falls at 0.12, of 288 | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R7 (9)** | off | **22** | 2.4 | 8 | 6 | 5 | 1.6° (3.7°) | 1.03 / 1.27 / 1.26 | 189 | 0 / 0 / 0 / 0 / 16 / 0 / 6 | 49 of 59 | | 0.120 / 0.142 (0.006 / 0.021) |
| **R7 (9)** | measured | **34** | 3.8 | 6 | **9** | 6 | **1.7°** (3.6°) | 1.01 / 1.26 / 1.25 | 178 | 0 / 0 / 0 / 0 / 19 / 0 / 15 | 47 of 57 | 77 | 0.122 / 0.143 (0.006 / 0.021) |
| R6 (9; 18.4) | off | 21 | 2.3 | 9 | 3 | 3 | – (7.4°) | 1.07 / 1.26 / 1.26 | 197 | 1 / 0 / 0 / 2 / 5 / 2 / 11 | 63 of 65 | | (0.022 / 0.024, seed 84) |
| R6 (9; 18.4) | measured | 42 | 4.7 | 9 | 8 | 8 | 4.6° (7.5°) | 1.05 / 1.23 / 1.21 | 184 | 6 / 2 / 0 / 5 / 9 / 2 / 18 | 58 of 62 | 65 | |
| v3, zero action (per subject) | off / measured | 6 / 9 | | PASS / PASS | – | – | 1.4° (1.1 / 1.4°) | 1.00 / 1.26 / 1.26; 0.90 / 1.09 / 1.09 | 17 / 17 | | | 13 of 32 | 0 |

- **Seed 707** has 12 of R7's 34 `measured` falls (wander 9, cables 3) and 8 of 22 under `off` (wander 8). R6's
  707 had 30 of 42, 11 of them on the open floor.
- **The wander falls are backward** (19 of 19 under `measured`): 707's at 3.6–3.9 s with no contact, the rest within
  1.5 s of a wall contact or late in the episode. R6's were forward. See 20.2 for the pitch chain at a contact.
- **The cables** are R7's other room cost on 8 seeds (15 against R6's 18 under `measured`, but 9 of them in seed 85),
  and its gain on 64 seeds (8 / 15 / 17 against 15 / 19 / 23).
- **Kicks** at 0.03–0.3 / 0.12 m/s: 77 of 288, 8.6 per student (R6 65, 7.2; the zero action 13 of 32): a little
  worse than R6.
- **The posture:** the policy holds 0.006 rad of pitch-chain action on average against R6's 0.022 rad, and the
  torso stands 1.0–2.0° from upright on `line_1m` against R6's 3.3–6.4°.

**The 64-seed margin** (best student of each seed: seed 84 d1 and seed 86 d0 by the 8-seed grade with the 32-seed
sample as tie-break, seed 85 d2; seeds 100 i + 7, i < 64; falls of 64, passes in brackets; probe = falls of 64 and
mean travel at 0.12 / 0.18 / 0.24 m/s):

| subject | chain | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | card falls of 320 | probe 0.12 | probe 0.18 | probe 0.24 |
|---|---|---|---|---|---|---|---|---|---|---|
| v3, zero action | measured | 5 (18) | 5 (0) | 16 (48) | 18 (45) | 20 (39) | 64 | 4, 0.90 m | 5, 1.12 | 5, 1.12 |
| **R7 seed 84 d1** | measured | 3 (10) | 3 (0) | 11 (53) | 5 (58) | **8** (52) | **30** | 1, 0.87 | 2, 1.15 | 2, 1.14 |
| R7 seed 85 d2 | measured | 4 (16) | 3 (0) | 10 (54) | 6 (57) | 15 (47) | 38 | 2, 0.90 | 3, 1.16 | 3, 1.17 |
| R7 seed 86 d0 | measured | **1** (19) | **1** (0) | 11 (53) | **4** (60) | 17 (45) | 34 | 2, 0.95 | 2, 1.23 | 2, 1.23 |
| R6 seed 84 d1 (18.4) | measured | 6 (16) | 6 (0) | **5** (59) | 6 (58) | 15 (48) | 38 | 0, 0.98 | 3, 1.17 | 2, 1.14 |
| R6 seed 85 d2 (18.4) | measured | 7 (7) | 6 (0) | 7 (57) | 10 (54) | 19 (43) | 49 | 2, 0.87 | 3, 1.12 | 5, 1.11 |
| R6 seed 86 d2 (18.4) | measured | 9 (21) | 7 (0) | 12 (52) | 8 (56) | 23 (37) | 59 | 2, 0.98 | 7, 1.15 | 5, 1.14 |
| v3, zero action | off | 3 (13) | 2 (0) | 16 (48) | 11 (52) | 26 (33) | 58 | 3, 0.94 | 2, 1.16 | 2, 1.16 |
| **R7 seed 84 d1** | off | 1 (12) | 1 (0) | 10 (54) | 4 (60) | 7 (51) | **23** | 1, 0.92 | 1, 1.17 | 1, 1.16 |
| R7 seed 85 d2 | off | 1 (14) | 2 (0) | 14 (50) | 4 (58) | 9 (46) | 30 | 2, 0.91 | 1, 1.20 | 1, 1.19 |
| R7 seed 86 d0 | off | 1 (13) | 1 (0) | 14 (50) | 4 (59) | 5 (55) | 25 | 3, 0.94 | 1, 1.24 | 1, 1.20 |
| R6 seed 84 d1 (18.4) | off | 5 (14) | 4 (0) | 7 (57) | 5 (58) | 17 (43) | 38 | 1, 0.97 | 2, 1.18 | 3, 1.15 |
| R6 seed 85 d2 (18.4) | off | 4 (6) | 4 (0) | 6 (58) | 10 (54) | 17 (40) | 41 | 1, 0.97 | 3, 1.18 | 3, 1.16 |
| R6 seed 86 d2 (18.4) | off | 5 (23) | 4 (0) | 12 (52) | 11 (52) | 15 (47) | 47 | 0, 1.00 | 2, 1.18 | 2, 1.16 |

- **Where R7 gains:** line / push 1–4 against R6's 4–9 (and v3's 2–5), cables 5–17 against 15–23, route 4–6
  against 5–11.
- **Where it loses:** wander 10–14 against R6's 5–12 (v3 16). R7's wander is the same on all three seeds (10–14);
  R6's ranged 5–12.

**The wall on 64 seeds** (`measured`):

| subject | wander falls | touching episodes survived / touched | fires | falls ≤ 3 s after a fire | back-off speed m/s | turn rate × side rad/s | mean abs a engaged / not |
|---|---|---|---|---|---|---|---|
| v3, zero action | 16 | 40 / 55 (73 %) | 143 | 9 | −0.030 | +0.32 | – |
| R7 seed 84 d1 | 11 | 43 / 53 (81 %) | 133 | 5 | −0.029 | +0.29 | 0.168 / 0.161 |
| R7 seed 85 d2 | 10 | 46 / 55 (84 %) | 135 | 4 | −0.029 | +0.31 | 0.176 / 0.176 |
| R7 seed 86 d0 | 11 | 47 / 57 (82 %) | 128 | 6 | −0.025 | +0.35 | 0.173 / 0.166 |
| R6 seed 84 / 85 / 86 (18.4) | 5 / 7 / 12 | 53 / 58 (91 %), 46 / 53 (87 %), 44 / 55 (80 %) | 111 / 116 / 141 | 2 / 3 / 9 | −0.029 / −0.020 / −0.022 | +0.34 / +0.29 / +0.29 | – |

- R7 keeps 8–11 of R6's ~15-point survival gain over v3 (81–84 % against 73 %; R6 80–91 %). The turn is achieved
  as well as at zero action; the back-off is v3's. |a| is the same engaged and not.

**What the margin means for a fresh 8-seed grade** (*estimated*, 18.4's method: binomial from the 64-seed rates,
terms independent; P(line ≤ 2 falls) P(push ≤ 2) P(wander ≤ 2 falls) P(route ≤ 2 falls) — 18.4's numbers use the
route falls):

| subject | `measured` | `off` |
|---|---|---|
| R7 seed 84 d1 | 0.83 | 0.87 |
| R7 seed 85 d2 | 0.84 | 0.74 |
| R7 seed 86 d0 | 0.85 | 0.75 |
| R6 seed 84 d1 / 85 d2 / 86 d2 (18.4) | 0.89 / 0.78 / 0.67 | 0.90 / 0.84 / 0.68 |
| the zero-action v3 | 0.39 | 0.58 |

- **R7's risk is almost all wander** (the line, push and route terms are 0.97–1.00; wander 0.75–0.88). Its chance is
  the same for all three seeds (0.83–0.85 under `measured`), where R6's went 0.89 → 0.67.
- Under `off`, seeds 85 and 86 have 14 wander falls of 64 (0.75).
- **The thin travel term** is seed 84 d1 at 0.12 m/s: 0.87 m under `measured` against the 0.85 bar (R6 seed 85 had
  the same 0.87).

**Recommendation** (written before R7B; R7B's result in 20.7 does not change items 1 and 2, see 20.8):
1. **R7 replaces R6 as the walking recipe.** On 64 seeds it falls less on every seed and both chains (30–38 against
   38–59 `measured`, 23–30 against 38–47 `off`). It removes what R6 left on the open floor (707, the lean, the left
   drift), and its pass chance does not depend on the seed. What it gives up is exactly located:
   - **`lab_wander`:** b1r gate 6 of 9 under `measured` against R6's 9 of 9; 64-seed wander 10–14 against 5–12;
     touching episodes survived 81–84 % against 80–91 %. All of R7's wander falls are backward.
   - **The 0.03–0.3 kick probe:** 77 against 65 of 288.
   - **Cables on 8 seeds for seed 85** (9), though the 64-seed cables are better than R6's on every seed.
2. **The next single change, ranked:**
   1. **R7B (pitch scale 0.075)**, already queued: the direct test of whether more pitch authority returns the
      wall. The counterfactual (19.3) predicts a small gain (touching survival 80–82 % at 0.075 against 86–88 % at
      0.05 there), so it may not.
   2. **Seed 707's wander draw** is the b1r gate's whole miss: each of the three failing students has 707 + two
      contact falls. It falls backward at 3.6–3.9 s in every R7 and R7Z student (and in every restricted
      counterfactual row of 19.3), with no contact. A diagnosis of that draw (the seed-707 script, no training)
      should come before another arm.
   3. **Engagement-gated pitch authority** (the planned follow-up) ranks below these. 20.2 shows that R6's wall
      benefit is a forward hip-pitch posture (−0.03 rad) held *before* the contact, not a reaction after it, and the
      reaction was engaged within 1 s in only 3 of R7's 6 falling contacts.
   4. **R7 + kicks 0.03–0.3 for drift:** not needed now. The drift term is met by 6 of 9 (mean 14.5°/m), and R6K
      paid for its drift gain with room falls.
   5. **R7 + pitch hinge:** dropped. The hinge prices |torso pitch| beyond 5°, and R7 stands at 1–2°; it would not
      bind.

### 20.7 R7B: pitch scale 0.075 (`robot_v9_walk_r7b_labc`, seed 84; graded 01:40–02:00)

**The run.** R7 seed 84's line with `--walk-ref-residual-pitch 0.075`, 303M steps. The referee's scale vector is
0.075 on the six pitch joints and 0.15 elsewhere (checked from its config.json). **Hypothesis:** 0.075 gets back
the wall survival that 0.05 lost and keeps the open floor clean.

**Verdict: half supported.** The wall comes most of the way back; the open floor does not stay clean.
- **The wall:** wander 3 / 5 falls on 8 seeds (R7 4 / 7); 19 of 21 touching episodes survive under `measured`.
  On 32 seeds wander is 2–4 of 32 (R6 d1 2, R7 d1 7) with 26 of 27 touching episodes surviving for d2. On 64
  seeds d2 falls 9 in wander (R6 seed 84 d1 5, R7 d1 11): 48 of 56 touching episodes (86 %; R6 91 %, R7 81 %).
- **The b1r gate is 3 of 3 on both chains** (R7 3 / 2), and every student beats v3 on both (travel 1.06 / 1.32 /
  1.32 m in range, the most of any seed-84 student).
- **The lean comes back over the gate:** `line_1m` median 3.1–3.3° under `measured` (2.7–3.0° `off`), 6.9–7.5° on
  707; 3.9–4.0° on 32 seeds. The 1.4–1.6 s pitch is 3.8–4.0° (R6 4.0–4.9°, R7 2.3–2.5°).
- **Seed 707 falls on the open floor again**, late and sideways (line 1, push 2 under `measured` at 11.0–12.5 s;
  line 1, push 1 under `off`), not R6's forward onset fall. Under `measured` 707 has 9 of R7B's 13 falls (wander 3,
  backward at 10.4 s; cables 3, forward).
- **The posture is half of R6's:** pitch-chain |a| 0.161 = 0.012 rad (R7 0.006, R6 0.022); on `line_1m` hip pitch
  −0.11 / −0.13 action = −0.008 / −0.010 rad, knee +0.17 / +0.23 = +0.013 / +0.017 rad, ankle +0.07 / +0.06.
- **At a wall contact** (`contact.py`, 64 seeds, as 20.2): R7B holds hip pitch at −0.014 / −0.016 rad through the
  contact (R6 −0.03, R7 −0.002), with no change between the seconds before and after (−0.001 / +0.000 rad). In its 5
  falling contacts the hip pitch moves backward by +0.004 / +0.003 rad in the second after, as R7's fallers did;
  the reaction was engaged within 1 s in 2 of the 5.
- **Drift 10.6 / 15.1 / 16.1°/m** (medians 8.8 / 7.6 / 5.9), no bias (10 / 8 / 6 of 16 left). d1's mean holds 707's
  spin and fall (93°/m).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats ref + fb |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r7b_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (8) | 1 | 23 | 0 % | 1.40 | 1.08 / 1.34 / 1.35 (0/0/0) | 5.8 / 4.1 / 7.5° | 0.16, 0 % | **PASS** | **yes** |
| r7b_labc d0 | measured | 0 | 0 / 0 | 0 | 1 | 2 (6) | 0 (8) | 1 (7) | 4 | 21 | 25 % | 1.23 | 1.06 / 1.32 / 1.32 (0/0/0) | 6.0 / 4.0 / 7.2° | 0.16, 0 % | **PASS** | **yes** |
| r7b_labc d1 | off | 1 | 0 / 0 | 0 | 1 | 1 (7) | 0 (8) | 1 (5) | 4 | 20 | 25 % | 1.42 | 1.08 / 1.34 / 1.34 (0/0/0) | 5.7 / 4.0 / 7.1° | 0.15, 0 % | **PASS** | **yes** |
| r7b_labc d1 | measured | 1 | 0 / 0 | 0 | 1 | 2 (6) | 0 (8) | 2 (6) | 6 | 20 | 33 % | 1.30 | 1.05 / 1.32 / 1.32 (0/0/0) | 5.8 / 4.0 / 6.9° | 0.16, 0 % | **PASS** | **yes** |
| r7b_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (7) | 1 | 22 | 0 % | 1.45 | 1.08 / 1.35 / 1.34 (0/0/0) | 5.8 / 4.3 / 7.7° | 0.15, 0 % | **PASS** | **yes** |
| **r7b_labc d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (6) | **3** | 21 | 67 % | 1.22 | 1.06 / 1.32 / 1.32 (0/0/0) | 5.9 / 4.2 / 7.5° | 0.16, 0 % | **PASS** | **yes** |

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R7B d2** | 2 (12) | 2 (0) | **2** (30) | 3 (29) | 8 (23) | **17** | 27 / 1; 72; 1 | −0.024; +0.27; 0.192 / 0.189 | 4.0° (7.5°) |
| R7B d0 | 2 (13) | 3 (0) | 4 (28) | 2 (30) | 6 (24) | 17 | 27 / 3; 63; 2 | −0.029; +0.26; 0.193 / 0.189 | 3.9° (7.2°) |
| R7B d1 | 4 (16) | 3 (0) | 4 (28) | 3 (29) | 10 (20) | 24 | 27 / 3; 59; 2 | −0.028; +0.26; 0.192 / 0.188 | 3.9° (6.9°, falls) |

- Line / push: 2307 and 2607 in every student (v3's draws), plus 707 (sideways, 11–12.5 s) for d0 / d1 and 807 for d1.
- Wander: 707 at 10.4 s and 2807 at 5.5 s in every student, all backward.

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 7 / 10 / 8; d2 at 0.24 m/s 10, at 0.06–0.6 28.

**64 seeds, d2:** `measured` line 2 (24), push 2 (0), wander 9 (55), route 4 (60), cables 16 (47): **33 of 320**; probe
2, 0.95 / 3, 1.20 / 2, 1.21 m. `off`: 3 (24), 1 (0), 8 (56), 5 (59), 10 (51): **27**; probe 2, 0.98 / 1, 1.23 / 1, 1.21.
Estimated fresh 8-seed pass (18.4's card terms): 0.90 `measured`, 0.91 `off`.

**Teacher** `r7b_labc`: training-eval episode 354 steps at 303M (311–371), reward per step 5.48; walking falls 3 / 5,
wander upright 6, route 8 (`off`), room passes 21 / 19; in range 1.08 / 1.36 / 1.35 and 1.06 / 1.33 / 1.33 m; lean
6.0 / 4.3 / 7.4°.

**R7B gate:**

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 3 | 3 | **yes** |
| beats the zero-action v3 | 3 | 3 | **yes** |
| lean ≤ 3° | 3 (2.7–3.0°) | 0 (3.1–3.3°; 32 seeds 3.9–4.0°) | **no** under `measured` |
| seed 707 open-floor falls ≤ 1 of 3 per card | line 1, push 1 | line 1, **push 2** | **no** under `measured` (push) |
| drift ≤ 15°/m | – | 1 (d0 10.6; d1 15.1, d2 16.1) | 1 of 3 |
| all five | – | **0** | |

**Seed 84 side by side** (pitch scale; 8 seeds × nine cards unless marked; `measured` unless marked; "best" = the
family's best student on 32 seeds):

| arm | pitch scale | walking falls of 192, `off` → `measured` | open-floor falls, `off` / `measured` | 707: open floor / all (`measured`) | lean, `line_1m` median, 3 students; 707 | 1.4–1.6 s pitch | drift °/m, 3 students; mean | wander touched / survived: 8 seeds; 32 seeds best | cables: 8 seeds; 32 seeds best | 32 seeds, best, falls of 160 | 64 seeds, best, of 320 `measured` / `off` | pitch-chain hold (rad): mean abs a; hip pitch at a contact | b1r `off` / `measured` | R7 gate, all five |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| R6 | 0.15 | 4 → 13 | 2 / 6 | 6 / 11 | 4.1 / 3.5 / 3.3°; 7.5–8.5° | 4.0–4.9° | 49.9 / 30.2 / 22.6; 34.2 | 19 / 19; 28 / 26 | 5; 8 | 20 (d1) | 38 / 38 | 0.022; −0.03 | 3 / 3 | 0 |
| **R7B** | **0.075** | 6 → 13 | 2 / 3 | 3 / 9 | 3.2 / 3.1 / 3.3°; 6.9–7.5° | 3.8–4.0° | 10.6 / 15.1 / 16.1; 13.9 | 21 / 19; 27 / 26 | 5; 8 | **17** (d2, d0) | 33 / 27 | 0.012; −0.015 | **3 / 3** | 0 |
| **R7** | **0.05** | 5 → **7** | **0 / 0** | **0** / 3 | 1.9 / 1.7 / 2.0°; 5.4–5.8° | 2.3–2.5° | 16.4 / 13.0 / 22.6; 17.3 | 18 / 14; 26 / 20 | **0**; **3** | 19 (d1) | **30 / 23** | 0.006; −0.002 | 3 / 2 | **1** |
| R7Z (267M) | 0 | 10 → 11 | 0 / 0 | 0 / 3 | 1.9 / 1.9 / 1.9°; 1.3° | −1.4° | 14.0 / 12.9 / 12.4; 13.1 | 21 / 17; 27 / 20 | 4; 10 | 22 (d0) | – | 0; 0 | 2 / 2 | **2** |
| v3, zero action | – | 6 / 9 per subject | 1 / 4 per subject | – | 1.4° | −1.4° | 11.8 | 6 / 6; 25 / 18 | 3; 10 | 35 | 64 / 58 | – | PASS / PASS | – |

**Reading.**
- **One variable, the pitch posture, trades the wall against the open floor.** As the pitch authority goes 0 → 0.05 →
  0.075 → 0.15, the policy holds 0 → 0.006 → 0.012 → 0.022 rad of pitch-chain action and stands at −1.4 → 2.4 →
  3.9 → 4.0–4.9° of torso pitch. Touching wander episodes survive 74 → 77 → 96 → 93 % (32 seeds, best student), and
  64-seed wander falls go 11 (R7) → 9 (R7B) → 5 (R6). The open floor goes the other way: 707 stands at 0 and 0.05,
  falls late at 0.075 and at the onset at 0.15, and the lean crosses 3° between 0.05 and 0.075.
- **The cables do not follow it:** R7 at 0.05 is the best (3 of 32, 0 of 24 on 8 seeds); R7Z and R7B have 8–10.
- **On 64 seeds R7 is still the best seed-84 subject** (30 / 23 against R7B's 33 / 27 and R6's 38 / 38). R7B's lead on
  32 seeds (17 against 19) is within noise, and on 64 seeds R7B's wander (9) is only 2 better than R7's (11) while its
  cables are 8 worse (16 against 8).

### 20.8 Recommendation (after R7B)

1. **R7 at 0.05 replaces R6 as the walking recipe.** It is the only seed-84 setting that meets the lean and 707 terms
   on both chains, it has the fewest 64-seed falls of every seed-84 subject (30 / 23 of 320), and the arm passes all
   five section-19 terms with 5 of 9 students against R6's 0 (R6 fails the lean on every student). Its cost is the wall:
   b1r gate 6 of 9 under `measured` (each miss = seed 707's wander draw + two contact falls) and 81–84 % of touching
   wander episodes surviving on 64 seeds against R6's 80–91 %.
2. **R7B (0.075) is not adopted.** It returns the b1r gate to 3 of 3 and the 32-seed wall to R6's level, but fails the
   lean (3.1–3.3°) and 707 (push 2 of 3) terms under `measured`, meets drift with 1 of 3, and is no better than R7 on 64
   seeds (33 against 30). One seed only; the trade it shows is the posture, which a second seed would not remove.
3. **The next single change, ranked:**
   1. **Diagnose seed 707's `lab_wander` draw** (the seed-707 script, no training). It is one of the three wander
      falls of every student that misses the b1r gate, it falls backward with no contact in every R7 and R7Z student
      (3.6–3.9 s) and in R7B (10.4 s), and in every restricted row of the counterfactual (19.3). Fixing it alone would
      have given R7 9 of 9 on the b1r gate under `measured` (every failing student had exactly 3).
   2. **Pitch authority gated on the wall reaction** (the planned follow-up), at 0.05 off the reaction and about 0.10–
      0.15 while it is engaged. 20.2 and 20.7 show what it must buy: a forward hip-pitch hold of 0.015–0.03 rad, which
      at 0.075–0.15 the policies keep for the whole episode and which costs the open floor. A gate would confine it to
      the reaction. Its ceiling is limited: the reaction was engaged within 1 s in only 3 of R7's 6 and 2 of R7B's 5
      falling contacts, so at best it removes about half of the contact falls (about 3 of R7's 11 wander falls on 64
      seeds, plus whatever 707 is).
   3. **R7 + kicks 0.03–0.3 for drift:** not needed. Drift is met by 6 of 9 R7 students (mean 14.5°/m), and kicks
      cost R6K room falls.
   4. **R7 + pitch hinge:** dropped. The hinge prices |torso pitch| beyond 5°; R7 stands at 1–2°.

## 21. Reaction-gated pitch authority (R8) (2026-12-23 night; job files only)

**Question.** R7 (pitch authority 0.05 rad) fixed the open floor and lost the wall: 14 of 18 touching wander
episodes survive under `measured` against R6's 19 of 19 (§20.1), every wall fall backward. R6 (0.15 everywhere)
survives the wall but leans 6° and falls forward on calibration-offset draws. Can the pitch chain get R6's
authority only around a wall contact, gated by v3's own reaction (§16), and keep R7's open floor? Is the reaction
level h in time for that, or is the helpful pitch action in the 0.02–0.2 s between the contact and the shoulder
trigger?

**Answer.**
- **h is in time.** The shoulder trigger fires a median 0.02 s after the first arm contact (p90 0.16–0.17 s). 93 %
  of R6's post-contact pitch-chain action (1.5 s) comes after it (21.1). Every arm-first R7 wall fall became
  unrecoverable 0.86–1.94 s after the contact, with h already at 1 (and 1807, leaning on furniture for 6 s, at h 1). The R7 falls that h misses are leg-first contacts with low
  furniture (shoulders ≤ 1 tick) and the walk-onset draw 707. No shoulder threshold sees those, so a lower threshold
  buys nothing.
- **But the gate does not bring back R6's wall survival on R6's own students** (21.2; counterfactual, trained at
  0.15). With pitch 0.05 + 0.10 h, 82 / 88 % of touching episodes survive: 0.05's 86 / 88 %, not R6's 93 / 92 %.
  Holding h for 0.5 or 1 s, or stepping to full authority at the trigger, does no better (75–85 %).
- **The inverse keeps it.** 0.15 while walking and 0.05 while reacting gives 89 / 92 %. R6's wall benefit comes from
  what its pitch authority does *before* the contact: its posture, +3.0° torso pitch at the contact against R7's
  0.0°. It does not come from the pitch action during the reaction. The same lean is what R7 removed on purpose.
- **On R7's own student** (trained at 0.05), gating up to 0.15 at grading time adds wander falls (7 → 9 of 32). The
  policy never saw the extra authority.
- **Built anyway, as asked, default off:** `--walk-ref-residual-pitch-react S2`. The sagittal chain's scale is
  `S1 + (S2 − S1) h`, with S1 = `--walk-ref-residual-pitch` and h the reaction level in the reference state, in both
  envs. There is no hold parameter (21.3). Off and react = pitch are bit-identical to the parent 69e644bf (21.5).
  Parity R34 passes.
- **What the policy can condition on:** not h. Its observation carries the operator's command, not the reaction's,
  and the gait clock is unchanged by the reaction. It can only infer the reaction from its leg encoders: they walk
  the back-off and the turn while the command channel still says forward. A genuinely unused slot exists (21.4).
  It is left alone in R8.
- **Arm R8** (job files, not queued): R7's line plus `--walk-ref-residual-pitch-react 0.15`, seeds 84–86, three
  distils each. The counterfactual gives it no support: it can only work if training finds a reaction-specific
  pitch response that R6 never needed (21.6).

### 21.1 Contact timing (measured; R6 d1 and R7 d1 students, `lab_wander`, 32 seeds, `measured`)

**Method.**
- A read-only wrapper of `eval_precision.main()` (`/tmp/r8w/timing.py`) logs every control tick right after the
  env's `_walk_ref_tick`: h, the timer, the turn side, the shoulders' deflection from their baselines, the torso pitch
  (forward +), the robot bodies touching the world, and the action.
- *Events* are first world contacts after ≥ 1 s without any (§16.2's definition). *Detected* means a new trigger
  (the timer reset) within 0.5 s.
- The pitch chain's action is the deviation from its mean over the second before the contact, in rad (action × the
  run's scale).
- *Unrecoverable* is the tick from which |torso pitch| stays above 15° to the fall.
- The wrapper reproduces the 32-seed rows: R6 d1 2 falls, R7 d1 7 falls.

| | R6 d1 (0.15) | R7 d1 (0.05) |
|---|---|---|
| wander falls; touched episodes survived | 2; 26 / 28 | 7; 20 / 26 |
| contact events (arm / leg) | 61 (49 / 12) | 60 (52 / 8) |
| already reacting at contact | 7 | 9 |
| detected ≤ 0.5 s: n; delay median / p75 / p90 / max | 33; 0.02 / 0.04 / 0.16 / 0.38 s | 37; 0.02 / 0.04 / 0.17 / 0.42 s |
| detected on the contact tick / ≤ 0.02 s | 4 / 22 | 3 / 26 |
| not detected (arm / leg) | 21 (10 / 11) | 14 (7 / 7) |
| mean h after a detected contact, +0.02 / 0.04 / 0.1 / 0.2 / 0.5 s | 0.09 / 0.17 / 0.40 / 0.83 / 0.98 | 0.08 / 0.17 / 0.43 / 0.86 / 0.98 |
| pitch chain \|dev\| (rad, mean of 6 channels), 0–0.04 / 0.04–0.1 / 0.1–0.2 / 0.2–0.5 / 0.5–1 / 1–1.5 s | 0.022 / 0.024 / 0.024 / 0.016 / 0.011 / 0.015 | 0.006 / 0.007 / 0.007 / 0.005 / 0.004 / 0.004 |
| share of the pitch chain's \|dev\| (1.5 s after a detected contact) before the trigger | 7.2 % (2.8 s of 49 s) | 5.7 % |
| torso pitch at contact, median; minimum over 1.5 s, median (p10) | **+3.0°**; −0.7° (−3.3°) | **0.0°**; −3.8° (−6.5°) |
| events followed by a fall within 3 s | 0 | 4 |

- **R6's action after a contact is small and spread out.** Hip pitch drifts +0.003…+0.009 rad (L), knee
  +0.001…+0.007, with no sharp transient at the impact. Its |dev| is largest in the first 0.2 s, while h is still
  ramping (0.09 → 0.83).
- **Every R7 wander fall** (`falls.py`):

| seed | what | trigger | unrecoverable (\|pitch\| > 15° for good) | h then |
|---|---|---|---|---|
| 2207 | L forearm on a wall | +0.04 s | +0.86 s after the contact | 1.00 |
| 2607 | L forearm | +0.32 s | +0.96 s | 1.00 |
| 2807 | L forearm, already reacting (fires at 5.2, 5.3, 9.0, 9.2 s) | engaged | +1.94 s | 1.00 |
| 1807 | head on furniture, 4 fires from 16.8 s | engaged | 21.9 s, falls at 27.6 s | 1.00 |
| 107 | feet and thighs on low furniture | none (shoulders ≤ 1 tick) | +2.26 s | 0 |
| 807 | feet, thighs, torso (489 contact ticks) | none (shoulders ≤ 1 tick) | 24.5 s | 0 |
| 707 | no contact, 3.5 s (before the detector arms at 4 s) | – | – | 0 |

- **The two R6 falls:**
  - 2807: forearm contact, reacting (h 1) when it toppled.
  - 1107: a foot contact, no trigger.

**Answer to the timing question.** The helpful pitch action, if it is the post-contact one, happens after h rises.
Only 6–7 % of it falls between the contact and the trigger, and the falls tip over long after h reached 1. Gating
on h is not too late. A lower shoulder threshold would catch no fall: the undetected falls are leg contacts that
leave the shoulders within a tick. "During non-forward commands" is the reaction's own back-off and turn, which is
h. But 21.2 shows the post-contact action is not where R6's benefit is.

### 21.2 Counterfactual on R6's students (trained at 0.15 on every joint; measured)

**Method.** The CPU referee, `--servo-chain measured`, 32 seeds (100 i + 7).
- A grading wrapper (`/tmp/r8w/cf.py`) sets the env's per-joint scale every tick, right after the reference's tick:
  pitch chain `0.05 + 0.10 g`, the other joints the run's 0.15.
- The rollout is otherwise the referee's. The policy is the student as trained, so its pitch actions are 0.15-trained
  actions.
- g = 1 and g = 0 reproduce §19.3's "as trained" and 0.05 rows exactly, falls by seed and lean.
- Lean: the `line_1m` median tilt at 1.4–1.6 s (`tilt.py`'s window).
- Wall survival: wander episodes with any robot–world contact that did not fall.

| student | pitch scale | line_1m falls (seeds) | lean median (707) | lab_wander falls (seeds) | wander survived / touched | wander episodes / ticks with g > 0 |
|---|---|---|---|---|---|---|
| R6 d1 | 0.15 (as trained; §19.3) | 4 (707, 2307, 2607, 2907) | 4.1° (7.5°) | 2 (1107, 2807) | 26 / 28 (93 %) | – |
| R6 d1 | 0.05 (§19.3) | 2 (2307, 2607) | 1.3° (3.4°) | 5 (207, 707, 1207, 2807, 3007) | 24 / 28 (86 %) | – |
| R6 d1 | **0.05 + 0.10 h** | 2 (2307, 2607) | 1.3° (3.4°) | 6 (+2007) | 23 / 28 (82 %) | 19 / 6909 |
| R6 d1 | 0.05 + 0.10 max(h over 0.5 s) | 2 | 1.3° (3.4°) | 8 (+1507, 2007, 2307) | 21 / 28 (75 %) | 19 / 7275 |
| R6 d1 | 0.05 + 0.10 max(h over 1.0 s) | 2 | 1.3° (3.4°) | 7 (+2007, 2307) | 22 / 28 (79 %) | 19 / 7632 |
| R6 d1 | 0.05 + 0.10 [1 while the timer runs, else h] | 2 | 1.3° (3.4°) | 7 (+2007, 2307) | 22 / 28 (79 %) | 19 / 6472 |
| R6 d1 | *inverse: 0.15 − 0.10 h* | (= as trained) | (= as trained) | 3 (1107, 1507, 2807) | 25 / 28 (89 %) | – |
| R6 s1 d2 | 0.15 (as trained; §19.3) | 5 (707, 2307, 2407, 2607, 2907) | 6.3° (10.1°) | 2 (1907, 2807) | 23 / 25 (92 %) | – |
| R6 s1 d2 | 0.05 (§19.3) | 2 (2307, 2607) | 1.4° (4.3°) | 3 (707, 807, 2807) | 23 / 26 (88 %) | – |
| R6 s1 d2 | **0.05 + 0.10 h** | 2 (2307, 2607) | 1.4° (4.3°) | 3 (707, 807, 2807) | 23 / 26 (88 %) | 21 / 7939 |
| R6 s1 d2 | 0.05 + 0.10 max(h over 0.5 s) | 2 | 1.4° (4.3°) | 5 (+1107, 2207) | 21 / 26 (81 %) | 21 / 8477 |
| R6 s1 d2 | 0.05 + 0.10 max(h over 1.0 s) | 2 | 1.4° (4.3°) | 4 (+1107) | 22 / 26 (85 %) | 21 / 8887 |
| R6 s1 d2 | 0.05 + 0.10 [1 while the timer runs, else h] | 2 | 1.4° (4.3°) | 6 (+1107, 2507, 3007) | 20 / 26 (77 %) | 21 / 7441 |
| R6 s1 d2 | *inverse: 0.15 − 0.10 h* | (= as trained) | (= as trained) | 2 (1907, 2807) | 23 / 25 (92 %) | – |
| R7 d1 | 0.05 (as trained) | 3 (2307, 2607, 2907) | 2.2° (5.4°) | 7 (107, 707, 807, 1807, 2207, 2607, 2807) | 20 / 26 (77 %) | – |
| R7 d1 | *0.05 + 0.10 h (on a 0.05-trained policy)* | 3 | 2.2° (5.4°) | 9 (+2007, 2307) | 18 / 26 (69 %) | 22 / 7741 |

- **The open floor is untouched by any h gate.** No `line_1m` tick has g > 0 on either student (0 triggers on the
  open floor, as §16.5), so the line and lean columns are the 0.05 row's.
- **The wall is not restored by the gate.** Every variant is at or below the 0.05 row's survival (82–88 % at h,
  75–85 % with a hold or a step) against 92–93 % as trained. The hold and the step add falls. 32 seeds resolve
  differences of about 3 episodes, so these are "no better", not "worse".
- **The inverse restores it** (89 / 92 % against 93 / 92 %). The pitch authority that saves R6 at walls is the
  one it has while walking. Before a contact it leans (+3.0° median at contact against R7's 0.0°, 21.1). After the
  contact it falls less far back (−0.7° against −3.8°).
- **R7 + gate** (counterfactual on the policy trained at 0.05): 9 falls against 7. Authority the policy has
  never had does not help it.

### 21.3 The design (built; default off)

- **The scale.** `--walk-ref-residual-pitch-react S2` sets the scale on both legs' hip pitch, knee and ankle pitch
  to `S1 + (S2 − S1) h`.
  - S1 is `--walk-ref-residual-pitch`. Every other joint keeps `--walk-ref-residual`.
  - h is the reaction level after this tick's reference step (§16.3): 0 walking, ramping to 1 over 0.2 s at a
    shoulder trigger, 1 through the 2.5 s back-off and turn, back to 0 over 0.5 s. The reference blends its own
    command with the same h.
- **Single source.** `walk_ref_analytic.residual_react_delta` gives the 12-vector increment at h = 1: S2 − S1 on
  the pitch chain, 0 elsewhere. `react_gate(s)` reads h from the state, and `residual_react_scale(base, delta, h)` is
  `base + h · delta`.
  - `walker_env._action_to_ctrl` and `env_mjx.step` both call them, at the same point in the tick.
  - The CPU env casts the scale to the action's float32 before the product, as R7 does. env_mjx holds the
    increment as float32.
- **Requirements.** `--walk-ref-residual-pitch`, `--walk-ref analytic3` and `--walk-ref-feedback`; the reaction
  runs only in v3's feedback controller. The envs, train_mjx and preflight each reject a missing one. S2 ≥ 0.
- **No hold or decay parameter.** h already stays at 1 for the timer's 2.5 s after the last trigger, and fades over
  0.5 s. Every contact-linked R7 fall was unrecoverable 0.86–1.94 s after the contact, inside that window. A 0.5 or
  1 s hold did no better in 21.2.
- **Plumbing.**
  - train_mjx: the flag → env_kw → config.json `walk_ref_residual_pitch_react` (and the `train` block).
  - Preflight: the flag must exist in the clone's train_mjx, S2 ≥ 0, needs `--walk-ref-residual-pitch`,
    `--walk-ref-feedback` and analytic3; the env is built with it.
  - The referee (`eval_precision.make_env`: every env parameter in config.json) and the distil
    (`distill_student.env_kwargs`: every key) inherit it with no change. Tested.
- **Shapes are unchanged:** 12 actions, 165 observations.
- **Firmware cost:** six multiply-adds per tick. h is already in the reference's state (§16.7).

### 21.4 What the policy can observe

- **The frame** (55 × 3): 12 leg encoders, 12 joint speeds, the IMU up vector, 3 linear-velocity slots, the gyro,
  its 12 previous actions, a height slot, sin/cos of the gait clock, and the 7 command channels.
- **h, the timer and the turn side are not in it.**
  - The command channels carry the operator's command (`env._cmd`), not the reaction's blended command.
  - The gait clock runs at the episode's fixed frequency, which the reaction does not change.
  - Its previous action is its own. The arm servos are not observed.
- **What it can infer.** The reaction changes the reference's targets: a back-off at 0.05 m/s with half the swing
  lift, then a 0.5 rad/s turn in place. The leg encoders and speeds follow those targets within the servo chain's
  delay. So "the legs walk backward or turn while the command says forward" is visible in the 3-frame history, and
  so is the impact in the gyro and the up vector. That is indirect and a few ticks late.
- **An unused slot exists.** Under `imu_obs` (this recipe), frame entries 27–29 (linear velocity) and 45 (height)
  are hard zeros:
  - in `walker_env._obs` and `env_mjx._obs` ("no sensor → zeroed");
  - in the firmware's `components/obs/assembler.cpp` (`out[kOffLinVel + i] = 0`, `out[kOffHeight] = 0`).
  - h could go into the height slot without changing the 165 shape. The firmware would write h there, which it
    has once the reference runs on the robot.
  - The command channels 3–6 (crouch, lift, swing dx / dz) are not spare: `ext_mix` trains them.
- **Not done in R8.** It is a second variable, and it changes the firmware's observation contract. 21.2 also says
  the post-contact pitch action is not R6's mechanism, so letting the policy see h targets the wrong part. It is
  the natural follow-up if R8's students show a reaction-specific pitch response that arrives late.

### 21.5 Off is bit-identical, parity, tests (measured)

**Off is bit-identical.** Compared against an export of the parent 69e644bf (`git archive`, the same venv and
build/), with §19.2's hash script pointed at R7 (`/tmp/r8w/offhash.py`). Hashes are sha256 over the arrays, first
12 hex digits.
- **The CPU referee env.** R7 d1's config.json (analytic3, residual 0.15, pitch 0.05, feedback), DR on, chains `off`
  and `measured`, 3 seeds × 250 steps of uniform random actions, hashed over obs, reward, qpos and qvel. Identical:
  - amplitude 0.3: `off` aee9acbabcf4 / 42f6d9fdbf10 / d49b7156de4f, `measured` 465eb3fb6730 / 1e0225fd7e2f /
    ecabc174a83f;
  - amplitude 1.0: `off` 23bdd943b62e / d77314e9ba9e / 2f145b4a6981, `measured` bec6c136ad51 / fbda38aa93e7 /
    933f173b60f7.
  - The same config plus `walk_ref_residual_pitch_react` 0.05 (= the pitch scale, no increment) gives the
    amplitude-0.3 hashes again.
- **The MJX env.** R7's flag line through make_parser / build_env_kw (jax impl, the lab world on), 2 keys × 40 steps
  of random actions, hashed over qpos, qvel, obs and reward. Identical: 7b81e003f70c / 96c282eb081d.
- **The trainer.** `train_mjx.main()` on R7's line, jax impl, 8 envs, batch 8, unroll 4, 2 minibatches:
  - `--steps 0`: normalizer 117003636379, policy a111c37368a9, value ee7131cf673d in both (§19.2's: the zero-init
    policy does not depend on the scales);
  - `--steps 64` (one PPO update, the env stepped with the policy): normalizer 2986cbafa2fd, policy edae284bb754,
    value 7b0ad101d465 in both;
  - config.json's env keys are the same (no `walk_ref_residual_pitch_react`). The `train` block gains
    `walk_ref_residual_pitch_react: null`.

**Parity R34** (`parity_test.py --residual-pitch-react`): PASS.
- **a.** The airborne residual walk on v3 at pitch 0.05 / 0.15 while reacting. The reaction is started twice, so
  h is 0 on 14 ticks, ramping on 68 and 1 on 38 of the 120. qpos 9.6e-12, qvel 7.3e-10, reward 1.5e-9, obs 1.5e-8.
- **b.** From one synced engaged state (h 0.5, so 0.6 after the tick):
  - the CPU targets against `clip(ref + (0.05 + 0.10 h) a)`: 1.2e-8 rad (the float32 product);
  - MJX against CPU on the target in force: 0;
  - the gate moves the pitch chain off R7's map by up to 0.051 rad, and the other joints by 0.
- **c.** react = pitch equals R7 bit for bit with a reaction running. With h 0 the option changes nothing (CPU, 20
  steps each).
- R34 is in the full parity suite (`main()`).

**Tests.**
- `tests/test_residual_pitch_react.py`, 12 tests:
  - default off and not recorded; the helpers;
  - react = pitch is R7 bit for bit with a forearm push running the reaction; no reaction, no difference;
  - the gated map follows h through a pushed walk at S2 0.15 and 0;
  - the MJX vectors, and the envs rejecting a missing pitch scale, missing feedback, analytic2 or S2 < 0;
  - one MJX step with h forced to 0 and to 1 moves only the pitch chain;
  - the trainer flag and its rejections; preflight (one pass, four rejections); the distil and referee
    inheritance;
  - R34 in a subprocess.
- **The suite.** Every test file importing walker_env, env_mjx, train_mjx, eval_precision or distill_student (83
  files: §19.2's 82 plus the new one), `-n 4 -p no:cacheprovider`: 841 passed, 11 skipped, 0 failed (§19.2: 829 +
  the 12 new).

### 21.6 Arm R8 (job files in `build/jobs/`, not queued)

| job | flags (against R7) |
|---|---|
| `1223280001-robot_v9_walk_r8_labc` | R7's line (1223270001) verbatim, `--out` renamed, plus `--walk-ref-residual-pitch-react 0.15`; `--seed 84` |
| `1223280005-robot_v9_walk_r8_labc_s1` | the same on R7 s1's line, `--seed 85` |
| `1223280009-robot_v9_walk_r8_labc_s2` | the same on R7 s2's line, `--seed 86` |
| `…02–04, 06–08, 10–12-distill_…` | three stock distils each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-r8`, 300M steps.** Everything else is R7's: analytic3, feedback, pitch 0.05, kicks 0.06–0.6,
  clean start, lab world.
- **Hypothesis.** R8 keeps R7's open floor (0 falls, lean ≤ 3°) and R6's wall survival.
- **Gate** (students, CPU referee, 8 seeds, graded under `--servo-chain off` and `measured`):
  - section 19's R7 gate: the b1r gate on both chains, beats the zero-action v3, lean ≤ 3° (`line_1m` median,
    1.4–1.6 s), seed 707 open-floor falls ≤ 1 of 3 students per card, drift ≤ 15°/m (16 seeds, `measured`);
  - **plus wander touched-episode survival ≥ 90 %** (32 seeds, `measured`; R6 d1 93 %, R7 d1 77 %, v3 72 %).
  - R8 is read against R7 and R6 on the same seeds.
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 12 files, `PREFLIGHT_CODE` = this worktree, `NO_NOTIFY=1`):
  - the three teacher jobs PASS (the env built with the option, nq 24);
  - the nine distils FAIL only on "infra/night_distill.sh is not on origin/sim/walk-v9-r8", as expected until the
    branch is pushed. Their message also notes that the teacher trains earlier the same night.
- **Trainer smoke** (`offhash.py smoke`, each teacher line, jax impl on CPU, the world on). Each line goes through
  make_parser / build_env_kw / BimoMJXEnv, then `train_mjx.main()` at `--steps 0` with 8 envs, then 2 DR keys ×
  60 jitted steps of the initial policy's noise.
  - All three: observation 165, action 12, residual 0.15. The scale is 0.05 on the pitch chain and 0.15
    elsewhere; the increment at h 1 is 0.10 on L/R hip pitch, knee and ankle and 0 elsewhere.
  - config.json carries `walk_ref_residual_pitch` 0.05, `walk_ref_residual_pitch_react` 0.15 (also in `train`) and
    `walk_ref` analytic3.
  - The initial params are finite. Every step is finite (mean reward 3.26, R7's: the reaction does not fire in
    60 steps).
  - Forcing h to 1 on the last state moves the targets. That check is confounded: it also changes the
    reference's own blended command, and the servo delays hold some joints. The clean check is the unit test on a
    standing state.
  - No PPO update was run on the R8 lines: §19.5 measured over 15 minutes of CPU compile per line. The `--steps 64`
    update on R7's own line above is the trainer's identity check.

**Doubts.**
- **The counterfactual argues against the hypothesis.** R6's wall survival came with its pitch authority while
  walking (the inverse gate keeps it). The gate gives authority only while reacting.
  - R8 can work only if training finds a reaction-specific pitch response that R6, with constant authority, never
    developed. R6's post-contact pitch action is a 0.01–0.02 rad drift, not a reflex.
  - The policy also cannot see h (21.4).
  - The likeliest R8 result is R7's open floor with R7's wall.
- **The wall and the open floor want the same lever in opposite directions.**
  - The forward lean that carries R6 through a backward bounce is the lean that topples 707 forward.
  - Levers this measurement points at, none built:
    - a forward torso bias in the reference while the reaction backs off. Every contact-linked fall tips backward
      during or after the back-off, which walks backward right after a backward push;
    - a stand-still pause before the back-off;
    - h in the height slot (21.4).
- **Leg-first contacts (107, 807) and the walk onset (707)** are 3 of R7's 7 wander falls. No arm-based gate reaches
  them.
- **32 seeds:** differences of 2–3 falls per row are not resolved. The hold and step rows are "no better", not
  shown worse.

## 22. Analytic controller v4: posture response at the wall (R9) (2026-12-23 night; job files only)

**Question.** Can the reference itself, not the policy, carry the robot through the backward bounce after a wall
touch? The ask was a forward torso lean when the shoulder trigger fires (R6 arrives at +3.0° and bottoms at −0.7°;
R7 arrives at 0.0°, bottoms at −3.8° and falls backward, §21.1), optionally a pause before the back-off or a slower
back-off start, back to nominal before resuming.

**Answer.** The lean does not carry it, and neither do the pause or the slow start. What helps a little is the
opposite of a slow start: commit to the back-off on the trigger tick. v4 = v3 with the reaction's ramp-in cut from
0.2 s to one tick (the lean, shift, pause and ramp are in the code, measured, and off).
- Zero action, 64 test seeds: wander falls 16 → 13 on both chains. Nothing else moved: the open floor is
  bit-identical (0 triggers).
- Counterfactual on R7's students (trained on v3): wander touched-episode survival d1 77 → 85 %, d2 84 → 88 %.
  R6 d1 stays at 93 %.
- **The target is not met:** zero action 13 of 64 is not "clearly below 16", and 85–88 % is short of 90 %.
  What limits it is in 22.1 and 22.6.

### 22.1 Why the robot falls after the touch (measured; zero action, the b1 config, `measured`)

The tick log adds the body's centre of mass (CoM) and both foot bodies' frame origins ("ankle" below) in the heading
frame (`/tmp/r8w/timing3.py`).
Seed 9207 (tuning set), v3: the left forearm touches at 10.08–10.10 s, the trigger fires at 10.08 s. Times from 10.10 s:

| t (s) | 0 | 0.06 | 0.12 | 0.18 | 0.24 | 0.30 | 0.42 | 0.60 |
|---|---|---|---|---|---|---|---|---|
| torso pitch (°, forward +) | −0.9 | −3.3 | −5.0 | −5.6 | −7.3 | −8.5 | −10.4 | −12.3 |
| CoM ahead of the rear ankle (mm) | +34 | +35 | +33 | +20 | −5 | −33 | −37 | −52 |
| forward speed (m/s) | +0.01 | −0.01 | −0.07 | −0.09 | −0.06 | −0.06 | −0.05 | −0.09 |

- **Within 0.3 s of the touch the CoM is 33 mm behind the rear ankle.** The body moves back only ~18 mm in that
  time. The rest (~50 mm) is the feet moving forward under it: the step in flight at the touch was planned on the
  forward command and still lands ahead (v3's h ramps in 0.1 per tick and reaches 1 only 0.2 s after the trigger).
- From there the body topples slowly over the heels (−0.3 to −0.6 rad/s for 0.5–1 s) while the back-off steps
  0.05 m/s. The other triggered falls of the tuning set (7507, 7707, 8007, 10507) also fall backward with h 1 at the
  15° point, 0.5–1.1 s after the trigger (pitch traced; the CoM only on 9207).
- **The forward lean is cosmetic.** It is a hip strategy: the torso pitches forward over fixed feet, the hips go
  back. On 45 matched triggers (tuning set), a 3° lean raises the mean torso pitch over the 0.5–1.5 s after the
  trigger by 1.2–1.4°, but the CoM does not follow. On 9207 a 9° lean holds the torso at −2° instead of −8.5°
  at +0.30 s, yet the CoM is 47 mm behind the rear ankle at +0.36 s against v3's 35 mm, moving back faster
  (−0.14 m/s against −0.04).
- **Committing on the trigger tick** (h 1 at once, so the step in flight is replanned on the back-off) keeps the
  CoM 0–15 mm behind the rear ankle on 9207 instead of 33–56 mm, and the robot survives.

### 22.2 Tuning (zero action, tuning seeds 100 i + 7 with i = 64–127, disjoint from the test seeds; `measured`)

Falls of 64 and touched episodes that survived (all lines have the same 54 touched episodes, except where noted).
Re-runs of near-identical variants move ±3 of 64 (§16.4).

| variant (v4 parameters; v3's otherwise) | falls | touched survived |
|---|---|---|
| v3 | 12 | 43 / 54 |
| lean 3° (`pz_pitch` 0.052, 1 s window, 0.3 s fade) | 14 | 41 |
| lean 5° / 6° / 9° | 15 / 16 / 14 | 40 / 39 / 41 |
| lean 3° / 6° held through the turn (`pz_t` 2.5) | 14 / 16 | 41 / 39 |
| lean 3°, short (0.5 s, 0.2 s fade) | 13 | 42 |
| trunk forward over the feet 10 / 20 / 40 mm (`pz_x`) | 14 / 14 / 25 | 41 / 41 / 30 |
| trunk back 20 mm (`pz_x` −0.02; a sign check) | 24 | 31 |
| lean 3° + 10 mm; lean 6° + 30 mm | 13; 16 | 42; 39 |
| pause 0.3 s before the back-off (`rx_pause`) | 15 | 40 |
| back-off ramp 0 → 0.05 m/s over 0.5 s (`rx_ramp`) | 15 | 40 |
| lean 3° + feet down (lift × 0) / no back-off / back-off 0.10 m/s | 22 / 19 / 16 | 33 / 36 / 39 |
| (global feedback gains, not v4: stance ankle 0.5; ankle clip 0.25; torso 0.5) | 12; 12; 12 | 47 / 59; 43 / 54; 42 / 53 |
| catch step during the reaction (k 1.5, dead band 0.02 rad); + lean 3° | 28; 36 | 27; 19 |
| **ramp-in one tick (`rx_rise` 0.02)** | **10** | **45** |
| ramp-in 0.04 / 0.08 s | 11 / 11 | 44 / 44 |
| ramp-in 0.04 + pause 0.3 / + back-off 0.10 / 0.15 m/s | 13 / 21 / 15 | 42 / 34 / 40 |

The leading lines on 128 tuning seeds (i = 64–191):

| variant | falls `measured` | touched survived | falls `off` | touched survived |
|---|---|---|---|---|
| v3 | 23 | 83 / 105 | 22 | 82 / 104 |
| **ramp-in one tick (v4)** | **20** | **86** | **16** | **88** |
| ramp-in 0.04 / 0.08 s | 22 / 21 | 84 / 85 | 18 / 20 | 86 / 84 |
| ramp-in one tick + lean 3° short | 20 | 86 | 24 | 80 |
| ramp-in one tick + back-off ramp 0.2 s | 22 | 84 | – | – |
| ramp-in one tick + back-off 0.07 / 0.03 m/s | 20 / 23 | 86 / 83 | – | – |

- **Every posture lever is no better or worse.** The larger foot-target offsets during the reaction (the trunk
  40 mm forward or 20 mm back, the catch step) cost 12–24 falls of 64; 10–20 mm forward costs 2. The lean costs
  1–4 (within noise, never better). The pause and the slow start cost 3. Feet down or no back-off cost 7–10.
- **The one-tick ramp-in is the only lever that helps on both chains,** and only by 3–6 of 128 (noise is about ±4).
  Its 128-seed `off` line (16 against 22) is the clearest. Adding the short lean to it gives the gain back on `off`
  (24).
- **On R7 d1 (tuning seeds 6407–9507, 32 episodes, 26 touched)** no variant moved the student: v3 20 / 26
  survived; lean 3° 18; 6° 20; 9° 17; short 20; held 19; ramp-in one tick 20; with the short lean 20. On R7 d2:
  19 → 19 (one tick) and 21 (with the lean). On the test seeds the one-tick ramp-in does move the students (22.5).

### 22.3 The design (built; `--walk-ref analytic4`, `sim/walk_ref_v6ar_v4.npz`)

- **One source** (`sim/walk_ref_analytic.py`, numpy and jax), new `V4_PARAMS` and the `v4` flag. A v4 K also
  carries v3's keys, so both envs read the arm servos and run `wref_step3` unchanged; the R8 option accepts it.
- **State:** none added (v3's 23 floats). Everything new is closed form from the reaction's timer: the time since
  the latest trigger is the reaction's full length (`react_len`: `rx_pause` + `rx_back` + `rx_turn`) less the timer.
- **Parameters** (v4's committed values):
  - `rx_rise` 0.02 s, v3's own key overridden (v3 keeps 0.2): h reaches 1 on the trigger tick. The leg targets
    then step on that tick as the gait replans on the back-off command.
  - `pz_pitch` 0 rad: a forward pelvis pitch added to the feedback's pitch (hip strategy), × h × a window: full
    for `pz_t` 1.0 s after the trigger, then out over `pz_fade` 0.3 s.
  - `pz_x` 0 m: both feet's targets moved back (trunk forward over the feet), with the same window.
  - `rx_pause` 0 s: stepping in place for this long after the trigger before the back-off.
  - `rx_ramp` 0 s: the back-off speed ramps 0 → `rx_ret` over this long (0: a step, as v3).
  - With these values v4 is v3 with `rx_rise` one tick, bit for bit, on every state (unit test).
- **CLI:** `walk_ref_analytic.py record --v4` (and `grid --v4`, …), `--set` takes v4's keys. `resolve_walk_ref`,
  `train_mjx --walk-ref`, `eval_precision --walk-ref-replay`, `walk_speed_probe` and preflight (npz names; the R8
  option's check) take `analytic4`. Distill and the referee inherit it from config.json as before.
- **Default-off:** nothing changes unless a job names `analytic4`; the v1–v3 npz and code paths are untouched
  (22.7).
- **Firmware cost:** at the committed values, none beyond v3: one constant changes (the ramp-in rate is 1/tick, so
  h jumps 0 → 1). The full shaping costs two clips and four multiply-adds per tick and no state.

### 22.4 Zero action on the test seeds (CPU referee, the b1 config, feedback on)

**64-seed samples** (falls of 64; touched episodes that survived):

| | wander off | wander meas | route off | route meas | cables off | cables meas |
|---|---|---|---|---|---|---|
| v3 | 16 (41 / 56) | 16 (40 / 55) | 11 | 18 | 26 | 20 |
| **v4** | **13 (44 / 56)** | **13 (43 / 55)** | 11 | 18 | 27 | 22 |

- **v3 reproduces §16.5** to the fall (16 / 16, 11 / 18, 26 / 20).
- **Wander, `measured`:** v4 saves 2607, 3007, 4407, 5107, 6307 and loses 4507, 4607. On `off` it saves 1507,
  2907, 3007, 5407, 6307 and loses 1807, 4007.
- **Route** is identical seed for seed (one trigger on 64, `measured`). **Cables:** +1 / +2 falls (3507, 6207,
  4907); the reaction fires on 15–16 of 64 cable episodes, as v3.

**Gate table** (8 seeds; falls / passes of 8):

| card | v3 off | v3 meas | **v4 off** | **v4 meas** |
|---|---|---|---|---|
| stand_10s (8/8) | 8 | 8 | 8 | 8 |
| line_1m falls (≤ 2) | 0 | 1 | 0 | 1 |
| walk_steps_L falls | 0 | 1 | 0 | 1 |
| walk_steps_R falls | 0 | 0 | 0 | 0 |
| push_gauntlet falls | 0 | 1 | 0 | 1 |
| **lab_wander upright (≥ 6)** | 7 | 7 | **7** | **7** |
| lab_route (≥ 6) | 8 | 7 | 8 | 7 |
| in-range 0.12 / 0.18 / 0.24 m (≥ 0.85) | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 |
| (lab_cables passes, not gated; falls) | 2; 4 | 3; 3 | 2; 4 | 2; 3 |
| (turn_180 falls) | 1 | 1 | 1 | 1 |
| **gate** | PASS | PASS | **PASS** | **PASS** |

- **All 20 open-floor scenarios** (8 seeds, both chains): 0 triggers, the falls of v3 card for card.
- **In-range probe** (`walk_speed_probe`, 8 seeds): v4 = v3 on both chains (falls 0 / 0 / 0 and 0 / 1 / 1).
- **Open floor, students:** `line_1m`, 32 seeds, R7 d1 / d2 and R6 d1 under v4: the same falls and lean as v3, 0
  triggers on R7; R6's one trigger (seed 2307, 0.1 s before the end of a fall) is v3's.
- **False triggers on the open floor: 0.** v4 triggers exactly when v3 does (same detector); it differs only after.
- **The 64-draw forward grids** (seeds 3000–3063, the 10 scenarios, feedback, `grid --via-env`, `measured` and
  `train-slow`): v4's tables equal v3's line for line (e.g. `measured` fwd_0.12 2 / 64 falls, 60 / 64 ok). The
  arms never fire there.

### 22.5 Counterfactual: the trained students graded with v4 (trained on v3; `measured`, 32 test seeds)

The students' config.json with `walk_ref` → `analytic4`, everything else verbatim (run dirs `cf9v4_*`).

| student | ref | wander falls | touched survived | line_1m falls / lean | cables falls (touched survived) |
|---|---|---|---|---|---|
| R7 d1 | v3 (as trained) | 7 | 20 / 26 (77 %) | 3 / 2.2° | 3 (29 / 31) |
| R7 d1 | **v4** | **5** | **22 / 26 (85 %)** | 3 / 2.2° | 3 (29 / 31) |
| R7 d2 | v3 (as trained) | 5 | 21 / 25 (84 %) | 4 / 2.4° | 7 (25 / 28) |
| R7 d2 | **v4** | **4** | **22 / 25 (88 %)** | 4 / 2.4° | 7 (25 / 28) |
| R6 d1 | v3 (as trained) | 2 | 26 / 28 (93 %) | 4 / 4.1° | 8 (24 / 29) |
| R6 d1 | v4 | 2 | 26 / 28 (93 %) | 4 / 4.1° | 8 (24 / 29) |

- Lean here is the median tilt over 1.4–1.6 s on `line_1m` (this section's script, not §19's 16-seed figure).
- **v4 saves R7 d1's 1807 and 2807** (arm-first, h 1 before the fall, §21.1) **and d2's 2607** (not traced).
  Line_1m and cables lose the same episodes. R6 does not get worse.
- **Target (≥ 90 %): not met** (85 %, 88 %). On the tuning seeds the same swap moved neither student (22.2), so
  the test-seed gain is at most a few episodes.

### 22.6 What v4 cannot reach

- **R7 d1's remaining wander falls:** 107 and 807 are leg-first contacts with low furniture (the shoulders move ≤ 1
  encoder tick, the arms never touch). 707 is the walk onset, no contact. 2207 and 2607 are arm-first: detected on
  the touch, h 1, unrecoverable +0.9 / +1.0 s later (§21.1); they still fall under v4 (not re-traced).
- **Seed 707** (R7 d1, wander, 31 s). The command steps to 0.22 m/s at 1.0 s. The body pitches forward to +5° with
  −7° roll by 2.3 s, swings back through 0° at 2.6 s and keeps going: −6° at 2.9 s, −10° at 3.2 s, −17° at 3.5 s,
  then down (−44° at 3.8 s). There is no world contact at any time. The right shoulder reads +0.7° (8 ticks)
  above its baseline at 0.7 s, decaying to +0.2° by 3.8 s: the arms settling after the reset, which is why the
  detector is held off for 4 s (`ad_arm`). The detector is not armed, but there is no wall to detect either. It is the student's
  walk-onset pitch oscillation on this draw (R6 d1 on the same seed swings to +10° and recovers; seed 707 is the
  open-floor draw of §12–§20). Zero-action v3 and v4 also lose 707 in wander (the "untouched" fall of §16.5).
- **Zero action, test seeds, `measured` (tick logs of every fall):**
  - v4's 13 wander falls: 707 untouched (the walk onset); 807, 1507, 3807, 5207 never trigger (feet or head first,
    the arms never feel it); 1107, 1407, 2807, 4607, 4707 arm-first, detected, then toppled backward; 4007, 4507,
    5307 triggered earlier, then a thigh, the torso or a forearm late in the fall.
  - v3's 16: the same five untriggered falls, and 11 triggered.
  - So 5 of v4's 13 are out of any arm reaction's reach. Of v3's 11 triggered falls v4 saves 5 (2607, 3007, 4407,
    5107, 6307) and adds 2 (4507, 4607).
- **The common limit:** after a touch at walking speed the CoM is near or behind the heels within 0.3 s.
  Stepping back under it costs more falls than it saves at this servo chain (the catch step, any foot offset,
  §15–§16 too). The one-tick commitment only stops the step in flight from making it worse.

### 22.7 Off is bit-identical, parity, tests (measured)

**Off is bit-identical.** Compared against an export of the parent 37d70880 (`git archive`, the same venv and
build/), with §21.5's hash script (`/tmp/r8w/offhash.py`, R7's line and R7 d1's config, both analytic3).
Every hash equals the parent's and §21.5's:
- **CPU referee env** (DR on, 3 seeds × 250 steps of random actions, `off` and `measured`): amplitude 0.3 `off`
  aee9acbabcf4 / 42f6d9fdbf10 / d49b7156de4f, `measured` 465eb3fb6730 / 1e0225fd7e2f / ecabc174a83f; amplitude 1.0
  `off` 23bdd943b62e / d77314e9ba9e / 2f145b4a6981, `measured` bec6c136ad51 / fbda38aa93e7 / 933f173b60f7.
- **MJX env** (R7's line, jax impl, world on, 2 keys × 40 steps): 7b81e003f70c / 96c282eb081d.
- **Trainer** (`train_mjx.main()`, R7's line): `--steps 0` 117003636379 / a111c37368a9 / ee7131cf673d; `--steps 64`
  (one PPO update) 2986cbafa2fd / edae284bb754 / 7b0ad101d465.
- **The reference ticks themselves** (new mode `ref`: the committed v1 / v2 / v3 npz, 256 random states × 100
  ticks, feedback off then on, v3 with arm readings past the threshold): analytic a08536187cb2, analytic2
  9e7aa687226b, analytic3 853b89695558.
- The v1–v3 npz files are not re-recorded; `record --v3` today gives the committed v3 constants byte for byte.

**Parity R30v4** (`parity_test.py --walk-ref4`): PASS.
- **a.** The tick, numpy against jit jax, 64 random states with the timer drawn over the reaction's whole length
  and half the arm readings past the threshold, feedback off and on: worst 1.5e-12.
- **b.** The airborne residual walk on v4 with feedback (cmd 0.12, 120 steps): qpos 9.6e-12, qvel 7.3e-10, reward
  1.6e-9, obs 6.0e-8.
- **c.** Reference state and targets step for step from a synced state (80 steps): 2.2e-16 / 5.6e-16 rad; the two
  envs' arm readings agree exactly.
- **d.** Liveness: action 0 is the reference; without the option the state is empty and the reward differs.
- In b and c the airborne arms do not trigger, so they check the shared path; a exercises the reaction (lean,
  shift, pause and ramp at the committed zeros; the unit tests run them non-zero). R30v4 is in `main()`.

**Tests.**
- `tests/test_walk_ref_v4.py`, 13 tests:
  - the state size, name, keys and `react_len`; numpy == jax at the committed values and with every shaping term
    on; the committed npz is current;
  - v4 at its committed values is v3 with `rx_rise` one tick, bit for bit, on 128 random states;
  - `posture4` from the timer (pause, ramp, window, fade, h scaling); the lean and shift reach `ref_q`'s targets
    exactly and the pause walks (0, 0, 0) with the brace;
  - a shoulder push: v4 fires on v3's tick with h 1 at once (v3: 0.1), and releases;
  - v1–v3 carry no v4 keys; both envs, `train_mjx` (with the R8 option), preflight, the referee's replay;
    zero action == the rollout (feedback off / on); R30v4 in a subprocess.
- **The suite.** Every test file importing walker_env, env_mjx, train_mjx, eval_precision, distill_student,
  walk_ref_analytic, parity_test or preflight (85 files: §21.5's 83, the new one and `test_night_runner.py`),
  `-n 4 -p no:cacheprovider`: 872 passed, 11 skipped, 0 failed (§21.5's 841 + 13 new + the night runner's 18).

### 22.8 Arm R9 (job files in `build/jobs/`, not queued)

| job | flags (against R7) |
|---|---|
| `1223290001-robot_v9_walk_r9_labc` | R7's line (1223270001) verbatim, `--out` renamed, `--walk-ref analytic3` → `analytic4`; `--seed 84` |
| `1223290005-robot_v9_walk_r9_labc_s1` | the same on R7 s1's line, `--seed 85` |
| `1223290009-robot_v9_walk_r9_labc_s2` | the same on R7 s2's line, `--seed 86` |
| `…02–04, 06–08, 10–12-distill_…` | three stock distils each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-r8`, 300M steps.** Everything else is R7's: feedback, pitch 0.05, kicks 0.06–0.6, clean
  start, lab world. Observation 165 and action 12 unchanged.
- **The R8 files are renamed `HOLD-1223280001…12`** in `build/jobs/`: not to be queued.
- **Hypothesis.** R9 keeps R7's open floor (0 falls, lean ≤ 3°) and raises wander touched-episode survival to
  ≥ 90 %. The counterfactual says 85–88 % on R7's students; training on v4 may or may not add to that.
- **Gate** (students, CPU referee, 8 seeds, graded under `--servo-chain off` and `measured`):
  - section 19's R7 gate: the b1r gate on both chains, beats the zero-action reference (v4 + feedback), lean ≤ 3°
    (`line_1m` median, 1.4–1.6 s), seed 707 open-floor falls ≤ 1 of 3 students per card, drift ≤ 15°/m (16 seeds,
    `measured`);
  - **plus wander touched-episode survival ≥ 90 %** (32 seeds, `measured`; R7 d1 77 %, d2 84 %; graded on v4
    85 % / 88 %; R6 d1 93 %).
  - R9 is read against R7 on the same seeds.
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 12 files, `PREFLIGHT_CODE` = this worktree, `NO_NOTIFY=1`,
  `PREFLIGHT_LOG` in /tmp):
  - the three teacher jobs PASS (the env built on analytic4, nq 24);
  - the nine distils FAIL only on "infra/night_distill.sh is not on origin/sim/walk-v9-r8" (and the note that the
    teacher trains earlier the same night), as expected until the branch is pushed.
- **Trainer smoke** (`offhash.py smoke`, each teacher line, jax impl on CPU, the world on: make_parser /
  build_env_kw / BimoMJXEnv, `train_mjx.main()` at `--steps 0` with 8 envs, then 2 DR keys × 60 jitted steps of
  the initial policy's noise): all three observation 165, action 12, residual 0.15, pitch chain 0.05; config.json
  `walk_ref` analytic4; initial params finite; every step finite (mean reward 3.262, R7's: no trigger in 60
  steps). The reaction's MJX path is covered by R30v4-a and the unit tests, not by the smoke.

**Doubts.**
- **The gain is small and partly noise.** On 128 tuning seeds the one-tick ramp-in saves 3 (`measured`) and 6
  (`off`) falls; on the students' tuning seeds it saved none; on the test seeds 3 of 64 (zero action) and 1–2 of
  25–26 touched (students). The test-seed counterfactual is the most favourable read.
- **It makes the reference jump.** With h going 0 → 1 in one tick the gait replans on the back-off at once: the leg
  targets step by up to 10–22° in that tick (two traced triggers, 9207 and 2607), against ≤ 3.5–5.4° per tick while
  walking (v3 at a trigger: 2.3–5.3°). In the sim the deploy chain (8 Hz shaper, goal speed, servo lag) absorbs it.
  On the robot it is a jolt at the moment the body is already being pushed.
  - A 0.08 s ramp-in (4 ticks) cuts the step to 9° on 9207 and keeps a third of the gain (128 tuning seeds, `off`:
    one tick 16, 0.04 s 18, 0.08 s 20, v3 22; `measured` 20 / 22 / 21 / 23).
  - On `off` the order is the mechanism's: the sooner the step in flight is replanned, the fewer topple.
  - If the jolt matters on the robot, 0.08 s is the fallback (`record --v4 --set rx_rise=0.08`, under a new npz
    name).
- **The forward lean asked for is measured cosmetic,** a torso posture, not a balance move (22.1). A lean that
  moves the CoM forward needs the feet to move back under the body, and every foot offset tried during the reaction
  costs falls at this servo chain.
- **What is left is out of the reaction's reach:** leg-first contacts, the walk onset, and the topple itself once
  the CoM is behind the heels (22.6). A forward range sensor that slows the robot before the touch, or a slower
  approach speed near walls, would act before the bounce; the reference cannot.

## 23. Walk-onset fall and controller v5 (R10) (2026-12-24 night; job files only)

**Question.** R7's 8-seed gate is 6 of 9 under `measured` because each failing student has 3 `lab_wander` falls,
one of them always seed 707's wander draw: no contact, a backward fall about 2.5 s after the command steps to
0.22 m/s (§22.6). Zero-action v3 / v4 lose the same episode. Is the walk onset in the reference (the sway-then-step
start ramp, the 0.22 command above the 0.15 cap, the command filter, the feedback gain against the servo chain)?
If so, fix it in a v5.

**Answer.**
- **The mechanism is not in the reference's start.** It is the draw's pitch-chain zero offsets, which are
  antisymmetric between the legs. Standing on the left leg tilts the torso about 4° one way, on the right leg about
  5° the other way. The reference's feedback is common to both legs and cannot cancel an error that changes sign
  with every step. The swing grows over the first two or three steps and the robot falls back.
- **No reference term removes the fall** without costing falls on the training chain (23.4). v5 therefore carries
  only the wall-side change asked for: v4 with the wall reaction's ramp-in at 0.08 s. The onset terms are in the
  code, measured, and all 0.
- **What v5 buys:**
  - **Zero action:** nothing on the open floor (bit-identical to v3 / v4). On the wander sample it gives back v4's
    gain: 15 / 17 of 64 falls (`off` / `measured`) against v4's 13 / 13 and v3's 16 / 16.
  - **R7's students graded on v5 (trained on v3):** b1r 9 of 9 under `measured` (v3: 6 of 9, reproduced) and 8 of
    9 under `off` (v3: 8 of 9). Seed 707 still falls in all nine. Each failing student loses one wall fall, which
    brings it to exactly the gate's limit of 2.
- **The training change that addresses 707:** draw the per-leg pitch-chain asymmetry often enough for the policy
  to learn it (23.8). Also measure the robot's own per-leg calibration: if its rock stays under ~2°, the fall does
  not happen on hardware.

### 23.1 The draw (lab_wander seed 707 against the 64 test draws of the same scenario)

Method of the seed-707 yaw record (`docs/design-v6/2026-12-23-v9-seed707-yaw.md`). The tool is
`sim/walk_v9_onset.py`, which instruments the CPU referee per tick; the tables come from
`sim/walk_v9_onset_report.py`. The wander draw is not line_1m's 707 draw, because the world spawn draws first.
Percentile = the share of the 64 draws below the seed's value; ** marks the 5 % tails.

| quantity | seed 707 | 64 draws (mean ± sd) | pct |
|---|---|---|---|
| zero offset L hip pitch / knee / ankle (°) | −2.00 ** / −0.17 / −1.99 ** | +0.07 ± 1.18 / −0.06 ± 1.14 / +0.22 ± 1.08 | 0 / 47 / 0 |
| zero offset R hip pitch / knee / ankle (°) | +1.38 / −1.60 ** / +1.96 ** | −0.10 ± 1.02 / −0.13 ± 1.05 / +0.08 ± 1.18 | 89 / 5 / 97 |
| zero offset L / R hip yaw (°) | −1.97 ** / −1.58 | −0.19 ± 1.17 / −0.21 ± 1.09 | 2 / 6 |
| zero offset hip roll L / R, ankle roll L / R (°) | +0.97 / −0.66, +0.46 / +0.70 | (sd 1.0–1.2) | 77 / 31, 53 / 53 |
| torso mass (kg) | 1.44 ** | 1.15 ± 0.17 | 98 |
| torso CoM dx / dy / dz (mm) | −3.2 / −0.2 / −13.1 ** | +0.6 ± 5.2 / +0.6 ± 8.7 / +1.3 ± 8.8 | 23 / 48 / 5 |
| servo kp; kd ×; stall ×; no-load speed × | 10.7; 1.20 **; 0.89; 1.14 ** | 12.0 ± 1.4; 1.02 ± 0.11; 0.99 ± 0.08; 0.98 ± 0.07 | 23; 98; 16; 97 |
| IMU mount pitch / roll (°); gyro bias y (°/s) | −0.55 / −0.06; −1.64 ** | +0.11 ± 1.48 / +0.23 ± 1.79; +0.09 ± 0.97 | 23 / 41; 0 |
| gait frequency (Hz) | 0.730 | 0.751 ± 0.027 | 23 |
| floor friction (inert for the feet: the soles' pads set their own μ) | 0.61 ** | 0.99 ± 0.23 | 2 |
| foot-off sag L / R (°) | 5.7 / 3.6 | 6.3 ± 2.0 / 2.9 ± 0.8 | 47 / 77 |
| first command vx / vy / wz (m/s, rad/s; from 1.0 s) | 0.222 / 0.048 / 0.237 | 0.140 ± 0.050 / 0.009 ± 0.025 / 0.006 ± 0.288 | 94 / 98 / 78 |

**The derived quantity that singles the draw out.** With the sole flat, a leg's pitch-chain zero offsets tilt the
pelvis by −(off_ankle − off_knee + off_hip_pitch). This follows from `leg_ik`'s q_ankle = sole_pitch + q_knee − q_hip;
the ankle is toe-down positive. Call the mean of the two legs' tilts the *lean* and half their difference the
*rock*. Seed 707: L +3.8°, R −4.9°, lean −0.6°, **rock +4.4°, the largest |rock| of the 64 draws** (sd 1.35).
Its lean is unremarkable.

### 23.2 Counterfactuals on seed 707 (lab_wander, `measured`, falls of 4)

Each run is one clean episode plus three with action noise σ 0.05. One quantity at a time is set to nominal, or a
reference constant is changed in the env's K. Fall times are in seconds; b = backward, s = sideways. The full
48-arm table is in `build/onset/cf707.jsonl` and is printed by `walk_v9_onset_report.py cf`.

| arm | zero-action v3 = v4 | R7 d1 (`s128r24d1`) | R7 s1 d2 | R7 s2 d0 |
|---|---|---|---|---|
| as drawn | 4 / 4 (3.6–3.7 b) | 2 / 4 (3.9 b, 23.0 b) | 4 / 4 | 4 / 4 |
| **every zero offset 0** | 1 / 4 (20.3 b) | 0 | 0 | 0 |
| **pitch-chain offsets 0** (hip pitch, knee, ankle) | **0** | **0** | **0** | **0** |
| ankle pitch offsets 0 | 0 | 2 (21.7, 25.7) | 0 | 0 |
| hip pitch offsets 0 | 4 (11.7–11.9) | 0 | 0 | 0 |
| right ankle offset 0 | 1 / 2 (22.7 s) | 1 | 2 | 0 |
| knee offsets 0 | 4 (5.0–5.2) | 2 | 1 | 4 |
| hip yaw / rolls / arms offsets 0 | 4 / 4 / 4 | 2 / 1 / 2 | 4 / 4 / 4 | 4 / 4 / 4 |
| torso mass, CoM, all masses, kp, servo, IMU + gyro bias, sag, floor μ nominal | 4 each | 1–3 | 3–4 | 4 |
| gait 0.70 / 0.75 / 0.80 Hz | 4 / 4 / 4 | 4 / 4 / 4 | 4 / 4 / 4 | 4 / 4 / 4 |
| command vx 0.12 / 0.15 / 0.18 (from 1 s to 4 s) | 4 / 4 / 4 | 0 / 1 / 1 | 4 / 4 / 4 | 4 / 4 / 4 |
| command vy = wz = 0; (0.15, 0, 0); (0.22, 0, 0) | 4; 4; 4 | 4; 4; 4 | 4; 4; 4 | 4; 4; 4 |
| sway ramp 1.4 s (×2); step ramp 1.0 / 2.0 s | 4 (4.9); 4 / 4 (5.0) | 1; 1 / 0 | 4; 3 / 4 | 4; 4 / 3 |
| command filter 0.5 / 1.0 s | 4 / 4 | 3 / 3 | 4 / 4 | 4 / 4 |
| feedback 0; stance ankle 0 / 0.5; torso 0 / 0.5 | 4 (3.4); 4 (3.5) / 4 (5.1–9.2); 4 / 4 | 4; 4 / 0; 4 / 1 | 4; 4 / 3; 4 / 4 | 4; 4 / 3; 4 / 4 |
| baseline frozen; drop 0; vx_max 0.10 | 4; 4; 4 | 3; 4; 1 | 4; 4; 2 | 4; 4; 4 |

- **Only the pitch-chain offsets matter for the zero action.** Setting them to 0 saves every subject. Nothing in
  the reference's start saves it: not the command, the saturation, the filter, the ramps or the gains. The slower
  ramps and the stance-ankle gain 0.5 only move the fall to 5–9 s.
- **The students are marginal on this draw.** R7 d1 falls 2 of 4 as drawn. A gentler command or a slower step
  ramp saves it, while the same command with vy = wz = 0 (the reference then walks a faster, unsaturated vx) fails
  4 of 4. The other two students fall in nearly every arm that keeps the offsets.

### 23.3 Mechanism and how common it is

**Traces** (`walk_v9_onset.py ep … --print`, wander 707, `measured`):
- Zero-action v3 pitches back to −5° during the 0.7 s sway, while the feedback is still gated off. It swings to +3°
  at 2.3 s as the steps start and back through 0. The torso pitch per stance:
  - right stance at 2.36 s: +2.8 → +0.6°;
  - right stance at 2.72 s: −6.5 → −8.1°;
  - left stance at 3.00 s: −9.0 → −23°, and the robot falls at 3.64 s.
- R7 d1 holds about −1° through the sway, rises to +5° at 2.3 s, and falls back at 3.9 s with the feet ahead of the
  CoM.
- R6 d1 (pitch authority 0.15) survives the draw with a forward posture of about +10°.

**How common** (64 test seeds 100 i + 7, `measured`; onset fall = fell before 5 s with no world contact; probe =
the in-range straight walk with the command stepping 0 → v at 1 s, open floor):

| subject | wander falls | of which onset (dir.) | probe 0.12 / 0.18 / 0.24 falls | of which onset |
|---|---|---|---|---|
| zero-action v3 | 16 | 1 (707 b) | 4 / 5 / 5 | 2 / 2 / 2 (2307 f, 2607 b) |
| zero-action v4 | 13 | 1 (707 b) | 4 / 5 / 5 | 2 / 2 / 2 |
| zero-action v5 (`off` chain) | 15 (referee) | 707 falls | 3 / 2 / 2 | 2 / 2 / 2 (b s / b b / b b) |
| zero-action v5 (`measured`) | 17 (referee) | 707 falls | 4 / 5 / 5 | 2 / 2 / 2 (= v4, episode for episode) |
| R7 d1 | 11 | 1 (707 b) | 1 / 2 / 2 | 1 / 2 / 2 (2307 b, 2607 s/b) |
| R7 s1 d2 | 10 | 1 (707 b) | 2 / 3 / 3 | 2 / 1 / 1 (2307 s, 2607 b/s) |
| R7 s2 d0 | 11 | 1 (707 b) | 2 / 2 / 2 | 2 / 0 / 0 (falls on 2307 / 2607 after 5 s) |

- **Every onset fall is a large-rock draw.** In the population |rock| > 3° occurs on 1 (wander) or 2 (probe) of 64
  draws, and each of those draws is an onset faller in every subject: wander 707 (rock +4.4, rank 1), probe 2307
  (−4.6, rank 1) and 2607 (+3.5, rank 2). The other fallers' median |rock| is the population's (0.9–1.2°). The
  lean is irrelevant.
- **Direction:** the zero action falls back (707, 2607) or forward (2307). The students fall back or sideways,
  never forward at the onset.
- **Causal check.** Moving the pitch-chain offsets of benign probe draws (seeds 7, 107, 207, 6407; 0.18 m/s;
  zero-action v4) to rock ±4.5° with the lean kept makes every one fall at 2.9–5.2 s. At rock 3.0° three of the
  four still walk. On the 64 tuning draws (i = 64–127, probe 0.18, zero-action v5):
  - plain: 5 falls;
  - rock ±3.5°: 47 / 49 falls;
  - rock ±4°: 63 / 64 falls.
- **Why the reference cannot cancel it.** Its feedback (stance ankle, torso, hip on the IMU pitch and its
  low-passed baseline) is common to both legs. A per-leg error flips sign at every step at ~0.75 Hz × 2, faster
  than the baseline (1 s) and against the stance ankle's limited authority. The students' residual on the
  sagittal chain is 0.05 rad per joint. They get no more information about which leg is miscalibrated than the
  reference does, and they rarely saw such a draw in training (1–2 in 64).
- **Not the start ramp, the 0.22 command, saturation, the filter, or a resonance:** 23.2 changes each of them
  alone and the zero action still falls 4 of 4.

### 23.4 Tuning (tuning draws i = 64–127, disjoint from the test seeds; `measured` unless noted)

The onset terms built for v5 (23.5), tried on the zero action (z5) with injected rock, on the plain tuning draws
(no-harm), and on the training chain (`train-slow`). They were also tried on R7's students graded on v5 with
injected rock ±4 (32 draws). The cells show falls (onset falls) of 64 unless noted.

| v5 term | z5 rock +4 / −4 | z5 rock +3.5 / −3.5 | z5 rock +3 / −3 | z5 plain: wander; probe 0.12 / 0.18 / 0.24 | z5 probe 0.18 `train-slow` | students rock +4 / −4 (falls of 32: d1, s1d2, s2d0) |
|---|---|---|---|---|---|---|
| none (committed v5) | 63 (42) / 64 (48) | 47 (28) / 49 (32) | 21 (13) / 26 (12) | 11; 1 / 5 / 5 | **8** | 22/24, 27/28, 22/26 |
| stance trim per leg (`st_k` 0.5–2, `st_tau` 0.2–1) | 62–64 (43–60) / 63–64 (50–57) | – | – | – | – | – |
| state-based first step (`on_gate` 0.02 rad) | 58 (45) / 63 (50) | – | – | – | – | – |
| trunk forward at onset (`on_dx` 0.01, 3 s) | 61 (40) / 63 (54) | – | – | – | – | – |
| speed ramp from the first step (`on_a` 0.1 m/s², `on_t` 3 s) | 64 (43) / 59 (36) | – | 27 (12) / 24 (4) | – | – | 17/22, 29/27, 22/25 |
| stance-ankle gain on pitch, 3 s window (`on_ka` 0.5) | 58 (28) / 62 (30) | – | 20 (11) / 24 (8) | – | – | 17/21, 26/26, 20/21 |
| … on pitch rate (`on_kd` 0.1, 3 s) | 60 (30) / 61 (24) | – | 17 (7) / 23 (9) | – | – | 21/21, 28/25, 21/25 |
| `on_ka` 0.5 + `on_kd` 0.1, 3 s | – | 41 (18) / 47 (18) | 19 (13) / 25 (7) | 12; 4 / 4 / 4 | **20** | 18/24, 28/25, 20/20 |
| `on_ka` 0.5, 6 s | – | 34 (21) / 38 (17) | – | 14; 3 / 6 / 6 | **23** | 13/19, –, 15/21 |
| (v1 key, all the time: stance ankle `fb_ka` 0.35) | – | 34 (23) / 44 (23) | – | 11; 2 / 3 / 3 | **16** | 18/18, –, 20/18 |
| (… `fb_ka` 0.5) | 48 (34) / 55 (33) | 27 (18) / 37 (15) | 13 (11) / 18 (10) | 9; 3 / 5 / 5 | **31** | 13/12, 15/21, 15/12 |

- **The per-leg stance trim**, the term aimed at the mechanism, makes things worse. It learns the deviation of each
  leg's stance and trims that leg's ankle, but at this servo chain it adds phase lag to an already oscillating
  loop.
- **The onset window's ankle gains** halve the onset falls but not the falls. They delay the fall past 5 s
  (rock ±4: 58–62 of 64 still fall). On the students they save 1–9 of 32.
- **Only a higher stance-ankle gain all the time** (`fb_ka` 0.5) lowers the falls under rock, by 8–20 of 64 and
  by 7–14 of 32 on the students. It costs the training chain heavily: probe 0.18 under `train-slow` goes from 8
  to 31 of 64 falls. Every onset variant costs `train-slow` 8 → 16–23. §15 saw the same trade at the feedback's
  0.25.
- **Committed:** every onset term 0. v5 = v4 with `rx_rise` 0.08 s.

### 23.5 The design (built; `--walk-ref analytic5`, `sim/walk_ref_v6ar_v5.npz`)

- **One source** (`sim/walk_ref_analytic.py`, numpy and jax), new `V5_PARAMS` and the `v5` flag. A v5 K also
  carries v3's and v4's keys: both envs read the arm servos, and the R8 option (`--walk-ref-residual-pitch-react`)
  accepts it.
- **State: 27 floats.** v3's 23 plus four: the time since the move began, the time since the first step, and the
  two legs' stance trims. The observation (165) and the actions (12) are unchanged.
- **Committed values:**
  - `rx_rise` 0.08 s: h reaches 1 in 4 ticks, so the leg targets step over 4 ticks instead of one (§22's hardware
    concern);
  - the onset terms are all 0: `on_gate` (wait after the sway until the capture pitch is within the gate, at most
    `on_gate_t` past the ramp), `on_t` / `on_ka` / `on_kd` / `on_dx` (the onset window's ankle gains and trunk
    shift), `on_a` (the forward speed ≤ `on_a` × the time since the first step), and `st_k` / `st_tau` / `st_max`
    (the per-leg stance trim);
  - each term is skipped outright at 0. **v5 at its committed values is v4 with `rx_rise` 0.08, bit for bit** in
    the targets and in v4's 23 state floats (unit test, 128 random states, feedback off and on, with and without
    the arm readings).
- **CLI and tools:** `walk_ref_analytic.py record --v5` (and `grid --v5`); `resolve_walk_ref`, `train_mjx
  --walk-ref`, `eval_precision --walk-ref-replay`, `walk_speed_probe` and preflight (the npz map and the R8 option's
  check) take `analytic5`. The pitch-react error messages and help name analytic3 / 4 / 5.
- **Default-off:** nothing changes unless a job names `analytic5`. v1–v4 code paths and npz are untouched (23.9).
  `record --v5` today reproduces the committed v5 npz byte for byte; `record --v4` the committed v4 arrays.
- **Firmware cost at the committed values:** v4's plus one constant (the ramp rate). The four state floats are
  timers and trims nobody reads at 0.

### 23.6 Zero action on the test seeds (CPU referee, the b1 config, feedback on)

**64-seed samples** (falls of 64; v3 from §22.4):

| | wander off | wander meas | route off | route meas | cables off (pass) | cables meas (pass) |
|---|---|---|---|---|---|---|
| v3 | 16 | 16 | 11 | 18 | 26 | 20 |
| v4 | 13 | 13 | 11 | 18 | 27 (32) | 22 (37) |
| **v5** | **15** | **17** | 11 | 18 | 27 (37) | 20 (38) |

- **The cost of the 0.08 s ramp-in against v4's one tick:**
  - test seeds: +2 (`off`) and +4 (`measured`) wander falls of 64, so all of v4's gain and one more on `measured`;
  - tuning seeds (§22.2, 128 seeds): 20 / 21 against v4's 16 / 20 and v3's 22 / 23.
  - Noise is about ±4 of 64, so on the test seeds v5 is not distinguishable from v3.
  - `measured`: v5 loses 2607, 3007, 4407, 5407 against v4 (the first three are among v4's saves, §22.4).
  - `off`: v5 loses 1507, 2607, 2907, 3007, 5407 and gains 1807, 4007, 5107.
- **Route** is identical seed for seed (a trigger at most once in 64). **Cables:** the same falls ±2, 0–5 more
  passes.

**Gate table** (8 seeds; falls / passes of 8; the v4 cards are §22.4's stored scorecards):

| card | v4 off | v4 meas | **v5 off** | **v5 meas** |
|---|---|---|---|---|
| stand_10s (8/8) | 8 | 8 | 8 | 8 |
| line_1m falls (≤ 2) | 0 | 1 | 0 | 1 |
| walk_steps_L / R falls | 0 / 0 | 1 / 0 | 0 / 0 | 1 / 0 |
| push_gauntlet falls | 0 | 1 | 0 | 1 |
| **lab_wander upright (≥ 6)** | 7 | 7 | **7** | **7** |
| lab_route passes (≥ 6) | 8 | 7 | 8 | 7 |
| in-range 0.12 / 0.18 / 0.24 m (≥ 0.85) | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 |
| (lab_cables falls; passes) | 4; 2 | 3; 2 | 5; 3 | 3; 3 |
| (turn_180 falls) | 1 | 1 | 1 | 1 |
| **gate** | PASS | PASS | **PASS** | **PASS** |

- **In-range probe** (`walk_speed_probe`, 8 seeds): falls 0 / 0 / 0 (`off`) and 0 / 1 / 1 (`measured`). Travel at
  0.12 m/s is 1.00 m (`off`) and **0.90 m** (`measured`), above the 0.85 m floor; it equals v3 / v4.
- **The onset test** (64-seed open-floor start → walk at 0.12 / 0.18 / 0.24, 23.3): v5 = v4 = v3 on 191 of 192
  episodes under `measured`. The exception (probe 0.12, seed 2307) differs only after the forward fall has begun
  (end time 4.64 s, pitch past +50°), where the arms hit the floor.
- **False triggers on the open floor: 0.** The detector is v3's. Its only firings are inside falls already under
  way, as in §22.4.
- **The 64-draw forward grids** (seeds 3000–3063, the 10 scenarios, `grid --v5 --feedback --via-env`, `measured` and
  `train-slow`): v5's tables equal v4's (§22.4) line for line on both chains, e.g. `measured` fwd_0.12 2 / 64
  falls, 60 / 64 ok, and `train-slow` fwd_0.12 4 / 64 falls, 58 / 64 ok. The arms never fire there.

### 23.7 Counterfactual: R7's nine students graded on v5 (trained on v3)

Config.json with `walk_ref` → `analytic5`, everything else verbatim (run dirs `cf5_*`). The v3 column is re-graded
here, so it reproduces §20.6.

**b1r gate** (8 referee seeds, CPU; wander falls of 8 and the fall seeds):

| student | v3 `measured` | **v5 `measured`** | v3 `off` | v5 `off` |
|---|---|---|---|---|
| R7 (seed 84) d0 | 3 (207, 407, 707): no | **2 (407, 707): PASS** | 2: PASS | 3 (7, 507, 707): no |
| R7 d1 | 2 (107, 707): PASS | 2: PASS | 1: PASS | 1: PASS |
| R7 d2 | 2 (7, 707): PASS | 2: PASS | 1 (7): PASS | 1: PASS |
| R7 s1 d0 | 3 (107, 207, 707): no | **2 (107, 707): PASS** | 2: PASS | 2 (7, 707): PASS |
| R7 s1 d1 | 2 (107, 707): PASS | 2: PASS | 2: PASS | 1 (707): PASS |
| R7 s1 d2 | 1 (707): PASS | 1: PASS | 1: PASS | 1: PASS |
| R7 s2 d0 | 1 (707): PASS | 1: PASS | 3 (7, 107, 707): no | **2 (107, 707): PASS** |
| R7 s2 d1 | 2 (107, 707): PASS | 2: PASS | 2: PASS | 1 (707): PASS |
| R7 s2 d2 | 3 (7, 107, 707): no | **2 (107, 707): PASS** | 2: PASS | 1 (107): PASS |
| **passes** | **6 of 9** (§20.6: 6) | **9 of 9** | **8 of 9** (§20.6: 8) | **8 of 9** |

- **Every other card term is unchanged v3 → v5**, card for card:
  - stand, line, steps, turn, push, route (0 falls everywhere);
  - the in-range probe (0.97–1.06 / 1.21–1.30 / 1.20–1.29 m, no falls);
  - cables, except +1 fall on s2 d1 `off` and +1 pass on s1 d0 `off`.
- **Seed 707 falls in all nine students under `measured` on both references.** Under `off` it falls in seven of
  nine on v3 (d2 survives it) and in seven on v5 (d2, and s2 d2, which v5 saves there).
- **The `measured` gain is one wall fall per failing student:** 207 (d0, s1 d0) and 7 (s2 d2). It takes each one
  to exactly 2 falls, the gate's limit. On `off` v5 adds seed 7 to d0's falls and saves one or two elsewhere.

**64 seeds** (`measured`; falls of 64, first-32 subset in brackets; line_1m and cables 64 seeds):

| student | wander v3 | **wander v5** | line_1m v3 / v5 | cables v3 / v5 |
|---|---|---|---|---|
| R7 d1 | 11 (7) | **11 (5)** | 3 / 3 (same seeds) | 8 / 8 (same seeds) |
| R7 s1 d2 | 10 (4) | **8 (3)** | 4 / 4 | 15 / 14 |
| R7 s2 d0 | 11 (6) | **9 (4)** | 1 / 1 | 17 / 17 |

- **On 64 seeds v5 saves 0–2 wander falls per student.** On d1 it saves 1807, 2807 and 4407 and adds 4807, 5107
  and 5407. Seed 707 falls in all three under both references.
- **line_1m is identical** (open floor, no trigger), and so are cables within 1.

### 23.8 What addresses the onset fall (policy and robot, not the reference)

- **It is a plant-draw problem the reference cannot see and the policy rarely meets.** U(±2°) per servo gives |rock|
  > 3° on about 2 % of draws, so a training run sees it, but the reward for surviving it is diluted.
- **Training change (recommended for the arm after R10):** draw the pitch-chain offsets with an explicit per-leg
  tilt component, rock up to ±5° on a share of the episodes (say a third, lean kept), so that the policy learns a
  stance-dependent correction. The residual's sagittal authority (0.05 rad per joint, 0.15 rad over the chain)
  suffices in magnitude: rock 4.4° is 0.077 rad. R6's 0.15 survives 707 by leaning forward, which is the posture
  §20 moved away from. Telling which leg is off needs either the per-leg stance history in the observation (the
  policy has the joint encoders and the clock, so in principle it can) or a per-leg calibration term.
- **On the robot:** measure each leg's sagittal zero with the sole flat (the tilt each leg alone gives the pelvis).
  If |L − R| / 2 < 2°, this fall is outside the robot's range. If not, re-zero the pitch servos so that the per-leg
  tilts agree. That is cheaper than anything above.

### 23.9 Off is bit-identical, parity, tests (measured)

**Off is bit-identical.** Compared against an export of the parent aad3b5ee (`git archive`, the same venv) with
§22.7's hash script, extended with v4's reference tick (`sim/runs/r8tmp/offhash.py`, git-ignored). Every hash
equals §22.7's and the parent's:
- **CPU referee env** (R7 d1's config, DR on, 3 seeds × 250 steps): amplitude 0.3 `off` aee9acbabcf4 / 42f6d9fdbf10 /
  d49b7156de4f, `measured` 465eb3fb6730 / 1e0225fd7e2f / ecabc174a83f; amplitude 1.0 `off` 23bdd943b62e /
  d77314e9ba9e / 2f145b4a6981, `measured` bec6c136ad51 / fbda38aa93e7 / 933f173b60f7.
- **MJX env** (R7's line, jax impl, world on, 2 keys × 40 steps): 7b81e003f70c / 96c282eb081d.
- **Trainer** (`train_mjx.main()`, R7's line): `--steps 0` 117003636379 / a111c37368a9 / ee7131cf673d; `--steps 64`
  (one PPO update) 2986cbafa2fd / edae284bb754 / 7b0ad101d465.
- **Reference ticks** (256 random states × 100 ticks, feedback off then on): analytic a08536187cb2, analytic2
  9e7aa687226b, analytic3 853b89695558, **analytic4 4cdc1d753b53** (new here, the parent's value).
- v1–v4 npz untouched (md5 as committed); `record --v4` gives the committed v4 arrays.

**Parity R30v5** (`parity_test.py --walk-ref5`): PASS. It runs a–d as R30v4 does, on the 27-float state, with the
onset timers drawn over the window and the trims over their clip. R30v5 is in `main()`.

**Tests.** `tests/test_walk_ref_v5.py`, 13 tests:
- the state size, name and keys (every onset term 0, v4's `rx_rise` still one tick); numpy == jax at the committed
  values and with every onset term on; the committed npz is current;
- v5 = v4 with `rx_rise` 0.08 bit for bit; a shoulder push ramps h 0.25 per tick on v4's trigger tick;
- the onset gate and timers; the stance trim only in single support while stepping; `on_a` equals walking the
  capped speed outright;
- v1–v4 carry no v5 keys; both envs (state 27), `train_mjx` with the R8 option, preflight and the referee's
  replay; zero action == the rollout (feedback off / on); R30v5 in a subprocess.

**The suite.** Every test file importing walker_env, env_mjx, train_mjx, eval_precision, distill_student,
walk_ref_analytic, parity_test, preflight, walk_speed_probe or the walk_v9 tools, plus `test_night_runner.py` (89
files), `-n 6 -p no:cacheprovider`: **897 passed, 11 skipped, 0 failed**. That is the merge's 884 plus the 13 new
tests.

### 23.10 Arm R10 (job files in `build/jobs/`, not queued)

| job | flags (against R7) |
|---|---|
| `1224100001-robot_v9_walk_r10_labc` | R7's line (1223270001) verbatim, `--out` renamed, `--walk-ref analytic3` → `analytic5`; `--seed 84` |
| `1224100005-robot_v9_walk_r10_labc_s1` | the same on R7 s1's line, `--seed 85` |
| `1224100009-robot_v9_walk_r10_labc_s2` | the same on R7 s2's line, `--seed 86` |
| `…02–04, 06–08, 10–12-distill_…` | three stock distils each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-r8`, 300M steps.** The generator is `sim/runs/r8tmp/mkjobs10.py`: a diff against R9's line
  is the name and `analytic4` → `analytic5`. Everything else is R7's (pitch 0.05, feedback, kicks, lab world).
- **The branch must be pushed before the queue runs:** the runner checks out `origin/sim/walk-v9-r8`, and analytic5
  exists only in this commit.
- **Hypothesis.**
  - R10 keeps R7's open floor, since the reference is bit-identical there.
  - Trained on the reaction's earlier commit, its wall falls drop at least as far as the counterfactual: b1r ≥ 8 of
    9 under `measured` (counterfactual 9 of 9, with every passing student at exactly 2 wander falls).
  - Seed 707 will still fall (23.3): R10 does not address the onset.
- **Gate** (students, CPU referee, 8 seeds, graded under `--servo-chain off` and `measured`): section 19's R7 gate,
  with b1r ≥ 8 of 9 under `measured`. That is: the b1r gate on both chains, beats the zero-action reference (v5 +
  feedback), lean ≤ 3° (`line_1m` median, 1.4–1.6 s), seed 707 open-floor falls ≤ 1 of 3 students per card, drift
  ≤ 15°/m (16 seeds, `measured`). R10 is read against R7 and against the R7-on-v5 counterfactual (23.7).
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 12 files, `PREFLIGHT_CODE` = this worktree, `NO_NOTIFY=1`,
  `PREFLIGHT_LOG` in /tmp): **all 12 PASS** (the teachers build their env on analytic5, nq 24; the distils note that
  the teacher trains earlier the same night).
- **Trainer smoke** (`offhash.py smoke`, each teacher line, jax impl on CPU, world on). Each run goes through
  make_parser, build_env_kw and BimoMJXEnv, then `train_mjx.main()` at `--steps 0` with 8 envs, then 2 DR keys ×
  60 jitted steps of the initial policy's noise. All three:
  - observation 165, action 12, residual 0.15, pitch chain 0.05;
  - config.json `walk_ref` analytic5; initial params finite;
  - every step finite, mean reward 3.262 (R7's: no trigger in 60 steps).

  The reaction's MJX path on v5 is covered by R30v5-a and the unit tests (the env test builds the 27-float state).

**Doubts.**
- **The 9-of-9 counterfactual is thin.** Each rescued student sits at exactly 2 wander falls of 8, and the gain is
  one wall episode each (207 twice, 7 once). On 64 seeds v5 saves 0–2 wander falls per student, and the zero
  action is not better than v3 on the test seeds (15 / 17 against 16 / 16). A fresh 8-seed draw could go either way.
- **The ramp-in trade is real but small.** One tick was v4's best on both seed sets. 0.08 s keeps a third of the
  gain on the tuning seeds and none of it on the test seeds. It is the hardware-safe value asked for, not the
  sim's best.
- **The rock measure is a static approximation.** It ignores the sag, the hip-roll coupling and the knee's
  behaviour under load. It singles out every onset faller in the test populations, and moving rock alone reproduces
  the fall, so it is the cause here. But its ~3° threshold depends on the servo chain and the command.
- **Seed 707 sits on top of other tails** (heavy torso 98th pct, low CoM, stiff kd, gyro bias at the 0th pct, a 94th-
  pct first command). Setting each of these alone to nominal leaves the zero action falling, but they may set how
  close it is to the edge for the students.

## 24. Per-leg calibration tilt in training (R11)

(2026-12-24 early morning; job files only)

**Question.** §23 traced the walk-onset fall (lab_wander 707, probe 2307 / 2607) to the draw's *rock*: the two legs'
pitch-chain zero offsets tilt the torso opposite ways. The training's ±2° per-joint draw gives |rock| > 3° on
1–2 of 64 episodes, too few to learn from. This section asks three things:
- Can a default-off DR option raise that share?
- What do the current subjects do on a probe with the rock forced?
- Can an analytic, stance-dependent correction work without knowing the offsets?

**Answer.**
- **The DR option** is `--zero-offset-rock-deg R --zero-offset-rock-prob P`, in both envs (24.1). At R 4, P 0.25
  the share of episodes above 3° rises from 3.4 % to 9.6 %, and above 4° from 0.3 % to 3.6 %. The lean is
  unchanged. Off is bit-identical (24.2).
- **The rock probe** (`walk_v9_onset.py rock`, 24.3) is the test set: start → walk at 0.12 / 0.18 / 0.24 m/s on
  64 test draws with the rock forced.
  - Zero-action v5 falls on 368 of 384 episodes at ±4°. The R7 students fall on 229 and 333 of 384, the R6
    student on 256.
  - Forcing rock 0 instead removes most of the plain draws' falls: zero-action v5 14 → 6 of 192, the students
    5–8 → 1–2.
- **An IMU estimator does not work.** A per-leg integrator on the stance torso pitch (24.4) is no better than
  §23.4's trim. Walking observes the rock only after the steps begin, and the fall comes within 2–3 steps.
- **An encoder estimator does.** While the robot stands, the two legs fight each other, and the leg servos'
  own errors measure the rock directly, without the IMU and independent of the lean. Controller **`analytic6`**
  = v5 + that stand calibration (24.5).
  - At zero action it falls on 0 of 1536 rock-probe episodes in the first 4 s and on 3–5 of 192 per rock
    value overall, at every rock from −4° to +4°. v5 falls on 131–187 of 192 at ±4°.
  - Elsewhere it is better (24.6):
    - the 64-draw forward grids lose fewer: `measured` 13 → 8 falls, `train-slow` 25 → 5;
    - the referee gate passes on both chains, and seed 707's wander draw walks;
    - 64-seed wander drops 15 / 17 → 10 / 12 falls (`off` / `measured`) and route 11 / 18 → 5 / 6.
  - The one cost: in-range travel at 0.12 m/s under `measured` is 0.85 m, exactly the floor (v5 0.90).
  - **R7's nine students graded on v6, without retraining:**
    - b1r passes 9 of 9 on both chains, with 0–2 wander falls each and five students at 0 under `measured`;
    - seed 707 walks in all nine under `measured`;
    - rock-probe falls at ±4° drop from 229 / 333 to 1 / 5 of 384 (R7 d1 / s1 d2), and travel in range is
      1.00–1.07 m at 0.12 m/s.
- **Jobs:** R11 (seeds 84–86) = R10's line + `--zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25`. R12
  (seed 84) = R10 on `analytic6`, without the rock DR. Preflight passes the teachers; the distils fail only
  because the branch is not on origin yet (24.8).

### 24.1 The DR pattern (built; default off)

On a share P of the episodes, after the plain independent draw (`--zero-offset-deg`, unchanged), r ~ U(−R, R) is
added to the rock with the lean kept:

| joint | left leg | right leg |
|---|---|---|
| hip pitch | −r / 3 | +r / 3 |
| knee | +r / 3 | −r / 3 |
| ankle pitch (toe down +) | −r / 3 | +r / 3 |
| every other joint | 0 | 0 |

- **Why this split.** The sole-flat tilt is T = −(off_ankle − off_knee + off_hip_pitch) (§23.1), so the left tilt
  moves by +r and the right by −r. The lean does not move and the rock moves by r. Each joint has a unit
  coefficient in T, so equal thirds are the minimum-norm split of a tilt change over the chain, the same static
  model §23.3 used.
- **Clip.** Each pitch-chain joint's total offset (plain + added) is clipped to ±3° (`ROCK_CLIP_DEG`). The option
  requires `--zero-offset-deg` in (0, 3]. At R 4, P 0.25 the clip binds on 1.3 % of episodes, which then get a
  little less rock than r.
- **Code.** `walker_env.rock_layout / rock_apply / leg_tilts / check_rock`, shared by both envs. `rock_apply`
  takes numpy or jax.
- **Random draws.**
  - CPU env: two extra `np_random` uniforms (the gate u and r) after the plain draw, drawn only when R > 0. The
    env records r as `_rock_r`.
  - MJX env: a separate stream `fold_in(rng, 4417)` in `_draw_episode`, so reset and reseed (the Warp path) are
    the same code. With the option on, the episodes that get no tilt keep their off draw bit for bit.
- **Wiring.**
  - `train_mjx` flags and validation: both flags or neither; R > 0; P in (0, 1]; base in (0, 3]. config.json
    records the two values.
  - Preflight checks the flags and builds the env with them.
  - The distil inherits them (`distill_student.env_kwargs` takes every key).
  - **The referee drops them:** `eval_precision.make_env` and `eval_ref` pop the keys, so a student is graded on
    the referee's own plain draws. A test checks that seeds 7 and 707 draw the same offsets with and without the
    keys in the config.

**The |rock| distribution** (CPU env, 4096 resets of the R7 line's DR; MJX in brackets, 16384 keys; the lean's
sd is 1.42° in every row):

| setting | > 2° | > 3° | > 4° | > 5° | rock sd (°) |
|---|---|---|---|---|---|
| plain (`--zero-offset-deg 2`) | 16.9 % (16.0) | 3.4 % (3.3) | 0.3 % | 0.0 % | 1.42 |
| **R 4, P 0.25** | 24.8 % | **9.6 % (9.8)** | **3.6 % (3.7)** | 1.3 % (1.2) | 1.81 |
| R 5, P 0.25 | 26.7 % | 12.2 % | 5.8 % | 2.3 % | – |
| R 4, P 0.33 | 28.1 % | 12.2 % | 4.9 % | 1.7 % | – |
| R 5, P 0.33 | 31.0 % | 15.7 % | 8.0 % | 3.3 % | – |
| R 3, P 0.5 | 28.8 % | 11.4 % | 3.5 % | 0.7 % | – |

### 24.2 Off is bit-identical, parity (measured)

**Off is bit-identical.** The parent export (14538bd1, `git archive`, the same venv) was compared with §23.9's hash
script (`sim/runs/r11tmp/offhash.py`, git-ignored). Every hash equals the parent's and §23.9's:
- **CPU referee env** (R7 d1's config, DR on, 3 seeds × 250 steps): amplitude 0.3 `off` aee9acbabcf4 / 42f6d9fdbf10 /
  d49b7156de4f, `measured` 465eb3fb6730 / 1e0225fd7e2f / ecabc174a83f; amplitude 1.0 `off` 23bdd943b62e /
  d77314e9ba9e / 2f145b4a6981, `measured` bec6c136ad51 / fbda38aa93e7 / 933f173b60f7.
- **MJX env** (R7's line, jax impl, world on, 2 keys × 40 steps): 7b81e003f70c / 96c282eb081d.
- **Trainer** (`train_mjx.main()`, R7's line): `--steps 0` 117003636379 / a111c37368a9 / ee7131cf673d; `--steps 64`
  2986cbafa2fd / edae284bb754 / 7b0ad101d465.
- **Reference ticks** (256 random states × 100 ticks): analytic a08536187cb2, analytic2 9e7aa687226b, analytic3
  853b89695558, analytic4 4cdc1d753b53, **analytic5 213de021bb06** (new here; the parent's value).
- The CPU, MJX and trainer hashes were taken twice: on both trees before analytic6 went into the envs and the
  reference, then on this worktree after it. Both runs gave the values above. The reference ticks were taken after.
- v1–v5 npz untouched. `record --v5` today reproduces the committed v5 npz byte for byte (md5 352a96b1…).

**Parity R35** (`parity_test.py --zero-offset-rock`, in `main()`): PASS.
- a, the pattern through CPU and MJX `rock_apply`, 256 draws: they agree to 6.9e-10 rad. On the 238 unclipped
  draws the tilts move by exactly ±r and the lean by 0. Every pitch-chain joint stays within 3° and no other
  joint moves.
- b, the draw:
  - MJX, 4096 keys: tilt added on 0.252 of them; CPU, 512 seeds: 0.244.
  - The rest equal their off draws bit for bit. The added part is r × the layout.
  - |rock| > 3 / 4°: MJX 0.104 / 0.041, CPU 0.102 / 0.045.
- c: 40 synced airborne steps with a rock-drawn offset (rock +5.1°). The targets and observations agree exactly.
  The target with the offset minus the target without it equals the offset.

### 24.3 The rock probe and its baselines (64 test draws, `measured`)

**The tool:** `sim/walk_v9_onset.py rock OUT.jsonl --subjects … [--rocks plain,0,2,-2,3,-3,4,-4]
[--speeds 0.12,0.18,0.24] [--n 64]`, and `rock-report`.
- Each episode is the CPU referee's probe scenario: 1 s standing, then vx V straight, open floor, 10 s.
- The draws are the referee's test draws 100 i + 7. The rock is forced to the value (`--set rock=X`: the
  pitch-chain offsets moved in thirds as in 24.1, the lean kept, no clip); `plain` = as drawn.
- Cells: falls in the first 4 s of walking (before 5 s) / all falls, summed over the three speeds, of 192. The
  referee's own seeds and scenarios are untouched.
- Subjects: `z5` / `z6` zero action on the b1 config, the R7 students `r7d1` / `r7s1d2`, the R6 student `r6d1`;
  `run:RUN` and `zero:RUN[:REF]` for any run dir.

| rock | zero-action v5 | R6 d1 | R7 d1 | R7 s1 d2 | **zero-action v6** (24.5) |
|---|---|---|---|---|---|
| plain | 6 / 14 | 4 / 5 | 5 / 5 | 4 / 8 | **0 / 4** |
| 0 | 0 / 6 | 0 / 1 | 0 / 1 | 0 / 2 | 0 / 1 |
| +2 | 0 / 10 | 17 / 19 | 1 / 2 | 3 / 8 | 0 / 5 |
| −2 | 2 / 9 | 5 / 7 | 0 / 2 | 0 / 5 | 0 / 4 |
| +3 | 34 / 62 | 51 / 54 | 15 / 26 | 22 / 35 | 0 / 3 |
| −3 | 38 / 86 | 19 / 45 | 4 / 17 | 14 / 44 | 0 / 4 |
| +4 | 131 / 181 | 101 / 122 | 72 / 99 | 124 / 169 | **0 / 3** |
| −4 | 154 / 187 | 84 / 134 | 74 / 130 | 110 / 164 | **0 / 3** |
| **±4 (of 384)** | 285 / 368 | 185 / 256 | **146 / 229** | **234 / 333** | **0 / 6** |

- **The plain draws' falls are mostly rock.** With the rock forced to 0 (the lean and every other DR term as
  drawn), zero-action v5 goes from 14 to 6 falls, R7 d1 from 5 to 1, R6 d1 from 5 to 1, and none falls in the
  first 4 s.
- **Rock ±4° is the discriminating level.** Every subject falls on most episodes there. R7 d1 is the best
  student, and it still falls on 60 % of them.
- **R6's pitch authority 0.15 is not a cure.** It falls more than R7 d1 at every rock value, and it is the worst
  student at +2° and +3°.
- Per-speed tables: `sim/runs/r11tmp/probe/base.out` and `z6.out` (git-ignored; regenerate with `rock-report`).

### 24.4 Can the reference estimate the rock from the IMU? (no)

**What §23.4 tried.** The v5 stance trim (`st_k` 0.5–2, `st_tau` 0.2–1 s) low-passes the torso-pitch deviation
during each leg's single support and puts st_k × that on the same leg's stance ankle. That makes it a lagged
*proportional* term per leg. It made the zero action worse: its lag adds phase to an oscillation that is
already growing.

**The integrator variant** (`sim/runs/r11tmp/integ.py`, monkeypatched; zero-action v5, tuning draws i = 64–95,
probe 0.18, `measured`):
- One state z integrates +dev during left single support and −dev during right single support, with time
  constant τ. dev is the feedback's torso-pitch deviation from its stand baseline.
- z drives v5's ankle trims (z, −z), clipped at 0.1 rad. A common lean cancels between the stances; a rock
  drives z.
- The sign follows the stance-ankle feedback; a flipped-sign run checks it.

| integrator | plain | rock +4 | rock −4 |
|---|---|---|---|
| none (v5) | 3 (1) | 31 (21) | 32 (25) |
| τ 0.5 s | 7 (4) | 30 (24) | 31 (28) |
| τ 1 s | 4 (2) | 29 (25) | 32 (28) |
| τ 2 s | 3 (2) | 29 (21) | 32 (27) |
| τ 4 s | 4 (2) | 30 (22) | 32 (25) |
| τ 1 s, sign flipped | 17 (2) | 27 (19) | 25 (19) |

Falls of 32 (first 4 s).
- **It is not the same as §23.4's trim, but it fails for the same reason.** The tilt is observable from the IMU
  only once the robot is on one leg. The fall comes 2–3 single supports after the command (§23.3). An
  integrator slow enough to ignore the gait's own sway has not converged by then, and a fast one is §23.4's
  lagged proportional term again.
- The flipped sign is far worse on the plain draws (17 against 3), so the sign above is the right one, and it
  still does not help.
- **Verdict:** no per-stance IMU estimator was found; not pursued further.

### 24.5 The stand calibration: controller v6 (built; `--walk-ref analytic6`, `sim/walk_ref_v6ar_v6.npz`)

**The observation.** In double support with both soles flat, two legs whose zero offsets disagree cannot both
reach their targets. The pelvis settles at some pitch θ between them, and each leg's servos hold a steady error.
- Summed with the tilt weights, a leg's errors give tilt(e) = −(e_ankle − e_knee + e_hip_pitch) = T_leg − θ (e =
  the servo goal minus its reading).
- Half the L − R difference cancels θ and the lean: **rock = (tilt(e_L) − tilt(e_R)) / 2**.
- That is a measurement from the encoders alone. Gravity's load on the knees is common to both legs and cancels.

**Tuning experiment** (`sim/runs/r11tmp/calib.py`, monkeypatched v5; tuning draws i = 64–127, probe 0.18,
`measured`). Gain 1 on the estimate during the 1 s stand, then the leg targets moved by −rock_hat × the 24.1
layout:

| rock | v5 falls of 64 (first 4 s) | with the stand calibration | estimate (mean ± sd, °) |
|---|---|---|---|
| plain | 5 (3) | 3 (3) | – |
| +3 | 21 (13) | 3 (2) | +2.88 ± 0.19 |
| −3 | 26 (12) | 3 (3) | −2.87 ± 0.20 |
| +4 | 63 (42) | 5 (4) | +3.67 ± 0.31 |
| −4 | 64 (48) | 4 (4) | −3.66 ± 0.35 |

The estimate reads 0.92–0.96 of the forced rock (the feet's compliance and the hip-roll coupling take the
rest). That is enough.

**The design** (one source, numpy and jax, `V6_PARAMS`, the `v6` flag; a v6 K carries every v3–v5 key):
- **Input:** the six sagittal leg servos' errors (`CAL_LEG_JOINTS`). Each env computes them itself
  (`_wref_legerr`): the last goal and the reading as the policy sees it, after the zero offset and quantization.
  On the robot this is goal − present position from the servo bus.
- **Standing still:** command 0, sway and step engagement 0, not moving. The standing timer counts it.
- **Estimator:** after `cal_t0` 0.3 s of standing, rock_hat integrates the measured rock with time constant
  `cal_tau` 0.2 s. It is clipped to ±`cal_max` 6°, and it holds (frozen) whenever the robot is not standing still.
- **Correction:** the leg targets get −rock_hat × `CAL_W`. `CAL_W` is the DR layout (a test checks
  `CAL_W == rock_layout`), so each leg's sole-flat tilt is re-zeroed to the lean.
- **State: 29 floats** (v5's 27 + rock_hat and the standing time). Observation (165) and actions (12) are
  unchanged.
- **Without an estimate it is v5:** with rock_hat 0 and the errors absent or 0, v6 equals v5 bit for bit in the
  targets and v5's 27 floats (unit test, 128 random states).
- **Firmware cost:** six subtractions and a weighted sum per tick while standing, one integrator, and one
  constant vector added to the leg targets.

**Zero action on the rock probe** (24.3's last column): **0 of 1536 episodes fall in the first 4 s.** Overall it
falls on 3–5 of 192 per rock value, the same as at rock 0 (1) and on the plain draws (4, against v5's 14).

### 24.6 v6 elsewhere (zero action, CPU referee, the b1 config, feedback on)

**The 64-draw forward grids** (seeds 3000–3063, the 10 scenarios, `grid --v6 --feedback --via-env`; v5's from
§23.6):

| scenario | v5 `measured` falls / ok | **v6 `measured`** | v5 `train-slow` | **v6 `train-slow`** |
|---|---|---|---|---|
| stand | 0 / 64 | 0 / 64 | 0 / 64 | 0 / 64 |
| fwd 0.12 | 2 / 60 | **1 / 61** | 4 / 58 | **1 / 61** |
| fwd 0.18 (= 0.24, capped) | 2 / 60 | 2 / 62 | 7 / 57 | **1 / 62** |
| start_stop | 1 / 63 | 1 / 63 | 1 / 63 | 0 / 64 |
| back 0.08 | 3 / 39 | **2 / 49** | 1 / 34 | 2 / 38 |
| side L / R | 0 / 15, 0 / 17 | 0 / 16, 0 / 16 | 0 / 23, 0 / 28 | 0 / 24, 0 / 24 |
| turn L / R | 0 / 39, 3 / 30 | **0 / 55, 0 / 47** | 3 / 27, 2 / 31 | **0 / 40, 0 / 42** |

- `measured`: 13 → 8 falls over the grid (fwd_0.24 counted, as in the tables). Travel at 0.12 m/s is 0.94 m
  (v5 0.90). The mean heading on fwd_0.12 is −13° (v5 −7°), but the median |yaw| is lower (17° against 23°).
- `train-slow` (the training chain, where every v5 onset term cost falls, §23.4): 25 → 5 falls over the grid
  (fwd 0.18 7 → 1). Back has 1 → 2 falls, side R 28 → 24 ok; every other scenario has as many or more ok.

**Gate table** (the referee's 8 seeds; falls / passes of 8; v5 from §23.6):

| card | v5 off | v5 meas | **v6 off** | **v6 meas** |
|---|---|---|---|---|
| stand_10s (8/8) | 8 | 8 | 8 | 8 |
| line_1m falls (≤ 2) | 0 | 1 | 0 | 0 |
| walk_steps_L / R falls | 0 / 0 | 1 / 0 | 0 / 0 | 1 / 0 |
| push_gauntlet falls | 0 | 1 | 0 | 1 |
| **lab_wander upright (≥ 6)** | 7 | 7 | **6** (7, 107) | **8** |
| lab_route passes (≥ 6) | 8 | 7 | 8 | 7 |
| in-range 0.12 / 0.18 / 0.24 m (≥ 0.85) | 1.00 / 1.26 / 1.26 | 0.90 / 1.09 / 1.09 | 1.01 / 1.28 / 1.28 | **0.85** / 1.16 / 1.16 |
| (lab_cables falls; passes) | 5; 3 | 3; 3 | 2; 5 | 1; 5 |
| (turn_180 falls) | 1 | 1 | 0 | 0 |
| **gate** | PASS | PASS | **PASS** | **PASS** |

- **Seed 707's wander draw** (rock +4.4°) **walks on both chains,** where v3, v4 and v5 fell. The remaining wander
  falls on `off` (7, 107) are wall contacts.
- **The in-range travel at 0.12 m/s under `measured` is 0.85 m,** exactly the gate's floor (v5 0.90). It is the
  one card term where v6 is worse. At 0.18 / 0.24 v6 walks further (1.16 against 1.09). The 8-seed probe falls
  0 / 0 / 0 on both chains (v5 `measured` 0 / 1 / 1).

**64-seed samples** (falls of 64; v5 from §23.6):

| | wander off | wander meas | route off | route meas | cables off (pass) | cables meas (pass) |
|---|---|---|---|---|---|---|
| v5 | 15 | 17 | 11 | 18 | 27 (37) | 20 (38) |
| **v6** | **10** | **12** | **5** | **6** | **16 (41)** | 23 (36) |

- **Wander:** −5 falls on each chain, and seed 707 walks on both. The remaining falls are not traced here
  (`measured` 1307, 1507, 2607, 2807, 4007, 4607, 4707, 5007, 5107, 5307, 6007, 6107).
- **Route: 11 → 5 (`off`) and 18 → 6 (`measured`) falls.**
- **Cables:** `off` 27 → 16 falls (37 → 41 passes); `measured` +3 falls and −2 passes, inside the noise of about
  ±4 of 64.

**Counterfactual: R7's students graded on v6** (trained on v3; config.json `walk_ref` → `analytic6`, everything
else verbatim, run dirs `cf6_*`).

*Rock probe* (onset / all falls of 192; their own v3 rows from 24.3 in brackets):

| rock | R7 d1 on v6 | R7 s1 d2 on v6 |
|---|---|---|
| plain | 0 / 0 (5 / 5) | 0 / 3 (4 / 8) |
| 0 | 0 / 1 (0 / 1) | 0 / 3 (0 / 2) |
| ±2 | 0 / 1 (1 / 4) | 0 / 8 (3 / 13) |
| ±3 | 0 / 0 (19 / 43) | 0 / 5 (36 / 79) |
| **±4 (of 384)** | **0 / 1** (146 / 229) | **1 / 5** (234 / 333) |

The students trained on v3 inherit v6's rock immunity without retraining. Both pass R11's rock-probe gate term
(≤ 140) as they stand.

*b1r gate* (all nine R7 students, the referee's 8 seeds, CPU; wander falls of 8 with the fall seeds; v3 and v5
from §23.7):

| student | v3 `measured` | v5 `measured` | **v6 `measured`** | **v6 `off`** |
|---|---|---|---|---|
| R7 (seed 84) d0 | 3: no | 2: PASS | **1 (207): PASS** | 0: PASS |
| R7 d1 | 2: PASS | 2: PASS | **0: PASS** | 1 (7): PASS |
| R7 d2 | 2: PASS | 2: PASS | **0: PASS** | 0: PASS |
| R7 s1 d0 | 3: no | 2: PASS | **0: PASS** | 1 (707): PASS |
| R7 s1 d1 | 2: PASS | 2: PASS | **0: PASS** | 0: PASS |
| R7 s1 d2 | 1: PASS | 1: PASS | **0: PASS** | 1 (7): PASS |
| R7 s2 d0 | 1: PASS | 1: PASS | **1 (7): PASS** | 1 (7): PASS |
| R7 s2 d1 | 2: PASS | 2: PASS | **1 (107): PASS** | 1 (107): PASS |
| R7 s2 d2 | 3: no | 2: PASS | **2 (7, 107): PASS** | 0: PASS |
| **passes** | 6 of 9 | 9 of 9 | **9 of 9** | **9 of 9** (v5 8 of 9) |

- **Seed 707 walks in all nine students under `measured`** and in eight of nine under `off`. On v3 and v5 it fell
  in all nine under `measured`.
- **Wander falls per student drop from 1–3 (v3) or 1–2 (v5) to 0–2** under `measured`. Five of nine have none.
  What remains is the wall seeds 7, 107 and 207.
- **Every other card term holds or improves.** Stand, line, steps, turn, push and route have 0 falls everywhere.
  Cables fall 0–2. The in-range probe has no falls at 1.00–1.07 / 1.25–1.31 / 1.24–1.30 m on both chains, so the
  zero action's 0.85 m at 0.12 does not carry over to the students.
- **So the onset fix needs no retraining** for the b1r gate's terms. The rest of section 19's gate (lean, drift
  on 16 seeds, beating the zero-action reference, now v6) is not graded here.

### 24.7 R and P, and the training env

**The choice: R 4°, P 0.25** (the suggestion, kept).
- **Rock ±4° is where every subject fails** (24.3). R 4 puts 3.6 % of the episodes above 4°, 12 times the plain
  draw's share, and 9.6 % above 3° (3 times).
- **P 0.25 keeps the plain distribution on three quarters of the episodes,** so the open-floor gait is trained on
  the same draws as R10.
- **R 5 was not chosen.** It adds 2 % of episodes above 5°, beyond the probe's test level. More of its draws
  hit the 3° per-joint clip, so the tilt they get is less than r. Its zero-action training-env falls equal R 4's
  (below).

**Training-env check** (`policy_init_probe.py` on the R10 job, the reference's zero action: the trainer's MJX env
on CPU, jax impl, 64 DR keys, open floor, no kicks, 10 s at a fixed command):

| option | cmd 0.18: falls of 64 | cmd 0.12 |
|---|---|---|
| off (R10) | 22 | 17 |
| **R 4, P 0.25** | **26** | **20** |
| R 5, P 0.25 | 26 | 20 |
| R 4, P 1 (every episode) | 33 | 32 |

The zero action's falls rise by 3–4 of 64 at P 0.25, inside the run-to-run noise of about ±5. At P 1 they rise by
11–15. The training env does not explode at the chosen setting. (The training env's high base rate at action 0 is
§13's known open item: its DR is harsher than the referee's.)

### 24.8 Arms R11 and R12 (job files in `build/jobs/`, not queued)

| job | flags (against R10) |
|---|---|
| `1224110001-robot_v9_walk_r11_labc` | R10's line (1224100001) verbatim, `--out` renamed, + `--zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25`; `--seed 84` |
| `1224110005-robot_v9_walk_r11_labc_s1` | the same on R10 s1's line, `--seed 85` |
| `1224110009-robot_v9_walk_r11_labc_s2` | the same on R10 s2's line, `--seed 86` |
| `1224110013-robot_v9_walk_r12_labc` | R10's line, `--out` renamed, `--walk-ref analytic5` → `analytic6`, no rock DR; `--seed 84` |
| `…02–04, 06–08, 10–12, 14–16-distill_…` | three stock distils each (`_s128r24`, `d1 --seed 1`, `d2 --seed 2`) |

- **BRANCH `sim/walk-v9-r11`, 300M steps.** The generator is `sim/runs/r11tmp/mkjobs11.py [--r12]`. A word diff
  against R10's line is the name plus the two flags (R11), or the name plus `analytic6` (R12).
- **The branch must be pushed before the queue runs.** The runner checks out `origin/sim/walk-v9-r11`; the rock
  option and analytic6 exist only in this commit.
- **Hypothesis R11:** training on high-rock draws removes the onset falls (seed 707 in wander, 2307 / 2607 in
  the probe) without costing the 64-seed five-card falls.
- **Hypothesis R12:** a policy trained on the stand-calibrated reference keeps v6's zero-action rock immunity,
  and the policy adds R10's wall gains on top.
- **Reading the arms after the counterfactual (24.6).** R7's students on v6 already pass the b1r terms 9 of 9 and
  the rock-probe term. So:
  - R12 must at least match that counterfactual;
  - R11 matters only if v6 does not hold on the robot (its servo errors at rest, see the doubts). R11 is the
    policy-side fallback.
  - The cheapest next step needs no GPU: grade the R7-on-v6 counterfactual on the rest of section 19's gate
    (lean, drift).
- **Gate (both arms;** students, CPU referee, 8 seeds, graded under `--servo-chain off` and `measured`):
  - section 19's R7 gate with b1r ≥ 8 of 9 under `measured`. That is: the b1r gate on both chains, beats the
    zero-action reference (v5 + feedback for R11, v6 for R12), lean ≤ 3° (`line_1m` median, 1.4–1.6 s), seed
    707 open-floor falls ≤ 1 of 3 students per card, drift ≤ 15°/m (16 seeds, `measured`);
  - **plus the rock probe:** all falls at ±4° (both signs, three speeds, 384 episodes per student) ≤ half the
    R7 students' mean, i.e. **≤ 140 of 384** (R7 d1 229, R7 s1 d2 333).
  - R11 is read against R10, R12 against R10 and against zero-action v6.
- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 16 files, `PREFLIGHT_CODE` = this worktree, `NO_NOTIFY=1`,
  `PREFLIGHT_LOG` in /tmp):
  - **the four teachers PASS** (env built with the rock option or on analytic6, nq 24);
  - the 12 distils fail only on "infra/night_distill.sh is not on origin/sim/walk-v9-r11", because the branch is
    not pushed. Their other checks pass (the teacher trains earlier the same night). Re-run the pre-flight after
    the push.
- **Trainer smoke** (`offhash.py smoke`, the R11 seed-84 and R12 lines, jax impl on CPU, world on):
  - make_parser, build_env_kw, BimoMJXEnv, then `train_mjx.main()` at `--steps 0` with 8 envs, then 2 DR keys ×
    60 jitted steps of the initial policy's noise;
  - both: observation 165, action 12, residual 0.15, pitch chain 0.05, initial params finite, every step finite;
  - R11: config.json `zero_offset_rock_deg` 4.0, `_prob` 0.25, `walk_ref` analytic5, mean reward 3.373;
  - R12: `walk_ref` analytic6, no rock keys at the top level, mean reward 3.262.

### 24.9 Tests

**Parity R30v6** (`parity_test.py --walk-ref6`, in `main()`): PASS. It runs a–d as R30v5 does, on the 29-float
state, with standing states, rock_hat and servo errors drawn. It adds e, the stand calibration in the envs: on the
floor at command 0, with a +4° rock offset in both envs, over 60 synced ticks.
- The servo errors differ by 0.0 rad, the state by 5.6e-17 and the targets by 0.0.
- rock_hat reaches +3.87° at 1.2 s.

**`tests/test_zero_offset_rock.py`** (13 tests):
- the layout keeps the lean; the clip; leg_tilts reproduces seed 707's numbers; check_rock;
- off by default and not recorded; the CPU env's off draws are unchanged;
- the CPU draw adds the pattern on a share P; the MJX draw likewise, with its off episodes identical (fold_in);
- the trainer's flags and their rejections; preflight; the distil inherits the option and the referee drops it
  (seeds 7 / 707 draw the same offsets);
- the rock-probe job list and table; R35 in a subprocess.

**`tests/test_walk_ref_v6.py`** (10 tests):
- state 29, the name and keys; `CAL_W == rock_layout`; numpy == jax; the committed npz is current;
- without an estimate v6 = v5 bit for bit; the estimator's gate, convergence, hold while walking and clip; the
  correction = −rock_hat × `CAL_W`;
- v1–v5 carry no v6 keys; both envs (state 29, the servo errors), the trainer, preflight and the referee's
  replay;
- a +4° rock on the CPU referee is estimated within 1° in a 1 s stand; R30v6 in a subprocess.

**The suite.** Every test file importing walker_env, env_mjx, train_mjx, eval_precision, distill_student,
walk_ref_analytic, parity_test, preflight, walk_speed_probe or the walk_v9 tools, plus `test_night_runner.py`
(91 files). Run at `-n 4 -p no:cacheprovider`, because of the 8-process cap with grading running alongside:
**920 passed, 11 skipped, 0 failed**. That is §23.9's 897 plus the 23 new tests.

**Doubts.**
- **v6's estimate on the robot is unproven.** In the sim the servo error at rest is the leg mismatch plus
  quantization and the 0–0.25° backlash draw. A real STS3215 also has a deadband and static friction, and the
  feet need not be flat on the floor. Before a firmware runs it, log the six sagittal errors with the robot
  standing still. If |L − R| tilt is noise-level, v6 does nothing harmful; if it reads several degrees, re-zero
  the servos (§23.8), which is cheaper still.
- **v6 needs a stand before walking.** The referee's scenarios and the robot start standing. The training env
  draws its first command at reset: 20 % of the draws are stands (`ext_mix`), held 2.5–4.5 s, then resampled. So
  an R12 episode carries rock_hat 0 (v5 behaviour) until its first stand command, and R12 trains on that mix.
  The training-env check (24.7) pins the command from reset, so v6 never estimates there and it says nothing
  about R12.
- **The probe forces the rock without the clip,** so a ±4° probe draw can put a joint at 3.3° (2° plain +
  1.3°). The training draw clips at 3°.
- **The training-env check is one sample of 64 per cell** (noise about ±5). The +4 at P 0.25 is not
  distinguishable from 0.
- **v6's heading:** the mean yaw on fwd_0.12 `measured` moved from −7° to −13°, although the median |yaw| fell.

## 25. R12, R11, R10 results (graded 2026-12-24, as the runs arrived)

**The arms** (24.8, 23.10), each a teacher and three stock distils (`_s128r24`, `d1`, `d2`), R7's recipe otherwise
(pitch-chain residual 0.05 rad, clean start, kicks 0.06–0.6, lab world, 300M steps):
- **R12** (the main arm): `--walk-ref analytic6`, seeds 84 / 85 / 86 (`robot_v9_walk_r12_labc`, `_s1`, `_s2`);
- **R11**: `--walk-ref analytic5` + `--zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25`, seed 84 only;
- **R10**: `--walk-ref analytic5`, seed 84 only (its seeds 85 / 86 were dropped from the queue).

**Method.** Section 20's per-family grade, in this worktree:
- 8 seeds × nine cards, `--trace`, chains `off` and `measured`, the in-range probe; `grade.py` with `RXDIR` and
  `ACTLOG`; `doctable.py`, `fails.py`, `wallsurv.py`, `rxsum.py`, `teachers.py`, `chgroups.py`; the 0.03–0.3 kick
  probe at 0.12 m/s (32 seeds) for every student.
- **"Beats the zero-action reference"** is §19's term against the arm's own controller: for R12 the zero-action v6
  (travel ≥ 1.01 / 1.28 / 1.28 m `off`, 0.85 / 1.16 / 1.16 m `measured`, §24.6), for R11 and R10 v5 (= v3's travel);
  room passes > 14 of 24 and no open-floor card above 2 falls in both cases.
- **The controller check** before each family: the env the referee builds from the run's config.json (`v5check.py`:
  K flags, `rx_rise`, v6's `cal_*`, state size, the residual scale vector, the rock keys), and the zero action on the
  teacher's own config graded on both chains and compared card for card and seed for seed with §23.6's v5 or
  §24.6's v6 gate rows (`cmpcards.py`).
- Lean (the gate's term): the median over the grade's `line_1m` episodes of the tilt at 1.4–1.6 s (`tilt.py`). Drift:
  `walk_v9_yaw707.py batch`, 16 seeds of `line_1m`, `measured`.
- The 32-seed five-card sample under `measured` for all three students of each seed. The best student (by the 8-seed
  `measured` grade, ties by the 32-seed sample) gets the kick probes at 0.24 m/s and 0.06–0.6, the 64-seed samples on
  both chains (with the reaction log, for the wall statistics) and the 64-seed in-range probe. The estimated chance
  that a fresh 8-seed grade passes is §20.6's (binomial from the 64-seed rates, terms independent, the route term on
  the route falls as there).
- **The rock probe** for each best student: `walk_v9_onset.py rock` (§24.3), 64 test draws × 0.12 / 0.18 / 0.24 m/s,
  `measured`, rock plain, 0, ±2, ±3, ±4. **Its `plain` row is §23.3's onset test** (start → walk on the open floor,
  64 seeds, an onset fall = a fall before 5 s with no contact).
- CPU only (`CUDA_VISIBLE_DEVICES=`, `JAX_PLATFORMS=cpu`), every worker single-threaded and pinned to its own two
  cores, at most 10 workers (another job shared the machine). Scripts in `/tmp/r10g/` (copies of `/tmp/r7g/` pointed
  at this worktree, plus `v5check.py`, `cmpcards.py`, `cardsum.py`, `onsetjobs.py`, `rockseeds.py`, `best.sh`).
- **Tool checks.** The drift tool reproduces R7 d1's 13.0 / 8.8°/m (signed −14.0°, 6 of 16 left); the onset test
  (`walk_v9_onset.py` on `probe:V`) reproduces R7 d1's 1 / 2 / 2 probe falls, all onset (23.3); `cardsum.py`
  reproduces §20.6's R7 totals (22 → 34 walking falls, room 189 / 178); the rock probe reproduces §24.6's R7 d1 and
  s1 d2 on v6 rows (plain 0 / 0 and 0 / 3, ±4 0 / 1 and 1 / 5).

### 25.1 R7's best students on v5, 64 seeds on both chains (for R10)

§23.7 had the R7-on-v5 counterfactual's 64-seed wander, line and cables under `measured`. Re-graded here on all five
cards and both chains (copy dirs of `cf5_*`; the in-range probe is R7's own, since v5's reaction never fires on the
open floor):

| subject | chain | line_1m | push | lab_wander (up) | lab_route (pass) | lab_cables (pass) | card falls of 320 | wander: touched survived |
|---|---|---|---|---|---|---|---|---|
| R7 s84 d1 on v5 | measured | 3 (10) | 3 (0) | 11 (53) | 5 (58) | 8 (52) | 30 | 43 / 53 (81 %) |
| R7 s85 d2 on v5 | measured | 4 (16) | 3 (0) | 8 (56) | 6 (57) | 14 (48) | 35 | 48 / 55 (87 %) |
| R7 s86 d0 on v5 | measured | 1 (19) | 1 (0) | 9 (55) | 4 (60) | 17 (45) | 32 | 49 / 57 (86 %) |
| R7 s84 d1 on v5 | off | 1 (12) | 1 (0) | 11 (53) | 3 (60) | 6 (52) | 22 | 45 / 56 (80 %) |
| R7 s85 d2 on v5 | off | 1 (14) | 2 (0) | 13 (51) | 4 (58) | 10 (45) | 30 | 44 / 55 (80 %) |
| R7 s86 d0 on v5 | off | 1 (13) | 1 (0) | 13 (51) | 3 (59) | 6 (54) | 24 | 43 / 55 (78 %) |

- Against R7 on v3 (§20.6: 30 / 38 / 34 `measured`, 23 / 30 / 25 `off`) v5 saves 0–3 falls per subject; the
  estimated fresh 8-seed pass is 0.83 / 0.89 / 0.90 `measured`, 0.85 / 0.78 / 0.79 `off` (v3 0.83 / 0.84 / 0.85, 0.87 /
  0.74 / 0.75).
- On 8 seeds (all nine students, the `cf5_*` grades of §23.7): walking falls 20 → 31 of 576 (R7 on v3 22 → 34),
  room passes 192 / 181 of 216, wander 13 / 16, cables 7 / 15.

### 25.2 R7's students graded on v6: the rest of section 19's gate (the baseline R12 must beat)

§24.6 graded R7's nine students on v6 (trained on v3, config.json `walk_ref` → `analytic6`, run dirs `cf6_*`) on
the b1r terms only. Here they get the rest of section 19's gate from the same grade's traces, plus the drift, the
kick probe, and for the best student of each seed (by the 8-seed `measured` grade on v6: seed 84 d1, seed 85 d2,
seed 86 d1) the 64-seed samples on both chains, the wall statistics and the rock probe.

**Per term** (students meeting it, of 9; R7 on v3 from §20.6, R7 on v5 from §23.7 / 25.1):

| term | R7 on v6 `off` | R7 on v6 `measured` | R7 on v3 (`off` / `measured`) | R7 on v5 |
|---|---|---|---|---|
| b1r gate | **9** | **9** | 8 / 6 | 8 / 9 |
| beats the zero-action reference (v6 for v6) | 7 (seed 84 d0, d2: 0.18 m/s travel 1.26–1.27 m against v6's 1.28) | **9** | 6 / 9 | – |
| lean ≤ 3° (`line_1m` median, 1.4–1.6 s) | 9 (1.1–2.1°) | 9 (1.0–2.1°) | 9 / 9 | (= v3) |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | every card 0 | (= v3) |
| drift ≤ 15°/m (16 seeds, `measured`) | – | **9** (7.1–12.5°/m; mean 10.1) | – / 6 (10.4–22.6) | (= v3) |
| **all five** | – | **9** | – / 5 | – |

- **Walking falls 8 → 14 of 576** (`off` → `measured`; R7 on v3 22 → 34, on v5 20 → 31). Wander 5 / 5, cables 3 / 9,
  every other card 0. Room passes 206 / 197 of 216 (v3 189 / 178).
- **The drift improves on v6**, though nothing in v6 targets it: 7.1–12.5°/m (seed 84 11.8 / 9.3 / 12.1, seed 85 12.5 /
  7.1 / 12.4, seed 86 7.2 / 8.4 / 9.8) against 10.4–22.6 on v3; signed means −16…+5°, no student turns one way in more
  than 15 of 16 walks. 707 walks straight in all nine (|yaw| ≤ 11.5°/m).
- **The lean is v3's** (1.0–2.1° under `measured`; on 707 3.7–6.5°): the stand calibration re-zeroes each leg's tilt
  to the common lean and does not move the lean itself.
- **Kicks** (0.03–0.3 at 0.12 m/s, 32 seeds, `measured`): **42 of 288** (3–6 per student), against 77 on v3; the
  zero-action v6 falls 9 of 32.

**64 seeds** (falls of 64, passes in brackets; probe = falls of 64 and mean travel):

| subject | chain | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | card falls of 320 | probe 0.12 | probe 0.18 | probe 0.24 |
|---|---|---|---|---|---|---|---|---|---|---|
| v6, zero action | measured | 1 (25) | 2 (0) | 12 (52) | 6 (58) | 23 (36) | 44 | 2, 0.93 | 1, 1.22 | 1, 1.22 |
| R7 s84 d1 on v6 | measured | 0 (13) | 0 (0) | **4** (60) | 1 (61) | 7 (52) | **12** | 0, 0.92 | 0, 1.24 | 0, 1.23 |
| R7 s85 d2 on v6 | measured | 0 (19) | 0 (0) | 5 (59) | 1 (61) | 14 (44) | 20 | 3, 0.92 | 0, 1.27 | 0, 1.27 |
| R7 s86 d1 on v6 | measured | 1 (25) | 0 (0) | 8 (56) | 1 (63) | 7 (56) | 17 | 0, 1.01 | 0, 1.29 | 0, 1.28 |
| v6, zero action | off | 0 (24) | 0 (0) | 10 (54) | 5 (59) | 16 (41) | 31 | 1, 0.99 | 0, 1.24 | 0, 1.24 |
| R7 s84 d1 on v6 | off | 0 (19) | 0 (0) | 11 (53) | 2 (62) | 6 (55) | 19 | 0, 0.99 | 0, 1.24 | 0, 1.25 |
| R7 s85 d2 on v6 | off | 1 (20) | 1 (0) | 8 (56) | 2 (61) | 6 (54) | 18 | 1, 0.97 | 1, 1.25 | 1, 1.23 |
| R7 s86 d1 on v6 | off | 0 (23) | 0 (0) | 11 (53) | 1 (62) | 4 (57) | 16 | 0, 1.02 | 0, 1.27 | 0, 1.23 |

The same students' R7-on-v3 rows (§20.6, seed 86's d0 there): 30 / 38 / 34 `measured`, 23 / 30 / 25 `off`; on v5
(re-graded here on both chains, R7's best students of §20.6): 30 / 35 / 32 and 22 / 30 / 24.

- **On 64 seeds v6 halves R7's falls without retraining:** 12–20 of 320 under `measured` against 30–38 on v3; 16–19
  under `off` against 23–30. The gain is line and push (0–1 against 1–4), route (1 against 4–6) and, under
  `measured`, wander (4–8 against 10–11).
- **Under `off` the wander is v3's** (8–11 of 64; v3 10–14). v6's wall gain is on the `measured` chain.
- **Estimated chance that a fresh 8-seed grade passes** (§20.6's method): 0.99 / 0.98 / 0.93 `measured`, 0.85 / 0.93 /
  0.86 `off` (R7 on v3 0.83–0.85 / 0.74–0.87; zero-action v6 0.80 / 0.87).
- **The wall on 64 seeds** (`measured`): touching episodes survived 51 / 55 (93 %), 52 / 57 (91 %), 50 / 58 (86 %);
  falls ≤ 3 s after a fire 3 / 0 / 2 (R7 on v3 81–84 %; the zero-action v6 45 / 57, 79 %, 10 falls after a fire).
  Under `off` 45 / 56, 50 / 57, 46 / 57 (80–88 %).
- **Rock probe** (onset / all falls of 192 per row, `measured`): s84 d1 plain 0 / 0, ±4 0 / 1 of 384; s85 d2 plain
  0 / 3, ±4 1 / 5 (both = §24.6); s86 d1 plain 0 / 0, every rock row 0 / 0 or 0 / 1, ±4 **0 / 0**.
- **Kicks, best students:** 0.03–0.3 at 0.24 m/s 3 / 4 / 4 of 32 (R7 on v3 6–11); 0.06–0.6 at 0.12 28 / 28 / 28 (R7
  on v3 27–28).

### 25.3 R12 seed 84 (`robot_v9_walk_r12_labc`; graded 08:24–08:50)

**The controller check.** The referee builds v6 from the run's config.json on both chains (the env's K has v3–v6
set, `rx_rise` 0.08, `cal_tau` 0.2, `cal_t0` 0.3, `cal_max` 0.105, every onset term 0, a 29-float state, residual
0.15 with 0.05 on the six pitch joints; the same for the three students). The zero action on the teacher's own
config equals §24.6's v6 gate rows card for card and seed for seed on both chains (`cmpcards.py` against
`za_analytic6_8`), and its probe gives v6's 1.01 / 1.28 / 1.28 (`off`) and 0.85 / 1.16 / 1.16 m (`measured`).

**Answer.**
- **Every student passes the b1r gate and beats the zero-action v6 on both chains.** Walking falls 5 → 5 of 192
  (R7 seed 84: 5 → 7; R7 seed 84 on v6: 1 → 3). Line, steps, turn and push have 0 falls on both chains.
- **The wall:** `measured` wander 1 / 1 / 0 of 8 (R7 seed 84 3 / 2 / 2); 20 of 22 touching episodes survive. On 32
  seeds wander is 2 / 4 / 3 of 32 with 27 / 29, 24 / 28, 25 / 28 touching episodes surviving (86–93 %; R7 d1 77 %).
  Seed 707's wander draw walks in all three on both chains.
- **The lean is under the gate but up from R7:** `line_1m` median 2.2–2.3° under `measured` (R7 1.7–2.0°), 1.8–2.0°
  under `off`; on 32 seeds 2.9 / 2.9 / 2.9°. The 1.4–1.6 s pitch is 2.8–2.9° (R7 2.3–2.5°).
- **The policy rebuilt part of R6's hip-pitch offset:** pitch-chain |a| 0.182 (R7 0.124; = 0.009 rad), `line_1m` hip
  pitch −0.21…−0.23 / −0.33 (L / R, action units; R7 −0.04 / +0.01).
- **Drift misses on two of three:** 12.4 / 17.5 / 16.5°/m mean, but medians 5.6 / 5.5 / 7.6. The means carry a few
  right-turn spins without a fall: seed 707 (−73 / −34 / −86°/m, −79…−187° of heading over the walk), 1307 (d0 −30,
  d1 −147°/m), 807 (−23…−42°/m) and 1207. 707 walked straight for every R7 student on v3 and v6.
- **Kicks** (0.03–0.3 at 0.12 m/s): 6 / 7 / 10 of 32 (R7 seed 84 10 / 7 / 9; R7 seed 84 on v6 5 / 5 / 6).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats v6 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r12_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 100 % | 1.34 | 1.06 / 1.37 / 1.37 (0/0/0) | 3.8 / 2.9 / 5.8° | 0.17, 0 % | **PASS** | **yes** |
| r12_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 1 (7) | 1 (7) | 3 | 21 | 67 % | 1.15 | 1.05 / 1.24 / 1.20 (0/0/0) | 4.2 / 3.1 / 5.9° | 0.17, 0 % | **PASS** | **yes** |
| r12_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 100 % | 1.32 | 1.02 / 1.35 / 1.35 (0/0/0) | 3.9 / 3.1 / 5.7° | 0.17, 0 % | **PASS** | **yes** |
| **r12_labc d1** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (8) | **1** | 23 | 0 % | 1.16 | 1.03 / 1.34 / 1.30 (0/0/0) | 4.2 / 3.2 / 5.9° | 0.17, 0 % | **PASS** | **yes** |
| r12_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 50 % | 1.28 | 1.03 / 1.35 / 1.34 (0/0/0) | 3.9 / 2.9 / 5.6° | 0.17, 0 % | **PASS** | **yes** |
| r12_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 100 % | 1.06 | 1.03 / 1.20 / 1.22 (0/0/0) | 4.1 / 3.1 / 5.8° | 0.17, 0 % | **PASS** | **yes** |

(d1 and d2 tie on the 8-seed `measured` grade; d1 is the best on 32 seeds, 8 against 9 of 160.)

Falls by seed, `measured`: wander 107, 307 (backward, within 1.5 s of a contact, 23–30 s); route 707 (forward,
32.7 s, no recent contact); cables 507, 707 (forward, after the cable). `off`: cables 7, 507, 707 ×3.

**Against R7 seed 84 and R7 seed 84 on v6** (8 seeds):

| family | chain | walking falls of 192 | 707: open floor / wander / route / cables | b1r gate | beats ref | lean, 3 students; 707 | in range, mean m | room passes of 72 | line / steps L / steps R / push / wander / route / cables falls | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R12 seed 84** | off | 5 | 0 / 0 / 0 / 3 | 3 | 3 (v6) | 1.9 / 2.0 / 1.8°; 5.6–5.8° | 1.04 / 1.36 / 1.35 | 65 | 0 / 0 / 0 / 0 / 0 / 0 / 5 | 0.181 / 0.143 (0.009 / 0.021) |
| **R12 seed 84** | measured | 5 | 0 / 0 / 1 / 1 | 3 | 3 (v6) | 2.3 / 2.3 / 2.2°; 5.8–5.9° | 1.04 / 1.26 / 1.24 | 67 | 0 / 0 / 0 / 0 / 2 / 1 / 2 | 0.183 / 0.145 (0.009 / 0.022) |
| R7 seed 84 on v6 (25.2) | off / measured | 1 / 3 | 0 / 0 / 0 / 0; 0 / 0 / 0 / 1 | 3 / 3 | 1 / 3 (v6) | 1.9 / 1.6 / 1.9°; 2.0 / 1.7 / 2.1° | 1.03 / 1.27 / 1.27; 1.00 / 1.25 / 1.24 | 71 / 66 | wander 1 / 1, cables 0 / 2 | – |
| R7 seed 84 (§20.1) | off / measured | 5 / 7 | 0 / 2 / 0 / 0; 0 / 3 / 0 / 0 | 3 / 2 | 0 / 3 (v3) | 1.6 / 1.6 / 1.7°; 1.9 / 1.7 / 2.0° | 1.01 / 1.24 / 1.23; 0.98 / 1.22 / 1.20 | 67 / 63 | wander 4 / 7, cables 1 / 0 | 0.124 / 0.145 (0.006 / 0.022) |

**Heading drift** (16 seeds, `measured`): d0 / d1 / d2 12.4 / 17.5 / 16.5°/m mean (medians 5.6 / 5.5 / 7.6); signed
−17 / −28 / −15°; left turns 9 / 7 / 10 of 16; no fall; 1.4–1.6 s pitch 2.9 / 2.8 / 2.8°; 707 spins (−73 / −34 /
−86°/m).

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R12 d1** | 0 (19) | 0 (0) | 4 (28) | 2 (30) | 2 (28) | **8** | 28 / 4; 69; 2 | −0.027; +0.38; 0.190 / 0.197 | 2.9° (5.9°) |
| R12 d2 | 0 (17) | 0 (0) | 3 (29) | 3 (29) | 3 (27) | 9 | 28 / 3; 63; 2 | −0.028; +0.36; 0.192 / 0.198 | 2.9° (5.8°) |
| R12 d0 | 0 (19) | 0 (0) | 2 (30) | 3 (29) | 5 (26) | 10 | 29 / 2; 72; 2 | −0.027; +0.35; 0.194 / 0.196 | 2.9° (5.9°) |
| R7 d1 (§20.1) | 3 (3) | 3 (0) | 7 (25) | 3 (29) | 3 (26) | 19 | 26 / 6; 70; 3 | −0.032; +0.28 | 2.2° (5.4°) |

- Line / push: no fall on 32 seeds (R7 d1: 2307, 2607, 2907). Wander: 2807 at 5.7–6.0 s in every student (backward),
  the rest late contacts. Route: 1307 and 1907 at 42 s in every student.
- Cables 2–5 (R7 d1 3).

**Kicks** (`measured`; falls of 32): 0.03–0.3 at 0.12 m/s d0 / d1 / d2 6 / 7 / 10; d1 at 0.24 m/s 8, at 0.06–0.6 27
(R7 d2 6 and 27; R7 d1 on v6 3 and 28).

**64 seeds, d1** (the 64-seed margin's seed-84 subject; falls of 64, passes in brackets):
- `measured`: line 0 (37), push 0 (0), wander 9 (55), route 6 (55), cables 12 (50): **27 of 320**; probe 1, 0.91 /
  1, 1.24 / 0, 1.24 m. `off`: 0 (40), 0 (0), 10 (54), 5 (55), 14 (43): **29**; probe 2, 0.94 / 0, 1.28 / 1, 1.26.
- R7 d1 (§20.6): 30 / 23; **R7 d1 on v6 (25.2): 12 / 19.** The open floor is clean (0 line / push falls on both
  chains; R7 d1 3 / 1), but wander (9 / 10), route (6 / 5) and cables (12 / 14) are all worse than R7 d1 on v6
  (4 / 11, 1 / 2, 7 / 6).
- The wall, `measured`: 46 of 55 touching episodes survive (84 %; R7 d1 81 %, R7 d1 on v6 93 %); 2 falls ≤ 3 s after
  a fire. `off` 44 / 54 (81 %).
- Estimated fresh 8-seed pass: 0.88 `measured`, 0.87 `off` (R7 d1 0.83 / 0.87; R7 d1 on v6 0.99 / 0.85).
- **Rock probe** (onset / all of 192 per row): plain 0 / 2, 0 0 / 4, ±2 0 / 6, ±3 0 / 5, **±4 0 / 7 of 384**; no fall
  in the first 4 s of walking at any rock. The late falls (1307, 3707, 5107, 6207, at 6.5–9.7 s) are the same seeds
  at rock 0. R11 / R12's rock term (≤ 140 of 384) is met; R7 d1 on v6 has 0 / 1.

**R12 gate, seed 84** (section 19's terms with the reference = zero-action v6; students meeting the term of 3):

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 3 | 3 | **yes** |
| beats the zero-action v6 | 3 | 3 | **yes** |
| lean ≤ 3° | 3 (1.8–2.0°) | 3 (2.2–2.3°; 32 seeds 2.9°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** (707 falls in route 1, cables 1 / 3) |
| drift ≤ 15°/m (16 seeds, `measured`) | – | 1 (d0 12.4; d1 17.5, d2 16.5) | **1 of 3** |
| rock probe ±4° ≤ 140 of 384 (best student) | – | d1 7 | **yes** |
| all five | – | **1 (d0)** | |

**Teacher** `r12_labc`: training-eval episode 339 steps at 303M (305–356), reward per step 5.43, `policy_dist_mean_std`
0.093 (R7 341, 5.39, 0.093); walking falls 0 / 1, wander upright 8, route 8 (`off`), room passes 23 / 23; in range
1.00 / 1.36 / 1.36 and 1.04 / 1.23 / 1.22 m; lean 3.8 / 3.1 / 5.8°.

### 25.4 R12 seed 85 (`robot_v9_walk_r12_labc_s1`; graded 09:26–09:50)

**Controller check:** as seed 84 (v6 from the config; the zero action on the teacher's config = §24.6's rows on both
chains, probe 1.01 / 1.28 / 1.28 and 0.85 / 1.16 / 1.16 m).

**Answer: the cleanest family so far everywhere but the cables.**
- **b1r and beats-v6 3 of 3 on both chains. Walking falls 7 → 10 of 192** (R7 seed 85 10 → 15; on v6 5 → 5), and
  **every one is in `lab_cables`, except one late route fall on 707**. No wander fall on 8 seeds on either chain;
  41 of 41 touching episodes survive.
- **Lean 1.6–1.7°** under `measured` (`line_1m` median; R7 seed 85 1.7–1.9°), 1.8–2.2° under `off`; 32 seeds 1.7–1.8°.
  The pitch-chain |a| is R7's (0.134 against 0.129; hip pitch −0.14 / −0.13 on `line_1m`).
- **Drift 7.4 / 10.1 / 7.3°/m** (medians 4.4 / 6.2 / 5.4), no bias (9 / 10 / 7 of 16 left). 707 walks at 7–15°/m; the
  largest single walk is d1's 1307 (+35°/m).
- **Cables are the cost:** 7 / 9 falls of 24 (R7 seed 85 5 / 9; on v6 3 / 5), all after touching the cable, 5 forward,
  2 back, 2 sideways under `measured` (307 ×3, 507 ×2, 707 ×2, 107, 607). On 32 seeds 6–9 of 32 (R7 s85 5–11).
- **Kicks** (0.03–0.3 at 0.12 m/s): 3 / 5 / 4 of 32 (R7 seed 85 8 / 10 / 10; on v6 3 / 6 / 5).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats v6 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r12_labc_s1 d0 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 0 % | 1.30 | 1.04 / 1.30 / 1.30 (0/0/0) | 3.3 / 1.7 / 4.8° | 0.14, 0 % | **PASS** | **yes** |
| r12_labc_s1 d0 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 1 (7) | 3 (4) | 4 | 19 | 50 % | 1.11 | 1.06 / 1.30 / 1.30 (0/0/0) | 3.2 / 1.7 / 4.7° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s1 d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 100 % | 1.25 | 1.03 / 1.30 / 1.31 (0/0/0) | 3.4 / 2.0 / 4.9° | 0.14, 0 % | **PASS** | **yes** |
| r12_labc_s1 d1 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 4 (4) | 4 | 20 | 75 % | 1.09 | 1.01 / 1.30 / 1.30 (0/0/0) | 3.2 / 1.8 / 4.8° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s1 d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 3 (5) | 3 | 21 | 33 % | 1.25 | 1.05 / 1.30 / 1.29 (0/0/0) | 3.2 / 1.7 / 4.6° | 0.14, 0 % | **PASS** | **yes** |
| **r12_labc_s1 d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (5) | **2** | 21 | 50 % | 1.12 | 1.04 / 1.31 / 1.30 (0/0/0) | 3.1 / 1.6 / 4.5° | 0.15, 0 % | **PASS** | **yes** |

**Against R7 seed 85 and R7 seed 85 on v6** (8 seeds):

| family | chain | walking falls of 192 | 707: open floor / wander / route / cables | b1r gate | beats ref | lean, 3 students | in range, mean m | room passes of 72 | wander / route / cables falls (others 0) | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R12 seed 85** | off | 7 | 0 / 0 / 0 / 2 | 3 | 3 (v6) | 1.9 / 2.2 / 1.8° | 1.04 / 1.30 / 1.30 | 64 | 0 / 0 / 7 | 0.132 / 0.143 (0.007 / 0.021) |
| **R12 seed 85** | measured | 10 | 0 / 0 / 1 / 2 | 3 | 3 (v6) | 1.7 / 1.7 / 1.6° | 1.04 / 1.30 / 1.30 | 60 | 0 / 1 / 9 | 0.135 / 0.146 (0.007 / 0.022) |
| R7 seed 85 on v6 (25.2) | off / measured | 5 / 5 | 0 / 1 / 0 / 1; 0 / 0 / 0 / 2 | 3 / 3 | 3 / 3 (v6) | 2.1 / 2.1 / 2.0°; 1.7 / 1.9 / 1.7° | 1.04 / 1.28 / 1.29; 1.03 / 1.29 / 1.29 | 66 / 65 | 2 / 0 / 3; 0 / 0 / 5 | – |
| R7 seed 85 (§20.4) | off / measured | 10 / 15 | 0 / 3 / – / 0; 0 / 3 / – / 2 | 3 / 2 | 3 / 3 (v3) | 2.1 / 2.2 / 2.1°; 1.7 / 1.9 / 1.7° | 1.03 / 1.27 / 1.28; 1.03 / 1.28 / 1.29 | 58 / 55 | 5 / 0 / 5; 6 / 0 / 9 | 0.129 / 0.136 (0.006 / 0.020) |

**Heading drift** (16 seeds, `measured`): d0 / d1 / d2 7.4 / 10.1 / 7.3°/m mean (medians 4.4 / 6.2 / 5.4); signed +4 /
+7 / +2°; left turns 9 / 10 / 7 of 16; no fall; 1.4–1.6 s pitch 1.6 / 1.7 / 1.6°.

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median (707) |
|---|---|---|---|---|---|---|---|---|---|
| **R12 s85 d2** | 0 (14) | 0 (0) | 3 (29) | 0 (32) | 6 (25) | **9** | 29 / 3; 55; 1 | −0.029; +0.32; 0.186 / 0.181 | 1.7° (4.5°) |
| R12 s85 d1 | 0 (13) | 0 (0) | 2 (30) | 0 (32) | 9 (22) | 11 | 28 / 2; 56; 1 | −0.027; +0.31; 0.186 / 0.183 | 1.8° (4.8°) |
| R12 s85 d0 | 0 (10) | 0 (0) | 2 (30) | 1 (31) | 9 (20) | 12 | 28 / 2; 74; 2 | −0.028; +0.32; 0.189 / 0.183 | 1.7° (4.7°) |
| R7 s85 d2 (§20.4) | 3 (9) | 2 (0) | 4 (28) | 3 (29) | 5 (26) | 17 | 27 / 3; 87; 2 | −0.024; +0.30 | 2.0° (5.0°) |

- No line or push fall (R7 s85: 2307, 2607). Wander: 2807 at 5.9–7.5 s (backward) in every student, the rest late
  contacts. Route: only d0's 707 (31.5 s).

**64 seeds, d2** (the best by the 8-seed `measured` grade; falls of 64, passes in brackets):
- `measured`: line 0 (26), push 0 (0), wander 5 (59), route 4 (60), cables 16 (44): **25 of 320**; probe 0, 0.97 /
  0, 1.27 / 0, 1.26 m. `off`: 2 (27), 3 (0), 8 (56), 4 (59), 8 (49): **25**; probe 0, 0.97 / 0, 1.24 / 0, 1.21. The `off`
  line / push falls are two seeds (5107, 6007, backward at 10–12 s, the same in both cards) and push 4707.
- R7 s85 d2 (§20.6): 38 / 30; **R7 s85 d2 on v6 (25.2): 20 / 18.** Wander and route beat both (5 / 8 and 4 / 4
  against 5 / 8 and 1 / 2 on v6), cables are the worst of the three under `measured` (16; on v6 14, on v3 18).
- The wall, `measured`: 51 of 56 touching episodes survive (91 %; R7 s85 d2 on v6 91 %); `off` 50 / 58 (86 %).
- Estimated fresh 8-seed pass: **0.97 `measured`, 0.92 `off`** (R7 s85 d2 0.84 / 0.74; on v6 0.98 / 0.93).
- Kicks (`measured`, of 32): 0.03–0.3 at 0.12 m/s 4, at 0.24 m/s 4, 0.06–0.6 26 (R7 s85 d2 on v6 6, 4, 28).
- **Rock probe:** one fall in 1536 episodes (−3°, 0.12 m/s, after 4 s); **plain 0 / 0, ±4 0 / 0 of 384** (R7 s85 d2 on v6
  0 / 3 and 1 / 5, §24.6).

**R12 gate, seed 85:** b1r 3 / 3, beats v6 3 / 3 (both chains), lean 3 / 3 (1.6–1.7° `measured`), 707 open floor 0 on
every card, drift 3 / 3 (7.3–10.1°/m), rock ±4 0 of 384: **all five met by 3 of 3 students.**

### 25.5 R12 seed 86 (`robot_v9_walk_r12_labc_s2`; graded 10:26–10:50)

**Controller check:** as seeds 84 and 85 (the zero action on the teacher's config = §24.6's v6 rows on both chains).

**Answer: the third clean family; its lean is up from R7 seed 86's unusually low 1.0°, its drift has a small left bias.**
- **b1r and beats-v6 3 of 3 on both chains. Walking falls 8 → 6 of 192** (R7 seed 86 7 → 12; on v6 2 → 6): wander 4 /
  3, cables 4 / 3, nothing else. The wander falls are one draw, 107, in all three students (backward at 25–30 s,
  after 15–20 s pressed against furniture, contact `c1` from 9.9 s); 707's wander draw walks in all.
- **Lean 1.5–1.6°** under `measured` (R7 seed 86 1.0–1.1°; R7 seed 86 on v6 1.0–1.1°), 1.6–1.7° under `off`; 32 seeds
  1.7°. Pitch-chain |a| 0.147 (R7 0.112), hip pitch −0.10 / −0.06 on `line_1m`.
- **Drift 8.4 / 7.6 / 10.9°/m** (medians 6.5 / 6.0 / 6.9), but **12–14 of 16 walks turn left** (signed +9 / +4 / +7°;
  707 +12…+21°/m). Under the term on every student.
- **Kicks** (0.03–0.3 at 0.12 m/s): 7 / 8 / 8 of 32 (R7 seed 86 9 / 8 / 6; on v6 4 / 4 / 4).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | forward share | swing peak cm | in range m (falls) | lean 507 / 607 / 707 | mean abs a, share >= 0.8 | b1r gate | beats v6 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r12_labc_s2 d0 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (5) | 3 | 20 | 33 % | 1.34 | 1.05 / 1.29 / 1.29 (0/0/0) | 3.3 / 1.7 / 4.7° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s2 d0 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 0 % | 1.17 | 1.04 / 1.29 / 1.30 (0/0/0) | 3.4 / 1.8 / 4.9° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s2 d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (6) | 3 | 20 | 0 % | 1.37 | 1.06 / 1.29 / 1.30 (0/0/0) | 3.2 / 1.8 / 4.7° | 0.15, 0 % | **PASS** | **yes** |
| **r12_labc_s2 d1** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | **2** | 22 | 0 % | 1.19 | 1.05 / 1.30 / 1.30 (0/0/0) | 3.3 / 1.9 / 4.8° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s2 d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 0 % | 1.37 | 1.05 / 1.29 / 1.29 (0/0/0) | 3.0 / 1.8 / 4.6° | 0.15, 0 % | **PASS** | **yes** |
| r12_labc_s2 d2 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (6) | 2 | 21 | 0 % | 1.19 | 1.05 / 1.30 / 1.30 (0/0/0) | 3.3 / 1.9 / 4.8° | 0.16, 0 % | **PASS** | **yes** |

(All three tie at 2 on the 8-seed `measured` grade; d1 and d2 tie at 7 on 32 seeds; d1 is taken for its room passes
and drift.)

**Against R7 seed 86 and R7 seed 86 on v6** (8 seeds):

| family | chain | walking falls of 192 | 707: open floor / wander / route / cables | b1r gate | beats ref | lean, 3 students | in range, mean m | room passes of 72 | wander / route / cables falls (others 0) | mean abs a pitch / roll-yaw (rad) |
|---|---|---|---|---|---|---|---|---|---|---|
| **R12 seed 86** | off | 8 | 0 / 0 / 0 / 1 | 3 | 3 (v6) | 1.7 / 1.6 / 1.7° | 1.05 / 1.29 / 1.29 | 62 | 4 / 0 / 4 | 0.146 / 0.152 (0.007 / 0.023) |
| **R12 seed 86** | measured | 6 | 0 / 0 / 0 / 1 | 3 | 3 (v6) | 1.6 / 1.5 / 1.6° | 1.05 / 1.30 / 1.30 | 65 | 3 / 0 / 3 | 0.147 / 0.152 (0.007 / 0.023) |
| R7 seed 86 on v6 (25.2) | off / measured | 2 / 6 | 0 on the open floor | 3 / 3 | 3 / 3 (v6) | 1.1 / 1.1 / 1.2°; 1.0 / 1.0 / 1.1° | 1.06 / 1.30 / 1.29; 1.05 / 1.30 / 1.29 | 69 / 66 | 2 / 0 / 0; 4 / 0 / 2 | – |
| R7 seed 86 (§20.5) | off / measured | 7 / 12 | 0 / 3 / – / 0; 0 / 3 / – / 1 | 2 / 2 | 3 / 3 (v3) | 1.1 / 1.1 / 1.2°; 1.0 / 1.0 / 1.1° | 1.05 / 1.29 / 1.28; 1.03 / 1.28 / 1.27 | 64 / 60 | 7 / 0 / 0; 6 / 0 / 6 | 0.110–0.112 / 0.148 (0.006 / 0.022) |

**Heading drift** (16 seeds, `measured`): d0 / d1 / d2 8.4 / 7.6 / 10.9°/m mean (medians 6.5 / 6.0 / 6.9); signed +9 /
+4 / +7°; left turns 14 / 12 / 13 of 16; no fall; 1.4–1.6 s pitch 1.5 / 1.6 / 1.6°.

**32 seeds, `measured`:**

| subject | line_1m | push_gauntlet | lab_wander (up) | lab_route (pass) | lab_cables (pass) | falls of 160 | wander: touched / fell; fires; falls ≤ 3 s after a fire | back-off m/s; turn × side rad/s; mean abs a engaged / not | lean 1.4–1.6 s median |
|---|---|---|---|---|---|---|---|---|---|
| **R12 s86 d1** | 0 (15) | 0 (0) | 3 (29) | 0 (32) | 4 (27) | **7** | 28 / 3; 67; 1 | −0.023; +0.30; 0.183 / 0.181 | 1.7° |
| R12 s86 d2 | 0 (11) | 0 (0) | 4 (28) | 0 (32) | 3 (27) | 7 | 29 / 4; 76; 3 | −0.032; +0.28; 0.188 / 0.181 | 1.7° |
| R12 s86 d0 | 0 (12) | 0 (0) | 3 (29) | 1 (31) | 4 (27) | 8 | 28 / 3; 62; 2 | −0.031; +0.28; 0.186 / 0.180 | 1.7° |
| R7 s86 d0 (§20.5) | 1 (8) | 1 (0) | 6 (26) | 2 (30) | 8 (24) | 18 | 28 / 5; 66; 4 | −0.031; +0.34; 0.172 / 0.166 | 1.1° |

- No line or push fall (R7 s86: 2307). Wander: 2807 at 6.8–7.1 s (backward) in every student and 107 late; the
  onset-type wander fall on 707 (R7 s86 3.7–3.8 s, every student) is gone. Route only d0's 1307.

**64 seeds, d1** (falls of 64, passes in brackets):
- `measured`: line 0 (32), push 0 (0), wander 7 (57), route 3 (61), cables 11 (49): **21 of 320**; probe 1, 0.95 /
  0, 1.25 / 0, 1.26 m. `off`: 1 (23), 1 (0), 13 (51), 2 (60), 8 (50): **25**; probe 0, 1.00 / 0, 1.22 / 0, 1.22. The `off`
  open-floor falls are one seed (1307, backward at 13.4 s, in line and push).
- R7 s86 d0 (§20.6): 34 / 25; **R7 s86 d1 on v6 (25.2): 17 / 16.**
- The wall: 49 of 56 touching episodes survive under `measured` (88 %), 43 / 56 under `off` (77 %; 6 falls ≤ 3 s after
  a fire). `off` wander 13 of 64 is the weakest number of the three best students.
- Estimated fresh 8-seed pass: 0.95 `measured`, **0.79 `off`** (R7 s86 d0 0.85 / 0.75; R7 s86 d1 on v6 0.93 / 0.86).
- Kicks (`measured`, of 32): 0.03–0.3 at 0.12 m/s 8, at 0.24 m/s 7, 0.06–0.6 29 (R7 s86 d1 on v6 4, 4, 28).
- **Rock probe:** plain 0 / 1, ±2 1 / 2, ±3 1 / 2, **±4 0 / 3 of 384**. Every fall is at 0.12 m/s and 8 of the 9
  are one draw (1307, at 4.9–6.3 s, at every rock including plain and 0; the ninth is 5307 at +4°, 10.2 s); the two "first 4 s" cells are the same backward fall at 4.92 /
  4.96 s, 3.9 s into the walk, with no contact.

**R12 gate, seed 86:** b1r 3 / 3, beats v6 3 / 3 (both chains), lean 3 / 3 (1.5–1.6°), 707 open floor 0 on every card,
drift 3 / 3 (7.6–10.9°/m), rock ±4 3 of 384: **all five met by 3 of 3 students.**

### 25.6 R12 arm verdict (nine students, three seeds)

**Per term** (students meeting it, of 9):

| term | R12 `off` | R12 `measured` | R7 on v6 (25.2) `off` / `measured` | R7 on v3 (§20.6) `off` / `measured` |
|---|---|---|---|---|
| b1r gate | **9** | **9** | 9 / 9 | 8 / 6 |
| beats the zero-action reference (v6; R7 on v3: v3) | **9** | **9** | 7 / 9 | 6 / 9 |
| lean ≤ 3° | 9 (1.6–2.2°) | 9 (1.5–2.3°) | 9 / 9 (1.0–2.1°) | 9 / 9 (1.0–2.2°) |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | every card 0 | every card 0 |
| drift ≤ 15°/m (16 seeds, `measured`) | – | **7** (7.3–17.5; mean 10.9) | – / 9 (7.1–12.5; mean 10.1) | – / 6 |
| rock probe ±4° ≤ 140 of 384 (best student of each seed) | – | 3 of 3 (7 / 0 / 3) | – / 3 of 3 (1 / 5 / 0) | – |
| arm bar: b1r ≥ 8 of 9 under `measured` | – | **met (9)** | met (9) | not met (6) |
| **all five** | – | **7** (seed 84 d1, d2 miss drift) | – / **9** | – / 5 |

**Falls on 8 seeds** (`off` → `measured`, of 576):

| arm | walking falls | wander | route | cables | open floor | room passes of 216 |
|---|---|---|---|---|---|---|
| **R12** | **20 → 21** | 4 / 5 | 0 / 2 | 16 / 14 | 0 / 0 | 191 / 192 |
| R7 on v6 (25.2) | 8 → 14 | 5 / 5 | 0 / 0 | 3 / 9 | 0 / 0 | 206 / 197 |
| R7 on v5 (25.1) | 20 → 31 | 13 / 16 | 0 / 0 | 7 / 15 | 0 / 0 | 192 / 181 |
| R7 (§20.6) | 22 → 34 | 16 / 19 | 0 / 0 | 6 / 15 | 0 / 0 | 189 / 178 |
| R6 (§18.4) | 21 → 42 | – | – | – | – | – |

**The 64-seed margin** (best student of each seed; card falls of 320 on line, push, wander, route, cables):

| subject | `measured` | `off` | fresh 8-seed pass `measured` / `off` | wall survived, `measured` (`off`) | 64-seed probe falls, `measured` |
|---|---|---|---|---|---|
| **R12 s84 d1** | 27 (0 / 0 / 9 / 6 / 12) | 29 (0 / 0 / 10 / 5 / 14) | 0.88 / 0.87 | 46 / 55, 84 % (81 %) | 1 / 1 / 0 |
| **R12 s85 d2** | 25 (0 / 0 / 5 / 4 / 16) | 25 (2 / 3 / 8 / 4 / 8) | **0.97 / 0.92** | 51 / 56, 91 % (86 %) | 0 / 0 / 0 |
| **R12 s86 d1** | 21 (0 / 0 / 7 / 3 / 11) | 25 (1 / 1 / 13 / 2 / 8) | 0.95 / 0.79 | 49 / 56, 88 % (77 %) | 1 / 0 / 0 |
| R7 s84 d1 on v6 | **12** (0 / 0 / 4 / 1 / 7) | 19 (0 / 0 / 11 / 2 / 6) | **0.99** / 0.85 | 51 / 55, 93 % (80 %) | 0 / 0 / 0 |
| R7 s85 d2 on v6 | 20 (0 / 0 / 5 / 1 / 14) | 18 (1 / 1 / 8 / 2 / 6) | 0.98 / **0.93** | 52 / 57, 91 % (88 %) | 3 / 0 / 0 |
| R7 s86 d1 on v6 | 17 (1 / 0 / 8 / 1 / 7) | **16** (0 / 0 / 11 / 1 / 4) | 0.93 / 0.86 | 50 / 58, 86 % (81 %) | 0 / 0 / 0 |
| R7 on v3 (§20.6) | 30 / 38 / 34 | 23 / 30 / 25 | 0.83–0.85 / 0.74–0.87 | 81–84 % | – |
| R6 (§18.4) | 38 / 49 / 59 | 38 / 41 / 47 | 0.67–0.89 / 0.68–0.90 | – | – |
| zero-action v6 | 44 | 31 | 0.80 / 0.87 | 45 / 57, 79 % | 2 / 1 / 1 |
| zero-action v3 | 64 | 58 | – | – | – |

- **Against R7 on v3, R12 is better under `measured` and level under `off`:** 21–27 against 30–38, and 25–29 against
  23–30. The gain is line and push (0 under `measured` in all three, against 1–4) and the wall (wander 5–9 against
  10–11). Every best student's estimated fresh-pass chance is 0.88–0.97 under `measured`; under `off` s86 d1 drops to
  0.79 (13 wander falls). The weak card is the cables (11–16 of 64 under `measured`, R7 on v3 8–17).
- **The onset test** (§23.3; the rock probe's plain row, 64 seeds × 0.12 / 0.18 / 0.24, start → walk on the open
  floor): R12's best students fall 0 / 2, 0 / 0 and 0 / 1 of 192, **no onset fall in 576 starts** (R7 d1 on v3 1 / 2 / 2,
  all onset; on v6 0 / 0). The late falls are 1307 / 6207 for s84 d1 and 1307 for s86 d1.
- **The rock probe** (`measured`, ±2 / ±3 / ±4, onset / all of 384): s84 d1 0 / 6, 0 / 5, 0 / 7; s85 d2 0 / 0, 0 / 1,
  0 / 0; s86 d1 1 / 2, 1 / 2, 0 / 3. Against §24.3's baselines at ±4° (R7 d1 on v5 146 / 229, R7 s1 d2 on v5 234 / 333,
  the zero-action v5 285 / 368, the zero-action v6 0 / 6) every R12 cell is at the zero-action v6's level: v6 removes
  the rock failure for any policy run on it, and R12's training on v6 adds nothing measurable there.
- **Kicks** (0.03–0.3 at 0.12 m/s, nine students): 58 of 288 (R7 on v3 77, R7 on v6 42); best students at 0.24 m/s 8 /
  4 / 7 (R7 on v6 3 / 4 / 4), 0.06–0.6 27 / 26 / 29 (28 / 28 / 28).

**Does R12 replace R7, i.e. is training on v6 better than swapping v6 under R7's students? No.** On every count where
the two differ, R7's existing students on v6 are as good or better:
- all five gate terms 9 of 9 against 7 (R12 seed 84's d1 and d2 spin on 707, 1307 and 807 and miss the drift);
- 8-seed walking falls 8 → 14 against 20 → 21, mostly the cables (3 / 9 against 16 / 14);
- 64-seed falls of the three best students 49 `measured` / 53 `off` against 73 / 79 (a difference of about three
  standard deviations of the Poisson counts), the cables again (28 against 39 under `measured`) and the `off` wander;
- wall survival 86–93 % against 84–91 %, kicks 42 against 58 of 288, lean 1.0–2.1° against 1.5–2.3°.
R12 is better than R7 on v3 on the gate and under `measured`, and gives up nothing on the open floor, the onset or
the rock. It adds no
robustness that the controller change alone does not already give. One reason (§24.9): an R12 training episode
runs v6 with rock_hat 0, as v5, until its first stand command, so much of R12's training sees v5. The seed-to-seed
spread is large (seed 84's drift and pitch-chain |a| 0.18 against seeds 85 / 86's 0.13 / 0.15; R7 0.11–0.13).

**The single best candidate: `robot_v9_walk_r7_labc_s128r24d1` run on analytic controller v6** (R7 seed 84 d1, the
student trained on v3; config `walk_ref` → `analytic6`, as the `cf6_r7_labc_s128r24d1` dirs). Lowest `measured` 64-seed
count of any subject graded (12 of 320), 0 falls on 8 seeds `measured`, all five gate terms. The runner-up, if a
policy trained on v6 is wanted, is `robot_v9_walk_r12_labc_s1_s128r24d2` (R12 s85 d2: 25 / 25, 0.97 / 0.92, rock 0).

**Its full scorecard:**

| chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats v6 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `off` | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 0 (8) | 1 | 23 | 1.04 / 1.29 / 1.29 (0/0/0) | 3.9 / 2.5 / 5.4° | **PASS** | **yes** |
| `measured` | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 0 (7) | **0** | 23 | 1.00 / 1.25 / 1.25 (0/0/0) | 3.9 / 2.5 / 5.3° | **PASS** | **yes** |

| chain | 64 seeds: line / push / wander / route / cables (passes) | of 320 | probe 0.12 / 0.18 / 0.24 (falls, m) | wall: touched / survived; falls ≤ 3 s after a fire | fresh 8-seed pass |
|---|---|---|---|---|---|
| `off` | 0 (19) / 0 (0) / 11 (53) / 2 (62) / 6 (55) | 19 | 0, 0.99 / 0, 1.24 / 0, 1.25 | 56 / 45 (80 %); 7 | 0.85 |
| `measured` | 0 (13) / 0 (0) / 4 (60) / 1 (61) / 7 (52) | **12** | 0, 0.92 / 0, 1.24 / 0, 1.23 | 55 / 51 (93 %); 3 | 0.99 |

- Lean (`line_1m` median) 1.6° `off`, 1.7° `measured`; 707 open floor 0 on every card.
- Drift 9.3°/m mean (median 8.3), signed −9.6°, 5 of 16 left, no fall; 707 2.7°/m.
- Kicks (`measured`, of 32): 0.03–0.3 at 0.12 m/s 5, at 0.24 m/s 3, 0.06–0.6 28.
- Rock probe (`measured`, onset / all of 192): plain 0 / 0, 0 0 / 1, ±2 0 / 1, ±3 0 / 0, ±4 0 / 1.
- Its weak term: the wall under `off` (11 of 64 wander falls, fresh pass 0.85). Under `measured`, the chain the robot
  has, it is the best subject in this record.

**Before the robot uses v6** (§24.9's doubt; the sim cannot settle it):
1. **Log the six sagittal servo errors (hip, knee, ankle pitch, L and R) with the robot standing still** on the lab
   floor, feet flat: about ten 3 s stands, re-placing the robot between them, at the firmware's stand pose. From
   them compute each leg's pitch-chain tilt (§24's `rock_layout`) and the rock = (L − R) / 2.
2. **Decide from the numbers:** if |L − R| is at noise level and repeats between stands, v6 does nothing harmful and
   the candidate can run. If it reads several degrees and repeats, re-zero the servos first (§23.8), then repeat 1.
   If it changes from stand to stand by more than about 1° (deadband, static friction, feet not flat), v6's
   estimate is noise on the robot: run the same student on v5 (`analytic5`, 25.1's numbers) instead.
3. **Every walk must start from a stand** of at least 1.2 s (`cal_t0` 0.3 s, `cal_tau` 0.2 s; the estimate reaches
   97 % of a 4° rock in 1.2 s, 24.9). The firmware's start sequence has to hold the stand that long.

### 25.7 R11 (`robot_v9_walk_r11_labc`, seed 84; graded 11:23–11:45)

R10's line on v5 (`--walk-ref analytic5`) with the rock DR `--zero-offset-rock-deg 4 --zero-offset-rock-prob 0.25`
(24.1, 24.8). Graded on v5, which the referee builds from the config: K v3–v5, `rx_rise` 0.08, 27 state floats; the
config's rock keys (4.0 / 0.25) are dropped by the env (rock 0.0), as 24.1 intends. The zero action on the teacher's
config equals `za_analytic5_8` (§23.6's v5 rows) card for card on both chains, probe 1.00 / 1.26 / 1.26 and
0.90 / 1.09 / 1.09 m (`measured` 1 fall at 0.18 and 0.24).

**Answer: the rock DR did not teach the policy to walk on a rock.**
- **The rock probe fails R11's own term:** best student d1 at ±4° falls **259 of 384** (149 in the first 4 s), against
  R7 d1 on v5's 229 (146) and the zero-action v5's 368 (§24.3); at ±3° 49 (R7 d1 43). The term is ≤ 140. Rock 0 and
  ±2: 0–1 falls.
- **The onset test** (the probe's plain row): **6 / 6**, every one an onset fall on 2307 and 2607 at each speed (R7 d1
  on v3 1 / 2 / 2, §23.3). On the referee's 8 seeds 707's wander draw falls at 3.9 s in all three students under
  `measured` (backward, no contact), as R7's did.
- **Otherwise a sound family on v5:** b1r and beats-v5 (= v3's travel) 3 of 3 on both chains; walking falls 10 → 6 of
  192 (wander 6 / 5, cables 4 / 1; R7 seed 84 on v5 6 → 6, on v3 5 → 7); lean 1.2–1.4° (`line_1m` median; R7 seed 84
  1.7–2.0°); drift 13.7 / 12.7 / 10.3°/m, 3 of 3 (R7 seed 84 16.4 / 13.0 / 22.6); 707 open floor 0 on every card.
  Pitch-chain |a| 0.12 (R7 0.124), with a hip-pitch asymmetry on `line_1m` (−0.01…−0.04 L / −0.16 R).

**Per student** (reference: the zero-action v5):

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats v5 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r11_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | 3 | 21 | 1.03 / 1.28 / 1.28 (0/0/0) | 1.9 / 0.8 / 3.9° | **PASS** | **yes** |
| r11_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (8) | 2 | 22 | 1.01 / 1.27 / 1.27 (0/0/0) | 2.3 / 1.3 / 4.3° | **PASS** | **yes** |
| r11_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (7) | 3 | 21 | 1.04 / 1.28 / 1.30 (0/0/0) | 2.3 / 1.1 / 4.2° | **PASS** | **yes** |
| **r11_labc d1** | **measured** | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 0 (8) | **2** | 22 | 1.00 / 1.25 / 1.27 (0/0/0) | 2.7 / 1.3 / 4.3° | **PASS** | **yes** |
| r11_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 2 (6) | 4 | 20 | 1.03 / 1.27 / 1.27 (0/0/0) | 2.1 / 0.8 / 3.9° | **PASS** | **yes** |
| r11_labc d2 | measured | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 1.01 / 1.26 / 1.26 (0/0/0) | 2.5 / 1.1 / 4.3° | **PASS** | **yes** |

- Falls by seed, `measured`: wander 707 ×3 (3.9 s, onset), 107 ×2 (late contacts); cables 7. `off`: wander 707 ×3
  (4.3–12.5 s), 107 ×2, 7; cables 107, 207, 307, 507.
- Lean (`line_1m` median) `off` 1.4 / 1.2 / 1.4°, `measured` 1.2 / 1.3 / 1.2°; drift signed +7 / +2 / −3°, left 11 / 11 / 8
  of 16, no fall; 707 9–15°/m.
- Wall, 8 seeds: 16 of 18 touching episodes survive under `measured`, 17 / 20 under `off`.
- Kicks (0.03–0.3 at 0.12 m/s, `measured`): 7 / 8 / 7 of 32 (R7 seed 84 10 / 7 / 9).
- 32 seeds `measured`: d0 15 (line 2, push 2, wander 5, route 2, cables 4), d1 15 (3 / 3 / 4 / 2 / 3), d2 16 (2 / 2 / 6 /
  2 / 4); lean 1.3–1.4°. Line, push and route lose 2307 and 2607 at 3.7–4.5 s in every student (the onset draws);
  wander loses 707 at 3.9 s in every student.
- Teacher: eval episode 328 (290–357) at 303M, reward per step 5.34; walking falls 3 / 4; room passes 21 / 20.

**64 seeds, d1** (best by the 8-seed `measured` grade, ties broken by the 32-seed sample and drift):
- `measured`: line 3 (20), push 3 (0), wander 7 (57), route 4 (60), cables 9 (54): **26 of 320**; probe 2, 0.92 /
  2, 1.19 / 2, 1.20 m. `off`: 2 (24), 2 (0), 14 (50), 3 (61), 11 (51): **32**; probe 1, 0.97 / 2, 1.18 / 2, 1.20.
- R7 s84 d1 on v5 (25.1): 30 / 22; R7 s84 d1 on v6: 12 / 19.
- Wall: 50 / 56 (89 %) `measured`, 42 / 54 (78 %) `off`. Fresh 8-seed pass 0.93 / 0.75.
- Kicks: 0.03–0.3 at 0.24 m/s 10, 0.06–0.6 29 of 32.

**Rock probe, d1** (`measured`, onset / all of 192):

| rock | plain | 0 | +2 | −2 | +3 | −3 | +4 | −4 | **±4 of 384** |
|---|---|---|---|---|---|---|---|---|---|
| R11 d1 | 6 / 6 | 0 / 0 | 0 / 1 | 0 / 0 | 17 / 28 | 6 / 21 | 104 / 145 | 45 / 114 | **149 / 259** |
| R7 d1 on v5 (§24.3) | 5 / 5 | 0 / 1 | 1 / 2 | 0 / 2 | 15 / 26 | 4 / 17 | 72 / 99 | 74 / 130 | 146 / 229 |
| zero-action v6 (§24.3) | 0 / 4 | 0 / 1 | 0 / 5 | 0 / 4 | 0 / 3 | 0 / 4 | 0 / 3 | 0 / 3 | 0 / 6 |

R11 moves R7's ±4° failure from −4 towards +4 (+4 is worse than R7's, −4 better), and the total is no better. A
rock drawn in a quarter of the episodes at up to 4° (3° after the clip, 24.9) is not enough for a 0.05 rad residual
to learn the per-leg correction that v6's stand calibration does in the reference. **R11 verdict: gate terms met on
v5 except the rock term (259 of 384 against ≤ 140); no reason to prefer it to R7's students, and v6 does what R11
tried to learn.**

### 25.8 R10 (`robot_v9_walk_r10_labc`, seed 84; graded 12:26–12:50)

The R7 recipe on v5 (`--walk-ref analytic5`), built on the r8 branch (config git 14538bd1). The referee here builds
v5 from it (K v3–v5, `rx_rise` 0.08, 27 state floats, no rock keys), and the zero action on the teacher's config
equals `za_analytic5_8` card for card on both chains, probe 1.00 / 1.26 / 1.26 and 0.90 / 1.09 / 1.09 m.

**Answer: training on v5 gives a sound seed-84 family, but not a better one than R7's students on v5, and it keeps
v5's onset and rock failures.**
- **Gate on v5:** b1r and beats-v5 3 of 3 on both chains (R7 seed 84 on v5: 2 / 3 and 3 / 3); lean 1.2–1.5° (R7 seed 84
  1.7–2.0°); drift 13.8 / 13.0 / 13.9°/m, 3 of 3, with a right bias (4–5 of 16 left, signed −15…−19°; R7 seed 84 16.4 /
  13.0 / 22.6); 707 open floor 0 on every card. All five on v5: 3 of 3.
- **Walking falls 8 → 8 of 192** (R7 seed 84 on v5 6 → 6, on v3 5 → 7, on v6 1 → 3). Seed 707 falls in `lab_wander` at
  3.7 s (backward, no contact; `off` 4.0–4.6 s) and in `lab_cables` at 6.2–6.7 s in all three students on both chains.
- **The onset test** (rock probe plain row, d2): **4 / 6** of 192, the onset falls on 2307 and 2607 (R7 d1 on v3 5 / 5,
  R11 d1 6 / 6, R12 0 / 0–2).
- **Rock probe, d2:** ±4° **238 / 330 of 384**, ±3° 36 / 94 (R7 d1 on v5 146 / 229 and 19 / 43; R11 d1 149 / 259). R10 is
  the most rock-sensitive student graded here.

**Per student** (reference: the zero-action v5):

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats v5 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r10_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 1.07 / 1.32 / 1.32 (0/0/0) | 2.8 / 1.5 / 4.3° | **PASS** | **yes** |
| r10_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (6) | 3 | 20 | 1.03 / 1.28 / 1.27 (0/0/0) | 3.1 / 1.8 / 4.5° | **PASS** | **yes** |
| r10_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (6) | 3 | 20 | 1.08 / 1.32 / 1.31 (0/0/0) | 3.3 / 1.9 / 4.8° | **PASS** | **yes** |
| r10_labc d1 | measured | 0 | 0 / 0 | 0 | 0 | 2 (6) | 0 (8) | 1 (6) | 3 | 20 | 1.03 / 1.28 / 1.28 (0/0/0) | 3.6 / 2.1 / 4.8° | **PASS** | **yes** |
| r10_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 2 (5) | 3 | 20 | 1.07 / 1.32 / 1.31 (0/0/0) | 3.1 / 1.7 / 4.5° | **PASS** | **yes** |
| **r10_labc d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 1 (7) | 0 (8) | 1 (5) | **2** | 20 | 1.03 / 1.27 / 1.27 (0/0/0) | 3.2 / 1.9 / 4.6° | **PASS** | **yes** |

- Falls by seed, `measured`: wander 707 ×3 (3.7 s), 7 ×2 (late contacts); cables 707 ×3. `off`: wander 707 ×3, 107;
  cables 707 ×3, 607.
- Lean (`line_1m` median) `off` 1.2 / 1.3 / 1.3°, `measured` 1.3 / 1.5 / 1.5°; 707 lean 4.3–5.2°.
- Pitch-chain |a| 0.118 (R7 0.124); `line_1m` hip pitch −0.09 / −0.15.
- Wall, 8 seeds: 17 of 19 touching episodes survive under `measured`, 20 / 21 under `off`.
- Kicks (0.03–0.3 at 0.12 m/s, `measured`): 9 / 10 / 11 of 32 (R7 seed 84 10 / 7 / 9).
- 32 seeds `measured`: d0 18 (line 2, push 2, wander 4, route 3, cables 7), d1 14 (2 / 2 / 3 / 2 / 5), d2 18 (1 / 1 / 4 /
  2 / 10); lean 1.5–2.0°. Line and push lose 2307 (onset); route loses 2307 / 2607; wander 707 at 3.7 s in every student.
- Teacher: eval episode 348 (302–367) at 303M, reward per step 5.38; walking falls 3 / 2; room passes 21 / 21.

**64 seeds, d2** (the only student with 2 falls on the 8-seed `measured` grade; d1 is better on 32 seeds, 14 against 18):
- `measured`: line 2 (10), push 2 (0), wander 10 (54), route 3 (60), cables 19 (33): **36 of 320**; probe 3, 0.90 /
  1, 1.23 / 2, 1.21 m. `off`: 2 (11), 2 (0), 11 (53), 3 (60), 10 (45): **28**; probe 1, 0.96 / 1, 1.25 / 1, 1.24.
- R7 s84 d1 on v5 (25.1): 30 / 22; on v3 30 / 23; on v6 12 / 19.
- Wall: 45 / 54 (83 %) `measured`, 45 / 55 (82 %) `off`. Fresh 8-seed pass 0.88 / 0.85.
- Kicks: 0.03–0.3 at 0.24 m/s 12, 0.06–0.6 27 of 32.

**R10 verdict: gate met on v5 by 3 of 3 (b1r, beats v5, lean, 707, drift), but its best student is no better than
R7's on v5 (36 / 28 against 30 / 22 on 64 seeds), the onset falls stay (4 / 6), and the rock sensitivity is the
worst of the graded students (330 of 384 at ±4°). Training on v5 does not beat swapping v5 under R7's students,
and both are beaten by R7's students on v6.**

### 25.9 Recommendation

- **Deploy `robot_v9_walk_r7_labc_s128r24d1` on analytic controller v6** (25.6, with its scorecard there). Of every
  student graded in this record (R6, R7 on v3 / v5 / v6, R10, R11, R12) it has the fewest falls under `measured` on
  64 seeds (12 of 320) and none on the 8-seed grade, and v6 removes the rock and onset failures for it.
- **The recommended recipe stays R7's**; what moved the numbers is the controller, not training on it. R12 (trained on
  v6) is the fallback if a v6-trained policy is wanted (`robot_v9_walk_r12_labc_s1_s128r24d2`); R11's rock DR and R10's
  v5 training are not worth repeating as they are.
- **Before the robot uses v6, measure it** (25.6, list 1–3): the six sagittal servo errors standing still, ten stands;
  re-zero the servos if |L − R| tilt reads several degrees; fall back to v5 if the estimate does not repeat between
  stands; every walk starts from a stand of at least 1.2 s.

## 26. Remaining falls: census, cables, range sensor, kicks (R13)

**Question.** What still makes the deploy candidate (`robot_v9_walk_r7_labc_s128r24d1` on v6) fall, and which
controller change or training arm removes the largest share?

**Answers in one place.**
- **Route:** every student fall is a turn in place at 0.6 rad/s. Capping the turn rate at 0.5 rad/s (controller
  **v7**, `analytic7`) takes them 8 → 1, and the zero action's 11 → 4. The open floor is bit-identical.
- **Cables:** the trip is the foot landing on top of the 7 mm rigid capsule late in swing, not a toe stub. The swing
  apex (16 mm toe, 21 mm heel) already clears 7 mm. No analytic lever tried (lift height, lift profile, toe-tip
  compensation, speed, step frequency, feedback gain) lowers the falls beyond the noise.
- **Walls:** a forward range sensor feeding the existing wall reaction takes the three students' wander falls
  47 → 20 (both chains) and the zero action's 22 → 4, on 64 test seeds. It is a hardware suggestion.
- **Kicks:** a capture-point step makes one 0.2–0.3 m/s kick worse (zero action 7 → 37–61 of 64), so it stays out of v7.
  The candidate survives one such kick on 63 of 64 seeds. The brief's "28 of 32" is the band of repeated kicks up to
  0.6 m/s.
- **R13** (job files): R7's line with catchable kicks only (`--kick-range 0.06,0.3`). It trains on v3 and is graded
  on v7 and v6.

Method. The tools are in `/tmp/r13g` (not committed):
- a census hook on the CPU referee (`eval_precision.main`) records, every lab tick: the body pose, the gait phase and
  swing progress, the reaction state, toe and heel heights, the leg servo errors and every robot–world contact (body,
  primitive, position, normal);
- `cana.py` classifies each fall by the first non-cable contact in the 3 s before it tips (> 0.25 rad);
- the 64 test seeds are 100 i + 7; the tuning seeds are 6407–12707;
- every count of the unmodified subjects reproduces section 25's 64-seed numbers exactly.

**Noise floor.** Any parameter change reshuffles the episodes. Per 64 seeds, 8–24 outcomes flip either way
(saved + lost). A difference below about 5 falls on one 64-seed card is not a result. Only changes that hold across
students and chains are claimed here.

### 26.1 Census (v6, 64 seeds, both chains)

| subject | chain | wander | route | cables | wander falls by first contact |
|---|---|---|---|---|---|
| **R7 d1 (candidate)** | measured | **4** | **1** | **7** | arm, trigger fired: wall 2, furniture 1; foot on clutter 1 |
| R7 d1 | off | 11 | 2 | 6 | arm, fired: wall 6, furniture 1; arm + thigh, no fire 1; thigh on clutter 2; foot at the wall 1 |
| R7 s1 d2 | measured | 5 | 1 | 14 | arm: 1 fired, 1 not; clutter: foot 2, thigh 1 |
| R7 s1 d2 | off | 8 | 2 | 6 | arm: 3 fired, 2 not; leg 2; no contact 1 |
| R7 s2 d1 | measured | 8 | 1 | 7 | arm: 1 fired, 2 not; leg (clutter 4, wall foot 1) 5 |
| R7 s2 d1 | off | 11 | 1 | 4 | arm: 4 fired, 3 not; leg 4 |
| zero-action v6 | measured | 12 | 6 | 23 | arm: 9 fired, 1 not; foot at the wall 2 |
| zero-action v6 | off | 10 | 5 | 16 | arm: 5 fired; leg 5 |

- **Wander, three students, both chains (47 falls):**
  - 19 are arm-first contacts where the arm-servo trigger fired (0.04–0.1 s after the touch). The robot still went
    over backward 1.1–1.5 s later, after a head-on approach (0–12°).
  - 9 are arm-first contacts with no trigger. These include the two contacts before the detector arms at 4 s:
    seeds 2807 and 4007 touch at 2.3–3.4 s, in every subject.
  - 18 are leg-first contacts (foot or thigh on the low clutter c1 / c2, low furniture, the wall's base). The arms
    never feel these.
  - 1 has no contact.
  - No fall starts with the head or the knee.
- **Why `off` loses more in wander (11 against 4 for the candidate).** Under `off` the touches come faster:
  - arm-first touches that end in a fall: 7 of 96 (7 %) under `off`, 2 of 122 (2 %) under `measured`;
  - speed at the touch for those that fall: 0.087 m/s `off`, 0.046 `measured`. Survivors arrive at 0.036 on both;
  - the bounce at the faster approach topples the robot even with a prompt trigger.

  `off` is the instantaneous servo; `measured` is the modelled robot. So the `measured` count is the one that applies
  to the deploy question.
- **Route: every student fall is open floor, a turn in place.** The command is 0.6 rad/s with vx 0 for 2.8–17 s. The
  torso tips forward (+14–15°), with no contact.
  - Candidate: seed 3807 (`measured`); 3807 and 5307 (`off`).
  - Students s1 / s2: 5307, 3707, 3807.
  - The zero action adds roll falls while walking (1907, 2407, 6107: −14° roll) and one wall foot-first fall (5107).
- **Cables:**
  - 63–64 of 64 episodes touch a cable.
  - The first contact is the foot **landing on top** of the capsule (swing progress u ≥ 0.85, or at touchdown) in 52–59
    episodes. An early-swing toe stub is first in only 1–5.
  - Falls follow 10–20 % of the landings, 1–5 s later, after the foot rolls on the rigid 7 mm capsule. The dwell on the
    cable is the same for survivors and fallers (about 1.5 s).
  - Fallers against survivors, in the 2 s after the landing (candidate / zero action, `measured`):

    | | fallers | survivors |
    |---|---|---|
    | forward speed | −0.03…+0.04 m/s (stall) | +0.11 m/s |
    | torso pitch minimum | −15…−22° | −4…−6° |
    | roll range | 13–21° | 6–8° |
    | turn command peak | 0.50–0.57 rad/s | 0.35–0.40 rad/s |

  - **Which foot and where:**
    - fallers land with the left foot in 4 of 7 (candidate), 13 of 23 (zero action) and 9 of 14 (s1 d2);
    - along the foot, the contact sits at the toe end for the candidate's fallers (median 0.99 of the heel-to-toe
      length) and mid-foot for s1 d2's (0.46);
    - the candidate's fallers more often catch the capsule's side (top contact 3 of 7) than its survivors do (49 of
      57 on top).
  - The swing apex at the trip is 8–17 mm: the foot is high enough, it comes down in the wrong place.
  - The student matters: zero action 23, students 7 / 14 / 7.

### 26.2 Cables: clearance and what limits it

- **Cable height.** The cables are capsules of radius 3.5 mm, so 7 mm high. The world file marks the height
  "assumed": it is not measured. A real cable is softer and flatter, so a rigid round capsule that rolls the foot is
  probably the worst case.
- **The swing (zero action, 0.15 m/s, `measured`):** the toe is at 1 mm at u = 0.25 and 4 mm at u = 0.5. It peaks at
  16 mm at u ≈ 0.79; the heel peaks at 21 mm. The foot is tipped 7° toe-down at the heel's apex.
  - The cause is the swing ankle, held at its −38° cap for u = 0.09–0.44 (the inverse kinematics asks up to −43.6°),
    plus about 0.1 s of servo lag.
  - The *target* toe is under 7 mm for 35 % of the swing's ground travel.
  - A higher lift adds tip: at 30 mm, 28 % of the travel is under 7 mm, and the knee needs 218 deg/s (the budget is
    180).
- **What would clear the cables:** about 10 mm of toe height over the whole swing, which needs the ankle cap lifted
  or a shorter stride. The fallers do not stub, though. They land on top of the cable. More clearance does not change
  where the foot comes down; placement would need perception of the cable.
- **Analytic variants, lab_cables, 64 seeds, `measured`** (zero action / candidate; v6 is 23 / 7):

  | variant | zero | candidate |
  |---|---|---|
  | lift 0.03 | 26 | 16 |
  | lift 0.025 | 26 | 8 |
  | lift profile on u^0.7 (earlier apex) | 37 | 18 |
  | u^0.6 + lift 0.025 | 46 | 27 |
  | vx_max 0.12 | 15 | 9 |
  | vx_max 0.12 + lift 0.025 | 20 | 11 |
  | step frequency 0.65 Hz | 19 | 12 |
  | swing_match −0.5 (48 seeds) | 27 | 10 |
  | toe-tip compensation (lift the foot by the toe drop past the ankle cap) | 27 | 9 |
  | feedback gain fb_ka 0.4 | 23 | 3 |
  | fb_ka 0.35 / 0.5 | – | 5 / 9 |
  | turn cap wz_max 0.5 (v7, 26.3) | 15 | 9 |

  Higher, earlier or toe-compensated lifts are worse. fb_ka 0.4 looked best on the candidate, but across the three
  students on both chains it is 44 → 35 with 30 saved against 21 lost (sign test p ≈ 0.3), and at zero action 39 → 40.
  It is noise. A slower step (0.65 Hz, vx 0.12) helps only the zero action.
- **A reactive step** (a toe stub detected from the ankle-pitch servo error or a foot stall, then a higher next swing)
  was not built. Stubs are the first contact in 1–5 of 64 episodes, so it could address at most a tenth of the cable
  falls.
- **Verdict: no cable term in v7.** The cable falls follow from landing on a rigid 7 mm round object. The student
  already cuts them from 23 to 7, and the next step is either training (R13, 26.6) or measuring the real cables'
  height and stiffness.

### 26.3 Turning: controller v7 (`analytic7`)

**v7 = v6 with `wz_max` 0.70 → 0.50 rad/s.** No new term and no new state (29 floats).
- The command saturation scales the whole planar command by |vx|/vx_max + |vy|/vy_max + |wz|/wz_max ≤ 1. So a route
  turn of 0.6 rad/s becomes 0.5, and a fast turn while walking slows both axes.
- **Side effects of the same fraction:**
  - the swing lift's blend (`lift_slow` 0.03 at a slow command down to `lift` 0.02 at the full one) counts |wz|/wz_max
    too, so a turn lifts a little lower on v7;
  - the wall reaction's turn (`rx_wz` 0.5, blended with the back-off) shares the cap.
- Changes: `V7_PARAMS` = {v7}, `V7_PARAMS_SET` = {wz_max 0.5}, `record --v7` → `sim/walk_ref_v6ar_v7.npz`,
  `resolve_walk_ref("analytic7")`, plus the trainer / preflight / referee help, the onset probe's subjects (z7,
  r7*v7) and parity R30v7.
- v1–v6 are unchanged: their npz files re-record bit for bit.

**Turn cap, 64 test seeds** (falls; route passes in brackets):

| subject | chain | route v6 → v7 | cables v6 → v7 | wander v6 → v7 |
|---|---|---|---|---|
| R7 d1 | measured | 1 → **0** (61 → 62) | 7 → 9 | 4 → 8 |
| R7 d1 | off | 2 → **0** (62 → 62) | 6 → 6 | 11 → 6 |
| R7 s1 d2 | measured | 1 → 0 (61 → 63) | 14 → 13 | 5 → 6 |
| R7 s1 d2 | off | 2 → 1 (61 → 59) | 6 → 4 | – |
| R7 s2 d1 | measured | 1 → 0 (63 → 63) | – | 8 → 8 |
| R7 s2 d1 | off | 1 → 0 (62 → 62) | – | – |
| zero action | measured | 6 → 3 | 23 → 15 | 12 → 9 |
| zero action | off | 5 → 1 | 16 → 13 | 10 → 13 |

- **Route:** students 8 → 1 (saved 8, lost 1), zero action 11 → 4. The one new student fall (s1 d2 `off`, 6007) is
  forward while walking at 0.16 m/s.
- **Cables:** students 33 → 32, zero action 39 → 28.
- **Wander:** students 28 → 28, zero action 22 → 22. These are within the noise.
- **The candidate under `measured`** reads wander 4 → 8 and cables 7 → 9 on the test seeds. Each is within the noise
  (wander: 2 saved, 6 lost). On the tuning seeds 6407–12707 it reads **wander 11 → 5** (7 saved, 1 lost) and cables
  11 → 10. Over the 128 seeds that is wander 15 → 13 and cables 18 → 19: no cost.
- **Open floor:**
  - `line_1m` (32 seeds, both chains) gives the same card as v6: 0 falls, passes 5 / 9.
  - The in-range probe (64 seeds, policy) is bit-identical to v6 on both chains: `measured` 0 falls, 0.92 / 1.24 / 1.23 m
    at 0.12 / 0.18 / 0.24; `off` 0.99 / 1.24 / 1.25. Every travel is ≥ 0.85 m.
  - Zero-action v7 at 0.12 `measured`: 2 falls, 0.93 m, the same as v6.
  - These commands have wz ≈ 0, so the cap does not engage.

**Also tried and rejected: arming the wall detector at 2 s instead of 4 s.** It seemed to halve wander falls (candidate
4 → 2 and 11 → 3; zero action 12 → 5 and 10 → 5). The cause is false triggers:
- the arms are still settling at 2 s, and 44–46 of 64 episodes fire then with no contact;
- the frozen arm baseline keeps the reaction latched: the robot spends 68 % of the episode backing off and turning
  (17 % on v6).

The 4 s arming stays. Seeds 2807 and 4007 (contacts at 2.3–3.4 s) remain.

### 26.4 Walls: a forward range sensor (analysis only)

**Model** (the census hook; not in the envs):
- one ray (`mj_ray`, robot geoms excluded) from the torso front (0.10, 0, 0.07 m in the torso frame) along the torso's
  forward axis, tilted down by a set angle;
- range up to 2 m, 50 Hz, 5 mm Gaussian noise;
- when the range is below X while stepping forward (the reaction timer idle, the command vx > `rx_vmin`, engaged), it
  feeds v6's wall reaction a shoulder deflection of 3 × `ad_thr`. That gives the same back-off and turn, toward the
  command's turn side;
- the 4 s arming still applies.

**Tuning seeds 6407–12707, wander, `measured`** (falls; v6 without the sensor: zero action 6, candidate 11):

| X / tilt | 0° | 15° down |
|---|---|---|
| 0.25 m | 4 / 11 | **2 / 9** |
| 0.35 m | 6 / 9 | **5 / 7** |
| 0.50 m | 5 / 9 | 3 / 8 |

The tilted ray sees low furniture that the level ray passes over. The three tilted settings tie (11–12 summed). The
choice is 0.35 m at 15°, the middle setting.

**Test seeds (64), X 0.35 m, 15° down:**

| subject | wander `measured` | wander `off` | route (both chains) |
|---|---|---|---|
| R7 d1 (candidate) | 4 → **3** | 11 → **4** | 1 / 2 → 1 / 2 (no trigger) |
| R7 s1 d2 | 5 → 4 | 8 → 3 | 1 / 2 → 1 / 2 |
| R7 s2 d1 | 8 → 4 | 11 → 2 | 1 / 1 → 1 / 1 |
| zero-action v6 | 12 → **1** | 10 → 3 | 6 / 5 → 6 / 5 |

- **Wander:** students 47 → 20 (`measured` 17 → 11, `off` 30 → 9); zero action 22 → 4. Lost episodes: 0–1 per card.
- **Cost:** the candidate's path length is unchanged (3.17 m per episode on both); the time in a reaction rises from
  17 % to 25 %.
- **Route:** the ray never triggers. The nearest reading on the route is 0.354 m, just outside X, so a tighter route
  or a larger X would trigger it.
- **What is left:** low clutter below the ray, leg-first contacts, and oblique wall approaches.
- **Hardware suggestion for the owner:** a VL53-class time-of-flight sensor in the torso front, tilted about 15° down,
  read at 50 Hz, as a second trigger for the existing wall reaction. In simulation it buys 1 of the candidate's 4
  `measured` wander falls (7 of 11 under `off`), and 11 of the zero action's 12.
  - Implementing it in both envs (an MJX ray per tick, the parity) is the larger job. It is not done here, so
    training cannot use it yet.

### 26.5 Kicks at 0.2–0.3 m/s: a capture-point step

One kick at t = 4 s while walking at 0.12 m/s, random direction, 64 seeds, `measured`; falls of 64. `cs_kx` is v2's
catch step: foot placement offset ∝ the measured CoM velocity error from the IMU.

| kick band (m/s) | zero action | + cs_kx 0.5 | + cs_kx 1.0 | + cs_kx 1.5, dead band 0.02 |
|---|---|---|---|---|
| 0.1–0.2 | 2 | 28 | 59 | 54 |
| 0.2–0.3 | 7 | 37 | 61 | 59 |
| 0.3–0.4 | 16 | 46 | 61 | 59 |

- The candidate policy at 0.2–0.3: 1 fall without the step, 37 with cs_kx 1.0.
- A single 0.2–0.3 kick is mostly survived as it is. The section-25 figure (28 of 32) is the band of repeated kicks up
  to 0.6 m/s, where the kicks above about 0.33 m/s are not catchable (§10).
- The step adds a placement error the servo chain cannot follow within the dead time (§15.3). **Not in v7.**

### 26.6 R13 job files (`build/jobs/12241300{01..12}`, BRANCH `sim/walk-v9-r13`; not committed: build/ is ignored)

- **Teachers:** `robot_v9_walk_r13_labc`, `_s1`, `_s2`, seeds 84 / 85 / 86, three stock distils each (`_s128r24`, `d1
  --seed 1`, `d2 --seed 2`).
- **The flag line is R7's byte for byte** (`--walk-ref analytic3`, feedback, residual 0.15, pitch 0.05) **except
  `--kick-range 0.06,0.3`** (R7: 0.06,0.6). The same seeds pair each R13 student with R7's.
- **Why kicks.** Repeated kicks up to 0.6 m/s topple the zero-action reference in 54–60 of 64 training episodes
  (§15.3, Still open), and half the draws are above the catchable 0.33 m/s. Much of R7's training ends in falls
  nothing could prevent. R13 asks whether spending those episodes walking the room lowers the room falls. Of the
  candidate's 12 `measured` falls, cables are 7 and wander 4.
  - The student is what cut cable falls from 23 to 7–14 (26.1). Training is the lever left for the cables, and the
    world's cables are already in R7's training world.
- **Why v3 and not v7 for training:**
  - section 25 found training on v6 no better than swapping v6 in under R7's students;
  - v7 differs from v6 only in the turn cap, which a v3-trained student takes at grading as it takes v6 (26.3);
  - keeping `analytic3` keeps R13 a single-variable test against R7 on the same seeds.

  **Grade on v7 and v6.**
- **Gate** (in the job files):
  - section 19's R7 gate on v7 under `measured`;
  - the best student's 64-seed five cards ≤ 12 falls `measured` (the candidate on v6: 12) with cables ≤ 7;
  - the nine students' mean 64-seed cables below R7's three (7 / 14 / 7);
  - kicks read but not gated: one kick at 0.2–0.3 and 0.3–0.4, plus section 25's bands.
- **Pre-flight and smoke:** 26.7.

### 26.7 Pre-flight and trainer smoke

- **Pre-flight** (`NIGHT_DIR` = a temp queue with the 12 files, `PREFLIGHT_CODE` = this worktree, `NO_NOTIFY=1`,
  `PREFLIGHT_LOG` in /tmp):
  - the three teachers PASS (nq 24);
  - the nine distils fail only on "infra/night_distill.sh is not on origin/sim/walk-v9-r13", because the branch is not
    pushed, together with the usual note that the teacher trains earlier the same night;
  - re-run the pre-flight after the push.
- **Trainer smoke** (`offhash.py smoke`, the seed-84 and seed-86 lines, jax impl on CPU, world on):
  - make_parser, build_env_kw, BimoMJXEnv, then `train_mjx.main()` at `--steps 0`, then 2 DR keys × 60 jitted steps;
  - observation 165, action 12, residual 0.15, pitch chain 0.05, `walk_ref` analytic3;
  - config.json `kick_range` "0.06,0.3", seed 84 / 86;
  - initial params finite, every step finite, mean reward 3.454.

### 26.8 Tests and checks

- **`tests/test_walk_ref_v7.py`** (13 tests):
  - the name and npz, and the committed npz is current;
  - v7 equals v6 run with `wz_max` 0.5 bit for bit, and equals v6 itself on a straight command with no reaction;
  - the saturation (0.6 → 0.5 in place, the shared cap while walking), numpy == jax;
  - v1–v6 re-record bit for bit;
  - the MJX env, the trainer, the pre-flight, the referee's `--walk-ref-replay`, and walk_v9_onset's subjects;
  - parity R30v7 (`parity_test.py --walk-ref7`: a–e as R30v6) in a subprocess.
- **The env-importing files that touch the reference, the pre-flight or the onset probe**: night_runner,
  policy_init, residual_pitch(_react), torso_com_dr, walk_ref_analytic, walk_ref_env, walk_ref_v4–v7,
  zero_offset_rock. Run with `-n 4 -p no:cacheprovider`: **170 passed** (17 min).
- `record --v6` re-records `sim/walk_ref_v6ar_v6.npz` byte for byte.

## 27. v7, six R7 seeds, R13 (graded 2026-12-24 afternoon and evening, as the runs arrived)

**Method.** Section 25's grade, in this worktree (`sim/walk-v9-r13`, which has `analytic7`):
- Every student trained on `analytic3` is graded on a controller by a copy dir whose config.json has `walk_ref`
  swapped (`cf6_*` = v6, `cf7_*` = v7; everything else verbatim), as section 25's counterfactual.
- **Controller check** per family: the env the referee builds from each copy dir (`v5check.py`: v6 / v7 flags,
  `wz_max` 0.70 / 0.50, `cal_*`, 29 state floats), and the zero action on the teacher's config with `walk_ref` v6 and v7
  (`z6_*`, `z7_*`) compared card for card and seed for seed with seed 84's (`cmpcards.py`); the v6 one also with
  `za_analytic6_8` (§24.6).
- **Reproduction:** R7 d1's v6 grade re-run here is identical card for card, seed for seed and in the probe to
  section 25's (`cf6chk`); the first 64 seeds of every 128-seed v6 sample below reproduce section 25.2's 64-seed
  counts exactly; the v7 drift of R7's nine students equals their v6 drift walk for walk.
- **"Beats the zero-action reference" on v7** uses the zero-action v7's probe on the 8 referee seeds, which equals
  v6's (1.01 / 1.28 / 1.28 m `off`, 0.85 / 1.16 / 1.16 m `measured`); the room and open-floor terms as §25.
- **128 seeds** = the 64 test seeds (100 i + 7, i < 64) plus §26's 64 tuning seeds (i = 64–127), one referee run per
  card, chain and subject. "Saved / lost" counts the seeds that fell on one controller and not the other.
- The pass chance on a fresh 8-seed grade is §20.6's estimate (binomial, terms independent, route on its falls),
  here also from the 128-seed rates.
- CPU only, every worker on its own core pair, at most 10 workers (a lock-guarded count across batches); a pre-push
  test gate and the night trainer shared the machine until 15:45. Scripts in `/tmp/r14g/` (section 25's `/tmp/r10g/`
  pointed at this worktree, plus `mkcf.sh`, `fam.sh`, `famsum.sh`, `e128.py`, `pfreshN.py`, `rockkick.sh`, `kicks.py`).

### 27.1 Controller v7 against v6 on R7's nine students

**The controller check.** The referee builds v7 from the `cf7_*` configs on both chains (K v3–v7, `wz_max` 0.5,
`rx_rise` 0.08, `cal_tau` 0.2, `cal_t0` 0.3, `cal_max` 0.105, onset terms 0, 29 state floats); the `cf6_*` configs give
`wz_max` 0.7. The zero action on v7 differs from v6 on the 8 seeds only in the room: `off` wander 2 falls (7, 107)
against 1 (107), cables 2 / 2 falls with 5 against 4 passes `off`, 1 against 2 falls `measured`. Every open-floor card
and the probe are identical. The zero-action v7 passes the b1r gate on both chains, as v6.

**Section 19's gate, 8 seeds** (students meeting the term, of 9; v6 from 25.2):

| term | v7 `off` | v7 `measured` | v6 `off` | v6 `measured` |
|---|---|---|---|---|
| b1r gate | **9** | **9** | 9 | 9 |
| beats the zero-action reference (v7 / v6) | 7 (seed 84 d0, d2: 1.26–1.27 m at 0.18 / 0.24 against 1.28; as on v6) | **9** | 7 | 9 |
| lean ≤ 3° (`line_1m` median, 1.4–1.6 s) | 9 (1.1–2.1°) | 9 (1.0–2.1°) | 9 | 9 |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | every card 0 | every card 0 |
| drift ≤ 15°/m (16 seeds, `measured`) | – | **9** (7.1–12.5°/m, mean 10.1; walk for walk v6's) | – | 9 |
| **all five** | – | **9** | – | 9 |

- **Walking falls of 576** (`off` → `measured`): **v7 7 → 17**, v6 8 → 14. Wander 2 / 4 (v6 5 / 5), cables 5 / 13 (v6
  3 / 9), route 0 / 0, every open-floor card 0 on both. Room passes 203 / 198 of 216 (v6 206 / 197). A difference
  of 3 falls in 576 is not a result (§26's noise floor).
- **Lean, drift, the in-range probe and the open-floor cards are identical** to v6 in every student: these commands
  turn at well under 0.5 rad/s, so the cap does not engage.
- **Kicks** (0.03–0.3 at 0.12 m/s, 32 seeds, `measured`): 42 of 288, the same count and fall seeds per student as
  on v6.

**The three best students on 128 seeds** (seed 84 d1 = the candidate, seed 85 d2, seed 86 d1: section 25's three, and
the best of each seed on v7's 8-seed `measured` grade too, or tied with it). Falls, v6 → v7; passes in brackets:

| subject | chain | line | push | wander (up) | route (pass) | cables (pass) | five cards of 640 | wall: touching episodes survived | fresh 8-seed pass (128-seed rates) |
|---|---|---|---|---|---|---|---|---|---|
| **R7 s84 d1** | measured | 0 → 0 | 0 → 0 | 15 → **13** (113 → 115) | 1 → **0** | 18 → 19 (104 → 105) | **34 → 32** | 95 / 110 → 95 / 108 (86 → 88 %) | 0.94 → 0.96 |
| R7 s84 d1 | off | 0 → 0 | 0 → 0 | 20 → **15** | 3 → **0** | 12 → 15 | 35 → **30** | 93 / 113 → 96 / 111 (82 → 86 %) | 0.88 → 0.94 |
| R7 s85 d2 | measured | 0 → 0 | 0 → 0 | 13 → 12 | 2 → 1 | 25 → 29 | 40 → 42 | 97 / 110 → 97 / 109 (88 → 89 %) | 0.96 → 0.97 |
| R7 s85 d2 | off | 1 → 1 | 1 → 1 | 17 → 21 | 3 → 1 | 16 → 16 | 38 → 40 | 96 / 112 → 89 / 108 (86 → 82 %) | 0.92 → 0.87 |
| R7 s86 d1 | measured | 1 → 1 | 0 → 0 | 15 → 15 | 1 → 0 | 19 → 21 | 36 → 37 | 101 / 116 → 97 / 112 (87 → 87 %) | 0.94 → 0.94 |
| R7 s86 d1 | off | 0 → 0 | 0 → 0 | 15 → 14 | 1 → 0 | 19 → 15 | 35 → 29 | 97 / 112 → 93 / 107 (87 → 87 %) | 0.94 → 0.95 |
| **three students** | measured | 1 → 1 | 0 → 0 | 43 → 40 (saved 26, lost 23) | **4 → 1** (3 / 0) | 62 → 69 (36 / 43) | **110 → 111** | | |
| **three students** | off | 1 → 1 | 1 → 1 | 52 → 50 (29 / 27) | **7 → 1** (7 / 1) | 47 → 46 (26 / 25) | **108 → 99** | | |

**On the 64 test seeds alone** (the first half of the same runs; v6 = section 25.2's 64-seed rows, reproduced):

| subject | chain | line / push / wander / route / cables (v7) | of 320, v6 → v7 | fresh 8-seed pass, v6 → v7 | probe 0.12 / 0.18 / 0.24 (v7 = v6) |
|---|---|---|---|---|---|
| R7 s84 d1 | measured | 0 / 0 / 8 / 0 / 9 | 12 → 17 | 0.99 → 0.93 | 0, 0.92 / 0, 1.24 / 0, 1.23 |
| R7 s84 d1 | off | 0 / 0 / 6 / 0 / 6 | 19 → 12 | 0.85 → 0.97 | 0, 0.99 / 0, 1.24 / 0, 1.25 |
| R7 s85 d2 | measured | 0 / 0 / 6 / 0 / 13 | 20 → 19 | 0.98 → 0.97 | 3, 0.92 / 0, 1.27 / 0, 1.27 |
| R7 s85 d2 | off | 1 / 1 / 11 / 1 / 4 | 18 → 18 | 0.93 → 0.85 | 1, 0.97 / 1, 1.25 / 1, 1.23 |
| R7 s86 d1 | measured | 1 / 0 / 8 / 0 / 10 | 17 → 19 | 0.93 → 0.93 | 0, 1.01 / 0, 1.29 / 0, 1.28 |
| R7 s86 d1 | off | 0 / 0 / 7 / 0 / 7 | 16 → 14 | 0.86 → 0.95 | 0, 1.02 / 0, 1.27 / 0, 1.23 |

- **The route gain holds:** 11 → 2 route falls over three students, two chains and 128 seeds (10 saved, 1 lost;
  sign test p ≈ 0.01). The one v7 route fall that v6 does not have is §26.3's s85 d2 6007 `off`.
- **The wander does not get worse.** The candidate's `measured` 4 → 8 on the test seeds is reversed on the tuning
  seeds (11 → 5): 15 → 13 over 128 seeds, the figure §26.3 gave. Over all six subject-chains, 95 → 90 (55 saved, 50
  lost).
- **The cables are a wash:** 109 → 115 over 768 episodes (62 saved, 68 lost; p ≈ 0.7). The 64-seed cables of
  section 25 (7 / 14 / 7 `measured`) are 9 / 13 / 10 on v7.
- **The line and push cards do not change in a single episode** (0 flips in 1536).
- The candidate's headline "12 of 320" was a good draw of the test seeds: on 128 seeds it is 34 of 640 on v6 and 32
  on v7 under `measured`, 35 and 30 under `off`.

**Verdict: v7 replaces v6.** It removes the turn-in-place falls in `lab_route` (11 → 2), the one change that holds
across students, chains and seed sets, and every other measure is v6's within the noise: the 8-seed gate (9 of 9 on
all five terms), lean, drift, the probe, the open-floor cards, the kicks, the wall survival and the 128-seed wander
and cables. Under `off` it is better on 128 seeds (108 → 99); under `measured` level (110 → 111). The rock and onset
behaviour is unchanged by construction (straight commands; the candidate's rock probe on v7 is in 27.6).

### 27.2 Three more seeds of the R7 recipe (seeds 87 / 88 / 89; graded on v6 and v7)

`robot_v9_walk_r7_labc_s3`, `_s4`, `_s5`: R7's flag line byte for byte (`--walk-ref analytic3`, residual 0.15, pitch
0.05, kicks 0.06–0.6, lab world, 300M) with `--seed` 87 / 88 / 89, three stock distils each. Graded as 25.2 (8 seeds,
both chains, drift, kicks, the 32-seed sample for all three, then the best student's 64-seed samples, wall, rock and
kick probes), on v6 and on v7.

**Controller check, every family:** the referee builds v6 (`wz_max` 0.7) and v7 (0.5) from the copy dirs; the zero
action on each teacher's config equals seed 84's card for card and seed for seed on both chains and both
controllers, and the v6 one equals `za_analytic6_8`.

**Section 19's gate per family** (students meeting the term, of 3; `off` / `measured`; v7 = v6 wherever one number
is given):

| term | seed 87 v6 | seed 87 v7 | seed 88 v6 | seed 88 v7 | seed 89 v6 | seed 89 v7 |
|---|---|---|---|---|---|---|
| b1r gate | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 |
| beats the zero-action reference | 3 / 3 | 3 / 3 | 1 / 3 (d0, d2: 1.25–1.27 m against 1.28) | 1 / 3 | **0** / 3 (travel 1.16–1.28 m at 0.18; probe falls) | **0** / 3 |
| lean ≤ 3° (`line_1m` median) | 3 (1.3–1.5°) / 3 (1.4–1.5°) | = | 3 (1.1°) / 3 (1.0°) | = | 3 (1.2–1.3°) / 3 (1.0°) | = |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | every card 0 | every card 0 | **`off`: line, steps L, push 3 of 3**; `measured` line 1 | = |
| drift ≤ 15°/m (16 seeds, `measured`) | 3 (6.1–8.7) | = | 3 (5.9–7.5) | = | 3 (4.5–5.0) | = |
| all five (`measured`) | **3** | **3** | **3** | **3** | 3 (the 707 term fails under `off`) | 3 (idem) |
| walking falls of 192, `off` → `measured` | 4 → 6 | 4 → 3 | 6 → 6 | 4 → 4 | 13 → 9 | 17 → 4 |
| of which wander / cables (`measured`) | 0 / 6 | 0 / 3 | 3 / 3 | 2 / 2 | 0 / 7 | 1 / 2 |
| kicks 0.03–0.3 at 0.12, of 96 | 12 | 12 | 12 | 12 | 22 | 22 |

- **Seed 87** is the cleanest family of the six on 8 seeds: no wander fall under `measured`, every fall a cable,
  22 of 22 touching episodes survived (v6). 32 seeds `measured`: d0 / d1 / d2 11 / 7 / 6 of 160 on v6, 6 / 5 / 7 on v7.
  Its students walk faster than R7's (in-range 1.07 / 1.35 / 1.35 m against R7's 1.00–1.07 / 1.25–1.31) and straighter
  (6.1–8.7°/m, 3–5 of 16 left). Teacher: eval episode 328 (313–356) at 303M, reward per step 5.40; walking falls 0 / 1.
- **Seed 88** passes everything but beats-v6 under `off` (as R7 seed 84 does: 0.18 / 0.24 m/s travel 0.01–0.03 m short).
  Lean 1.0–1.1°, with seeds 86 and 89 the lowest. 32 seeds `measured`: 14 / 8 / 9 (v6), 8 / 5 / 5 (v7). Teacher 360 (317–368),
  5.42; walking falls 1 / 2.
- **Seed 89 is the weak one.** Under `off` all three students fall on seed 707 on the open floor (line, steps L, push;
  side and forward at 5.5–12 s), and the probe falls once at 0.18 and 0.24 m/s on both chains; its students travel
  less at 0.18 m/s (1.16–1.28 m) and most of the falls are sideways. The pitch-chain |a| is R7's (0.125), but the
  roll / yaw channels are a quarter smaller (0.11 against 0.14–0.15). 32 seeds `measured`: 11 / 12 / 16 (v6), 7 / 7 / 13
  (v7). Teacher 343 (295–360), 5.39; walking falls 6 / 8 (the weakest teacher of the six).
- **The kick probe** is the same on both controllers in every student (4 / 4 / 4, 4 / 4 / 4, 6 / 8 / 8).

**Best students and their margin** (best by the 8-seed `measured` grade, ties by the 32-seed sample: seed 87 d2 (0
falls on both controllers), seed 88 d1 (v6 0; v7 1, tied with d2 on 8 and 32 seeds), seed 89 d0 (v6 2, v7 0, each
tied with d1, d0 by 32 seeds and room passes)). 64 seeds, falls of 64 (passes):

| subject | ctrl | chain | line / push / wander / route / cables | of 320 | wall survived | probe 0.12 / 0.18 / 0.24 (falls, m) | fresh 8-seed pass |
|---|---|---|---|---|---|---|---|
| s87 d2 | v6 | measured | 0 / 0 / 7 / 1 / 13 | 21 | 51 / 58 (88 %) | 0, 1.01 / 1, 1.32 / 0, 1.33 | 0.95 |
| s87 d2 | v6 | off | 0 / 0 / 7 / 1 / 10 | 18 | 53 / 60 (88 %) | 0, 1.01 / 0, 1.32 / 0, 1.32 | 0.95 |
| s87 d2 | v7 | measured | 0 / 0 / 8 / 0 / 12 | 20 | 50 / 58 (86 %) | (= v6) | 0.93 |
| s87 d2 | v7 | off | 0 / 0 / 6 / 0 / 6 | **12** | 53 / 59 (90 %) | (= v6) | 0.97 |
| s88 d1 | v6 | measured | 1 / 1 / 7 / 1 / 16 | 26 | 47 / 54 (87 %) | 0, 0.97 / 1, 1.25 / 1, 1.25 | 0.95 |
| s88 d1 | v6 | off | 0 / 0 / 9 / 2 / 10 | 21 | 46 / 55 (84 %) | 0, 0.99 / 0, 1.27 / 0, 1.26 | 0.91 |
| s88 d1 | v7 | measured | 1 / 1 / 6 / 0 / 11 | 19 | 47 / 53 (89 %) | (= v6) | 0.97 |
| s88 d1 | v7 | off | 0 / 0 / 7 / 0 / 6 | 13 | 48 / 55 (87 %) | (= v6) | 0.95 |
| s89 d0 | v6 | measured | 0 / 0 / 7 / 4 / 19 | 30 | 52 / 58 (90 %) | 3, 0.93 / 1, 1.25 / 0, 1.27 | 0.94 |
| s89 d0 | v6 | off | 2 / 1 / 9 / 6 / 16 | 34 | 48 / 56 (86 %) | 5, 0.90 / 2, 1.23 / 1, 1.23 | 0.88 |
| s89 d0 | v7 | measured | 0 / 0 / 6 / 1 / 13 | 20 | 52 / 58 (90 %) | 3, 0.93 / 1, 1.25 / 0, 1.27 | 0.97 |
| s89 d0 | v7 | off | 2 / 1 / 8 / 2 / 11 | 24 | 49 / 56 (88 %) | 5, 0.90 / 2, 1.23 / 1, 1.23 | 0.93 |

- **Rock probe** (`measured`, onset / all falls of 192 per row; v6 = v7 row for row): s87 d2 plain 1 / 1 (2307 at
  0.18 m/s, a side fall at 4.2 s), ±2 2 / 2, ±3 2 / 2, **±4 3 / 3 of 384**, every fall inside the first 4 s of walking;
  s88 d1 plain 0 / 2, ±4 0 / 1; s89 d0 plain 1 / 4, ±4 1 / 8 (side falls at 0.12 m/s, mostly 1307, 3707 and 5307 at every rock).
  The candidate: plain 0 / 0, ±4 0 / 1.
- **Kicks** (`measured`, of 32): 0.03–0.3 at 0.24 m/s s87 d2 7, s88 d1 3, s89 d0 7 (candidate 3); 0.06–0.6 at 0.12
  28 / 29 / 27 (candidate 28).

### 27.3 The R7 recipe over six seeds (18 students)

**Per term** (students meeting it, of 18; seeds 84–86 from 25.2 and 27.1, seeds 87–89 from 27.2):

| term | v6 `off` | v6 `measured` | v7 `off` | v7 `measured` |
|---|---|---|---|---|
| b1r gate | **18** | **18** | **18** | **18** |
| beats the zero-action reference | 11 (seed 84 d0, d2; seed 88 d0, d2; seed 89 all: travel) | **18** | 11 | **18** |
| lean ≤ 3° | 18 (1.1–2.1°) | 18 (1.0–2.1°) | 18 | 18 |
| seed 707 open-floor falls ≤ 1 of 3 per card | 15 (seed 89 fails line / steps L / push) | 18 | 15 | 18 |
| drift ≤ 15°/m (16 seeds, `measured`) | – | **18** (4.5–12.5°/m, mean 8.1) | – | 18 |
| **all five under `measured`** | – | **18** | – | **18** |

**Falls on 8 seeds, per 9 students** (`off` → `measured`, of 576; R7's three seeds and the three new ones):

| set | v6 | v7 | of which, v7: wander / route / cables / open floor (`measured`) |
|---|---|---|---|
| seeds 84–86 (R7, 9 students) | 8 → 14 | 7 → 17 | 4 / 0 / 13 / 0 |
| seeds 87–89 (9 students) | 23 → 21 | 25 → 11 | 3 / 0 / 7 / 1 |
| **six seeds, per 9** | **15.5 → 17.5** | **16 → 14** | 3.5 / 0 / 10 / 0.5 |
| R12 (25.6, trained on v6) | 20 → 21 | – | |
| R7 on v3 (§20.6) | 22 → 34 | – | |

Seed 89 carries 13 of the new seeds' 23 `off` falls on v6 (9 of them seed 707 on the open floor); without it the new
seeds read 10 → 12 (v6) and 8 → 7 (v7) per six students.

**The 64-seed margin of each seed's best student** (five cards, falls of 320, `measured` / `off`):

| seed (best) | v6 | v7 | fresh 8-seed pass v7 `measured` / `off` |
|---|---|---|---|
| 84 (d1, the candidate) | 12 / 19 | 17 / 12 | 0.93 / 0.97 |
| 85 (d2) | 20 / 18 | 19 / 18 | 0.97 / 0.85 |
| 86 (d1) | 17 / 16 | 19 / 14 | 0.93 / 0.95 |
| 87 (d2) | 21 / 18 | 20 / 12 | 0.93 / 0.97 |
| 88 (d1) | 26 / 21 | 19 / 13 | 0.97 / 0.95 |
| 89 (d0) | 30 / 34 | 20 / 24 | 0.97 / 0.93 |
| **six seeds** | 126 / 126 of 1920 (12–30 / 16–34 each) | **114 / 93 of 1920** (17–20 / 12–24 each) | |

- **The recipe replicates.** Every one of the 18 students passes the b1r gate on both chains and both controllers,
  and all five gate terms under `measured`. On v7 the six best students fall 17–20 of 320 under `measured`, a spread
  no larger than the 64-seed noise (§26: ± about 5 per card). The seed-to-seed difference is in `off` and in seed
  89's open floor, not in the room.
- **v7 narrows the spread:** 126 / 126 → 114 / 93 over the six best students. Most of it is the route (v6 1–6 route
  falls per subject and chain, v7 0–2; seed 89 d0 4 → 1 and 6 → 2) and seed 88 / 89's cables, which are noise per
  subject (27.1).
- **Seed 89 is the recipe's tail:** the first R7-recipe family to fall on the open floor (707 under `off`, probe
  falls, side falls in the rock probe at every rock). One seed in six.

### 27.4 Is a new student a better deploy candidate?

The three closest on v7's 64-seed sample (the candidate 17 / 12, seed 87 d2 20 / 12, seed 88 d1 19 / 13) on 128 seeds
of all five cards (v7; falls of 128, passes in brackets):

| subject | chain | line | push | wander | route | cables | of 640 | saved / lost against the candidate |
|---|---|---|---|---|---|---|---|---|
| **candidate (R7 s84 d1)** | measured | 0 (27) | 0 | 13 | 0 | 19 | **32** | – |
| s87 d2 | measured | 0 (74) | 1 | 12 | 0 | 21 | 34 | 20 / 22 |
| s88 d1 | measured | 1 | 1 | 10 | 0 | 19 | 31 | 21 / 20 |
| **candidate** | off | 0 (42) | 0 | 15 | 0 | 15 | **30** | – |
| s87 d2 | off | 0 (68) | 0 | 11 | 0 | 13 | 24 | 19 / 13 |
| s88 d1 | off | 0 | 0 | 10 | 0 | 16 | 26 | 19 / 15 |

**No new student is a better deploy candidate.** On 128 seeds the three are level under `measured` (32 / 34 / 31 of 640;
saved and lost balance), and the `off` lead of seed 87 d2 (24 against 30) is 19 saved against 13 lost, inside the
noise. Where they differ outside the card counts, the candidate is the safer:
- **Open floor:** 0 falls in 448 line, push and probe episodes per chain (128 + 128 + 3 × 64); s88 d1 falls once on line and push (the same
  draw) and once at 0.18 and 0.24 m/s in the probe; s87 d2 once on push and once in the probe.
- **Rock / onset:** 0 / 1 of 384 at ±4°, no onset fall in 192 plain starts; s87 d2 has 3 / 3 at ±4° and an onset fall
  on the plain floor, all in the first 4 s of walking.
- **Kicks at 0.24 m/s:** 3 of 32 against s87 d2's 7.

Seed 87 d2's advantages are speed (in-range 1.01 / 1.32 / 1.33 m against 0.92 / 1.24 / 1.23; `line_1m` passes 74 of
128 against 27) and heading (6.1 against 9.3°/m; lean 1.5 against 1.7°). It is **the runner-up**: the better choice
if the robot's walks turn out to be too slow or to wander in heading, not on falls.

### 27.5 R13: the R7 line with training kicks 0.06–0.3 (seeds 84 / 85 / 86; graded on v6 and v7)

`robot_v9_walk_r13_labc`, `_s1`, `_s2`: R7's flag line with `--kick-range 0.06,0.3` (R7 0.06–0.6), trained on v3,
300M, three stock distils each; graded on v6 and v7 by copy dirs as R7. **Hypothesis:** with the uncatchable kicks
gone the policy spends less of its capacity bracing, so fewer room falls (cables first), without more falls under the
kick probe. (R6K, §18.5, narrowed R6's kicks to 0.03–0.3 and lost on room falls.)

**Controller check:** every family's zero action on v6 and v7 equals seed 84's card for card on both chains, and the
v6 one equals `za_analytic6_8`; the students' envs are v6 (`wz_max` 0.7) and v7 (0.5) as in 27.1.

**The teachers** train to a much higher return than R7's: eval episode 458 (410–464), 458 (432–474), 452 (401–469) at
303M, reward per step 5.86 / 5.74 / 5.77 (R7's six seeds 328–360, 5.39–5.42). The kicks R7 cannot catch cost it
reward that R13 does not pay; the higher return does not buy fewer falls (below).

**Section 19's gate per family** (students meeting the term, of 3; `off` / `measured`; v7 = v6 where one number is
given; R7 on the same seed from 25.2 and 27.1 in the last columns):

| term | s84 v6 | s84 v7 | s85 v6 | s85 v7 | s86 v6 | s86 v7 | R7 s84–86 v6 / v7 |
|---|---|---|---|---|---|---|---|
| b1r gate | 3 / 3 | 3 / 3 | 3 / 3 | 3 / **2** (d0: wander 3 falls) | **2** (d0: wander 3 falls) / 3 | 3 / 3 | 9 / 9, 9 / 9 |
| beats the zero-action reference | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 | 3 / 3 | 7 / 9, 7 / 9 |
| lean ≤ 3° (`line_1m` median) | 3 (1.5–1.6°) / 3 (1.5–1.7°) | = | 3 (2.1–2.3°) / 3 (2.3–2.5°) | = | 3 (1.1–1.3°) / 3 (1.1°) | = | 9 / 9 (1.0–2.1°) |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | = | `measured` steps L 1 (d1) | = | every card 0 | = | every card 0 |
| drift ≤ 15°/m (16 seeds) | 3 (9.2–14.9) | = | 3 (6.0–11.7; 12–14 of 16 turn left) | = | 3 (8.4–9.6; 12–14 of 16 turn left; d1 falls in 1 of 16) | = | 9 (7.1–12.5) |
| all five (`measured`) | 3 | 3 | 3 | 2 | 3 | 3 | 9, 9 |
| walking falls of 192, `off` → `measured` | 4 → 8 | 3 → 3 | 6 → 9 | 3 → 9 | 7 → 8 | 2 → 4 | per seed 1 → 3, 5 → 5, 2 → 6 (v6); 2 → 7, 3 → 5, 2 → 5 (v7) |
| in-range travel `measured`, m | 1.08 / 1.35 / 1.33 | = | 1.06 / 1.33 / 1.35 | = | 1.00 / 1.28 / 1.29 | = | 0.92–1.01 / 1.24–1.29 / 1.23–1.28 |
| kicks 0.03–0.3 at 0.12 m/s, of 96 | **23** | 23 | **21** | 21 | **24** | 24 | 16 / 14 / 12 |

**Cables on 64 seeds, all students** (`measured`, falls of 192 per family; paired with R7's same-seed students, d0
with d0 and so on):

| family | R13 v6 | R7 v6 | saved / lost | R13 v7 | R7 v7 | saved / lost |
|---|---|---|---|---|---|---|
| seed 84 | 51 (17 / 16 / 18) | 25 (6 / 7 / 12) | 16 / 42 | 35 (10 / 14 / 11) | 38 (12 / 9 / 17) | 31 / 23 |
| seed 85 | 36 (11 / 14 / 11) | 38 (12 / 12 / 14) | 29 / 27 | 36 (11 / 14 / 11) | 40 (15 / 12 / 13) | 24 / 20 |
| seed 86 | 52 (18 / 15 / 19) | 29 (11 / 7 / 11) | 13 / 36 | 43 (12 / 13 / 18) | 22 (5 / 10 / 7) | 12 / 33 |
| **three seeds** | **139** | **92** | **58 / 105** | **114** | **100** | **67 / 76** |

**Best students** (by the 8-seed `measured` grade, ties by the 32-seed sample: seed 84 d2, seed 85 d2 (tied with d0 on v6, d2 by the 32-seed line fall of d0), seed 86 d1 (v7: tied with d2, d1 by 32 seeds, 7 against 10)),
64 seeds, falls of 64 (passes in brackets):

| subject | ctrl | chain | line / push / wander / route / cables | of 320 | wall survived | probe 0.12 / 0.18 / 0.24 (falls, m) | fresh 8-seed pass |
|---|---|---|---|---|---|---|---|
| R13 s84 d2 | v6 | measured | 0 / 0 / 10 / 4 / 18 | 32 | 46 / 56 (82 %) | 3, 0.99 / 1, 1.30 / 0, 1.31 | 0.87 |
| R13 s84 d2 | v6 | off | 0 / 0 / 6 / 4 / 8 | 18 | 51 / 57 (89 %) | 1, 1.01 / 0, 1.32 / 0, 1.32 | 0.96 |
| R13 s84 d2 | v7 | measured | 0 / 0 / 5 / 0 / 11 | 16 | 49 / 54 (91 %) | (= v6) | 0.98 |
| R13 s84 d2 | v7 | off | 0 / 0 / 11 / 0 / 4 | 15 | 43 / 54 (80 %) | (= v6) | 0.86 |
| R13 s85 d2 | v6 | measured | 0 (40) / 0 / 10 / 2 / 11 | 23 | 52 / 62 (84 %) | 0, 1.00 / 0, 1.32 / 0, 1.32 | 0.88 |
| R13 s85 d2 | v6 | off | 0 (45) / 0 / 11 / 4 / 17 | 32 | 51 / 62 (82 %) | 0, 1.07 / 0, 1.33 / 0, 1.34 | 0.85 |
| R13 s85 d2 | v7 | measured | 0 / 0 / 8 / 0 / 11 | 19 | 52 / 60 (87 %) | (= v6) | 0.93 |
| R13 s85 d2 | v7 | off | 0 / 0 / 5 / 0 / 9 | 14 | 53 / 58 (91 %) | (= v6) | 0.98 |
| R13 s86 d1 | v6 | measured | 1 / 1 / 14 / 3 / 15 | 34 | 42 / 56 (75 %) | 4, 0.93 / 0, 1.24 / 2, 1.25 | 0.75 |
| R13 s86 d1 | v6 | off | 1 / 1 / 16 / 4 / 15 | 37 | 43 / 59 (73 %) | 2, 0.98 / 1, 1.22 / 1, 1.23 | 0.67 |
| R13 s86 d1 | v7 | measured | 1 / 1 / 8 / 0 / 13 | 23 | 46 / 54 (85 %) | (= v6) | 0.93 |
| R13 s86 d1 | v7 | off | 1 / 1 / 8 / 0 / 10 | 20 | 50 / 58 (86 %) | (= v6) | 0.93 |
| **R13, three best** | v6 / v7 | measured | | **89 / 58** of 960 | | | |
| **R13, three best** | v6 / v7 | off | | **87 / 49** | | | |
| R7, three best (25.2, 27.1) | v6 / v7 | measured | | 49 / 55 | | | |
| R7, three best | v6 / v7 | off | | 53 / 44 | | | |
| R7 (candidate) s84 d1 | v7 | measured / off | 0 / 0 / 8 / 0 / 9; 0 / 0 / 6 / 0 / 6 | 17 / 12 | 88 % / 86 % (128 seeds) | 0, 0.92 / 0, 1.24 / 0, 1.23 | 0.93 / 0.97 |

- **Rock probe** (`measured`, onset / all falls of 192 per row; v6 = v7): s84 d2 plain 0 / 4, every rock 1 / 1–1 / 3,
  ±4 2 / 3 of 384 (an onset fall at 0.12 m/s at each rock); s85 d2 plain 0 / 0, ±4 0 / 1; s86 d1 plain 1 / 6, every rock 0–1 / 5–6, ±4 1 / 11 of 384 (side falls, 1307 at onset) (R7's three
  best: ±4 0 / 1, 1 / 5, 0 / 0).
- **Kicks, best students** (`measured`, of 32 / single kicks of 64): 0.03–0.3 at 0.24 m/s 7 / 7 / 7 (R7's three
  best 3 / 4 / 4); 0.06–0.6 at 0.12 29 / 28 / 29 (R7 28); one kick of 0.2–0.3 m/s at 0.12 m/s 3 / 3 / 8,
  of 0.3–0.4 6 / 8 / 9 (R7's three best on v7 1 / 4 / 2 and 2 / 8 / 5).
- **On 128 seeds against the candidate** (v7, five cards, falls of 640): s84 d2 42 `measured` / 29 `off` (candidate
  32 / 30; s84 d2 also falls twice on line, once on push, once on the route under `measured`); s85 d2 36 / 33 (wander
  15 / 16, cables 21 / 16; line 1 under `off`). Neither is better.

**The arm against R7 on the same seeds** (nine students each; 8 seeds unless stated):

| measure | R13 v6 | R7 v6 | R13 v7 | R7 v7 |
|---|---|---|---|---|
| b1r gate `off` / `measured` | 8 / 9 | 9 / 9 | 9 / 8 | 9 / 9 |
| all five (`measured`) | 9 | 9 | 8 | 9 |
| walking falls of 576, `off` → `measured` | 17 → 25 | 8 → 14 | 8 → 16 | 7 → 17 |
| cables, 64 seeds, all nine (`measured`, of 576) | **139** (58 saved / 105 lost) | 92 | 114 (67 / 76) | 100 |
| kicks 0.03–0.3 at 0.12 m/s (of 288) | **68** | 42 | 68 | 42 |
| best three, five cards on 64 seeds (`measured` / `off`, of 960) | 89 / 87 | 49 / 53 | 58 / 49 | 55 / 44 |
| in-range travel `measured` (m) | 1.00–1.08 / 1.28–1.35 / 1.29–1.35 | 0.92–1.01 / 1.24–1.29 / 1.23–1.28 | = | = |

**Verdict: R13's hypothesis is not supported, on either half.**
- **No fewer room falls:** the cables get worse on v6 (139 against 92 of 576 on 64 seeds; 58 saved, 105 lost) and
  are level-to-worse on v7 (114 against 100). The 8-seed walking falls, all but one in the room, agree on v6 (17 → 25 against 8 → 14).
- **More falls under the kick probe:** 68 against 42 of 288 at 0.12 m/s, 7 / 7 / 7 against 3 / 4 / 4 of 32 at
  0.24 m/s for the best students, and one 0.2–0.3 m/s kick fells 3 / 3 / 8 of 64 against 1 / 4 / 2. Training without
  the 0.3–0.6 m/s kicks leaves the policy less able to take the catchable ones too.
- **What it gains is speed** (in-range travel 0.05–0.1 m more; `line_1m` passes 23–40 of 64 against 13–25) and a
  higher training return. As with R6K (§18.5), narrowing the training kicks buys travel and costs falls.
- On v7 the gap shrinks (best three 58 / 49 against 55 / 44), but no R13 student beats the candidate on 128 seeds,
  and seed 86's best has open-floor, probe and rock falls the candidate does not.

R7's kick range (0.06–0.6) stays.

### 27.6 What to deploy

**Deploy `robot_v9_walk_r7_labc_s128r24d1` (R7 seed 84, distil d1) on controller v7** (`walk_ref` `analytic7`: v6 with
the turn rate capped at 0.5 rad/s). The policy is section 25's candidate; the controller is the one change of this
section that holds on 128 seeds (27.1). Six R7 seeds and three R13 seeds produced no student that beats it on 128
seeds (27.4, 27.5). Of the six finalists it is the only one with no open-floor fall in 128 seeds and no onset fall in the rock probe.

**Its scorecard on v7** (both chains; v6's where marked):

| measure | `measured` | `off` |
|---|---|---|
| 8-seed referee grade: line / steps L / R / turn / push | 0 / 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 / 0 |
| wander (up) / route (pass) / cables (pass) | 1 (7) / 0 (8) / 1 (7) | 1 (7) / 0 (8) / 1 (6) |
| walking falls of 64, room passes of 24 | 2, 22 | 2, 21 |
| b1r gate / beats the zero-action reference | PASS / yes | PASS / yes |
| in-range probe 0.12 / 0.18 / 0.24 m/s (8 seeds) | 1.00 / 1.25 / 1.25 m, 0 falls | 1.04 / 1.29 / 1.29 m, 0 falls |
| lean, `line_1m` median (1.4–1.6 s) | 1.7° | 1.6° |
| lean 507 / 607 / 707 (onset) | 3.9 / 2.5 / 5.3° | 3.9 / 2.5 / 5.4° |
| seed 707 open-floor falls | 0 | 0 |
| drift, 16 straight walks (= v6) | 9.3°/m mean (median 8.3), 5 of 16 left, 0 falls | – |
| 64 seeds: line / push / wander / route / cables | 0 / 0 / 8 / 0 / 9 = **17 of 320** | 0 / 0 / 6 / 0 / 6 = **12** |
| 64-seed probe 0.12 / 0.18 / 0.24 (falls, m) | 0, 0.92 / 0, 1.24 / 0, 1.23 | 0, 0.99 / 0, 1.24 / 0, 1.25 |
| 128 seeds: line / push / wander / route / cables | 0 / 0 / 13 / 0 / 19 = **32 of 640** | 0 / 0 / 15 / 0 / 15 = **30** |
| wall, 128 seeds: touching episodes survived | 95 / 108 (88 %) | 96 / 111 (86 %) |
| fresh 8-seed pass (128-seed rates) | 0.96 | 0.94 |
| rock probe (onset / all falls of 192; = v6) | plain 0 / 0; ±2 0 / 1; ±3 0 / 0; ±4 **0 / 1** of 384 | – |
| kicks 0.03–0.3 at 0.12 / at 0.24 m/s (of 32) | 5 / 3 | – |
| kicks 0.06–0.6 at 0.12 (of 32) | 28 | – |
| one kick 0.2–0.3 / 0.3–0.4 m/s at 0.12 (of 64) | 1 / 2 | – |

The rock probe's three falls in 1536 starts are all late, at 0.12 m/s, none in the first 4 s. **The runner-up** is
R7 seed 87 d2 on v7 (27.4): level on falls, faster (1.01 / 1.32 / 1.33 m in range) and straighter (6.1°/m), with
3 / 3 rock falls at ±4° and 7 of 32 kicks at 0.24 m/s.

**What simulation cannot improve further without hardware measurements:**
- **The cables are the largest fall source left** (19 of the candidate's 32 falls in 640 `measured` episodes; no
  recipe, seed or controller here moves them beyond the noise: 27.1, 27.3, 27.5). Their height, diameter, stiffness
  and friction in the lab model are guesses. The lab's real cable runs need measuring (height above the floor and
  how they move when stepped on) before training on them can mean anything.
- **Servo calibration error.** The rock probe and the stand calibration (`cal_*`) assume zero-offset errors up to
  ±4° per pitch joint. The real robot's offsets after its calibration routine, and how they drift with temperature,
  set whether that range is right; the onset falls of other students (27.2, 27.5) all come from that corner.
- **Encoder noise and the servo chain.** `measured` is fitted from step responses and probably double-counts the
  joint's own rise; the fast servo's dead time depends on step size (Still open). Encoder quantization, noise and
  the joint's response at stride amplitude need a bench log from the real servos.
- **The range sensor.** Wall survival (86–88 %) and the wander falls (13–15 of 128) depend on the simulated sensor's
  range, beam width, noise and latency, and on when the reaction fires. The real sensor's characteristics on the
  lab's walls and furniture need measuring.
- **Kicks above 0.3 m/s** are beyond what the robot can catch at 0.15 m/s top speed (28 of 32 for every student,
  both arms): a limit of the plant, not of training.
- **The noise floor.** At 64 seeds a difference of fewer than about 5 falls per card is not a result, and at 128
  seeds the finalists are level. Ranking them further in simulation would cost compute without changing the choice.
  Real-robot runs are the next measurement.

## 28. Forward range sensor (controller v8, R14, R15) (2026-12-25; job files only)

Section 26.4 found, in an analysis hook outside the envs, that a forward range reading feeding the existing wall
reaction halves the students' wander falls. This section puts that sensor into both envs, adds controller v8 that
uses it, measures v8 under R7's students without retraining, and prepares two training arms: R14 (trained on v8 with
the sensor) and R15 (R14 plus the range as an observation). Branch `sim/walk-v9-range`, off `fw/walk-ref-v7`
(f15a92c8). Firmware is not changed (28.11 says what it would need).

> **Assumptions for the owner.** The robot has no range sensor. The sensor type, where it sits on the torso, its tilt
> and its noise are **assumptions** chosen here, not measurements. The model is a VL53-class time-of-flight sensor
> (the rover in the same lab carries a VL53L8CX). The mount is section 26.4's analysis geometry: 0.10 m in front of
> the torso origin, on the centre line, 0.07 m above the hip-yaw axis (chest height, below the shoulders), tilted
> 15° down. If a sensor is fitted, its real mount, tilt, field of view and its readings on the lab's walls and
> furniture should replace these numbers before the results below are trusted.

**In brief.**
- The sensor (one ray, 2 m, 50 Hz, noise, 1 mm, one tick late, per-episode tilt and bias) is in both envs, default
  off and bit-identical when off; an analytic ray over the static lab world agrees with `mj_ray` to 4 × 10⁻¹⁶ m and
  between the envs to 1.2 × 10⁻⁶ m (R36). v8 = v7 + "reading < 0.35 m while stepping forward" as a second trigger of
  the wall reaction, armed from the start; 0 false triggers in 2021 upright open-floor episodes.
- R7's students on v8 without retraining: **wander falls 13 → 4, 12 → 6, 10 → 2** of 128 (`measured`), the zero
  action 18 → 3; exploration unchanged; route unchanged; **cable falls up 5–8 per student** (backing off a wall onto a
  cable), so the room as a whole breaks even under `measured` and gains under `off`. Insensitive to noise ×2,
  10 % dropout, ±5° tilt, ±25 mm bias.
- Job files: R14 (R7's line on v8 with the sensor) and R15 (R14 + the range as an observation, obs 165 → 168),
  three seeds and three distils each.

### 28.1 The sensor model (`sim/range_sensor.py`)

One module, used by both envs (numpy in `walker_env`, jax.numpy in `env_mjx`), configured by `--range-sensor`
(defaults) and `--range-sensor-set K=V[,K=V]` (overrides; the env keyword `range_sensor` takes `True`, a dict or the
same string). Default off.

| parameter | default | meaning |
|---|---|---|
| `mount_x`, `mount_y`, `mount_z` | 0.10, 0, 0.07 m | the ray's origin in the torso (root body) frame |
| `tilt_deg` | 15° | pitched down from the torso's forward axis |
| `fan_deg` | 0 | 0: one ray; > 0: three rays at yaw +fan, 0, −fan (left, centre, right) |
| `max_range` | 2.0 m | no return within it reads 2.0 |
| `noise_mm`, `noise_frac` | 5 mm, 0.01 | Gaussian sigma = 5 mm + 1 % of the distance |
| `quant_mm` | 1 mm | resolution |
| `dropout` | 0 | probability per ray per reading of no return (reads `max_range`, which the controller treats as clear) |
| `tilt_dr_deg`, `bias_dr_mm` | 2°, 10 mm | per episode under the env's domain randomisation: tilt error U(±2°), range bias U(±10 mm) |
| `tilt_off_deg`, `bias_mm` | 0 | fixed offsets, for the sensitivity runs |

- **Timing.** One reading per control tick (50 Hz, the VL53L1X's fastest short-distance rate). It is measured at the
  tick's start pose and delivered one tick later: the controller and the observation at tick t use the reading
  taken at tick t − 1.
- **Random streams.** The sensor never draws from the env's own random state: `walker_env` keeps its own numpy
  generator, reseeded from the reset seed and a salt; `env_mjx` folds a salt into the keys it already carries
  (`fold_in(state.rng, SALT)` per tick, `fold_in(r_ep, SALT)` per episode). So turning the sensor on changes no other
  draw, and with a controller that ignores it (v1–v7) the env walks bit for bit as without it (28.5).
- **State.** The envs carry one flat vector: the delivered readings (1 or 3), the episode's tilt error and bias.
  `env_mjx.State` gains a field `rs` (None when off: an empty pytree node, so the training state's leaves are the
  parent's).

### 28.2 The ray: what it sees, how it is cast, parity (R36)

- **What MJX offers.** The installed versions (mujoco, mujoco-mjx, mujoco-warp 3.15.0; warp-lang 1.18.0; jax 0.11.2)
  have `mjx.ray` (`mujoco/mjx/_src/ray.py`, written for the jax implementation: it reads every geom's current pose
  from `Data`, skips invisible geoms by their rgba, and would need the robot's bodies excluded per call);
  `mujoco_warp` has Warp ray kernels but no jax-callable ray inside the env step. The trainer runs
  `--mjx-impl warp` on the GPU and the tests run the jax implementation on CPU, so the requirement was one ray that
  behaves the same under both inside the jitted step. MJX's own ray was not tried under Warp and is not used.
- **What is used instead.** The lab world is static, so `range_sensor.world_table` gathers its geoms once from the
  compiled model: every `world_*` geom on the world body (38 boxes: walls, furniture, clutter, the door; 5 capsules:
  the cables) and the floor plane's height. The cast is closed-form ray-vs-box (slab test in each box's frame),
  ray-vs-capsule (cylinder plus end spheres) and ray-vs-plane, one function under numpy and jax.numpy, vectorised
  over geoms and rays. Only static geoms are in the table, so the robot's own bodies can never be hit.
- **The floor.** From the stand (torso origin 0.391 m, the mount at 0.461 m) the level torso's ray meets the floor at
  1.78 m (2.05 m at 13°, 1.58 m at 17°, 1.35 m at 20°, 1.09 m at 25° of total downward pitch). The floor can never
  read closer than the mount height, 0.46 m, at any pitch short of a fall, so a threshold below 0.46 m cannot be
  tripped by the floor on the open floor (28.7 measures it).
- **The robot's arms.** The arms are held forward at chest height. `mj_ray` over the robot's own geoms only
  (`flg_static` 0) along the default ray finds nothing within 2 m at the stand, and nothing in 600 ticks of a
  zero-action walk (seed 107), for the single ray and the ±10° fan. They are also excluded by construction.
- **Parity R36** (`parity_test.py --range-sensor`, new; tolerances in brackets): **PASS**.
  - a. Against `mj_ray` (the robot parked far below the room, world geoms and floor only): 400 random torso poses
    over the room × (one ray + the 10° fan), 1365 returns within 2 m (797 world geoms, 392 floor): worst
    |d| **4.4 × 10⁻¹⁶ m** [10⁻⁶ m]. `mj_ray` treats the floor plane as finite (its drawn ±3 m), the physics and the
    analytic plane as infinite, so floor hits are compared inside ±3 m. 39 random origins that fell inside a geom were
    redrawn; no world geom is transparent.
  - b. Recorded poses (700 ticks of a CPU walk on v8 in the lab): the MJX env's float32 cast vs the CPU env's float64
    one: worst **1.2 × 10⁻⁶ m** [10⁻³ m, the quantum], 694 of 700 ticks with a return, nearest 0.287 m.
  - c. The two envs synced step for step (noise 0, 700 ticks, a turn command at tick 350): readings and the
    `--obs-range` term identical (|d| 0) [one quantum], v8's reaction state 2.2 × 10⁻¹⁶ [10⁻⁵], one reaction fire,
    0 ticks where the envs disagree on the trigger [0].
  - d. The draws: per-episode tilt and bias uniform over their bounds in both envs (std / uniform's 0.997–1.022;
    CPU 512 seeds, MJX 4096 keys), noise std at 1.70 m 21.2 / 21.3 mm against the model's 22.0 [8 %], dropout 0.3
    gives 0.281 / 0.288 no-return readings [4 standard errors].

### 28.3 Controller v8 (`analytic8`, `sim/walk_ref_v6ar_v8.npz`)

**v8 = v7 + a range trigger for v3's wall reaction** (`range_trigger8` in `sim/walk_ref_analytic.py`; `V8_PARAMS`).

- **Trigger.** The nearest delivered reading below `rg_x` = **0.35 m** fires the reaction under the same conditions
  as the arm detector: the gait stepping (engagement > 0.5) and the command's vx above `rx_vmin`. It sets the same
  timer, so the robot does the same back-off and turn as after a shoulder deflection.
  - `rg_idle` 1: only while no reaction runs. A reading still below 0.35 m during the back-off does not restart it
    (with `rg_idle` 0 it does: 8 fires per episode instead of 2.8 and no fewer falls, 28.4).
  - **Arming `rg_arm` = 0 s.** The arms' 4 s arming exists because the shoulder baselines settle after the start
    (section 18). A range reading has no baseline to settle, and the floor cannot read below 0.46 m (28.2), so the
    range trigger is armed from the first tick. Section 26.4 kept the 4 s; on the tuning seeds 4 s gives 13 falls of
    256 against 7 for 0 s (28.4), and the open floor shows no false trigger without it (28.7).
- **Turn direction with one sensor** (`rg_side`): **0 = the operator's turn command's sign, left when straight**
  (section 26.4's rule). The alternatives are implemented and measured: 1 = the last reaction's side (away from the
  last arm touch), 2 = alternate, 3 = the fan's longer side ray (towards open space; needs `fan_deg` > 0). None beats
  0 beyond the noise (28.4), so the simplest stays. An arm trigger on the same tick sets the side from the arms.
- **Single ray, not the fan.** The ±10° fan (minimum of three rays) gives 12 falls of 512 against 13 for the single
  ray on the tuning seeds, with the turn toward the open side 15 (28.4). No measurable benefit, three times the cast,
  and a firmware input of three floats instead of one, so the single ray is the default. `fan_deg` stays as an option.
- **State and inputs.** No new state: v8 carries v7's 29 floats. One new input, `rng` (n_rays floats: the readings
  delivered this tick), passed by both envs only to a v8 K (`wref_step(..., rng=)`). Without a return (every reading
  at 2 m), or with `rng` None, v8 is v7 bit for bit (tested on 256 random states, both feedback settings).
- **v1–v7 are untouched.** Their npz files re-record byte-identical, their K has no `v8` key, and they ignore `rng`.
- **Needs the sensor.** Both envs, the trainer and preflight refuse `analytic8` without `--range-sensor`. The
  referee's `--walk-ref-replay analytic8` and `walk_v9_onset` add the sensor at its defaults when the run's config
  has none (`eval_precision.with_range_sensor`).
- **Parity R30v8** (`parity_test.py --walk-ref8`): section 22's a–e blocks on v8, with half of block a's states given
  readings below `rg_x` and a third of them with the timer idle, so the trigger is exercised in numpy against jax.
  Block c syncs the sensor state too (`sync()` copies `cpu._rs_s` into `state.rs`).

### 28.4 Tuning (tuning seeds 6407–12707 only)

`lab_wander`, 64 tuning seeds, both chains, the trigger threshold and rules varied in the recorded npz (a copy dir
per variant: the run's config with `walk_ref` set to the variant's npz and the sensor at its defaults). Subjects: the
candidate (R7 s84 d1), the two runner-ups named for this section (R7 s87 d2 = `_s3_s128r24d2`, R7 s88 d1 =
`_s4_s128r24d1`) and the zero action, all on their own configs, not retrained. Falls `off` / `measured`:

| variant | d1 | s3d2 | s4d1 | zero action | sum of 512 | fires / episode | time in reaction | path m | area cells |
|---|---|---|---|---|---|---|---|---|---|
| v7 (no range trigger) | 9 / 5 | 5 / 4 | 3 / 4 | 8 / 9 | 47 (n 512) | 1.90 | 0.157 | 3.68 | 9.8 |
| X 0.25 m | 3 / 3 | – | – | 3 / 1 | 10 (n 256) | 2.39 | 0.181 | 3.83 | 9.8 |
| X 0.30 m | 3 / 3 | – | – | 1 / 1 | 8 (n 256) | 2.43 | 0.201 | 3.84 | 9.7 |
| **X 0.35 m (v8)** | 4 / 2 | 3 / 2 | 0 / 1 | 1 / 0 | 13 (n 512) | 2.83 | 0.244 | 3.78 | 9.5 |
| X 0.45 m | 5 / 1 | – | – | 1 / 1 | 8 (n 256) | 3.02 | 0.295 | 3.79 | 9.2 |
| 0.35, side: last reaction | 4 / 1 | 3 / 3 | 0 / 1 | 1 / 0 | 13 (n 512) | 2.49 | 0.221 | 3.79 | 9.8 |
| 0.35, side: alternate | 3 / 1 | – | – | 1 / 0 | 5 (n 256) | 2.76 | 0.242 | 3.81 | 9.4 |
| 0.35, re-trigger during a reaction (`rg_idle` 0) | 2 / 2 | – | – | 0 / 2 | 6 (n 256) | 8.05 | 0.240 | 3.85 | 9.3 |
| 0.35, armed at 4 s | 5 / 3 | – | – | 3 / 2 | 13 (n 256) | 2.41 | 0.200 | 3.76 | 9.4 |
| 0.35, ±10° fan (min of 3) | 2 / 1 | 2 / 4 | 0 / 2 | 0 / 1 | 12 (n 512) | 2.86 | 0.264 | 3.77 | 9.5 |
| 0.35, fan, turn to the open side | 3 / 1 | 2 / 5 | 1 / 2 | 1 / 0 | 15 (n 512) | 2.29 | 0.222 | 3.80 | 9.8 |

- **Every v8 setting cuts the wander falls by about two thirds** against v7 (47 → 12–15 of 512 over four subjects;
  31 → 5–13 of 256 over two). The differences between settings are 1–8 falls of 256–512: inside the noise.
- **Threshold.** 0.25, 0.30, 0.35, 0.45 m tie on falls. The time spent in a reaction grows with X (18 % → 30 %), and
  at 0.45 m the area covered starts to drop. **0.35 m** (section 26.4's value, the middle of the plateau) is kept.
- **Arming 4 s** (section 26.4's rule) gives 13 falls of 256 against 7 for no arming: kept at 0.
- **`rg_idle` 0** (re-trigger while the reaction runs) fires three times as often for the same falls: kept at 1.
- **Turn side:** command sign (0), last side (1), alternate (2) and the fan's open side (3) tie: 0 is kept.
- **Fan:** the ±10° fan ties with the single ray (12 against 13 of 512); with the open-side turn, 15. **Single ray.**
- **The cable route** (28.6 found v8 costs cable falls), tuning seeds, falls `off` / `measured`, candidate and zero
  action: v7 9 / 10 and 14 / 16 (49 of 256); X 0.25: 8 / 10, 14 / 16 (48); X 0.30: 8 / 8, 15 / 17 (48); X 0.35:
  10 / 11, 17 / 17 (55); X 0.45: 11 / 6, 18 / 18 (53). No threshold removes the cable cost beyond the noise; the
  smaller ones are no worse than v7 here. 0.30 m ties 0.35 m on wander (8 against 7 of 256) with less time in a
  reaction and 7 fewer cable falls of 256, still inside the noise: a reasonable alternative if the cable cost holds
  up in training (28.10).
- The committed `sim/walk_ref_v6ar_v8.npz` is the 0.35 m / 0 s / idle / command-sign setting (byte-identical to the
  tuning copy, `cmp`).

### 28.5 Off is identical, and so is on-with-a-controller-that-ignores-it

Hashes in the pattern of sections 19/22/24, run in this worktree and in an export of the parent f15a92c8 (same venv,
same build), and in this worktree with the sensor on (`RS=1`: `range_sensor` = the defaults; the controller is v7 in
the referee config and v3 on the R7 training line, neither reads it):

| check | parent f15a92c8 | this branch, off | this branch, sensor on |
|---|---|---|---|
| CPU referee env, R7 d1 config on v7, DR on, random actions ×0.5, 3 seeds × 250 steps, no world / lab world × `off` / `measured` (12 hashes over obs, reward, qpos, qvel) | 6f38565e2774 … 409d266b4c52 | **identical** (all 12) | **identical** (all 12) |
| MJX training env, R7 line (jax impl, lab world), 2 keys × 40 steps | 7b81e003f70c 96c282eb081d | **identical** | **identical** |
| `train_mjx.main()`, R7 line, `--steps 0` (initial params, 3 trees) | 117003636379 a111c37368a9 ee7131cf673d | **identical** | **identical** |
| `train_mjx.main()`, R7 line, `--steps 64` (one PPO update, 8 envs) | 2986cbafa2fd edae284bb754 7b0ad101d465 | **identical** | **identical** |
| reference ticks v1–v7 (numpy, 256 random states × 100 ticks each) | a08536187cb2 … a84a5f9382c0 | **identical** (all 7) | – |
| npz files v1–v7 re-recorded | – | byte-identical (git sees no change) | – |

- `config.json`'s `train` block gains the three new argparse keys (`range_sensor` false, `range_sensor_set` null,
  `obs_range` false) when off; the env keys are added only when on. The distil path ignores `train`.
- The parent's ten-lane CPU hash rows are listed in full in `/tmp/v9r/offhash/` (not kept).

### 28.6 Zero action and R7's students on v8, not retrained

Seeds 100 i + 7 (the referee's 8 seeds are i = 0–7). "128 seeds" is section 27's convention: i = 0–63 (seeds 7–6307,
called the test half here) plus i = 64–127 (6407–12707). **The second half is also the tuning half of 28.4**, so the
128-seed v8 numbers include the seeds X was chosen on; the test half is given separately where it matters. Each
subject runs on its own config with `walk_ref` swapped to `analytic8` and the sensor at its defaults (copy dirs
`cf8_*`, `z8_*`), against the same with `analytic7` (`cf7_*`, `z7_*`; these reproduce section 27's v7 numbers).

**8-seed gate table, the zero action on v8** (passes / 8, falls in brackets; the 8-seed grade, which equals the same
seeds of the 64-episode logs on all 64 episode pairs checked):

| run on its 8 referee seeds, chain | stand passes | open-floor falls: line / steps L / steps R / turn / push | wander upright | route passes | cables passes (falls) | room passes of 24 |
|---|---|---|---|---|---|---|
| **zero action on v8, `off`** | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 4/8 (2) | 20 |
| **zero action on v8, `measured`** | 8/8 | 0 / 1 / 0 / 0 / 1 | 8/8 | 7/8 (1 fall) | 4/8 (3) | 19 |
| zero action on v7, `off` | (same as v8) | (same) | 7/8 | 8/8 | 4/8 (2) | 19 |
| zero action on v7, `measured` | (same) | (same) | 8/8 | 7/8 (1 fall) | 6/8 (2) | 21 |
| candidate on v8, `off` | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 6/8 (1) | 22 |
| candidate on v8, `measured` | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 6/8 (1) | 22 |
| candidate on v7, `off` / `measured` | (same) | (same) | 7/8 / 7/8 | 8/8 / 8/8 | 6/8 (1) / 7/8 (1) | 21 / 22 |
| R7 s3 d2 on v8, `measured` | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 4/8 (2) | 20 |
| R7 s4 d1 on v8, `measured` | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 4/8 (2) | 20 |

(v7's room cells are the same seeds taken from the 64-episode logs; the open floor has no range fire, so v7 = v8
there.)

- The zero action on v8 passes the b1r gate on both chains (stand 8/8; line, steps and push ≤ 1 fall; wander 8/8
  upright; route 8/8 and 7/8). Its room passes are 20 / 19 of 24 against v7's 19 / 21 on the same seeds.
- The three students on v8 pass the b1r gate (`measured`; the candidate also `off`): room 20–22 of 24, no open-floor
  fall in 8 seeds.
- **The in-range probe and `line_1m` are unchanged:** the probe is on the open floor, where nothing comes within
  0.35 m, so v8 is v7 there tick for tick (`walk_speed_probe` on 64 seeds, `measured`: the candidate 0.918 / 1.238 / 1.231 m at 0.12 / 0.18 / 0.24 m/s, no falls; the zero action 0.931 / 1.217 / 1.217 m with 2 / 1 / 1 falls of 64; v7 and v8 equal to every printed digit). `line_1m` on 128 seeds: the candidate 0 falls, the zero action
  4 (`measured`), every one without a range fire, so the same as v7's (v8 differs from v7 only after a fire).

**128 seeds, `lab_wander` / `lab_route` / `lab_cables` falls** (sum of 384; fires per wander episode, the share of
wander time in a reaction, wander path length and the number of 0.25 m cells visited):

| subject | controller | chain | wander | route | cables | sum (of 384) | fires / wander ep | time in reaction | path m | area cells |
|---|---|---|---|---|---|---|---|---|---|---|
| candidate R7 d1 | v7 | measured | 13 | 0 | 19 | 32 | 1.80 | 0.155 | 3.37 | 9.4 |
| candidate R7 d1 | v7 | off | 15 | 0 | 15 | 30 | 1.86 | 0.164 | 3.45 | 9.6 |
| candidate R7 d1 | v8 | measured | 4 | 0 | 26 | 30 | 2.51 | 0.252 | 3.41 | 9.3 |
| candidate R7 d1 | v8 | off | 6 | 0 | 17 | 23 | 2.27 | 0.233 | 3.55 | 9.6 |
| R7 s3 d2 | v7 | measured | 12 | 0 | 21 | 33 | 1.79 | 0.158 | 3.57 | 10.1 |
| R7 s3 d2 | v7 | off | 11 | 0 | 13 | 24 | 1.87 | 0.168 | 3.79 | 10.5 |
| R7 s3 d2 | v8 | measured | 6 | 0 | 26 | 32 | 2.70 | 0.258 | 3.67 | 10.1 |
| R7 s3 d2 | v8 | off | 5 | 0 | 17 | 22 | 2.83 | 0.260 | 3.85 | 10.1 |
| R7 s4 d1 | v7 | measured | 10 | 0 | 19 | 29 | 1.66 | 0.147 | 3.49 | 9.4 |
| R7 s4 d1 | v7 | off | 10 | 0 | 16 | 26 | 2.00 | 0.151 | 3.70 | 9.8 |
| R7 s4 d1 | v8 | measured | 2 | 0 | 27 | 29 | 2.40 | 0.243 | 3.60 | 9.3 |
| R7 s4 d1 | v8 | off | 1 | 0 | 21 | 22 | 2.69 | 0.249 | 3.78 | 9.6 |
| zero action | v7 | measured | 18 | 6 | 31 | 55 | 1.87 | 0.139 | 3.90 | 9.6 |
| zero action | v7 | off | 21 | 2 | 27 | 50 | 1.84 | 0.137 | 3.84 | 9.5 |
| zero action | v8 | measured | 3 | 6 | 35 | 44 | 2.45 | 0.242 | 4.13 | 9.9 |
| zero action | v8 | off | 6 | 2 | 31 | 39 | 2.29 | 0.214 | 4.10 | 9.6 |

Seed by seed (v7 → v8, the same seeds; sign test on the seeds that changed):

| subject | chain | scenario | falls v7 → v8 | saved | lost | sign-test p |
|---|---|---|---|---|---|---|
| candidate | measured | lab_wander | 13 → 4 | 10 | 1 | 0.012 |
| candidate | measured | lab_cables | 19 → 26 | 2 | 9 | 0.065 |
| s3d2 | measured | lab_wander | 12 → 6 | 7 | 1 | 0.070 |
| s3d2 | measured | lab_cables | 21 → 26 | 1 | 6 | 0.125 |
| s4d1 | measured | lab_wander | 10 → 2 | 9 | 1 | 0.021 |
| s4d1 | measured | lab_cables | 19 → 27 | 0 | 8 | 0.008 |
| zero | measured | lab_wander | 18 → 3 | 16 | 1 | 0.000 |
| zero | measured | lab_cables | 31 → 35 | 1 | 5 | 0.219 |
| candidate | off | lab_wander | 15 → 6 | 10 | 1 | 0.012 |
| candidate | off | lab_cables | 15 → 17 | 1 | 3 | 0.625 |
| s3d2 | off | lab_wander | 11 → 5 | 7 | 1 | 0.070 |
| s3d2 | off | lab_cables | 13 → 17 | 2 | 6 | 0.289 |
| s4d1 | off | lab_wander | 10 → 1 | 9 | 0 | 0.004 |
| s4d1 | off | lab_cables | 16 → 21 | 2 | 7 | 0.180 |
| zero | off | lab_wander | 21 → 6 | 18 | 3 | 0.001 |
| zero | off | lab_cables | 27 → 31 | 1 | 5 | 0.219 |

- **Wander falls drop by half to five sixths for every subject** on both chains: `measured` the candidate 13 → 4
  (test half alone 8 → 2), s3 d2 12 → 6, s4 d1 10 → 2, the zero action 18 → 3; seeds saved against lost 10 / 1,
  7 / 1, 9 / 1, 16 / 1. Section 26.4's analysis predicted 47 → 20 for three students on 64
  seeds; the in-env sensor does at least as well.
- **It still explores.** Path length and area covered are unchanged (candidate 3.37 → 3.41 m, 9.4 → 9.3 cells; zero
  action 3.90 → 4.13 m, 9.6 → 9.9): the robot does not hover at a wall. The cost is time: the share of wander time
  spent in a reaction goes from 16 % to 25 % (fires per episode 1.8 → 2.5).
- **Route is unchanged** (0 / 0 for the students, 6 / 6 for the zero action).
- **Cables get worse.** `measured`: candidate 19 → 26, s3 d2 21 → 26, s4 d1 19 → 27, zero action 31 → 35; the
  three students together 59 → 79, 3 seeds saved against 23 lost (sign test p < 10⁻⁴). `off`: 15 → 17, 13 → 17,
  16 → 21, 27 → 31 (students 44 → 55). The cables (3.5 mm radius) are below the ray and never trigger it; the walls
  and furniture along the cable route do (reaction fires in cables, candidate `measured`: 63 → 128 over 128
  episodes, 106 of them range fires). **The extra falls are all during a reaction**: over the three students
  (`measured`), falls with a reaction running at the end 7 of 59 on v7 → 29 of 79 on v8; falls without one 52 → 50.
  Backing away from a wall onto a cable is what falls. The cost is smaller on the tuning half (candidate 10 → 11) than
  on the test half (9 → 15), and 28.4 found no threshold that removes it.
- **Net over the room** (sum of 384) the students gain `off` (30 → 23, 24 → 22, 26 → 22) and break even `measured`
  (32 → 30, 33 → 32, 29 → 29): the wander gain is paid back on the cables. The zero action gains on both (55 → 44,
  50 → 39).

### 28.7 False triggers on the open floor

A range fire is a reaction fire on a tick where the delivered reading is below 0.35 m. Open-floor scenarios
(`line_1m`, `walk_steps_L`, `walk_steps_R`, `turn_180`), 128 seeds each, v8 with the sensor's default DR (tilt ±2°,
bias ±10 mm), and the tilt DR widened to ±5° (`z8t5`):

| subject, chain | `line_1m` | `walk_steps_L` | `walk_steps_R` | `turn_180` | range fires in upright episodes |
|---|---|---|---|---|---|
| zero action, `measured` | 4 falls, 0 fires, 0.96 m | 4, 0, 0.94 m | 0, 0, 0.99 m | 1, 0, 1.10 m | **0 of 503** |
| zero action, `off` | 4, 0, 1.01 m | 2, **1** (in a fall), 0.89 m | 2, 0, 0.98 m | 1, 0, 1.06 m | **0 of 503** |
| zero action, `measured`, tilt DR ±5° | 4, 0, 0.90 m | 4, 0, 0.87 m | 0, 0, 0.94 m | 1, 0, 0.99 m | **0 of 503** |
| candidate R7 d1, `measured` | 0, 0, 0.93 m | 0, 0, 1.03 m | 0, 0, 1.06 m | 0, 0, 1.10 m | **0 of 512** |

(128 episodes per cell: falls, reaction fires of any source, the nearest reading in an upright episode.)

- **0 range fires in every episode that stays upright**: 2021 of 2048 open-floor episodes (the zero action 512 under
  `measured`, 512 under `off`, 512 with the ±5° tilt DR; the candidate's 512 under `measured`). The 27 falls are
  v7's: no range fire precedes any of them, and v8 equals v7 tick for tick until a range fire. The nearest reading in
  an upright open-floor episode is 0.87 m (the floor at the robot's deepest forward pitch); the floor cannot read
  below the mount height, 0.46 m.
- One range fire on the open floor in all of it: the zero action, `off`, `walk_steps_L` seed 7807, 0.08 s before the
  episode ends in a fall (reading 0.342 m, torso already yawing at 1.4 rad/s). The torso was already pitching into
  the floor; the episode is the same as v7's up to that tick, so the fall is v7's.
- So **the arming time is 0**: the floor cannot fake a trigger, and arming at 4 s costs wander falls (28.4).

### 28.8 Sensitivity to the sensor model

The candidate on v8, 128 seeds of `lab_wander` under `measured`, one sensor parameter changed at a time (copy dirs
`cf8{n2,d10,t5,bp25,bm25}_*`; the ±5° tilt DR also ran on the open floor, 28.7):

| sensor | wander falls `measured` (of 128) | fires / episode | time in reaction | path m | area cells |
|---|---|---|---|---|---|
| v7 (no sensor) | 13 | 1.80 | 0.155 | 3.37 | 9.4 |
| **v8, defaults** (tilt ±2°, bias ±10 mm) | 4 | 2.51 | 0.252 | 3.41 | 9.3 |
| noise ×2 (10 mm + 2 %) | 3 | 2.53 | 0.253 | 3.42 | 9.4 |
| dropout 10 % | 4 | 2.46 | 0.250 | 3.42 | 9.4 |
| tilt error U(±5°) per episode | 5 | 2.53 | 0.263 | 3.41 | 9.3 |
| bias +25 mm (reads long), on top of the ±10 mm DR | 5 | 2.20 | 0.215 | 3.45 | 9.6 |
| bias −25 mm (reads short), on top of the DR | 2 | 2.65 | 0.266 | 3.41 | 9.3 |

- **Nothing in this range of sensor faults matters beyond the noise** (2–5 falls against 4; v7 13). Doubling the
  noise, dropping 10 % of readings, a tilt error up to ±5° and a 25 mm bias either way all keep the wander gain.
- A sensor that reads short (−25 mm) fires a little earlier and more often (2.65 fires per episode); one that reads
  long fires less (2.20). Neither changes exploration.
- Not measured here: a real VL53's behaviour on dark, glossy or angled surfaces (missed or long returns), its cone
  catching the floor or a table edge, and cross-talk from a cover glass. A fitted sensor's readings in the lab should
  be compared with this model before the numbers are trusted (the assumptions note at the top of this section).

### 28.9 `--obs-range`: the policy observes the range

- **Option.** `--obs-range` (env keyword `obs_range`, needs the sensor; default off). Each observation frame gains one
  term after the command: the nearest delivered reading in metres (2.0 when clear), the same value the controller
  uses on the next tick. With R7's 3-frame history the observation grows **165 → 168**.
- **Existing policies keep working:** without the option the frame is unchanged (28.5), and the referee builds the
  env from each run's own config.json, so a run trained without it never sees the term.
- **The mirror loss** (`--w-mirror-loss`, on in R7's line) treats the term as invariant under left/right reflection
  (`mirror.obs_perm_signs(..., extra=1)`: it maps onto itself with sign +1).
- **The distil path** (`distill_student.env_kwargs`) passes every config.json key except its exclusion list, so the
  student env gets `range_sensor` and `obs_range` from the teacher's config and observes the same 168 terms; its
  obs-size check against the teacher holds (tested; preflight's distil-env construction on a teacher config uses the
  same function). No change to the distil script was needed.

### 28.10 R14 and R15: job files, hypotheses, gates

**Job files** `build/jobs/12251400{01..12}` (R14) and `build/jobs/12251500{01..12}` (R15), `BRANCH=sim/walk-v9-range`,
in R13's format (not committed: `build/` is ignored). Each arm: three teachers (seeds 84 / 85 / 86, R7's seeds, so
each student pairs with R7's on the same seed) and three stock distils per teacher (`_s128r24`, `d1` = `--seed 1`,
`d2` = `--seed 2`).

- **R14** `robot_v9_walk_r14_labc`, `_s1`, `_s2`: R7's flag line (kick range 0.06,0.6, `--walk-ref-residual-pitch
  0.05`, everything else byte-identical) with `--walk-ref analytic8 --range-sensor` in place of `--walk-ref
  analytic3`. The policy does not observe the range (obs 165).
- **R15** `robot_v9_walk_r15_labc`, `_s1`, `_s2`: R14 + `--obs-range` (obs 168).

**Hypotheses.**
- R14: a policy trained with v8's range-triggered back-offs and turns in its training distribution (v3's arm trigger
  produced far fewer, 28.6) does at least as well as R7's students with v8 swapped in, and better in the room,
  because its residual learns to walk through the reaction instead of meeting it only at grading. Risk: the extra
  reactions on the cable route (28.6) are also in training and might teach the residual to cope, or might cost cable
  falls as in the swap.
- R15 vs R14 (same seeds): seeing the range lets the policy slow or steer before the reaction fires. Risk: a 2 m
  reading that is clear almost all the time is a feature the policy may ignore or overfit to the training world.

**Gate** (students, CPU referee, graded on v8 under `--servo-chain off` and `measured`; pass = `measured`):
- section 19's R7 gate on v8: the b1r gate on both chains, beats the zero-action reference on v8, lean ≤ 3°, seed
  707 open floor ≤ 1 of 3 per card, drift ≤ 15°/m;
- **and** the best student's 128-seed `lab_wander` falls under `measured` ≤ half of the same seed's best R7 student
  graded on v7 (section 27.1): seed 84 ≤ 6 (R7 s84 d1: 13), seed 85 ≤ 6 (R7 s85 d2: 12), seed 86 ≤ 7 (R7 s86 d1: 15);
- **and** the wander gain is not paid back on the cables (28.6's risk): the best student's 128-seed room sum
  (wander + route + cables falls, `measured`) below that R7 student's on v7 (seed 84 d1: 32 of 384; seeds 85 / 86
  graded the same way when R14 lands), and `line_1m` and the in-range probe no worse than v7 beyond the noise floor
  (fewer than 5 falls per 64-seed card is not a result).
- Read, not gated: R15 against R14 on the same seed (wander, cables, time in a reaction, path and area); the R7
  students on v8 (28.6) as the "no retraining" alternative.
- If R14 fails only on the cables: the next step is a gentler range reaction (turn without the back-off, or a shorter
  back-off, for range fires only) or X 0.30 m (28.4), tested on the R7 students first as here.

**Pre-flight** (the worktree's `infra/night/preflight.sh.py` on a temp queue holding the 24 files, run through a
wrapper that skips its `git fetch` into `~/code/robot-mjx`, which this work may not write; notifications off):
- the 6 teachers **PASS**: the env builds with the sensor (`obs=50` R14, `obs=51` R15 in preflight's reduced
  constructor: the range term is there);
- the 18 distils fail only on `infra/night_distill.sh is not on origin/sim/walk-v9-range`: the branch is not pushed
  (expected).

**CPU trainer smoke** (each arm's first teacher line run through `train_mjx.main()` on CPU, jax impl, 8 envs):
- `--steps 0` and `--steps 64` (one PPO update): config.json holds `walk_ref analytic8` and the sensor's defaults;
  R14 `obs_range` off, R15 on; parameters finite.
- A stepped rollout of the saved policy in the env built from that config.json (2 envs × 60 steps): R14 obs 165
  (frame 55 × 3), R15 **obs 168** (frame 56 × 3); all values finite; the readings move (R14: 0.54 / 0.75 / 2.00 m
  min / median / max) and no reaction fires in 60 steps from the stand.

**Throughput** (the MJX step on CPU, jax impl, a vmapped batch of 64, jitted, 20 timed steps after a warm-up, 2 cores
under a machine load of about 20; Warp has no CPU path, so the GPU cost is not measured here):

| line | obs | env-steps/s | ms per batched step |
|---|---|---|---|
| R7 (v3, no sensor) | 165 | 42 | 1534 |
| R7 + `--range-sensor` (v3 ignores it) | 165 | 42 | 1534 |
| R14 (v8 + sensor) | 165 | 39 | 1643 (+7 %) |
| R15 (R14 + `--obs-range`) | 168 | 42 | 1535 (±0 %) |
| R14 with the ±10° fan (3 rays) | 165 | 34 | 1900 (+24 %) |

The single ray costs 0–7 % of the step on CPU (R15 does the same cast as R14 and timed as fast as R7, so the spread
is the load's); the cast is 43 geoms × 1 ray of closed-form arithmetic against a physics step of contacts and
constraint solves. The fan costs about a quarter, one more reason for the single ray.

### 28.11 What the firmware would need (`firmware/components/walkref`; not changed here)

The C port follows v8 with one input and no new state:

- **Input:** one float per tick, the latest range reading in metres (the sensor driver's 50 Hz value; "no target" or
  an invalid status passed as 2.0, the clear value). With the fan it would be three floats; the single ray is the
  default.
- **Trigger:** in the wall-reaction tick, after the arm detector: `trig_r = (range < rg_x) && stepping && (cmd_vx >
  rx_vmin) && (t_on >= rg_arm) && (timer <= 0)`; side = sign of the command's wz (left when 0) unless the arm
  detector fired on the same tick; `trig |= trig_r`; the timer, back-off and turn are the existing code.
- **Constants:** `rg_x` 0.35, `rg_arm` 0, `rg_idle` 1, `rg_side` 0, from `sim/walk_ref_v6ar_v8.npz`'s params (the
  generator tools would emit them as for v7).
- **Latency:** the simulated reading is one control tick old when used; a driver that delivers the reading in the
  same tick it was measured is slightly better than the model, a slower one (a 33 ms timing budget) slightly worse
  (28.8 bounds what noise and dropout cost).

### 28.12 Tests and checks

- `tests/test_range_sensor.py` (new): the model (parse, the cast against closed-form answers for boxes, a yawed box,
  capsules, the floor, inside-a-box, behind, beyond range; the mount geometry; numpy vs jax; the reading's bias,
  quantum, clip, dropout and miss; the per-episode draws; one tick of latency), the lab world's table and the floor
  distance, the arms off the ray, off by default, sensor-on-with-v7 = off in both envs, `--obs-range`'s obs size and
  mirror map, the trainer → config.json → distil path, the referee's config keys, preflight, and parity R36 in a
  subprocess.
- `tests/test_walk_ref_v8.py` (new): v8's names, keys and committed npz, v8 = v7 without a return, the trigger
  conditions, the side rules, numpy vs jax, v1–v7 unchanged, the envs' need for the sensor and their delivery of the
  reading, the referee and the onset probe, and parity R30v8 in a subprocess.

**Results** (CPU, `JAX_PLATFORMS=cpu`, 2026-12-25):
- The two new files: 27 tests pass (the subprocess tests run R36 and R30v8 in full).
- The 80 env-importing test files (`-n 4 -p no:cacheprovider`, the new files included): **879 passed, 1 skipped**.
- `parity_test.py --range-sensor` (R36): **PASS**; `--walk-ref8` (R30v8): **PASS**; R36 and R30v8 are in the full run's block list.
- `make -C firmware/host test` (after `make vectors`): **ALL GREEN** (policy profile v6ar). Firmware is unchanged.
- Measurement scripts (not kept): `/tmp/v9r/` (section 27's `/tmp/r14g/` grader pointed at this worktree, with `SEED_ADD`, the range column and open-floor logging; `mkcf.py`, `tunetab2.py`, `cftab.py`, `paired.py`, `fallrx.py`, `ftrig.py`, `senstab.py`, `thru.py`).

## 29. Range reaction without the cable cost (controller v9, R16) (2026-12-25; job files only)

Section 28's v8 answers a forward range reading under 0.35 m with the arm touch's reaction (back off 0.05 m/s for
1 s, turn in place 0.5 rad/s for 1.5 s). On R7's students, not retrained, it takes most wander falls, but the cable
falls rise (three students 59 → 79 of 384 under `measured`; 3 seeds saved, 23 lost), all during a reaction. This
section finds why (29.1), tunes a range reaction of its own on the tuning seeds (29.2–29.3), and measures the winner,
controller **v9** (`analytic9`), on both seed halves against v7 and v8 (29.4–29.7). R16 is R14's arm on v9 (29.8).
Branch `sim/walk-v9-range2`, off `sim/walk-v9-range` (05b021f2). Firmware is not changed. Section 28's assumptions
about the sensor (type, mount, tilt, noise: none of it is on the robot) hold here unchanged.

**In brief.**
- **Census:** v8's range trigger fires while the robot straddles a cable: two of the four `lab_cables` crossings
  walk at a wall (k1 at 45°: the wall 0.63 m past the cable, the finish line 0.33 m short of it) or past furniture
  standing at the cable (k5 at 90°), and at 0.35 m the trigger fires with the torso a median 0.10 m past the cable
  line. Any manoeuvre then puts a foot on the cable: of the 23 lost episodes, 10 tip in the back-off, 6 in the turn,
  4 in the resume, 3 with no reaction; 19 tip forward. Removing the back-off does not help.
- **The lever is the trigger distance.** At 0.25 m the torso is 0.26 m past the cable at the first fire and the range
  fires in `lab_cables` halve. **v9 = v8 with the range trigger at 0.25 m and a 0.3 s back-off for a range fire**
  (an arm touch keeps v8's reaction).
- **128 seeds, R7's three students not retrained:**
  - The room falls (wander + route + cables, of 384) for v7 → v8 → v9:
    - `measured`: candidate 32 → 30 → **25**, s3 d2 33 → 32 → **26**, s4 d1 29 → 29 → **23**.
    - `off`: candidate 30 → 23 → **21**, s3 d2 24 → 22 → **22**, s4 d1 26 → 22 → **18**.
  - v9 keeps v8's wander gain (students 35 → 13 under `measured`) and brings the cables back near v7's level
    (59 → 79 → 61).
  - **The adoption gate passes, 3 of 3 students** (lower than v7 on both chains). Against v7 the three students
    together save 54 room episodes and lose 15 (sign test p < 10⁻⁵).
  - A small cable cost against v7 remains on the held-out half (1 saved, 8 lost).
- Other checks:
  - The 8-seed gate passes on v9 (room 23 / 22 of 24).
  - Open floor: 0 false triggers in 1024 episodes. `line_1m` and the in-range probe equal v7's to every digit.
  - Exploration is kept.
  - v1–v8 are bit-identical (npz files and hashes).
- R16 (R14's line on `analytic9`, seeds 84–86, three distils each) is written and pre-flighted. A CPU smoke of it
  passes.

### 29.1 Census: the 23 lost cable episodes

The census hook of section 26 (`census.py`: pose, the reaction's level and timer, the swing, toe and heel heights,
every robot–world contact; the range reading the controller uses) reran `lab_cables` on 128 seeds under `measured` for
the three students on v7 and on v8 (copy dirs `cf7_*`, `cf8_*`; every fall reproduces section 28's RX logs). The tip
is the last time the torso's tilt (max of |pitch|, |roll|) rises through 0.25 rad for good. Lost = v7 upright, v8
fell: **23** (candidate 9, s3 d2 6, s4 d1 8; 3 saved).

- **Where.** The four crossings (seed 100 i + 7 takes crossing i mod 4) are k1 at 90° and 45° and k5 at 90° and 45°.
  Two have something within reach of the ray: **k1 at 45°** walks toward the wall `we8` (0.42 m from the cable,
  0.625 m along the walk line; the crossing's finish line, 0.30 m past the cable, is 0.33 m short of the wall) and
  **k5 at 90°** passes the furniture `f10`, whose nearest corner is 0.01 m from the cable line. The lost episodes:
  k1 at 45° 16, k5 at 90° 7; none on the other two.
- **What the ray sees.** At the 351 v8 range fires in `lab_cables` (three students, 128 seeds): the wall `we8` 82 %,
  the furniture `f10` 17 %, `f3` 1 %, the floor 1 % (a torso already pitching into a fall). The cable itself (3.5 mm
  radius) never: it is below the ray. So the trigger is right about what is there; the scenario steers the robot at
  a wall 0.42 m behind a cable, and past furniture standing at the cable.
- **How often it fires.** 37 / 43 / 42 of 128 episodes have a range fire (29–34 %, i.e. most of the two crossings
  above), 0.83–0.96 range fires per episode.
- **When.** v8's first range fire comes with the torso a median **0.10 m past the cable line** (quartiles
  0.04–0.12 m, the candidate's tuning seeds): one foot is still behind the cable or on it. The k1 crossing's finish
  line is closer to the wall than the trigger allows, so the robot can never finish it on v8: the referee's steering
  keeps walking it back at the wall, and it reacts again (2.9 range fires per episode that has one).
- **Phase at the tip** (the reaction's timer: reverse = back-off, turn = turn in place, resume = ramping out, none):
  **reverse 10, turn 6, resume 4, none 3**. One second before the tip: none 7, reverse 7, turn 7, resume 2. So the
  falls are spread over the back-off and the turn, not the back-off alone; 3 of 23 come with no reaction running.
- **Which foot.** The last foot on the cable before the tip: left 11, right 12. No side.
- **Posture.** 19 of 23 tip forward (pitch +15…+21°) with the torso 0.05–0.20 m past the cable line: a foot behind
  the cable steps on it while the robot stops or turns over it. 4 tip backward (−19…−20°) with the torso 0.03–0.05 m
  back over the line: backed onto it.
- **v7's cable falls are different.** All 59 of v7's (three students) come after the crossing is complete, standing
  (the referee's command 0), 54 of them with no reaction running. v8's extra falls come before the finish, with a
  forward command, in or just after a reaction.

**Mechanism.** It is not the back-off as such. The range trigger fires while the robot straddles the cable (the
obstacle is 0.4–0.6 m beyond it), and anything other than walking on — backing off, turning in place, stopping —
puts the next steps on the cable. The fix is where the trigger fires, not which reaction follows.

### 29.2 Controller v9 (`analytic9`, `sim/walk_ref_v6ar_v9.npz`)

v9 is v8 with a reaction of its own for a range fire, chosen by one new state float (the running reaction's source:
0 an arm touch or none, 1 the range; the state is 30 floats, v8's 29 + 1). An arm touch is v8's (and v3's) reaction
unchanged and overrides a running range reaction. The knobs (`V9_PARAMS`, all used in the tuning below):

| key | committed | v8 equivalent | what |
|---|---|---|---|
| `rg_x` (in `V9_PARAMS_SET`) | **0.25 m** | 0.35 m | the range trigger |
| `rg_back` | **0.3 s** | 1.0 s (`rx_back`) | a range reaction's back-off |
| `rg_ret` | 0.05 m/s | 0.05 (`rx_ret`) | its back-off speed |
| `rg_turn` | 1.5 s | 1.5 (`rx_turn`) | its turn in place (the cap when `rg_clear` is on) |
| `rg_clear`, `rg_tmin` | 0 (off), 0.3 s | – | candidate (a): end the turn once the reading is above `rg_clear`, after `rg_tmin` |
| `rg_lift` | 0.5 | 0.5 (`rx_lift`) | the swing-lift cut in a range back-off |
| `rg_tlift` | 0 (off) | – | candidate (d): a higher swing in a range turn, × (1 + `rg_tlift` h) |
| `rg_slow`, `rg_steer` | 0 (off) | – | candidate (b): forward command scaled down from `rg_slow` to `rg_x`, plus a turn |

With the range reaction's knobs set to the arm's and `rg_x` 0.35 m, v9 is v8 bit for bit (targets and v8's 29
floats on 4096 random states, either source, feedback off and on; the test does it on 512). Without a return (every
reading at 2 m, or no readings) v9 is v8 bit for bit whatever its knobs, and the source float stays 0. The trigger's
conditions (stepping, a forward command, no reaction running, the command's turn sign) are v8's.

### 29.3 Tuning (tuning seeds 6407–12707 only)

Every variant is a recorded npz in a copy dir per subject (the run's config with `walk_ref` set to the variant's
file). Falls `off` / `measured`, 64 tuning seeds per card. "students" = the six student cards summed (of 384); "all"
adds the zero action's two (of 512); "rx" = falls with a reaction running in the last 1.5 s (students). v7 and v8 rows
are section 28's runs.

| variant | `lab_wander` d1 / s3d2 / s4d1 / zero | students | all | `lab_cables` d1 / s3d2 / s4d1 / zero | students | all | rx (cables) | cables range fires / ep | wander time in reaction | path m | area |
|---|---|---|---|---|---|---|---|---|---|---|---|
| v7 | 9/5, 5/4, 3/4, 8/9 | 30 | 47 | 9/10, 7/9, 10/8, 14/16 | 53 | 83 | 11 | 0 | 0.157 | 3.68 | 9.8 |
| v8 (0.35 m, back-off 1 s) | 4/2, 3/2, 0/1, 1/0 | 12 | 13 | 10/11, 7/8, 12/11, 17/17 | 59 | 93 | 19 | 0.86 | 0.244 | 3.78 | 9.5 |
| (a) turn only, no back-off | 4/6, 3/6, 2/2, 1/2 | 23 | 26 | 9/12, 8/9, 12/9, 16/17 | 59 | 92 | 20 | 0.92 | 0.219 | 3.74 | 9.8 |
| (a) turn until clear (> 0.5 m, cap 3 s) | 5/4, 3/4, 1/2, 0/2 | 19 | 21 | 9/10, 9/10, 11/9, 17/17 | 58 | 92 | 20 | 0.77 | 0.206 | 3.76 | 9.8 |
| (b) slow from 0.6 m + steer 0.3 rad/s | – | – | – | 10/6, 10/9, 14/9, 17/16 | 58 | 91 | 10 | 1.06 | – | – | – |
| (c) back-off 0.3 s | 5/5, 3/2, 1/1, 2/2 | 17 | 21 | 9/9, 9/10, 12/9, 18/15 | 58 | 91 | 19 | 0.95 | 0.211 | 3.78 | 9.9 |
| (d) back-off 1 s without the brace (`rg_lift` 0) | 5/3 †, 3/4, 4/2, 0/0 | 21 | 21 | 10/12, 10/9, 11/11, 17/17 | 63 | 97 | 23 | 0.83 | 0.256 | 3.74 | 9.4 |
| (a) at 0.30 m | 3/3, 3/4, 1/1, 0/3 | 15 | 18 | 9/9, 8/8, 10/9, 15/18 | 53 | 86 | 14 | 0.67 | 0.200 | 3.78 | 9.9 |
| (a) at 0.25 m | 3/3, 2/2, 0/2, 6/1 | 12 | 19 | 8/9, 8/8, 10/9, 16/17 | 52 | 85 | 12 | 0.39 | 0.191 | 3.78 | 10.0 |
| v8's reaction at 0.25 m (back-off 1 s; section 28.4's X 0.25) | 3/3, 3/4, 1/1, 3/1 | 15 | 19 | 8/10, 8/8, 11/8, 14/16 | 53 | 83 | 12 | 0.43 | 0.188 | 3.81 | 9.9 |
| **(c) at 0.25 m: back-off 0.3 s (v9)** | 4/3, 2/2, 0/1, 2/1 | **12** | **15** | 8/9, 8/8, 11/8, 15/16 | **52** | **83** | 11 | 0.40 | 0.188 | 3.80 | 10.0 |

† 52 of 64 episodes (stopped once the variant was out of the running).

- **How the reaction ends does not matter; where it starts does.** At 0.35 m, removing the back-off (a), turning
  until clear (a), a shorter back-off (c) or a full-lift back-off (d) leave the cable falls at v8's level (58–63
  against 59) and the reaction-time falls with them (19–23 against 19): the census's mechanism. Turn-only also gives
  back about half of the wander gain (23 against 12), probably because the turn then starts with the arms nearer the
  wall.
- **(b) steering before the trigger** halves the reaction-time cable falls (10) but not the cable falls (58): the
  robot slows over the cable instead. Not pursued (and it slows every wall approach).
- **(d)** a higher swing in the turn was not tried beyond the brace-free back-off: section 26's cable falls are late
  swing landings on the cable, and the census here puts the foot behind the cable when the robot stops, which a
  higher swing would only help if the robot kept walking.
- **The trigger distance is the lever.** At 0.30 m and 0.25 m the first fire comes with the torso a median 0.19 /
  0.26 m past the cable (v8 0.10 m), the range fires in `lab_cables` halve (0.86 → 0.39 per episode) and the cable
  falls return to v7's level (52–53 against 53) while the wander falls stay at v8's (12–15 against 12). Section 28.4
  saw the same for X 0.25 on the candidate and the zero action alone and read it as noise; with the three students
  and the census it is the effect.
- **v9 = 0.25 m with a 0.3 s back-off**: the lowest students' sum (64, tied with turn-only at 0.25 m, 77 % of v7's
  83, 90 % of v8's 71) and the lowest with the zero action (98 against 104 / 102 for the two other 0.25 m settings,
  inside the noise). The short back-off keeps the arms clear of the wall at the turn's start (turn-only at 0.35 m
  shows what is lost without it) while reversing a third as far. The differences among the three 0.25 m settings are
  0–6 falls of 768 (students) and of 1024 (all four): v9's pick among them is a judgment, not a measurement.
- The committed `sim/walk_ref_v6ar_v9.npz` is byte-identical to the tuning copy (`cmp`), so the tuning half's
  wander and cables below are those runs.

### 29.4 v1–v8 are unchanged

- `record` for v1–v8 re-writes every committed npz byte-identically (`git status` clean afterwards); `record --v8`
  `cmp`-equal to `sim/walk_ref_v6ar_v8.npz`.
- Hashes in section 28.5's pattern, in this worktree and in an export of the parent 05b021f2 (same venv, same
  build): the reference ticks of analytic … analytic7 `a08536187cb2 9e7aa687226b 15c09313c867 60e438e07032
  0cb44c25dbdc c55029a06222 a84a5f9382c0` (section 28's values) and analytic8 `6a43cea2a49f` in both trees; the CPU
  referee env (off, no world) `6f38565e2774 d6d13d52f323 8f018471189a` with v7's and with v8's config, and all four
  world / chain cells equal between the trees; MJX (R7 line, world on, 40 steps) `7b81e003f70c 96c282eb081d`; the
  trainer's params at 0 steps `117003636379 a111c37368a9 ee7131cf673d` and at 64 steps `2986cbafa2fd edae284bb754
  7b0ad101d465`. All equal to section 28's.
- The named `analytic9` (copy dir with `walk_ref: analytic9`) and the tuning copy (the npz path) give identical RX
  logs on all 64 tuning-seed `lab_cables` episodes of the candidate under `measured`.
- Parity: `parity_test.py --walk-ref9` (**R30v9**: the reference in both envs, the stand calibration, liveness;
  random states with the source float at 0 / 1 and readings from 0.5 to 2.5 × `rg_x`): **PASS**; `--walk-ref8`
  (R30v8) still **PASS**. R30v9 is in the full run's block list.

### 29.5 Zero action and R7's students on v7 / v8 / v9, not retrained (128 seeds)

Copy dirs `cf9_*` / `z9_r7_labc` = section 28's `cf8_*` / `z8_r7_labc` with `walk_ref: analytic9` (the sensor at
its defaults). Test seeds 7–6307 (held out from the tuning) and tuning seeds 6407–12707; v9's tuning-half wander and
cables are the tuning runs of the committed setting (identical, 29.4). Falls of 128 per card; room = wander + route
+ cables of 384; fires per wander episode (range-sourced in brackets), the share of wander time in a reaction, path
length and area covered (0.25 m cells) per wander episode:

| subject | ctl | chain | wander | route | cables | room | room held-out / tuning | wander fires / ep (range) | time in reaction (wander) | path m | area cells |
|---|---|---|---|---|---|---|---|---|---|---|---|
| subject | ctl | chain | wander | route | cables | room | room held-out / tuning | wander fires / ep (range) | time in reaction (wander) | path m | area cells |
| candidate R7 d1 | v7 | measured | 13 | 0 | 19 | **32** | 17 / 15 | 1.80 (0.00) | 0.155 | 3.37 | 9.4 |
| candidate R7 d1 | v7 | off | 15 | 0 | 15 | **30** | 12 / 18 | 1.86 (0.00) | 0.164 | 3.45 | 9.6 |
| candidate R7 d1 | v8 | measured | 4 | 0 | 26 | **30** | 17 / 13 | 2.51 (2.26) | 0.252 | 3.41 | 9.3 |
| candidate R7 d1 | v8 | off | 6 | 0 | 17 | **23** | 9 / 14 | 2.27 (1.91) | 0.233 | 3.55 | 9.6 |
| candidate R7 d1 | v9 | measured | 6 | 0 | 19 | **25** | 13 / 12 | 2.35 (1.57) | 0.179 | 3.46 | 9.7 |
| candidate R7 d1 | v9 | off | 7 | 0 | 14 | **21** | 9 / 12 | 2.45 (1.45) | 0.184 | 3.53 | 9.8 |
| R7 s3 d2 | v7 | measured | 12 | 0 | 21 | **33** | 20 / 13 | 1.79 (0.00) | 0.158 | 3.57 | 10.1 |
| R7 s3 d2 | v7 | off | 11 | 0 | 13 | **24** | 12 / 12 | 1.87 (0.00) | 0.168 | 3.79 | 10.5 |
| R7 s3 d2 | v8 | measured | 6 | 0 | 26 | **32** | 22 / 10 | 2.70 (2.16) | 0.258 | 3.67 | 10.1 |
| R7 s3 d2 | v8 | off | 5 | 0 | 17 | **22** | 12 / 10 | 2.83 (2.08) | 0.260 | 3.85 | 10.1 |
| R7 s3 d2 | v9 | measured | 5 | 0 | 21 | **26** | 16 / 10 | 2.98 (1.73) | 0.199 | 3.70 | 10.4 |
| R7 s3 d2 | v9 | off | 4 | 0 | 18 | **22** | 12 / 10 | 3.05 (1.49) | 0.202 | 3.90 | 10.7 |
| R7 s4 d1 | v7 | measured | 10 | 0 | 19 | **29** | 17 / 12 | 1.66 (0.00) | 0.147 | 3.49 | 9.4 |
| R7 s4 d1 | v7 | off | 10 | 0 | 16 | **26** | 13 / 13 | 2.00 (0.00) | 0.151 | 3.70 | 9.8 |
| R7 s4 d1 | v8 | measured | 2 | 0 | 27 | **29** | 17 / 12 | 2.40 (2.08) | 0.243 | 3.60 | 9.3 |
| R7 s4 d1 | v8 | off | 1 | 0 | 21 | **22** | 10 / 12 | 2.69 (1.96) | 0.249 | 3.78 | 9.6 |
| R7 s4 d1 | v9 | measured | 2 | 0 | 21 | **23** | 14 / 9 | 2.44 (1.49) | 0.187 | 3.63 | 9.7 |
| R7 s4 d1 | v9 | off | 2 | 0 | 16 | **18** | 7 / 11 | 2.48 (1.60) | 0.186 | 3.81 | 10.1 |
| zero action | v7 | measured | 18 | 6 | 31 | **55** | 27 / 28 | 1.87 (0.00) | 0.139 | 3.90 | 9.6 |
| zero action | v7 | off | 21 | 2 | 27 | **50** | 27 / 23 | 1.84 (0.00) | 0.137 | 3.84 | 9.5 |
| zero action | v8 | measured | 3 | 6 | 35 | **44** | 24 / 20 | 2.45 (1.77) | 0.242 | 4.13 | 9.9 |
| zero action | v8 | off | 6 | 2 | 31 | **39** | 20 / 19 | 2.29 (1.63) | 0.214 | 4.10 | 9.6 |
| zero action | v9 | measured | 4 | 6 | 30 | **40** | 20 / 20 | 2.60 (1.41) | 0.186 | 4.11 | 9.9 |
| zero action | v9 | off | 7 | 2 | 28 | **37** | 19 / 18 | 2.26 (1.50) | 0.175 | 4.04 | 9.7 |

**Seed by seed against v7 and v8** (episodes = scenario × seed; saved = the other controller fell and v9 did not;
two-sided sign test on saved / lost):

| subject | chain | v9 vs | room falls | saved / lost | sign p | wander s/l | route s/l | cables s/l | held-out s/l | tuning s/l |
|---|---|---|---|---|---|---|---|---|---|---|
| subject | chain | v9 vs | room falls | saved / lost | sign p | wander s/l | route s/l | cables s/l | held-out s/l | tuning s/l |
| candidate R7 d1 | measured | v7 | 32 -> 25 (n 384) | 9 / 2 | 0.065 | 7 / 0 | 0 / 0 | 2 / 2 | 5 / 1 | 4 / 1 |
| candidate R7 d1 | measured | v8 | 30 -> 25 (n 384) | 9 / 4 | 0.267 | 1 / 3 | 0 / 0 | 8 / 1 | 6 / 2 | 3 / 2 |
| candidate R7 d1 | off | v7 | 30 -> 21 (n 384) | 11 / 2 | 0.022 | 10 / 2 | 0 / 0 | 1 / 0 | 4 / 1 | 7 / 1 |
| candidate R7 d1 | off | v8 | 23 -> 21 (n 384) | 4 / 2 | 0.688 | 1 / 2 | 0 / 0 | 3 / 0 | 1 / 1 | 3 / 1 |
| R7 s3 d2 | measured | v7 | 33 -> 26 (n 384) | 8 / 1 | 0.039 | 7 / 0 | 0 / 0 | 1 / 1 | 5 / 1 | 3 / 0 |
| R7 s3 d2 | measured | v8 | 32 -> 26 (n 384) | 6 / 0 | 0.031 | 1 / 0 | 0 / 0 | 5 / 0 | 6 / 0 | 0 / 0 |
| R7 s3 d2 | off | v7 | 24 -> 22 (n 384) | 7 / 5 | 0.774 | 7 / 0 | 0 / 0 | 0 / 5 | 4 / 4 | 3 / 1 |
| R7 s3 d2 | off | v8 | 22 -> 22 (n 384) | 4 / 4 | 1.000 | 1 / 0 | 0 / 0 | 3 / 4 | 3 / 3 | 1 / 1 |
| R7 s4 d1 | measured | v7 | 29 -> 23 (n 384) | 9 / 3 | 0.146 | 9 / 1 | 0 / 0 | 0 / 2 | 6 / 3 | 3 / 0 |
| R7 s4 d1 | measured | v8 | 29 -> 23 (n 384) | 8 / 2 | 0.109 | 1 / 1 | 0 / 0 | 7 / 1 | 5 / 2 | 3 / 0 |
| R7 s4 d1 | off | v7 | 26 -> 18 (n 384) | 10 / 2 | 0.039 | 9 / 1 | 0 / 0 | 1 / 1 | 7 / 1 | 3 / 1 |
| R7 s4 d1 | off | v8 | 22 -> 18 (n 384) | 7 / 3 | 0.344 | 0 / 1 | 0 / 0 | 7 / 2 | 4 / 1 | 3 / 2 |
| zero action | measured | v7 | 55 -> 40 (n 384) | 15 / 0 | 0.000 | 14 / 0 | 0 / 0 | 1 / 0 | 7 / 0 | 8 / 0 |
| zero action | measured | v8 | 44 -> 40 (n 384) | 6 / 2 | 0.289 | 1 / 2 | 0 / 0 | 5 / 0 | 5 / 1 | 1 / 1 |
| zero action | off | v7 | 50 -> 37 (n 384) | 14 / 1 | 0.001 | 14 / 0 | 0 / 0 | 0 / 1 | 8 / 0 | 6 / 1 |
| zero action | off | v8 | 39 -> 37 (n 384) | 7 / 5 | 0.774 | 3 / 4 | 0 / 0 | 4 / 1 | 4 / 3 | 3 / 2 |

**Pooled over the three students** (saved / lost, sign p):

| v9 against | chain | room, 128 seeds | room, held-out half | cables, 128 | cables, held-out | wander, 128 |
|---|---|---|---|---|---|---|
| v7 | `measured` | 26 / 6, p 0.0005 | 16 / 5, p 0.027 | 3 / 5, p 0.73 | 0 / 4, p 0.13 | 23 / 1 |
| v7 | `off` | 28 / 9, p 0.003 | 15 / 6, p 0.078 | 2 / 6, p 0.29 | 1 / 4, p 0.38 | 26 / 3 |
| v7 | both | 54 / 15, p < 10⁻⁵ | 31 / 11, p 0.003 | 5 / 11, p 0.21 | 1 / 8, p 0.039 | 49 / 4 |
| v8 | `measured` | 23 / 6, p 0.002 | 17 / 4, p 0.007 | 20 / 2, p 0.0001 | 15 / 2, p 0.002 | 3 / 4 |
| v8 | `off` | 15 / 9, p 0.31 | 8 / 5, p 0.58 | 13 / 6, p 0.17 | 8 / 3, p 0.23 | 2 / 3 |
| v8 | both | 38 / 15, p 0.002 | 25 / 9, p 0.009 | 33 / 8, p 0.0001 | 23 / 5, p 0.0009 | 5 / 7 |

- **Students' room sum** (three students, of 1152): `measured` v7 94, v8 91, **v9 74**; `off` v7 80, v8 67,
  **v9 61**. On the held-out half alone (of 576): `measured` 54 / 56 / **43**, `off` 37 / 31 / **28**.
- **Wander keeps v8's gain**: students 35 → 12 → 13 (`measured`, v7 → v8 → v9) and 36 → 12 → 13 (`off`); the zero
  action 18 → 3 → 4 and 21 → 6 → 7.
- **Cables return to about v7's level**: students 59 → 79 → 61 (`measured`) and 44 → 55 → 48 (`off`); against v8,
  33 cable episodes saved and 8 lost (p 0.0001). Against v7 a small cost remains: 5 saved, 11 lost over both chains
  (p 0.21), on the held-out half 1 / 8 (p 0.04). The zero action: 31 → 35 → 30 and 27 → 31 → 28.
- **Route** is unchanged (students 0 falls on every controller; the zero action 6 / 2, as v7 and v8).
- **The census of v9's lost cable episodes** (against v7): under `measured` 5, at the fall 3 in the resume and 2 with
  no reaction running (1 s before: 2 resume, 2 turn, 1 back-off), 2 of them after an arm touch, not a range fire;
  under `off` 6, all in the resume. None falls in v9's 0.3 s back-off. v9's range fires in `lab_cables`: 0.36–0.64
  per episode (v8 0.83–0.96), in 27–39 of 128 episodes.
- **Exploration is kept**: path per wander episode 3.46 / 3.70 / 3.63 m on v9 against 3.37 / 3.57 / 3.49 (v7) and
  3.41 / 3.67 / 3.60 (v8) under `measured`; area 9.7 / 10.4 / 9.7 cells against 9.4 / 10.1 / 9.4 and 9.3 / 10.1 / 9.3.
  **Time in a reaction** while wandering: 18–20 % (v7 15–17 %, v8 23–26 %); 2.3–3.1 fires per wander episode, 1.4–1.7
  of them range fires (v8 1.9–2.3).

### 29.6 Adoption gate (v9 over v7 for the deploy candidate)

Rule: the 128-seed room sum lower on BOTH chains for at least two of the three students.

| student | `measured` v9 / v7 / v8 | `off` v9 / v7 / v8 | lower than v7 on both? |
|---|---|---|---|
| candidate R7 d1 (`robot_v9_walk_r7_labc_s128r24d1`) | **25** / 32 / 30 | **21** / 30 / 23 | yes |
| R7 s3 d2 | **26** / 33 / 32 | **22** / 24 / 22 | yes |
| R7 s4 d1 | **23** / 29 / 29 | **18** / 26 / 22 | yes |

**The gate passes, 3 of 3.** Sign tests on the room episodes against v7: the candidate 9 saved / 2 lost
(`measured`, p 0.065) and 11 / 2 (`off`, p 0.022); s3 d2 8 / 1 (p 0.039) and 7 / 5 (p 0.77); s4 d1 9 / 3 (p 0.15)
and 10 / 2 (p 0.039); pooled 54 / 15 (p < 10⁻⁵). v9 also beats v8 on the room for every student under `measured`
and ties or beats it under `off` (pooled 38 / 15, p 0.002). On the held-out half alone the rule holds for the
candidate and s4 d1; s3 d2 ties v7 under `off` (12 and 12).

### 29.7 8-seed gate, open floor, in-range probe

**8-seed gate** (the referee's seeds 7…707, 9 scenarios; passes / 8, falls in brackets):

| run, chain | stand | open-floor falls: line / steps L / steps R / turn / push | wander upright | route | cables | room of 24 |
|---|---|---|---|---|---|---|
| **candidate on v9, `measured`** | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 7/8 (1) | 23 |
| **candidate on v9, `off`** | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 6/8 (1) | 22 |
| candidate on v8, `measured` / `off` (section 28) | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 6/8 (1) | 22 / 22 |
| zero action on v9, `measured` | 8/8 | 0 / 1 / 0 / 0 / 1 | 8/8 | 7/8 (1) | 6/8 (2) | 21 |
| zero action on v9, `off` | 8/8 | 0 / 0 / 0 / 0 / 0 | 8/8 | 8/8 | 4/8 (2) | 20 |

The candidate on v9 passes section 19's b1r gate on both chains (stand 8/8, no open-floor fall, wander 8/8) and
beats the zero action on v9 in the room (23 / 22 against 21 / 20).

- **Open-floor false triggers: 0.** `line_1m`, `walk_steps_L`, `walk_steps_R`, `turn_180` × 128 seeds, `measured`:
  the candidate 512 episodes, 0 falls, 0 reaction fires of any kind, nearest reading 0.93 m; the zero action 512
  episodes, 0 fires, 9 falls (line 4, steps L 4, turn 1), the same episodes and readings as v8 (nearest in an upright
  episode 0.94 m). Nothing on the open floor comes within 0.35 m, so v9 = v8 = v7 there tick for tick.
- **`line_1m` and the in-range probe unchanged**: `line_1m` on 128 seeds, the candidate 0 falls, the zero action 4
  (as v7 and v8); `walk_speed_probe` on 64 seeds, `measured`: the candidate 0.918 / 1.238 / 1.231 m at 0.12 / 0.18 /
  0.24 m/s with no falls, the zero action 0.931 / 1.217 / 1.217 m with 2 / 1 / 1 falls, equal to v7 and v8 to every
  printed digit.

### 29.8 R16: job files

`build/jobs/1225160001…012` in this worktree (`BRANCH=sim/walk-v9-range2`), R14's format and line (section 28.10)
with **`--walk-ref analytic9`** in place of `--walk-ref analytic8` and nothing else changed (the sensor at its
defaults, obs 165, the policy does not observe the range):

| file | run | seed |
|---|---|---|
| 1225160001 | `robot_v9_walk_r16_labc` | 84 |
| 1225160002–004 | its distils `_s128r24`, `_s128r24d1` (`--seed 1`), `_s128r24d2` (`--seed 2`) | – |
| 1225160005 | `robot_v9_walk_r16_labc_s1` | 85 |
| 1225160006–008 | its three distils | – |
| 1225160009 | `robot_v9_walk_r16_labc_s2` | 86 |
| 1225160010–012 | its three distils | – |

- **Hypothesis.** Trained with v9's reaction in its distribution, a student keeps v8's wander gain (R14's question)
  without v8's cable cost, so its room sum is below both the same seed's R7 student on v7 and its R14 student on v8.
- **Gate** (in each teacher file): section 19's R7 gate graded on v9 under both chains (pass = `measured`), and the
  best student's 128-seed room sum under `measured` below the same seed's R7 student on v7 (seed 84: 32 of 384)
  and below the same seed's R14 student on v8 when R14 lands, and `line_1m` / the in-range probe no worse than v7
  beyond the noise floor.
- **Pre-flight** (the worktree's `infra/night/preflight.sh.py` on a temp queue holding the 12 files, through the
  section 28 wrapper that skips its `git fetch` into `/home/claw/code/robot-mjx`): the three teachers **PASS**
  (`OK nq=24 rise_secs=4.0 obs=50 range_sensor=True`); the nine distils fail only on "infra/night_distill.sh is not
  on origin/sim/walk-v9-range2": the branch is not pushed. A copy of the line without `--range-sensor` fails
  pre-flight and the trainer (tests).
- **CPU trainer smoke** (the teacher's own line, jax impl, 8 envs, 2 cores): `train_mjx` at `--steps 0` and
  `--steps 64` (one PPO update) saves `walk_ref=analytic9`,
  `range_sensor` = the 28.1 defaults, `train.range_sensor` true, `obs_range` false, finite params; the env: obs 165, v8
  and v9 keys, `rg_x` 0.25, a 30-float reference state, the sensor on; 2 × 60 jitted steps of init-policy noise all
  finite, readings 0.54–2.00 m (median 0.75), no reaction fire.

### 29.9 Tests and checks

- `tests/test_walk_ref_v9.py` (new, 21 tests):
  - v9's names, keys and state size, and that the committed npz is current;
  - v9 with the arm reaction is v8; v9 without a return is v8;
  - the range and arm triggers (source, length, side, idle rule, arm over range), the short back-off, no back-off
    at `rg_back` 0, the clear rule, slow and steer;
  - numpy against jax, v1–v8 unchanged (re-recorded to a temp dir);
  - the envs' need for the sensor and their 30-float state, the trainer's and pre-flight's refusal without
    `--range-sensor`, the referee and the onset probe (`z9`, `r7d1v9`);
  - parity R30v9 in a subprocess.

**Results** (CPU, `JAX_PLATFORMS=cpu`, 2026-12-25):
- The new file: **21 passed**.
- The 80 env-importing test files (`-n 4 -p no:cacheprovider`, the new file included): **886 passed, 11 skipped**.
  Section 28's run had 1 skip; the run did not record the reasons for the other 10. Most likely they are the
  SIL-library tests: `make -C firmware/host test` rebuilt `libctrl_sil` while the run went. Rerun afterwards,
  `test_fw_limit.py` and `test_grade_slew.py` pass 16 of 16 with no skip.
- `parity_test.py --walk-ref9` (R30v9): **PASS**; `--walk-ref8` (R30v8): **PASS**.
- `make -C firmware/host test` (after `make vectors`): **ALL GREEN** (policy profile v6ar). Firmware is unchanged.
- Measurement scripts (not kept): `/tmp/v9s/`. It holds section 28's `/tmp/v9r/` grader with:
  - `census.py`, the census hook;
  - `cabcensus.py` and `cabcen2.py` (the cable census, and what the ray sees);
  - `crossings.py`, `firepos.py`, `tunetab9.py`, `tab9.py`, `samecheck.py`, `offhash9.py`.

### 29.10 Doubts

- **Selection on the tuning half.** The tuning half picked v9 from eleven variants, so its tuning-half numbers flatter
  it. The held-out half alone still has the students' room below v7 on both chains (43 / 28 against 54 / 37 of 576).
  But there s3 d2 ties v7 under `off`, and v9 vs v7 is 31 saved / 11 lost (p 0.003).
- **A residual cable cost against v7** on the held-out half: 1 saved, 8 lost over both chains (p 0.04), 0 of them in
  the back-off. v9 takes away most of v8's cost, not all of it.
- **The cables card has only two crossings that the ray can see,** one wall and one piece of furniture. The finish
  line of one crossing lies inside v8's trigger distance. The 0.25 m setting may be tuned to this room's geometry: a
  cable laid 0.25–0.35 m in front of a wall would put the robot back on the cable when it reacts. The real lab's
  cable layout decides this, not the model.
- **0.25 m leaves less room.** The torso origin is about 0.34 m from the wall at the trigger (v8 0.44 m). There is
  less margin for a late reading, a darker wall or a faster walk: section 28.8's sensitivity runs were done at
  0.35 m only.
- **The students were trained on v7,** not v9. R16 asks whether training on v9 keeps the gain.
- Mount, tilt and sensor model are still section 28's assumptions.

## 30. R14, R15 and R16 results (graded 2026-12-25 and 26, as the runs arrived)

**The arms** (28.10), three teachers each (seeds 84 / 85 / 86) with three stock distils (`_s128r24`, `d1`, `d2`):
- **R14** `robot_v9_walk_r14_labc`, `_s1`, `_s2`: R7's line on controller v8 (`--walk-ref analytic8 --range-sensor`);
  the range reading feeds only the controller's wall reaction (obs 165).
- **R15** `robot_v9_walk_r15_labc`, `_s1`, `_s2`: R14 + `--obs-range` (the reading in the policy's observation, obs 168).
- **R16** `robot_v9_walk_r16_labc`, `_s1`, `_s2`: R14's line on controller v9 (`--walk-ref analytic9`: trigger
  0.25 m, 0.3 s back-off; section 29), obs 165. Graded on v9, with "beats the reference" against the zero-action v9.

**Method.** Section 20's per-family grade, on each run's own controller (v8, built by the referee from its
config.json), in the worktree of `sim/walk-v9-range-grade` (off `sim/walk-v9-range`, 05b021f2):
- 8 seeds × nine cards, `--trace`, chains `off` and `measured`, the in-range probe; `grade.py` with the reaction log
  (`RXDIR`: v3's reaction state, x / y, the range reading the controller used on the tick, the command) and `ACTLOG`;
  `doctable.py` / `r1table.py`, `fails.py`, `wallsurv.py`, `rxsum.py`, `fallrx.py`, `chgroups.py`, `teachers.py`; the
  0.03–0.3 kick probe at 0.12 m/s (32 seeds) for every student.
- **"Beats the zero-action reference"** is against the zero-action v8 (`REFSET=v8`): travel ≥ 1.01 / 1.28 / 1.28 m
  `off`, 0.85 / 1.16 / 1.16 m `measured` (the zero-action v8's probe on each family's teacher config, equal to v7's:
  the open floor never fires the range trigger, 28.7), room passes > 14 of 24, no open-floor card above 2 falls.
- **Lean** = the median over the grade's `line_1m` episodes of the tilt at 1.4–1.6 s; **drift** = `walk_v9_yaw707.py
  batch`, 16 seeds of `line_1m`, `measured`; **seed 707** per open-floor card (≤ 1 of 3 students per card).
- **The controller and observation check** per family (`v8check.py`): the env the referee builds from every run's
  config.json on both chains (walk_ref `analytic8`, K `v7` and `v8`, `rg_x` 0.35, `rg_arm` 0, `rg_idle` 1, `rg_side` 0,
  `wz_max` 0.5; the sensor's parameters; `obs_range`; the observation size against the policy's input size from
  params.pkl; the residual scale vector), then 300 ticks of the policy on `lab_wander` seed 707, checking for R15 that
  the frame's range term equals the nearest delivered reading on every tick. And **the zero action on the teacher's
  config** (`z8_<family>`), graded on both chains and compared seed for seed with section 28.6's `z8_r7_labc` grade
  (`zcmp.py`, the referee's 8 seeds, all nine cards).
- **The best student** (fewest walking falls under `measured` on the 8-seed grade, then most room passes under
  `measured`, then fewest walking falls under `off`) gets **128 seeds** (section 27's convention: seeds 100 i + 7,
  i < 128; "first 64" = the test half) of `lab_wander`, `lab_route` and `lab_cables` on both chains, 64 seeds of
  `line_1m` and the 64-seed in-range probe on both chains. From the reaction log (`t128.py`): reaction fires per
  wander episode split into range fires (the delivered reading < 0.35 m on the firing tick) and arm fires, the share of
  time in a reaction, the wander path length and the area covered (0.25 m cells visited), wander episodes that touch
  the world and how many of them stay up, world geoms touched per episode, and per fall whether a reaction was running
  at the end or had fired within the last 3 s. Seed by seed against the same seed's R7 student (`pair.py`, sign test).
- CPU only (`CUDA_VISIBLE_DEVICES=`, `JAX_PLATFORMS=cpu`), every worker single-threaded and pinned to its own two
  cores, at most 8 workers (a CPU grading job of another task and the night trainer shared the machine). Scripts in
  `/tmp/v9rg/` (section 28's `/tmp/v9r/` and section 27's `/tmp/r14g/` pointed at this worktree, plus `v8check.py`,
  `zcmp.py`, `gate30.py`, `best.py`, `t128.py`, `pair.py`, `sens.sh`).
- **Tool check:** R7 s84 d1 on v8, `lab_wander` `measured`, test half, re-run here: the 64 reaction logs equal section
  28's bit for bit (|d| 0); the rest of R7 s84 d1's 128-seed v7 / v8 logs are section 28's, copied.
- **A referee bug for `obs_range` runs, fixed here (cb2b221c).** The referee's `Driver.step` patches this tick's command
  into the head frame in place at `obs[frame − ncmd : frame]`, i.e. it assumed the frame ends with the command. An
  `obs_range` frame ends with the range term, so for R15 the command went one slot late: the range term got the crouch
  channel (1.0), and the turn rate landed on a command channel whose training std is 1e-6. The policy saturated
  (mean |a| 1.00) and fell on every card, the teacher included. The night's own `scorecard_partial` cards of R15 are
  wrong the same way (d1: falls 79 %, stand 5 / 8). Training and the distils build the frame inside the env and are
  not affected. `walker_env.cmd_obs_slice(env)` gives the command channels (before the range term with `obs_range`);
  `Driver` uses it and `eval_stand_arm` does the same. Without `obs_range` the slice is the old one, so R7, R14, R16
  and every earlier run grade bit for bit as before. `sil_twin` takes the slice from the firmware's spec, and
  `sil_check_spec` refuses an `obs_range` frame anyway. Test: `test_range_sensor.py::test_referee_driver_patches_the_
  command_before_the_range_term` fails on the old line and passes now; the file's 12 tests pass. `v8check.py` now
  also checks the frame `Driver` feeds the policy (range term kept, command in its channels) on 100 ticks per chain.
  R15 seed 84's first grade (with the bug) was discarded and redone.
- **On v9** (section 29's `analytic9`, merged here from `sim/walk-v9-range2` at b0b88faa): each best R14 / R15 student
  and R7's three reference students are re-graded on 128 seeds of the room with `walk_ref` set to `analytic9` in a
  copy of their config (`v9_*`, `cf9_*`; the sensor at its defaults). The candidate's `cf9` rows here reproduce
  section 29.5 exactly (`measured` 6 / 0 / 19, `off` 7 / 0 / 14).

### 30.1 The gate references: R7's best students of seeds 85 and 86 on v7 and v8 (128 seeds)

Section 28.10's section-28 gate compares each seed's best R14 / R15 student with the same seed's best R7 student
(section 27.1: s84 d1, s85 d2, s86 d1). Seeds 85 and 86 had no 128-seed room on v8, and their v7 room sums were not in
the gate. Built here, on the same copy-dir scheme as section 28.6 (`cf7_*`: `walk_ref` `analytic7`, no sensor;
`cf8_*`: `analytic8` + the sensor's defaults), 128 seeds of `lab_wander`, `lab_route`, `lab_cables`, both chains:

| subject | controller | chain | wander | route | cables | room sum (of 384) | first 64: w / r / c | fires / wander ep: range + arm | time in reaction | path m | area cells | wander touched / survived | cable falls with a reaction running / within 3 s of a fire |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| R7 s84 d1 (the candidate; 28.6) | v7 | measured | 13 | 0 | 19 | **32** | 8 / 0 / 9 | 1.80: 0 + 1.80 | 0.155 | 3.37 | 9.4 | 108 / 95 | 5 / 6 of 19 |
| | v7 | off | 15 | 0 | 15 | 30 | 6 / 0 / 6 | 1.86: 0 + 1.86 | 0.164 | 3.45 | 9.6 | 111 / 96 | 2 / 2 of 15 |
| | v8 | measured | 4 | 0 | 26 | 30 | 2 / 0 / 15 | 2.51: 2.26 + 0.25 | 0.252 | 3.41 | 9.3 | 62 / 58 | 13 / 13 of 26 |
| | v8 | off | 6 | 0 | 17 | 23 | 2 / 0 / 7 | 2.27: 1.91 + 0.37 | 0.233 | 3.55 | 9.6 | 76 / 70 | 3 / 4 of 17 |
| **R7 s85 d2** | v7 | measured | 12 | 1 | 29 | **42** | 6 / 0 / 13 | 1.75: 0 + 1.75 | 0.151 | 3.46 | 9.7 | 109 / 97 | 4 / 4 of 29 |
| | v7 | off | 21 | 1 | 16 | 38 | 11 / 1 / 4 | 1.77: 0 + 1.77 | 0.143 | 3.55 | 9.7 | 108 / 89 | 3 / 3 of 16 |
| | v8 | measured | 1 | 1 | 32 | 34 | 0 / 0 / 16 | 2.51: 1.91 + 0.59 | 0.238 | 3.58 | 9.7 | 67 / 66 | 10 / 11 of 32 |
| | v8 | off | 7 | 1 | 22 | 30 | 4 / 1 / 9 | 2.45: 1.92 + 0.53 | 0.236 | 3.68 | 9.8 | 73 / 68 | 8 / 9 of 22 |
| **R7 s86 d1** | v7 | measured | 15 | 0 | 21 | **36** | 8 / 0 / 10 | 1.72: 0 + 1.72 | 0.154 | 3.69 | 10.2 | 112 / 97 | 3 / 4 of 21 |
| | v7 | off | 14 | 0 | 15 | 29 | 7 / 0 / 7 | 1.70: 0 + 1.70 | 0.152 | 3.81 | 10.3 | 107 / 93 | 1 / 2 of 15 |
| | v8 | measured | 3 | 0 | 27 | 30 | 1 / 0 / 14 | 2.63: 2.06 + 0.57 | 0.255 | 3.77 | 9.9 | 81 / 78 | 9 / 9 of 27 |
| | v8 | off | 5 | 0 | 26 | 31 | 4 / 0 / 13 | 2.38: 2.07 + 0.31 | 0.246 | 3.93 | 10.1 | 73 / 68 | 10 / 11 of 26 |

- **The v7 rows reproduce section 27.1's 128-seed counts exactly** (s85 d2 12 / 1 / 29 and 21 / 1 / 16; s86 d1
  15 / 0 / 21 and 14 / 0 / 15), and the candidate's are section 28.6's.
- **Seeds 85 and 86 repeat section 28.6's finding on the candidate:** v8 cuts the wander falls (12 → 1, 15 → 3 under
  `measured`; 21 → 7, 14 → 5 under `off`) and adds cable falls (29 → 32, 21 → 27; 16 → 22, 15 → 26). Over the three
  students the room goes **110 → 94 of 1152 under `measured`** and 97 → 84 under `off`: wander 40 → 8 and 50 → 18,
  cables 69 → 85 and 46 → 65. The extra cable falls are the ones with a reaction running at the end (12 → 32 of the
  cable falls under `measured`).
- **The section-28 gate, per seed** (best student, 128 seeds, `measured`): wander ≤ half the R7 student's on v7 —
  **seed 84 ≤ 6, seed 85 ≤ 6, seed 86 ≤ 7** — and room sum below the R7 student's on v7 — **seed 84 < 32, seed 85 < 42,
  seed 86 < 36**. The "no retraining" alternative each R14 / R15 student is read against is the same R7 student on v8:
  30 / 34 / 30 under `measured`, 23 / 30 / 31 under `off`.

### 30.2 R14 seed 84 (`robot_v9_walk_r14_labc`; graded 14:26–14:49)

**Checks.** The referee builds v8 with the sensor at its defaults from all four configs on both chains (K `v7` and
`v8`, `rg_x` 0.35, `rg_arm` 0, `rg_idle` 1, `rg_side` 0, `wz_max` 0.5; the scale vector 0.05 on the pitch chain, 0.15
elsewhere); observation 165 = the policies' input; `obs_range` off. The zero action on the teacher's config equals
section 28.6's `z8_r7_labc` seed for seed on all nine cards and both chains (`measured`: steps L and push 107, route
107, cables 107 / 607 / 707; `off`: cables 107 / 707), and its probe is 1.01 / 1.28 / 1.28 m `off`, 0.85 / 1.16 / 1.16 m
`measured` (= v7's).

**Answer.**
- **The 8-seed grade is the cleanest of any arm so far: no wander fall, no open-floor fall.** Walking falls 5 → 7 of 192
  (`off` → `measured`; R7 seed 84 on v7 2 → 7), every one in `lab_cables`. All 32 touching wander episodes stay up
  (16 / 16 per chain).
- **Section 19's gate on v8: all five terms for all three students under `measured`.** b1r 3 / 3 on both chains;
  beats the zero-action v8 3 / 3 under `measured`, 1 / 3 under `off` (d0, d2: 1.26–1.27 m at 0.18 / 0.24 m/s against
  1.28, as R7 seed 84 on v6 / v7); lean 1.1° (`line_1m` median; 707 3.7–4.1°); 707 never falls on the open floor; drift
  9.4 / 9.9 / 7.9°/m (8–9 of 16 walks turn left, no fall).
- **The best student (d2) on 128 seeds: the wander gain holds, the cable cost stays.** `measured` wander 4 / route 1 /
  cables 28 = **33 of 384** against R7 s84 d1's 32 on v7 and 30 on v8; `off` 2 / 0 / 24 = 26 (30 on v7, 23 on v8).
  - Wander 13 → 4 against R7 on v7 (12 saved, 3 lost; p 0.035), and level with R7 on v8 (4 → 4; 4 / 4).
  - Cables 19 → 28 against R7 on v7 (9 / 18; p 0.12) and 26 → 28 against R7 on v8 (14 / 16): **training on v8 did not
    teach the residual to walk the cable route through the extra back-offs.** 11 of the 28 cable falls have a reaction
    running at the end (R7 on v7 5 of 19, on v8 13 of 26).
- **Section 28's gate, seed 84: wander 4 ≤ 6 met; room sum 33 < 32 missed** (by 2).
- **Exploration is unchanged**: path 3.54 m and 9.6 cells per wander episode (R7 on v7 3.37 m, 9.4); 26 % of wander
  time in a reaction (16 % on v7; R7 on v8 25 %), 2.46 fires per episode of which 2.13 range fires. It touches the world
  in 70 of 128 wander episodes (R7 on v7 108) and 66 of those stay up (94 %; R7 on v7 88 %).
- Open floor on 64 seeds: `line_1m` 0 falls on both chains (23 / 21 passes); probe 1 fall at 0.12 m/s under `measured`
  (0.96 / 1.26 / 1.26 m; the candidate on v7 0, 0.92 / 1.24 / 1.23), 0 under `off` (1.00 / 1.26 / 1.26 m).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r14_labc (teacher) | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.04 / 1.28 / 1.27 (0/0/0) | 2.4 / 0.8 / 3.7° | **PASS** | no: travel |
| r14_labc (teacher) | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (4) | 1 | 20 | 1.02 / 1.27 / 1.28 (0/0/0) | 2.5 / 1.1 / 3.7° | **PASS** | **yes** |
| r14_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.04 / 1.27 / 1.26 (0/0/0) | 2.5 / 1.1 / 3.9° | **PASS** | no: travel |
| r14_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 3 (4) | 3 | 20 | 1.01 / 1.26 / 1.26 (0/0/0) | 2.7 / 1.3 / 4.0° | **PASS** | **yes** |
| r14_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (4) | 2 | 20 | 1.04 / 1.28 / 1.28 (0/0/0) | 2.4 / 0.9 / 3.8° | **PASS** | **yes** |
| r14_labc d1 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (4) | 2 | 20 | 1.02 / 1.27 / 1.27 (0/0/0) | 2.8 / 1.2 / 4.0° | **PASS** | **yes** |
| r14_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.04 / 1.27 / 1.26 (0/0/0) | 2.6 / 0.9 / 4.1° | **PASS** | no: travel |
| **r14_labc d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (4) | **2** | 20 | 1.01 / 1.27 / 1.27 (0/0/0) | 2.8 / 1.2 / 4.1° | **PASS** | **yes** |

(The cables' missing passes are episodes that neither fell nor crossed. d1 and d2 tie on `measured`; d2 has one fall
fewer under `off`.)

- **Cable falls** (8 seeds): `measured` 107 ×2, 607 ×3, 707 ×2 (4 backward, 2 forward, 1 sideways, 7–14 s, all after
  touching the cable); `off` 107, 307, 607 ×3.
- **Range fires** in the 8-seed room: 14–15 of 16–19 wander fires per student are range fires; the cable route gets
  3–13 fires per student (mostly range).
- **Kicks** (0.03–0.3 at 0.12 m/s, `measured`, of 32): 5 / 4 / 4 (the candidate on v7 5).
- **Posture:** pitch-chain |a| 0.108–0.110 (0.0055 rad), roll / yaw 0.134 (0.020 rad); `line_1m` hip pitch −0.13…−0.14 /
  −0.11…−0.13 in action units (R7 seed 84 −0.04 / +0.01; R7 seed 85 −0.11 / −0.15).
- **Teacher:** training-eval episode 333 steps at 303M (302–381), reward per step 5.43 (R7 seed 84 341, 5.39); walking
  falls 1 / 1, wander upright 8, route 8, room passes 23 / 20.

**128 seeds, the best student against R7 s84 d1** (falls of 128; seed-by-seed against R7 on v7 / on v8):

| subject | chain | wander | route | cables | room sum | first 64: w / r / c | fires / wander ep: range + arm | time in reaction | path m | area cells | wander touched / survived | cable falls, reaction running / within 3 s of a fire |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R14 s84 d2** | measured | **4** | 1 | 28 | **33** | 2 / 1 / 16 | 2.46: 2.13 + 0.33 | 0.257 | 3.54 | 9.6 | 70 / 66 | 11 / 10 of 28 |
| R7 s84 d1 on v7 | measured | 13 | 0 | 19 | 32 | 8 / 0 / 9 | 1.80: 0 + 1.80 | 0.155 | 3.37 | 9.4 | 108 / 95 | 5 / 6 of 19 |
| R7 s84 d1 on v8 | measured | 4 | 0 | 26 | 30 | 2 / 0 / 15 | 2.51: 2.26 + 0.25 | 0.252 | 3.41 | 9.3 | 62 / 58 | 13 / 13 of 26 |
| **R14 s84 d2** | off | **2** | 0 | 24 | **26** | 0 / 0 / 12 | 2.65: 2.33 + 0.32 | 0.258 | 3.70 | 9.6 | 72 / 70 | 9 / 10 of 24 |
| R7 s84 d1 on v7 | off | 15 | 0 | 15 | 30 | 6 / 0 / 6 | 1.86: 0 + 1.86 | 0.164 | 3.45 | 9.6 | 111 / 96 | 2 / 2 of 15 |
| R7 s84 d1 on v8 | off | 6 | 0 | 17 | 23 | 2 / 0 / 7 | 2.27: 1.91 + 0.37 | 0.233 | 3.55 | 9.6 | 76 / 70 | 3 / 4 of 17 |

| comparison (R14 s84 d2 against) | chain | wander: falls, saved / lost, p | cables | room |
|---|---|---|---|---|
| R7 s84 d1 on v7 | measured | 13 → 4, 12 / 3, 0.035 | 19 → 28, 9 / 18, 0.12 | 32 → 33, 21 / 22 |
| R7 s84 d1 on v8 | measured | 4 → 4, 4 / 4 | 26 → 28, 14 / 16 | 30 → 33, 18 / 21 |
| R7 s84 d1 on v7 | off | 15 → 2, 14 / 1, 0.001 | 15 → 24, 8 / 17, 0.11 | 30 → 26, 22 / 18 |
| R7 s84 d1 on v8 | off | 6 → 2, 5 / 1 | 17 → 24, 10 / 17, 0.25 | 23 → 26, 15 / 18 |

**Gate, seed 84** (students meeting the term, of 3; the section-28 terms on the best student):

| term | `off` | `measured` | met? |
|---|---|---|---|
| b1r gate | 3 | 3 | **yes** |
| beats the zero-action v8 | 1 (d0, d2: travel 1.26–1.27 against 1.28) | 3 | `measured` yes |
| lean ≤ 3° | 3 (1.1–1.3°) | 3 (1.1°) | **yes** |
| seed 707 open-floor falls ≤ 1 of 3 per card | every card 0 | every card 0 | **yes** |
| drift ≤ 15°/m | – | 3 (7.9–9.9) | **yes** |
| section 19, all five | – | **3** | |
| 128-seed wander ≤ 6 (R7 s84 d1 on v7: 13) | 2 | **4** | **yes** |
| 128-seed room sum < 32 | 26 | **33** | **no** (cables 28) |
| `line_1m` and probe no worse than v7 | 0 falls; probe 0 | 0 falls; probe 1 of 192 | yes (noise) |

**Verdict, R14 seed 84: passes section 19's gate with every student and the wander half of section 28's, fails the
room sum on the cables.** The range-triggered reaction in training gives a student that falls in the wander no more
than R7's student does on v8 (4 of 128), but the cable route costs what it cost R7 on v8 (28 against 26): training with
the back-offs in the distribution did not teach the residual to step back over a cable.

### 30.3 R15 seed 84 (`robot_v9_walk_r15_labc`; graded 16:19–16:38, after the referee fix)

**Checks.** The referee builds v8 with the sensor at its defaults from all four configs on both chains (as 30.2), with
`obs_range` on. The observation is 168 = the policies' input (frame 56). The frame's range term equals the nearest
delivered reading on all 300 ticks, and the frame `Driver` feeds the policy is right on 100 of 100 ticks, for every
run and chain. The zero action on the teacher's config is identical to `z8_r7_labc` on both chains, with probe
1.01 / 1.28 / 1.28 m (`off`) and 0.85 / 1.16 / 1.16 m (`measured`). The policies' normalizer has the range term at
mean 1.23 m, std 0.52 (training saw walls).

**Answer.**
- **The 8-seed grade:** walking falls 2 → 3 of 192 (`off` → `measured`; R14 5 → 7). All of them are in `lab_cables`
  (seeds 507, 607). No fall in wander, route or on the open floor. All 23 touching wander episodes stay up.
- **Section 19's gate on v8: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3. Beats
  the zero-action v8 3 / 3 on both chains: in-range travel is 1.04 / 1.32 / 1.32 m `measured` and 1.07 / 1.33 /
  1.33 m `off`, the most of any arm (R14 1.26–1.28). Lean 1.0–1.2° (707 3.9–4.1°). 707 never falls on the open
  floor. Drift 5.2 / 4.3 / 6.6°/m (R14 7.9–9.9).
- **The best student (d2) on 128 seeds, `measured`: wander 0 / route 1 / cables 18 = 19 of 384.** R7 s84 d1 has 32
  on v7 and 30 on v8; R14 d2 has 33. Under `off`: 4 / 2 / 18 = 24 (R7 30 / 23, R14 26).
  - Wander: 13 → 0 against R7 on v7 (13 saved / 0 lost, p 0.0002); 4 → 0 against R7 on v8 and against R14.
  - **Cables: 18, the first arm to go below R7 on v8 (26) and R14 (28).** Against R14: 22 / 12 (p 0.12) under
    `measured`, 16 / 10 under `off`. Against R7 on v7 it is level (19 → 18, 16 / 15 `measured`; 15 → 18 `off`).
    **Only 5 of the 18 cable falls have a reaction running at the end** (R14 11 of 28, R7 on v8 13 of 26, R7 on
    v7 5 of 19). With the reading in its observation, the student walks the cable route through v8's back-offs.
  - Room against R14 d2: 33 → 19, 26 saved / 12 lost (p 0.034) `measured`; 26 → 24, 17 / 15 `off`. Against R7 on
    v7: 32 → 19, 29 / 16 (p 0.07) `measured`; 30 → 24, 25 / 19 `off`.
- **Section 28's gate, seed 84: wander 0 ≤ 6 met; room sum 19 < 32 met.**
- **How observing the range helps (R15 against R14).** It is not earlier turning. Approaches below 0.6 m: 7.5 per
  wander episode (R14 7.2). The share that ends in a fire is 0.16 (R14 0.15). Speed by reading band is the same as
  R14's (0.06 m/s down to 0.35 m). Fires per wander episode: 2.91, of which 2.28 range (R14 2.46 and 2.13). Time in
  a reaction 0.26 (R14 0.26). What changes is how it walks *during and after* a reaction: no wander fall in 128,
  64 of 64 touching wander episodes stay up (R14 66 of 70), and fewer cable falls in a reaction. Exploration is kept:
  path 3.63 m, 9.8 cells (R14 3.54 m, 9.6).
- Open floor, 64 seeds: `line_1m` has 0 falls on both chains. The probe has 1 fall at 0.12 m/s `measured`
  (0.94 / 1.31 / 1.31 m) and 0 `off` (1.01 / 1.32 / 1.33 m).

**Per student:**

| student | chain | line | steps L / R | turn | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r15_labc (teacher) | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.07 / 1.34 / 1.34 (0/0/0) | 2.5 / 1.2 / 3.9° | **PASS** | **yes** |
| r15_labc (teacher) | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.04 / 1.32 / 1.32 (0/0/0) | 2.7 / 1.4 / 4.1° | **PASS** | **yes** |
| r15_labc d0 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.06 / 1.33 / 1.33 (0/0/0) | 2.7 / 1.2 / 3.9° | **PASS** | **yes** |
| r15_labc d0 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.03 / 1.32 / 1.32 (0/0/0) | 2.7 / 1.2 / 3.9° | **PASS** | **yes** |
| r15_labc d1 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 0 (6) | 0 | 22 | 1.07 / 1.33 / 1.33 (0/0/0) | 2.5 / 1.1 / 3.9° | **PASS** | **yes** |
| r15_labc d1 | measured | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.04 / 1.32 / 1.32 (0/0/0) | 2.6 / 1.4 / 4.0° | **PASS** | **yes** |
| r15_labc d2 | off | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.07 / 1.34 / 1.34 (0/0/0) | 2.4 / 1.0 / 3.9° | **PASS** | **yes** |
| **r15_labc d2** | **measured** | 0 | 0 / 0 | 0 | 0 | 0 (8) | 0 (8) | 0 (6) | **0** | **22** | 1.04 / 1.32 / 1.32 (0/0/0) | 2.7 / 1.2 / 4.0° | **PASS** | **yes** |

- **Kicks** (0.03–0.3 at 0.12 m/s, `measured`, of 32): 5 / 4 / 5 (R14 5 / 4 / 4; the candidate on v7 5).
- **Posture:** pitch-chain |a| 0.140 (0.0070 rad), roll / yaw 0.141 (0.021 rad). `line_1m` hip pitch −0.11 / −0.17
  in action units.
- **Teacher:** training-eval episode 341 steps at 303M (307–359), reward per step 5.40 (R14 333, 5.43). Walking falls
  1 / 1, room passes 22 / 22.

**128 seeds, the best student against R7 s84 d1 and R14 s84 d2** (falls of 128):

| subject | chain | wander | route | cables | room sum | first 64: w / r / c | fires / wander ep: range + arm | time in reaction | path m | area cells | wander touched / survived | cable falls, reaction running / within 3 s of a fire |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **R15 s84 d2** | measured | **0** | 1 | **18** | **19** | 0 / 1 / 9 | 2.91: 2.28 + 0.62 | 0.260 | 3.63 | 9.8 | 64 / 64 | 5 / 5 of 18 |
| R14 s84 d2 | measured | 4 | 1 | 28 | 33 | 2 / 1 / 16 | 2.46: 2.13 + 0.33 | 0.257 | 3.54 | 9.6 | 70 / 66 | 11 / 10 of 28 |
| R7 s84 d1 on v7 | measured | 13 | 0 | 19 | 32 | 8 / 0 / 9 | 1.80: 0 + 1.80 | 0.155 | 3.37 | 9.4 | 108 / 95 | 5 / 6 of 19 |
| R7 s84 d1 on v8 | measured | 4 | 0 | 26 | 30 | 2 / 0 / 15 | 2.51: 2.26 + 0.25 | 0.252 | 3.41 | 9.3 | 62 / 58 | 13 / 13 of 26 |
| **R15 s84 d2** | off | 4 | 2 | 18 | **24** | 3 / 1 / 9 | 2.18: 1.82 + 0.36 | 0.232 | 3.88 | 10.1 | 64 / 61 | 6 / 8 of 18 |
| R14 s84 d2 | off | 2 | 0 | 24 | 26 | 0 / 0 / 12 | 2.65: 2.33 + 0.32 | 0.258 | 3.70 | 9.6 | 72 / 70 | 9 / 10 of 24 |
| R7 s84 d1 on v7 | off | 15 | 0 | 15 | 30 | 6 / 0 / 6 | 1.86: 0 + 1.86 | 0.164 | 3.45 | 9.6 | 111 / 96 | 2 / 2 of 15 |
| R7 s84 d1 on v8 | off | 6 | 0 | 17 | 23 | 2 / 0 / 7 | 2.27: 1.91 + 0.37 | 0.233 | 3.55 | 9.6 | 76 / 70 | 3 / 4 of 17 |

| comparison (R15 s84 d2 against) | chain | wander: falls, saved / lost | cables | room |
|---|---|---|---|---|
| R7 s84 d1 on v7 | measured | 13 → 0, 13 / 0, p 0.0002 | 19 → 18, 16 / 15 | 32 → 19, 29 / 16, p 0.07 |
| R7 s84 d1 on v8 | measured | 4 → 0, 4 / 0 | 26 → 18, 21 / 13, p 0.23 | 30 → 19, 25 / 14, p 0.11 |
| R14 s84 d2 | measured | 4 → 0, 4 / 0 | 28 → 18, 22 / 12, p 0.12 | 33 → 19, 26 / 12, p 0.034 |
| R7 s84 d1 on v7 | off | 15 → 4, 13 / 2, p 0.007 | 15 → 18, 12 / 15 | 30 → 24, 25 / 19 |
| R7 s84 d1 on v8 | off | 6 → 4, 4 / 2 | 17 → 18, 12 / 13 | 23 → 24, 16 / 17 |
| R14 s84 d2 | off | 2 → 4, 1 / 3 | 24 → 18, 16 / 10 | 26 → 24, 17 / 15 |

**Verdict, R15 seed 84: passes section 19's gate with every student on both chains, and both terms of section 28's
gate (wander 0, room 19 against 32).** It is the lowest `measured` room sum of any student so far: 13 fewer falls than
R7's candidate on v7 per 128 seeds of each room scenario, and 14 fewer than R14 on the same seed. Under `off` the gain
is smaller (30 → 24 against the candidate on v7; level with R7 on v8 and R14). One seed is not an arm; seeds 85 and
86 follow.

### 30.4 R14 seed 85 (`robot_v9_walk_r14_labc_s1`; graded 16:38–17:15)

**Checks.** Controller, sensor and observation are as in 30.2 (v8, obs 165, `obs_range` off). The zero action on the
teacher's config is identical to `z8_r7_labc` on both chains, and its probe is v7's.

**Answer.**
- **The 8-seed grade:** walking falls 4 → 1 of 192 (`off` → `measured`), all in `lab_cables`. No wander, route or
  open-floor fall. All 38 touching wander episodes stay up.
- **Section 19's gate on v8: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3; beats
  the zero-action v8 3 / 3 and 3 / 3 (in range 1.05–1.08 / 1.30–1.33 / 1.31–1.32 m); lean 1.1–1.4° (707 4.2–4.5°);
  707 never falls on the open floor; drift 6.6 / 6.7 / 5.9°/m.
- **The best student (d0, `_s128r24`) on 128 seeds, `measured`: 5 / 0 / 26 = 31 of 384.** R7 s85 d2 has 42 on v7 and
  34 on v8. Under `off`: 4 / 0 / 17 = **21** (R7 38 on v7, 30 on v8).
  - Wander: 12 → 5 against R7 on v7 (11 saved / 4 lost) under `measured`, 21 → 4 (17 / 0, p < 0.0001) under `off`.
    Against R7 on v8: 1 → 5 (`measured`, 0 / 4) and 7 → 4 (`off`).
  - Cables: 29 → 26 against R7 on v7 and 32 → 26 against R7 on v8 (22 / 16) under `measured`; 16 → 17 and
    22 → 17 under `off`. Only 5 of the 26 cable falls have a reaction running at the end (R7 on v8 10 of 32).
  - Room: 42 → 31 (32 / 21, p 0.17) and 38 → 21 (28 / 11, p 0.009) against R7 on v7; 34 → 31 and 30 → 21 (20 / 11,
    p 0.15) against R7 on v8.
- **Section 28's gate, seed 85: wander 5 ≤ 6 met; room sum 31 < 42 met.**
- Exploration: path 3.58 m, 9.9 cells per wander episode; 25 % of wander time in a reaction; 2.55 fires per episode,
  2.12 of them range fires. Touches the world in 71 of 128 wander episodes, 66 stay up.
- Open floor, 64 seeds: `line_1m` 0 falls on both chains; the probe 0 falls on both chains (1.02 / 1.31 / 1.31 m
  `measured`, 1.06 / 1.29 / 1.29 m `off`).
- Kicks (of 32, `measured`): 5 / 5 / 6. Teacher: 363 steps at 303M (308–375), 5.34 per step; walking falls 3 / 1,
  room passes 20 / 21.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r14_labc_s1 (teacher) | off | 0 (8) | 0 (8) | 3 (4) | 3 | 20 | 1.08 / 1.31 / 1.31 (0/0/0) | 2.9 / 1.5 / 4.2° | **PASS** | **yes** |
| r14_labc_s1 (teacher) | measured | 1 (7) | 0 (8) | 0 (6) | 1 | 21 | 1.06 / 1.31 / 1.32 (0/0/0) | 3.4 / 1.9 / 4.5° | **PASS** | **yes** |
| **r14_labc_s1 d0** | off | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.08 / 1.31 / 1.31 (0/0/0) | 2.7 / 1.4 / 4.0° | **PASS** | **yes** |
| **r14_labc_s1 d0** | **measured** | 0 (8) | 0 (8) | 0 (6) | **0** | **22** | 1.06 / 1.33 / 1.32 (0/0/0) | 3.2 / 1.8 / 4.3° | **PASS** | **yes** |
| r14_labc_s1 d1 | off | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.07 / 1.30 / 1.31 (0/0/0) | 2.7 / 1.6 / 4.3° | **PASS** | **yes** |
| r14_labc_s1 d1 | measured | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.05 / 1.32 / 1.32 (0/0/0) | 3.3 / 1.9 / 4.5° | **PASS** | **yes** |
| r14_labc_s1 d2 | off | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.08 / 1.31 / 1.31 (0/0/0) | 2.5 / 1.2 / 3.8° | **PASS** | **yes** |
| r14_labc_s1 d2 | measured | 0 (8) | 0 (8) | 0 (6) | 0 | 22 | 1.06 / 1.32 / 1.32 (0/0/0) | 3.0 / 1.6 / 4.2° | **PASS** | **yes** |

(Open-floor cards: 0 falls for every run on both chains. d0 and d2 tie under `measured`; d0 has one `off` fall fewer.)

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | path m | area | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R14 s85 d0** | measured | 5 | 0 | 26 | **31** | 2.55: 2.12 + 0.43 | 0.251 | 3.58 | 9.9 | 71 / 66 | 5 of 26 |
| R7 s85 d2 on v7 | measured | 12 | 1 | 29 | 42 | 1.75: 0 + 1.75 | 0.151 | 3.46 | 9.7 | 109 / 97 | 4 of 29 |
| R7 s85 d2 on v8 | measured | 1 | 1 | 32 | 34 | 2.51: 1.91 + 0.59 | 0.238 | 3.58 | 9.7 | 67 / 66 | 10 of 32 |
| **R14 s85 d0** | off | 4 | 0 | 17 | **21** | 2.38: 2.02 + 0.35 | 0.242 | 3.78 | 10.0 | 72 / 68 | 4 of 17 |
| R7 s85 d2 on v7 | off | 21 | 1 | 16 | 38 | 1.77: 0 + 1.77 | 0.143 | 3.55 | 9.7 | 108 / 89 | 3 of 16 |
| R7 s85 d2 on v8 | off | 7 | 1 | 22 | 30 | 2.45: 1.92 + 0.53 | 0.236 | 3.68 | 9.8 | 73 / 68 | 8 of 22 |

**Verdict, R14 seed 85: passes section 19's gate with every student and both terms of section 28's gate** (wander 5
against ≤ 6, room 31 against < 42). Unlike seed 84, the cables do not get worse here: 26 against R7's 29 on v7 and 32 on v8.

### 30.5 R15 seed 85 (`robot_v9_walk_r15_labc_s1`; graded 17:40–17:57)

**Checks.** As in 30.3. Obs 168 = the policies' input. The range term equals the reading, and the Driver-fed frame is
right, on every tick for every run and chain. The zero action is identical to `z8_r7_labc`.

**Answer.**
- **The 8-seed grade:** walking falls 9 → 9 of 192 (`off` → `measured`), all in `lab_cables`. No wander, route or
  open-floor fall. All 43 touching wander episodes stay up.
- **Section 19's gate on v8: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3; beats
  the zero-action v8 3 / 3 and 3 / 3 (in range 1.01–1.09 / 1.30–1.34 / 1.30–1.33 m); lean 1.0–1.2° (707 4.1–4.4°);
  707 never falls on the open floor; drift 8.1 / 9.0 / 9.8°/m.
- **The best student (d1) on 128 seeds, `measured`: 5 / 3 / 35 = 43 of 384.** R7 s85 d2 has 42 on v7 and 34 on v8;
  R14 s85 d0 has 31. Under `off`: 5 / 3 / 28 = 36 (R7 38 / 30, R14 21).
  - Wander: 12 → 5 (`measured`) and 21 → 5 (`off`, 19 saved / 3 lost, p 0.001) against R7 on v7.
  - **Cables: 35 / 28, the most of any student on seed 85** (R7 on v7 29 / 16, on v8 32 / 22, R14 26 / 17). Against
    R14 s85: 12 saved / 21 lost (`measured`) and 11 / 22 (`off`, p 0.08). Room against R14: 15 / 27 (p 0.09) and
    14 / 29 (p 0.03). Only 10 of the 35 cable falls have a reaction running at the end.
  - Route: 3 falls on each chain (R7 1, R14 0).
- **Section 28's gate, seed 85: wander 5 ≤ 6 met; room sum 43 < 42 missed** (cables).
- Exploration: path 3.51 m, 9.4 cells; 27 % of wander time in a reaction; 2.64 fires per episode, 2.25 of them range
  fires. Touches the world in 72 of 128 wander episodes, 67 stay up.
- Open floor, 64 seeds: `line_1m` 0 falls on both chains. The probe has 2 falls at 0.12 m/s `measured`
  (0.96 / 1.28 / 1.29 m) and 0 `off`.
- Kicks (of 32, `measured`): 6 / 6 / 6 (R14 s85 5 / 5 / 6). Teacher: 351 steps at 303M (306–392), 5.29 per step;
  walking falls 3 / 3.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r15_labc_s1 (teacher) | off | 0 (8) | 0 (8) | 3 (5) | 3 | 21 | 1.07 / 1.33 / 1.33 (0/0/0) | 2.7 / 1.3 / 4.2° | **PASS** | **yes** |
| r15_labc_s1 (teacher) | measured | 0 (8) | 0 (8) | 3 (3) | 3 | 19 | 1.02 / 1.30 / 1.31 (0/0/0) | 3.2 / 1.6 / 4.4° | **PASS** | **yes** |
| r15_labc_s1 d0 | off | 0 (8) | 0 (8) | 4 (4) | 4 | 20 | 1.08 / 1.33 / 1.32 (0/0/0) | 2.5 / 0.9 / 4.2° | **PASS** | **yes** |
| r15_labc_s1 d0 | measured | 0 (8) | 0 (8) | 3 (5) | 3 | 21 | 1.01 / 1.31 / 1.32 (0/0/0) | 2.8 / 1.2 / 4.2° | **PASS** | **yes** |
| **r15_labc_s1 d1** | off | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.09 / 1.32 / 1.32 (0/0/0) | 2.6 / 1.1 / 4.4° | **PASS** | **yes** |
| **r15_labc_s1 d1** | **measured** | 0 (8) | 0 (8) | 3 (5) | **3** | 21 | 1.06 / 1.30 / 1.30 (0/0/0) | 3.0 / 1.3 / 4.4° | **PASS** | **yes** |
| r15_labc_s1 d2 | off | 0 (8) | 0 (8) | 3 (4) | 3 | 20 | 1.06 / 1.34 / 1.33 (0/0/0) | 2.6 / 1.0 / 4.0° | **PASS** | **yes** |
| r15_labc_s1 d2 | measured | 0 (8) | 0 (8) | 3 (5) | 3 | 21 | 1.05 / 1.30 / 1.31 (0/0/0) | 3.0 / 1.4 / 4.1° | **PASS** | **yes** |

(The three tie under `measured`; d1 has the fewest `off` falls.)

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | path m | area | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R15 s85 d1** | measured | 5 | 3 | 35 | **43** | 2.64: 2.25 + 0.39 | 0.266 | 3.51 | 9.4 | 72 / 67 | 10 of 35 |
| R14 s85 d0 | measured | 5 | 0 | 26 | 31 | 2.55: 2.12 + 0.43 | 0.251 | 3.58 | 9.9 | 71 / 66 | 5 of 26 |
| R7 s85 d2 on v7 | measured | 12 | 1 | 29 | 42 | 1.75: 0 + 1.75 | 0.151 | 3.46 | 9.7 | 109 / 97 | 4 of 29 |
| R7 s85 d2 on v8 | measured | 1 | 1 | 32 | 34 | 2.51: 1.91 + 0.59 | 0.238 | 3.58 | 9.7 | 67 / 66 | 10 of 32 |
| **R15 s85 d1** | off | 5 | 3 | 28 | **36** | 2.83: 2.16 + 0.66 | 0.265 | 3.64 | 9.4 | 79 / 74 | 6 of 28 |
| R14 s85 d0 | off | 4 | 0 | 17 | 21 | 2.38: 2.02 + 0.35 | 0.242 | 3.78 | 10.0 | 72 / 68 | 4 of 17 |

**Verdict, R15 seed 85: passes section 19's gate with every student, but fails section 28's room term** (43 against
< 42; wander 5 met). On this seed the arm that observes the range is worse than R14 by 12 / 15 room falls per 128
seeds (p 0.09 / 0.03), almost all on the cables: the reverse of seed 84 (30.3).

### 30.6 R14 seed 86 (`robot_v9_walk_r14_labc_s2`; graded 18:37–18:53)

**Checks.** As in 30.2 (v8, obs 165). The zero action is identical to `z8_r7_labc` on both chains.

**Answer.**
- **The 8-seed grade:** walking falls 7 → 3 of 192 (`off` → `measured`), all in `lab_cables`. No wander, route or
  open-floor fall. All 31 touching wander episodes stay up.
- **Section 19's gate on v8: all five terms for all three students under `measured`.** b1r 3 / 3 and 3 / 3. Beats
  the zero-action v8 3 / 3 under `measured` and 2 / 3 under `off` (d0: 1.23 m at 0.18 m/s against 1.28). Lean
  0.9–1.4° (707 3.6–3.9°). 707 never falls on the open floor. Drift 6.9 / 4.3 / 4.7°/m.
- **The best student (d1) on 128 seeds, `measured`: 8 / 1 / 26 = 35 of 384.** R7 s86 d1 has 36 on v7 and 30 on v8.
  Under `off`: 7 / 1 / 25 = 33 (R7 29 / 31).
  - Wander: 15 → 8 against R7 on v7 (13 saved / 6 lost) under `measured`, 14 → 7 under `off`. Against R7 on v8 it
    is worse (3 → 8, 2 / 7; 5 → 7).
  - Cables: 21 → 26 against R7 on v7 (12 / 17) and 27 → 26 against R7 on v8 under `measured`; 15 → 25 (12 / 22) and
    26 → 25 under `off`.
- **Section 28's gate, seed 86: wander 8 ≤ 7 missed (by 1); room sum 35 < 36 met (by 1).**
- Exploration: path 3.67 m, 9.9 cells; 26 % of wander time in a reaction; 2.49 fires per episode, 2.01 of them range
  fires. Touches the world in 76 of 128 wander episodes, 68 stay up.
- Open floor, 64 seeds: `line_1m` 0 falls on both chains. The probe has 1 fall at 0.12 m/s `measured`
  (1.02 / 1.33 / 1.33 m) and 0 `off`.
- **Kicks** (of 32, `measured`): 9 / 8 / 8, the weakest of the arms (seeds 84 / 85: 4–6). Teacher: 338 steps at
  303M (300–375), 5.37 per step; walking falls 3 / 1.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r14_labc_s2 (teacher) | off | 0 (8) | 0 (8) | 3 (4) | 3 | 20 | 1.08 / 1.36 / 1.35 (0/0/0) | 1.9 / 0.6 / 3.4° | **PASS** | **yes** |
| r14_labc_s2 (teacher) | measured | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.05 / 1.33 / 1.36 (0/0/0) | 2.0 / 0.6 / 3.5° | **PASS** | **yes** |
| r14_labc_s2 d0 | off | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.06 / 1.23 / 1.34 (0/0/0) | 2.0 / 0.6 / 3.6° | **PASS** | no: travel |
| r14_labc_s2 d0 | measured | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.08 / 1.23 / 1.35 (0/0/0) | 2.3 / 0.8 / 3.9° | **PASS** | **yes** |
| r14_labc_s2 d1 | off | 0 (8) | 0 (8) | 3 (4) | 3 | 20 | 1.07 / 1.34 / 1.34 (0/0/0) | 2.1 / 0.8 / 3.7° | **PASS** | **yes** |
| **r14_labc_s2 d1** | **measured** | 0 (8) | 0 (8) | 0 (6) | **0** | **22** | 1.08 / 1.33 / 1.35 (0/0/0) | 2.4 / 1.2 / 3.9° | **PASS** | **yes** |
| r14_labc_s2 d2 | off | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.09 / 1.32 / 1.35 (0/0/0) | 2.0 / 0.6 / 3.6° | **PASS** | **yes** |
| r14_labc_s2 d2 | measured | 0 (8) | 0 (8) | 2 (4) | 2 | 20 | 1.08 / 1.35 / 1.35 (0/0/0) | 2.3 / 0.7 / 3.8° | **PASS** | **yes** |

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | path m | area | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R14 s86 d1** | measured | 8 | 1 | 26 | **35** | 2.49: 2.01 + 0.48 | 0.261 | 3.67 | 9.9 | 76 / 68 | 7 of 26 |
| R7 s86 d1 on v7 | measured | 15 | 0 | 21 | 36 | 1.72: 0 + 1.72 | 0.154 | 3.69 | 10.2 | 112 / 97 | 3 of 21 |
| R7 s86 d1 on v8 | measured | 3 | 0 | 27 | 30 | 2.63: 2.06 + 0.57 | 0.255 | 3.77 | 9.9 | 81 / 78 | 9 of 27 |
| **R14 s86 d1** | off | 7 | 1 | 25 | **33** | 2.44: 1.87 + 0.57 | 0.245 | 3.97 | 10.2 | 75 / 68 | 10 of 25 |
| R7 s86 d1 on v7 | off | 14 | 0 | 15 | 29 | 1.70: 0 + 1.70 | 0.152 | 3.81 | 10.3 | 107 / 93 | 1 of 15 |
| R7 s86 d1 on v8 | off | 5 | 0 | 26 | 31 | 2.38: 2.07 + 0.31 | 0.246 | 3.93 | 10.1 | 73 / 68 | 10 of 26 |

**Verdict, R14 seed 86: passes section 19's gate with every student. Of section 28's gate it meets the room term by 1
and misses the wander term by 1.** Against R7's student on v8, which needs no retraining, it is no better (35 against
30 `measured`, 33 against 31 `off`).

### 30.7 R15 seed 86 (`robot_v9_walk_r15_labc_s2`; graded 19:31–19:46)

**Checks.** As in 30.3. Obs 168 = the policies' input. The range term and the Driver-fed frame are right on every tick
for every run and chain. The zero action is identical to `z8_r7_labc`.

**Answer.**
- **The 8-seed grade:** walking falls 2 → 7 of 192 (`off` → `measured`): 6 in `lab_cables`, 1 in `lab_route` (d1).
  No wander or open-floor fall. All 31 touching wander episodes stay up.
- **Section 19's gate on v8: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3; beats
  the zero-action v8 3 / 3 and 3 / 3 (in range 1.02–1.06 / 1.28–1.32 / 1.28–1.32 m); lean 1.0–1.3° (707 4.0–4.7°);
  707 never falls on the open floor; drift 7.5 / 5.8 / 5.6°/m.
- **The best student (d2) on 128 seeds, `measured`: 3 / 3 / 27 = 33 of 384.** R7 s86 d1 has 36 on v7 and 30 on v8;
  R14 s86 d1 has 35. Under `off`: 3 / 0 / 20 = **23** (R7 29 / 31, R14 33).
  - Wander: 15 → 3 (15 saved / 3 lost, p 0.008) and 14 → 3 (13 / 2, p 0.007) against R7 on v7; level with R7 on v8
    (3 → 3, 5 → 3).
  - Cables: 21 → 27 against R7 on v7 and 27 → 27 against R7 on v8 under `measured`; 15 → 20 and 26 → 20 under `off`.
    Only 4 of the 27 cable falls have a reaction running at the end (R7 on v8 9 of 27).
  - Against R14 s86: 35 → 33 (22 / 20) `measured`, 33 → 23 (27 / 17, p 0.17) `off`.
- **Section 28's gate, seed 86: wander 3 ≤ 7 met; room sum 33 < 36 met.**
- Exploration: path 3.45 m, 9.5 cells; 26 % of wander time in a reaction; 2.78 fires per episode, 2.25 of them range
  fires. Touches the world in 67 of 128 wander episodes, 64 stay up.
- Open floor, 64 seeds: `line_1m` 0 falls on both chains. The probe has 1 fall at 0.12 m/s `measured`
  (0.96 / 1.27 / 1.26 m) and 0 `off`.
- Kicks (of 32, `measured`): 4 / 4 / 5 (R14 s86 9 / 8 / 8). Teacher: 345 steps at 303M (310–389), 5.38 per step;
  walking falls 0 / 2.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r15_labc_s2 (teacher) | off | 0 (8) | 0 (8) | 0 (6) | 0 | 22 | 1.02 / 1.29 / 1.30 (0/0/0) | 2.5 / 1.1 / 4.5° | **PASS** | **yes** |
| r15_labc_s2 (teacher) | measured | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.01 / 1.28 / 1.29 (0/0/0) | 2.7 / 1.2 / 4.4° | **PASS** | **yes** |
| r15_labc_s2 d0 | off | 0 (8) | 0 (8) | 1 (6) | 1 | 22 | 1.06 / 1.32 / 1.32 (0/0/0) | 2.7 / 1.4 / 4.7° | **PASS** | **yes** |
| r15_labc_s2 d0 | measured | 0 (8) | 0 (8) | 4 (3) | 4 | 19 | 1.02 / 1.28 / 1.28 (0/0/0) | 2.6 / 1.4 / 4.3° | **PASS** | **yes** |
| r15_labc_s2 d1 | off | 0 (8) | 0 (8) | 1 (5) | 1 | 21 | 1.06 / 1.32 / 1.31 (0/0/0) | 2.8 / 1.3 / 4.6° | **PASS** | **yes** |
| r15_labc_s2 d1 | measured | 0 (8) | 1 (7) | 1 (6) | 2 | 21 | 1.03 / 1.29 / 1.29 (0/0/0) | 2.6 / 1.2 / 4.0° | **PASS** | **yes** |
| r15_labc_s2 d2 | off | 0 (8) | 0 (8) | 0 (7) | 0 | 23 | 1.06 / 1.31 / 1.31 (0/0/0) | 2.7 / 1.2 / 4.6° | **PASS** | **yes** |
| **r15_labc_s2 d2** | **measured** | 0 (8) | 0 (8) | 1 (6) | **1** | **22** | 1.03 / 1.28 / 1.28 (0/0/0) | 2.7 / 1.3 / 4.4° | **PASS** | **yes** |

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | path m | area | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R15 s86 d2** | measured | 3 | 3 | 27 | **33** | 2.78: 2.25 + 0.53 | 0.261 | 3.45 | 9.5 | 67 / 64 | 4 of 27 |
| R14 s86 d1 | measured | 8 | 1 | 26 | 35 | 2.49: 2.01 + 0.48 | 0.261 | 3.67 | 9.9 | 76 / 68 | 7 of 26 |
| R7 s86 d1 on v7 | measured | 15 | 0 | 21 | 36 | 1.72: 0 + 1.72 | 0.154 | 3.69 | 10.2 | 112 / 97 | 3 of 21 |
| R7 s86 d1 on v8 | measured | 3 | 0 | 27 | 30 | 2.63: 2.06 + 0.57 | 0.255 | 3.77 | 9.9 | 81 / 78 | 9 of 27 |
| **R15 s86 d2** | off | 3 | 0 | 20 | **23** | 2.87: 2.20 + 0.66 | 0.266 | 3.64 | 9.9 | 69 / 66 | 5 of 20 |
| R14 s86 d1 | off | 7 | 1 | 25 | 33 | 2.44: 1.87 + 0.57 | 0.245 | 3.97 | 10.2 | 75 / 68 | 10 of 25 |

**Verdict, R15 seed 86: passes section 19's gate with every student and both terms of section 28's gate** (wander 3,
room 33 against < 36). It ties R7's student on v8 under `measured` (33 against 30, 16 saved / 19 lost) and beats it
under `off` (23 against 31, 19 / 11).

### 30.8 R14 and R15: arm verdicts (all six families on v8, and their best students on v9)

**Section 19's gate, per term, of 9 students per arm** (three seeds × three distils; `measured` unless both chains
are given; the per-student table is `/tmp/v9rg/gate_all.txt`):

| term | R14 | R15 |
|---|---|---|
| b1r gate, `off` / `measured` | 9 / 9 | 9 / 9 |
| beats the zero-action v8, `off` / `measured` | 6 / 9 | 9 / 9 |
| lean ≤ 3° (`line_1m` median) | 9 (0.9–1.4°) | 9 (1.0–1.3°) |
| seed 707 open-floor falls ≤ 1 of 3 per card | 9 (no 707 open-floor fall) | 9 (none) |
| drift ≤ 15°/m (16 seeds) | 9 (4.3–9.9) | 9 (4.3–9.8) |
| **all five** | **9** | **9** |
| walking falls on the 8 seeds, of 576 (`off` → `measured`) | 16 → 11 (all in `lab_cables`) | 13 → 19 (18 `lab_cables`, 1 `lab_route`) |

Both arms pass section 19's gate with every student. None of their 18 students falls in the wander or on the open
floor in the 8-seed grade. R14's three `off` misses of "beats ref" are travel 1.23–1.27 m against 1.28 at 0.18 or
0.24 m/s, as R7 had on v6 and v7.

**Section 28's gate, per seed** (best student, 128 seeds, `measured`):

| seed | R7 on v7 (wander / room) | gate: wander ≤ / room < | R14 best: wander / room | R14 | R15 best: wander / room | R15 |
|---|---|---|---|---|---|---|
| 84 | 13 / 32 | 6 / 32 | d2: 4 / 33 | **no** (room) | d2: 0 / 19 | **yes** |
| 85 | 12 / 42 | 6 / 42 | d0: 5 / 31 | **yes** | d1: 5 / 43 | **no** (room) |
| 86 | 15 / 36 | 7 / 36 | d1: 8 / 35 | **no** (wander) | d2: 3 / 33 | **yes** |
| | | | | **1 of 3** | | **2 of 3** |

Neither arm passes on all three seeds. Every miss is by 1–2 falls, except R15 seed 85 (cables 35).

**The room, 128 seeds per scenario, every best student on its own controller and on v9** (wander / route / cables
= room sum, of 384 per seed; R14 and R15 on v9 = the same student with `walk_ref` `analytic9`, not retrained):

| seed | chain | R7 on v7 | R7 on v8 | R7 on v9 | R14 on v8 | R14 on v9 | R15 on v8 | R15 on v9 |
|---|---|---|---|---|---|---|---|---|
| 84 | measured | 13 / 0 / 19 = **32** | 4 / 0 / 26 = **30** | 6 / 0 / 19 = **25** | 4 / 1 / 28 = **33** | 5 / 1 / 22 = **28** | 0 / 1 / 18 = **19** | 4 / 1 / 17 = **22** |
| 84 | off | 15 / 0 / 15 = **30** | 6 / 0 / 17 = **23** | 7 / 0 / 14 = **21** | 2 / 0 / 24 = **26** | 4 / 0 / 19 = **23** | 4 / 2 / 18 = **24** | 7 / 2 / 16 = **25** |
| 85 | measured | 12 / 1 / 29 = **42** | 1 / 1 / 32 = **34** | 4 / 1 / 29 = **34** | 5 / 0 / 26 = **31** | 3 / 0 / 22 = **25** | 5 / 3 / 35 = **43** | 5 / 3 / 30 = **38** |
| 85 | off | 21 / 1 / 16 = **38** | 7 / 1 / 22 = **30** | 10 / 1 / 15 = **26** | 4 / 0 / 17 = **21** | 10 / 0 / 14 = **24** | 5 / 3 / 28 = **36** | 7 / 3 / 21 = **31** |
| 86 | measured | 15 / 0 / 21 = **36** | 3 / 0 / 27 = **30** | 4 / 0 / 23 = **27** | 8 / 1 / 26 = **35** | 15 / 1 / 22 = **38** | 3 / 3 / 27 = **33** | 2 / 3 / 26 = **31** |
| 86 | off | 14 / 0 / 15 = **29** | 5 / 0 / 26 = **31** | 5 / 0 / 17 = **22** | 7 / 1 / 25 = **33** | 8 / 1 / 24 = **33** | 3 / 0 / 20 = **23** | 7 / 0 / 16 = **23** |
| **all** | **measured** | 40 / 1 / 69 = **110** | 8 / 1 / 85 = **94** | 14 / 1 / 71 = **86** | 17 / 2 / 80 = **99** | 23 / 2 / 66 = **91** | 8 / 7 / 80 = **95** | 11 / 7 / 73 = **91** |
| **all** | **off** | 50 / 1 / 46 = **97** | 18 / 1 / 65 = **84** | 22 / 1 / 46 = **69** | 13 / 1 / 66 = **80** | 22 / 1 / 57 = **80** | 12 / 5 / 66 = **83** | 21 / 5 / 53 = **79** |

**Pooled over the three seeds** (saved / lost of the 1152 room episodes; two-sided sign test):

| comparison | `measured`: room | wander | cables | `off`: room | wander | cables |
|---|---|---|---|---|---|---|
| R14 vs R7 on v7 | 110 → 99, 78 / 67, p 0.41 | 40 → 17, 36 / 13, p 0.001 | 69 → 80, 41 / 52 | 97 → 80, 73 / 56, p 0.16 | 50 → 13, 42 / 5 | 46 → 66, 30 / 50, p 0.03 |
| R14 vs R7 on v8 | 94 → 99, 58 / 63, p 0.72 | 8 → 17, 6 / 15, p 0.08 | 85 → 80, 51 / 46 | 84 → 80, 55 / 51 | 18 → 13 | 65 → 66 |
| R14 vs R7 on v9 | 86 → 99, 53 / 66, p 0.27 | 14 → 17 | 71 → 80 | 69 → 80, 47 / 58, p 0.33 | 22 → 13, p 0.09 | 46 → 66, p 0.03 |
| R15 vs R7 on v7 | 110 → 95, 79 / 64, p 0.24 | 40 → 8, 39 / 7, p < 10⁻⁵ | 69 → 80, 39 / 50 | 97 → 83, 76 / 62, p 0.27 | 50 → 12, 45 / 7 | 46 → 66, 30 / 50, p 0.03 |
| R15 vs R7 on v8 | 94 → 95, 59 / 60, p 1.0 | 8 → 8 | 85 → 80 | 84 → 83, 55 / 54 | 18 → 12 | 65 → 66 |
| R15 vs R7 on v9 | 86 → 95, 52 / 61, p 0.45 | 14 → 8 | 71 → 80 | 69 → 83, 50 / 64, p 0.22 | 22 → 12, p 0.08 | 46 → 66, p 0.04 |
| **R15 vs R14** | 99 → 95, 63 / 59, p 0.79 | 17 → 8, 13 / 4, p 0.049 | 80 → 80, 49 / 49 | 80 → 83, 58 / 61, p 0.85 | 13 → 12 | 66 → 66, 47 / 47 |

**R14 against R7's students on v8 without retraining: training with the sensor does not recover the cable cost.**
- Over three seeds the room is 94 → 99 under `measured` (58 saved / 63 lost) and 84 → 80 under `off` (55 / 51): no
  difference.
- The cables stay where v8 put them: 85 → 80 and 65 → 66, against 69 and 46 for R7 on v7. R14 keeps v8's wander gain
  over v7 (40 → 17 and 50 → 13).
- One difference is real: fewer of R14's cable falls come with a reaction running at the end (5 + 7 + 11 = 23 of 80
  `measured`, against R7 on v8's 13 + 10 + 9 = 32 of 85). It falls on the cables as often, just less often
  mid-reaction.
- Retraining with v8's reaction in the training distribution taught the residual nothing the cable route needs.
- **Section 29's v9, with no retraining at all, beats it:** R7's three students on v9 total 86 / 69, against R14's
  99 / 80 on v8.

**R15 against R14: observing the range does not help on balance.**
- Room 99 → 95 (`measured`, 63 / 59) and 80 → 83 (`off`, 58 / 61). Cables 80 → 80 and 66 → 66, with 49 / 49 and
  47 / 47 seed for seed.
- The one significant term is the wander under `measured`: 17 → 8 (13 / 4, p 0.049), but not under `off`
  (13 → 12). Route falls rise from 2 to 7 (`measured`) and 1 to 5 (`off`): R15's seed-85 and -86 students fall
  3 times each in `lab_route`, where no R14 or R7 student falls more than once.
- The seed spread is large. Seed 84's R15 is the best student of either arm (19 `measured`). Seed 85's is the worst
  (43, cables 35).
- **How it walks near walls.** No earlier turning: approaches below 0.6 m per wander episode are 7.1–8.0 (R14
  7.2–8.0), and 13–16 % of them end in a fire either way. Fires per wander episode are 2.64–2.91 (R14 2.46–2.55),
  so R15 reacts *more*, not less. The share of wander time in a reaction is 26–27 % (R14 25–26 %). On seeds 85 and
  86 R15 walks slightly slower at 0.35–0.5 m from a wall (0.051–0.054 m/s, R14 0.059). It touches the world in 203
  of 384 wander episodes, 195 of them staying up (96 %); R14 touches in 217, 200 staying up (92 %). R7 on v8 touched
  210, 202 staying up.
- The range term in the observation changes neither how often the controller has to react nor where.

**On v9, not retrained:**
- R14's best students total 91 / 80 (v8: 99 / 80). R15's total 91 / 79 (v8: 95 / 83). R7's students on v9 total
  86 / 69. So v9's cable fix carries over to the R14 students (cables 80 → 66 `measured`), but they end no better
  than R7's on v9.
- R15 on v9 gains less (95 → 91), since its seed-84 student already walked the cables on v8.

**Sensor sensitivity of the best R14 and R15 students** (on v8, their training controller; `lab_wander` under
`measured`, 128 seeds; the sensor absent = every reading at the 2 m maximum (dropout 1), so v8 never range-fires
and R15's observation term reads 2 m throughout):

| sensor | R14 s85 d0 (best R14) | R14 s84 d2 | R15 s84 d2 (best R15) |
|---|---|---|---|
| defaults (noise 5 mm + 1 %, tilt DR ±2°, bias DR ±10 mm) | 5 | 4 | 0 |
| noise ×2 (10 mm + 2 %) | 5 | 6 | 3 |
| dropout 10 % | 4 | 4 | 5 |
| tilt error U(±5°) per episode | 5 | 4 | 3 |
| bias +25 mm (reads long) | 4 | 4 | 2 |
| bias −25 mm (reads short) | 4 | 5 | 4 |
| **absent / failed** | **14** | **13** | **10** |
| its seed's R7 student on v7 / v8 | 12 / 1 | 13 / 4 | 13 / 4 |

| sensor absent: room (w / r / c = sum) | `measured` | `off` | its seed's R7 student on v7 (`measured` / `off`) |
|---|---|---|---|
| R14 s85 d0 | 14 / 0 / 21 = **35** | 17 / 0 / 14 = **31** | 42 / 38 |
| R14 s84 d2 | 13 / 1 / 21 = **35** | 14 / 0 / 20 = **34** | 32 / 30 |
| R15 s84 d2 | 10 / 1 / 11 = **22** | 17 / 2 / 12 = **31** | 32 / 30 |

- **Sensor error within the tested range costs at most 2 wander falls for R14** (4–6 against 4–5). For R15 it costs
  up to 5: 2–5 against 0, still within R7 on v8's level (4).
- **With the sensor failed, every student degrades gracefully to v7 level.** The wander falls return to the R7
  student's on v7 (10–14 against 12–13). The room sums are 35 / 31, 35 / 34 and 22 / 31, against 42 / 38, 32 / 30
  and 32 / 30 for their R7 students on v7. Without the reaction's back-offs the cables even improve (R15 s84 d2:
  18 → 11 `measured`). R15 does not misbehave when its observation term is stuck at 2 m; it acts like a v7 walker.
- The v9 sensitivity (0.25 m, less margin) is in 30.12.

**Verdict on R14 and R15.**
- Both arms pass section 19's gate with all 9 students.
- Section 28's gate passes on 1 of 3 seeds for R14 and 2 of 3 for R15; every miss is narrow except R15 seed 85.
- Over three seeds both arms end where R7's students end on v8 without retraining (99 and 95 against 94 under
  `measured`; 80 and 83 against 84 under `off`).
- **Neither retraining with the sensor (R14) nor observing it (R15) recovers v8's cable cost.** Section 29's v9 does,
  with no retraining (86 / 69).
- On v8, observing the range halves the wander falls under `measured` (17 → 8, p 0.05) and changes nothing else
  measurable.

### 30.9 R16 seed 84 (`robot_v9_walk_r16_labc`, R14's line on v9; graded 20:29–20:44)

**Checks.** The referee builds v9 from all four configs on both chains: walk_ref `analytic9`, K `v7` and `v8`,
`rg_x` 0.25, the sensor at its defaults, obs 165 = the policies' input, `obs_range` off. The zero action on the
teacher's config (`z9_r16_labc`) is identical seed for seed to section 29's `z9_r7_labc` on all nine cards and both
chains. Its probe is 1.01 / 1.28 / 1.28 m `off` and 0.85 / 1.16 / 1.16 m `measured` (= v7). "Beats ref" is graded
against the zero-action v9 (`REFSET=v9`), whose open-floor travel equals v7's and v8's (29.7).

**Answer.**
- **The 8-seed grade:** walking falls 3 → 3 of 192 (`off` → `measured`): 2 `lab_wander` episodes (d0 `off`, and d1
  `measured` after an arm touch), the rest in `lab_cables`. The best student (d2) passes all 24 room episodes under
  `measured`.
- **Section 19's gate on v9: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3; beats
  the zero-action v9 3 / 3 and 3 / 3 (in range 1.05–1.08 / 1.32–1.35 / 1.33–1.36 m); lean 1.1–1.5° (707 2.5–2.9°,
  the lowest of any arm); 707 never falls on the open floor; drift 6.3 / 7.9 / 5.1°/m.
- **The best student (d2) on 128 seeds, `measured`: 10 / 1 / 24 = 35 of 384.** R7 s84 d1 has 32 on v7, 30 on v8 and
  **25 on v9**; R14 s84 d2 has 33 on v8 and 28 on v9. Under `off`: 10 / 2 / 17 = 29 (R7 30 / 23 / 21, R14 26 / 23).
  - **Wander: 10 falls, more than any sensor student on seed 84** (R7 on v9 6, R14 4). Against R7 on v9: 4 saved / 8
    lost. 84 of its 94 touching wander episodes stay up (R7 on v9 88 of 94). Only 2 of the 10 wander falls have a
    reaction running.
  - Cables: 24 (`measured`) against R7 on v9's 19 (10 / 15) and R14 on v8's 28; 17 (`off`) against 14 and 24.
  - Room against R7 on v9: 25 → 35 (14 / 24, p 0.14) `measured`, 21 → 29 (16 / 24) `off`.
- **R16's gate (29.8), seed 84: room 35 < 32 (R7 on v7) missed, 35 < 33 (R14 on v8) missed.** Section 28's form:
  wander 10 ≤ 6 missed. `line_1m` 0 falls on both chains and the probe 0 falls (0.99 / 1.31 / 1.32 m `measured`), so
  the open-floor term is met.
- Exploration: path 3.74 m, 10.3 cells per wander episode (the most of any arm); 19 % of wander time in a reaction;
  2.58 fires per episode, 1.56 of them range fires (R7 on v9 2.35, 1.57).
- Kicks (of 32, `measured`): 5 / 4 / 4. Teacher: 336 steps at 303M (296–361), 5.43 per step; walking falls 2 / 2.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r16_labc (teacher) | off | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 1.08 / 1.34 / 1.34 (0/0/0) | 1.6 / 0.6 / 2.8° | **PASS** | **yes** |
| r16_labc (teacher) | measured | 1 (7) | 0 (8) | 1 (7) | 2 | 22 | 1.05 / 1.33 / 1.33 (0/0/0) | 1.7 / 0.8 / 2.8° | **PASS** | **yes** |
| r16_labc d0 | off | 1 (7) | 0 (8) | 0 (7) | 1 | 22 | 1.07 / 1.33 / 1.34 (0/0/0) | 1.3 / 0.6 / 2.5° | **PASS** | **yes** |
| r16_labc d0 | measured | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.05 / 1.32 / 1.33 (0/0/0) | 1.7 / 0.7 / 2.6° | **PASS** | **yes** |
| r16_labc d1 | off | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.08 / 1.35 / 1.36 (0/0/0) | 1.4 / 0.8 / 2.7° | **PASS** | **yes** |
| r16_labc d1 | measured | 2 (6) | 0 (8) | 0 (8) | 2 | 22 | 1.06 / 1.34 / 1.34 (0/0/0) | 1.7 / 0.7 / 2.8° | **PASS** | **yes** |
| r16_labc d2 | off | 1 (7) | 0 (8) | 0 (8) | 1 | 23 | 1.08 / 1.35 / 1.35 (0/0/0) | 1.5 / 0.7 / 2.9° | **PASS** | **yes** |
| **r16_labc d2** | **measured** | 0 (8) | 0 (8) | 0 (8) | **0** | **24** | 1.06 / 1.33 / 1.34 (0/0/0) | 1.7 / 0.8 / 2.9° | **PASS** | **yes** |

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | path m | area | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **R16 s84 d2 (v9)** | measured | 10 | 1 | 24 | **35** | 2.58: 1.56 + 1.02 | 0.192 | 3.74 | 10.3 | 94 / 84 | 4 of 24 |
| R7 s84 d1 on v9 | measured | 6 | 0 | 19 | 25 | 2.35: 1.57 + 0.78 | 0.179 | 3.46 | 9.7 | 94 / 88 | 6 of 19 |
| R14 s84 d2 on v8 | measured | 4 | 1 | 28 | 33 | 2.46: 2.13 + 0.33 | 0.257 | 3.54 | 9.6 | 70 / 66 | 11 of 28 |
| R14 s84 d2 on v9 | measured | 5 | 1 | 22 | 28 | 2.98: 1.60 + 1.38 | 0.207 | 3.54 | 9.8 | 92 / 87 | 1 of 22 |
| **R16 s84 d2 (v9)** | off | 10 | 2 | 17 | **29** | 2.70: 1.64 + 1.05 | 0.195 | 3.95 | 10.9 | 95 / 85 | 1 of 17 |
| R7 s84 d1 on v9 | off | 7 | 0 | 14 | 21 | 2.45: 1.45 + 1.00 | 0.184 | 3.53 | 9.8 | 95 / 88 | 1 of 14 |

**Verdict, R16 seed 84: passes section 19's gate on v9 with every student, and has the cleanest 8-seed grade of any
family. It fails R16's 128-seed gate** (35 against R7 on v7's 32 and R14's 33). The same seed's R7 student on v9,
not retrained, does better (25 / 21 against 35 / 29). The miss is mostly wander falls after touching the world.

### 30.10 R16 seed 85 (`robot_v9_walk_r16_labc_s1`; graded 22:25–22:42; teacher trained on 2/3 of its steps)

**The teacher is short of the line.** The night queue capped its `--steps 300000000` at 202620000 to fit the night
window (`night/night.log`: "capped --steps 300000000 -> 202620000 for 1222000137-robot_v9_walk_r16_labc_s1"). It
stopped at 209M steps against 303M for every other teacher in this section. Its three distils inherit the shortfall.
This seed is therefore not a clean test of R16's line.

**Checks.** v9 from all four configs on both chains (`rg_x` 0.25, obs 165). The zero action is identical to
`z9_r7_labc`.

**Answer.**
- **The 8-seed grade:** walking falls 6 → 4 of 192 (`off` → `measured`). Unlike every other family, 4 of them are on
  the open floor: the teacher and d0 on `line_1m` (`off`), d0 on `push_gauntlet` (`off`), and d1 and d2 on
  `walk_steps_L`. Route has 2 falls (d1, d2 `measured`).
- **Section 19's gate on v9: all five terms for 2 of 3 students under `measured`.** d2 has a seed-707 open-floor fall
  under `measured`. Beats the zero-action v9 under `off` 1 / 3: d0 and d2 travel 1.23–1.25 m against 1.28. Lean
  1.5° (707 4.9–5.5°). Drift 8.6 / 13.7 / 9.6°/m (one of 16 walks falls for d0 and d1; the 707 walks drift 47–103°/m).
- **The best student (d0, `_s128r24`) on 128 seeds, `measured`: 10 / 5 / 27 = 42 of 384** (R7 s85 d2: 42 on v7, 34 on
  v8, 34 on v9; R14 s85 d0: 31 on v8, 25 on v9). Under `off`: 9 / 6 / 30 = **45** (R7 38 / 30 / 26, R14 21 / 24).
  - Against R7 on v9: 24 saved / 32 lost (`measured`), 17 / 36 (`off`, p 0.013). Against R14 s85 on v8: 21 / 32 and
    16 / 40 (p 0.002).
  - Route 5 / 6 falls, the most of any student in this section.
- **R16's gate (29.8), seed 85: room 42 < 42 (R7 on v7) missed and 42 < 31 (R14 on v8) missed. The open-floor term
  is missed too:** `line_1m` has 2 / 3 falls of 64 (the candidate on v7 0), and the probe has 2 / 7 falls of 192.
- Exploration: path 3.53 m, 9.6 cells; 18 % of wander time in a reaction; 2.43 fires per episode, 1.52 of them range
  fires. Touches the world in 89 wander episodes, 79 stay up.
- Kicks (of 32, `measured`): 7 / 7 / 7. Teacher: 364 steps at 209M (297–385), 5.30 per step.

| student | chain | line | steps L / R | push | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| r16_labc_s1 (teacher) | off | 1 | 0 / 0 | 0 | 0 (8) | 0 (7) | 1 (7) | 2 | 22 | 1.04 / 1.33 / 1.28 (0/0/1) | 3.8 / 2.3 / 5.5° | **PASS** | **yes** |
| r16_labc_s1 (teacher) | measured | 0 | 0 / 0 | 0 | 0 (8) | 0 (7) | 1 (7) | 1 | 22 | 1.02 / 1.29 / 1.29 (0/0/0) | 4.0 / 2.6 / 5.5° | **PASS** | **yes** |
| **r16_labc_s1 d0** | off | 1 | 0 / 0 | 1 | 0 (8) | 0 (7) | 2 (5) | 4 | 20 | 1.02 / 1.23 / 1.29 (0/1/0) | 3.2 / 1.8 / 5.0° | **PASS** | no: travel |
| **r16_labc_s1 d0** | **measured** | 0 | 0 / 0 | 0 | 0 (8) | 0 (7) | 0 (8) | **0** | **23** | 0.99 / 1.32 / 1.31 (0/0/0) | 3.4 / 2.2 / 5.1° | **PASS** | **yes** |
| r16_labc_s1 d1 | off | 0 | 1 / 0 | 0 | 0 (8) | 0 (7) | 1 (7) | 2 | 22 | 1.03 / 1.32 / 1.32 (0/0/0) | 3.1 / 1.9 / 4.9° | **PASS** | **yes** |
| r16_labc_s1 d1 | measured | 0 | 0 / 0 | 0 | 0 (8) | 1 (7) | 0 (8) | 1 | 23 | 1.01 / 1.31 / 1.30 (0/0/0) | 3.7 / 2.3 / 5.2° | **PASS** | **yes** |
| r16_labc_s1 d2 | off | 0 | 0 / 0 | 0 | 0 (8) | 0 (7) | 0 (7) | 0 | 22 | 1.03 / 1.31 / 1.25 (0/0/0) | 3.1 / 1.7 / 4.9° | **PASS** | no: travel |
| r16_labc_s1 d2 | measured | 0 | 1 / 0 | 0 | 0 (8) | 1 (7) | 1 (7) | 3 | 22 | 1.01 / 1.30 / 1.30 (0/0/0) | 3.6 / 2.1 / 5.2° | **PASS** | **yes** |

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | wander touched / survived |
|---|---|---|---|---|---|---|---|---|
| **R16 s85 d0 (v9)** | measured | 10 | 5 | 27 | **42** | 2.43: 1.52 + 0.91 | 0.179 | 89 / 79 |
| R7 s85 d2 on v9 | measured | 4 | 1 | 29 | 34 | 2.58: 1.61 + 0.97 | 0.189 | 90 / 86 |
| R14 s85 d0 on v8 / on v9 | measured | 5 / 3 | 0 / 0 | 26 / 22 | 31 / 25 | 2.55 / 2.86 | 0.251 / 0.212 | 71 / 66; 98 / 95 |
| **R16 s85 d0 (v9)** | off | 9 | 6 | 30 | **45** | 2.48: 1.73 + 0.75 | 0.199 | 92 / 83 |
| R7 s85 d2 on v9 | off | 10 | 1 | 15 | 26 | 2.40: 1.55 + 0.84 | 0.190 | 94 / 86 |

**Verdict, R16 seed 85: fails R16's gate on every 128-seed term and on the open floor.** It is the weakest family in
this section. Its teacher was trained on two thirds of the line's steps, so this says more about the cap than about
R16.

### 30.11 R16 seed 86 (`robot_v9_walk_r16_labc_s2`; graded 23:23–23:38)

**Checks.** v9 from all four configs on both chains (`rg_x` 0.25, obs 165). The zero action is identical to
`z9_r7_labc`. The teacher trained its full 303M steps.

**Answer.**
- **The 8-seed grade:** walking falls 4 → 3 of 192 (`off` → `measured`), all in `lab_cables`. No wander, route or
  open-floor fall. All 37 touching wander episodes stay up.
- **Section 19's gate on v9: all five terms for all three students, on both chains.** b1r 3 / 3 and 3 / 3; beats
  the zero-action v9 3 / 3 and 3 / 3 (in range 1.04–1.08 / 1.30–1.34 / 1.30–1.34 m); lean 1.3–1.5° (707
  2.8–3.2°); 707 never falls; drift 7.8 / 10.3 / 7.1°/m.
- **The best student (d0, `_s128r24`) on 128 seeds, `measured`: 8 / 1 / 16 = 25 of 384** (R7 s86 d1: 36 on v7, 30 on
  v8, 27 on v9; R14 s86 d1: 35 on v8, 38 on v9). Under `off`: 8 / 1 / 19 = 28 (R7 29 / 31 / 22, R14 33 / 33).
  - **Cables: 16 under `measured`, the fewest of any student in this section** (R7 on v7 21, on v9 23; R14 26). Only
    2 of the 16 have a reaction running.
  - Wander: 8 (`measured` and `off`), against R7 on v9's 4 / 5.
  - Room against R7 on v7: 27 saved / 16 lost (p 0.13) `measured`, 23 / 22 `off`. Against R7 on v9: 17 / 15 and
    15 / 21. Against R14 s86 on v8: 25 / 15 (p 0.15) and 23 / 18.
- **R16's gate (29.8), seed 86: room 25 < 36 (R7 on v7) met, 25 < 35 (R14 on v8) met. Open floor met:** `line_1m`
  0 falls on both chains, probe 1 fall of 192 `measured` (0.97 / 1.29 / 1.29 m), 0 `off`. Section 28's wander term
  (≤ 7) would be missed by 1.
- Exploration: path 3.72 m, 9.9 cells; 20 % of wander time in a reaction; 3.02 fires per episode, 1.79 of them range
  fires. Touches the world in 102 of 128 wander episodes, 94 stay up.
- Kicks (of 32, `measured`): 5 / 5 / 4. Teacher: 344 steps at 303M (308–390), 5.34 per step.

| student | chain | wander (up) | route (pass) | cables (pass) | walking falls /64 | room passes /24 | in range m (falls) | lean 507 / 607 / 707 | b1r gate | beats ref |
|---|---|---|---|---|---|---|---|---|---|---|
| r16_labc_s2 (teacher) | off | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.07 / 1.34 / 1.34 (0/0/0) | 1.4 / 0.2 / 3.0° | **PASS** | **yes** |
| r16_labc_s2 (teacher) | measured | 0 (8) | 0 (8) | 2 (5) | 2 | 21 | 1.05 / 1.32 / 1.32 (0/0/0) | 1.5 / 0.5 / 3.0° | **PASS** | **yes** |
| r16_labc_s2 d0 | off | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 1.08 / 1.34 / 1.34 (0/0/0) | 1.2 / 0.2 / 2.8° | **PASS** | **yes** |
| **r16_labc_s2 d0** | **measured** | 0 (8) | 0 (8) | 0 (8) | **0** | **24** | 1.05 / 1.32 / 1.31 (0/0/0) | 1.6 / 0.6 / 3.2° | **PASS** | **yes** |
| r16_labc_s2 d1 | off | 0 (8) | 0 (8) | 0 (8) | 0 | 24 | 1.07 / 1.33 / 1.33 (0/0/0) | 1.7 / 0.4 / 3.1° | **PASS** | **yes** |
| r16_labc_s2 d1 | measured | 0 (8) | 0 (8) | 1 (7) | 1 | 23 | 1.04 / 1.31 / 1.30 (0/0/0) | 1.9 / 0.6 / 3.2° | **PASS** | **yes** |
| r16_labc_s2 d2 | off | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 1.07 / 1.33 / 1.33 (0/0/0) | 1.7 / 0.3 / 3.0° | **PASS** | **yes** |
| r16_labc_s2 d2 | measured | 0 (8) | 0 (8) | 2 (6) | 2 | 22 | 1.04 / 1.30 / 1.30 (0/0/0) | 1.9 / 0.6 / 3.1° | **PASS** | **yes** |

| subject | chain | wander | route | cables | room sum | fires / wander ep: range + arm | time in reaction | wander touched / survived | cable falls, reaction running |
|---|---|---|---|---|---|---|---|---|---|
| **R16 s86 d0 (v9)** | measured | 8 | 1 | 16 | **25** | 3.02: 1.79 + 1.23 | 0.196 | 102 / 94 | 2 of 16 |
| R7 s86 d1 on v9 | measured | 4 | 0 | 23 | 27 | 2.52: 1.63 + 0.89 | 0.194 | 100 / 96 | 4 of 23 |
| R14 s86 d1 on v8 | measured | 8 | 1 | 26 | 35 | 2.49: 2.01 + 0.48 | 0.261 | 76 / 68 | 7 of 26 |
| **R16 s86 d0 (v9)** | off | 8 | 1 | 19 | **28** | 2.54: 1.53 + 1.01 | 0.179 | 98 / 91 | 3 of 19 |
| R7 s86 d1 on v9 | off | 5 | 0 | 17 | 22 | 2.76: 1.67 + 1.09 | 0.206 | 94 / 89 | 2 of 17 |

**Verdict, R16 seed 86: passes section 19's gate with every student and R16's gate** (25 against R7 on v7's 36 and R14's
35). It is level with the same seed's R7 student on v9 without retraining (25 / 28 against 27 / 22).

### 30.12 Sensor sensitivity on v9 (trigger 0.25 m)

Section 28.8's sensitivity was measured at v8's 0.35 m trigger. v9 triggers at 0.25 m, which leaves less margin. The
same set was run on v9 (copy dirs `v9s*_`: `walk_ref` `analytic9`, one sensor parameter changed) for three students:
- the deploy candidate R7 s84 d1, which is section 29's recommended configuration, not retrained;
- the best student overall on v9: R15 s84 d2, 22 `measured`;
- the best R16 student: R16 s86 d0, 25 `measured`, trained on v9.

Each gets 128 seeds of `lab_wander` under `measured`, and `lab_cables` under `measured` for the bias and noise
variants (at 0.25 m the trigger distance is what sets the cable cost, 29.3). The sensor absent was run on all three
room scenarios on both chains.

| sensor (v9) | R7 s84 d1 (candidate): wander | cables | R15 s84 d2: wander | cables | R16 s86 d0: wander | cables |
|---|---|---|---|---|---|---|
| defaults | 6 | 19 | 4 | 17 | 8 | 16 |
| noise ×2 (10 mm + 2 %) | 7 | 19 | 2 | 18 | 9 | 17 |
| dropout 10 % | 6 | – | 5 | – | 7 | – |
| tilt error U(±5°) | 6 | – | 3 | – | 5 | – |
| bias +25 mm (reads long: triggers at 0.225 m true) | 7 | 20 | 2 | 14 | 9 | 17 |
| bias −25 mm (reads short: triggers at 0.275 m true) | 6 | 19 | 5 | 19 | 11 | 16 |
| **absent / failed** | **13** | **19** | **10** | **11** | **25** | **15** |
| room with the sensor absent, `measured` / `off` | **32 / 30** (= v7, bit for bit in count) | | **22 / 31** | | **41 / 40** | |
| the same seed's R7 student on v7, room `measured` / `off` | 32 / 30 | | 32 / 30 | | 36 / 29 | |

- **v9 holds its gain across every sensor error tested.**
  - The candidate: wander 6–7 (defaults 6), cables 19–20 (defaults 19).
  - R15 s84 d2: wander 2–5 (4), cables 14–19 (17).
  - R16 s86 d0: wander 5–11 (8), cables 16–17 (16).
  - None of the differences is significant (cables seed for seed: R15 10 / 7, 6 / 8, 6 / 7; R16 0 / 1, 0 / 1, 1 / 1).
- The 0.25 m trigger does not need the margin the 0.35 m one had, at least for errors of this size.
- Bias that reads short moves v9's trigger toward v8's 0.35 m. At −25 mm the cables do not rise (19, 19, 16).
- **With the sensor failed, the candidate on v9 is v7.** Its room with every reading at 2 m equals its v7 room
  exactly (13 / 0 / 19 and 15 / 0 / 15; section 29.2: without a return v9 is v8, and v8 is v7). R15 s84 d2 falls back
  to 22 / 31 (its v9 room with the sensor: 22 / 25).
- **R16 does not degrade gracefully.** With the sensor failed, R16 s86 d0 falls in 25 of 128 wander episodes
  (`measured`) against 15 for the same seed's R7 student on v7 (6 saved / 16 lost, p 0.05). Its room is 41 / 40
  against R7 on v7's 36 / 29 (19 / 24 and 16 / 27, p 0.13 `off`). A policy trained with the range reaction always
  present leans on it; R7's students, which never saw it, cannot.
- Range fires per wander episode for R16 s86 d0 at the defaults: 1.79 of 3.02. senstab30.py's defaults row counts
  them at 0.35 m (2.05); the variant rows use 0.25 m.

### 30.13 R16: arm verdict (three families on v9)

**Section 19's gate on v9, per term, of 9 students** (`measured` unless both chains are given; beats the zero-action
v9, whose open-floor travel equals v7's):

| term | R16 |
|---|---|
| b1r `off` / `measured` | 9 / 9 |
| beats the zero-action v9, `off` / `measured` | 7 / 9 (s85 d0 and d2 travel 1.23–1.25 m < 1.28 `off`) |
| lean ≤ 3° | 9 |
| seed 707 open floor: the student's own / ≤ 1 of 3 per card | 8 / 3 of 3 families (s85 d2 `walk_steps_L`) |
| drift ≤ 15°/m | 9 (5.1–13.7) |
| **all five** | **8 of 9** |
| walking falls of 192, `off` → `measured`, s84 / s85 / s86 | 3 → 3 / 6 → 4 / 4 → 3 |

**R16's gate (29.8): the best student's 128-seed room under `measured` below the same seed's R7 student on v7 AND below
its R14 student on v8. Met for 1 of 3 seeds:**

| seed | R16 best student | room `measured` (w / r / c) | < R7 on v7 | < R14 on v8 | open floor (`line_1m` 64, probe 192) | gate |
|---|---|---|---|---|---|---|
| 84 | d2 | 10 / 1 / 24 = 35 | 32 ✗ | 33 ✗ | 0 / 0 falls | ✗ |
| 85 (teacher at 209M of 303M) | d0 | 10 / 5 / 27 = 42 | 42 ✗ | 31 ✗ | 2 / 2 falls ✗ | ✗ |
| 86 | d0 | 8 / 1 / 16 = 25 | 36 ✓ | 35 ✓ | 0 / 1 falls | **✓** |

Section 28's wander term (≤ 6 / 6 / 7) is missed on all three seeds (10 / 10 / 8).

**R16 against training nothing, room falls of 1152 (three seeds × 384), pooled sign test:**

| comparison | `measured` | `off` |
|---|---|---|
| R7 students on v7 → R16 | 110 → 102 (80 saved / 72 lost, p 0.57) | 97 → 102 (77 / 82, p 0.75) |
| **R7 students on v9 → R16** | **86 → 102** (55 / 71, p 0.18) | **69 → 102** (48 / 81, **p 0.005**) |
| R14 students on v8 → R16 | 99 → 102 (63 / 66, p 0.86) | 80 → 102 (55 / 77, p 0.07) |
| R7 on v9 → R16, seeds 84 and 86 only (s85's teacher capped) | 52 → 60 (31 / 39, p 0.40) | 43 → 57 (31 / 45, p 0.14) |
| R7 on v9 → R16, `lab_wander` | 14 → 28 (10 / 24, **p 0.02**) | 22 → 27 (17 / 22) |
| R7 on v9 → R16, `lab_cables` | 71 → 67 (44 / 40, p 0.74) | 46 → 66 (31 / 51, **p 0.035**) |

- **Training on v9 does not beat using v9 with R7's students untrained, on any seed or chain.** It is worse in total,
  significantly so under `off`. That holds even without the capped seed 85.
- R16 loses wander episodes that R7 on v9 keeps (28 against 14 `measured`). It does not save cables under `off`
  (66 against 46). Its one good seed (86: 16 cable falls `measured`, the fewest of any student) is level with R7 on v9
  overall (25 / 28 against 27 / 22).
- Like R14 (30.8), retraining with the reaction in the loop recovers no part of what the untrained students already
  get from it. The teacher adapts its gait to a controller that turns it away, and the distils do not inherit an
  advantage the controller doesn't already give.
- **R16 leans on the sensor** (30.12): with the sensor failed, R16 s86 d0 is worse than v7 (room 41 / 40 against 36 /
  29), where R7's students fall back to v7 exactly.
- Seed 85 needs a full-length teacher (the night queue capped `robot_v9_walk_r16_labc_s1` at 202.6M of 300M steps)
  to finish R16's line. On seeds 84 and 86 it is already no better than R7 on v9, so I would not spend GPU time on it.
- **Verdict, R16: passes section 19's gate (8 of 9 students), fails its own gate on 2 of 3 seeds. Not recommended:
  R7's students on v9 do as well or better without retraining, and survive a failed sensor.**

### 30.14 Recommendation

**Is a forward range sensor worth fitting? Yes: with controller v9, and no retraining.**

Room falls of 384 episodes per seed (128 seeds × wander / route / cables) for the deploy candidate R7 s84 d1:
- `measured`: v7 32 → v9 **25**, 7 fewer, −22 % (9 saved / 2 lost, p 0.065).
- `off`: v7 30 → v9 **21**, 9 fewer, −30 % (11 / 2, p 0.02).

Over R7's three best students (seeds 84 / 85 / 86):
- `measured`: 110 → 86, 24 fewer: 8 per 128 seeds of the room, −22 % (31 saved / 7 lost, p 0.0001).
- `off`: 97 → 69, 28 fewer: 9.3 per 128 seeds, −29 % (34 / 6, p < 10⁻⁵).

Almost all of the gain is in the wander: 40 → 14 `measured` and 50 → 22 `off`. v9 also beats v8 under `off` (84 → 69,
24 / 9, p 0.01) by not paying v8's cable cost (cables 65 → 46). Every v9 student passes section 19's gate. v9
holds its gain across every sensor error tested (noise ×2, dropout 10 %, tilt ±5°, bias ±25 mm; 30.12). With the
sensor failed, the candidate is exactly v7: the sensor can cost at most what it gains.

Caveat: the sensor model, mount, tilt and noise are still section 28's assumptions; none of it is on the robot.

**Which arm? None of the retrained arms. R7's students on v9, untrained, are the best "arm":**

| configuration (three seeds' best students, 1152 room episodes) | room `measured` | room `off` | section 19 gate (9) | arm gate (3 seeds) |
|---|---|---|---|---|
| R7 on v7 (no sensor) | 110 | 97 | 9 (27.1) | – |
| R7 on v8 (sensor, not retrained) | 94 | 84 | 9 | – |
| **R7 on v9 (sensor, not retrained)** | **86** | **69** | 9 (29.5) | – |
| R14 on v8 / on v9 | 99 / 91 | 80 / 80 | 9 | 1 (section 28) |
| R15 on v8 / on v9 | 95 / 91 | 83 / 79 | 9 | 2 (section 28) |
| R16 on v9 | 102 | 102 | 8 | 1 (29.8) |

- **R14** (train with the v8 reaction) recovers none of v8's cable cost: cables 85 → 80 and 65 → 66 against R7 on v8.
- **R15** (also observe the range) roughly halves wander falls against R14 (17 → 8, p 0.05). It does not turn
  earlier or touch less often. Its seed-to-seed spread is the widest of any arm: room 19 / 43 / 33 `measured`.
- **R16** (train with the v9 reaction) is worse than R7 on v9 in total (86 → 102 `measured`, 69 → 102 `off`, p 0.005),
  and with the sensor failed it falls below v7.
- On v9, R15's students are 86 → 95 against R7's (52 / 61, p 0.45) and R14's 86 → 91.

**The single best policy + controller:**
- **With the sensor: `robot_v9_walk_r7_labc_s128r24d1` on `analytic9`** (25 / 21 of 384). This is section 27's
  deploy candidate. The firmware's observation is unchanged; only the controller gains the range reaction. Section
  29's recommendation stands.
  - `robot_v9_walk_r15_labc_s128r24d2` on v8 has the lowest `measured` room of any student (19).
  - But its `off` room is 24, and against the candidate on v9 it is 22 saved / 16 lost (p 0.42) `measured` and 16 /
    19 `off`.
  - It is the best of 21 student–controller pairs graded on 128 seeds with the sensor. Its arm does not repeat it:
    seed 85's R15 student is the worst on v8, 43.
  - It needs the range term in the firmware's observation.
  - Not recommended over the candidate.
- **Without the sensor: `robot_v9_walk_r7_labc_s128r24d1` on `analytic7`** (32 / 30), section 27's candidate,
  unchanged. It is also what the sensor-fitted robot does when the sensor fails.

## 31. The candidate on the body with #453's screws (2026-12-29)

#453 lengthens screws and adds two: the robot is 3.4 g heavier and its CoM 0.1 mm higher. The walk references are kept as recorded (`tests/walk_ref_pin.py`), so this
asks whether the candidate still walks on the new body. `cf7_r7_labc_s128r24d1` (controller v7), the five cards, 128 seeds, both servo chains, CPU referee: §27's runs on the
old body against the same seeds at 54a1d922 (the stack rebased onto `main`, #453's plant). Falls:

| card | `measured`, old → new | `off`, old → new |
|---|---|---|
| lab_route | 0 → 1 | 0 → 0 |
| lab_wander | 13 → 12 | 15 → 14 |
| lab_cables | 19 → 16 | 15 → 14 |
| push_gauntlet, line_1m | 0 → 0 | 0 → 0 |
| **all, of 640** | **32 → 29** (12 saved, 9 lost) | **30 → 28** (12 saved, 10 lost) |

No change beyond the noise: the seeds that flip go both ways. Code and body changed together, so this also says that the rebase did not change the walk. The firmware port's golden
traces replay with error 0 (`gen_walkref_golden.py check`, `check9`). Not graded again: the other students, and v9 with the range sensor.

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
- **Exploration noise** at brax's initial scale knocks the reference down (14/16; 113 of 128 in §13). Arm R3
  (§13: zero mean, initial std 0.15) is written, not run. In the training env the kicks and the world topple
  the zero-action reference too (60 of 64), which R3 does not change.
- **R1 (§12) fails the gate**, 0 of 9 on both chains. The students converge to the b1 gait (onset lean,
  0.10 m/s, falls on draws 707 and 507).
  - R1f (reference feedback on; one seed, 223M) is 0 of 3, but under `measured` it misses only
    `lab_wander`, on wall contacts.
  - Seed 707 falls in every student of both arms. Why the residual leans at the walk onset is not traced.
- **R1F, R2A, R2B (§14) fail the gate**, 0 of 15 on both chains.
  - R1F's seed-84 gain does not replicate on seeds 85 / 86.
  - R2A (residual 0.08, one seed) meets every card term under `measured` in 3 of 3 students and misses only
    travel at 0.12 m/s. It needs replicates.
  - R2B (training commands ≤ 0.15) falls 139 of 192, and even at 0.15 m/s.
  - Seed 707 falls in all 15 students.
- **The reference is untested on hardware.** The gait clock and the reference would need to run in the
  firmware (§9) before a residual policy can be deployed. The SIL path does not exist.
- **Version 2 (§15) does not pass the gate either.** It misses `lab_wander` as v1 does, on both chains.
  - Walls cannot be told from the gait's own pitch with the IMU and joints under the measured servo chain
    early enough: a halt within ~0.2 s of the contact would pass, the IMU sees it 0.3–1.3 s late. The IMU
    halt is in the code, off: it trades wall falls for cable falls.
  - A contact sense (forearm bumpers, foot load, a forward range sensor) or steering is what is missing.
  - Clearance ≥ 20 mm and speed above 0.165 m/s are bound by the STS3215 knee (§15.4); the swing knee's load
    was never measured, so the 200 deg/s budget stays unclaimed.
  - Sidestep reaches 55–63 % (bound by `vy_max`), turn 60–65 %; backward falls 3/64 on `measured`.
  - Kicks of 0.06–0.6 m/s topple 54 of 64 in the training env at action 0. No foot placement helps within the
    servo chain's dead time; the record's "catch step" is ruled out for this body at these gains.
  - On `train-slow` the feedback (0.25) falls 4 more of 448 grid runs than the open loop; 0.15 would not,
    at a `measured` travel cost.
- **Version 3 (§16) passes the gate on the referee's 8 seeds under both chains, with a thin margin.**
  - The 64-seed wander sample is 48/64 upright (75 %, the gate's own rate), and `measured` route 45/64 (70 %,
    unchanged from v2: not walls). A fresh 8-seed draw would pass both about 4 times in 10.
  - The remaining wander falls are the impact itself (detected, still toppled), leg-first contacts the arms
    never feel, and the walk-onset draw 707.
  - The arm signal is modelled without encoder noise. The threshold (4 ticks) is one tick above the largest
    walking excursion in the model. The real robot's arm readings while walking must be logged before it is
    trusted.
  - The robot's elbows rest on their fold stop (the plant holds them 5° off it). The shoulder rest is an
    estimate (#368).
  - In the room the robot mostly works along the same wall (over half the reactions re-fire at a spot already
    hit): turning toward open space needs a map or a range sensor.
- **`walk_ref: analytic` resolves at run time** to `sim/walk_ref_v6ar.npz` in the checkout. A later re-record
  changes what an old run's config means. Record a new npz under a new name.
- **The wall and the open floor pull the pitch authority in opposite directions** (§21). R6's wall survival
  comes from its pitch authority while walking: its forward posture at the contact. Gating the authority on the
  reaction does not restore it in the counterfactual; the inverse gate does. R8 (job files) tests whether
  training changes that. Untried levers: a forward torso bias in the reference during the back-off, a pause
  before backing off, the reaction level in the unused height slot of the observation.
- **The reference cannot carry the robot through the wall bounce** (§22). A forward lean, a pause and a slow
  back-off start are no better or worse; committing to the back-off on the trigger tick (v4) takes zero-action
  wander falls 16 → 13 of 64 and R7's students to 85–88 % touched survival when graded on it, short of 90 %. The
  rest is leg-first contacts, the walk onset, and the topple once the CoM is behind the heels. v4's one-tick
  commitment also steps the leg targets by up to 22° in a tick. R9 (job files) tests whether training on v4 adds
  to it. Still untried: the reaction level in the height slot (§21.4); acting before the touch (a range sensor or
  a slower approach).
- **The walk-onset fall (seed 707 and its kind) is a per-leg calibration asymmetry** (§23): draws whose two legs'
  pitch-chain zero offsets tilt the torso opposite ways by > 3° (rock, 1–2 of 64) fall in the first steps whatever
  the reference does. No onset term in v5 removes it without costing the training chain. v5 (committed: v4 with
  the 0.08 s ramp-in) takes R7's students to b1r 9 of 9 under `measured` in the counterfactual, at exactly the
  limit. R10 (job files) tests training on it. 0.08 s gives back v4's zero-action wander gain on the test seeds
  (15 / 17 against 13 / 13).
  - **§24 built the rock-oversampling DR term** (`--zero-offset-rock-deg/-prob`) and the rock probe. R11 (job
    files) tests training with it.
  - **It also found an analytic fix:** a stand calibration from the leg servos' own errors (controller v6). It
    takes the zero action's rock-probe onset falls from 285 of 384 at ±4° to 0. R7's nine students graded on it
    without retraining pass b1r 9 of 9 on both chains, and seed 707 walks. R12 (job files) trains on it.
  - Open: whether the real servos' errors at rest measure the rock (deadband, friction, feet not flat), and the
    robot's own per-leg sagittal zeros.
- **The remaining falls (§26).**
  - **v7 (v6 + the 0.5 rad/s turn cap)** removes the route's turn-in-place falls without touching the open floor. It
    has not been through section 19's 8-seed grade (b1r, lean, drift, 707); run that before it replaces v6 for the
    candidate.
  - **The cable falls** are landings on a rigid, round 7 mm capsule whose height is assumed. Measure the lab's cables
    (height, stiffness) before tuning against them. No analytic lever moved them beyond the noise; R13 (kicks capped at
    0.3 m/s in training) is the training test.
  - **A forward range sensor** (VL53-class, 15° down, 0.35 m) would take most wander falls (students 47 → 20, zero
    action 22 → 4). §28 puts it in both envs (`--range-sensor`, controller v8): wander falls 13 → 4 for the
    candidate on 128 seeds, but cable falls up 5–8 per student. §29 finds the cause: the trigger fires while the
    robot straddles a cable in front of a wall. Controller v9 fires at 0.25 m with a 0.3 s back-off and keeps the
    wander gain with the cables near v7's level. The room falls are below v7 on both chains for all three R7
    students (the candidate 32 → 25 and 30 → 21). §30 graded R14 / R15 (v8) and R16 (v9). No retrained arm beats R7's
    students on v9 untrained (room 86 / 69 of 1152 against R14 91 / 80, R15 91 / 79, R16 102 / 102 on v9). R16
    degrades below v7 with the sensor failed. R16's seed 85 teacher was capped at 202.6M steps. The sensor, its
    mount and tilt are assumptions until one is fitted and its readings in the lab are logged. So is the cable
    layout that makes 0.25 m better than 0.35 m.
  - **Noise:** 8–24 of 64 outcomes flip under any parameter change. Claims need several students, both chains, or the
    tuning seeds.
