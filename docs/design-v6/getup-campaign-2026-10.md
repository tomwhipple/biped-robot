# Get-up campaign: analytic references, then RL (from 2026-10-21)

> Dated campaign record and the memory of the nightly loop: the morning planner
> (`infra/night/plan_morning.sh`) reads this first and appends to it every
> morning. Status lives in issue #137. Simulation only.

Tom, 2026-10-21: *"Plan another run, focusing on getup. Put together some
analytic kinematic solutions to get started and then fine-tune/make robust
with RL. In the morning, re-evaluate and plan the next run. There should be
simulations running all night, every night, always pulling in the latest
knowledge."*

## Where it starts

- The method is the one [training.md](../training.md) §11 prescribes for an RL
  get-up: phase-indexed tracking (DeepMimic) of a recorded reference at
  dominant weight, reference-state initialisation (RSI) along it, residual
  actions around it (`--rise-ref`, `--w-rise-ref 8`, `--rise-ref-rsi 0.7`,
  `--rise-ref-residual 0.3`, `--rise-ref-et 0.1`). Reward shaping alone stalled
  at kneel → stand over 12 rounds; do not fund shaping-only runs.
- Best policies before the campaign, all at joint frictionloss 0.05:
  `robot_getup_r5k` supine 8/8 (up in 20 s); `robot_getup_p13k` / `p14k` prone
  7/8 and 8/8 (15/16 each on 16 seeds). No policy passes both: a reference is
  indexed by time from the episode start, so a prone policy replays the roll
  from supine and fails (0/8). At 0.35, `p13k` unretrained still does prone
  7/8, while the retrains `s1k` 3/8 and `s1kb` 1/8 got worse.
- **Why s1k/s1kb got worse (2026-10-21):** the prone reference is infeasible
  at 0.35. Replayed open loop on the CPU plant, the recorded prone get-up
  (`prone_roll()` + seat push) stands at joint frictionloss 0 and 0.05 and
  fails at 0.35: the roll never reaches the side. They trained toward an
  impossible target. The supine seat push stands open loop at 0, 0.05 and
  0.35, and over the whole robustness grid (below).
- 0.35 N·m is the sim's assumed unpowered backdrive friction, not a
  measurement (servo-map.md §5); measured powered friction is ~0.235. The
  references are therefore verified across 0.05 – 0.5, not at one value.

## The analytic references (`sim/getup_ref_analytic.py`)

Every reference is checked open loop over a robustness grid of 216 rollouts:
joint frictionloss 0.05/0.35/0.5 × sole μ 0.5/0.7/1.0 × play 1/4° × servo
stall 85/100 % × mass 100/110 % × start tilt −10/0/+10°. References record
at frictionloss 0.35, μ 0.7, play 3° (the `--joint-frictionloss 0.35` plant).

| reference | start | content | grid | stands at |
|---|---|---|---|---|
| `getup_ref_v6ar.npz` (existing) | supine, arms 180° | seat push, hand-tuned rise | 216/216 | ~23 s |
| `getup_ref_v6ar_ik.npz` | supine, arms 180° | seat push to the crouch hold, then the analytic rise | 216/216 | ~25 s |
| `getup_ref_v6ar_prone.npz` (existing) | prone, arms 180° | `prone_roll()` + seat push | fails at 0.35 | — |
| `getup_ref_v6ar_prone_ik.npz` | prone, arms idle (+15°) | searched roll + the analytic seat push | 216/216 | ~33 s |
| `getup_ref_v6ar_prone_ikc.npz` | prone, arms idle (+15°) | as prone_ik, centred crouch hold (below) | 216/216 | ~33 s |
| `getup_ref_v6ar_prone_ikh.npz` | prone, arms idle (+15°) | as prone_ikc, arms **hanging** (shoulder 0) through the rise, rise re-planned (below) | 216/216 | ~33 s |
| `getup_ref_v6ar_prone_ikf.npz` | prone, arms idle (+15°) | as prone_ikc, arms **45° forward** through the rise, rise re-planned (below) | 216/216 | ~33 s |

**The analytic rise.** Grid every symmetric sagittal pose (hip pitch, knee,
ankle at 3°) with both soles levelled on the floor; keep the 2474 whose
whole-body CoM lies within 12 mm of the sole centre with every body clear of
the floor; band them by pelvis height between the seat push's crouch hold
(0.235 m, CoM 48 mm behind the sole centre) and standing (0.387 m); pick a
path through the bands by dynamic programming on the worst per-leg gravity
torque / stall plus joint travel. Result: eight waypoints, CoM within ±11 mm
of the sole centre all the way up, static torque ≤ 0.14 of stall (the
hand-tuned rise swings the CoM from −48 to +22 mm and back to −27 mm). The
static torque is low throughout, so the get-up's torque margin problem is
dynamic (the push), not the rise's statics. Pace: 40°/s tipped it over
backwards on reaching straight at frictionloss 0.05; 20°/s with 0.4 s holds
stands everywhere.

**The prone roll.** The 2026-09-29 search's recommended roll (branch
`sims-overload-prone-current`, #126; 12/12 on the 09-29 plant) scores 0 % on
the current plant. Re-searched with the same method — CEM over five free leg
keyframes plus a stowed arm pose, from prone with the arms at the walk's idle
pose (where a forward fall leaves them), scored on the worst of seven
conditions that include frictionloss 0.05 and 0.5 — seeded from that roll.
Four restarts × 25 iterations × 64 candidates (two seeded from the 09-29
roll, two from scratch): every restart found a roll scoring ≥ +1.98 of the
~2.0 maximum (on the back with both arms within 15° of 180° in all seven
conditions), so robust rolls are common on this plant once friction is in the
conditions. The winner stows both arms overhead (L 190°, R 188°) and lands on
the back at ~11 s; its parameters are `sim/getup_ref_analytic_roll.json`. With
the seat push and the analytic rise it stands 216/216.

**The centred crouch hold (2026-10-24).** The seat push lifts the hands off
the floor at its crouch hold (push pose → REST, shoulder 0 → 60, ankle −25):
in that crouch the REST arms put the CoM 48 mm behind the sole centre (sole
half-length 65 mm), the worst arm pose there. `prone_ikc` / `supine_ikc`
(`seat_push_ik(centred=True)`) keep the hands down and the ankle at −35
through the hold (CoM −12 mm) and move the arms to REST during the first rise
waypoint; same keys and timing, so the referee's starts and phases are
unchanged.

**The arms through the rise (2026-10-24, Tom: "why does it always put its arms
straight back when coming out of the crouch? … moving the CG aft").** Every
reference so far holds REST (shoulder 60°, i.e. 60° back of hanging) from the
crouch on: a leftover of the seat push's hands-behind push, not a choice. The
static CoM (the reference's `_levelled_pose`, from the sole centre):

| pose | arms REST (60° back) | hanging (0°) | 45° forward |
|---|---|---|---|
| crouch, ankle −25 (prone_ik) | −40 mm | −29 mm | −15 mm |
| crouch, ankle −35 (prone_ikc's hold) | −14 mm | −6 mm | +8 mm |
| the REST rise's waypoints | −11 … +4 mm | +5 … +15 mm | +19 … +28 mm |

The REST rise is balanced *for* arms back (the legs lean forward to carry them).
`rise_path(arms=…)` now re-plans the rise for another arm pose; with the default
±12 mm band the torque-minimising DP parks the new rises at its back edge
(−2 … −12 mm), so the new ones use a band of −4 … +12 mm (`RISE_DX`) and come out
centred (−4 … +3 mm, as the REST rise). The crouch hold is prone_ikc's (hands
down, ankle −35); the arms go to the new pose on the first rise waypoint and
stay there standing. Referee replay, no RL (`--ref-replay`, the
`diag_refreplay_prone_ik` zero-residual run), supine ph / prone fall:

| reference | 0.05 | 0.35 | 0.5 | sweep | stands at 0.05 |
|---|---|---|---|---|---|
| prone_ikc (arms REST) | 5/8 6/8 | 8/8 8/8 | 8/8 8/8 | 43/48 | 22.6 / 34.0 s |
| **prone_ikh** (hanging) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 22.0 / 33.2 s |
| **prone_ikf** (45° forward) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 22.2 / 33.4 s |

The 0.05 "stand, then fall backwards after straightening" misses — the ones
the replay said need feedback, and w0k_fb1024s1's stand-then-tip at every
friction (night 4) — are gone from the replay with either arm pose; ikh uses
slightly less power (5.8 / 8.9 / 10.8 W vs 6.2 / 9.6 / 11.6). **Suggested
next:** w0k's recipe with `--rise-ref getup_ref_v6ar_prone_ikh.npz` (and a
seed replicate): its replay is already 48/48, so a policy can at best match it; the test
is whether the stand-then-tip seed variance (46 vs 14/48) goes.

**Grading a reference with no RL.** `eval_precision.py --ref-replay <npz>`
replays a reference through the CPU referee (the run's plant and obs, every
action 0, hold on). The open-loop grid above has no per-body mass, gain or
latency DR; the referee does. Supine ph + prone fall at joint frictionloss
0.05 / 0.35 / 0.5: `prone_ik` 11/16, 14/16, 16/16 = **41/48** (its crouch tips
back under seeds 7/607/707); `prone_ikc` 11/16, 16/16, 16/16 = **43/48** (no
crouch failure left; the 0.05 misses stand and then fall backwards after
straightening, which needs feedback). A fine-tune has to beat its reference's
replay to have added anything.

The referee's `recover_prone` starts from the OLD prone reference (arms
folded at 180° before the fall, which a real fall never does). The new
reference starts arms-idle, so it gets its own scenario,
`recover_prone_fall` (the new reference's first frame, 45 s, stand within
41 s), in the get-up family. The `recover_prone` column stays for comparison. Unretrained,
`robot_getup_p13k` (frictionloss 0.05) passes `recover_prone_fall` 2/2 in a
2-seed smoke test, standing at the same 32.8 s as from `recover_prone`: its
own reference drives the arms to 180° in free air during the first second, so
the two starts converge before the roll.

## Campaign arc

1. **Specialists at 0.35 on feasible references** (supine, prone), with a
   control and seed replicates. *(night 1: done — `robot_getup_t3k`)*
2. **Harden**: joint friction first (the policies are friction-specific,
   night 1), then pushes (`--push-prob`), then the residual scale; one at a
   time. *(night 2: friction DR — confounded by the handover, see 10-23;
   night 3: `--rise-ref-hold`, with and without friction DR; night 4: the
   centred crouch hold — held, w0k 46/48; night 5: friction DR (dropped,
   third loss) and the residual scale — w2k 0.15 47/48; night 6: its seed
   spread (47, 47, 43) and 0.075 (48/48); night 7: pushes, graded by the
   referee's push-stress card at 15 and 30 N — training shoves did not help,
   the failure is a sink after the stand; night 8: the early termination
   after the latch, `--rise-ref-et-hold` — held with shoves: 48/48 and
   15 N 14 and 16/16 on two seeds; night 9: training shove force 30 and
   22 N, for the 30 N grade — barely moved it (5, 6 and 3/16): closed on
   force, the 30 N misses are shoves off a time-indexed roll)*
   **On the as-built servos** (#147, from night 10): the w5k recipe on
   STS3215 knees, the robot's set. The analytic reference stands open loop
   on them (144/216; it fails only at friction 0.05, tipping back at the
   final straightening), unlike the hand-tuned rise #147's evidence was
   taken on. *(night 10: held, sweep 48/48 on three runs, 15 N 15 – 16/16;
   night 11: the robot's own gains, `--servo-kp-scale asbuilt`, then the
   deploy action contract `--quantize --ctrl-within-stops` — held, w12k
   48/48, 15 N 14/16: the get-up trains on the full deploy contract)*
3. **One policy for both starts**: largely solved without env work (night
   1). The prone reference's roll ends on the back and the supine seat push
   follows, so the prone policy gets up from supine when it starts at that
   phase (`recover_supine_ph`); the robot picks the phase from the IMU.
   Left: a side start, and the deployment choosing the phase.
4. **Hand over to the walker** (the reference ends arms forward: a 2 s ramp
   today), distil, SIL — the deployment path of training.md §9. *(night 11:
   the first get-up student, w9k → (128, 128), loses 16/48 of the sweep and
   10/16 at 15 N; night 12: distil data, and training the (128, 128) policy
   directly with PPO, `--policy-hidden` — the w12k student sweeps 44/48 but
   keeps 4/16 at 15 N; the (128, 128) PPO policy sweeps 31 and 48/48 on two
   seeds, 15 N 7 and 8/16; night 13: distil noise / capacity, a (256, 256)
   PPO net, the small net's seed spread and residual 0.075 — **the DART
   student w12k_s128r24an3 (`--act-noise 0.3`) is the first (128, 128)
   get-up at the teacher's level: 48/48, 15 N 16/16**; PPO small nets stay
   at 7 – 9/16 whatever their size or residual; night 14: its replicates,
   and the get-up on the robot's fast actuator and firmware shaper — held:
   w17k 48/48, 15 N 16/16; w18k through the shaper 48/48, 16/16; the DART
   student replicates on a second teacher, 47/48, 16/16; night 15: the
   episode start seeded at the lying pose, `--seed-chain-at-q` — held, 48/48
   and 15 N 16/16 on two seeds, its DART student w19k_s128r24an3 48/48, 16/16,
   and all of them 16/16 on the measured sole friction μ 0.45 and 0.3;
   #214's smoothness terms bought nothing and were dropped; night 16: the
   firmware motion limiter, `--fw-limit` 200,3000 and 200,2000)*

Throughout: when the referee shows a phase failing, fix the reference first
(`getup_ref_analytic.py verify` / `rise` / `search-roll`), then the RL.

## Open questions

- *Answered 2026-10-22:* the servo assignment is the same everywhere — every
  run's `config.json` has `servo_types` hip rolls + knees = STS3250 (the
  `--robot` preset adds the hip rolls to `--servo-3250 knee`), which the
  referee inherits and the references record with (PJ_DEFAULT).
- 0.35 vs the measured 0.235: *partly answered 2026-10-22* — a policy trained
  at 0.35 fails at 0.05 (t3k), so tonight trains over 0.05 – 0.5
  (`--joint-frictionloss-range`). The friction sweep of the referee
  (`eval_precision.py --joint-frictionloss 0.05` / `0.5`) is now part of
  every morning's evaluation.
- Why did the supine retrains (t1k, t2k) lose the hold after standing?
  *Answered 2026-10-23: the handover itself.* At `recovered` (0.5 s held
  stand) the env switched the action map from `ref + 0.3·a` to
  `default + span·a` and stopped paying the reference tracking (w 8 + 4 per
  step). The same output then means a different target, and the reward
  falls off a cliff at the latch, so longer training drifts toward falling
  after it or never latching (parking at ~0.29 m). MJX's curve does show it:
  `eval/episode_recovered` halves (t3k ~800 → u0k ~340) while
  `eval/episode_reward` stays flat at ~18.5k. Graded with the handover
  removed (`eval_precision.py --rise-ref-hold`, no retraining) u0k goes from
  0/16 to 16/16. `--rise-ref-hold` (PR #140) trains that way.

## Runs

Scores are CPU-referee passes of 8 seeds at the run's own joint frictionloss
(0.35 unless stated). "supine ph" is `recover_supine_ph` (from 10-22; for
night 1 measured by hand with the same phase, 11.26 s).

| run | night | parent (init) | the one variable | hypothesis | supine | supine ph | prone (old start) | prone fall | verdict |
|---|---|---|---|---|---|---|---|---|---|
| robot_getup_t3k | 10-21 | s1k recipe (p13k) | prone ref → `getup_ref_v6ar_prone_ik.npz` | prone recovers at 0.35 on a feasible reference | 0/8 | 8/8 | 8/8 (36.8 s) | 8/8 (36.8 s) | **held**; s1k was 3/8. At 0.05: prone fall 6/8, supine ph 2/8; at 0.5: 7/8, 8/8 |
| robot_getup_t2k | 10-21 | r5k recipe + 0.35 (r5k) | supine ref → `getup_ref_v6ar_ik.npz` | the centred rise tracks at least as well | 1/8 | = supine | 0/8 | 0/8 | rise **held** (8/8 reach 0.39 m upright at ~22 s), then 7/8 fall within 1 – 6 s of the handover (shared with t1k) |
| robot_getup_t1k | 10-21 | r5k (r5k) | joint frictionloss 0.05 → 0.35 | control for t2k: r5k's supine survives retraining at 0.35 | 0/8 | = supine | 0/8 | 0/8 | **failed**: 6/8 stand at ~22 s then fall; 2/8 stall at 0.28 m. r5k itself, unretrained, scores 8/8 at 0.35 |
| robot_getup_t3k_s1 | 10-21 | t3k | seed 1 | replicate | 0/8 | 8/8 | 6/8 (34.4 s) | 7/8 (34.4 s) | replicate holds (13/16 vs 16/16). At 0.05: prone fall 2/8, supine ph 0/8; at 0.5: 7/8, 8/8 |
| robot_getup_t2k_s1 | 10-21 | t2k | seed 1 | replicate | 1/8 | = supine | 0/8 | 0/8 | replicates t2k; **capped at 392M steps** by the 05:00 cutoff |
| robot_getup_u1k | 10-22 | u0k (t3k) | + joint friction DR 0.05 – 0.5 | t3k's 0.05 weakness lifts to ≥ 7/8 (prone fall, supine ph), 0.35 stays ≥ 7/8 | 0/8 | 0/8 | 0/8 | 0/8 | **failed** (stands, falls after the latch). 0.05: 0/8, 1/8; 0.5: 0/8, 0/8. *With hold* (sph, pf) 0.05: 3/8, 5/8; 0.35: 1/8, 4/8; 0.5: 2/8, 5/8 = 20/48 |
| robot_getup_u0k | 10-22 | t3k (t3k) | init p13k → t3k (a second 600M at 0.35) | control for u1k: 0.35 stays 8/8, 0.05 stays weak | 0/8 | 0/8 | 0/8 | 0/8 | **failed** as refereed (stands, falls after the latch; 0.05: 0/8, 0/8; 0.5: 2/8, 0/8). *With hold*: 0.05: 7/8, 8/8; 0.35: 8/8, 8/8; 0.5: 8/8, 7/8 = **46/48**, the most friction-robust get-up so far |
| robot_getup_u2k | 10-22 | t3k (p13k) | + joint friction DR 0.05 – 0.5 | DR from the 0.05-trained p13k matches t3k at 0.35 and holds 0.05 | 0/8 | 5/8 | 0/8 | 0/8 | **failed** from prone: parks at 0.29 m in every seed. Supine ph flat over friction: 0.05 5/8, 0.5 3/8; with hold 5/8 |
| robot_getup_u1k_s1 | 10-22 | u1k | seed 1 | replicate | 0/8 | 1/8 | 1/8 | 1/8 | as u1k. 0.05: 0/8, 0/8; 0.5: 0/8, 2/8. *With hold* 0.05: 5/8, 6/8; 0.35: 2/8, 7/8; 0.5: 4/8, 7/8 = 31/48 |
| robot_getup_u0k_s1 | 10-22 | u0k | seed 1 | replicate (may be capped at ~390M) | 0/8 | 0/8 | 0/8 | 0/8 | trained the full 600M (night started 20:24). Parks at 0.28 m from prone; 0/8 everywhere, with hold too |
| robot_getup_v0k | 10-23 | u0k (t3k) | + `--rise-ref-hold` | no drift: the second 600M keeps ≥ 7/8 on both starts and the latch is kept (MJX `episode_recovered` stays ~800) | 0/8 | 5/8 | 5/8 (34.6 s) | 5/8 (34.6 s) | **not held**: the latch is kept (MJX `episode_recovered` ~950 to the end) but 3/8 tip back onto the seat at the crouch hold. 0.05: 3/8, 0/8; 0.5: 5/8, 5/8 = 23/48 (u0k graded with hold: 46/48) |
| robot_getup_v1k | 10-23 | u1k (t3k) | + `--rise-ref-hold` | friction DR without the handover: ≥ 7/8 on both starts at 0.05, 0.35 and 0.5 | 0/8 | 7/8 | 4/8 (35.4 s) | 4/8 (35.4 s) | **not held**. 0.05: 1/8, 1/8; 0.5: 7/8, 5/8 = 25/48 (u1k with hold 20/48) |
| robot_getup_v0k_s1 | 10-23 | v0k | seed 1 | replicate (u0k_s1 parked; does hold training stop that?) | 0/8 | 6/8 | 5/8 (35.5 s) | 6/8 (35.5 s) | replicates v0k (u0k_s1 parked in every seed; this does not). 0.05: 1/8, 0/8; 0.5: 6/8, 6/8 = 25/48 |
| robot_getup_v3k | 10-23 | v0k (u0k) | init t3k → u0k | fine-tuning the 46/48 policy with hold keeps it (≥ 44/48 over the sweep) | 0/8 | 2/8 | 2/8 (34.5 s) | 5/8 (34.5 s) | **failed**: fine-tuning u0k with hold lost its robustness. 0.05: 0/8, 0/8; 0.5: 7/8, 5/8 = 19/48 |
| robot_getup_v1k_s1 | 10-23 | v1k | seed 1 | replicate (5th: likely starts tomorrow night) | 0/8 | 8/8 | 5/8 (35.6 s) | 5/8 (35.6 s) | capped at 442M steps. 0.05: 3/8, 3/8; 0.5: 7/8, 5/8 = 31/48, the best of the night |
| robot_getup_w0k | 10-24 | v0k (t3k) | ref prone_ik → prone_ikc | the crouch tip-back goes: ≥ 7/8 both starts at 0.35, ≥ 43/48 over the sweep (its replay) | 0/8 | 8/8 | 8/8 (35.4 s) | 8/8 (35.3 s) | **held**: no crouch failure left. 0.05: 7/8, 7/8; 0.5: 8/8, 8/8 = **46/48** (replay 43/48, v0k 23/48), the best get-up trained with hold |
| robot_getup_w0k_fb1024s1 | 10-24 | w0k | seed 101 (ensure_queue's fallback top-up) | replicate | 0/8 | 0/8 | 8/8 (35.6 s) | 6/8 (35.6 s) | replicate **does not hold** w0k: stands 0.40 m upright at ~23 s from supine ph, tips to 0.29 m / up-z 0.5 at 26 – 29 s in every seed (no fall counted). 0.05: 0/8, 0/8; 0.5: 0/8, 8/8 = 14/48 |
| robot_getup_w1k | 10-25 | v1k (t3k) | ref prone_ik → prone_ikc (= w0k + friction DR) | ≥ 44/48 and a narrower seed spread than w0k's (46 vs 14/48) | 0/8 | 6/8 | 3/8 (35.2 s) | 4/8 (35.2 s) | **failed**. 0.05: 1/8, 0/8; 0.5: 8/8, 5/8 = 24/48. Friction DR lost for the third time (u1k, v1k): dropped |
| robot_getup_w0k_s1 | 10-25 | w0k | seed 1 | replicate: which of 46/48 and 14/48 is typical (may be capped at ~520M) | 0/8 | 1/8 | 8/8 (34.9 s) | 8/8 (34.9 s) | replicate **does not hold** w0k (capped at 592M): stands at ~23 s from supine ph, then sits at 0.31 m (end height; w0k 0.39). 0.05: 0/8, 0/8; 0.5: 7/8, 8/8 = 24/48. Recipe over 3 seeds: 46, 14, 24 |
| robot_getup_w2k | 10-25 | w0k (t3k) | `--rise-ref-residual` 0.3 → 0.15 | less authority keeps the policy near its reference: ≥ 43/48, no stand-then-tip | 0/8 | 8/8 | 8/8 (35.4 s) | 8/8 (35.4 s) | **held**: 0.05: 8/8, 7/8; 0.5: 8/8, 8/8 = **47/48**, the best get-up so far; end height 0.39 m in every seed; one seed so far |
| robot_getup_w1k_s1 | — | w1k | seed 1 | replicate | | | | | held: w1k failed (24/48), not worth replicating |
| robot_getup_w2k_s1 | 10-26 | w2k | seed 1 | replicate: residual 0.15 narrows the seed spread (≥ 40/48, no stand-then-tip) | 0/8 | 8/8 | 8/8 (35.5 s) | 8/8 (35.5 s) | **held**: 0.05: 7/8, 8/8; 0.5: 8/8, 8/8 = **47/48**. Push stress (0.35) 15 N @ 2 %: 8/16; 30 N: 2/16 |
| robot_getup_w3k | 10-26 | w2k (t3k) | `--rise-ref-residual` 0.15 → 0.075 | brackets the authority down: ≥ 44/48 if nearness to the reference is the lever, else toward the replay's 43/48 | 0/8 | 8/8 | 8/8 (35.4 s) | 8/8 (35.4 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**, the first clean sweep; one seed. Push stress 15 N: 8/16; 30 N: 1/16 |
| robot_getup_w2k_s2 | 10-26 | w2k | seed 2 | replicate (may be capped ~590M) | 0/8 | 8/8 | 7/8 (35.5 s) | 7/8 (35.6 s) | **held** (≥ 40): 0.05: 6/8, 7/8; 0.5: 8/8, 7/8 = 43/48; the misses stand, then sink (stand-then-tip). Recipe over 3 seeds: 47, 47, 43 |
| robot_getup_w4k | 10-27 | w2k (t3k) | training pushes: `--push-prob` 0 → 0.02 with `--push-force 15` (shoves, not kicks) | 15 N @ 2 % stress ≥ 15/16 (w2k 12/16), 30 N above 2/16, sweep ≥ 43/48 | 0/8 | 8/8 | 7/8 (35.2 s) | 8/8 (35.1 s) | **failed**: 15 N 7/16, 30 N 0/16; 0.05: 4/8, 6/8; 0.5: 7/8, 8/8 = 41/48. Under shoves 7/8 supine seeds stand, then sink to ~0.27 m |
| robot_getup_w3k_s1 | 10-27 | w3k | seed 1 | replicate: 0.075 is a recipe (≥ 44/48) | 0/8 | 8/8 | 8/8 (34.9 s) | 8/8 (34.9 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48** (w3k 48/48). 15 N 11/16, 30 N 1/16 |
| robot_getup_w4k_s1 | 10-27 | w4k | seed 1 | replicate (capped at 585M) | 0/8 | 8/8 | 8/8 (35.3 s) | 8/8 (35.3 s) | sweep 48/48 (0.05 and 0.5 8/8 each), 15 N 13/16, 30 N 2/16: within the no-push recipe's 15 N spread (w2k 12, w2k_s1 8) |
| robot_getup_w5k | 10-28 | w4k (t3k) | + `--rise-ref-et-hold` (#163: early termination after the latch) | the post-stand sink goes: 15 N ≥ 14/16, 30 N above 2/16, sweep ≥ 43/48 | 0/8 | 8/8 | 8/8 (35.5 s) | 8/8 (35.5 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**; 15 N **14/16** (w4k 7), 30 N 4/16 (w4k 0). One post-stand sink at 15 N (w4k 9) |
| robot_getup_w6k | 10-28 | w2k (t3k) | + `--rise-ref-et-hold` (no pushes) | control for w5k: sweep ≥ 47/48, 15 N above w2k's 12/16 | 0/8 | 8/8 | 8/8 (35.4 s) | 8/8 (35.4 s) | sweep **48/48** (w2k 47); 15 N 11/16, 30 N 1/16: **not held** on the push grade (4 post-stand sinks at 15 N). The termination alone does not harden; with shoves it does |
| robot_getup_w5k_s1 | 10-28 | w5k | seed 1 | replicate (may be capped ~590M) | 0/8 | 8/8 | 8/8 (35.9 s) | 8/8 (35.9 s) | trained the full 600M. **Held**: sweep **48/48**, 15 N **16/16** (no sink), 30 N 4/16. Recipe over 2 seeds: 48, 48; 15 N 14, 16 |
| robot_getup_w7k | 10-29 | w5k (t3k) | `--push-force` 15 → 30 | the 30 N misses (11/16 prone episodes never stand, plus sinks) are trainable: 30 N ≥ 8/16, 15 N ≥ 14/16, sweep ≥ 43/48 | 0/8 | 8/8 | 8/8 (34.5 s) | 8/8 (34.6 s) | **not held**: sweep 48/48, 15 N 15/16, 30 N **5/16** (w5k 4). 5 of 8 prone episodes at 30 N still never stand |
| robot_getup_w8k | 10-29 | w5k (t3k) | `--push-force` 15 → 22 | brackets w7k: 30 N above 4/16, 15 N ≥ 14/16, sweep ≥ 43/48 | 0/8 | 8/8 | 8/8 (34.8 s) | 8/8 (34.8 s) | **not held**: sweep 48/48, 15 N 16/16, 30 N 3/16 |
| robot_getup_w7k_s1 | 10-29 | w7k | seed 1 | replicate (may be capped) | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | capped at 592M. Sweep 48/48, 15 N 16/16, 30 N 6/16. Training force over 2 seeds: 30 N 5, 6 vs w5k's 4, 4 |
| robot_getup_w9k | 10-30 | w5k (t3k) | knee servos STS3250 → STS3215 (the as-built set; `--servo-3250 knee` dropped) | the get-up does not need STS3250 knees on the analytic reference (as-built open-loop verify 144/216): sweep ≥ 40/48, 15 N ≥ 12/16, graded on as-built servos | 0/8 | 8/8 | 8/8 (35.4 s) | 8/8 (35.4 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**; 15 N **16/16**, 30 N 3/16 (w5k 48, 14, 4). The get-up needs no STS3250 knees |
| robot_getup_w10k | 10-30 | w9k (w5k_s1) | init t3k → w5k_s1 | the best design-servo policy adapts to the softer knees at least as well as t3k: sweep ≥ w9k's, 15 N ≥ 12/16 | 0/8 | 8/8 | 8/8 (35.1 s) | 8/8 (35.2 s) | **held**, and no better than from t3k: sweep 48/48, 15 N 16/16, 30 N 2/16. The init does not matter |
| robot_getup_w9k_s1 | 10-30 | w9k | seed 1 | replicate | 0/8 | 8/8 | 8/8 (35.3 s) | 8/8 (35.3 s) | **replicates**: sweep 48/48, 15 N 15/16, 30 N 4/16 |
| robot_getup_w9k_s128r24 | 10-31 | w9k | (distil) the stock 24-round (128, 128) student | arc step 4: the residual get-up survives distillation, supine ph + prone fall ≥ 14/16 at 0.35 | 0/8 | 8/8 | 6/8 (36.4 s) | 6/8 (36.5 s) | gate **held at the edge** (14/16), the rest **lost**: 0.05: 1/8, 7/8; 0.5: 8/8, 2/8 = 32/48 (teacher 48); 15 N 6/16 (16), 30 N 0/16. Sinks after standing at 0.05, never stands from prone at 0.5 and under shoves. bc 0.001 vs val 0.016: overfit |
| robot_getup_w11k | 10-31 | w9k (t3k) | `--servo-kp-scale robot` → `asbuilt` (factory P32: hip pitch, hip yaw, ankle 1× → 2.8×) | the get-up holds on the gains the robot runs: sweep ≥ 46/48, 15 N ≥ 14/16 | 0/8 | 7/8 | 8/8 (35.3 s) | 8/8 (35.2 s) | **held** at the edge: 0.05: 8/8, 8/8; 0.5: 7/8, 8/8 = 46/48; 15 N 14/16, 30 N 3/16 (w9k 48, 16, 3) |
| robot_getup_w12k | 10-31 | w11k (t3k) | + `--quantize --ctrl-within-stops` (the rest of the legs deploy contract) | no loss vs w11k: the deployable get-up recipe | 0/8 | 8/8 | 8/8 (34.3 s) | 8/8 (34.3 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**; 15 N 14/16, 30 N 5/16. The first get-up on the full deploy contract |
| robot_getup_w11k_s1 | 10-31 | w11k | seed 1 | replicate (may be capped) | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | trained the full 600M; **replicates**: 0.05: 8/8, 8/8; 0.5: 7/8, 8/8 = 47/48; 15 N 15/16, 30 N 5/16 |
| robot_getup_w12k_s128r24 | 11-01 | w12k | (distil) stock student of the deploy-contract teacher | the deployable teacher's baseline student (expect the w9k student's 32/48) | 0/8 | 8/8 | 8/8 (34.4 s) | 8/8 (34.4 s) | better than expected on friction, lost on shoves: 0.05: 4/8, 8/8; 0.5: 8/8, 8/8 = **44/48** (w9k student 32); 15 N **4/16** (teacher 14), 30 N 1/16. bc 0.0011, val 0.014: still overfit |
| robot_getup_w12k_s128r24n1024 | 11-01 | w12k_s128r24 | distil `--envs` 512 → 1024 | the get-up student overfits: more data, val_mse < 0.008, sweep ≥ 40/48 | 0/8 | 8/8 | 6/8 (34.1 s) | 6/8 (34.1 s) | **not held**: val 0.0185 (worse than 0.014); 0.05: 5/8, 3/8; 0.5: 8/8, 8/8 = 38/48 (stock 44); 15 N 8/16, 30 N 1/16. More data per round does not fix it |
| robot_getup_w13k | 11-01 | w12k (fresh) | policy net (512, 256, 128) → (128, 128) (`--policy-hidden`, #180; forces a fresh init) | the residual policy needs no big net: sweep ≥ 44/48, 15 N ≥ 12/16, deployable with no distil | 0/8 | 1/8 | 8/8 (33.0 s) | 8/8 (33.0 s) | **not held** on this seed: supine ph stands at 21.7 s, then sinks to 0.29 m. 0.05: 4/8, 8/8; 0.5: 2/8, 8/8 = 31/48; 15 N 7/16, 30 N 0/16. MJX `episode_recovered` plateaus by 160M like the big net's |
| robot_getup_w14k | 11-01 | w12k (fresh) | no `--init-from` (from scratch, (512, 256, 128)) | control for w13k: the reference carries a fresh policy, sweep ≥ 44/48 | 0/8 | 8/8 | 8/8 (33.0 s) | 8/8 (33.0 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**; 15 N 12/16, 30 N 4/16. The t3k init is not needed |
| robot_getup_w12k_s1 | 11-01 | w12k | seed 1 | replicate of the deploy-contract recipe | 0/8 | 8/8 | 8/8 (34.9 s) | 8/8 (34.9 s) | **replicates**: 48/48; 15 N **15/16**, 30 N 2/16 |
| robot_getup_w13k_s1 | 11-01 | w13k | seed 1 | replicate (likely capped) | 0/8 | 8/8 | 8/8 (33.0 s) | 8/8 (33.0 s) | capped at 532M. **48/48**; 15 N 8/16, 30 N 0/16. The (128, 128) recipe over 2 seeds: 31, 48; 15 N 7, 8 (big net 12 – 15) |
| robot_getup_w12k_s128r24an3 | 11-02 | w12k_s128r24 | distil `--act-noise` 0 → 0.3 (noise on the executed actions) | the student's buffer is too narrow for post-shove states: val < 0.01, 15 N ≥ 8/16, sweep ≥ 44/48 | 0/8 | 8/8 | 8/8 (33.7 s) | 8/8 (33.6 s) | **held**: 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = **48/48**; 15 N **16/16** (teacher 14, stock student 4), 30 N 5/16. The first (128, 128) get-up at the teacher's level. val 0.022 (bc 0.0072): its val is on the noisier buffer, so it does not compare with the stock student's 0.014 |
| robot_getup_w12k_s512r24 | 11-02 | w12k_s128r24 | distil `--hidden` → 512, 256, 128 (teacher size) | the distil loss is the DAgger recipe, not capacity: 15 N stays ≤ 8/16 | 0/8 | 8/8 | 8/8 (34.0 s) | 8/8 (34.0 s) | **not held**: capacity alone also closes the gap. 0.05: 8/8, 8/8; 0.5: 8/8, 8/8 = 48/48; 15 N **16/16**, 30 N 4/16; bc 0.00036, val 0.0077 (stock 0.0011, 0.014). Not deployable at this size |
| robot_getup_w15k | 11-02 | w13k (fresh) | `--policy-hidden` 128,128 → 256,256 | the small net's push loss is capacity: sweep 48/48, 15 N ≥ 12/16 | 0/8 | 8/8 | 8/8 (33.0 s) | 8/8 (33.0 s) | **not held**: 48/48 but 15 N 7/16, 30 N 1/16, the same as the (128, 128) nets. The PPO small-net push loss is not capacity |
| robot_getup_w13k_s2 | 11-02 | w13k | seed 2 | replicate: is 31 or 48/48 typical | 0/8 | 8/8 | 8/8 (33.7 s) | 8/8 (33.7 s) | 0.05: 6/8, 8/8; 0.5: 8/8, 8/8 = 46/48; 15 N 8/16, 30 N 2/16. The (128, 128) PPO recipe over 3 seeds: 31, 48, 46; 15 N 7, 8, 8 |
| robot_getup_w16k | 11-02 | w13k (fresh) | `--rise-ref-residual` 0.15 → 0.075 | less authority stops the small net's post-stand sink: sweep ≥ 46/48 (may be capped) | 0/8 | 8/8 | 8/8 (33.0 s) | 8/8 (33.0 s) | **held** on the sweep (48/48, no sink on this seed); 15 N 9/16, 30 N 1/16: shoves unchanged |
| robot_getup_w12k_s1_s128r24an3 | 11-03 | w12k_s128r24an3 | teacher w12k → w12k_s1 (distil `--act-noise 0.3`) | the noise recipe, not one lucky teacher: sweep ≥ 46/48, 15 N ≥ 14/16 | 0/8 | 8/8 | 8/8 (34.6 s) | 8/8 (34.6 s) | **held**: 0.05: 8/8, 8/8; 0.5: 7/8, 8/8 = 47/48; 15 N **16/16**, 30 N 5/16. The DART recipe over 2 teachers: 48, 47; 15 N 16, 16 |
| robot_getup_w12k_s128r24an6 | 11-03 | w12k_s128r24an3 | distil `--act-noise` 0.3 → 0.6 | brackets the noise: 30 N above 5/16, sweep ≥ 46/48 | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | **not held**: 47/48, 15 N 16/16, 30 N 6/16 (an3 5/16): within seed noise. More noise does not reach 30 N |
| robot_getup_w17k | 11-03 | w12k (t3k) | the actuator: 3-stage `--act-lag 2,12` → the measured fast servo (`--act-lag 2.65,8 --act-lag-order 1 --act-lag-scale sts2026 --act-delay-types sts3215=0:2,sts3250=0:1`) | the get-up is slow enough that the robot's actuator costs nothing: sweep ≥ 46/48, 15 N ≥ 12/16 | 0/8 | 8/8 | 8/8 (34.4 s) | 8/8 (34.4 s) | **held**: 48/48; 15 N **16/16** (w12k 14), 30 N 3/16 (5). The fast actuator costs nothing (measured-stops plant `v6ar_meas`) |
| robot_getup_w17k_s128r24an3 | 11-03 | w12k_s128r24an3 | teacher w12k → w17k | the deployable student carries over to the fast actuator: sweep ≥ 46/48, 15 N ≥ 12/16 | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | **held**: 0.5: 7/8, 8/8 = 47/48; 15 N **16/16**, 30 N 2/16 |
| robot_getup_w18k | 11-03 | w17k (t3k) | + `--fw-shaper 10 --fw-goal-speed` (the firmware chain the legs deploy through) | the get-up trains through the deploy shaper: sweep ≥ 46/48, 15 N ≥ 12/16 | 0/8 | 8/8 | 8/8 (33.7 s) | 8/8 (33.7 s) | **held**: **48/48**; 15 N **16/16**, 30 N 5/16. Graded through the shaper (`fw_shaper_hz` 10 in config.json → the referee's env). The get-up on the full deploy chain |
| robot_getup_w17k_s1 | 11-03 | w17k | seed 1 | replicate (may be capped) | 0/8 | 8/8 | 8/8 (33.3 s) | 8/8 (33.3 s) | trained the full 600M, but on the OLD plant `bimo_biped_v6ar.xml` (its job had no `--xml`): 48/48, 15 N 15/16, 30 N 3/16. Replicates w17k across the plant change |
| robot_getup_w18k_s128r24an3 | 11-04 | w17k_s128r24an3 | teacher w17k → w18k (+ the shaper; distil `--act-noise 0.3`) | the deployable student carries through the shaper: sweep ≥ 46/48, 15 N ≥ 14/16 | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | **held**: **48/48**; 15 N **16/16**, 30 N 5/16. Sole μ 0.45 and 0.3: 16/16 each |
| robot_getup_w19k | 11-04 | w18k (t3k) | + `--seed-chain-at-q` (the servo chain starts at the lying pose, as the firmware's shaper; main `6fac9db`) | the get-up does not lean on the start yank: sweep ≥ 46/48, 15 N ≥ 14/16 | 0/8 | 8/8 | 8/8 (34.4 s) | 8/8 (34.4 s) | **held**: **48/48**; 15 N **16/16**, 30 N 6/16 (w18k 48, 16, 5). `seed_chain_at_q` true in config.json. Sole μ 0.45 and 0.3: 16/16 each |
| robot_getup_w19k_s128r24an3 | 11-04 | w18k_s128r24an3 | teacher w18k → w19k | the deploy-faithful student: sweep ≥ 46/48, 15 N ≥ 14/16 | 0/8 | 8/8 | 8/8 (33.4 s) | 8/8 (33.4 s) | **held**: **48/48**; 15 N **16/16**, 30 N 3/16. Sole μ 0.45 and 0.3: 16/16 each. **The get-up candidate for the robot** |
| robot_getup_w19k_s1 | 11-04 | w19k | seed 1 | replicate | 0/8 | 8/8 | 8/8 (34.2 s) | 8/8 (34.2 s) | **replicates**: 48/48; 15 N 16/16, 30 N 4/16 |
| robot_getup_w20k | 11-04 | w19k (t3k) | + `--w-qacc 4e-5 --w-action-acc 1.0` (#214's smoothness terms, the legs' weights) | lower wobble at no cost: sweep ≥ 46/48, 15 N ≥ 14/16 (may be capped) | 0/8 | 8/8 | 8/8 (33.5 s) | 8/8 (33.5 s) | **not held**: trained the full 600M. 0.5: 7/8, 8/8 = 47/48; 15 N 15/16, 30 N 5/16. Wobble 0.37 / 0.41 rad/s (w19k 0.40 / 0.43, within card noise) for +13 – 19 % watts; PPO KL 0.22 (w19k 0.022). Dropped |
| robot_getup_w21k | 11-05 | w19k (t3k) | + `--fw-limit 200,3000` (the firmware motion limiter, #215; the legs line's setting) | the residual absorbs the 200 °/s cap (the reference's roll reaches 267 – 349 °/s on hip pitch, knee, shoulders): sweep ≥ 46/48, 15 N ≥ 14/16, stands within +2 s of w19k | | | | | |
| robot_getup_w21k_s128r24an3 | 11-05 | w19k_s128r24an3 | teacher w19k → w21k | the DART student carries through the limiter: sweep ≥ 46/48, 15 N ≥ 14/16 | | | | | |
| robot_getup_w22k | 11-05 | w21k (t3k) | `--fw-limit` 200,3000 → 200,2000 (the firmware's `limit on` default) | no loss vs w21k (the reference's peak acceleration is 1170 °/s²): sweep ≥ 46/48, 15 N ≥ 14/16 | | | | | |
| robot_getup_w21k_s1 | 11-05 | w21k | seed 1 | replicate | | | | | |
| robot_legs_omni7_rs | 11-06 | omni5_dqlag | the robot actuator (peak joint speed + 60 ms dead time) | `robot` steps5 rate and margin falls down, six directions kept | | | | | |
| robot_legs_omni8_rs_dq25 | 11-06 | omni7_rs | `--dq-obs-window 2,5` | delay margin: dq5, dq6 0 falls | | | | | |
| robot_legs_omni9_rs_crouch | 11-06 | omni7_rs | crouch channel | low rate, knee bend | | | | | |
| robot_legs_omni10_rs_yk | 11-06 | omni7_rs | yaw kicks | stride1 yk3 falls to 0 | | | | | |
| robot_legs_omni11_rs_lowswing | 11-06 | omni7_rs | lower swing | less rate and yaw, >= 3 cm kept | | | | | |
| robot_legs_omni12_rs_grace07 | 11-06 | omni7_rs | `--stop-grace-s 0.7` | stride1 late40 trips down | | | | | |
| robot_legs_omni13_rs_gh1h20 | 11-06 | omni7_rs | hinge 1 above 2.0 | less runaway rate, directions kept | | | | | |
| robot_legs_prec25_f075_js20_s2t | 11-08 | prec16_f075_js20 | `--feet-phase-s2` 0.002 → 0.0008 | median swing peak 1.2 → ≥ 1.8 cm, prec16's margin kept | | | | | **not held**: median swing peak 1.2 → 1.5 cm, lowest step 0.3 cm; x1.5 lost (8/8); fwd yaw −66 |
| robot_legs_prec26_f075_js20_sh35 | 11-08 | prec16_f075_js20 | `--swing-height` 0.025 → 0.035 (reference lift stays 2 cm) | clearance up without prec22's knee-speed cost | | | | | **clearance held, margin lost**: best clearance yet (median 1.6 cm, walk_steps 1.8/1.8, 12 % ≥ 3 cm), yaw +9/−8, knees 62/53; x1.5 6/6 |
| robot_legs_prec27_f075_js20_ls2 | 11-08 | prec16_f075_js20 | `--w-low-swing 2` | lowest step 0.3 → ≥ 1 cm, 0 falls kept | | | | | **not held**: lowest step 0.4/0.5 cm, ≥ 3 cm 1 %; keeps x1.5 0/0 but back falls 3/8 |
| robot_legs_prec28_f075_js20_crouch_mirror | 11-08 | prec24_f075_js20_crouch | `--w-mirror-loss 1.0` | symmetric knees on the knee-bend policy | | | | | **not held** (confounded: 229M + 70.6M resume after 4 OOMs): knees even (53/55) but x1.5 8/8 (7/7 at crouch 0.9) |
| robot_legs_prec29_f075_js20_crouch_s1 | 11-08 | prec16_f075_js20 | seed 15 (prec24 recipe) | replicate | | | | | **half held**: 0 falls on every probe but x1.5 8/8 at 1.0 and 0.9; prec24's margin was the draw; turn R short replicates (−82) |
| robot_legs_prec30_f075_js20_head03 | 11-08 | prec16_f075_js20 | `--w-heading 0.3` | steps5 yaw +38 → < +20 deg, x1.5 kept | | | | | **not held**: steps5 yaw +38 → +28 only; x1.5 3/3 |
| robot_legs_prec31_f075_js30 | 11-08 | prec16_f075_js20 | `--w-joint-speed` 0.2 → 0.3 | time above 180 deg/s −25 %, six directions kept | | | | | **speed held, margin lost**: time above 180 0.52 → 0.30 (lowest yet), knees 72/61 (range 56/45); x1.5 6/8 |
| robot_legs_prec32_f075_js20_crouch_s2t | 11-08 | prec24_f075_js20_crouch | `--feet-phase-s2 0.0008` | the bent-knee gait lifts ≥ 1.8 cm | | | | | teacher only (distil left for tonight): x1.5 6/6 at 1.0, 0/0 at crouch 0.9; median 1.5 cm; back falls 3/8 at 1.0 |
| robot_legs_prec33_f075_js20_mirror_s1 | 11-08 | prec16_f075_js20 | seed 15 (prec20 recipe) | replicate | | | | | |
| robot_legs_prec34_f075_js20_sh35_lg | 11-09 | prec26_f075_js20_sh35 | `--loop-gain-range 1.0,1.6` | x1.5 back to 0/0 with prec26's clearance kept | | | | | |
| robot_legs_prec35_f075_js20_lg | 11-09 | prec16_f075_js20 | `--loop-gain-range 1.0,1.6` | control: x1.5 stays 0/0, x2 improves, no direction lost | | | | | |
| robot_legs_prec36_f075_js20_sh35_s1 | 11-09 | prec16_f075_js20 | seed 15 (prec26 recipe) | replicate | | | | | |
| robot_legs_prec37_f075_js20_sh35_s2t | 11-09 | prec26_f075_js20_sh35 | `--feet-phase-s2 0.0008` | the clearance levers stack: median ≥ 2.0 cm | | | | | |
| robot_legs_prec38_f075_js20_crouch_sh35 | 11-09 | prec24_f075_js20_crouch | `--swing-height 0.035` | bent-knee gait lifts like prec26 | | | | | |
| robot_legs_prec39_f075_js20_sh45 | 11-09 | prec26_f075_js20_sh35 | `--swing-height` 0.035 → 0.045 | median ≥ 2.0 cm, mean knee < 90 deg/s | | | | | |
| robot_legs_prec40_f075_js20_crouch_lg | 11-09 | prec29_f075_js20_crouch_s1 | `--loop-gain-range 1.0,1.6` | repair: x1.5 back to 0/0 at crouch 0.9 and 1.0 | | | | | |
| robot_legs_prec41_f075_js30_lg | 11-09 | prec31_f075_js30 | `--loop-gain-range 1.0,1.6` | repair: x1.5 back to 0/0, time above 180 ≤ 0.33 kept | | | | | |
| robot_legs_prec46_sw35 | 11-10 | prec16_f075_js20 | `--mimic-sway 0.035` | stride1 robot shift ≥ 0.5 both sides, R lift ≥ 2 cm | | | | | **not held**: shift −0.27/+0.28 (prec16 −0.21/+0.16), R lift 1.9 cm; x1.5 0/0, six directions |
| robot_legs_prec47_sw50 | 11-10 | prec16_f075_js20 | `--mimic-sway 0.05` | a bigger sway reaches ≥ 0.6 | | | | | **not held**: −0.24/+0.20; side L 0.34, turn L +97 |
| robot_legs_prec48_s2t_sw35 | 11-10 | prec37_f075_js20_sh35_s2t | `--mimic-sway 0.035` | prec37's lift kept, with the shift | | | | | **not held**: lift 4.9/2.6 kept, shift −0.33/+0.34, x1.5 lost (8/8) |
| robot_legs_prec49_ws2_sw35 | 11-10 | prec43_ws2 | `--mimic-sway 0.035` | the walk-shift kernel gets gradient: ≥ 0.6 | | | | | **not held**: best shift of the line (−0.39/+0.37; steps5 −0.57/+0.58) but side L lost (+0.01) |
| robot_legs_prec50_sw35_s1 | 11-10 | prec16_f075_js20 | seed 15 (prec46 recipe) | replicate | | | | | replicates prec46's null: −0.26/+0.23, R lift 1.4 cm |
| robot_legs_prec51_sw35_lead0 | 11-10 | prec16_f075_js20 | `--mimic-sway-lead 0` (prec46 recipe) | lead 0.785 beats 0 | | | | | **not held**: −0.29/+0.28 = prec46; the lead makes no difference |
| robot_legs_prec52_march | 11-10 | prec16_f075_js20 | march slice, reference on (`--march-mix 0.15 --march-lift 0.08 --mimic-march 0.035` …) | 5 march steps ≥ 3 cm on both feet, shift ≥ 0.6 | | | | | **half held**: marches on the **R foot only** (6.3 cm on every R step, L ≤ 0.75 cm), shift R-up +0.62; 0 falls |
| robot_legs_prec53_march_noref | 11-10 | prec16_f075_js20 | prec52 without `--mimic-march` (control) | lifts, with less shift than prec52 | | | | | no lift at all (0/5 steps): the reference is what finds the march |
| robot_legs_prec54_march6 | 11-10 | prec16_f075_js20 | prec52 with `--march-lift 0.06` (c6 = 0) | c4 alone is enough | | | | | **not held**: no lift at all |
| robot_legs_prec55_march_s1 | 11-10 | prec16_f075_js20 | seed 15 (prec52 recipe) | replicate | | | | | one-sided again, **L only** (8.6 cm), shift L-up −0.64; x1.5 6/6 |
| robot_legs_prec56_march_s2 | 11-10 | prec16_f075_js20 | seed 16 (prec52 recipe) | replicate | | | | | one-sided, **L only** (5.2 cm), shift −0.70 |
| robot_legs_prec57_march_rs | 11-10 | prec16_f075_js20 | prec52 + `--roll-series-k hip=10:25,ankle=16:40` | the march survives the soft roll plant | | | | | never found the march (lift_ok flat at ~1 for 300M); x1.5 8/8 |
| robot_legs_prec58_sw35_rs | 11-10 | prec16_f075_js20 | prec46 + `--roll-series-k` | lift and directions kept on the refit plant | | | | | lift 2.7/2.2, shift −0.26/+0.14; stride1 0.6 refit 4/8 falls |
| robot_legs_prec59_march_rs_s1 | 11-10 | prec16_f075_js20 | seed 15 (prec57 recipe) | replicate | | | | | one-sided, **L only** (6.3 cm), shift −0.76; side L lost (+0.02), stride1 0.6 refit 5/8 falls |
| robot_legs_prec60_march_rs_s2 | 11-10 | prec16_f075_js20 | seed 16 (prec57 recipe) | replicate | | | | | one-sided, **R only** (5.3 cm), shift +0.53; side L lost (+0.02), x1.5 8/8, stride1 0.6 refit 7/8 |
| robot_legs_prec61_mrs_mir (+ _s1, _s2) | 11-11 | prec59_march_rs_s1 | `--w-mirror-loss 1.0` | march5 robot lifts BOTH feet ≥ 3 cm on every step in ≥ 2 of 3 seeds | | | | | never run: moved to queue/held/ on 11-11 (spring plant replaced by the play plant, WHY-1111-spring-march-replaced.txt) |
| robot_legs_prec64_march_rs_mir (+ _s1, _s2) | 11-11 | prec16_f075_js20 | prec57 recipe + `--w-mirror-loss 1.0` | the march is found in 3 of 3 seeds, on both feet | | | | | never run: moved to queue/held/ on 11-11 (spring plant replaced by the play plant, WHY-1111-spring-march-replaced.txt) |
| robot_legs_prec67_mrs_cont (+ _s1, _s2) | 11-11 | prec59_march_rs_s1 | none: +300M on prec59's recipe (control for prec61) | the second foot does not come up with more training alone | | | | | never run: moved to queue/held/ on 11-11 (spring plant replaced by the play plant, WHY-1111-spring-march-replaced.txt) |
| robot_legs_prec68_march_pp (+ _s1) | 11-11 | prec59_march_rs_s1 | roll chain: `--roll-play-deg L_hip=4:10,R_hip=6:10,L_ankle=2:3,R_ankle=0:2` for `--roll-series-k` + lash (P1) | the march still lifts, both feet ≥ 3 cm in ≥ 1 of 2 seeds, torso level within 3 deg | | | | | **not held**: 2/2 **L only** (4.9–5.4 cm, R ≤ 0.1), torso 4.8–5.9 deg over the stance foot; both sidesteps lost (dy ≤ 0.10) on both plants |
| robot_legs_prec69_slow_pp (+ _s1, _s2) | 11-11 | prec59_march_rs_s1 | P1 + `--gait-freq 0.5,0.55 --mimic-sway 0.05` (P2) | more two-sided lifts with a level body than P1 | | | | | **not held**: 3/3 **L only** (4.6–5.0 cm), roll −4.6 to −6.0 deg; sidesteps lost; fwd 0.46–0.65 |
| robot_legs_prec70_slowlift_pp (+ _s1, _s2) | 11-11 | prec59_march_rs_s1 | P2 + `--mimic-march 0.05 --swing-height 0.035` (P3) | the lift rewards fire on both feet | | | | | **not held**: 3/3 **L only**, higher (5.8–6.6 cm); R never; sidesteps lost |
| robot_legs_prec71_mir_pp (+ _s1) | 11-11 | prec59_march_rs_s1 | P1 + `--w-mirror-loss 1.0` (P4; `--num-evals 12`) | a two-sided march where P1 is one-sided | | | | | **not held**: 2/2 the march **flips to R only** (6.4 / 5.0 cm), L stays down; 0 guard trips on march5 (P1–P3 trip 8/8); sidesteps lost |
| robot_legs_prec73_march_ul (+ _s1, _s2) | 11-12 (day) | prec16_f075_js20 | P1 recipe from prec16 + `--w-march-unload 1.0` (the ungated lift term, #296) | both feet lift ≥ 3 cm, torso level, ≥ 2 of 3 seeds | | | | | **not held**: 3/3 **R only** (5.3–6.0 cm), roll −3.3 to −4.9 deg; side L lost |
| robot_legs_prec72_walk_pp (+ _s1, _s2) | 11-12 | prec16_f075_js20 | roll chain only: `--roll-play-deg` (per side) for `--roll-lash-deg 0.5,2.0`, no march | six directions kept and x1.5 0/0 on the play grade plant (prec16 there: 8/8 falls) | | | | | **not held**: x1.5 2/8, 2/2, 2/2 falls/trips (prec16 8/8 on play); side L +0.31/+0.13/+0.31, **side R lost 3/3** (−0.06/−0.12/−0.26): the plant takes side R, the march took side L |
| robot_legs_prec68_march_pp_s2 / prec71_mir_pp_s2 | 11-12 | prec59_march_rs_s1 | seed 16 (replicates of P1 / P4) | P1 stays L-only; P4 stays R-only | | | | | **held** both: P1 3/3 L only (5.8 cm, roll −8.2), P4 3/3 flips to R only (5.4 cm, roll −2.9 / max 4.2, the levellest yet) |
| robot_legs_prec72_walk_ppsi (+ _s1, _s2) | 11-12 | prec72_walk_pp (same warm start prec16) | `--sole-in-mm L=8,R=-12` (the inset sole, #308; added by the B2 session) | keeps its lateral margin on the inset-sole grade plant where the _pp twin loses it | | | | | **not held**: x1.5 on the inset plant 5/5, 1/1, 2/3 (pp 4/8, 2/2, 2/3); walking shift larger 3/3 (steps5 −0.43..−0.52 / +0.37..+0.51 vs pp −0.16..−0.26 / +0.12..+0.34); **both sidesteps lost 3/3**, back lost or falling in 2/3 |
| robot_legs_prec74_march_both (+ _s1, _s2) | 11-13 | prec16_f075_js20 (prec73 recipe) | `--w-march-both 2.0` (the two-foot AND term, min over the feet) | both feet ≥ 3 cm on every march5 step in ≥ 2 of 3 seeds (prec73 0/3) | | | | | **not held**: 0/3 two-sided: s14 **R only** (5.7 cm, L 0.1), s2 **L only** (6.3 cm, R 0.1), s1 never marches (trips 8/8). **March RL line parked** (11-14) |
| robot_legs_prec75_mboth_si (+ _s1, _s2) | 11-13 | prec74 recipe | `--sole-in-mm L=8,R=-12` | the AND march survives the robot's narrow single-support window, shift ≥ 0.6 both feet, torso within 3 deg | | | | | **not held**: 2/3 never march (trips 8/8), s2 R only (5.9 cm, roll max 11.5 deg) |
| robot_legs_prec76_walk_ppsi_trim (+ _s1, _s2) | 11-13 | prec72_walk_ppsi recipe | `--stance-trim` (the firmware trim on the gait clock in the loop, #300) | stride1 0.3 robot R lift ≥ 3 cm and less torso tilt in ≥ 2 of 3 seeds, no new falls on the inset plant | | | | | **not held**: R lift up a little (stride1 0.3 robot 2.0 / 2.3 / 2.6 cm vs ppsi 1.6; min seed 1.4–2.0, < 3 cm) but torso tilt WORSE (12.3–13.7 vs 10.3 deg) and **backward lost 3/3** (dx −0.01..−0.03); x1.5 1/1, 0/0, 8/8 |
| robot_legs_prec77_walk_si_l3 (+ _s1, _s2) | 11-14 | prec72_walk_ppsi recipe | the 3 cm reference lift (`--mimic-lift 0.03 --swing-height 0.035`) | stride1/steps5 0.3 robot lift ≥ 3 cm on both feet in ≥ 2 of 3 seeds, x1.5 no worse than ppsi on the inset plant | | | | | seed 14 (224M of 300M, capped by the window): lift even but under 3 cm (stride1 0.3 robot 2.7 / 2.7 cm on C, ppsi 3.3 / 1.6), **x1.5 8/8** (ppsi 5/5), stride1 0.3 robot trips 8/8 (ppsi 0); s1, s2 and a full-length s14 (`_full`) run 11-14; **11-15, 3 full-length seeds (`_full`, s1, s2): not held** (0/3): R lift up on 3/3 (stride1 0.3 robot 2.0–2.2 cm on C vs 1.6) but < 3 cm on all; x1.5 8/8, 0/0, 0/0; stride1 0.6 refit falls 1–4/8 (ppsi 0) and tilt +1.7..+3.3 deg on 3/3 |
| robot_legs_prec78_walk_si_side (+ _s1, _s2) | 11-14 | prec72_walk_ppsi recipe | `--walk-submix 0.25,0.40` (sidestep share 25 → 40 %) | side L/R \|dy\| ≥ 0.15 on the inset plant in ≥ 2 of 3 seeds, backward kept | | | | | **not held** (0/3): side L / R \|dy\| 0.02–0.09 on C (ppsi 0.02 / 0.06); backward now falls 1–3/8 on 3/3; x1.5 5/5, 0/0, 5/5 |
| robot_legs_prec79_walk_si_slow (+ _s1, _s2) | 11-14 | prec72_walk_ppsi recipe | `--gait-freq 0.55,0.65` (was 0.7,0.8) | larger walking shift, R lift up, sidesteps \|dy\| ≥ 0.1 on the inset plant, ≥ 2 of 3 seeds, no new falls / pose trips | | | | | **not held** (0/3): steps5 shift no larger (−0.36..−0.51 / +0.29..+0.43 vs −0.49 / +0.51), R lift 1.6–2.1, sidesteps lost, 2/3 fail the walk test (fwd 0.45–0.64); **x1.5 0/0 on C 3/3** (ppsi 5/5) |
| robot_legs_prec80_walk_si_l3_scratch (+ _s1, _s2; pilot _p200) | 11-15 | prec77_walk_si_l3 recipe | **from scratch** (no `--init-from`), 500M (pilot: seed 17, 200M) | on C: steps5 robot \|shift\| ≥ 0.6 both feet, R lift ≥ 2.7 cm, side L/R \|dy\| ≥ 0.1, ≥ 2 of 3 seeds | | | | | **not held, 0 of 4 walk at all**: fwd +0.03 / +0.02 / +0.06 / −0.00 m in 4 s (parent +0.87..+0.71), stride1 / steps5 0.3 robot lift ≤ 0.7 cm both feet, no march; they stand (x1.5 8/8 on 3 of 4). The warm start is what makes the walk; from scratch at 500M the recipe finds only the stand |
| robot_legs_prec81_walk_si_scratch (+ _s1, _s2) | 11-15 | prec72_walk_ppsi recipe | **from scratch** (no `--init-from`), 500M | on C: steps5 robot \|shift\| ≥ 0.6 both feet, side L/R \|dy\| ≥ 0.1, ≥ 2 of 3 seeds | | | | | **not held, 0 of 3 walk at all**: fwd +0.06 / +0.09 / +0.09 m, lift ≤ 0.5 cm, side L +0.29–0.44 on s14 only (falls 5–8/8). **RL walk from scratch parked** (11-16) |
| robot_legs_prec82_walk_si_sw75 (+ _s1, _s2) | 11-16 | prec72_walk_ppsi recipe (warm start prec16) | `--mimic-sway 0.075` (a sway reference sized from the robot's measured single-support shift, 1.05–1.32 × 62 mm) | on C: steps5 0.3 robot \|shift\| ≥ 0.6 both feet, R lift ≥ 2.5 cm, ≥ 2 of 3 seeds, still WALKS, x1.5 no worse than 5/5 | | | | | **not held (0/3)**: steps5 shift on the weaker foot 0.38–0.47 (parent 0.49/0.51); R lift ≥ 2.5 on 1/3 (steps5); x1.5 worse on 2/3; **backward lost on 2/3** (−0.08, −0.00 m). Seed 17 extra agrees |
| robot_legs_prec83_walk_si_l3_sw75 (+ _s1, _s2) | 11-16 | prec77_walk_si_l3 recipe | `--mimic-sway 0.075` | on C: stride1 0.3 robot R lift ≥ 3 cm and steps5 \|shift\| ≥ 0.6 both feet, ≥ 2 of 3 seeds | | | | | **not held (0/3)**: stride1 robot R 2.2/1.8/2.2 cm (parent 2.0–2.2); shift on both feet on none; backward falls 4/8 and 6/8 on two seeds; stride1 0.6 refit falls 5 and 7/8 |
| robot_legs_prec84_walk_si_slow_sw75 (+ _s1, _s2) | 11-16 | prec79_walk_si_slow recipe (0.55–0.65 Hz) | `--mimic-sway 0.075` | on C: steps5 \|shift\| ≥ 0.6 both feet and side L/R \|dy\| ≥ 0.1, ≥ 2 of 3 seeds, x1.5 kept at 0/0 | | | | | **not held (0/3)**: shift on both feet on none; side \|dy\| ≤ 0.06; x1.5 0/0 kept on 1/3; backward lost on s1. **The sway does not move the shift; the inset-sole walk parked 11-17** |
| robot_legs_prec85_walk_sag (+ _s1, _s2; _s3 extra) | 11-17 | prec72_walk_ppsi recipe (warm start prec16) | plant: `--roll-play-deg` + `--sole-in-mm` → `--footoff-sag L=6.4,R=2.9` (PR #324, fixed) | on D (sag): steps5 0.3 robot \|shift\| ≥ 0.6 both feet, R lift ≥ 2.5 cm, WALKS, backward 0 falls, x1.5 no worse than the parent on D, ≥ 2 of 3 seeds | | | | | addendum 11-17, seeds 14 + 15 (s15 capped at 191M): **already not held (0 of 2 on shift and on R lift)**: steps5 on D shift −0.53/+0.42, −0.45/+0.57; R lift 2.3, 2.3 cm. Backward 0 falls on D (parent 2/8). Sidesteps on D +0.44/−0.29, +0.40/−0.42 (parent +0.02/−0.09). 11-18, all four seeds on D: shift −0.53/+0.42, −0.45/+0.57, −0.52/+0.39 (s17 −0.47/+0.43); steps5 R lift 2.3/2.3/2.4 (2.2); x1.5 0/0, 8/8, 0/0 (parent 8/8). **Not held, 0 of 3** |
| robot_legs_prec86_walk_sagdr (+ _s1, _s2; _s3 extra) | 11-17 | prec72_walk_ppsi recipe | plant → `--footoff-sag L=3.2:9.6,R=1.45:4.35` (DR 0.5–1.5×) | as prec85, and the gain holds on C and A as well | | | | | addendum 11-17, seed 14 only: shift on D −0.58/+0.37 (no); steps5 R lift 3.1 cm (yes); stride1 0.6 refit 7/8 falls on D; sidesteps on D +0.48/−0.42, on C +0.14/−0.11. 11-18, seeds 14/15/16 on D: shift −0.58/+0.37, −0.50/+0.33, −0.43/+0.54 (0 of 3); steps5 R lift 3.1/2.7/2.3 (2 of 3 ≥ 2.5; parent 2.1), stride1 robot R 1.3/1.3/1.6 (parent 1.6); extras s3–s5 shift ≤ 0.47 on the weaker foot, R 2.2–2.6. **Not held (shift 0 of 3)**; DR does not keep the sidesteps on C (side L −0.02 – +0.25) |
| robot_legs_prec87_walk_l3_sagdr (+ _s1, _s2; _s3 extra) | 11-17 | prec77_walk_si_l3 recipe (3 cm) | plant → the DR sag | on D: stride1 0.3 robot R lift ≥ 3 cm, steps5 shift ≥ 0.6 both feet, ≥ 2 of 3 seeds | | | | | addendum 11-17, seed 14 only: stride1 robot R lift 2.2 cm on D (no; parent 2.2–2.5); steps5 shift −0.54/+0.60 (closest yet, no); backward 0 falls on D; sidesteps on D +0.29/−0.45. 11-18, seeds 14/15/16 on D: stride1 robot R 2.2/1.8/1.8 (0 of 3 ≥ 3 cm); shift −0.54/+0.60, −0.43/+0.54, −0.54/+0.22 (0 of 3); s15 backward 8/8 falls on D. Extras s3–s5: R 2.0/2.5/1.8, shift ≤ 0.58. **Not held, 0 of 3** |
| robot_legs_prec88_march_both_sagdr (+ _s1, _s2; _s3 extra) | 11-18 | prec74_march_both recipe (init prec16) | plant: `--roll-play-deg` → `--footoff-sag L=3.2:9.6,R=1.45:4.35` (the march line re-opens for one night) | on D: march5 robot lifts BOTH feet ≥ 3 cm on every step, 0 falls, ≥ 2 of 3 seeds (parent 0/3, one-sided) | | | | | **not held (0/3)**: march5 robot on D lifts R only on every seed (R min 4.9 / 6.6 / 6.2 cm, s3 5.2; L ≤ 0.1 cm; shift on R-up 0.60 – 0.72; roll −5.0 to −7.3 deg, leaning over the stance foot); the same on A, B, C. x1.5 on D 8/8, 0/0, 0/0 (s3 8/8). **The march parks again 11-19** |
| robot_legs_prec89_march_ul_sagdr (+ _s1, _s2; _s3 extra) | 11-18 | prec73_march_ul recipe (init prec16, no AND term) | plant → the DR sag | as prec88 (parent 0/3, R only) | | | | | **not held (0/3)**: R only on every seed (R min 5.0 / 5.6 / 6.2, s3 4.5 cm; L ≤ 0.0); x1.5 on D 0/0 on all four |
| robot_legs_prec90_march_both_sagdr_i86 (+ _s1, _s2; _s3 extra) | 11-18 | prec88_march_both_sagdr (arm MB) | warm start robot_legs_prec86_walk_sagdr (a walk trained on the DR sag) instead of prec16 | as prec88, and more two-sided seeds than MB | | | | | **not held (0/3)**: R only on every seed (R min 4.9 / 5.9 / 5.3, s3 6.2; L ≤ 0.2); the sag-trained warm start changes nothing; s2 does not walk (fwd dx 0.32) |
| robot_legs_prec91_walk_sagdr_dw (+ _s1, _s2; _s3 extra) | 11-19 | prec86_walk_sagdr (GD) recipe | the stepper-shaped reference: `--mimic-dwell 0.3 --mimic-sway 0.075 --gait-freq 0.5,0.55` (double support, the same swing duration) | on D: steps5 0.3 robot shift ≥ 0.6 on both feet, WALKS, x1.5 no worse than GD, ≥ 2 of 3 seeds | | | | || **not held (1/3)**: steps5 shift on D (L-up / R-up) −0.64/+0.73, −0.54/+0.39, −0.57/+0.54 (s3 −0.53/+0.65); the one seed past 0.6 does NOT walk (walk → stop dx2.5 < 0.3) and is x1.5 6/8 (GD 0/8); 3 of 4 do not walk (slow clock: fwd dx +0.50 – +0.65 vs GD +0.96), side L lost on s14 and s17 (dy −0.01 / +0.01). **The clock-reference line is finished 11-20 (pre-committed)**; seeds 18 – 22 run 11-20 as replicates of the dwell effect only |
| robot_legs_prec92_walk_sagdr_sw75 (+ _s1, _s2; _s3 extra) | 11-19 | prec86_walk_sagdr (GD) recipe | `--mimic-sway 0.075` only (control: no dwell, the parent's clock) | the shift stays < 0.6 on the weaker foot (as prec82 on the inset sole) | | | | || **held (control, 3/3)**: shift on D −0.53/+0.29, −0.44/+0.53, −0.49/+0.35 (< 0.6 on the weaker foot on every seed); all three WALK, all six directions; x1.5 on D 0/8, 4/8, 0/8. s3 queued 11-20 |
| robot_legs_prec93_march_both_sagdr_dw (+ _s1, _s2; _s3 extra) | 11-19 | prec88_march_both_sagdr (MB) recipe | the stepper-shaped reference: `--mimic-dwell 0.3`, sway 0.035 → 0.075, `--gait-freq 0.5,0.55` | on D: march5 robot lifts BOTH feet ≥ 3 cm on every step, 0 falls, ≥ 2 of 3 seeds (MB 0/4) | | | | || **not held (0/4)**: march5 robot on D lifts R only on every seed (R min 5.0 / 5.9 / 5.4, s3 8.3 cm; L ≤ 0.2 cm; shift on R-up 0.68 – 0.75; roll −4.9 to −6.8 deg); none walks; side L lost on all four. **The march stays parked** |
| robot_legs_prec91_walk_sagdr_dw_s4 – _s8 (seeds 18 – 22) | 11-20 | prec91 recipe unchanged | none (replicates) | with DS at the same seeds: DW's median steps5 shift on D over seeds 14 – 21 exceeds DS's by ≥ 0.10 on BOTH feet (the dwell effect is real; a fact for the next reference, not a candidate) | | | | | |
| robot_legs_prec92_walk_sagdr_sw75_s3 – _s8 (seeds 17 – 22) | 11-20 | prec92 recipe unchanged | none (replicates; the control for the dwell) | as above | | | | | |
| robot_legs_prec86_walk_sagdr_s6, _s7 (seeds 20, 21) | 11-20 | prec86 recipe unchanged | none (replicates; GD at the same 8 seeds 14 – 21) | GD stays the walk pool on the sag plant (WALKS, six directions) | | | | | |

## Nights

*(the planner appends a "Night of YYYY-MM-DD" entry each morning: results,
what they mean, the decision, tonight's queue)*

### Night of 2026-10-21 (evaluated 2026-10-22)

All five jobs trained (600M steps each; t2k_s1 capped at 392M by the 05:00
cutoff) and refereed on main `b06c7c7`; no plant, servo or env change
landed upstream since, so they compare with the earlier get-up runs.

- **Prone: the feasible reference fixed it.** t3k 8/8 on both prone starts
  at 0.35 (s1k, the same recipe on the infeasible reference: 3/8);
  t3k_s1 6/8 and 7/8. Time to stand ~35 – 37 s.
- **Supine: the retrains broke the hold, not the rise.** Traced on the CPU
  referee (`--trace`): t1k, t2k and t2k_s1 rise to standing height at ~22 s
  in almost every seed, then fall 1 – 6 s after `recovered` hands control
  from reference + residual to the free policy. Counterfactuals: r5k,
  unretrained, scores 8/8 at 0.35 — the plant at 0.35 is not the problem;
  t1k and t2k score 0/8 at 0.05 too — the policies broke, not the
  conditions; with the 2 Hz servo lag still 0/8. The analytic rise is
  tracked fine (t2k reaches 0.39 m upright). Cause of the lost hold: open.
- **One policy for both starts.** The prone reference from 11.26 s is the
  supine reference from 0 s (the roll ends lying on the back, then the same
  seat push and rise). Started supine at that phase, t3k and t3k_s1 both get
  up 8/8 (24 s) and hold. A reference indexed from the episode start made
  this look like a separate problem (`recover_supine` 0/8). The referee now
  has it as `recover_supine_ph`.
- **t3k is friction-specific.** Refereed at 0.05: prone fall 6/8, supine ph
  2/8 (it stalls between the crouch hold and the rise, at 0.2 – 0.27 m,
  tipping back); at 0.5: 7/8 and 8/8. t3k_s1 more so: 2/8 and 0/8 at 0.05,
  7/8 and 8/8 at 0.5. The real gearbox friction is not
  measured (0.05 BAM, ~0.235 powered, 0.35 assumed), so a get-up that only
  works at 0.35 is not a result.

**Decision.** Drop the supine line: r5k (0.05-trained) stays the supine
specialist, and t3k covers supine through the phase. Arc step 1 is done;
step 3 is largely done without env work. Step 2 starts with friction:
`--joint-frictionloss-range` (per-env joint friction DR, training only) and
`eval_precision.py --joint-frictionloss` (the friction sweep), PR #139.

**Tonight (night 2)**, all on the t3k recipe (prone_ik reference, 0.35
nominal):

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_getup_u1k | u0k (t3k) | + friction DR 0.05 – 0.5 | lifts 0.05 to ≥ 7/8, keeps 0.35 ≥ 7/8 |
| 2 | robot_getup_u0k | t3k (t3k) | init p13k → t3k | control: more steps alone do not fix 0.05 |
| 3 | robot_getup_u2k | t3k (p13k) | + friction DR 0.05 – 0.5 | DR from p13k matches t3k at 0.35 and holds 0.05 |
| 4 | robot_getup_u1k_s1 | u1k | seed 1 | replicate |
| 5 | robot_getup_u0k_s1 | u0k | seed 1 | replicate (likely capped) |

**Tomorrow's evaluation** must referee each run at 0.05 and 0.5 as well as
its own 0.35: `cd ~/code/robot && .venv/bin/python sim/mjx/eval_precision.py
--run-name <run> --scenarios recover_supine_ph,recover_prone_fall
--joint-frictionloss 0.05` (and `0.5`) — CPU, ~10 min per run and value,
at most 12 workers in parallel. Baselines (supine ph, prone fall): t3k at
0.05 → 2/8, 6/8, at 0.5 → 8/8, 7/8; t3k_s1 at 0.05 → 0/8, 2/8, at 0.5 →
8/8, 7/8.

### Night of 2026-10-22 (evaluated 2026-10-23)

All five jobs trained the full 600M (the night started at 20:24 on Tom's
request, so u0k_s1 was not capped) and were refereed on main `02c2886` (#139:
no plant, servo or env change; the referee re-grades t3k 16/16 on supine ph +
prone fall today, so the comparison stands). The leftover fallback job
`t3k_fb1022s1` did not start (05:00 cutoff).

- **Every retrain collapsed, the control too.** u0k (t3k + a second 600M at
  the same 0.35) 0/8 on every start; u1k 0/8, u1k_s1 1/8, u0k_s1 0/8; u2k
  supine ph 5/8, prone 0/8. They get up (time to stand 23 – 39 s) and then
  fall, or park at ~0.29 m and never latch. The friction-DR hypothesis
  cannot be read from these scorecards: something shared broke them all.
- **Cause: the handover at `recovered`.** See Open questions. The env
  switches the action map (residual around the reference → full range
  around the default pose) and stops the tracking income exactly at the
  latch. The MJX eval shows the drift: `episode_recovered` falls from ~820
  to 340 – 470 over the 600M while `episode_reward` stays at ~18.5k.
  Counterfactual (CPU referee, the same policies, handover removed with
  `--rise-ref-hold`, sph / pf at 0.35): u0k 0/8, 0/8 → **8/8, 8/8**; u1k_s1
  1/8, 1/8 → 2/8, 7/8; u1k 0/8, 0/8 → 1/8, 4/8. t3k, which was trained
  with the handover and copes with it, gets slightly worse under hold (6/8,
  7/8 at 0.35; 0/8, 2/8 at 0.05), so hold is a training change, not a free
  referee win.
- **u0k under hold is friction-robust: 46/48** over 0.05 / 0.35 / 0.5 on
  both starts (0.05: 7/8, 8/8). t3k at 0.05 was 2/8, 6/8. More training at
  a single friction made the get-up itself robust; the handover hid it.
- **Friction DR: no measurable effect yet.** Graded with hold over the
  sweep: control pair u0k 46/48, u0k_s1 0/48; DR pair u1k 20/48, u1k_s1
  31/48. Seed variance swamps it. u2k (DR from p13k) is the flattest on the
  supine phase (5/8 at 0.05 and 0.35) but never stands from prone.

**Decision.** Fix the handover in training before anything else:
`--rise-ref-hold` (PR #140) keeps the residual reference map and the
tracking reward running after the held stand (the reference holds its
standing frame). The get-up policy holds the stand until a walker takes
over (arc step 4), which is how the deployment would run it anyway. Tonight
re-runs night 2's control and DR arms with hold (one variable each against
u0k and u1k), a seed replicate, and a fine-tune of u0k with hold.

**Tonight (night 3)**, all on the t3k recipe + `--rise-ref-hold`:

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_getup_v0k | u0k (t3k) | + hold | no drift: ≥ 7/8 both starts, `episode_recovered` stays ~800 |
| 2 | robot_getup_v1k | u1k (t3k) | + hold | DR without the handover: ≥ 7/8 both starts at 0.05/0.35/0.5 |
| 3 | robot_getup_v0k_s1 | v0k | seed 1 | replicate (u0k_s1 parked at 0.28 m) |
| 4 | robot_getup_v3k | v0k (u0k) | init t3k → u0k | fine-tuning the 46/48 policy with hold keeps ≥ 44/48 |
| 5 | robot_getup_v1k_s1 | v1k | seed 1 | replicate; at ~1 h 46 min per job it likely misses the 05:00 cutoff |

**Tomorrow's evaluation:** the referee picks hold up from each run's
config.json. Sweep every run at 0.05 and 0.5 as before; for comparison
with night 2 use the `scorecard_hold_partial` / `scorecard_fl*_hold_partial`
files in the u-runs (graded with `--rise-ref-hold`). Check the MJX
`eval/episode_recovered` curve: it should not fall.

### Night of 2026-10-23 (evaluated 2026-10-24)

All five jobs trained (v1k_s1 capped at 442M by the 05:00 cutoff) and were
refereed on main `f2da72e`. Upstream since the last plan: the as-built servo
IDs and calibration (#141, firmware/tools/docs and `current_budget.py`'s ID
map); no plant, servo-model or env change, so the runs compare with night 2.
The referee re-grades u0k with hold 16/16 at 0.35 today.

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5:

| run | 0.05 | 0.35 | 0.5 | sweep | parent (with hold) |
|---|---|---|---|---|---|
| v0k | 3/8 0/8 | 5/8 5/8 | 5/8 5/8 | 23/48 | u0k 46/48 |
| v1k | 1/8 1/8 | 7/8 4/8 | 7/8 5/8 | 25/48 | u1k 20/48 |
| v0k_s1 | 1/8 0/8 | 6/8 6/8 | 6/8 6/8 | 25/48 | — |
| v3k | 0/8 0/8 | 2/8 5/8 | 7/8 5/8 | 19/48 | u0k 46/48 |
| v1k_s1 (442M) | 3/8 3/8 | 8/8 5/8 | 7/8 5/8 | 31/48 | — |
| *prone_ik replayed, no RL* | 5/8 6/8 | 7/8 7/8 | 8/8 8/8 | **41/48** | |

- **Hold fixed the drift, not the score.** MJX `eval/episode_recovered`
  stays at ~950 – 1000 to the end in every run (u0k fell from ~820 to 340),
  and the referee counts no falls. But no run passes 7/8 on both
  starts: the hypotheses of v0k, v1k and v3k did not hold. Fine-tuning u0k
  with hold (v3k) lost its robustness (46/48 → 19/48). No hold run parks in
  every seed as u0k_s1 did, and the seed spread is narrower (19 – 31/48 vs
  0 – 46/48).
- **Where they fail: the crouch hold.** Traced (`--trace`, v0k at 0.35 and
  0.05, v1k_s1 at 0.05): every failing seed sits at the crouch hold (0.24 m,
  upright) and then, at 13 – 15 s into the seat push, drops to 0.20 m and
  tips back onto the seat, ending parked at 0.29 m tilted ~65°. The passing
  seeds go on to stand by the same timeline. At 0.05 a second mode appears:
  stand, then fall backwards after straightening.
- **The reference is the problem, and the RL made it worse.** The prone_ik
  reference replayed through the referee with zero action scores 41/48,
  better than every night-3 policy; its own failures are the same crouch
  tip-back (seeds 7/607/707) and, at 0.05, the fall after straightening. The
  crouch hold lifts the hands off the floor with the CoM 48 mm behind the
  sole centre (see "The centred crouch hold"). Keeping the hands down with
  the ankle at −35 (prone_ikc) removes every crouch failure of the replay
  (43/48). Ankle −35 alone, ankle −38, or ankle −35 with the arms overhead do
  not: seed 707 still tips back at 0.35 and stands 216/216 on the open-loop grid.
- **Friction DR**: with hold, the DR pair (25, 31/48) is slightly ahead of
  the control pair (23, 25/48), within seed variance.

**Decision.** Retrain on `getup_ref_v6ar_prone_ikc.npz` (arc step 2's
"fix the reference first"): v0k's and v1k's recipes with only the reference
changed, a seed replicate of each, and the residual scale (0.3 → 0.15) as
the next hardening variable, because every policy scored below its
reference's replay. From now on the morning evaluation also grades the
run's reference with `--ref-replay`: a policy must beat it.

**Tonight (night 4)**, all on the v0k recipe (t3k init, hold) with
`--rise-ref getup_ref_v6ar_prone_ikc.npz`:

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_getup_w0k | v0k (t3k) | ref → prone_ikc | crouch tip-back goes: ≥ 7/8 both starts at 0.35, ≥ 43/48 over the sweep |
| 2 | robot_getup_w1k | v1k (t3k) | ref → prone_ikc | as w0k; DR lifts 0.05 |
| 3 | robot_getup_w0k_s1 | w0k | seed 1 | replicate |
| 4 | robot_getup_w2k | w0k (t3k) | residual 0.3 → 0.15 | stays near its reference: ≥ 43/48 |
| 5 | robot_getup_w1k_s1 | w1k | seed 1 | replicate (capped at ~440M) |

**Night 4 re-ordered (2026-10-24, Tom): one-leg stands and short walks go
first.** Today's bench measured the body as built (the legs only, no pack, Pi,
head, neck or arms: [roll-compliance-2026-10-24.md](roll-compliance-2026-10-24.md)),
and Tom asked that tonight train single-leg stands on either foot and short
walks with a hard "every foot lifts ≥ 3 cm on every step" check on the
as-built plant. The queue for the night is therefore:

| order | run | what | steps |
|---|---|---|---|
| 1 | robot_legs_bal1 | `skills` family on `bimo_biped_v6legs.xml`: balance L/R 45 %, alternating-foot march 25 %, weight shift (sway) 15 % | 600M |
| 2 | robot_legs_walk1 | the c13 walking recipe on the as-built plant, init `robot_walk_c13`, graded by `walk_steps_L/R` | 400M |
| 3 | robot_legs_walk2 | walk1 with the swing-height targets raised (`--mimic-lift` 0.05 → 0.07, `--swing-height` 0.06 → 0.08) | 400M |
| 4 | robot_getup_w0k | **unchanged** (the get-up lead job of the table above; the plant and the DR of the first three jobs do not touch it) | 600M |

Moved to `night/queue/held/` with a `WHY-` note, **not deleted**, for the 07:30
planner to re-queue: w1k, w0k_s1, w2k, w1k_s1. The planner evaluates **both**
tracks tomorrow: the three new runs' scorecards (balance L/R, march, the
`walk_steps` rows with their per-step clearance) and w0k against the prone_ikc
replay as above; it re-queues the held get-up jobs behind the one-leg and
walk work it judges worth repeating, never over it (planner_prompt.md,
"Two tracks"). The new runs are on a different plant (1.475 kg, no arms): their
scorecards are not comparable with the ar-plant runs above, and the get-up
jobs still train on the ar plant, where get-up needs the arms.

**Tomorrow's evaluation:** the usual sweep (0.05 / 0.5 next to the 0.35
scorecard), plus `--trace` on any run under 7/8 to see whether the failures
moved off the crouch. Compare against the prone_ikc replay (43/48:
`sim/runs/diag_refreplay_prone_ik/scorecard_fl*_replay-getup_ref_v6ar_prone_ikc_partial.md`
in `~/code/robot`, local) and against the v-runs above.

### Night of 2026-10-24 (evaluated 2026-10-25)

All five jobs trained (three legs-track jobs, then w0k; `w0k_fb1024s1` is
`ensure_queue.sh`'s fallback top-up, the w0k recipe with seed 101) and were
refereed on main `8d7925b`. Upstream since the last plan: the legs-only plant
and its DR (#149, which the legs runs train on), the one-leg stand
experiment and firmware IMU roll balance (#151), the v6 roll zeros. The
get-up plant (`bimo_biped_v6ar.xml`), servo model and get-up env are unchanged,
so w0k compares with the v-runs.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5:

| run | 0.05 | 0.35 | 0.5 | sweep | compare |
|---|---|---|---|---|---|
| w0k | 7/8 7/8 | 8/8 8/8 | 8/8 8/8 | **46/48** | v0k 23/48; prone_ikc replayed 43/48 |
| w0k_fb1024s1 (seed 101) | 0/8 0/8 | 0/8 6/8 | 0/8 8/8 | 14/48 | — |

- **The centred crouch hold worked, and w0k beats its reference.** No
  crouch tip-back is left in w0k (v0k lost 6/16 there at 0.35), and 46/48 is
  above the zero-action replay of prone_ikc (43/48): the first policy trained
  with hold that adds something over its reference. It ties u0k-graded-with-hold
  (46/48), and unlike u0k it was trained that way.
- **The replicate stands, then tips.** Traced (`--trace`, supine ph at
  0.35, seeds 107/207/607): the same timeline as w0k up to standing (0.24 m
  crouch hold at 12 – 16 s, 0.40 m upright at ~23 – 26 s, `recovered` latched)
  and then, 1 – 3 s later, the pelvis drops to 0.29 m with up-z 0.5 and stays
  there to the end (the referee counts no fall in a recovery scenario). The
  supine-ph phase reaches the reference's arms-forward ending at ~26 – 28 s, which
  is where it goes. This is the failure the replay showed at 0.05 (falls after
  straightening), now seed-specific at every friction. Seed variance on this
  recipe is as large as before (46 vs 14/48).

**Decision.** Arc step 2 continues on prone_ikc. Friction DR (w1k) is the
next hardening variable; the residual scale (w2k) tests whether less authority
removes the stand-then-tip; a third seed (w0k_s1) says which of 46 and 14/48
is typical. All three are night 4's held jobs, re-queued unchanged behind the
legs track; w1k_s1 stays held. If w0k_s1 also tips after standing, the
reference's ending (the 2 s arms-forward ramp and the standing hold) is the
next thing to verify with `getup_ref_analytic.py verify` before more RL.

#### One-leg stands and short walks (as-built legs-only plant)

`bimo_biped_v6legs.xml` (1.50 kg, no arms): these scorecards are not
comparable with the ar-plant get-up runs, and not with the v5/v6 walkers.

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_bal1 | — (from scratch) | the plant + roll-play / torso / IMU DR | balance_L 7/8 (clear 100 %), **balance_R 0/8** (clear 41 %, longest one-foot run 0.9 s), march_in_place 5/8, march_10s 0/8 (peak 2.8 cm), hip_sway 6/8, stand_10s 7/8 | 25/96, falls 49 %, 159 W | hypothesis (balance L/R ≥ 90 % clear) **held one way round only** |
| robot_legs_walk1 | robot_walk_c13 (init) | the plant + DR, c13 recipe | line_1m 8/8, square_return 8/8, goal_home 7/8; walk_steps_L/R 0/8 (min peak 0.9 / 0.7 cm) | 74/160, falls 16 % | walks; fails the per-step rule |
| robot_legs_walk2 | walk1 recipe | swing targets `--mimic-lift` 0.05 → 0.07, `--swing-height` 0.06 → 0.08 | line_1m 5/8, square_return 7/8, goal_home 8/8; walk_steps_L/R 0/8 (min peak 0.8 / 0.9 cm); median swing peak 5.1 cm (walk1 3.9) | 68/160, falls 15 %, gait asym 30 % (walk1 11 %) | hypothesis (min clearance ≥ 3 cm) **not held** |

- **Balance is one-sided, and the asymmetry is the policy's.** bal1 holds
  the left foot up for 10 s (stands on the right) and cannot stand on the
  left. The plant is laterally symmetric (whole-body CoM y 0.25 mm at the
  home pose; the torso CoM DR is ±15 mm, symmetric), so this is a local
  optimum of the policy, not the body. bal1 also burns ~180 W standing (walk1
  ~70 W) with 0.7 rad/s of wobble, and its MJX eval reward flattened by a
  third of the 600M steps.
- **The walkers fail the per-step rule on two steps only.** Per-step sole
  peaks of the referee's `walk_steps` episodes (16 per run, logged by a
  wrapper around `walk_steps_swings`): every short step is either the
  **first** one after the walk command (0.4 – 2.5 cm, often a small tap of
  the wrong foot) or **the stop step** that begins within 0.4 s after the stop
  command (0.1 – 2 cm). Walk2's steady steps all peak 5 – 8.6 cm; walk1's
  3 – 5 cm with an occasional 2.2 – 2.5. Raising the swing targets lifted the
  steady steps and left the two transition steps where they were, because the
  gait shaping (`w_feet_phase`, `w_feet_air`, `w_mimic`) pays only under a
  moving command and the clock's swing target starts at zero.

**Decision.** Two new variables. `--w-low-swing` (PR #153, merged; both envs,
tests) charges every completed swing of ≥ 3 ticks its shortfall below 3 cm
under any command, which is the referee's rule as a training cost; tonight
brackets its weight (5, 15) on walk2's recipe. For balance, the mirror-symmetry
loss (`--w-mirror-loss 1.0`, the v22fix lineage's structural fix for
asymmetry) on bal1's recipe: the mirror maps build on the legs plant (12
policy joints, 165-d obs) and the assembled obs of mirrored episodes match to
0.002 (checked on CPU with the exact recipe).

#### Tonight (night 5)

Legs track first (Tom 2026-10-24), then get-up; ends ~05:50 (the last job may
be capped to ~520M by the runner's window budget).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_bal2 | bal1 (scratch) | + `--w-mirror-loss 1.0` | balance_R ≥ 6/8 with balance_L ≥ 6/8 |
| 2 | robot_legs_walk3 | walk2 (c13) | + `--w-low-swing 5` | walk_steps_L/R ≥ 6/8 each, line_1m / square_return / goal_home within 1/8 of walk2 |
| 3 | robot_legs_walk4 | walk2 (c13) | + `--w-low-swing 15` | as walk3; brackets the weight |
| 4 | robot_getup_w1k | v1k (t3k) | ref → prone_ikc (= w0k + friction DR) | ≥ 44/48, narrower seed spread |
| 5 | robot_getup_w2k | w0k (t3k) | residual 0.3 → 0.15 | ≥ 43/48, no stand-then-tip |
| 6 | robot_getup_w0k_s1 | w0k | seed 1 | replicate |

Preflight: PASS 6/6. Fallback: the w0k recipe.

**Tomorrow's evaluation:** get-up as before (sweep 0.05 / 0.5, `--trace` on
anything under 7/8; check whether failures are the stand-then-tip at the
reference's ending). Legs: bal2's balance_L/R against bal1; walk3/walk4's
`walk_steps_L/R` and their per-step peaks (the wrapper is
`walk_steps_swings`, printed per episode) against walk2, and whether the
penalty cost line_1m / square_return. Next legs candidates: bal1's recipe
initialised from a walker on the same plant (`--init-from robot_legs_walk1`,
for bal1's 49 % falls and 180 W stand), and the winner of walk3/walk4 with a
seed replicate.

### Night of 2026-10-25 (evaluated 2026-10-26)

All six jobs trained (three legs-track jobs, then w1k, w2k, w0k_s1; w0k_s1
capped at 592M by the runner) and were refereed on main `1db2851`. Upstream
since the last plan: firmware one-leg balance (gyro damping, abort policy,
#155/#158/#160), the arms print plate, the results page. No plant, servo or env
change for either track, so tonight's comparisons hold.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5 (CPU referee,
8 seeds each):

| run | 0.05 | 0.35 | 0.5 | sweep | compare |
|---|---|---|---|---|---|
| w2k (residual 0.15) | 8/8 7/8 | 8/8 8/8 | 8/8 8/8 | **47/48** | w0k 46/48; prone_ikc replayed 43/48 |
| w1k (w0k + friction DR) | 1/8 0/8 | 6/8 4/8 | 8/8 5/8 | 24/48 | w0k 46/48 |
| w0k_s1 (seed 1) | 0/8 0/8 | 1/8 8/8 | 7/8 8/8 | 24/48 | w0k 46/48, fb1024s1 14/48 |

- **Less authority won.** w2k is the best get-up so far and ends at 0.39 m
  in every supine-ph and prone-fall seed; even 0.05, where the reference
  replayed falls after straightening, is 15/16. One seed, so not yet a
  recipe result.
- **The w0k recipe's 46/48 was the lucky seed.** Three seeds: 46, 14, 24/48.
  w0k_s1 fails the same way as fb1024s1: it stands from supine ph at ~23 s,
  then sits at 0.31 m (mean end height; w0k and w2k 0.39). The reference
  itself stands 216/216 open loop and replays 43/48, so the tip after standing
  comes from the residual policy, not the reference's ending; I did not re-run
  `verify` (plant and npz unchanged since it passed).
- **Friction DR lost for the third time** (u1k 20/48 with hold, v1k 25/48,
  w1k 24/48, each below its no-DR sibling). The 0.05 end is reached better by
  staying near the reference (w2k) than by training across friction. The
  friction-DR line is dropped; w1k_s1 stays held.

**Decision.** Arc step 2 continues on w2k's recipe (prone_ikc, hold, residual
0.15). Two replicates (seeds 1 and 2) measure whether 0.15 narrows the seed
spread, the question the w0k recipe failed; w3k halves the residual again
(0.075) to bracket it. If the w2k replicates hold (≥ 40/48 each), the next
hardening variable is pushes (`--push-prob`), then arc step 4 (handover,
distil).

#### One-leg stands and short walks (as-built legs-only plant)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_bal2 | bal1 | + `--w-mirror-loss 1.0` | balance_L 5/8 (clear 74 %), **balance_R 0/8** (clear 35 %), march_in_place 7/8, hip_sway 8/8, weight_shift 3/8, stand_10s 8/8 | 31/96 (bal1 25), falls 24 % (49 %), 154 W | **not held** (balance_R ≥ 6/8): fewer falls, still one-sided |
| robot_legs_walk3 | walk2 | + `--w-low-swing 5` | line_1m 8/8, backward 2/8, square_return 8/8, goal_home 7/8; walk_steps_L/R 2/8, 0/8 (min peak 1.6 / 1.5 cm) | 77/160 (walk2 68), falls 18 %, gait asym 9 % (30 %) | **not held** (≥ 6/8 each), but the best walker on this plant |
| robot_legs_walk4 | walk2 | + `--w-low-swing 15` | line_1m 6/8, square_return 6/8, goal_home 5/8; walk_steps_L/R 0/8, 1/8 | 70/160, falls 20 % | **not held**; costs the walk rows |

- **The mirror loss was on and the asymmetry stayed.** bal2's
  `training/sym_loss` sits at 0.0045 – 0.0052 for the whole run (the policy's
  pre-tanh mean action is near-equivariant on the training distribution), yet
  balance_R is 0/8 and balance_L fell to 5/8. The plant is mirror-exact in
  what matters: joint ranges, axes, actuators and ctrlranges mirror, segment
  CoMs mirror within 2 – 3.6 mm laterally (tens of grams each), whole-body
  CoM y 0.25 mm. bal1 and bal2 both plateau within the first third of their
  steps, from scratch. Not yet explained; tonight tests the from-scratch start.
- **The penalty fixed the first step, not the stop step.** Per-step peaks of
  the referee's walk_steps episodes (16 per run, same seeds; `walk_steps_swings`
  wrapped to print each step):

  | run | first step: median, episodes < 3 cm | steady steps: min, median | stop step: median, episodes < 3 cm |
  |---|---|---|---|
  | walk2 | 1.6 cm, 14/16 | 1.0, 6.4 cm | 1.3 cm, 14/16 |
  | walk3 (w 5) | 2.6 cm, 9/16 | 3.2, 5.8 cm | 1.5 cm, 11/16 |
  | walk4 (w 15) | 3.0 cm, 8/16 | 2.9, 6.1 cm | 0.9 cm, 13/16 |

  The stop step (a closing shuffle that begins 0.06 – 0.36 s after the stop
  command) did not move between weight 5 and 15, so weight is not the lever.
  Either the transition is too rare in training (commands resample every
  2.5 – 4.5 s; a walk → stand switch is ~13 % of resamples) or the stand
  rewards pay more for closing the stance than the penalty costs. Tonight's
  walk5 tests the first.

**Decision.** walk3 is the walk line's parent. walk5 doubles the start/stop
transitions (`--cmd-resample-s 1.0,2.5`); walk3_s1 says whether walk3 vs walk4
is seed noise. bal3 starts bal2's recipe from walk3, a policy that already
alternates single support on both feet. If walk5's stop step stays low, the
next variable is the stand reward after a stop (or a referee question for Tom:
whether a closing step must clear 3 cm).

#### Tonight (night 6)

Legs track first (Tom 2026-10-24), then get-up; ends ~05:40 (the last job may
be capped near 590M).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_bal3 | bal2 (walk3) | + `--init-from robot_legs_walk3` | balance_R ≥ 6/8 with balance_L ≥ 6/8, falls ≤ 24 % |
| 2 | robot_legs_walk5 | walk3 (c13) | `--cmd-resample-s` 2.5,4.5 → 1.0,2.5 | stop step graded more often: walk_steps_L/R ≥ 4/8 each, walk rows within 1/8 of walk3 |
| 3 | robot_legs_walk3_s1 | walk3 | seed 1 | replicate |
| 4 | robot_getup_w2k_s1 | w2k | seed 1 | ≥ 40/48, no stand-then-tip |
| 5 | robot_getup_w3k | w2k (t3k) | residual 0.15 → 0.075 | ≥ 44/48 if nearness to the reference is the lever |
| 6 | robot_getup_w2k_s2 | w2k | seed 2 | replicate |

Preflight: PASS 6/6. Fallback: the w2k recipe.

**Tomorrow's evaluation:** get-up sweep at 0.05 / 0.5 for all three; the w2k
recipe's spread over 3 seeds decides whether pushes come next. Legs: bal3's
balance_L/R against bal2; walk5's per-step table (first / steady / stop)
against walk3, and walk3_s1 against walk3.

### Night of 2026-10-26 (evaluated 2026-10-27)

All six jobs trained the full budget (three legs-track jobs, then w2k_s1, w3k,
w2k_s2; the night ended 05:34) and were refereed on main `1689596`. Upstream
since the last plan: only the ledger and the results page. No plant, servo or
env change on either track, so the comparisons hold. This morning's code
(#162 + `0246410`) adds the push-stress grade and `--push-force` and changes
nothing a past run trained or was graded with.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5 (CPU referee,
8 seeds each):

| run | 0.05 | 0.35 | 0.5 | sweep | compare |
|---|---|---|---|---|---|
| w2k_s1 (seed 1) | 7/8 8/8 | 8/8 8/8 | 8/8 8/8 | **47/48** | w2k 47/48 |
| w3k (residual 0.075) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | w2k 47/48; prone_ikc replayed 43/48 |
| w2k_s2 (seed 2) | 6/8 7/8 | 8/8 7/8 | 8/8 7/8 | 43/48 | w2k 47/48 |

- **The residual 0.15 recipe holds over three seeds: 47, 47 and 43/48**
  (the w0k recipe at 0.3: 46, 14, 24). Less authority is what narrowed the
  spread. w2k_s2's misses still stand at ~23 s and then sink (mean end height
  0.36 m at 0.05 with 6/8 passing, so the misses end near 0.28 m). That is the
  old stand-then-tip, now in 1 – 2 seeds out of 8 instead of most of them.
- **0.075 swept clean** (48/48, end height 0.39 m everywhere), one seed. Over
  0.3 → 0.15 → 0.075 the referee keeps improving as the policy's authority
  shrinks, while the zero-authority replay is 43/48, so the optimum sits
  somewhere between 0 and 0.15.
- **The referee's pushes are too gentle to separate these policies.** The
  hardware-claim card pins 5 N shoves held one control step at 1 % per tick,
  and every w-run passes it. I graded harder shoves (`eval_precision.py
  --push-force/--push-prob`, new this morning, writes `scorecard_push<N>x<p>`;
  supine ph + prone fall at 0.35):

  | policy | 15 N @ 2 % | 30 N @ 2 % |
  |---|---|---|
  | w2k (0.15) | 12/16 | 2/16 |
  | w2k_s1 (0.15) | 8/16 | 2/16 |
  | w3k (0.075) | 8/16 | 1/16 |

  No run has trained with pushes since the campaign began (`--push-prob 0`),
  and the `--precision` preset's pushes are velocity kicks, which ignore a
  force setting. `train_mjx.py --push-force` now trains with shoves of the
  kind the grade uses (it turns the kicks off).

**Decision.** Arc step 2 moves to pushes, as planned once the w2k replicates
held. w4k trains w2k's recipe with 15 N shoves at 2 % (graded at 15 and 30 N,
plus the friction sweep), with a seed replicate. The parent is w2k, not w3k:
w2k has three seeds behind it and the best 15 N grade, and less authority
leaves the policy less room to catch a shove. w3k_s1 decides whether 0.075 is
a recipe. If pushes cost the sweep, the next variable is the residual with
pushes on (0.15 vs 0.3).

#### One-leg stands and short walks (as-built legs-only plant)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_bal3 | bal2 | `--init-from robot_legs_walk3` | balance_L 2/8 (clear 86 %), **balance_R 2/8 (clear 93 %)**, march_in_place 8/8, weight_shift 6/8, hip_sway 2/8, stand_10s 8/8 | 28/96 (bal2 31), falls 31 % (24 %), 90 W (154 W) | **not held** (≥ 6/8 each), but **the first two-sided balance**: bal1/bal2 had balance_R 0/8 at clear 35 – 41 % |
| robot_legs_walk5 | walk3 | `--cmd-resample-s` 2.5,4.5 → 1.0,2.5 | line_1m 7/8, backward 4/8, square_return 8/8, goal_home 8/8; walk_steps_L/R 0/8, 0/8 (min peak 0.6 cm) | 76/160 (walk3 77) | **not held**: the stop step did not move and the first step got worse |
| robot_legs_walk3_s1 | walk3 | seed 1 | line_1m 7/8, backward 7/8, square_return 8/8, goal_home 8/8; walk_steps_L/R 0/8, 0/8 (min peak 1.1 / 0.4 cm) | 78/160 | walks as well as walk3; walk3's walk_steps_L 2/8 was seed luck |

- **bal3 balances on either foot.** On each side the lifted foot is up for
  8.5 – 8.8 s of the 10 s window, with drift ≤ 2 cm and no falls. It fails
  the pass rule on brief touchdowns (lifted-foot contact 3 – 7 % against a
  5 % limit, longest unbroken one-foot run 3.5 – 4.3 s on average) and on
  clearance (86 – 93 % against 90 %). It also stands at 64 W (bal2 188 W).
  Starting from a walker, not the mirror loss, is what removed the
  one-sidedness. Its MJX eval reward flattened over the last quarter
  (1494 → 1482).
- **The stop step is the same ~1 cm closing shuffle whatever we change.**
  Per-step peaks of the walk_steps episodes (16 per run, same seeds;
  `walk_steps_swings` wrapped to print each step):

  | run | first step: median, episodes < 3 cm | steady steps: min, median | stop step: median, episodes < 3 cm |
  |---|---|---|---|
  | walk3 | 2.6 cm, 9/16 | 3.2, 5.8 cm | 1.5 cm, 11/16 |
  | walk3_s1 (seed 1) | 2.7 cm, 10/16 | 0.5, 6.3 cm | 0.9 cm, 13/16 |
  | walk5 (2× transitions) | 1.8 cm, 13/16 | 1.4, 6.1 cm | 0.7 cm, 13/16 |

  So far: the low-swing weight (5, 15), the seed and the number of
  transitions have all left the stop step at 0.7 – 1.5 cm. The recipe has no
  term that charges moving at a plain stand (`w_still`, which the deployed
  loco lineage has used at 0.1 since v18d, is off in the c13/legs recipe),
  while `w_pose` 0.3 pulls toward the home pose, so closing the stance with
  a shuffle costs nothing.

**Decision.** walk6/walk7 add `--w-still` 0.1 / 0.3 to walk3 (a bracket, read
through the per-step table). bal3_s1 checks that the walker start, not the
seed, made balance two-sided. If bal3_s1 holds, the next balance variable
targets the touchdowns. Tom has not answered the open referee question,
whether the closing step after a stop must clear 3 cm. It goes to him again
today.

#### Tonight (night 7)

Legs track first (Tom 2026-10-24), then get-up; expected end ~05:40 (the last
job may be capped near 590M).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk6 | walk3 (c13) | + `--w-still 0.1` | stop-step episodes < 3 cm ≤ 6/16; walk_steps_L/R ≥ 3/8 each; walk rows within 1/8 of walk3 |
| 2 | robot_legs_walk7 | walk3 (c13) | + `--w-still 0.3` | as walk6; brackets the weight |
| 3 | robot_legs_bal3_s1 | bal3 (walk3) | seed 1 | both sides clear ≥ 80 %, neither 0/8 |
| 4 | robot_getup_w4k | w2k (t3k) | `--push-prob` 0 → 0.02, `--push-force 15` | 15 N grade ≥ 15/16 (w2k 12/16), 30 N above 2/16, sweep ≥ 43/48 |
| 5 | robot_getup_w3k_s1 | w3k | seed 1 | ≥ 44/48 |
| 6 | robot_getup_w4k_s1 | w4k | seed 1 | replicate |

Preflight: PASS 6/6 (w4k resolves to `push_kick` False, 15 N, 0.02). Fallback:
the w2k recipe (three seeds behind it).

**Tomorrow's evaluation:** get-up: the friction sweep, plus the push-stress
grade (`eval_precision.py --run-name <run> --scenarios
recover_supine_ph,recover_prone_fall --push-force 15 --push-prob 0.02`, and
30) for all three, compared with w2k (12/16, 2/16) and w3k (8/16, 1/16).
Legs: the per-step table for walk6/walk7 against walk3; bal3_s1's
balance_L/R against bal3.

### Night of 2026-10-27 (evaluated 2026-10-28)

All six jobs trained (three legs-track jobs, then w4k, w3k_s1, w4k_s1; the
runner capped w4k_s1 at 585M; the night ended 05:40) and were refereed on
main `e502e18`. Upstream since the last plan: only the ledger and the results
page. No plant, servo or env change on either track, so the comparisons
hold. This morning's #163 (`--rise-ref-et-hold`) is training-only and off by
default; it changes nothing a past run trained or was graded with.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w4k (15 N training shoves) | 4/8 6/8 | 8/8 8/8 | 7/8 8/8 | 41/48 | 7/16 | 0/16 | w2k 47/48, 12/16, 2/16 |
| w4k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 13/16 | 2/16 | w2k_s1 47/48, 8/16, 2/16 |
| w3k_s1 (residual 0.075, seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 11/16 | 1/16 | w3k 48/48, 8/16, 1/16 |

- **Training with 15 N shoves did not harden the get-up.** The 15 N grade
  is 7 and 13/16 with training pushes against 12 and 8/16 without (w2k,
  w2k_s1), and 30 N stays at 0 – 2/16. One of the two push seeds also lost
  the 0.05 end (41/48). Hypothesis not held.
- **0.075 is a recipe:** 48/48 on both seeds, the only recipe with two clean
  sweeps. Its push grade (8 and 11/16) is no better than 0.15's.
- **Where the shoves win: after the stand, not during the rise.** Per-seed
  push-grade episodes (the referee's evaluate wrapped to print stand time,
  end height and the first drop below 0.8 of standing height after the
  stand):

  | policy, 15 N | stood | misses that stood, then sank | misses that never stood |
  |---|---|---|---|
  | w2k (supine ph / prone fall) | 8/8, 7/8 | 1, 1 (end ~0.28 m, 3 s after the stand) | 0, 1 (flat, 0.05 m: shoved off the roll) |
  | w4k | 8/8, 8/8 | 7, 2 (end ~0.28 m, 3.5 – 7 s after) | 0, 0 |

  Every sunk seed stands, then settles 3 – 7 s later into a ~0.27 m crouch
  and stays there with no fall counted. That is the same stand-then-sink the
  unlucky seeds showed without pushes (w0k_s1, w0k_fb1024s1, w2k_s2), so the
  shoves only expose it. The env explains why it is a stable place to end:
  the DeepMimic early termination (`--rise-ref-et 0.1`) only fires before
  the stand latch, and under `--rise-ref-hold` the joint and root tracking
  keep paying after it. A crouch 12 cm below the reference's standing frame
  is never ended and keeps partial income, and training shoves (w4k) pushed
  the policy into it more often (7/8 supine seeds against w2k's 1/8).

**Decision.** #163 adds `--rise-ref-et-hold`: with hold on, the termination
also runs after the latch (vs the reference's standing frame, 0.1 m), so
sinking out of the stand ends the episode. w5k = w4k + the flag (pushes on),
w6k = w2k + the flag (no pushes, a control: does the termination alone fix
the seed misses and lift the push grade?), w5k_s1 a replicate. The parent
stays w2k/w4k (residual 0.15) rather than 0.075: the authority to catch a
shove is the point tonight. If the post-latch termination holds, the next
step is arc step 4 (handover to the walker): in deployment, the standing
balance under shoves is the walker's job.

#### One-leg stands and short walks (as-built legs-only plant)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_bal3_s1 | bal3 | seed 1 | **balance_L 7/8 (clear 98 %), balance_R 8/8 (clear 99 %)**, march_in_place 8/8, hip_sway 8/8, weight_shift 2/8, stand_10s 8/8 | 41/96 (bal3 28), falls 34 %, 82 W | **held**, and the first policy that passes one-leg balance on both feet (≥ 6/8 each). bal3 was the unlucky seed |
| robot_legs_walk6 | walk3 | + `--w-still 0.1` | line_1m 3/8, backward 8/8, square_return 7/8, goal_home 7/8; walk_steps_L/R 0/8, 0/8 (min peak 0.7 / 0.5 cm) | 77/160 (walk3 77), falls 19 % | **not held**; line_1m fell 8/8 → 3/8 |
| robot_legs_walk7 | walk3 | + `--w-still 0.3` | line_1m 6/8, backward 7/8, square_return 8/8, goal_home 7/8; walk_steps_L/R 1/8, 0/8 (min peak 1.3 / 0.7 cm) | 79/160, falls 15 %, gait asym 14 % | **not held** (stop step unmoved) |

Per-step peaks of the walk_steps episodes (16 per run, same seeds;
`walk_steps_swings` wrapped to print each step):

| run | first step: median, episodes < 3 cm | steady steps: min, median | stop step: median, episodes < 3 cm |
|---|---|---|---|
| walk3 | 2.6 cm, 9/16 | 3.2, 5.8 cm | 1.5 cm, 11/16 |
| walk6 (w_still 0.1) | 2.1 cm, 12/16 | 0.4, 6.1 cm | 0.7 cm, 14/16 |
| walk7 (w_still 0.3) | 2.3 cm, 12/16 | 2.1, 6.0 cm | 0.6 cm, 14/16 |

- **Charging motion at the stand did not stop the shuffle either.** Five
  reward-side variables (low-swing 5 and 15, 2× transitions, w_still 0.1 and
  0.3) and a seed have left the stop step at 0.6 – 1.5 cm. Reading the env:
  at a plain stand every gait-shaping term is off (feet phase, mimic, feet
  air, symmetry are gated on `cmd_moving`) and `w_single_support` pays double
  support every tick, while the gait clock keeps running (the legs recipe
  does not set `--clock-freeze-stand`). A closing shuffle starting 0.06 –
  0.36 s after the stop is when that clock swings the trailing foot.
- The first step got worse in both (12/16 < 3 cm vs 9/16).

**Decision.** Balance: bal3_s2 decides whether bal3_s1's two-sided pass is
the recipe (2 of 3 seeds ≥ 6/8 each) before the next balance variable. Walk:
walk8 = walk3 + `--clock-freeze-stand` (an existing flag, the deployed loco
lineage's 2026-08-12 stand fix, mirrored in the referee's env): if the
running clock drives the shuffle, holding it at a stand removes it. If walk8
also leaves the stop step, the next lever is env work, a short "finish the
step" window after a stop in which the gait terms stay on. Tom's referee
question (must the closing step after a stop clear 3 cm?) is still open
after three days. Even if it is waived, the first step still fails (walk3
9/16, walk6/7 12/16).

#### Tonight (night 8)

Legs track first (Tom 2026-10-24), then get-up; expected end ~06:30 (the
last job may be capped).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_bal3_s2 | bal3 (walk3) | seed 2 | balance_L/R ≥ 6/8 each |
| 2 | robot_legs_walk8 | walk3 (c13) | + `--clock-freeze-stand` | stop-step episodes < 3 cm ≤ 6/16; walk_steps_L/R ≥ 3/8 each; walk rows within 1/8 of walk3 |
| 3 | robot_getup_w5k | w4k (t3k) | + `--rise-ref-et-hold` | 15 N ≥ 14/16, 30 N above 2/16, sweep ≥ 43/48 |
| 4 | robot_getup_w6k | w2k (t3k) | + `--rise-ref-et-hold` | sweep ≥ 47/48; 15 N above 12/16 without training pushes |
| 5 | robot_getup_w5k_s1 | w5k | seed 1 | replicate |

Preflight: PASS 5/5 (preflight now maps `--rise-ref-et-hold` into the env
it constructs). Fallback: the w2k recipe.

**Tomorrow's evaluation:** get-up: the friction sweep and the push grade at
15 and 30 N for all three, plus the per-seed sink check (stood, then below
0.8 of standing height). Legs: bal3_s2's balance_L/R against bal3 and
bal3_s1; walk8's per-step table against walk3.

### Night of 2026-10-28 (evaluated 2026-10-29)

All five jobs trained the full budget (bal3_s2, walk8 at 400M, then w5k,
w6k, w5k_s1; the night ended 04:58) and were refereed on main `7382499`.
Upstream since the last plan: only the ledger and the results page. No plant,
servo or env change on either track, so the comparisons hold. This
morning's #164 (`--stop-grace-s`) is reward-only and off by default. It
changes nothing a past run trained or was graded with.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w5k (shoves + ET after the latch) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **14/16** | 4/16 | w4k 41/48, 7/16, 0/16 |
| w5k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 4/16 | w4k_s1 48/48, 13/16, 2/16 |
| w6k (ET after the latch, no shoves) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 11/16 | 1/16 | w2k 47/48, 12/16, 2/16 |

- **The post-latch termination closed the sink, but only with training
  shoves.** w5k's hypothesis held on both seeds: the sweep is clean, and
  the 15 N grade is 14 and 16/16, against 7 and 13 with shoves alone (w4k)
  and 12 and 8 with neither (w2k). Per-seed traces at 15 N (stood, then
  below 0.8 of standing height): w4k 9 sinks in 16, w5k 1, w5k_s1 0. The
  control w6k (termination, no shoves) also swept clean (48/48, w2k's
  seeds were 47, 47, 43), but its 15 N grade did not rise (11/16, 4 sinks).
  The termination alone does not teach the policy to hold a shoved stand.
  Shoves without the termination pushed it into the crouch (w4k). Together
  they hold. The miss left at 15 N is the same prone seed every time: shoved
  off the roll, never stands (w2k had it too).
- **30 N is where it fails now: on the prone roll, not after the stand.**
  Over w5k and w5k_s1 (32 episodes): 8 pass; 13 never stand (11 of them
  prone fall, shoved off the roll); 7 stand and then sink to 0.27 – 0.32 m;
  4 stand and then go down flat. Under 30 N the weak phase is the prone
  roll.
- The MJX curves show nothing new: `eval/episode_recovered` ~900 – 1000 at
  the end, as for w4k.

**Decision.** The w5k recipe is the get-up (two clean sweeps, the best push
grade so far) and the new fallback. Arc step 2 continues on the one gap the
grade shows: train at the force that breaks it. w7k = w5k with 30 N training
shoves, w8k = 22 N (a bracket: friction DR failed three times by asking too
much, so a half step guards against that), w7k_s1 a replicate. Arc step 4
(handover, distil, SIL) needs a body that exists: the get-up trains on the
arms body with STS3250 knees, and the as-built robot is the legs-only plant
with STS3215 knees (#147). A distil of w5k_s1 is ready to queue once Tom says
the arms body is still the target.

#### One-leg stands and short walks (as-built legs-only plant)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_bal3_s2 | bal3 | seed 2 | balance_L 6/8 (clear 95 %), **balance_R 0/8 (clear 24 %)**, march_in_place 8/8, hip_sway 2/8, weight_shift 0/8, stand_10s 8/8 | 24/96 (bal3 28, bal3_s1 41), falls 28 %, 90 W | **not held**: one-sided again |
| robot_legs_walk8 | walk3 | + `--clock-freeze-stand` | line_1m 7/8, backward 5/8, square_return 8/8, goal_home 8/8, sidestep 8/8 8/8; walk_steps_L/R 0/8, 0/8 (min peak 0.9 / 1.3 cm) | 81/160 (walk3 77), falls 16 % | **not held**: walk rows fine, stop step unmoved, first step worse |

Per-step peaks of the walk_steps episodes (16 per run, same seeds;
`walk_steps_swings` wrapped to print each step; walk3 re-run this morning,
identical to 10-26):

| run | first step: median, episodes < 3 cm | steady steps: min, median | stop step: median, episodes < 3 cm |
|---|---|---|---|
| walk3 | 2.6 cm, 9/16 | 3.2, 5.8 cm | 1.5 cm, 11/16 |
| walk8 (clock freeze) | 1.9 cm, 15/16 | 3.7, 5.9 cm | 0.9 cm, 12/16 |

- **The balance recipe is one seed in three.** Over bal3, bal3_s1 and
  bal3_s2 the balance rows are (2, 2), (7, 8), (6, 0). Across all five
  balance runs (bal1, bal2 and the three bal3 seeds), balance_R is the
  weak side in four. The walker start makes a two-sided policy possible
  but does not make it reliable. bal3_s1 remains the only policy that passes
  on both feet.
- **Holding the clock did not stop the shuffle either.** Seven variables now
  (low-swing 5 and 15, 2× transitions, w_still 0.1 and 0.3, clock freeze,
  seed) leave the stop step at 0.6 – 1.5 cm. The env explains why
  (`env_mjx.step`): `w_low_swing` charges a 1 cm shuffle once (2/3 × 5),
  but at a plain stand `w_single_support` pays double support every tick,
  feet-air and swing-height pay nothing, and `w_pose` pulls the feet home.
  A quick low shuffle is the cheapest way to close the stance. A 3 cm step
  needs more ticks in single support, and every one of them costs.

**Decision.** Walk: #164 adds `--stop-grace-s`. For that long after a
moving command, the reward gating treats the command as a walk (feet air,
swing height, cadence, symmetry, single support; the stand terms stay off).
It is reward-only: the obs, the clock freeze and the referee are unchanged.
walk9 = walk3 + 0.4 s (the referee's tail), walk9_s1 a replicate (walk
seeds vary: walk3 2/8 vs walk3_s1 0/8). The first step (a 2 cm tap within
50 ms of the walk command) is left for after the stop step. Balance: bal4
trains a second 600M from bal3_s1, the passing policy. Either the bal
recipe has a one-sided optimum that training finds from anywhere, or a
two-sided start keeps both sides. Tom's referee question (must the closing
step clear 3 cm?) is still open after four days.

#### Tonight (night 9)

Legs track first (Tom 2026-10-24), then get-up; expected end ~05:45 (the
last job may be capped).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk9 | walk3 (c13) | + `--stop-grace-s 0.4` | stop-step episodes < 3 cm ≤ 6/16 (walk3 11/16); walk rows within 1/8 of walk3 |
| 2 | robot_legs_walk9_s1 | walk9 | seed 1 | replicate |
| 3 | robot_legs_bal4 | bal3_s1 (bal3_s1) | init walk3 → bal3_s1 | both sides stay ≥ 7/8; falls (34 %) and weight_shift (2/8) improve |
| 4 | robot_getup_w7k | w5k (t3k) | `--push-force` 15 → 30 | 30 N ≥ 8/16, 15 N ≥ 14/16, sweep ≥ 43/48 |
| 5 | robot_getup_w8k | w5k (t3k) | `--push-force` 15 → 22 | 30 N above 4/16, 15 N ≥ 14/16, sweep ≥ 43/48 |
| 6 | robot_getup_w7k_s1 | w7k | seed 1 | replicate |

Preflight: PASS 6/6 (preflight now maps `--stop-grace-s` and
`--clock-freeze-stand` into the env it constructs; each job's arg line
also parses through `train_mjx.make_parser`). Fallback: the w5k recipe.

**Tomorrow's evaluation:** get-up: the friction sweep and the push grade at
15 and 30 N for all three, with the per-seed trace (never stood / sank / fell)
at 30 N. Legs: the per-step table for walk9/walk9_s1 against walk3; bal4's
balance_L/R against bal3_s1.

### Night of 2026-10-29 (evaluated 2026-10-30)

All six jobs trained (walk9, walk9_s1, bal4, then w7k, w8k, w7k_s1; the
runner capped w7k_s1 at 592M; the night ended 05:42) and were refereed on
main `85c6c84`. Upstream since the last plan: #165 (firmware: a same-side
`pose ... B` continues the running balance), the ledger and the results page.
No plant, servo or env change on either track, so the comparisons hold.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w7k (30 N training shoves) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 15/16 | 5/16 | w5k 48/48, 14/16, 4/16 |
| w7k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 16/16 | 6/16 | w5k_s1 48/48, 16/16, 4/16 |
| w8k (22 N) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 16/16 | 3/16 | w5k 48/48, 14/16, 4/16 |

Per-seed trace of the 30 N grade (the referee's evaluate wrapped to print
the stand time, the first drop below 0.8 of the stand height after it, and
the end height; 16 episodes per run):

| policy, 30 N | pass | never stood (of them prone) | stood, then down flat | stood, then sank to ~0.28 m |
|---|---|---|---|---|
| w5k + w5k_s1 (night 8) | 8/32 | 13 (11) | 4 | 7 |
| w7k + w7k_s1 | 11/32 | 11 (8) | 6 | 4 |
| w8k | 3/16 | 7 (5) | 3 | 3 |

- **Training at the grade's force barely moved the grade.** 30 N goes from
  4 and 4/16 to 5 and 6/16 (w7k, w7k_s1); 22 N gives 3/16. Hypothesis
  (≥ 8/16) not held on either. Nothing else moved: all three sweep 48/48,
  15 N is 15 – 16/16, and the MJX curves end lower than w5k's
  (`eval/episode_recovered` ~360 – 400 at 30 N, ~710 at 22 N) because
  training shoves end more episodes, not because the policies got worse.
- **The misses are structural.** Half the prone episodes at 30 N still never
  stand. They end flat at 0.05 m: shoved off the 11 s roll, while the
  time-indexed reference moves on to the seat push. There is no state to
  return to, and the 45 s episode has no time for a second attempt. A
  bigger shove in training cannot teach a retry. The real fix would be a
  restart of the reference from the IMU's lying orientation, which belongs
  to the deployment's phase choice (arc step 3). 30 N @ 2 % is a shove a
  second for 45 s, six times the hardware claim's force, so arc step 2
  stops here: **the w5k recipe stays the get-up** (w7k is equal within
  seeds and not worth its extra force).
- **#147: the analytic reference stands on the as-built knees.**
  `getup_ref_analytic.py verify --seq prone_ikc` with the as-built servo set
  (STS3250 at the hip rolls only, STS3215 knees; `G.PJ_DEFAULT` swapped,
  nothing else) stands **144/216** open loop: 72/72 at friction 0.35 and
  0.5, 0/72 at 0.05 (with the design's STS3250 knees it is 216/216). The
  0.05 trace runs the whole roll, the seat push and the rise to 0.39 m
  upright, then tips backwards during the final 1 s "straight" key. That is
  the same failure `rise_keys` documents for faster rises at 0.05, and it
  happens after the stand, where the ET-after-latch policies already hold
  where their replay does not. The rise's static load explains it: along the
  analytic rise the knee's gravity torque is 0.2 – 0.3 of the STS3215's
  stall (0.27 at the centred crouch hold), so the softer knee is not
  stall-bound. #147's evidence (STS3215 knees stall at a 0.27 m crouch;
  g4 0/8) was taken on the hand-tuned, torque-marginal rise of 10-11 – 10-13.
  The servo envelope is the only thing changed here, not the knee servo's
  mass in the plant.

**Decision.** Get-up tonight trains the w5k recipe on the as-built servos
(drop `--servo-3250 knee`; the referee inherits the run's servo set): w9k
from t3k, w10k from w5k_s1 (does the best design-servo policy adapt in one
budget?), w9k_s1 a replicate. If they hold, the robot's get-up needs no new
knee servos, and #147 can close the other way. Arc step 4 (distil, SIL)
then goes on the as-built body. Fallback stays the w5k recipe.

#### One-leg stands and short walks (as-built legs-only plant)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_walk9 | walk3 | + `--stop-grace-s 0.4` | line_1m 4/8, backward 6/8, square_return 8/8, goal_home 8/8, sidestep 8/8 8/8; walk_steps_L/R **3/8, 2/8** (min peak 2.5 / 1.8 cm) | 80/160 (walk3 77), falls 15 % | **held on the stop step** (4/16 low vs 11/16); walk rows not: line_1m 8/8 → 4/8 |
| robot_legs_walk9_s1 | walk9 | seed 1 | line_1m 1/8, backward 5/8, square_return 8/8, goal_home 7/8, sidestep 7/8 8/8; walk_steps_L/R 2/8, 3/8 (min peak 2.3 / 2.6 cm) | 71/160, falls 16 %, gait asym 17 % | stop step **replicates** (6/16 low); line_1m worse |
| robot_legs_bal4 | bal3_s1 | init walk3 → bal3_s1 | balance_L 7/8 (clear 98 %), **balance_R 1/8 (clear 56 %)**, march_in_place 8/8, hip_sway 6/8, weight_shift 4/8, stand_10s 8/8 | 34/96 (bal3_s1 41), falls 33 % | **not held**: training on from the two-sided pass turned it one-sided |

Per-step peaks of the walk_steps episodes (16 per run, same seeds;
`walk_steps_swings` wrapped to print each step; the tool reproduces the
ledger's walk3 row exactly):

| run | first step: median, episodes < 3 cm | steady steps: min, median | stop step: median, episodes < 3 cm |
|---|---|---|---|
| walk3 | 2.6 cm, 9/16 | 3.2, 5.8 cm | 1.5 cm, 11/16 |
| walk9 (stop grace 0.4 s) | 3.0 cm, 7/16 | 2.8, 6.3 cm | **4.6 cm, 4/16** |
| walk9_s1 | 2.4 cm, 10/16 | 3.8, 6.5 cm | **3.8 cm, 6/16** |

- **The stop window worked where seven reward variables had not.** The
  closing step clears 3 cm in 10 – 12 of 16 episodes on both seeds (walk3
  5/16), and walk_steps is 5/16 on both seeds, the best of the line. Tom's
  open question (must the closing step clear 3 cm?) is now less pressing:
  the policy can be trained to do it.
- **The first step is the gate now** (7 and 10/16 below 3 cm). A
  counterfactual on the CPU referee: the walk_steps scenario jumps the gait
  clock to the lead foot's swing at the walk command. Leaving the clock
  running instead moves walk9 only to 6/16 (median 3.8 cm) and walk3 to
  8/16. The jump is a small part of it, so a training-side phase reset is
  not worth an env change.
- **line_1m drifts sideways**: 4/8 and 1/8 (walk3 8/8, walk3_s1 7/8), no
  falls; the misses cross 1 m with y 15 – 41 cm (pass < 15 cm; walk3's mean
  7 cm). It shows on both seeds, so it is probably the window's, but two
  seeds are not enough to say so. walk9_s2 tonight.
- **Balance has a one-sided optimum.** A second 600M from bal3_s1, the only
  two-sided pass, lost balance_R (8/8 → 1/8) while weight_shift and
  hip_sway rose. Over six balance runs balance_R is the weak side in five.
  The asymmetry is not in the DR: the torso-CoM offset is ± in both envs
  (`env_mjx.domain_randomize`, `walker_env`), and so are the IMU mount and
  the roll lash. It needs a diagnosis by day, not another GPU night.
  bal3_s1 stays the balance policy for a floor test (Tom's call).

**Decision.** Walk: walk9 is the walk line's parent. walk9_s2 gives a third
seed for the stop step and the line_1m drift. walk10 = walk9 with
`--w-low-swing` 5 → 10, the one lever with a dose response on the first
step (w 0 / 5 / 15: 14, 9, 8 of 16 low). walk4's cost on the walk rows came
before the stop window existed. No balance job tonight.

#### Tonight (night 10)

Legs track first (Tom 2026-10-24), then get-up; expected end ~04:50.

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk9_s2 | walk9 (c13) | seed 2 | stop-step episodes < 3 cm ≤ 6/16; line_1m says whether the drift is the recipe's |
| 2 | robot_legs_walk10 | walk9 (c13) | `--w-low-swing` 5 → 10 | first-step episodes < 3 cm ≤ 4/16; walk_steps_L/R ≥ 4/8 each; walk rows within 1/8 of walk9 |
| 3 | robot_getup_w9k | w5k (t3k) | knee servos STS3250 → STS3215 (as built) | sweep ≥ 40/48, 15 N ≥ 12/16 on the as-built servos |
| 4 | robot_getup_w10k | w9k (w5k_s1) | init t3k → w5k_s1 | sweep ≥ w9k's, 15 N ≥ 12/16 |
| 5 | robot_getup_w9k_s1 | w9k | seed 1 | replicate |

Preflight: PASS 5/5. Fallback: the w5k recipe (unchanged).

**Tomorrow's evaluation:** get-up: the friction sweep and the 15 / 30 N
grades for w9k, w10k and w9k_s1 against w5k / w5k_s1. If the 0.05 end fails,
look at where (the final straightening, as in the open-loop replay?).
Legs: the per-step table for walk9_s2 and walk10 against walk9, and
line_1m's y at 1 m.

### Night of 2026-10-30 (evaluated 2026-10-31)

All seven jobs ran (walk13_fit, the walk12_full distil, walk13_fit_s1, the
walk13_fit distil, then w9k, w10k, w9k_s1; the night ended 04:54) and were
refereed on main `ca708b0`. Upstream since the last plan: on 10-30 Tom
handed the legs night to the Claude Code robot session, which replaced the
planned walk9_s2 / walk10 with the **deploy-first legs recipe** (#169, #172:
`--action-map full --ctrl-within-stops --servo-kp-scale asbuilt --quantize`,
the stock P32 / D32 the robot runs), trained walk11_full / walk12_full by
day, and fitted the legs plant to the 10-30 flight-recorder stands (#179:
roll play 0.5 – 2°, backlash 0 – 0.25°, zero offset ± 2°). **The legs
comparisons against walk3 / walk9 no longer hold**: the action map, the gains
and the training plant all changed. The get-up plant, servos and env did not
change, so the get-up comparisons hold. No new moving flight-recorder data
since the fit (the overnight 10-31 session is idle ticks only), so the fitted
flags stay.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each; every run on the
as-built servo set, STS3215 knees):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w9k (as-built knees, init t3k) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 3/16 | w5k 48/48, 14/16, 4/16 |
| w10k (init w5k_s1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 2/16 | w9k 48, 16, 3 |
| w9k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 15/16 | 4/16 | w5k_s1 48, 16, 4 |

- **The get-up does not need STS3250 knees.** All three runs on the
  as-built servos match the design-servo recipe on every grade. The
  open-loop reference failed at friction 0.05 (it tips back at the final
  straightening). The policies hold that stand on every seed, as the
  ET-after-latch policies did on the design servos. Times are unchanged
  (supine ph up in 22 – 24 s, prone 34.5 – 35.5 s). The MJX curves end
  where w5k's did (`eval/episode_recovered` 830 – 930, w5k 915). One caveat
  for #147: the plant changes only the knee servo's torque–speed envelope.
  The STS3215's lower mass is not modelled, and that would only help.
- **The warm start does not matter** (w10k from w5k_s1 = w9k from t3k).
- 30 N stays at 2 – 4/16, the structural miss of 10-29 (shoved off the
  time-indexed roll), as expected.

**Decision.** #147 can close the other way: no knee servo order for the
get-up. Arc step 2 on the as-built servos is done. What is left before a
get-up can deploy is the deploy contract the legs track adopted on 10-30. The
get-up still trains with `--servo-kp-scale robot`, which leaves the hip
pitch, hip yaw and ankle pitch at 1×, softer than the robot's real P32
(`asbuilt` = 2.8×). It also trains without the encoder quantizer and with
targets allowed past the stops. Tonight: w11k = w9k with `asbuilt` gains, and
w12k = w11k plus `--quantize --ctrl-within-stops`. The reference touches the
hip pitch −120°, knee −130° and ankle −40° stops, so the clip removes the
margin to push past them, which is the risk being tested. Also tonight, the
first distil of a get-up (w9k → (128, 128), arc step 4). The body question
from 10-28 is still Tom's: every get-up trains on the arms body, and the
as-built robot has no arms.

#### One-leg stands and short walks (as-built legs-only plant, deploy-first)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_walk13_fit | walk12_full (init) | the fitted plant's DR (play 0.5 – 2°, backlash 0 – 0.25°, zero offset ± 2°) | line_1m 4/8, backward 2/8, square_return 6/8, goal_home 7/8, sidestep 7/8 8/8, stand_10s 8/8, stand_off 6/8; walk_steps_L/R 3/8, 1/8 (min peak 2.0 / 1.7 cm) | 67/160, falls 22 %, 102 W | walk_steps ≈ walk12_full's partial (3/8, 2/8); no full card for walk12_full to compare |
| robot_legs_walk13_fit_s1 | walk13_fit | seed 1 | line_1m 4/8, backward 4/8, square_return 7/8, goal_home 7/8, sidestep 8/8 8/8, stand 8/8, stand_off 6/8; walk_steps_L/R **4/8**, 1/8 (min peak 3.0 / 1.5 cm) | **70/160**, falls 21 %, 97 W | the best full-map teacher |
| robot_legs_walk11_full_s128r24 | walk11_full | (distil) | walk_steps 1/8, 3/8; stand_10s 8/8, stand_off 2/8; square_return 6/8 | 56/160, falls 32 %, 138 W | student |
| robot_legs_walk12_full_s128r24 | walk12_full | (distil) | walk_steps 0/8, 1/8; stand_10s 7/8, stand_off 3/8 | 46/160, falls 36 %, 154 W | student (teacher partial: walk_steps 3/8, 2/8, stand 8/8) |
| robot_legs_walk13_fit_s128r24 | walk13_fit | (distil) | walk_steps 3/8, **0/8**; stand_10s 8/8, stand_off 5/8; square_return 2/8 (teacher 6/8) | 52/160 (teacher 67), falls 34 % (22 %), **171 W (102 W)** | student: loses 15 seed-passes and doubles the power |

- **Distillation is the legs track's gate now, not the teacher.** All three
  students lose 10 – 15 seed-passes to their teachers and draw 1.4 – 2× the
  power (stand_10s: 213 W vs the teacher's 80 W). A student that hunts
  around its target looks like that. The distil logs say why. The stock
  recipe (512 envs × 4 chunks × 64 steps × 24 rounds = 3.1M env steps,
  136 s on Warp) ends at val_mse **0.0071** with bc_loss 0.0068, which means
  the student underfits. It is not overfitting. The v5 students on the same
  recipe reached **0.0006** (loco_v41rsi_b_s128r24) and 0.0011
  (v22fix_e_s128), 6 – 12× tighter. In their own rollouts the legs students
  fall in ~300 of 512 slots per round, against the teacher's 61 in round 0.
  The teacher's actions are harder to fit (the stiffer asbuilt gains and the
  quantizer may both make the teacher's actions busier). Whether the limit is
  the SGD or the data is untested, so tonight tests both on the walk13_fit
  teacher against its stock student: `--epochs 24` (4× SGD) and
  `--envs 2048` (4× fresh data per round). Each is a few GPU minutes.
- walk_steps_R is the weak side on every legs run tonight (1/8, 1/8, 0/8;
  min peak 1.5 – 1.7 cm). That is the same side as balance_R's one-sided
  optimum, and the 10-30 fit found an L/R asymmetry (~2° roll zero, or a
  softer left outer edge, and torso CoM 6.8 mm right). The per-step table
  (first step vs stop step) was not run this morning: it is the first job
  for tomorrow's evaluation.

**Decision.** The legs teacher line continues from the best full-map
teacher. walk14 is a second 400M from walk13_fit_s1 (the first 400M on the
fitted plant started from a teacher that trained on the wrong play), and
walk14_s1 is a replicate. Both are distilled with the stock recipe. The
best existing teacher, walk13_fit_s1, gets its first student tonight. The
two distil variants above run on walk13_fit. Tomorrow, re-distil the best
teacher with whichever recipe wins.

#### Tonight (night 11)

Legs first (Tom 2026-10-24 / 10-30), then get-up. Expected: the legs block
~22:00 – 00:10 (two 400M teachers ~48 min each; five distils of 3 – 10 min),
then the get-up distil and three 600M get-up jobs (~1.7 h each), ending
~05:30.

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk13_fit_s1_s128r24 | walk13_fit_s1 | (stock distil) | a deployable student of the best teacher |
| 2 | robot_legs_walk13_fit_s128r24e24 | walk13_fit_s128r24 | `--epochs` 6 → 24 | underfit: val_mse well below 0.007, watts toward ~100 W, ≥ 60/160 |
| 3 | robot_legs_walk13_fit_s128r24n2048 | walk13_fit_s128r24 | `--envs` 512 → 2048 | data coverage: ≥ 60/160, falls toward the teacher's 22 % |
| 4 | robot_legs_walk14 | walk13_fit_s1 (walk13_fit_s1) | init walk12_full → walk13_fit_s1 | not converged on the fitted plant: ≥ 75/160, walk_steps_R ≥ 3/8 |
| 5 | robot_legs_walk14_s128r24 | walk14 | (stock distil) | |
| 6 | robot_legs_walk14_s1 | walk14 | seed 1 | replicate |
| 7 | robot_legs_walk14_s1_s128r24 | walk14_s1 | (stock distil) | |
| 8 | robot_getup_w9k_s128r24 | w9k | (stock distil, gate supine ph + prone fall) | the residual get-up survives distillation: ≥ 14/16 at 0.35 |
| 9 | robot_getup_w11k | w9k (t3k) | `--servo-kp-scale robot` → `asbuilt` | sweep ≥ 46/48, 15 N ≥ 14/16 on the robot's gains |
| 10 | robot_getup_w12k | w11k (t3k) | + `--quantize --ctrl-within-stops` | no loss vs w11k |
| 11 | robot_getup_w11k_s1 | w11k | seed 1 | replicate (may be capped) |

Preflight: PASS 11/11. Fallback: the w9k recipe (the as-built-servo
get-up; w5k recipe before).

**Tomorrow's evaluation:** legs: every student against its teacher (the
student is the headline) and the two distil variants against the stock
student (val_mse, watts, overall); walk14 / walk14_s1 against walk13_fit_s1;
the per-step table (first / steady / stop) for walk_steps_R. Get-up: the
sweep and the 15 / 30 N grades for w11k, w12k and w11k_s1 against w9k; the
w9k student's sweep against w9k.

### Night of 2026-10-31 (evaluated 2026-11-01)

All eleven jobs ran (legs 22:00 – 23:56, get-up 23:56 – 04:14; DST ended at
02:00, so w12k's 01:46 → 02:30 is 1 h 44 min) and were refereed on main
`62db430`. Upstream since the last plan: nothing but the planner's own
commits. The plants, servos and envs did not change, so every comparison
below holds. No new moving flight-recorder data (the last session is still
the 10-31 idle ticks), so the fitted legs flags stay.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each; as-built servos):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w11k (`asbuilt` gains) | 8/8 8/8 | 7/8 8/8 | 7/8 8/8 | 46/48 | 14/16 | 3/16 | w9k 48, 16, 3 |
| w12k (+ quantizer, clip within stops) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 14/16 | 5/16 | w11k 46, 14, 3 |
| w11k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 7/8 8/8 | 47/48 | 15/16 | 5/16 | w11k 46, 14, 3 |
| w9k_s128r24 (stock student of w9k) | 1/8 7/8 | 8/8 6/8 | 8/8 2/8 | 32/48 | 6/16 | 0/16 | teacher 48, 16, 3 |

- **The get-up holds on the full deploy contract.** On the robot's factory
  P32 gains (w11k, w11k_s1: 46 and 47/48) and with the quantizer and the
  clip to the stops on top (w12k: 48/48) it loses at most two sweep trials
  and one or two at 15 N. The clip at the hip pitch −120°, knee −130° and
  ankle −40° stops costs nothing. Times are a second faster (supine ph
  22.0 s, prone 33.4 – 35.3 s). 30 N stays at 3 – 5/16, the structural miss.
  **w12k is the deployable get-up teacher** and the new parent.
- **The first get-up student does not survive distillation.** w9k →
  (128, 128) passes its in-job gate at the edge (14/16 at 0.35) but loses
  16 of 48 sweep trials and 10 of 16 at 15 N. It fails in the two places
  the teacher learned beyond the reference: at 0.05 it stands and then
  sinks (end height 0.29 m mean, the post-stand sink that the
  ET-after-latch training removed from the teachers), and at 0.5 and under
  shoves it never stands from prone (end height 0.14 / 0.11 m). Unlike the
  legs students it does not underfit: bc_loss 0.0010, val_mse 0.0162. It
  fits its buffer and does not generalise, which is the signature of too
  little or too narrow data, not too small a net.

**Decision.** Arc step 4 is the get-up's gate now. Two routes, tested
tonight. (1) Better distillation: the stock student of w12k (baseline) and
the same with 2× fresh data per round (`--envs 1024`, the env count the
teacher trains at, so the all-floor contact pool is known to fit the GPU;
4× was not risked). (2) No distillation: train the (128, 128) firmware net
directly with PPO (`--policy-hidden 128,128`, PR #180). The policy is a
0.15 residual around a reference that replays at 43/48 on its own, so a
small net may be enough. The shapes force a fresh init, so w14k (the w12k
recipe from scratch at (512, 256, 128)) is the control that separates net
size from init. Then w12k_s1 and w13k_s1 as replicates. The body question
(every get-up trains on the arms body; the as-built robot has none) is
still Tom's.

#### One-leg stands and short walks (as-built legs-only plant, deploy-first)

| run | parent | the one variable | key rows | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_walk14 | walk13_fit_s1 (init) | init walk12_full → walk13_fit_s1 (second 400M on the fitted plant) | line_1m 3/8, backward 6/8, square_return 7/8, goal_home 7/8, sidestep 7/8 8/8, stand 8/8, stand_off 6/8; walk_steps_L/R **5/8, 3/8** (min peak 2.9 / 2.6 cm) | **79/160**, falls 21 %, 94 W | **held** (≥ 75, R ≥ 3/8): the best deployable teacher |
| robot_legs_walk14_s1 | walk14 | seed 1 | walk_steps 1/8, 1/8; stand 8/8, stand_off 5/8 | 67/160, falls 22 %, 102 W | replicate does not hold: seed spread 79 / 67 |
| walk13_fit_s1_s128r24 | walk13_fit_s1 | (stock distil) | walk_steps 1/8, 0/8; stand 8/8 | 41/160 (teacher 70), 133 W (97) | student |
| walk13_fit_s128r24e24 | walk13_fit_s128r24 | `--epochs` 6 → 24 | walk_steps 0/8, 2/8; stand 7/8 | 46/160 (stock 52), val_mse 0.0066 (0.0071) | **not held**: 4× SGD barely moves the fit |
| walk13_fit_s128r24n2048 | walk13_fit_s128r24 | `--envs` 512 → 2048 | walk_steps 1/8, 1/8; stand 8/8 | 43/160 (stock 52), val_mse **0.0101** | **not held**: 4× data fits worse (the 2M FIFO buffer then holds only ~4 rounds) |
| walk14_s128r24 | walk14 | (stock distil) | walk_steps 1/8, 1/8; stand 8/8, goal_home 1/8 | 37/160 (teacher 79), falls 55 % (21 %), 143 W (94) | student loses 42 |
| walk14_s1_s128r24 | walk14_s1 | (stock distil) | walk_steps 1/8, 1/8 | 41/160 (teacher 67), 154 W | student |

Per-step peaks of the walk_steps episodes (16 per run, the referee's
seeds; `walk_steps_swings` wrapped, as on 10-26):

| run | first step: median, episodes < 3 cm | steady steps: min, median, < 3 cm | stop step: median, episodes < 3 cm |
|---|---|---|---|
| walk13_fit_s1 | 2.5 cm, 10/16 | 0.4, 6.0 cm, 4/75 | 4.6 cm, 3/16 |
| walk14 | 3.0 cm, 8/16 | 3.0, 6.1 cm, 1/74 | 4.6 cm, 1/15 |
| walk14_s1 | 3.2 cm, 7/16 | 0.5, 5.5 cm, 3/76 | 3.5 cm, 6/14 |
| walk14_s128r24 | 2.1 cm, 11/16 | 0.6, 5.5 cm, 2/74 | 4.6 cm, 3/16 |

- **The first step is the walk gate now, not the stop step.** On the fitted
  deploy plant the stop step clears 3 cm in all but 1 of walk14's 15
  episodes (the 10-26 pre-fit runs: 11 – 14 of 16 failed it). The first
  step from standing fails in half the episodes, on both feet (walk14: 4 L,
  4 R). Seed 1's misses are its stop step (6/14), mostly the right foot.
  The right-foot weakness of 10-30 is gone in walk14.
- **The legs students are not limited by the SGD or the data.** 4× epochs
  moved val_mse 0.0071 → 0.0066 and the score 52 → 46. 4× envs made it worse
  (0.0101, 43). Both stay at bc ≈ val, an underfit. In every round about 330
  of 512 student-driven slots fall. What is left is capacity, or the DAgger
  recipe feeding the student its own falls. Tonight's bracket on walk14:
  (256, 256) and the teacher's own (512, 256, 128). If the teacher-sized
  student also loses, the recipe is the problem and capacity is not.
  (256, 256) is ~115k parameters, ~460 KB fp32. Whether the ESP32 holds it
  is a firmware question for Tom and the robot session, and it only matters
  if it wins.

**Decision.** One teacher tonight: walk15 continues walk14 (a third 400M,
since the second added 9 seed-passes on that seed), with its stock student.
The legs night is mostly the capacity bracket. The first-step miss is the
next teacher variable once the student route is known.

#### Tonight (night 12)

Legs first (Tom 2026-10-24 / 10-30), then get-up. Expected: walk15
22:00 – 22:50, three legs distils and two get-up distils to ~23:20, then
four 600M get-up jobs at ~1.75 h each (the fourth starts ~04:35 and is capped
by the guards).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk15 | walk14 (walk14) | init walk13_fit_s1 → walk14 | still converging: ≥ 82/160, first-step lows ≤ 6/16, walk_steps_R ≥ 4/8 |
| 2 | robot_legs_walk14_s256r24 | walk14_s128r24 | distil `--hidden` 128,128 → 256,256 | capacity-bound: val_mse well below 0.005, ≥ 55/160 |
| 3 | robot_legs_walk14_s512r24 | walk14_s128r24 | distil `--hidden` → 512,256,128 (teacher size) | top of the bracket: ≥ 70/160, val_mse < 0.002; if not, the DAgger recipe is the limit |
| 4 | robot_legs_walk15_s128r24 | walk15 | (stock distil) | |
| 5 | robot_getup_w12k_s128r24 | w12k | (stock distil) | baseline student of the deployable teacher (~32/48 like w9k's) |
| 6 | robot_getup_w12k_s128r24n1024 | w12k_s128r24 | distil `--envs` 512 → 1024 | the get-up student overfits: val_mse < 0.008, sweep ≥ 40/48 |
| 7 | robot_getup_w13k | w12k (fresh) | policy (512,256,128) → (128,128) | deployable with no distil: sweep ≥ 44/48, 15 N ≥ 12/16 |
| 8 | robot_getup_w14k | w12k (fresh) | no `--init-from` | control for w13k: sweep ≥ 44/48 |
| 9 | robot_getup_w12k_s1 | w12k | seed 1 | replicate |
| 10 | robot_getup_w13k_s1 | w13k | seed 1 | replicate (capped) |

Preflight: PASS 10/10. Every training job's arg list also parses with
`train_mjx.py`'s own parser on main `6f86441`; preflight does not run that
parser, which matters for a new flag. Fallback: the w12k recipe (the
deploy-contract get-up).

**Tomorrow's evaluation:** legs: the capacity bracket (val_mse, watts,
overall, walk_steps) against walk14_s128r24; walk15 against walk14 with the
per-step table. Get-up: the sweep and the 15 / 30 N grades for w13k, w14k,
w12k_s1 and w13k_s1 against w12k. Read w13k's MJX curve against w14k's
(`eval/episode_recovered`): a small net that stalls early is a different
failure from one that is still climbing. The two w12k students' sweeps go
against the w9k student's 32/48.

### Night of 2026-11-01 (evaluated 2026-11-02)

All fourteen jobs ran (the robot session started the runner at 20:21 and put
its four actuator-DR legs jobs on `policy-stand-rca` first; the night ended
05:45; w13k_s1 was capped at 532M). The planner's jobs trained on main
`dc40c16`. Upstream since the last plan: #192 (floors/actuator fit) and the
on-ESP deploy, fall-guard, flail-guard and `stepresp` PRs. #192 only adds
opt-in flags (`--act-delay-extra`, `--act-lag-scale`, `--servo-kd`,
`--servo-joint-damping`, `--floor-contact`); no referee or env default
changed, and w12k_s1 on the new tree replicates w12k, so the comparisons hold.
A DNS failure at 23:01 skipped one fetch; that job trained on the same
`dc40c16`. No new moving flight-recorder session since the 11-01 stands, which
the RCA (PR #189) already fit.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each; as-built servos):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w12k_s128r24 (stock student) | 4/8 8/8 | 8/8 8/8 | 8/8 8/8 | **44/48** | 4/16 | 1/16 | teacher 48, 14, 5; w9k student 32, 6, 0 |
| w12k_s128r24n1024 (2× data) | 5/8 3/8 | 8/8 6/8 | 8/8 8/8 | 38/48 | 8/16 | 1/16 | stock 44, 4, 1 |
| w13k ((128, 128) PPO, fresh) | 4/8 8/8 | 1/8 8/8 | 2/8 8/8 | 31/48 | 7/16 | 0/16 | w12k 48, 14, 5 |
| w13k_s1 (seed 1, 532M) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 8/16 | 0/16 | w13k 31, 7, 0 |
| w14k ((512, 256, 128), fresh) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 12/16 | 4/16 | w12k 48, 14, 5 |
| w12k_s1 (seed 1) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **15/16** | 2/16 | w12k 48, 14, 5 |

- **The deploy-contract teacher distils much better than w9k did on friction
  (44/48 vs 32/48), but the student does not hold up to shoves (4/16 at 15 N).**
  Its only sweep misses are supine ph at 0.05, where it stands and then sinks
  (end height 0.34 m mean). It is still overfit (bc 0.0011, val 0.014). Twice
  the data per round made the fit worse (val 0.0185) and the sweep worse (38),
  so data volume is not the lever. What the student lacks is the teacher's
  recovery from a shove, i.e. states its buffer never holds.
- **A (128, 128) net trained directly with PPO can do the whole get-up.**
  w13k_s1 sweeps 48/48 with no distillation. Its MJX `episode_recovered`
  curve plateaus by ~160M steps, as fast as the big net's (w14k), so the
  small net is not a slow learner. The other seed (w13k) has the old
  post-stand sink from supine ph: it stands at 21.7 s and ends at 0.29 m in
  7/8 at 0.35. Both small-net seeds lose shoves: 7 and 8/16 at 15 N against
  12 – 15/16 for the big nets.
- **The big net needs no t3k init.** w14k from scratch sweeps 48/48 with
  12/16 at 15 N. w12k_s1 replicates w12k (48/48, 15/16), so the deploy-
  contract recipe holds over two seeds.

**Decision.** For arc step 4 there are two (128, 128) candidates:
w13k_s1 (PPO: 48/48, 8/16 at 15 N) and the w12k student (44/48, 4/16). The
gap to the teacher is now the shove, not the sweep. Tonight tests both
routes. Distillation: noise on the executed actions (`--act-noise 0.3`,
DART-style, which widens the states the buffer sees) and the teacher-sized
student, to tell recipe from capacity. PPO: a (256, 256) net (is the push
loss capacity?), seed 2 of the (128, 128) recipe, and the (128, 128) net at
residual 0.075, to see whether less authority removes w13k's sink. The body
question (every get-up trains on the arms body; the as-built robot has
none) is still Tom's.

#### One-leg stands and short walks

Two lines this morning. (a) The planner's no-dead-time line (walk15, the
capacity bracket). The robot session's 11-01 RCA has made it obsolete for
deploy: on the measured actuator every policy trained without dead time
has ≤ 1.25× loop-gain margin. It still answers the student question.
(b) The robot session's actuator-DR line (`policy-stand-rca`, PR #189):
walk16_act / walk16_actwide, warm-started from walk14_s1_actar.

| run | parent | the one variable | key rows (as-trained CPU referee) | overall | verdict |
|---|---|---|---|---|---|
| robot_legs_walk15 | walk14 (init walk14) | a third 400M | walk_steps L/R 3/8, 1/8 (min peak 2.4 / 1.7 cm); stand 8/8; turn 1/8 | 67/160 (walk14 79), falls 23 % | **not held** (≥ 82): walk14 had converged |
| walk14_s256r24 | walk14_s128r24 | student `--hidden` 256,256 | walk_steps 4/8, 3/8; stand 8/8; val 0.0053 | **62/160** (s128 37) | **held** (≥ 55): capacity is most of the gap |
| walk14_s512r24 | walk14_s128r24 | student = teacher size | walk_steps 2/8, 5/8; stand 8/8; val 0.0041 | **69/160** (teacher 79) | at the edge (≥ 70): capacity closes 32 of 42; the DAgger recipe the last ~10 |
| walk15_s128r24 | walk15 | (stock distil) | walk_steps 2/8, 1/8; stand 7/8 | 28/160 | |
| walk16_act | walk14_s1_actar | +400M actuator DR + action rate 0.3 (seed 0) | stand 8/8 (27 W), walk_steps 0/8 0/8 (min peak 1.0 / 0.5 cm), turn 0/8 | 17/160, falls 78 % | stands, does not walk |
| walk16_actwide | walk14_s1_actar | wider kp/kd/gyro DR (seed 1) | stand 8/8, walk_steps 0/8 0/8 | 20/160, falls 78 % | as walk16_act |
| walk16_act_s128r24 | walk16_act | (stock distil) | stand 6/8 (drift 13 cm, 118 W), walk_steps 0/8 | 12/160 | see the margin table |
| walk16_actwide_s128r24 | walk16_actwide | (stock distil) | stand 7/8 | 17/160 | |

Margin on the measured actuator (`experiments/policy/rca/candidates.py
… fit 8`, `ACT=meas` + `ACT=hard`, branch `policy-stand-rca`; falls of 8):

| policy | measured | ×1.25 | ×1.5 | ×2 | push 0.4 / 0.6 m/s | dead 100 ms, τ 90 | sweep-only fit | gyro ×2.5 |
|---|---|---|---|---|---|---|---|---|
| walk14_s1_s128r24 (deployed 11-01, RCA) | 1/8 | 8/8 | 8/8 | 8/8 | 5/8 / — | — | 8/8 | — |
| walk14_s1_actar_s128r24 (RCA, day) | 0/8 | 0/8 | 0/8 | 8/8 | 0/8 / 8/8 | — | 5/8 | — |
| **walk16_act_s128r24** | 0/8 | 0/8 | **0/8** | 8/8 | 0/8 / 8/8 | 0/8 | **0/8** | 0/8 |
| walk16_actwide_s128r24 | 0/8 | 0/8 | 4/8 | 8/8 | 0/8 / 8/8 | 0/8 | 6/8 | 0/8 |
| walk16_act (teacher) | 0/8 | 0/8 | 0/8 | 8/8 | 0/8 / 1/8 | 0/8 | 2/8 | 0/8 |
| walk16_actwide (teacher) | 0/8 | 0/8 | 5/8 | 8/8 | 0/8 / 5/8 | 0/8 | 4/8 | 0/8 |

- **walk16_act_s128r24 is the best hardware-stand candidate so far.** It
  meets the RCA bar (0/8 at ×1.5). It also passes the pessimistic
  sweep-only actuator fit (0/8, where the actar student had 5/8), 100 ms
  dead time, and gyro ×2.5. It fails ×2, like every other policy. On the
  old no-dead-time referee its stand drifts and burns 118 W, but that
  plant is no longer the robot (see below). The wide DR (actwide) cost
  margin (×1.5 4/8, sweep-only 6/8): dropped.
- **On the actuator-DR plant the walk does not come back.** MJX
  `eval/episode_fell` over 1.1B steps of actuator DR: walk14_s1_act
  1.00 → 0.91, actar → 0.91, walk16_act 0.90 → 0.89, walk16_actwide
  0.91 → 0.88 (walk14 without dead time: 0.25). Every walk_steps peak is
  ≤ 1.2 cm. More steps on the same recipe is not the lever.
  The measured actuator is ~68 ms dead time + ~55 ms rise. At the
  default gait clock (1.25 – 1.75 Hz, scaled up to ×1.4 with commanded
  speed) that leaves roughly 170 – 330 ms per swing. Tonight's two
  teachers each test one cause: the cadence (commanded speed capped at
  0.35 m/s, so the clock runs ≤ 1.0×) and the dead-time tails (DR
  2 – 5 → 3 – 4 ticks, around the measured 68 ms).
- **Student capacity, answered on walk14:** (256, 256) recovers 25 of the
  42 seed-passes the (128, 128) student lost, and the teacher-sized
  student 32. Capacity is the main gap and the DAgger recipe is the rest.
  A (256, 256) student is ~115k parameters (~460 KB fp32), and whether the
  ESP32 firmware can hold it is now a real question for Tom. Tonight
  distils walk17_slow at both sizes.
- **The CPU referee grades the legs on a plant without dead time.** Its
  scorecard and the measured-actuator margins disagree for the
  actuator-DR policies (walk16_act_s128r24: stand_10s 6/8 on the referee,
  0/8 falls on the measured actuator). Until #189 is rebased onto #192 and
  the referee gets the measured actuator, both are reported. For deploy,
  the margin table is the ranking. The SIL card is still missing for every
  legs run (the export refuses: `obs_spec.h` kObsDim 147 vs the run's 165;
  firmware/generated, not touched here).

**Decision.** The stand question is answered in sim:
walk16_act_s128r24 goes to Tom and the robot session as the hardware-stand
candidate (the RCA doc's route b, exported the same way). The walk is now
the open problem on the actuator-DR plant. The no-dead-time line stops:
no more walk14/15 continuations.

**Pre-flight finding:** pre-flight builds an *existing* teacher's distil
env from the night clone on main, whatever the job's `BRANCH=`. A distil of
an existing actuator-DR teacher (`--act-delay-types` is branch-only) fails
pre-flight, and at 22:00 that would block the whole night. It passed last
night only because those teachers did not exist yet. Until #189 merges,
distil only teachers that train on the same night.

#### Tonight (night 13)

Legs first (Tom 2026-10-24 / 10-30), then get-up. Expected: two 400M legs
teachers at ~50 min with three distils (~22:00 – 23:50), two get-up distils
(~8 min), then three 600M get-up jobs at ~1.7 h (the third may be capped).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk17_slow | walk16_act (walk16_act) | `--cmd-v-range` 0.05,0.7 → 0.05,0.35 | the cadence breaks the walk: MJX fell < 0.7 (0.89), walk_steps median peak ≥ 2 cm, student still 0/8 at ×1.5 |
| 2 | robot_legs_walk17_slow_s128r24 | walk17_slow | (stock distil) | |
| 3 | robot_legs_walk17_slow_s256r24 | walk17_slow_s128r24 | `--hidden` 256,256 | the capacity gain transfers to the actuator-DR line, no margin lost |
| 4 | robot_legs_walk17_narrow | walk16_act (walk16_act) | `--act-delay-types` sts3215 2:5 → 3:4 | the dead-time tails break the walk: fell < 0.7, peaks ≥ 2 cm (risk: the 100 ms probe) |
| 5 | robot_legs_walk17_narrow_s128r24 | walk17_narrow | (stock distil) | |
| 6 | robot_getup_w12k_s128r24an3 | w12k_s128r24 | distil `--act-noise` 0 → 0.3 | wider visited states: val < 0.01, 15 N ≥ 8/16, sweep ≥ 44/48 |
| 7 | robot_getup_w12k_s512r24 | w12k_s128r24 | distil `--hidden` 512,256,128 | recipe, not capacity: 15 N stays ≤ 8/16 |
| 8 | robot_getup_w15k | w13k (fresh) | `--policy-hidden` 256,256 | push loss is capacity: 48/48, 15 N ≥ 12/16 |
| 9 | robot_getup_w13k_s2 | w13k | seed 2 | replicate (31 vs 48) |
| 10 | robot_getup_w16k | w13k (fresh) | `--rise-ref-residual` 0.15 → 0.075 | no post-stand sink: sweep ≥ 46/48 (may be capped) |

Pre-flight: PASS 10/10. The five training jobs also parse with
`train_mjx.py`'s own parser on their branches (`policy-stand-rca` c6f8250,
main dc40c16). Fallback: the w13k recipe (the (128, 128) get-up, whose seed
spread is the open question).

**Tomorrow's evaluation:** legs: MJX `eval/episode_fell` and walk_steps
peaks for walk17_slow and walk17_narrow against walk16_act. Grade all three
students with `ACT=meas` + `ACT=hard` candidates.py next to their
scorecards. Compare walk17_slow_s256r24 with its s128 sibling. Get-up: the
sweep plus 15 / 30 N for w15k, w13k_s2 and w16k against w13k / w13k_s1, and
for the two students against w12k_s128r24 (44, 4, 1), with val_mse.

### Night of 2026-11-02 (evaluated 2026-11-03)

All fourteen jobs ran (the night ended 05:41; the robot session put four
shaper and two fast-servo legs jobs ahead of the planner's). Before the night,
the robot session changed walk17_slow / walk17_narrow to the fast-servo
dead time (`sts3215=0:2` and `1:1`), so neither tests its planned variable
against walk16_act. The shaper-train branch had been merged (#203) and
deleted, so `fetch shaper-train` failed and the first job trained on main
`d5ca9b0`, which already holds #203. The get-up trained on main `65c8dd5` –
`1220662`. Upstream since the last plan: #203 (the referee now inherits a
run's firmware shaper from its config.json; no get-up run has one), #205 (SIL
cal), #208, #211 and #212 (firmware tools), power-board docs. No get-up plant,
servo or env default changed, so the get-up comparisons hold. No new moving
flight-recorder session since the 11-02 stands.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35 (CPU referee, 8 seeds each; as-built servos):

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| **w12k_s128r24an3** (distil, action noise 0.3) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 5/16 | stock student 44, 4, 1; teacher 48, 14, 5 |
| w12k_s512r24 (teacher-sized student) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 4/16 | stock 44, 4, 1 |
| w15k ((256, 256) PPO) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 7/16 | 1/16 | w13k_s1 48, 8, 0 |
| w13k_s2 ((128, 128) PPO, seed 2) | 6/8 8/8 | 8/8 8/8 | 8/8 8/8 | 46/48 | 8/16 | 2/16 | w13k 31, 7, 0; w13k_s1 48, 8, 0 |
| w16k ((128, 128) PPO, residual 0.075) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 9/16 | 1/16 | w13k 31, 7, 0 |

Distil losses (round 24): stock bc 0.0011 / val 0.014; an3 0.0072 / 0.022;
s512 0.00036 / 0.0077.

- **Arc step 4 has its deployable get-up: `robot_getup_w12k_s128r24an3`.**
  It is a (128, 128) net, the firmware's size, with distillation noise on the
  executed actions (DART). It sweeps 48/48 and holds 16/16 shoves at 15 N,
  better than its teacher (14/16). The hypothesis held: the stock student's
  buffer never held the post-shove states. Its higher val_mse is measured on
  that noisier buffer, so it does not compare with the stock student's.
- **Capacity alone also closes the gap, so the s512 hypothesis is not
  held.** The teacher-sized student also gets 16/16 at 15 N (val 0.0077). Both
  levers work; at the deployable size, noise is the one to use.
- **PPO small nets plateau on shoves.** Four (128, 128) or (256, 256) PPO
  runs sweep 31 – 48/48 but hold only 7 – 9/16 at 15 N. The (256, 256) net
  (w15k) is no better, so the shove loss is not capacity. Residual 0.075
  (w16k) removes the post-stand sink on its one seed (48/48) but not the
  shove loss. The direct-PPO route for the deployable net stops here: distil
  with noise.

**Found while planning (deploy fidelity, not fixed):** for get-up episodes,
`env_mjx.reset` seeds the act-lag cascade, the dead-time history and the
firmware shaper at the STAND pose (`_sdefault`), not at the lying start.
`walker_env` seeds them the same way, and the cached-first-state redraw always
uses `_sdefault`. Every get-up episode therefore starts with a short yank of
the lagged targets toward standing. The robot will not do this, because the
firmware seeds its shaper at measured q. Training and the referee agree, so
the scores are self-consistent, but before the get-up goes on the robot the
chain should be seeded at the start pose (a flag in both envs, then a
retrain). It matters more with the 2 Hz act-lag stages than with the
10 Hz shaper.

#### One-leg stands and short walks

Grades on the fast measured actuator through the firmware chain
(`experiments/policy/shaper-train/grade.py`, shaper 10, no obsfreeze, flail
guard per tick; falls / guard trips of 8). The as-trained CPU referee card
(`scorecard.md`) is next to it:

| policy | referee overall | stand_10s | walk_steps L / R (min peak) | x1.5 | x2 | push 0.5 | walk 0.3 → stop | stride1 0.6 | squeeze (deg) |
|---|---|---|---|---|---|---|---|---|---|
| walk18_shp10sq_s128r24 (candidate, 11-02) | — | 8/8 | 0/8, 0/8 (1.1 – 1.3 cm) | **0/0** | 8/8 | 6/6 | 0/0 (rate 0.78) | 0/0 (0.73) | **2.04** |
| walk19_shp10sq (+600M, seed 11) | 61/160 | 8/8 | 0/8, 0/8 (1.0 / 1.4) | 8/8 | 8/8 | 1/2 | 0/0 (0.86) | 0/0 (0.83) | 5.63 |
| walk19_shp10sq_s128r24 | 58/160 | 8/8 | 0/8, 1/8 (1.4 / 1.8) | **8/8** | 8/8 | 0/0 | 0/0 (0.86) | 0/0 (0.99) | 5.07 |
| walk19_shp8_12sq (pole U(8, 12), seed 12) | 59/160 | 8/8 | 0/8, 0/8 (1.5 / 1.5) | 8/8 | 8/8 | 0/0 | 0/0 (0.86) | 0/0 (1.01) | 3.21 |
| walk19_shp8_12sq_s128r24 | **64/160** | 8/8 | 0/8, 0/8 (1.3 / 1.3) | **8/8** | 8/8 | 0/0 | 0/0 (0.94) | 0/0 (0.99) | 3.29 |
| walk17_slow_s128r24 (no shaper) | 9/160 | 6/8 | 0/8, 0/8 | 2/2 | 8/8 | 1/3 | 0/7 [pose] | 0/8 [rate, pose] | 4.01 |
| walk17_slow_s256r24 | 11/160 | 5/8 | 0/8, 0/8 | 8/8 | 8/8 | 0/1 | 0/0 | 0/8 [pose] | 3.58 |
| walk17_narrow_s128r24 (no shaper) | 11/160 | 7/8 | 0/8, 0/8 | 8/8 | 8/8 | 1/0 | 0/8 [rate] | 0/8 [pose] | 3.51 |

Every policy passes the slow (factory) servo probe 0/0. Pole sweep of the two
walk19 students (`poles` set): x1.5 is 8/8 at every pole from 8 to 20 Hz. At
20 Hz, shp8_12 trips the guard on chatter in 5/8 walks; walk18 did in 4/8.

- **The +600M continuations lost the hardware margin.** Both walk19
  students fall 8/8 at loop gain x1.5 (walk18_shp10sq_s128r24: 0/8), at every
  pole, and the teachers do too. The stand squeeze rose from 2.0 to 5.1°
  (shp10sq) and 3.3° (shp8_12sq). The pole band did not widen the tolerated
  shaper range. Neither hypothesis held: x2 did not improve, and x1.5 at
  12 / 15 Hz did not hold. Two seeds and two shaper setups lost x1.5 the
  same way, while the ~300M steps walk17_shp10 → walk18_shp10sq kept it.
  The suspect is the budget. Tonight replicates walk18's 300M on a new
  seed to separate the budget from walk18's luck.
- **The distillation gap is closed on the shaper line.** Referee overall,
  teacher → student: 61 → 58 and 59 → 64/160 (on 10-31 the students lost
  50 – 55 %). The pre-shaper walk17 line still loses most of it (26 → 9,
  16 → 11). On the walk17 line the (256, 256) student does not help.
- **The walk itself is unchanged.** Every walk_steps row is 0/8 or 1/8,
  with min peaks of 1.0 – 1.8 cm and medians around 3 cm (about 55 % of
  swings ≥ 3 cm). The low steps are the gate. Tonight's sibling raises the
  per-step clearance penalty (`--w-low-swing` 10 → 30).
- **walk17_slow / walk17_narrow (fast servos, no shaper) are superseded.**
  MJX training falls fell from 0.89 (walk16_act, slow servos) to 0.73 and 0.66,
  so the fast servos help the walk train. But all three students trip the
  flail guard on stride1 and walk → stop. That is the failure the shaper line
  fixes. The no-shaper legs line stops.
- `candidates.py` (`ACT=meas` / `ACT=hard`) grades the pre-11-02 slow actuator
  (68 ms dead time). Since the robot runs fast servos, `grade.py` is the
  deploy grade, and its slow-servo column covers the old actuator (0/0 for
  all). The legs SIL card is still missing (`obs_spec.h` kObsDim 147 vs the
  run's 165).

**Decision.** walk18_shp10sq_s128r24 stays the hardware candidate (the
robot session's §3 recipe in `experiments/policy/shaper-train/2026-11-02-shaper-train.md`).
No walk19 policy is a candidate. Legs fine-tunes go back to 300M from
walk18_shp10sq: one budget replicate, and one sibling for the clearance gate.

#### Tonight (night 14)

Legs first, then get-up. Expected: two 300M legs teachers at ~35 min with
their distils (~22:00 – 23:20), two get-up distils (~8 min), then three 600M
get-up jobs at ~1.7 h (the last may be capped).

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk20_b300 | walk19_shp10sq (walk18_shp10sq) | budget 600M → 300M (seed 13) | the margin loss is the budget: student x1.5 0/8, squeeze ≤ 2.5°, no stride1 / walk → stop trip |
| 2 | robot_legs_walk20_b300_s128r24 | walk20_b300 | (stock distil) | |
| 3 | robot_legs_walk20_lowsw30 | walk20_b300 (walk18_shp10sq) | `--w-low-swing` 10 → 30 | walk_steps min peak ≥ 2 cm, swings ≥ 3 cm ≥ 70 %, x1.5 kept |
| 4 | robot_legs_walk20_lowsw30_s128r24 | walk20_lowsw30 | (stock distil) | |
| 5 | robot_getup_w12k_s1_s128r24an3 | w12k_s128r24an3 | teacher w12k → w12k_s1 | the noise recipe, not one teacher: ≥ 46/48, 15 N ≥ 14/16 |
| 6 | robot_getup_w12k_s128r24an6 | w12k_s128r24an3 | `--act-noise` 0.3 → 0.6 | 30 N above 5/16, sweep ≥ 46/48 |
| 7 | robot_getup_w17k | w12k (t3k) | the measured fast-servo actuator (as the legs since 11-02) | costs nothing: ≥ 46/48, 15 N ≥ 12/16 |
| 8 | robot_getup_w17k_s128r24an3 | w12k_s128r24an3 | teacher → w17k | the deployable student carries over |
| 9 | robot_getup_w18k | w17k (t3k) | + `--fw-shaper 10 --fw-goal-speed` | trains through the deploy shaper: ≥ 46/48, 15 N ≥ 12/16 |
| 10 | robot_getup_w17k_s1 | w17k | seed 1 | replicate (may be capped) |

Pre-flight: PASS 10/10. The five training jobs also parse with
`train_mjx.py`'s own parser on main `1220662`. Fallback: the w12k recipe,
the deploy-contract teacher; each new seed distils to a deployable get-up.

**Tomorrow's evaluation:** legs: `grade.py` (runs set) on both walk20
students against walk18_shp10sq_s128r24, and the walk_steps peaks on their
referee cards. Get-up: the sweep plus 15 / 30 N for all five against
w12k / w12k_s128r24an3. For w18k, the referee inherits the shaper; confirm
that in its card's claim line.

### Night of 2026-11-03 (evaluated 2026-11-04)

All ten jobs ran (the night ended 04:50) on main `71d1e4f`; the last two get-up
jobs ran on `e9bded2` (docs only). Upstream since the last plan: docs, plus #210
(the measured-stops plants), which landed before the night. No get-up plant,
servo or env default changed, so the comparisons hold. One job error: the
w17k_s1 job had no `--xml`, so it trained on the old plant
`bimo_biped_v6ar.xml` while w17k trained on `v6ar_meas`. In within-stops mode the
policy range is the same, so it still counts as a replicate across the plant change.

**Hardware, 2026-11-03 (the robot session, `hw_sessions/2026-11-03/NOTES.md`):**

- walk18_shp10sq_s128r24 stood 60 s on fast servos (jitter 0.018°, 0.88 W): PASS.
- Its first `stride1` (vx 0.6) kicked the right leg fast and high and yawed
  the body −19° in 180 ms. The flail guard tripped on body rate at +0.35 s, and
  the robot pivoted on its left foot and fell.
- Hanging 60° max-speed moves: hip pitch and knee keep 240 – 275 °/s under the
  leg's load. The sim's no-load speed is 231 °/s.

The robot session's diagnosis is PR #214
(`experiments/policy/friction-dr/2026-11-03-friction-dr.md`):

- The friction DR never took the pad–floor μ below 1.0, because MuJoCo
  max-combines the friction of a geom pair.
- The plant's leg swings ~1.6× slower than the robot's.
- An actuator refit (hip pitch / knee at 12 V: stall ×2.0, no-load ×1.325 /
  ×1.281) reproduces the swing. On the refit plant, walk18 trips the guard
  4/8 at μ 1 and 8/8 at μ 0.4.

**I merged #214 this morning (`865793f`) so that the refit-actuator jobs tonight
can be refereed on main.** Every new flag is off by default.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, and the
push-stress grade at 0.35. CPU referee, 8 seeds each; as-built servos.

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N @ 2 % | 30 N @ 2 % | compare |
|---|---|---|---|---|---|---|---|
| w12k_s1_s128r24an3 (DART student, 2nd teacher) | 8/8 8/8 | 8/8 8/8 | 7/8 8/8 | 47/48 | **16/16** | 5/16 | w12k_s128r24an3 48, 16, 5 |
| w12k_s128r24an6 (noise 0.6) | 8/8 8/8 | 8/8 8/8 | 7/8 8/8 | 47/48 | **16/16** | 6/16 | an3 48, 16, 5 |
| **w17k** (measured fast actuator) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 3/16 | w12k 48, 14, 5 |
| w17k_s128r24an3 | 8/8 8/8 | 8/8 8/8 | 7/8 8/8 | 47/48 | **16/16** | 2/16 | w12k_s128r24an3 48, 16, 5 |
| **w18k** (+ firmware shaper 10 Hz) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 5/16 | w17k 48, 16, 3 |
| w17k_s1 (seed 1, old plant) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | 15/16 | 3/16 | w17k 48, 16, 3 |

Every run stands in 21.7 – 23.5 s from supine ph and 33.1 – 34.7 s from prone.

- **The get-up runs on the full deploy chain at no cost.** w17k (the measured
  fast servo) and w18k (plus the firmware shaper and goal speed) both sweep
  48/48 and take 16/16 shoves at 15 N, at least as well as w12k on the
  stand-in act-lag. Both hypotheses held. w18k's referee ran through the
  shaper: eval_precision passes `fw_shaper_hz` from config.json to the env
  (the claim line does not print it).
- **The DART student is a recipe, not one lucky teacher.** On a second
  teacher (w12k_s1) it gives 47/48 and 16/16. On the fast-actuator teacher
  (w17k) it gives 47/48 and 16/16. Both held.
- **More distil noise does not reach 30 N.** Noise 0.6 gives 6/16 against 5/16
  at 0.3, which is within seed noise. 30 N stays at 2 – 6/16 on every policy
  of the line, so it is closed (as on night 9).
- **What is left before the get-up can go on the robot** is not a sim score:
  1. the start-pose seeding (fixed today, below);
  2. a body with arms. The as-built robot has none; Tom's 09-17 decision is
     the two-arm elbow design.

**Start-pose seeding fixed (main `6fac9db`, `--seed-chain-at-q`).** With the
flag, the dead-time ring, act-lag cascade, firmware shaper and slew limiter's
last target start at the episode's start q:

- env_mjx at reset and at the cached-first-state reseed;
- walker_env on the first step.

It is off by default, so past runs are unchanged. The referee inherits it from
config.json, and so does the distil env. `tests/test_seed_chain_at_q.py` pins it.

#### One-leg stands and short walks

Students graded with grade.py on the friction-dr code (now main): the fast
measured actuator through the firmware chain (shaper 10, no obsfreeze, flail
guard per tick), plus #214's low-μ and refit-actuator stride1 probes. Falls /
guard trips of 8. Referee overall is teacher → student.

| policy | referee | walk_steps L / R (min peak) | swings ≥ 3 cm | x1.5 | push 0.5 | squeeze / hold power | stride1 μ 1 / μ 0.4 / μ 0.3 | stride1 refit / refit μ 0.4 |
|---|---|---|---|---|---|---|---|---|
| walk18_shp10sq_s128r24 (candidate) | — | 0/8, 0/8 (1.1 – 1.3) | — | **0/0** | 6/6 | **2.04° / 0.21 W** | 0/0 / 0/0 / 0/0 | 0/4 / 0/8 |
| walk20_fric_s128r24 (contact-μ DR, by day 11-03) | — | 0/8, 0/8 (1.2) | — | 0/0 | 1/8 | 2.77° / 1.35 W | 0/0 / 0/0 / 0/0 | 0/8 / 0/8 |
| walk20_b300_s128r24 (300M, seed 13) | 59 → 53 | 0/8, 0/8 (1.0 / 1.2) | 63 % | **1/1** | 8/8 | 3.36° / 1.53 W | 0/0 / 0/0 / 0/0 | 0/8 / 0/8 |
| walk20_lowsw30_s128r24 (`--w-low-swing` 30) | 55 → 57 | 1/8, 0/8 (1.4 / 1.3) | 71 % | 0/0 | **0/0** | 3.69° / 1.82 W | 0/0 / 0/0 / 0/0 | 0/8 / 0/8 |

- **The budget hypothesis is not held.** The 300M continuation on a new seed
  (walk20_b300) also loses the margin: x1.5 1/8 and squeeze 3.4°. Every
  continuation of walk18 has raised the stand squeeze, whatever the budget:
  walk19 5.1 / 3.3°, walk20_fric 2.8°, walk20_b300 3.4°, walk20_lowsw30 3.7°,
  against walk18's 2.0°. The hold power rose with it, from 0.2 to 1.4 – 1.8 W.
  walk18's quiet stand looks like that seed's luck. The squeeze is
  penalised (`--w-squeeze 1.0`), and the penalty does not hold it there.
- **A heavier low-swing penalty moves the bulk of the steps, not the lowest
  one.** walk20_lowsw30 raises the share of swings ≥ 3 cm from 63 to 71 %
  (median 3.7 → 4.0 cm) and survives push 0.5 (0/0; walk18 6/6). Its lowest
  steps stay at 1.3 – 1.4 cm, so the min peak ≥ 2 cm hypothesis is not held.
  The walk_steps gate is still 0 – 1/8.
- **Distillation gap:** −10 % (b300) and +4 % (lowsw30) on the referee
  overall. The gap stays closed on the shaper line.
- **The refit gate fails for every policy we have.** All students trip on
  rate 8/8 at stride1 on the refit actuator, at μ 1 and at μ 0.4. None of
  them trained on that leg. The low-μ probes on the stock plant pass for all
  of them, so that gate does not separate them.

**Decision.** walk18_shp10sq_s128r24 stays the stand candidate: it stood on
the robot. No policy is a stride1 candidate, because walk18 fell on the
robot's first step. Following the deploy-first rule ("plan sim/plant updates
from the flight recorder before more reward tuning"), the legs line trains on
the refit actuator tonight, then adds Tom's smoothness terms (11-03: "avoid
big jerks, especially when a joint comes to a stop").

#### Tonight (night 15)

Legs first, then get-up. Expected timings:

- two 300M legs teachers at ~40 min each, with their distils: 22:00 – 23:30;
- the w18k distil: ~5 min;
- three 600M get-up teachers at ~1.75 h each, with one distil; the last
  starts ~03:15 and may be capped.

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk21_refit | walk20_fric (walk18_shp10sq), seed 14 | + `--servo-envelope hip_pitch=2.0:1.325,knee=2.0:1.281 --supply-voltage 12` (the refit actuator) | the student passes stride1 refit / refit μ 0.4 (no rate trip; parent 8/8, 8/8), x1.5 0/8 kept |
| 2 | robot_legs_walk21_refit_s128r24 | walk21_refit | (stock distil) | |
| 3 | robot_legs_walk21_fricact | walk21_refit, seed 14 | + `--w-qacc 4e-5 --w-action-acc 1.0` | lower walk_qdd_stop; no stop-phase trip on the refit probes; x1.5 kept |
| 4 | robot_legs_walk21_fricact_s128r24 | walk21_fricact | (stock distil) | |
| 5 | robot_getup_w18k_s128r24an3 | w17k_s128r24an3 | teacher w17k → w18k | the DART student carries through the shaper: ≥ 46/48, 15 N ≥ 14/16 |
| 6 | robot_getup_w19k | w18k (t3k) | + `--seed-chain-at-q` | no reliance on the start yank: ≥ 46/48, 15 N ≥ 14/16 |
| 7 | robot_getup_w19k_s128r24an3 | w18k_s128r24an3 | teacher w18k → w19k | the deploy-faithful student: ≥ 46/48, 15 N ≥ 14/16 |
| 8 | robot_getup_w19k_s1 | w19k | seed 1 | replicate |
| 9 | robot_getup_w20k | w19k (t3k) | + `--w-qacc 4e-5 --w-action-acc 1.0` | lower wobble at no cost (may be capped) |

Pre-flight: PASS 9/9. The five training jobs also parse with `train_mjx.py`'s
own parser on main `6fac9db`, and `build_env_kw` carries the new flags. The
fallback is now the w18k recipe, the full deploy chain.

**Tomorrow's evaluation:**

- Legs: `grade.py` (on main now) for both walk21 students against
  walk20_fric_s128r24 and walk18_shp10sq_s128r24. The refit probes are the
  headline. Also check walk_qdd_stop and the walk_steps peaks on the referee
  cards. The CPU referee grades the refit actuator: `servo_types` with
  explicit envelope pairs passes through config.json.
- Get-up: the sweep plus 15 / 30 N for all five. For w19k, confirm
  `seed_chain_at_q` in its config.json. Grade w20k's wobble against w19k's.

### Night of 2026-11-04 (evaluated 2026-11-05)

All eleven jobs ran (the night ended 05:23) on main `a8008e4` / `fd1c221`. The
queue was not the one planned on 11-04: the robot session merged the motion
limiter (#215) and replaced `walk21_refit` with two limiter jobs,
`walk21_fricact_lim2000` and `_lim3000` (`hw_sessions/2026-11-04/NOTES.md`).
`walk21_refit` stays held: `walk21_fricact` (refit actuator + smoothness)
trained from the same init and seed, so the refit-only control is not worth a
slot.

Upstream since the last plan:

- #215 (the motion limiter, off by default).
- #216: the arm head insert (+1.8 g on each `_arm` body). It also repairs the
  `_meas` plants, which referenced a deleted hip-yoke STL.
- CAD and cleanup.

The get-up jobs trained on `fd1c221`, which includes the insert, and w18k on
the plant before it. At 1.8 g per arm the comparisons hold.

**Two tool failures this morning, both fixed:**

1. **The collection refereed on stale code.** `~/code/robot` could not
   fast-forward (collect log: "could not fast-forward … refereeing on
   `9ce947a`"). Four generated STLs were dirty there and also changed upstream:
   a mira rebuild before #216 made rebuilds byte-stable. On `9ce947a` the
   referee has no `fw_limit`, so **both limiter teachers and their students
   were refereed without the limiter they trained with**.
   - I backed up the four STLs (`/tmp/plan1105/robot_dirty_bak/`), restored
     them, and fast-forwarded to `fd1c221`. The checkout's other uncommitted
     edits are untouched.
   - The four limiter runs are re-refereed on main below. Their morning cards
     (35, 29, 47 and 44/160) are void.
   - The get-up cards and the friction / push grades ran on `9ce947a`. That
     code has no limiter and no insert, so it is the same get-up referee.
2. **`grade.py` on main was broken.** The limiter merge (`bbfc6f9`) moved the
   tick loop into `_episode_loop` but left its yaw / momentum / smoothness
   series behind, so every episode raised `NameError` and graded as an error.
   Fixed on main (`5c543c3`). To grade each student at its own trained
   limiter, I used a wrapper that reads `fw_limit` from config.json
   (`/tmp/plan1105/legs/grade_wrap.py`).

**New referee option (main): `eval_precision.py --contact-mu M [--contact-torsion T]`.**

- It grades on an effective sole friction. The floor, every sole pad and the
  soles are set together, because MuJoCo takes the max of a contact pair and
  the pads are 1.0.
- It writes `scorecard_mu<M>[t<T>]`, and is pinned by
  `tests/test_referee_contact_mu.py`.
- It exists for the 11-04 clamp test: sliding μ ≈ 0.45, yaw grip ≈ 0.1 –
  0.15 N·m, against the plant's ~0.66 N·m.

#### Get-up

Supine ph / prone fall at joint frictionloss 0.05 · 0.35 · 0.5, the
push-stress grade at 0.35, and (new) the sole friction at 0.45 and 0.3
(torsion 0.002). CPU referee, 8 seeds each.

| run | 0.05 | 0.35 | 0.5 | sweep | 15 N | 30 N | sole μ 0.45 / 0.3 | compare |
|---|---|---|---|---|---|---|---|---|
| w18k_s128r24an3 (DART student through the shaper) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 5/16 | 16/16, 16/16 | w17k_s128r24an3 47, 16, 2 |
| **w19k** (+ `--seed-chain-at-q`) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 6/16 | 16/16, 16/16 | w18k 48, 16, 5 |
| **w19k_s128r24an3** (its DART student) | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 3/16 | 16/16, 16/16 | w18k_s128r24an3 48, 16, 5 |
| w19k_s1 | 8/8 8/8 | 8/8 8/8 | 8/8 8/8 | **48/48** | **16/16** | 4/16 | — | w19k |
| w20k (+ smoothness terms) | 8/8 8/8 | 8/8 8/8 | 7/8 8/8 | 47/48 | 15/16 | 5/16 | — | w19k 48, 16, 6 |

Every run stands in 22.0 – 23.0 s from supine ph and in 33.4 – 34.4 s from
prone. Verdicts against the hypotheses:

- **The faithful start costs nothing** (held, two seeds). The get-up never
  leaned on the yank toward the stand pose that the old seeding gave every
  episode. Its DART student is again at the teacher's level.
  **w19k_s128r24an3 is the get-up candidate for the robot**: the full deploy
  chain, (128, 128), 48/48, 15 N 16/16.
- **The get-up does not care about the measured sole friction.** At μ 0.45
  and 0.3, all three policies graded take 16/16, with times within 0.5 s.
  So no friction-DR get-up job is needed.
- **The smoothness terms do not help the get-up** (not held). Wobble fell
  0.40 → 0.37 (supine ph) and 0.43 → 0.41 (prone), which is within card
  noise. Power rose 13 – 19 %, the sweep and the 15 N grade each lost a trial,
  and PPO's KL ran 10× higher. Dropped from the get-up recipe.
- 30 N stays at 3 – 6/16 (closed since night 9).

#### One-leg stands and short walks

Re-refereed on main (`fd1c221`), so the limiter runs are graded with their
limiter: teacher → student overall, plus the student's key rows. `grade.py`
(fixed) runs the fast actuator through the firmware chain at shape 10, each
student at its trained limiter, 8 seeds. Cells are falls / flail-guard trips.

| policy | referee T → S | walk_steps L / R (student, min peak) | turn_180 | x1.5 | push 0.5 | walk 0.3 → stop | squeeze / hold W | stride1 μ 1 / 0.4 / 0.3 | refit / refit μ 0.4 |
|---|---|---|---|---|---|---|---|---|---|
| walk18_shp10sq_s128r24 (stand candidate) | — | 0/8, 0/8 (1.1 – 1.3) | — | **0/0** | 6/6 | 0/0 | **2.05° / 0.20** | 0/0 / 0/0 / 0/0 | 0/6 / 0/8 |
| **walk21_fricact** (refit actuator + smoothness) | 71 → **71** | **5/8** (3.1), 0/8 (1.0) | 0/8 | **0/0** | **0/0** | 0/0 | 4.33° / 2.40 | 0/0 / 0/0 / 0/0 | **0/0** / 0/8 |
| walk21_fricact_lim3000 | 59 → 52 | 4/8 (2.5), 0/8 (0.8) | 2/8 (37°) | **0/0** | **0/0** | 0/8 | 2.42° / 1.53 | 0/0 / 0/2 / 0/1 | 0/8 / 0/8 |
| walk21_fricact_lim2000 | 35 → 36 | 1/8 (2.1), 3/8 (2.3) | 0/8 (175°) | 3/3 | 8/7 | 0/8 | 2.34° / 0.46 | 0/2 / 0/8 / 0/8 | 0/8 / 0/8 |

- **walk21_fricact_s128r24 is the first student to pass the refit stride1**
  (0/0; walk18 trips 6/8 and every student before it 8/8). It is also the
  best walker so far: walk_steps_L 5/8 (min peak 3.1 cm), though R is
  still 0/8 (1.0 cm). Training on the refit actuator did that, since walk21_refit, the
  control without the smoothness terms, did not run.
- **Its smoothness hypothesis did not hold.** The stop-phase peak joint
  acceleration rose rather than fell: 165 rad/s² at μ 1 and 294 on the refit
  actuator, against walk18's 97 and 170. Its stand squeeze doubled, from
  2.05° / 0.20 W to 4.33° / 2.40 W.
- **It fails the realistic floor**: refit μ 0.4, 8/8 rate trips. The
  measured sole is μ ≈ 0.45 with almost no yaw grip. That is tonight's legs
  variable.
- **The motion limiter costs the walk (not held: the gate was 0 trips on the
  refit and low-μ stride1).** At 200,3000 the teacher loses 12/160 on the
  referee and the student 19, and walk → stop trips 8/8 (pose 8, rate 4).
  At 200,2000 the policy barely turns (hErr 164 – 175°) and falls 42 – 45 %.
  **200,3000 is the setting the line continues on.** At least the limited
  students stand quietly: squeeze 2.3 – 2.4°, close to walk18's.
- **Distillation gap:** 0 % (fricact), −12 % (lim3000), +3 % (lim2000).

**Decision:**

- walk18_shp10sq_s128r24 stays the stand candidate.
- No stride1 candidate yet. walk21_fricact_s128r24 passes refit at μ 1 but
  not at the measured μ, and nothing passes refit μ 0.4.
- Tonight's legs line trains on the measured sole friction (`--contact-mu
  0.3,0.7 --contact-torsion 0,0.005`). It runs once without and twice with the
  limiter at 200,3000, the second warm-started from lim3000 to test whether
  the limiter's loss is budget.
- The sole pads still sit at r 0.068 m against the measured ~0.042. Moving
  them is a plant change for the plant pipeline (gen_plant_v6), not
  tonight's queue. The friction DR is the interim stand-in.

#### Tonight (night 16)

Legs first, then get-up. Expected timings:

- three 300M legs teachers at ~38 min each, with their distils: 22:00 – 00:05;
- three 600M get-up teachers at ~1.75 h each, plus one distil; the last
  starts ~03:40.

| order | run | parent (init) | variable | hypothesis |
|---|---|---|---|---|
| 1 | robot_legs_walk22_fmeas | walk21_fricact (walk18_shp10sq, seed 14) | `--contact-mu` 0.35,1.1 → 0.3,0.7, `--contact-torsion` 0.001,0.02 → 0,0.005 (the measured sole) | the student passes stride1 refit μ 0.4 (parent 8/8), keeps refit μ 1 0/0, x1.5 and push 0.4 0/0 |
| 2 | robot_legs_walk22_fmeas_s128r24 | walk22_fmeas | (stock distil) | |
| 3 | robot_legs_walk22_fmeas_lim3000 | walk22_fmeas (walk18_shp10sq) | + `--fw-limit 200,3000` | keeps walk22_fmeas's stride1 grades; walk → stop trips ≤ 2/8 (lim3000 8/8) |
| 4 | robot_legs_walk22_fmeas_lim3000_s128r24 | walk22_fmeas_lim3000 | (stock distil) | |
| 5 | robot_legs_walk22_fmeas_lim3000_ws | walk22_fmeas_lim3000 | init walk18_shp10sq → walk21_fricact_lim3000 (600M on the limiter in all) | referee above lim3000's 59/160, fewer walk → stop trips than its sibling; if not, the limiter costs the walk whatever the budget |
| 6 | robot_legs_walk22_fmeas_lim3000_ws_s128r24 | walk22_fmeas_lim3000_ws | (stock distil) | |
| 7 | robot_getup_w21k | w19k (t3k) | + `--fw-limit 200,3000` | the residual absorbs the 200 °/s cap (the roll reaches 267 – 349 °/s): sweep ≥ 46/48, 15 N ≥ 14/16, up within +2 s |
| 8 | robot_getup_w21k_s128r24an3 | w19k_s128r24an3 | teacher w19k → w21k | the DART student carries through the limiter |
| 9 | robot_getup_w22k | w21k (t3k) | `--fw-limit` → 200,2000 (`limit on`) | no loss vs w21k (the reference peaks at 1170 °/s²) |
| 10 | robot_getup_w21k_s1 | w21k | seed 1 | replicate |

Pre-flight: PASS 10/10. Every training job also parses with `train_mjx.py`'s
own parser, and `build_env_kw` carries `fw_limit`, `contact_mu_range` /
`contact_torsion_range` and `seed_chain_at_q` as intended. The fallback is now
the w19k recipe.

**Tomorrow's evaluation:**

- Legs: `grade.py`, each student at its trained limiter, against
  walk21_fricact_s128r24 and walk18_shp10sq_s128r24. The headline is
  refit μ 0.4 and walk → stop. Also report the referee T → S gap and the
  walk_steps peaks.
- Get-up: the sweep plus 15 / 30 N for all four, the time-to-stand against
  w19k's, and `--contact-mu 0.45` for w21k_s128r24an3.
- Check that `~/code/robot` fast-forwarded in the collect log before trusting
  any card.

### 2026-11-05 (day): STRIDE FIRST, get-up parked

Tom, 08:10: "I want you not to spend any more time on getup until we have
stride working. Always check to make sure we have the latest from github
before starting a training run. Bring in the latest relevant changes." Then:
"I want to get a stride policy we can actually test ASAP. You can use the GPU
at your discretion."

**Changes:**

- **Get-up parked.** w21k, its DART student, w22k and w21k_s1 are in
  `queue/held/`. `fallback.job` is a stride job; the get-up one is
  `fallback.job.getup-held-20261105`. Get-up returns after a student passes
  stride1 on the measured sole and the stride works on the robot.
- **Brought in:**
  - **#219, the measured-sole plant.** It had sat unpushed on a local branch
    since 01:26. It is `bimo_biped_v6legs_meas_sole.xml`: pads μ 0.5, torsion
    0, priority 1, flat at r 0.042 m, 0.15 N·m yaw grip.
  - **#221, `--w-gyro-hinge` / `--gyro-hinge`.** New; see below.
- **#220, harness.** The runner verifies origin's tip before every job and
  writes `SYNC=ok|STALE` into the job's state. The collector stashes only the
  paths that block the fast-forward. `night/claude_fix.sh` gives each failure
  to a headless Claude session, then retries once.
- **The night queue runs by day.** The runner started at 08:55.
  robot_legs_walk22_fmeas launched 08:56 (`SYNC=ok`).

**Baseline on the measured sole** (`grade.py`,
`GRADE_XML=bimo_biped_v6legs_meas_sole.xml`, 8 seeds; cells are falls / guard
trips):

| student | x1.5 | push 0.4 | walk 0.3 → stop | stride1 0.6 / μ0.4 / μ0.3 (fast) | stride1 0.6 refit / μ0.4 refit | 0.4 / 0.3 refit |
|---|---|---|---|---|---|---|
| walk21_fricact_s128r24 | 0/0 | 0/0 | 0/0 | 0/0, 0/0, 0/0 | 0/8, 0/7 | 0/8, 0/8 |
| walk18_shp10sq_s128r24 | 7/7 | 0/0 | 0/0 | 0/0, 0/0, 0/0 | 0/4, 0/7 | 0/8, 0/8 |
| walk21_fricact_lim3000_s128r24 | — | — | — | — | 0/8, 0/8 | 0/8, 0/8 |

- **No student falls on the measured sole.** walk21_fricact's yaw at +180 ms
  is −0.5 to −3° (the robot on 11-03: −19°).
- **What fails is the flail guard on body rate** (EMA |gyro| 1.6 – 1.7 against
  1.5), on the refit actuator only. A slower command does not help (0.4, 0.3).
  The spike is yaw-led: peak |ωz| 1.1 – 1.4, ωy ~0.9, ωx ~0.5.
  `--w-pitch-rate` prices roll and pitch only.
- **Hence #221:** `-w · max(|ω| − 1.2, 0)²` on the guard's own quantity.

**Day queue, in order** (each teacher then its stock distil):

1. walk23_msole_ws: walk21_fricact continued on the measured sole.
2. walk24_msole_gh4.
3. walk24_msole_gh10. Both are 1 + `--w-gyro-hinge` 4 / 10.
4. walk23_msole (init walk18; one variable against walk22_fmeas).
5. walk23_msole_ws_s1.
6. walk23_msole_lim3000_ws.
7. The three walk22_fmeas jobs the planner queued.

Each student is graded on the measured sole as it lands.

**The bar for a robot test:** stride1 0.6 refit and μ0.4 refit with 0 trips,
and x1.5, push 0.4 and walk → stop 0/0.

#### 2026-11-05 day results (stride)

All graded on the measured sole (`GRADE_XML=bimo_biped_v6legs_meas_sole.xml`, 8
seeds). Cells are falls / flail-guard trips; "walks" means walk 0.3 → stop
covers ≥ 0.3 m in 2.5 s.

| student | stride1 refit 0.6 / 0.4 / 0.3 | stride3 / walk→stop refit | fast servo x1.5, push 0.4, walk→stop | walks |
|---|---|---|---|---|
| walk23_msole_ws | 0/6, 0/5, **0/0** | 0/8 (EMA ~1.9 – 2.5) | 0/0 | 0.46 m |
| walk24_msole_gh4 (hinge 4 @ 1.2) | 0/8, 0/5, 1/1 | falls 1 – 2/8 | 0/0 | 0.46 |
| walk24_msole_gh10 | 0/0 | 0/0 | 0/0 | **no** (0.07): stands still |
| walk25_msole_d13 (STS3215 delay 1:3) | 0/6, 0/4, 0/4 | 0/8 (1.8 – 1.9) | 0/0 | 0.59 |
| walk25_msole_d13_gh4 | 0/0 | 0/0 | 0/0 | **no** (0.06) |
| walk25_msole_d23 (delay 2:3) | **0/0 at all speeds** | 0/2 – 0/5 (~1.5) | walk→stop 0/8, x1.5 1/1 | 0.49 |
| walk25_msole_d13_gh2h14 (hinge 2 @ 1.4) | 0/1, **0/0, 0/0** | 0/7 – 0/8 (1.7 – 1.8) | 0/0 | 0.45 |
| **walk25_msole_d13_gh2h14_s1** (seed 15) | **0/0 at all speeds, peak ≤ 1.05** | 0/4 – 0/7 (mean 1.43 – 1.63) | **0/0** | 0.47 |
| walk26_msole_d23_more (+300M) | 0/1 each | 0/8 | x1.5 1/1 | 0.45 |
| walk26_msole_d23_ws13 | 0/0 | 0/8 (2.0 – 2.5) | push 0.4 1/1 | 0.52 |

Lessons:

1. The guard trips at stride onset on the refit actuator because training's
   per-servo STS3215 delay draw (0:2 ticks, mean 20 ms) almost never puts every
   STS3215 at the robot's large-step 40 ms. Centring it (`sts3215=1:3`) is the
   lever.
2. A gyro hinge at 1.2 rad/s with weight ≥ 4 teaches standing still. Gate every
   guard pass on forward travel.
3. A gentle hinge (2 above 1.4) plus the 1:3 delay is the best recipe, and two
   seeds reproduce it.
4. Over several strides on refit, every walking policy runs EMA 1.4 – 2.5 rad/s
   with almost no falls. The guard's 1.5 limit, not falling, is what blocks a
   few strides. **Tom's decision:** raise the guard's rate limit while a walk
   command is active, or keep training.

**Deploy candidates (built, NOT flashed; Tom's go needed):**

- **`deploy/walk25-d13-gh2h14-s1`:** the best.
- `deploy/walk25-d13-gh2h14`.
- `deploy/walk23-msole-ws`.

Link scripts: `stride1_04` and `stride1_03` (0.2 is clamped to a stand by the
walk band).

`fallback.job` = the d13_gh2h14 recipe. Queued: walk27_gh2h14_s1_more and
walk27_gh2h14_s1_gh3. Held: walk22_fmeas (old plant), walk23_msole / msole_ws_s1
(superseded), and d13_gh6 (a stronger hinge collapses).

### Night of 2026-11-05 (evaluated 2026-11-06)

**Stride only (get-up parked, Tom 11-05).** The night ran from 19:30 on 11-05 to 02:29 on 11-06, all
`SYNC=ok`. One fixer run: the referee crashed on a seed that fell before metronome's settle (#231, a
proper fix with a test; no stopgap to finish). `night/fixer.log` shows nothing else.

**Merged / branched:** `train/omni-night` is merged to main (`--dq-obs-window`, `--dq-obs-quantum`,
`--cmd-crouch-range`, `--init-norm-crouch`, the dq-lag probes), because its students are the only ones
that survive the robot probes below. Also new today: `--yaw-kick-range` (off by default, bit-exact),
the stop-timing, `robot`, margin and yaw-kick probes, and `experiments/policy/yaw-gap/`. Not brought in:
`fw/power-lite-rail` (#229) and `cad/shoulder-wire-window` (#228), which don't bear on stride;
`fw/walkrec-tilt-in-grace` is the hardware session's and awaits Tom.

**Upstream:** #230 removed the pre-v6 plants and #227 merged the walk-recovery firmware. Neither changes
the legs plant, so comparisons hold. Collect still can't build SIL numbers for these runs: `obs_spec.h`
on main is the 147-dim walk16 spec and these runs need 165. Deploy branches regenerate it, so this does
not block a deploy, but the card has no SIL number for any of them.

**The robot, 11-06 morning (Tom's go; another session flew it, omni5_dqlag_s128r24 on carpet):**

- stride1_03: stood. Rate trip 3.08 at +904 ms; yaw swung +27 to -17 deg and ended -6.7 (IMU).
- steps5_03: about 4 steps, rate trip 3.07 at +1200 ms, then tipped over at about +2.6 to +3.15 s.
- Flight recorder on for both, so we have the first per-tick data on this policy family.
- **The robot is out of service.** Re-homing for the next test read a ~5 deg lean with every joint at zero;
  Tom found a broken leg link, most likely from the steps5 fall, and is printing a replacement.
  `stride1_03e` was not run, and no robot tests are planned until Tom reports the repair. It stays the next
  test. PR #232 (tilt judged during the walk-recovery grace, the gap this fall exposed) is open for Tom.

**What today's analysis found (`experiments/policy/yaw-gap/README.md`):**

1. **The stride command outlives the clock cycle.** stride1_03 ended at +700 ms, past the stand phase, so
   the coasting clock ran to +1320 ms under the stand command and the robot took a third swing. Grade's
   schedule ended on the tick that lands on the stand phase, so it never saw this. Ending 20 or 40 ms
   late trips all 13 students 8/8; 40 ms early is clean for 7 of 13, including all four dq-lag students. The hardware session has built
   `stride1_03e` (ends 57 ms early) on `deploy/omni5-dqlag-walkrec`, awaiting Tom's go.
2. **The refit actuator is too fast.** Robot peaks: hip pitch 246 - 254, knee 281 - 303 deg/s, in all
   three flight records. The refit sim reaches 360+. The new `robot` probes use 0.87 / 1.0 and 60 ms.
3. **Robot-like dq is the lever that works in sim.** Only the four dq-lag students have 0 falls on all
   six `robot` probes. But the same policy fell on the robot, so this gate is necessary, not sufficient.
4. **The delay margin is thin.** Probes at dq window 5 / 6 are the first to reach the robot's rate
   (omni5 steps5: 3.08 / 3.36, 2/8 falls each, robot 3.07). The register fit says window 2, so this does
   not show the robot has that lag; it shows where the margin ends.
5. **The second swing's yaw is still open.** +42 deg on the robot by +720 ms vs about +9 in the sim at
   the robot's speed. Replaying the robot's joints on the plant does produce it, and contact barely
   matters on the first swing, which corrects 11-05's "the floor gives 2.5x too little" reading. The sim
   is not producing the robot's joint motion. Hypothesis, untested: a late right-foot landing leaves the
   body nearly free while the legs scissor.

**Students** (`grade.py`, measured sole, 8 seeds; falls/trips at the 1.5 line; grades in
`/tmp/plan1106/` on mira; firmware's walking rate limit is now 3.0, so a walking "trip" here is not a
firmware trip). All WALK. Directions f / b / L / R / turn L / turn R; ideals +1.2 / -1.0 / +0.6 / -0.6 /
+115 / -115.

| student | parent, variable | card T→S | stride1 refit 0.6 / 0.4 / 0.3 | x1.5, push, walk→stop | robot: stride1, late40, steps5 | steps5 dq5, dq6, dead80 | directions | verdict |
|---|---|---|---|---|---|---|---|---|
| **omni5_dqlag** | omni1 + dq lag | 39→**51** | 0/5, 0/0, 0/0 | 0/0 ×3 | 0/8, 0/8, 0/8 | 2/8, 2/8, 1/8 | +1.35 -0.88 +0.51 -0.76 +74 -125 | **held; on the robot**, fell on steps5 |
| omni5_dqlag_s1 | seed | 39→42 | 0/0, 0/8, 0/8 | 0/0 ×3 | 0/8, 0/8, 0/8 | **0/8, 1/8, 0/8** | +1.37 -0.94 +0.83 -1.00 +99 -128 | best delay margin and directions; trips stride1 |
| omni6_dqlag_crouch | omni5 + crouch channel | 33→37 | 0/8, 0/8, 0/7 | 2/2, 0/0, 0/6 | **0/0**, 0/8, 0/4 | 1/8, 4/8, 0/8 | +1.48 -0.96 +0.80 -0.59 +84 -116 | lowest rates on `robot`; loses x1.5 |
| omni6_dqlag_crouch_s1 | seed | 34→29 | 0/7, 0/7, 0/3 | 0/0, 0/0, 0/8 | 0/7, 0/8, 0/6 | 3/8, 6/8, 0/8 | +1.35 -1.07 (3 falls) +0.72 -0.49 +8 -141 | lost turn L |
| omni1_d13_sub25 | walk21 + submix 0.25 | 31→32 | 0/0 ×3 | 8/8, 0/0, 0/0 | 4/7, 7/8, 0/8 | 8/8, 8/8, 8/8 | +1.40 -0.96 +0.72 -0.80 +59 -145 | six directions, no margin |
| omni1_d13_sub25_s1 | seed | 36→34 | 0/0 ×3 | 0/0 ×3 | 0/4, 0/8, 0/8 | 8/8, 7/8, 8/8 | +1.46 -1.04 +0.69 -0.82 +80 -131 | passes the 11-05 bar, fails every margin probe |
| omni3_d13_sub30 | submix 0.30 | 37→36 | 0/0, 0/1, 0/0 | 4/7, 0/0, 0/0 | 1/7, 0/8, 2/8 | 8/8, 8/8, 6/8 | +1.15 -1.20 +0.55 -0.59 +65 -127 | no gain over 0.25 |
| omni2_d13_gh2h14_sub25 | omni1 + hinge 2@1.4 | 34→24 | 0/0 ×3 | 0/0 ×3 | 3/4, 3/8, 6/7 | 8/8 ×3 | +1.11 0 0 0 +12 -6 | **hinge erased five directions** |
| walk28_d13_gh3h14 | walk25 + hinge 3@1.4 | 25→32 | 0/0 ×3 | 0/0 ×3 | 0/0, 7/8, 2/8 | 8/8 ×3 | +0.97 0 0 0 +2 -67 | forward only; stride3 0/0 on refit, a first |
| walk28_d13_gh3h14_s1 | seed | 25→30 | 8/8, 5/8, 5/6 | 8/8, 0/0, 0/0 | 3/3, 1/8, 7/8 | 8/8 ×3 | +1.19 0 0 -0.49 +8 -12 | not replicated |
| walk27_gh2h14_s1_more | +300M | 23→24 | 0/0 ×3 | 6/6, 0/0, 0/1 | 8/8, 2/8, 3/8 | 8/8 ×3 | +1.15 0 0 0 +53 -51 | continuation lost x1.5 again |
| walk27_gh2h14_s1_gh3 | hinge 3 | 26→27 | 0/0 ×3 | 7/7, 3/0, 0/0 | 0/3, 0/8, 1/8 | 8/8, 8/8, 1/8 | +1.13 0 0 0 +43 -55 | lost x1.5 |

**Hypotheses:**

- Train on the robot's dq: **held in sim.** Falls on the `robot` probes went to 0 and chatter stayed at
  3.2 or less. On the robot, neither of today's two runs tripped on chatter, but the rate trips and a
  steps5 fall remain.
- Crouch channel: **partly.** At crouch 0.9 omni6 has no falls (trips 6/6 at the 1.5 line) and its seed
  falls 4/6 on stride1; omni5, untrained on the channel, falls 6/6.
- Hinge at 1.4 with omni: **did not hold.** It erases directions.
- Submix 0.30: **no gain.**

**Distil gap** (teacher→student on the card): -10 to +12, median about +1. Not the limit right now.

**Tonight (each followed by its stock distil; BRANCH=main):**

| # | run | parent | variable | hypothesis |
|---|---|---|---|---|
| 1 | omni7_rs | omni5_dqlag | the robot actuator: `--servo-envelope` hip 0.87, knee 1.0; delay `sts3215=2:4` | planned for the joints it has: `robot` steps5 rate and dq5 / dead80 falls down, six directions kept |
| 2 | omni7_rs_s1 | omni7_rs | seed | replicate |
| 3 | omni8_rs_dq25 | omni7_rs | `--dq-obs-window 2,5` | dq5 and dq6 0 falls, rate under 2.5 |
| 4 | omni8_rs_dq25_s1 | omni8_rs_dq25 | seed | replicate |
| 5 | omni9_rs_crouch | omni7_rs | crouch channel | keeps omni6's low rate; grade at crouch 0.9 |
| 6 | omni10_rs_yk | omni7_rs | yaw kicks 0.5 - 2.5 rad/s | stride1 yk3 falls to 0 (omni5 4/8) |
| 7 | omni11_rs_lowswing | omni7_rs | swing height 0.06, lift 0.05 | less rate and yaw, every swing still >= 3 cm |
| 8 | omni12_rs_grace07 | omni7_rs | `--stop-grace-s 0.7` | stride1 late40 trips down |
| 9 | omni13_rs_gh1h20 | omni7_rs | hinge 1 above 2.0 rad/s | less runaway rate, all six directions kept |

Rank tomorrow by the planner's three criteria, then the `robot` and margin probes. No student reaches
hardware on these alone: the robot's result outranks them.

**Fallback:** the omni7_rs recipe.

### Night of 2026-11-06 (evaluated 2026-11-07)

**Precision at reduced speed (Tom 11-06, after omni14_shp8 on the robot: "significant side to side movement
of the feet with not as much forward motion as desired, but the servos are still moving very fast. focus on
the precision of movement with reduced speed").** Stride only; get-up stays parked.

**The runner** ran from 12:32 on 11-06 (daytime GPU is allowed) to 05:13 on 11-07, with no break. The
interactive robot session queued and graded the `prec*` line and held the planner's omni9-13 (1.5 Hz
variants; note `queue/held/WHY-1106220009-omni9..13.txt`). There were 24 teachers and distils, all exit 0
and all on the verified origin tip (`train/gait-freq`, `train/joint-speed` or `main`). The fixer did not
run (`fixer.log` ends 11-06 08:01). `omni8_rs_dq25_s1`'s distil missed the 05:00 cut and runs tonight.

**The robot, 11-06 (`hw_sessions/2026-11-06/NOTES.md`): back in service.** Tom replaced the broken leg
link, and the robot ran with a 2.5 deg lean baseline.
- omni5_dqlag on `stride1_03e` (the command ends 57 ms early): no third swing, which fits the late-stop
  finding. But the rate still tripped (3.00) during the second swing, and on battery (3.18) with a +55 deg
  left spin.
- omni14_rs_shp8 at `shape 8`, battery:
  - Run 1: a normal stride. Then the robot tipped slowly at the stand and the policy folded both hips. That
    tripped the pose guard 2.26 s after the walk, outside the recovery window, and it fell during the hold's
    autohome. Firmware note in NOTES: the autohome should need < 10 deg.
  - Runs 2-3 (shorter post-stride window): **no trip and no fall**. Yaw peaked 33-36 deg and ended at
    +4 / -3 deg with heading hold on.
- Tom's verdict on runs 2-3 launched the prec line. In flight, the knees peak at 281-299 deg/s and the
  hip pitch at 257-275, both at servo top speed. The L/R knee range is 72 / 51 deg.

**The collect cards for prec5-prec16 are STALE.** `~/code/robot` referees on `main`, which had no
`--gait-freq`. Its CPU env drops `gait_freq_range`, so every 1.0 / 0.75 / 0.6 Hz policy was scored on the
old 1.25-1.75 Hz clock. I re-refereed six students on `train/joint-speed`
(`/tmp/plan1107/ref_*.log`):

| student | stale card | correct clock | walk_steps L/R min peak | swings >= 3 cm (median peak) |
|---|---|---|---|---|
| prec16_f075_js20 | 25/160, falls 54 % | 25/160, falls 55 % | 0.3 / 0.4 cm | 4 % (1.2 cm) |
| prec13_f075_l2 | 26, 59 % | 29, 39 % | 0.3 / 0.2 | 8 % (1.4) |
| prec14_f06_l2 | 19, 44 % | 25, 34 % | 0.4 / 0.3 | 9 % (1.3) |
| prec15_f075_cap180 | 18, 75 % | 19, 63 % | 0.4 / 0.5 | 18 % (1.9) |
| prec12_f075_l3 | 24, 63 % | 22, 56 % | 0.5 / 0.5 | 44 % (2.5) |
| prec10_f10_js20 | 33, 54 % | 29, 62 % | 1.6 / 1.3 | 81 % (4.1) |

The family card commands up to 0.7 m/s, and this line trains on 0.05-0.24, so the card is not its
yardstick. grade.py is. Fixed for the future: `train/joint-speed` is merged to main today (below).

**The 2 cm lift is a shuffle.** prec16 reaches a median swing peak of 1.2 cm, and its lowest step peaks
at 0.3 cm. Tom's 10-24 rule is >= 3 cm on every step, and on carpet a 1 cm swing risks stubbing. Tonight's
prec22 tests a 3 cm lift with the joint-speed cost. **Tom: does the 3 cm rule still hold for the
reduced-speed gait?**

**Merged / branched:** I merged `train/joint-speed` (`--gait-freq`, `--w-joint-speed` / `--joint-speed-soft`;
both opt-in, defaults byte-identical, `tests/test_gait_freq.py`) to main. The morning referee then runs
each policy on its own clock, and tonight's prec jobs could run on main. They still name
`BRANCH=train/joint-speed`: the training code is the same, and main only adds #248. `deploy/prec16-f075` (the prec16 student, not
flashed) and `fw/heading-hold` (#247) belong to the hardware session and await Tom. Not brought in:
#228, #229, #232 (they don't bear on stride training) and #206 (the console).

**Upstream:** #248 (gen_obs_spec's dq-lag view off for the obs vectors) changes no training or plant.
Comparisons hold.

**Students** (`grade.py` on `train/joint-speed`, measured sole, 8 seeds, SHAPE_HZ = the trained shaper;
falls / trips at the 1.5 line; `/tmp/plan1107/grade{A,B}.md`). Firmware's walking limit is 3.0, so a walking
"trip" here is not a firmware trip. The hardware session's WalkRecovery grade (`grade_recover.py`)
gave prec16 0 / 0 on every probe. Directions: f / b / L / R / turn L / turn R, ideals +1.2 / -1.0 /
+0.6 / -0.6 / +115 / -115.

| student | parent, variable | x1.5, push, walk→stop | stride1 refit 0.6 / 0.4 / 0.3 | robot: stride1, late40, steps5, back3 | dq5, dq6, dead80 | directions | mean knee L/R deg/s (steps5 0.3) | verdict |
|---|---|---|---|---|---|---|---|---|
| **prec16_f075_js20** | prec13 + js 0.2 @ 120 | 0/0, 0/0, 0/8 | 0/8, 0/6, 0/7 | **0/1, 0/0, 0/0, 0/0** | **0/0, 0/0, 0/0** | +0.92 -0.86 +0.47 -0.49 +114 -106 | **77 / 82** (p95 170) | **held**, the best student, but it shuffles (1.2 cm) |
| prec13_f075_l2 | prec6, 0.75 Hz, 2 cm | 0/0, 0/0, 0/8 | 1/8, 0/8, 0/8 | 0/8, 0/8, 0/0, 0/0 | 0/0 ×3 | +0.46 -0.99 (2 falls) +0.47 -0.47 +133 -128 | 87 / 118 (p95 214) | the slower clock works; fwd short |
| prec14_f06_l2 | prec6, 0.6 Hz | 0/0, 0/0, 0/8 | 0/8 ×3 | 0/8, 0/8, 0/0, 0/8 | 0/5, 0/8, 0/0 | +0.54 -0.76 +0.33 -0.44 +137 -89 | (p95 195-212) | **does NOT walk** on walk→stop (v cap 0.19) |
| prec15_f075_cap180 | prec13 + limit 180,3000 | 0/0, 0/0, 0/8 | 0/7, 0/6, 0/3 | 0/8, 0/8, 0/8, 0/3 | 0/8 ×3 | +0.62 -0.41 (2) +0.32 **-0.03** +79 -112 | (p95 169) | not held: lost side R |
| prec12_f075_l3 | prec6, 0.75 Hz, 3 cm, low-swing 10 | **8/8**, 0/0, 3/8 | 0/8 ×3 | 0/8, 0/8, 0/0, 0/8 | 0/0, 0/1, 0/1 | +0.34 (2) -1.43 (**8**) +0.40 -0.48 +128 -77 | (p95 216) | not held: x1.5 and back |
| prec10_f10_js20 | prec6 + js 0.2, 1.0 Hz | **5/5**, 0/0, 0/8 | 0/8 ×3 | 0/8, 0/8, 0/4, 0/8 | 0/7, 0/8, 0/6 | +1.09 -1.06 (1) +0.49 -0.65 +90 -121 | (knee range 123/82) | lost x1.5 |
| omni14_rs_shp8 | omni7 + shaper 8 | 0/0, 0/0, 0/0 | 0/8 ×3 | 1/4, 0/8, 0/8, 0/8 | 0/8, 1/8, 0/8 | +1.25 -0.80 (**8**) +0.80 -0.44 +107 -118 | 164 / 178 | flown 11-06; loses back |
| omni7_rs | omni5 + robot actuator | 0/0, 0/0, 0/0 | 0/8 ×3 | 0/8, 0/8, 0/8, **8/8** | 0/8, 2/8, 0/8 | +1.20 -0.71 (**6**) +0.59 -1.05 +148 -130 | — | not held: loses back |
| omni7_rs_s1 | seed | 0/0, 0/0, 0/1 | 0/8 ×3 | 0/8 ×4 | 0/8 ×3 | +1.13 -0.86 (**8**) +0.92 -0.78 +150 -129 | — | replicates the back loss |
| omni8_rs_dq25 | omni7 + dq window 2,5 | **3/3**, 0/0, 0/6 | 0/6, 0/8, 0/8 | 0/2, 0/8, 0/3, 0/8 | 0/8, 0/8, 0/6 | +1.18 -0.89 (**8**) +0.64 -0.19 (3) +21 (2) -81 (5) | — | **not held**: lost x1.5 and turns |

Not graded: prec1/3/4 (the 180 deg/s limit at 1.5 Hz stands still: dx 0, walk_steps peak 0.0 cm),
prec2 (lower lift alone: same speed), prec5/6/8/9 (1.0 Hz: knees still at the ceiling, per the hardware
session's speed table), omni14_shp6 (the parked 1.5 Hz line).

**Hypotheses:**

- The robot actuator (omni7): **did not hold.** The robot-probe falls stay at 0, but walking backward falls
  6/8 (seed 8/8). dq window 2,5 (omni8): **did not hold**. It lost x1.5 and the turns.
- Firmware speed limit alone (prec1/3/4 at 1.5 Hz, prec15 at 0.75): **did not hold.** It stands still, or
  loses a direction.
- Slower clock (prec5 / prec13 / prec14): **held, at 0.75 Hz.** At 1.0 Hz the speed doesn't change. At 0.6 Hz
  it no longer travels 0.3 m on walk→stop.
- Soft joint-speed cost on the 0.75 Hz gait (prec16): **held.** Mean knee 77/82 deg/s (was 164/178), and 0
  falls on every probe including the delay margin. Open: knee peaks ~229, yaw drift ~+29 deg per 5 steps,
  L/R knee range 91/50, and the 1.2 cm shuffle.

**Distil gap** (teacher→student on the stale cards): prec16 22→25, prec13 26→26, prec12 18→24, prec10
24→33, omni7 31→34, omni7_s1 29→39, omni8 32→27, omni14_shp8 32→38. Median about +3, so distillation is
not the limit.

**SIL:** collection still builds no SIL number (`libctrl_sil.so` is built for the walk16 spec; these runs
need 165 dims). Deploy branches regenerate it.

**Tonight** (each followed by its stock distil). The hardware session queued the first two. All are
`BRANCH=train/joint-speed` and 300M from prec16 unless noted:

| # | run | parent | variable | hypothesis |
|---|---|---|---|---|
| 0 | distil omni8_rs_dq25_s1 | — | (left over) | — |
| 1 | prec18_f075_js20_s1 | prec13 | seed 15 (prec16's recipe) | prec16's 0 falls / 0 trips are the recipe, not the draw |
| 2 | prec17_f06_js20 | prec16 | 0.6 Hz clock, v 0.05-0.19, 600M | lower mean speed with 0 falls kept (prec14 lost walk→stop travel) |
| 3 | prec19_f075_js20_cap180 | prec16 | `--fw-limit 180,3000` | knee peak < 180 deg/s without prec15's lost side R |
| 4 | prec20_f075_js20_mirror | prec16 | `--w-mirror-loss 1.0` (maps checked on the 165-dim obs) | L/R knee range 91/50 closes to ~15 deg; yaw drift falls |
| 5 | prec21_f075_js40 | prec16 | `--w-joint-speed 0.4` | mean knee < 77/82 with 0 falls; travel >= 0.6 m / 5 steps |
| 6 | prec22_f075_js20_l3 | prec16 | lift 3 cm (`--mimic-lift 0.03 --swing-height 0.035`) | >= 3 cm clearance comes back at mean knee < 100 deg/s |
| 7 | prec23_f075_js20_head | prec16 | `--w-heading 1.0` (was 0) | yaw drift +29 → < 10 deg per 5 steps, turns kept |
| 8 | prec24_f075_js20_crouch | prec16 | crouch channel (`--cmd-crouch-range 0.85,1.0 --init-norm-crouch`) | Tom's knee bend at 0.9 with x1.5 kept (omni6 lost it at 1.5 Hz) |

Rank tomorrow: 0 falls on the robot / margin probes and all six directions first, then mean knee
speed, time above 180, knee symmetry, yaw drift and swing clearance. Grade on main (merged) with
SHAPE_HZ=8.

**Fallback:** the prec16 recipe (was omni7_rs, saved as `fallback.job.omni7rs-20261107`).

### Night of 2026-11-07 (evaluated 2026-11-08)

**Precision at reduced speed, night 2.** Stride only; get-up stays parked. There was no new comment from Tom on
#137, so **the 3 cm question is still open**.

**The runner** ran 22:00 – 04:26. It ran the left-over omni8_rs_dq25_s1 distil, then 8 prec teachers and their distils. All
exited 0 on the verified origin tip (`train/joint-speed` d54fe0f, which is identical to main's training code: main adds only #250's
dead-code cleanup, and `git diff d54fe0f origin/main -- sim/mjx` touches only `eval_stand_arm.py`). The fixer did not
run (`fixer.log` ends 11-06 08:01). The collection cards are on main, which carries `--gait-freq` since 11-07, so they
were scored on the right clock this time. Collection still gives no SIL number: `libctrl_sil.so` is built for the walk16
spec. This is known, and the deploy branches regenerate it.

**Merged / branched:** nothing. No open PR or local branch bears on stride training. `deploy/prec16-f075` (the prec16
student, not flashed), #247 (heading hold) and #232 (tilt in the walk-recovery grace) are firmware/deploy branches for
Tom and the hardware session. Tonight's jobs run on `BRANCH=main`. The training code there is byte-identical to last
night's, and every recipe was parsed with main's `make_parser()` before preflight.

**Students** (`grade.py` on main, measured sole, 8 seeds, SHAPE_HZ=8; falls/trips; `/tmp/plan1108/gradeA.md`, `gradeC09.md`).
Every slow-clock student trips `pose` on walk→stop and stride1 refit: the closing step outlasts the 0.3 s pose hold
(known, see 11-07). The robot probes are stride1 0.3 / late40 / early40, steps5, back3 and walk→stop. Directions are f / b / L / R / turn L / turn R
(ideal +1.2 / −1.0 / +0.6 / −0.6 / +115 / −115).

| student | variable vs parent | x1.5, push, walk→stop | stride1 refit 0.6 / 0.4 / 0.3 | robot probes | dq5, dq6, dead80 | directions (falls) | verdict |
|---|---|---|---|---|---|---|---|
| prec16_f075_js20 (re-graded) | — | 0/0, 0/0, 0/8 | 0/8, 0/6, 0/7 | 0/1, 0/0, 0/0, 0/0, 0/0, 0/8 | 0/0 ×3 | +0.92 −0.86 +0.47 −0.49 +114 −106 (0) | **reproduces** 11-07 |
| prec18_f075_js20_s1 | seed 15 of prec16's recipe | 0/0, 0/0, 0/8 | 0/8 ×3 | **0/8, 0/8, 0/8**, 0/0, 0/0, 0/8 | 0/0, 0/1, 0/0 | +0.91 −0.83 +0.43 −0.54 +122 −97 (0) | **half held**: 0 falls everywhere replicates; prec16's 0 robot trips was the draw (8/8 `pose` at 3.6 s) |
| prec17_f06_js20 | 0.6 Hz, 600M | **8/8**, 0/0, 0/8 | 0/1, 0/2, 0/8 | 0/2 ×3, 0/0, 0/0, 0/8 | 0/0, 0/1, 0/2 | +0.61 −0.67 +0.29 −0.39 +106 −95 (0) | **not held**: lost x1.5, does NOT walk |
| prec19_f075_js20_cap180 | `--fw-limit 180,3000` | 0/0, 0/0, **4/8** | 0/8, 0/4, 0/7 | 0/1 ×3, 0/2, 0/8, 0/7 | 0/8, 0/8, 0/3 | +0.44 −0.60 (1) **+0.02 −0.10** (1) +115 −100 | **not held**: the L knee moves 4 deg (one-legged hop, yaw +74 on steps5) |
| prec20_f075_js20_mirror | `--w-mirror-loss 1.0` | 0/0, 0/0, 0/8 | **5/8**, 0/8, 0/2 | 0/0, 0/2, 0/8, 0/0, 0/6, 0/8 | 0/0, 0/1, 0/0 | +0.86 −0.92 +0.37 −0.46 +108 −107 (0) | **symmetry held** (below); yaw moved, not fixed; stride1 0.6 is out of band |
| prec21_f075_js40 | js 0.4 | 0/0, 0/0, 0/8 | **6/7**, 0/8, 0/8 | 0/4, 0/7, 0/0, 0/0, 0/0, 0/8 | 0/0, 0/2, 0/0 | +0.84 −0.79 **+0.01** −0.40 +109 −143 (0) | **not held**: lost side L |
| prec22_f075_js20_l3 | 3 cm lift | **8/8**, 0/0, **5/8** | **8/8**, 1/7, 0/0 | 0/0 ×3, 0/1, 0/8, 0/8 | 0/8, 0/8, 0/0 | +0.78 −1.01 +0.49 −0.48 +115 −126 (0) | **not held**: lost x1.5 and walk→stop |
| prec23_f075_js20_head | `--w-heading 1.0` | **4/4**, 0/0, 0/8 | 0/8 ×3 | 0/8, 0/8, 0/0, 0/3, 0/0, 0/8 | 0/0 ×3 | +0.73 −0.86 +0.43 −0.39 **+136 −134** (0) | **not held**: lost x1.5; turns overshoot |
| **prec24_f075_js20_crouch** @ 1.0 | crouch channel 0.85-1.0 | 0/0, 0/0, 0/8 | 0/8, 0/8, 0/6 | 0/0, 0/8, 0/1, 0/0, 0/8, 0/8 | 0/1, 0/0, 0/0 | +0.88 −0.84 +0.44 −0.46 +133 **−81** (0) | **held** |
| **prec24** @ crouch 0.9 | (graded with cmd[3] = 0.9) | 0/0, 0/0, 0/8 | 0/7, 0/8, 0/8 | 0/8, 0/8, 0/0, 0/0, 0/8, 0/6 | 0/0 ×3 | +0.82 −0.84 +0.47 −0.45 +110 **−79** (0) | **held**: Tom's knee bend with 0 falls on every probe; turn R short |
| omni8_rs_dq25_s1 (shape 10) | seed of omni8 | 0/0, 0/0, 0/8 | 1/8, 0/8, 0/8 | 0/8 ×6 | 0/8, 0/8, 1/8 | +1.08 **−0.68 (6)** +0.64 −0.44 +111 −107 | **not held**: replicates omni8's back loss |

**Speed table** (new: `experiments/policy/shaper-train/speed.py`, grade.py's episode with the speed stats added. It takes the 50 Hz qvel over the walk window of
`steps5 0.3 robot` (2.5 cycles at 0.3 m/s), 8 seeds. "above 180" is the share of walk ticks where any knee or hip pitch is above 180 deg/s.
This method reads prec16 at 83/68; the hardware session's method read 77/82. Compare students within this table only.)

| student | mean knee L/R | mean hip pitch L/R | knee p95 / peak | above 180 | knee range L/R deg | dx m | yaw deg (steps5 / fwd 4 s) |
|---|---|---|---|---|---|---|---|
| prec16 | 83 / 68 | 66 / 76 | 220 / 229 | 0.52 | 67 / 47 | +0.68 | +38 / +2 |
| prec18 (seed) | 91 / 85 | 67 / 81 | 221 / 229 | 0.60 | 71 / 62 | +0.72 | +34 / +3 |
| prec17 (0.6 Hz) | 75 / 64 | 58 / 56 | 218 / 229 | **0.32** | 73 / 56 | +0.65 | +10 / −4 |
| prec19 (cap 180) | **6** / 79 | 21 / 57 | 220 / 231 | 0.28 | **4** / 65 | +0.34 | +74 / +101 |
| prec20 (mirror) | **73 / 74** | 67 / 67 | 219 / 226 | 0.44 | **57 / 54** | +0.70 | **+12 / −54** |
| prec21 (js 0.4) | 73 / 57 | 59 / 76 | 219 / 227 | **0.26** | 56 / 40 | +0.74 | +22 / +3 |
| prec22 (3 cm) | 85 / 84 | 74 / 85 | 220 / 228 (fwd: 297) | 0.51 | 67 / 58 | +0.82 | +31 / −2 |
| prec23 (heading) | 83 / 76 | 60 / 76 | 223 / 229 | 0.46 | 66 / 52 | +0.67 | **+19 / −20** |
| prec24 (crouch 1.0) | 85 / 79 | 68 / 86 | 220 / 230 | 0.47 | 67 / 55 | +0.74 | +32 / +8 |
| prec24 (crouch 0.9) | 84 / 79 | 70 / 84 | 220 / 229 | 0.43 | 68 / 54 | +0.69 | +29 / +9 |

The knee peak, ~229 deg/s, sits at the robot-speed plant's ceiling in every student. No variable moved it. Yaw is
deterministic per probe (per-seed spread is ±5 deg): prec20 turns −49 to −59 on every fwd seed.

**Clearance** (student scorecards, `walk_steps` L/R min peak, and the share of swings ≥ 3 cm with the median peak): prec16 0.3/0.4 cm, 4 % (1.2 cm).
prec22 (3 cm lift) reaches 0.4/0.4 cm, 17 % (1.8 cm). Every other prec student stays at 0.2 – 0.4 cm and 3 – 7 % (1.1 – 1.5 cm).
**The shuffle survives every variable tried.** Diagnosis: the swing-height kernel is
`exp(-err²/feet_phase_s2)` with s2 = 0.002, so a 1 cm swing against the 2.5 cm target still earns 0.73 of the reward,
and the policy pays almost nothing for shuffling. Tonight tests a tighter kernel (s2 0.0008: 0.46) and a higher
kernel target with the reference unchanged. That is a different lever from prec22, which raised the joint-space reference and
lost margin.

**Hypotheses:**
- Seed (prec18): 0 falls and six directions **held**. prec16's 0 robot-probe trips **did not hold**: they are `pose` trips
  at the closing step, the slow-clock pattern.
- 0.6 Hz with js (prec17): **not held**. It halves the time above 180 but loses x1.5 (8/8) and walk→stop travel. The
  0.6 Hz clock is closed for now.
- Firmware 180 deg/s cap (prec19): **not held**, the third failure (prec1/3/4, prec15, prec19). The left leg
  stops stepping. The cap is closed as a training variable.
- Mirror loss (prec20): **held for knee symmetry** (range 67/47 → 57/54, mean 73/74). It does not fix yaw: the
  drift changes sign by probe (+12 / −54), and stride1 0.6 refit falls 5/8 (0.6 m/s is outside the 0.05-0.24 band).
- js 0.4 (prec21): **not held**. It halves the time above 180 but loses side L (dy +0.01).
- 3 cm lift (prec22): **not held**. Clearance rises a little (median 1.8 cm) at the cost of x1.5 8/8 and walk→stop 5/8 falls.
- Heading 1.0 (prec23): yaw drift halves, but x1.5 is lost (4/4). **Not held** as a candidate. Tonight tries 0.3.
- Crouch channel (prec24): **held**. 0 falls on every probe at crouch 0.9 and 1.0. Speed is unchanged from prec16. Turn R is
  short (−80 vs −115).

**Distil gap** (teacher → student, card seed-passes): prec18 25 → 27, prec17 18 → 22, prec19 17 → 19, prec20 29 → 23,
prec21 26 → 23, prec22 28 → 35, prec23 25 → 29, prec24 27 → 34. Median about +2. Distillation is not the limit.

**Ranking (deploy view):** prec24 (crouch 0.9) ≥ prec16 > prec18 > prec20. None clears 3 cm. If Tom accepts the shuffle,
prec24 is the candidate to put on the robot after prec16. The firmware already carries the crouch command channel
(cmd[3]: `linkproto` watchdog `cmd_crouch_`, default 1.0, and battguard's landing crouch). I have not checked which
operator command sets it to 0.9.

**Tonight** (9 teachers + distils, `BRANCH=main`, 300M warm starts, ~43 min a pair, ends ~04:30):

| # | run | parent | variable | hypothesis |
|---|---|---|---|---|
| 1 | prec25_f075_js20_s2t | prec16 | `--feet-phase-s2 0.0008` | median swing peak ≥ 1.8 cm with prec16's margin |
| 2 | prec26_f075_js20_sh35 | prec16 | `--swing-height 0.035` (reference lift stays 2 cm) | clearance up without prec22's knee-speed cost |
| 3 | prec27_f075_js20_ls2 | prec16 | `--w-low-swing 2` | lowest step 0.3 → ≥ 1 cm, 0 falls kept |
| 4 | prec28_f075_js20_crouch_mirror | prec24 | `--w-mirror-loss 1.0` | prec20's symmetry on the knee-bend policy, 0 falls kept |
| 5 | prec29_f075_js20_crouch_s1 | prec16 | seed 15 (prec24 recipe) | prec24's 0 falls is the recipe |
| 6 | prec30_f075_js20_head03 | prec16 | `--w-heading 0.3` | steps5 yaw < +20 deg with x1.5 kept |
| 7 | prec31_f075_js30 | prec16 | js 0.3 | time above 180 −25 %, six directions kept |
| 8 | prec32_f075_js20_crouch_s2t | prec24 | `--feet-phase-s2 0.0008` | the bent-knee gait lifts ≥ 1.8 cm |
| 9 | prec33_f075_js20_mirror_s1 | prec16 | seed 15 (prec20 recipe) | is prec20's stride1 0.6 / fwd-yaw cost the recipe or the draw |

Rank tomorrow: 0 falls on the robot, margin and direction probes first, then clearance (median swing peak, lowest step),
then speed (the speed table, same method), knee symmetry and yaw. Grade crouch runs at 0.9 as well
(`experiments/policy/shaper-train/grade_crouch.py`, which patches `set_command`'s cmd[3]).

**Fallback:** the prec24 recipe (crouch channel), saved over the prec16 one (`fallback.job.prec16-20261108`).
Preflight passed 18/18.

### Night of 2026-11-08 (evaluated 2026-11-09)

**Precision at reduced speed, night 3.** Stride only; get-up stays parked. Tom has not commented on #137 since 11-04, so
**the 3 cm question is still open**. There was no hardware session (no new `hw_sessions/2026-11-0[7-9]` directory).

**The runner** ran 22:00 – 05:39 on main (`769812d` → `8681f63`; the commits in between are the SIL twin and the firmware
console, with no training code changed). It ran 8 of the 9 teachers and 7 distils. The prec32 distil and the prec33 pair
did not start before 05:00, so they run first tonight. One fetch failed on DNS at 00:06 and the retry succeeded.

**Fixer (4 sessions, all on prec28).** prec28 died with a CUDA OOM in Warp's `convex_narrowphase` scratch (99 MB) four
times. Each time it was at the **same 16th eval**: twice in full runs at 229M steps, and twice in resumes at +55M. Fixer 1 called it
transient. Fixer 2 blamed an ollama model loading onto the GPU and wrote a Warp mempool hold (branch
`fix/warp-mempool-hold`, 61f986f). Fixer 3 saw the third OOM with no ollama model loaded and ran the hold. Fixer 4 saw the hold fail
too and found the pattern: brax derives the eval key from the seed, so eval index 15 replays the same rollout on every
attempt. It re-queued the resume (`--init-from …_oom229M_b --steps 70624000 --num-evals 12`), which finished.
- **Not merged:** `fix/warp-mempool-hold`. The 4th OOM happened with the hold active, so there is no evidence that it helps.
  It stays a pushed branch with no PR.
- **Stopgap, still open:** `--num-evals 12` avoids the eval but does not explain it. Some rollout on prec28's policy with seed
  14 at eval 15 asks Warp for contact scratch beyond the GPU's headroom, probably from a contact blow-up. Nothing tonight
  warm-starts from prec28.
- **prec28 is confounded:** 229M + 70.6M with a fresh optimizer. Treat it as indicative only.
- **collect-sync fixer (07:15):** `~/code/robot` was left on that branch. The fixer switched it back to main (it is now level with
  origin/main) and kept the uncommitted STL / `one_leg.py` edits.

**Merged / branched:** nothing. The open PRs (#254 beacon vbat, #247 heading hold, #232 walk-recovery tilt, #229 power rail,
#228 CAD, #206 console) are firmware, CAD and console work, with no stride-training content. Tonight runs on `BRANCH=main`.
Every recipe was parsed with main's `make_parser()`, and preflight passed 19/19.

**Students** (`grade.py` on main, measured sole, 8 seeds, SHAPE_HZ=8; falls/trips; `/tmp/plan1109/gradeA.md`,
`gradeC09.md`). **Control re-grade this morning, same code:** prec16, prec24 and prec20 reproduce x1.5 0/0 (`gradeP.md`), so
the losses below are real.

| student | variable vs parent | x1.5 | stride1 refit 0.6 / 0.4 / 0.3 falls | robot probes falls | directions (falls) | verdict |
|---|---|---|---|---|---|---|
| prec25_s2t | s2 0.0008 (prec16) | **8/8** | 0 / 0 / 0 | 0 | +0.83 −0.79 +0.37 −0.44 +104 −122 (0) | not held (margin) |
| prec26_sh35 | swing-height 0.035 (prec16) | **6/6** | 0 / 0 / 0 | 0 | +0.91 −0.95 +0.44 −0.52 +102 −101 (0) | clearance held, margin lost |
| prec27_ls2 | w-low-swing 2 (prec16) | 0/0 | 0 / 0 / 0 | 0 | +0.62 **−0.93 (3)** +0.44 −0.45 +107 −109 | not held |
| prec28_crouch_mirror* | mirror 1.0 (prec24) | **8/8**; 7/7 @0.9 | 0 / 0 / 0 | 0 | +0.77 −0.90 +0.50 −0.50 +96 −116 (0) | not held (confounded) |
| prec29_crouch_s1 | seed 15 (prec24 recipe) | **8/8**; 8/8 @0.9 | 0 / 0 / 0 | 0 | +0.94 −0.91 +0.48 −0.39 +104 **−82** (0) | half held |
| prec30_head03 | heading 0.3 (prec16) | **3/3** | 0 / 0 / 0 | 0 | +0.81 −0.89 +0.43 −0.49 +112 −98 (0) | not held |
| prec31_js30 | js 0.3 (prec16) | **6/8** | 0 / 0 / 0 | 0 | +0.91 −0.81 +0.46 −0.44 +101 −121 (0) | speed held, margin lost |
| prec32_crouch_s2t (teacher) | s2 0.0008 (prec24) | 6/6; **0/0 @0.9** | 1 / 0 / 0 | 0 | +1.00 **−0.92 (3)** +0.49 −0.45 +94 −88 | student tonight |

Every student WALKS. The only falls outside x1.5 are prec27's back (3/8) and the prec32 teacher's back (3/8) and stride1 0.6 (1/8). Every
slow-clock student still trips `pose` on walk→stop, the known closing-step pattern.

**Clearance and speed** (student scorecards; `speed.py` on steps5 0.3 robot, the same method as 11-08, so prec16 reads 83/68 again):

| student | median swing peak / ≥ 3 cm / lowest step | walk_steps median L / R | mean knee L/R | above 180 | knee range L/R | steps5 yaw / fwd yaw |
|---|---|---|---|---|---|---|
| prec16 | 1.2 cm / 4 % / 0.3 | 1.1 / 1.1 | 83 / 68 | 0.52 | 67 / 47 | +38 / +2 |
| prec25 (s2t) | 1.5 / 8 % / 0.3 | 1.5 / 1.2 | 80 / 73 | 0.41 | 64 / 50 | +18 / **−66** |
| **prec26 (sh35)** | **1.6 / 12 % / 0.4** | **1.8 / 1.8** | 80 / 76 | 0.43 | **62 / 53** | **+9 / −8** |
| prec27 (ls2) | 1.3 / 1 % / 0.4 | 1.2 / 1.3 | 77 / 69 | 0.37 | 59 / 48 | +35 / +40 |
| prec28 (crouch mirror) | 1.6 / 6 % / 0.3 | 2.1 / 1.4 | 64 / 80 | 0.40 | **53 / 55** | +30 / +2 |
| prec29 (crouch s1) | 1.3 / 3 % / 0.3 | 1.2 / 1.3 | 86 / 69 | 0.38 | 66 / 49 | +20 / −3 |
| prec30 (head 0.3) | 1.3 / 7 % / 0.3 | 1.1 / 1.2 | 79 / 79 | 0.47 | 62 / 55 | +28 / +1 |
| **prec31 (js 0.3)** | 1.3 / 3 % / 0.4 | 1.5 / 1.5 | **72 / 61** | **0.30** | 56 / 45 | +14 / −22 |

**Hypotheses:**
- s2 0.0008 (prec25): a tighter kernel moves the median 1.2 → 1.5 cm. **Not held**: below the 1.8 target, x1.5 lost, fwd yaw −66.
- Swing height 0.035 (prec26): **the best clearance and yaw so far** (median 1.6 cm, walk_steps 1.8/1.8, yaw +9/−8, knees
  more even). It still falls short of the ≥ 1.8 cm overall target and loses x1.5 (6/6). Of the levers tried, the reward
  target moves the shuffle most.
- w-low-swing 2 (prec27): **not held**. It does not move the lowest step (0.4/0.5 cm). It is the only run that keeps x1.5, and it adds back falls.
- Crouch + mirror (prec28): the knees even out (53/55) on the crouch policy too. It loses x1.5, but the resume confounds it.
- Seed of prec24 (prec29): 0 falls on every probe replicates; **the x1.5 margin does not** (8/8 at 1.0 and 0.9). prec16's
  recipe held x1.5 on 2 of 2 seeds (prec16, prec18), and prec24's crouch recipe on 1 of 2.
- Heading 0.3 (prec30): yaw +38 → +28 only, and x1.5 lost. **Not held.**
- js 0.3 (prec31): **the slowest gait yet** (time above 180 0.30; mean knee 72/61), but the knees are less even and x1.5 is 6/8.

**What the night says.** Every variable that moved the gait (clearance, speed, yaw, symmetry) cost the x1.5 stand margin. The
one that moved nothing (ls2) kept it. In the prec line, x1.5 is a fragile property of the particular draw: it is not trained, it is
inherited from prec16. The repo already has the fix in kind: `--loop-gain-range` trains on exactly the grade's x1.5 law (targets =
0.5 s mean + g × deviation). walk18_shp10lg (11-02) tried it on a policy that already passed x1.5 and was "not a candidate"
because its walking body rate rose to 1.2-1.3 rad/s. The slow gait walks at ~1.0, so it has that headroom. **Tonight
tests loop-gain DR as a margin repair** on three policies that lost x1.5 (prec26 clearance, prec29 crouch, prec31 speed),
with a control on prec16. It also stacks the clearance levers on prec26.

**Distil gap** (card seed-passes, teacher → student): prec25 32 → 30, prec26 23 → 26, prec27 28 → 40, prec28 22 → 34, prec29
20 → 39, prec30 32 → 34, prec31 28 → 32. The median is +4, so distillation is not the limit.

**Ranking (deploy view):** prec16 ≥ prec24 (both x1.5 0/0, 0 falls) > prec26 (best clearance and yaw, no margin). The deploy
candidate is unchanged: `deploy/prec16-f075` (not flashed). None of tonight's students is a candidate until it keeps x1.5.

**Tonight** (after the left-over prec32 distil and prec33 pair: 8 teachers + distils, `BRANCH=main`, 300M warm starts, ~44 min a
pair, ends ~04:40):

| # | run | parent | variable | hypothesis |
|---|---|---|---|---|
| 1 | prec34_f075_js20_sh35_lg | prec26 | `--loop-gain-range 1.0,1.6` | x1.5 back to 0/0 with prec26's clearance (median ≥ 1.6 cm) kept |
| 2 | prec35_f075_js20_lg | prec16 | `--loop-gain-range 1.0,1.6` | control: x1.5 stays 0/0, x2 improves, nothing lost |
| 3 | prec36_f075_js20_sh35_s1 | prec16 | seed 15 (prec26 recipe) | prec26's clearance and yaw are the recipe |
| 4 | prec37_f075_js20_sh35_s2t | prec26 | `--feet-phase-s2 0.0008` | the clearance levers stack: median ≥ 2.0 cm |
| 5 | prec38_f075_js20_crouch_sh35 | prec24 | `--swing-height 0.035` | the bent-knee gait lifts like prec26 |
| 6 | prec39_f075_js20_sh45 | prec26 | `--swing-height` 0.035 → 0.045 | the swing-height trend continues: median ≥ 2.0 cm, mean knee < 90 |
| 7 | prec40_f075_js20_crouch_lg | prec29 | `--loop-gain-range 1.0,1.6` | repair 2: x1.5 0/0 at crouch 0.9 and 1.0 |
| 8 | prec41_f075_js30_lg | prec31 | `--loop-gain-range 1.0,1.6` | repair 3: x1.5 0/0 with time above 180 ≤ 0.33 |

Tomorrow: rank by 0 falls on the robot and direction probes plus **x1.5** first, then clearance, then speed, symmetry and yaw.
If loop-gain DR repairs x1.5 in 2 of 3 cases, it joins every prec recipe, and the clearance and speed levers can be stacked
under it.

**Fallback:** back to the prec16 recipe (x1.5 held on 2 of 2 seeds), warm-starting from prec16. The prec24 recipe is saved as
`fallback.job.prec24-20261109`.

### Night of 2026-11-09 (evaluated 2026-11-10)

**Weight transfer, night 1.** Stride only; get-up stays parked. Tom has not commented on #137 since 11-04, so the
3 cm question is still open.

**Hardware 11-09 (interactive session, `hw_sessions/2026-11-09/`).** prec16_f075_js20 on the robot (`deploy/prec16-f075`,
`stride1_02s`). Its joints were much slower than omni14's: mean knee 115/121 deg/s (omni14 171/131). But **the right foot never
left the floor**. The R knee bent 45 deg and the hip 39 deg, while the hip roll moved only 4–8 deg. There was no lateral
weight shift, so the loaded bending leg yawed the body (−7.2 rad/s, ending 46 deg right) and the rate guard tripped
(3.02). **prec16 is no longer the deploy candidate.** The interactive session put the walk-shift reward (branch
`train/walk-shift`) at the head of the queue (prec42–45). It also set the new bar: both feet lift ≥ 2 cm, and the CoM sits
≥ ~0.6 of the way toward the stance foot while the other foot is up (`shift_when_up`, from the job-tmp `grade_recover.py`).

**The runner** ran 22:00–05:17 on main (`28536e6` → `f8516de`) and `train/walk-shift` (`4ae688f`). Every job logged
"origin tip, verified", and the collect log has no STALE REFEREE. It ran the left-over prec32 distil and the prec33 pair, the
four walk-shift pairs (prec42–45), the prec34–37 pairs and the prec38 teacher. The prec38 distil and the prec39–41 pairs
did not start before 05:00, so they stay queued for tonight. **No fixer sessions:** `fixer.log` has nothing after 11-09
02:22. There was no OOM, so there is still no evidence for or against `fix/warp-mempool-hold`, and the `--num-evals 12`
stopgap stays unexplained (nothing warm-starts from prec28).

**Merged / branched:** `train/walk-shift` (4ae688f, opt-in `--w-walk-shift` / `--low-swing-clear`, tests green) and this
morning's `train/mimic-sway` (opt-in `--mimic-sway`, below) are merged to main together (PR linked on #137), so tomorrow's
referee and grade.py on main know both. The other open PRs (#254, #229, #206, #71) are firmware, console and CAD work.
`fix/warp-mempool-hold` stays an unmerged branch (no evidence).

**Students** (grade.py on main through `grade_recover.py`, measured sole, 8 seeds, SHAPE_HZ=8; falls/trips;
`/tmp/plan1110/gradeA.{md,json}`, summary `summ.py`). The control re-grade reproduces: prec16 x1.5 is 0/0, and prec26's row
matches 11-09's exactly (x1.5 6/6; directions +0.91 −0.95 +0.44 −0.52 +102 −101). Every student WALKS. Every student fails
x2 8/8, and every student is 0/0 on push 0.4, on all the robot probes and on walk 0.3 → stop.

| student | variable vs parent | x1.5 | stride1 refit 0.6 / 0.4 / 0.3 falls | directions fwd back sideL sideR turnL turnR (falls) | verdict |
|---|---|---|---|---|---|
| prec42_ws1 | walk-shift 1 + low-swing 10 @ 2 cm (prec16) | **2/2** | 0 / 0 / 0 | +0.81 **−0.27** +0.49 −0.48 +123 −99 | not held |
| prec43_ws2 | walk-shift 2 + low-swing 10 @ 2 cm (prec16) | 0/0 | 0 / 0 / 0 | +0.87 −0.82 +0.36 −0.46 +115 −121 | best shift of the line, far from the bar |
| prec44_sh35_ws1 | walk-shift 1 + low-swing 10 (prec26) | 0/0 | 0 / 0 / 0 | +0.90 −0.91 +0.40 −0.50 +124 −116 | shift not held |
| prec45_ws1_only | walk-shift 1 alone (prec16) | **1/1** | 0 / 0 / 0 | +0.92 −0.90 +0.48 −0.43 +105 −129 | not held |
| prec34_sh35_lg | loop-gain 1.0–1.6 (prec26) | **0/0** (was 6/6) | 0 / 0 / 0 | +0.73 −0.71 +0.33 −0.26 **+52** −94 | margin repaired, clearance and turning lost |
| prec35_lg | loop-gain 1.0–1.6 (prec16, control) | 0/0 | 0 / 0 / 0 | +0.70 −0.64 +0.38 **−0.20 +62 −77** | not held: x2 not better, directions slower |
| prec36_sh35_s1 | seed 15 (prec26 recipe) | 0/0 | 0 / 0 / 0 | +0.67 −1.01 **(2)** +0.38 −0.49 +110 −111 | prec26 not replicated |
| **prec37_sh35_s2t** | s2 0.0008 (prec26) | **0/0** | 0 / 0 / 0 | +0.91 −0.96 +0.42 −0.49 +119 −116 | best lift, margin kept |
| prec32_crouch_s2t | s2 0.0008 (prec24) | 0/0 | **3** / 0 / 0 | +0.83 −0.94 **(2)** +0.60 −0.46 +101 −104 | not held |
| prec33_mirror_s1 | seed 15 (prec20 recipe) | 0/0 | 0 / 0 / 0 | +0.97 −0.90 +0.46 −0.49 +135 −121 | held: symmetry replicates |

**Weight transfer** (the new bar). `stride1 0.3 robot` is the probe closest to the 11-09 hardware run, and `steps5 0.3 robot`
is five steps. Lift is the mean peak per foot (cm, worst seed in brackets). Shift is `shift_when_up` L-up / R-up: the CoM
fraction toward the stance foot, −1 = over the R foot, +1 = over the L foot, and the bar is |shift| ≥ 0.6 on both sides.

| student | stride1 robot lift L / R | stride1 robot shift | steps5 robot shift | knee mean L/R (stride1) | time > 180 | knee range L/R (steps5) |
|---|---|---|---|---|---|---|
| prec16 (control) | 3.1 / 2.1 (1.9) | −0.21 / +0.16 | −0.39 / +0.50 | 73 / 62 | 0.42 | 67 / 48 |
| prec42_ws1 | 2.9 / 1.6 (1.5) | −0.30 / +0.27 | −0.49 / +0.49 | 75 / 49 | 0.34 | |
| prec43_ws2 | 3.4 / 2.3 (2.1) | **−0.35** / +0.24 | −0.53 / **+0.71** | 72 / 59 | 0.36 | |
| prec44_sh35_ws1 | 3.7 / 1.8 (1.7) | −0.38 / +0.23 | −0.52 / +0.63 | 86 / 52 | 0.38 | |
| prec45_ws1_only | 2.8 / 2.0 (2.0) | −0.33 / +0.26 | −0.52 / +0.51 | 72 / 56 | 0.29 | |
| prec34_sh35_lg | 2.7 / 1.5 (1.4) | −0.30 / +0.13 | −0.41 / +0.21 | 62 / 44 | **0.21** | 45 / 41 |
| prec35_lg | 3.0 / 1.3 (1.2) | −0.33 / +0.12 | −0.39 / +0.35 | 70 / 60 | 0.33 | 62 / 42 |
| prec36_sh35_s1 | 3.8 / 2.4 (2.3) | −0.29 / +0.28 | −0.41 / +0.54 | 83 / 51 | 0.39 | |
| **prec37_sh35_s2t** | **4.4 / 3.0 (2.8)** | −0.30 / +0.29 | −0.44 / +0.60 | 58 / 76 | 0.30 | 60 / 51 |
| prec32_crouch_s2t | 3.0 / 2.1 (1.9) | −0.28 / +0.23 | −0.42 / +0.72 | 72 / 60 | 0.36 | |
| prec33_mirror_s1 | 2.9 / 1.8 (1.6) | −0.27 / +0.19 | −0.44 / +0.49 | 56 / 71 | 0.29 | **56 / 51** |

**Hypotheses:**
- **Walk-shift (prec42–45): not held.** The best result is prec43 (walk-shift 2): stride1 shift 0.35/0.24 against the bar's 0.6.
  The training metric shows why. The swing-weighted CoM-to-stance-sole distance (`walk_shift_err / walk_swing_w`) went only
  7.0 → 6.7 cm over 300M steps in all four runs. At d ≈ 6.7 cm a σ = 3 cm kernel pays exp(−5) ≈ 0.007, so it has no gradient.
  And **the imitation reference is against it.** `_mimic_ref` sets the hip and ankle rolls to the standing pose for any forward
  command (roll = default + B·xn, and B is the lateral command), and `w_mimic` 1.5 pays exp(−Σdq²/0.72). A 6 deg sway (hip and ankle
  rolls, both legs) costs ~6 % of that term, ≈ 0.09 a tick, about 20× the ≈ 0.005 a tick the walk-shift kernel pays. The reference is the problem, not the RL.
- **Loop-gain DR (prec34, prec35): margin yes, gait no.** It repaired prec26's x1.5 (6/6 → 0/0), but turning and side R
  slowed on both runs (prec35 turn +62/−77 against prec16's +114/−106), prec34's card clearance fell 1.6 → 0.9 cm, and x2
  did not improve. It is a margin tool that costs directions, so it stays off the recipes until the weight transfer is solved.
- **prec26 replicate (prec36): its clearance and yaw were the draw.** Card median 1.4 (prec26 1.6), steps5 yaw +41 (prec26
  +9), and 2/8 back falls. Its x1.5 0/0 says prec26's x1.5 loss was also the draw.
- **Stacking s2 0.0008 on prec26 (prec37): partly held.** The card median is 1.6 (target 2.0), but it has the best lift on the
  robot probe (4.4/3.0 cm, worst seed 2.8), x1.5 0/0, 0 falls, yaw −2 and the slowest knees. On every criterion before
  11-09 it is the best student, but its shift (0.30/0.29) fails the new bar.
- **prec33 (prec20 recipe, seed 15): held.** Knee range 56/51 (prec20 57/54) replicates the mirror symmetry. It has 0
  stride1 falls and fwd yaw −11, so prec20's falls and yaw were the draw.
- prec32 (crouch + s2t): 3/8 stride1 0.6 falls and 2/8 back falls. **Not held.** prec38's student trains tonight.

**Distil gap** (card seed-passes, teacher → student): prec32 24 → 26, prec33 30 → 36, prec34 19 → 27, prec35 19 → 22,
prec36 27 → 31, prec37 26 → 27, prec42 24 → 26, prec43 24 → 28, prec44 25 → 26, prec45 28 → 36. The median is +3.5;
distillation is not the limit.

**Ranking (deploy view):** nothing meets the weight-transfer bar, so **no robot candidate**. prec16 failed on the robot.
By the old criteria, prec37 is first (lift, margin, yaw, speed). prec43 has the most shift with its margin kept.

**Change of plan: the weight shift goes into the reference.** New opt-in `--mimic-sway M` and `--mimic-sway-lead RAD` (branch
`train/mimic-sway` = `train/walk-shift` + one commit, `tests/test_mimic_sway.py`). While a moving command is active, the
reference moves the torso M metres toward the stance foot. It does this with the hip rolls, the ankle rolls cancel them so the
soles stay level, and the sway leads the swing clock by 0.785 rad by default. The rad/m comes from MuJoCo kinematics
(`walker_env.mimic_sway_coefs`, −3.05 rad/m on the meas-sole plant, so 0.035 m is 6.0 deg and 0.05 m is 8.7 deg), and the CPU
and MJX references agree to < 1e-4. The size comes from the plant: the feet are ±6.05 cm apart, the CoM is 0.255 m high
(ω0 = 6.3 rad/s), and the gait is 0.75 Hz (4.7 rad/s). Putting the ZMP on the stance foot centre then needs ~3.9 cm of CoM
sway, so tonight tests 0.035 and 0.05.

**Tonight** (the prec38 distil first, then 6 sway pairs on `train/mimic-sway`, then the 3 left-over 11-09 pairs on main,
renamed `1110220011-16` so that they run last. 300M warm starts, ~44 min a pair, last start ~04:00):

| # | run | parent | variable | hypothesis |
|---|---|---|---|---|
| 1 | prec46_sw35 | prec16 | `--mimic-sway 0.035` | stride1 robot shift 0.21/0.16 → ≥ 0.5 both sides, R lift ≥ 2 cm, x1.5 and directions kept |
| 2 | prec47_sw50 | prec16 | `--mimic-sway 0.05` | a bigger sway reaches ≥ 0.6; risk: side/turn or x1.5 |
| 3 | prec48_s2t_sw35 | prec37 | `--mimic-sway 0.035` | prec37's lift (≥ 2.8 cm both feet) kept, with the shift |
| 4 | prec49_ws2_sw35 | prec43 | `--mimic-sway 0.035` | with the reference swaying, walk-shift's 3 cm kernel gets gradient: ≥ 0.6 |
| 5 | prec50_sw35_s1 | prec16 | seed 15 (prec46 recipe) | prec46 replicates |
| 6 | prec51_sw35_lead0 | prec16 | `--mimic-sway-lead 0` (prec46 recipe) | lead 0.785 beats 0: with no lead the CoM is between the feet at liftoff |
| 7–9 | prec39_sh45, prec40_crouch_lg, prec41_js30_lg | (11-09 plan) | swing height 0.045; loop-gain on prec29 / prec31 | as planned 11-09; they come after the weight transfer |

Tomorrow: grade every student with `grade_recover.py` and rank by the weight-transfer bar first. That means stride1 0.3
robot and steps5 0.3 robot: both feet ≥ 2 cm and |shift| ≥ 0.6 on both sides, with 0-fall directions and x1.5. Clearance,
speed and yaw come after that. If the sway works, the next step is a hardware candidate for Tom, plus the walk-shift kernel
at a wider σ (6 cm) to sharpen it.

**Fallback:** the prec46 recipe (prec16 + `--mimic-sway 0.035`, warm start prec16). The previous prec16 fallback is saved as
`fallback.job.prec16-20261110`.

(A slip this morning: for about a minute at ~08:20 I switched the shared `~/code/robot` checkout to a branch off
`train/walk-shift`, then switched it straight back to main. The grade's worker pool had already started on main. The prec16
and prec26 control rows reproduce 11-09 exactly.)

### Night of 2026-11-10 (evaluated 2026-11-11)

**Weight transfer, night 2; march, night 1.** Stride only; get-up stays parked. Planned under the 2026-11-10 project review's
rules (planner prompt on main). Note: the wrapper fed this morning's session a stale copy of the prompt
(`robot-mjx/night/planner_prompt.md`, 11-09, without the review rules). I followed main's version and copied it over the night
copy (backup `planner_prompt.md.bak-20261111`). That copy is untracked, so every prompt change on main has to be copied by hand.

**The runner.** Day run 11-10 12:06–14:11 (prec38 distil, prec49/46/48 teachers), then from 18:18 (`day_run.sh`, the 22:00 cron
found the lock) to 03:01: prec47–60, 15 teacher + distil pairs in all. Every job ran on main and logged "origin tip, verified".
There was one transient DNS failure at 21:14, and the retry passed. The collect log has no STALE REFEREE. **Fixers:** one, at
11-10 12:13. `train/mimic-sway` had been merged and deleted, so the fetch failed; the fixer restored the branch and repointed the
sway jobs to `BRANCH=main`. That fix is complete: the branch is in main, and tonight's jobs are on main. prec39–41 are held
(`queue/held/WHY-1110-prec39-41.txt`, the interactive session).

**Merged / branched:** nothing this morning. Open PRs (#254, #229, #206, #71) are firmware, console and CAD. The newest local branches
(`fix/281-benched-hold-result`, `deploy/sway-candidate`, `tools/sway-probe-refit`) belong to the interactive session and do not
touch training. Since the last plan, main gained `--roll-series-k` (PR #280), round 3 of the #259 gate (PR #278, grade.py's opt-in
`GRADE_PLANT_TERMS`) and the scripted-run tooling (#276). **This changes comparisons:** students with the flag train on a softer
roll plant than everything before them.

**Grades** (grade.py on main, measured sole, 8 seeds, SHAPE_HZ=8, 22 probes; `/tmp/plan1111/gradeA.{md,json}`; plant-terms
re-grade `/tmp/plan1111/gradeB.*` with `GRADE_PLANT_TERMS="torso_kg=0.4855,pack=0.083,zoff_La=0,ser_ankle=17.75,ser_hip=11.0"`;
summaries `summA.md` / `summB.md`). The control re-grade reproduces 11-10 (prec16 x1.5 0/0, prec37 lift 4.4/3.0 cm, directions
unchanged). Every student WALKS, is 0/0 on push 0.4 and walk 0.3 → stop, has 0 falls on all the robot probes, and fails x2 8/8.

| student | x1.5 | stride1 refit .6/.4/.3/.4μ.4 falls | directions fwd back sideL sideR turnL turnR | stride1 robot lift L/R (min) | stride1 robot shift | steps5 robot shift | march5 robot |
|---|---|---|---|---|---|---|---|
| prec16 (control) | 0/0 | 0/0/0/0 | +0.92 −0.86 +0.47 −0.49 +114 −106 | 3.1/2.1 (1.9) | −0.21/+0.16 | −0.39/+0.50 | stands (never trained) |
| prec46_sw35 | 0/0 | 0/0/0/0 | +0.92 −0.78 +0.41 −0.47 +120 −122 | 3.0/1.9 (1.8) | −0.27/+0.28 | −0.35/+0.57 | stands |
| prec47_sw50 | 0/0 | 0/0/0/0 | +0.91 −0.86 +0.34 −0.45 +97 −126 | 2.8/1.9 (1.7) | −0.24/+0.20 | −0.35/+0.54 | stands |
| prec48_s2t_sw35 | **8/8** | 0/0/0/0 | +0.87 −0.91 +0.42 −0.48 +138 −96 | **4.9/2.6 (2.5)** | −0.33/+0.34 | −0.44/+0.66 | stands |
| prec49_ws2_sw35 | 0/0 | 0/0/0/0 | +0.86 −0.84 **+0.01** −0.41 +139 −102 | 3.9/2.1 (2.0) | **−0.39/+0.37** | −0.57/+0.58 | stands |
| prec50_sw35_s1 | 0/0 | 0/0/0/0 | +0.84 −0.73 +0.36 −0.48 +95 −121 | 3.5/1.4 (1.3) | −0.26/+0.23 | −0.42/+0.51 | stands |
| prec51_sw35_lead0 | 0/0 | 0/0/0/0 | +0.86 −0.78 +0.49 −0.48 +118 −130 | 3.0/1.7 (1.6) | −0.29/+0.28 | −0.44/+0.37 | stands |
| prec52_march | 0/0 | 0/0/0/0 | +0.86 −0.93 +0.42 −0.42 +121 −118 | 2.9/2.3 (2.1) | −0.27/+0.32 | −0.47/+0.55 | **R only**: 6.3 cm every R step, L ≤ 0.75; shift R-up +0.62 |
| prec53_march_noref | 1/1 | 0/0/0/0 | +0.85 −0.84 +0.44 −0.46 +113 −91 | 3.2/1.6 (1.4) | −0.26/+0.23 | −0.40/+0.49 | no lift |
| prec54_march6 | 0/0 | 0/0/0/0 | +0.77 −0.79 +0.43 −0.43 +92 −112 | 3.7/1.9 (1.8) | −0.23/+0.21 | −0.38/+0.51 | no lift |
| prec55_march_s1 | 6/6 | 0/0/0/0 | +0.84 −0.83 +0.46 −0.45 +131 **−66** | 3.4/1.9 (1.8) | −0.32/+0.16 | −0.44/+0.66 | **L only**: 8.6 cm, shift −0.64 |
| prec56_march_s2 | 1/3 | 0/0/0/0 | +0.91 −0.85 +0.41 −0.37 +98 −109 | 3.3/1.6 (1.5) | −0.27/+0.17 | −0.49/+0.36 | **L only**: 5.2 cm, shift −0.70 |
| prec57_march_rs | 8/8 | 0/0/0/0 | +0.84 −0.80 +0.38 −0.40 +114 −110 | 2.7/2.2 (2.0) | −0.26/+0.21 | −0.45/+0.58 | no lift |
| prec58_sw35_rs | 0/0 | **4**/0/0/0 | +0.86 −0.80 +0.39 −0.44 +132 −115 | 2.7/2.1 (1.9) | −0.26/+0.14 | −0.47/+0.37 | stands |
| prec59_march_rs_s1 | 0/0 | **5**/0/0/0 | +0.64 −0.78 **+0.02** −0.36 +118 −107 | 3.6/2.2 (2.1) | −0.27/+0.20 | −0.40/+0.69 | **L only**: 6.3 cm, shift −0.76 |
| prec60_march_rs_s2 | 8/8 | **7**/0/0/0 | +0.82 −0.72 **+0.02** −0.47 +112 −73 | 3.3/1.9 (1.8) | −0.29/+0.28 | −0.42/+0.58 | **R only**: 5.3 cm, shift +0.53 |

`march5 robot` and `march5 refit` agree on every student. The stride1 robot torso tilt maximum (whole episode, not at +0.5 s) is
9.7–15.9 deg (the robot: 11.3 at +0.5 s, 14.4 at +0.6 s). On the plant-terms plant every shift grows (prec16 stride1 −0.60/+0.48,
steps5 0.7–1.3 for all students) and R lifts drop by ~0.5 cm. The one-sided marches stay one-sided. Under #259 these shifts are a
ranking aid, not evidence.

**Hypotheses:**
- **Sway in the walking reference (prec46–51, 58): not held, on 3 seeds, 2 sizes and 2 leads.** stride1 robot shift is 0.20–0.39
  against prec16's 0.16–0.21, and the bar is 0.6. A bigger sway (prec47) or no lead (prec51) changes nothing. Stacked on prec37
  (prec48) it keeps the lift and loses x1.5; stacked on walk-shift 2 (prec49) it gives the most shift and loses side L.
  The line stops here. Walking shift has to come from something other than a bigger reference.
- **The march (prec52–57, 59, 60): the reference finds a march, but only on one leg.** 5 of the 6 reference-march seeds learned to
  lift a foot high (5–9 cm, well over 3 cm) on every one of that foot's steps, with the CoM over the stance foot (|shift|
  0.53–0.76). The other foot stays down (≤ 0.8 cm). Which side is set by the seed: R for prec52/60, L for prec55/56/59. No seed lifts
  both. The training curves show a step change at 200–250M steps (`lift_ok` ~1 → 12–14) and then a plateau. **Why:** every lift
  term (`w_lift`, `w_knee_high`, `w_com_stance`) is gated by the commanded foot's clearance, so the side that has never lifted gets no
  gradient: the walk-shift lesson again. Without the reference (prec53) or with c4 alone (prec54) no seed found the march at all. The
  hypotheses: A **half held** (one leg), B **held** (the reference is what finds the march), C **not held**.
- **The roll-series flag (52/55/56 against 57/59/60, three seeds each), graded on both plants:** the march was found 3/3 without it
  and 2/3 with it. x1.5 was clean on 1/3 each way. With the flag, 2 of 3 seeds **lost side L** (dy +0.02) and fell on stride1 0.6
  refit (5/8, 7/8); without it, 0 falls and side L 0.41–0.46. On these grade plants the flag shows a cost and no visible gain. It
  stays in every recipe (it is part of the plant: review rule, #259), but Tom should know (issue comment).
- **Distil gap** (card seed-passes teacher → student): 46 23→39, 47 21→23, 48 28→32, 49 36→42, 50 22→28, 51 30→34, 52 22→23,
  53 23→27, 54 27→30, 55 20→29, 56 23→28, 57 26→23, 58 32→32, 59 21→23, 60 20→22. The median is +4; distillation is not the limit.

**Ranking:** no student meets the march bar (both feet ≥ 3 cm on every step, |shift| ≥ 0.6 both sides). Nothing is a hardware
candidate: the #259 gate has not passed, and every march is one-sided. For the walk, prec37 is still first on the old criteria.

**Stop and escalate (rule 4).** The weight-transfer family has no hardware-confirmed gain. It ran walk-shift (11-09) and
sway / march (11-10), and tonight is its **third night**. Tomorrow's planner adds no new variables to it. It writes up the
replicates and asks Tom, unless a robot number arrives first. The walking-sway sub-line is stopped now (above).

**Tonight: three arms × three seeds, all with `--roll-series-k hip=10:25,ankle=16:40`, 300M, BRANCH=main, each with its distil.**
The order is A, B, C, nine pairs, ~44 min a pair, last start ~04:00.

| arm | runs (seeds 14/15/16) | parent | variable | hypothesis |
|---|---|---|---|---|
| A | prec61_mrs_mir, _s1, _s2 | prec59_march_rs_s1 (marches on L only) | `--w-mirror-loss 1.0` | the mirror of an L lift is an R lift: march5 robot lifts both feet ≥ 3 cm on every step in ≥ 2 of 3 seeds, 0 falls; walking no worse than prec59 |
| B | prec64_march_rs_mir, _s1, _s2 | prec16_f075_js20 (prec57 recipe) | `--w-mirror-loss 1.0` | the march is found on both feet in 3 of 3 seeds (control: prec57/59/60, 0 of 3 two-sided) |
| C | prec67_mrs_cont, _s1, _s2 | prec59_march_rs_s1 | none: +300M on prec59's recipe | control for A: more training alone does not bring the second foot up |

The mirror loss is the tool that held symmetry on two seeds (prec20, prec33). I checked its maps on this recipe's env on the CPU:
obs 165, act 12, the permutation is an involution, and c4 (lift) and the gait phase flip as they should. Preflight passed 18/18.
**Fallback:** arm A's recipe (`fallback.job`; the prec46 sway fallback is saved as `fallback.job.prec46-20261111`).

Tomorrow: grade on `march5 robot` first (`march_lifts_pass`, per-foot minimum step, shift both sides), then the walking probes, on
both plants, and write the spread over the three seeds.

### Night of 2026-11-11 (evaluated 2026-11-12)

**March on the play plant: night 4 of the weight-transfer line.** Stride only; get-up stays parked. The 11-10 plan (spring-plant
mirror arms prec61/64/67) never ran: the 11-11 hardware session refitted the roll chain to per-side play beyond the encoders
(gate README Round 5, PR #290) and replaced them with four play-plant arms (prec68–71, `queue/held/WHY-1111-spring-march-replaced.txt`).

**The runner.** `day_run.sh` from 19:12 (the robot was off for the night; the 22:00 cron found the lock) to 03:39: 10 teachers +
10 distils, every job on main with origin verified (SYNC=ok), no STALE REFEREE. **Fixers: two**, both the same crash: prec71_mir_pp
(seed 14) and prec71_mir_pp_s1 (seed 15) died with a Warp out-of-memory (`convex_narrowphase`, 99 MB) in the 16th eval at
229M steps, the signature of prec28 (11-09, 4 attempts). Each fixer reran the job with `--num-evals 12`, which finished. So the
crash is not seed 14: all three hits are `--w-mirror-loss` runs that reach eval 16. **Finished properly as far as the day allows:**
preflight now refuses a mirror-loss job with `--num-evals` ≥ 16 (branch `night/planner-1112`, merged; installed in
`robot-mjx/night/`). The root cause needs a GPU repro (eval 16 of a mirror-loss run, Warp contact buffers), which the planner
may not run by day: it is open.

**Merged / branched:** this morning's branch `night/planner-1112` (grade.py's level-body metric, the preflight check, this entry).
Open PRs #293 / #292 (stepper rounds, the 11-11 record), #282 (sway probe rehearsal, #260), #229, #206, #71 do not touch training.
Since the last plan main gained `--roll-play-deg` per side (#286, #290), the stepper (#289) and the pick-up autohome (#287).
**This changes comparisons:** prec68–71 train on the play plant; everything before them on lash or spring.

**New in grade.py (march5):** `march_roll_{l,r}_deg` / `_max`, the torso roll while only that foot is > 1 cm up, signed toward the
lifted foot (+ = sagging toward the swing foot, − = leaning over the stance foot). The review asks for lifts *with a level body*.

**Grades** (grade.py from the planner worktree = main + the roll metric, measured sole, 8 seeds, SHAPE_HZ=8, 22 probes;
`/tmp/plan1112/gradeA.*`; play plant `gradeB.*` with `GRADE_PLANT_TERMS=play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0`;
tables `python3 /tmp/plan1112/summ.py <json>`). Controls prec16, prec59 (the parent), prec52 reproduce 11-11 on the grade plant.
Every student WALKS, has 0/0 on push 0.4 and walk 0.3 → stop and 0 falls on every robot probe, and falls x2 8/8.

| student | x1.5 grade / play | stride1 0.6 refit falls | fwd / back / side L / side R / turn L / R (grade plant) | side L / R (play) | march5 robot (both plants): lifted foot, min lift cm, shift, roll toward lifted (mean / max deg) | march5 trips |
|---|---|---|---|---|---|---|
| prec16 (control) | 0/0 / **8/8** | 0 | +0.92 −0.86 +0.47 −0.49 +114 −106 | +0.40 / −0.31 | stands | 0 |
| prec59_march_rs_s1 (parent) | 0/0 / 0/0 | 5 | +0.64 −0.78 **+0.02** −0.36 +118 −107 | +0.01 / −0.29 | L, 6.3, −0.76, −7.4 / 12.4 | 8 |
| prec52_march (control) | 0/0 / **8/8** | 0 | +0.86 −0.93 +0.42 −0.42 +121 −118 | +0.30 / −0.28 | R, 6.2, +0.62, −6.5 / 9.9 | 0 |
| P1 prec68_march_pp | 0/0 / 0/0 | 0 | +0.74 −0.75(1) +0.02 −0.04 +104 −102 | +0.01 / −0.04 | L, 5.4, −0.71, −5.8 / 8.2 | 8 |
| P1 prec68_march_pp_s1 | 5/5 / 5/5 | 8 | +0.66 −0.68 +0.04 −0.10 +98 −126 | +0.04 / −0.10 | L, 4.9, −0.64, −4.8 / 7.1 | 8 |
| P2 prec69_slow_pp | 2/2 / 4/4 | 8 | +0.65 −0.60(1) +0.01 −0.04 +106 −90 | +0.01 / −0.04 | L, 4.9, −0.69, −4.7 / 7.6 | 8 |
| P2 prec69_slow_pp_s1 | 0/0 / 0/0 | 0 | +0.46 −0.58 +0.01 −0.05 +82 −86 | +0.01 / −0.05 | L, 4.6, −0.67, −5.6 / 7.1 | 8 |
| P2 prec69_slow_pp_s2 | 0/0 / 0/0 | 0 | +0.59 −0.58 −0.00 −0.11 +91 −81 | −0.00 / −0.11 | L, 4.8, −0.70, −4.7 / 7.4 | 8 |
| P3 prec70_slowlift_pp | 0/0 / 0/0 | 1 | +0.59 −0.59 +0.02 −0.06 +86 −114 | +0.02 / −0.07 | L, 6.4, −0.69, −4.9 / 9.0 | 8 |
| P3 prec70_slowlift_pp_s1 | 0/0 / 0/0 | 8 | +0.61 −0.50 −0.00 −0.06 +112 −101 | −0.01 / −0.06 | L, 6.2, −0.76, −5.0 / 7.3 | 8 |
| P3 prec70_slowlift_pp_s2 | 0/0 / 0/0 | 0 | +0.53 −0.56 −0.01 −0.06 +89 −101 | −0.02 / −0.06 | L, 5.8, −0.64, −5.0 / 7.9 | 8 |
| P4 prec71_mir_pp | 0/0 / 0/0 | 0 | +0.86 −0.83 +0.02 −0.03 +104 −134 | +0.02 / −0.03 | **R**, 6.4, +0.61, −6.2 / 7.7 | 0 |
| P4 prec71_mir_pp_s1 | 0/0 / 0/0 | 6 | +0.73 −0.81 +0.01 −0.08 +91 −120 | +0.01 / −0.08 | **R**, 5.0, +0.56, −4.5 / 5.8 | 0 |

On stride1 0.3 robot the play students lift 2.1–3.9 cm (L) / 1.3–2.4 (R), shift −0.24 to −0.43 / +0.14 to +0.34, about prec16's
(−0.19/+0.18 on the play plant); steps5 robot reaches −0.66/+0.60 at best (prec70_s1). The two plants agree to ~0.1 on every
march number; the play plant's large effect is on the OLD policies' x1.5 margin (prec16, prec52: 0/0 → 8/8 falls).

**Hypotheses:**
- **P1, the play plant under the march: not held (2/2 seeds).** The march survives (L only, as the warm start), but no seed lifts R,
  and the body is not level: in single support the torso leans 4.8–5.9 deg over the stance foot (max 7–9). The robot, with the
  stepper's stance-hip trim, comes level. **Cost:** both sidesteps are gone (|dy| ≤ 0.10, prec16 0.47/0.49), on both plants.
- **P2, the slow clock (0.5–0.55 Hz, sway 5 cm): not held (3/3).** L only, lifts no higher (4.6–5.0), the same lean; forward
  speed drops (0.46–0.65 vs 0.74).
- **P3, more commanded lift: not held (3/3).** The L lift grows (5.8–6.6 cm); R still never leaves the floor (≤ 0.1 cm). More
  target on the side that lifts does nothing for the side that does not: the clearance-gated rewards again (11-11 finding).
- **P4, the mirror loss: not held, and a new fact (2/2).** Both seeds **switched** the marching side from the parent's L to R
  (6.4 / 5.0 cm), L down. The loss makes the policy symmetric in the sense that L and R are interchangeable, not that both happen.
  It is also the only arm with 0 flail-guard trips on march5 (P1–P3 trip 8/8 seeds, no falls).
- **The sidestep loss is the night's main regression**, 10 of 10 students on both plants. The parent prec59 had already lost side L;
  its children lose side R too. Whether the play plant or the march warm start takes it is untested: tonight's arm W answers it.
- **Distil gap** (card seed-passes teacher → student): 68 29→31, 68_s1 23→21, 69 18→22, 69_s1 20→21, 69_s2 18→21, 70 20→19,
  70_s1 21→21, 70_s2 19→18, 71 26→35, 71_s1 35→26. Median +1: not the limit.

**Ranking:** no march candidate (no seed lifts both feet; none is level within 3 deg). No walk candidate either: every play student
lost the sidesteps, and prec16 and prec52 fall x1.5 8/8 on the play plant (prec37 not graded there). The #259 gate has not passed. **No robot candidate.**

**Stop and escalate (review rule 4).** The weight-transfer / march line has now run four nights (walk-shift 11-09, sway + march 11-10,
the play-plant march 11-11) with no hardware-confirmed gain. Across 18 march seeds on three plants it has shown: the reference finds
a march (no reference, no march); every march is one-legged; the seed or the warm start picks the side; the mirror loss swaps the side;
more lift, a slower clock and a sway do not bring up the second foot. It has not shown: a two-sided march, a level body in single
support, or any robot run that moved as the sim said. The structural cause (every lift reward is paid only once the commanded foot is
already up) suggests a reward change, but that is a new variable, and rule 4 says ask first. **Asked Tom on #137** (rule 5).
The hardware side meanwhile walks with the host-side stepper (11-11: 9-10 step walks, turning); "hardware leads, training follows".

**Tonight (2026-11-12): two replicates and one plant arm, 5 teacher + distil pairs, BRANCH=main, ~3.7 h.** No new march variable.

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| W | prec72_walk_pp, _s1, _s2 (seeds 14/15/16) | prec16_f075_js20 | the roll chain only: `--roll-play-deg` per side for `--roll-lash-deg 0.5,2.0`, no march | six directions kept (sidesteps ≥ 0.3) and x1.5 0/0 back on the play grade plant (prec16 8/8 there): the march, not the plant, took the sidesteps |
| P1 | prec68_march_pp_s2 (seed 16) | prec59_march_rs_s1 | replicate | L only again |
| P4 | prec71_mir_pp_s2 (seed 16, `--num-evals 12`) | prec59_march_rs_s1 | replicate | the mirror loss flips the side again (R only) |

Arm W is not a variable of the march line: it is the plant update the deploy-first rules ask for before more reward tuning, on
the walk line's reference policy. Preflight passed 10/10. **Fallback:** arm W's recipe (`fallback.job`; the spring mirror-march
fallback is saved as `fallback.job.prec61-20261112`).

Tomorrow: arm W on the six directions and x1.5, both plants, against prec16; P1 / P4 third seeds into the spread above; and act on
Tom's answer on #137 (remove his assignment when you do).

### Night of 2026-11-12 (evaluated 2026-11-13)

**The play-plant walk, the inset sole, and the last two march replicates. Night 5 of the weight-transfer / march line.**
Stride only; get-up stays parked. Tom answered 11-12 08:10 (option 1, the ungated lift term) and ruled that sim-only
choices are the planner's (review rule 0, prompt on main); nothing in this entry needs him.

**The runner.** `night_run.sh` from 20:28 (started early; the 22:00 cron found the lock) to 02:17: 8 teachers + 8 distils,
all exit 0, every job on main with origin verified (one DNS failure at 22:38, the retry passed). The B2 session appended
the inset-sole arm (jobs 011–016, prec72_walk_ppsi) after merging #308 at 21:52. No STALE REFEREE. **Fixers: none.**

**Merged / branched:** this morning's `train/march-both` (the two-foot march term below, PR linked on #137, merged after
the pre-push gates). Open PRs #293 / #292 (stepper), #229, #206, #71 do not touch training. Since the last plan main gained
the inset sole (`--sole-in-mm`, #308), the stance trim on the policy's gait clock (`--stance-trim`, #300), the dwell /
track host work (#301–#306) and the online gyro bias. **This changes comparisons:** the ppsi students train on a sole
whose inner support edge is the robot's (SIL fit L 8, R −12 mm).

**How a run is graded now.** grade.py "as is" builds the env from the run's config.json (`eval_precision.make_env`
keeps every env parameter), so it already grades each run on its own trained plant: play for the _pp runs, play +
inset sole for the _ppsi runs. The three gradings this morning (`/tmp/plan1113/grade{A,B,C}.*`, 8 seeds, SHAPE_HZ=8;
`python3 /tmp/plan1113/summ.py <json>`): A as is (22 probes), B `GRADE_PLANT_TERMS=play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0`,
C the same + `sole_in_L=8,sole_in_R=-12` (14 probes). Control prec16 reproduces 11-12 on A and B. Every student WALKS,
is 0/0 on push 0.4 and walk 0.3 → stop and has 0 falls on all robot probes (one 1-fall on ppsi_s1).

| student (plant) | x1.5 A / C | stride1 0.6 refit falls | fwd / back / side L / side R / turn L / R (A) | side L / R (C) | stride1 0.3 robot lift L/R (min), C | steps5 robot shift, C | march5 robot (A): foot, min lift, shift, roll mean / max |
|---|---|---|---|---|---|---|---|
| prec16 (control) | 0/0 / **8/8** | 0 | +0.92 −0.86 +0.47 −0.49 +114 −106 | +0.27 / −0.28 | 2.6 / 2.2 (2.0) | −0.12 / +0.28 | stands |
| W prec72_walk_pp | 2/8 / 4/8 | 0 | +0.76 −0.89 +0.31 −0.06 +97 −88 | +0.37 / −0.05 | 2.6 / 1.7 (1.6) | −0.26 / +0.26 | stands |
| W prec72_walk_pp_s1 | 2/2 / 2/2 | 0 | +0.69 −0.87(5) +0.13 −0.12 +57 −115 | +0.14 / −0.06 | 2.4 / 1.0 (0.9) | −0.16 / +0.12 | stands |
| W prec72_walk_pp_s2 | 2/2 / 2/3 | 0 | +0.80 −0.73 +0.31 −0.26 +94 −94 | +0.32 / −0.13 | 3.2 / 1.3 (1.2) | −0.26 / +0.34 | stands |
| SI prec72_walk_ppsi | 4/4 / 5/5 | 0 | +0.77 −0.76 +0.03 −0.08 +86 −62 | +0.02 / −0.06 | 3.3 / 1.6 (1.5) | −0.49 / +0.51 | stands |
| SI prec72_walk_ppsi_s1 | 1/1 / 1/1 | 0 | +0.76 **−0.09** +0.02 −0.01 +102 −76 | +0.02 / −0.01 | 3.0 / 2.1 (2.0) | −0.43 / +0.41 | stands |
| SI prec72_walk_ppsi_s2 | 1/1 / 2/3 | 0 | +0.74 −0.93(6) +0.03 −0.04 +73 −39 | +0.02 / −0.04 | 2.9 / 1.3 (1.3) | −0.52 / +0.37 | stands |
| P1 prec68_march_pp_s2 | 8/8 / 8/8 | **8** | +0.75 −0.58 +0.09 −0.07 +88 −94 | +0.09 / −0.08 | 3.0 / 1.5 (1.3) | −0.38 / +0.24 | **L only**, 5.8, −0.78, −8.2 / 10.8 (trips 8/8) |
| P4 prec71_mir_pp_s2 | 0/0 / 0/0 | 1 | +0.88 −0.70 +0.02 −0.04 +121 −113 | +0.02 / −0.04 | 3.2 / 2.2 (2.1) | −0.57 / +0.29 | **R only**, 5.4, +0.61, −2.9 / 4.2 (trips 5/8) |

(x1.5 as falls/trips of 8; "(n)" after a direction = falls of 8. On plant C the march students keep their sides:
P1 s2 L 5.4 cm, P4 s2 R 5.5 cm, prec73 R 5.4 cm.)

**Hypotheses:**
- **W, the play plant alone (prec72_walk_pp): not held (3/3).** x1.5 is better than prec16's on the play plant (2 falls
  of 8 per seed against 8) but not 0/0. Side L comes back in 2 of 3 seeds (+0.31, +0.31; the march students had +0.01 to
  +0.09), **side R is lost in 3 of 3** (−0.06 to −0.26; prec16 −0.49). So both are true: the march warm start took side L,
  and the play plant takes side R. The R foot still lifts less than 3 cm on every stride1 robot (1.0–1.7 cm).
- **SI, the inset sole (prec72_walk_ppsi): not held as stated, and one thing held (3/3).** On the inset-sole plant its
  x1.5 margin is the same as the _pp twin's (5/5, 1/1, 2/3 against 4/8, 2/2, 2/3). It **shifts much more while walking**
  (steps5 robot on C: |shift| 0.37–0.52 per foot against 0.12–0.34), which is what the robot needs (≥ 1.25 x 62 mm in
  single support). It costs **both sidesteps in 3 of 3 seeds** (|dy| ≤ 0.08) and backward in 2 of 3 (s1 −0.09; s2 falls
  6/8). On the inset plant prec16 itself shrinks to side L/R 0.27/0.28 and fwd 0.47: a narrow sole is a harder walk
  everywhere, and sidestepping on it is the open problem of the walk line.
- **P1 / P4 third seeds: held.** P1 is L only on 3 of 3 seeds (its warm start's side), P4 flips to R only on 3 of 3.
  P4 s2's single-support roll (−2.9 mean, 4.2 max) is the first inside the 3 deg bar, on one foot only.
- **Distil gap** (card seed-passes teacher → student): pp 25→26, 16→18, 16→18; ppsi 21→24, 22→20, 19→16; P1 s2 20→19;
  P4 s2 28→27. Median 0: not the limit.

**Ranking:** no march candidate (no two-sided march anywhere: all 20 seeds that found a march are one-sided). No walk candidate: no
student keeps six directions on the inset plant, and no student lifts the R foot 3 cm on stride1 robot. #259 has not
passed. **No robot candidate.** The robot meanwhile walks every direction with the scripted dwell gait + trim + 2 deg of
stance-ankle feed-forward at 4–5 s per step (#297, 11-12 evening): the hardware baseline a policy has to beat.

**Stop and decide (rule 4): the march line gets ONE more night, on a stated cause, then parks if it fails.** The line
has run five nights (walk-shift 11-09, sway + march 11-10, the play-plant march 11-11, the ungated term 11-12 day and the
replicates 11-12) with no hardware-confirmed gain. Across 20 marching seeds (and 6 that never found the march) it has shown that the reference finds a march, that
every march is one-legged, that the warm start / seed / mirror loss only pick the side, and (prec73) that ungating the
lift rewards does not change it. The cause it points at is structural: every march reward pays each foot separately and
the two add, so a one-legged march earns about half of everything and nothing pays specifically for the second foot (the
hardware side's suggestion on #137, 11-12). That is testable in one night with one variable, so I chose to test it
(rule 0) rather than park now: **`--w-march-both`** (new, `train/march-both`, merged this morning): per foot, the best
0.5 (u + h) (the --w-march-unload score) over its last completed commanded swing; r = w · min(L, R). A one-legged march
earns only the planted foot's unloading; the gradient of the min goes to that foot. Parity R20 PASS,
tests/test_march_both.py. **If arm M is one-sided again on ≥ 2 of 3 seeds, tomorrow's planner parks the march RL line**
(held jobs, a WHY note) and puts the nights on the walk on the robot's sole until the hardware side asks for a march
policy again.

**Tonight (2026-11-13): three arms × three seeds, 9 teacher + distil pairs, BRANCH=main, 300M each (~44 min a pair,
~6.6 h).** Seeds interleaved (M, T, MS per seed) so a short night still leaves two seeds of every arm.

| arm | runs (seeds 14/15/16) | parent | variable | hypothesis |
|---|---|---|---|---|
| M | prec74_march_both, _s1, _s2 | prec73_march_ul (its exact recipe: from prec16, play plant, `--w-march-unload 1.0`) | `--w-march-both 2.0` | both feet lift ≥ 3 cm on every march5 robot step in ≥ 2 of 3 seeds (prec73: 0 of 3), 0 falls, walking no worse than prec73 |
| T | prec76_walk_ppsi_trim, _s1, _s2 | prec72_walk_ppsi (play + inset sole, from prec16) | `--stance-trim` (the firmware trim in the loop, `trim policy on`, #300; T drawn 2:9 / 1:6 deg) | stride1 0.3 robot R lift ≥ 3 cm (ppsi 1.3–1.6) and a lower torso tilt in ≥ 2 of 3 seeds, no new falls on the inset plant |
| MS | prec75_mboth_si, _s1, _s2 | arm M (same seed) | `--sole-in-mm L=8,R=-12` | if M holds, the march survives the robot's single-support window with shift ≥ 0.6 on both feet and the torso within 3 deg |

Why T: the robot runs the stance trim with every policy from now on (`trim policy on`, built for exactly that), so a
policy that never saw it is not trained on the deploy chain; and on the robot the trim is what levels the body and lets
the foot clear. Grading note: grade.py inherits `stance_trim` from config.json, but applies it after its own servo model
(walker_env.step), not before the servo as the firmware does: close, not exact. Sidesteps on the inset sole (SI's cost)
are the next walk variable once T is graded. **Fallback:** arm M's recipe (`fallback.job`; the previous one is saved as
`fallback.job.prec72-20261113`).

Tomorrow: march5 robot both feet first (per-foot minimum step, shift both sides, roll), on all three plants, spread over
the three seeds; apply the park rule above; T against ppsi on C (R lift, tilt, sidesteps, x1.5).

### Night of 2026-11-13 (evaluated 2026-11-14)

**The two-foot march term, the march on the inset sole, and the stance trim in the loop. Night 6 of the weight-transfer /
march line, and its last: the march RL line parks.** Stride only; get-up stays parked. Nothing in this entry needs Tom.

**The runner.** `night_run.sh` 22:00 – 04:25: 9 teachers + 9 distils, all exit 0, every job on main c651437 with origin
verified. Pre-flight 18/18. **Fixers:** one, at collection (04:25, `collect-sync`): `~/code/robot/.git/config` had
`core.bare=true` (config mtime 11-13 10:16, around the fw/lift-gate worktree creation; writer unknown), so every git command
there failed. The fixer set it back to false; no reset or stash was needed and the dirty CAD paths were left alone. That is the
whole fix (a config value), but the writer is unknown: if it recurs, look at what creates worktrees from `~/code/robot`.

**Merged / branched:** nothing this morning. Since the last plan main gained the lift gate in the track player (#312), the
planner restart (#311) and track_host step length / sequences (#310): firmware and host, none touches the plant, env or
grade, so last night's comparisons stand. Open PRs #293, #229, #206, #71 do not touch training.

**Grading** (`/tmp/plan1114/grade{A,B,C}.*`, grade.py on main, 8 seeds, SHAPE_HZ=8; `summ.py` there): A as is (each run on its
own trained plant, 22 probes), B the play plant, C play + inset sole (14 probes). Controls prec16, prec73_march_ul, prec72_walk_ppsi
reproduce 11-13. All students WALK except prec75_mboth_si (s14), all are 0/0 on push 0.4, 0 falls on every robot probe.

| student | x1.5 A / C | fwd / back / side L / side R / turn L / R (C) | stride1 0.3 robot lift L / R (min), C | tilt max (C) | march5 robot (A): foot, min step L / R cm, roll mean / max |
|---|---|---|---|---|---|
| prec16 (control) | 0/0 / 8/8 | +0.47 −0.60 +0.27 −0.28 +77 −31 | 2.6 / 2.2 (2.0) | 10.0 | stands |
| prec73_march_ul (control) | 0/0 / 0/0 | +0.67 −0.45(8) +0.01 −0.21 +94 −86 | 2.3 / 2.0 (1.9) | 11.0 | R only, 0.0 / 5.3, −3.3 / 6.8 |
| prec72_walk_ppsi (control) | 4/4 / 5/5 | +0.76 −0.73 +0.02 −0.06 +73 −56 | 3.3 / 1.6 (1.5) | 10.1 | stands |
| M prec74_march_both | 5/5 / 5/5 | +0.54 −0.72 +0.02 −0.04 +83 −78 | 2.6 / 1.6 (1.6) | 10.4 | **R only**, 0.1 / 5.7, −4.6 / 7.7 |
| M prec74_march_both_s1 | 0/0 / 0/0 | +0.65 −0.47(6) +0.00 −0.19 +97 −87 | 2.8 / 1.5 (1.4) | 10.9 | **never marches** (trips 8/8) |
| M prec74_march_both_s2 | 0/0 / 1/1 | +0.65 −0.82(1) +0.14 −0.22 +87 −104 | 2.2 / 1.6 (1.5) | 8.9 | **L only**, 6.3 / 0.1, −5.4 / 8.6 |
| MS prec75_mboth_si | 0/0 / 0/0 | +0.42 **+0.00** +0.05 −0.06 +100 −79 | 3.8 / 1.8 (1.8) | 10.1 | never marches (trips 8/8); does NOT walk |
| MS prec75_mboth_si_s1 | 0/0 / 0/0 | +0.78 −0.77 +0.01 −0.01 +70 −52 | 3.2 / 1.3 (1.3) | 12.2 | never marches (trips 8/8) |
| MS prec75_mboth_si_s2 | 0/0 / 0/0 | +0.75 −0.71 +0.01 −0.04 +93 −62 | 3.0 / 1.8 (1.6) | 11.2 | **R only**, 0.1 / 5.9, −6.2 / 11.5 |
| T prec76_walk_ppsi_trim | 1/1 / 1/1 | +0.69 **−0.01** +0.03 −0.05 +74 −44 | 3.8 / 1.9 (1.4) | 12.2 | stands |
| T prec76_walk_ppsi_trim_s1 | 0/0 / 0/0 | +0.76 **−0.03** +0.02 −0.09 +88 −74 | 3.5 / 2.2 (1.8) | 13.0 | stands |
| T prec76_walk_ppsi_trim_s2 | 8/8 / 8/8 | +0.60 **−0.01** +0.02 −0.03 +97 −31 | 3.0 / 2.5 (1.9) | 13.3 | stands |

(x1.5 as falls/trips of 8; "(n)" after a direction = falls of 8. On plant C prec74 s14 shows 1.1 cm on L, still one-sided.)

**Hypotheses:**
- **M, the two-foot AND term: not held (0 of 3).** s14 marches on R only, s2 on L only, s1 never marches. The min over the
  feet did not remove the one-legged plateau; it only made one seed give up the march. Walking unchanged (sides lost as in prec73).
- **MS, M on the inset sole: not held**, as the hypothesis said it would if M failed: two seeds never march, one is R only
  with roll up to 11.5 deg.
- **T, the stance trim in the loop: not held.** The R foot lifts a little more on stride1 0.3 robot (mean 1.9–2.5 cm against
  ppsi's 1.6, on C; still below 3 cm on every seed), but the torso tilts MORE (12.2–13.3 deg max against 10.1) and **backward
  walking is gone on 3 of 3 seeds** (dx −0.01 to −0.03 for −0.25 asked; ppsi −0.73). Grading caveat (11-13): grade.py applies
  the trim after its servo model, not before the servo as the firmware does, so the numbers are close, not exact. The
  firmware's `trim policy on` is not something tonight's policies should be graded or flown with.
- **Distil gap** (card seed-passes teacher → student): M 20→21, 17→22, 26→29; T 16→18, 21→14, 17→19; MS 23→15, 21→21, 23→18.
  Median +1 on M / T; MS −5 (its students march less than its teachers). Not the limit.

**Ranking:** no march candidate, no walk candidate (no student lifts the R foot 3 cm on stride1 robot; every inset-sole
student has lost both sidesteps). #259 has not passed. **No robot candidate.** The robot meanwhile walks 40–50 mm steps at
4 s/step in every direction on the scripted dwell gait + the lift gate (#297, 11-13): 65 gated lift-offs, no falls.

**Stop and decide (rule 4): the march RL line PARKS (my choice, rule 0, pre-committed on 11-13).** Six nights (11-09 to
11-13), no hardware-confirmed gain. What it showed: the reference finds a march; every one of 23 marching seeds is (9 more never marched)
one-legged; additive (prec57–70), ungated (prec73) and AND-shaped (prec74) lift rewards, the mirror loss (prec71), the warm
start and the seed only pick the side; the inset sole makes it worse. What it did not show: why the second foot never
unloads in this plant (a candidate cause, untested: the per-side play is asymmetric, L hip 6 / R hip 8 deg, so one side's
lift is always cheaper). Held note: `queue/held/WHY-1114-march-line-parked.txt`. Re-open when the hardware side asks for a
march policy; the robot marches and walks on the scripted gait meanwhile. **The stance trim (T) is parked as a training
variable too** (it costs backward 3/3 and adds tilt).

**Tonight (2026-11-14): the walk on the robot's sole (play + inset sole), three arms × three seeds, 9 teacher + distil
pairs, BRANCH=main, 300M each (~43 min a pair, ~6.5 h).** All three have parent prec72_walk_ppsi's recipe (from prec16) and
change one thing; seeds interleaved (L, S, F per seed), the 3 cm arm first because the 3 cm rule is a veto.

| arm | runs (seeds 14/15/16) | variable | hypothesis |
|---|---|---|---|
| L | prec77_walk_si_l3, _s1, _s2 | the 3 cm reference lift (`--mimic-lift 0.03 --swing-height 0.035`, prec22's variable) | stride1 / steps5 0.3 robot lift ≥ 3 cm on BOTH feet (per-seed mean) in ≥ 2 of 3 seeds, x1.5 on C no worse than ppsi (prec22 on the old plant lost x1.5) |
| S | prec78_walk_si_side, _s1, _s2 | `--walk-submix 0.25,0.40` (sidestep share 25 → 40 %) | side L / R \|dy\| ≥ 0.15 on C in ≥ 2 of 3 seeds (ppsi ≤ 0.08; prec16 0.27/0.28 there), backward kept |
| F | prec79_walk_si_slow, _s1, _s2 | `--gait-freq 0.55,0.65` (was 0.7,0.8) | the robot only steps cleanly on its narrow window slowly; a slower clock gives a larger walking shift, more R lift and sidesteps \|dy\| ≥ 0.1 on C, ≥ 2 of 3 seeds, no new falls or pose trips |

Why these three: on plant C (the one closest to the robot's lateral margin) the walk line has three open faults, each one a
veto: the R foot under 3 cm, both sidesteps lost, and x1.5 margin. L and S attack the first two directly; F is the one
change that moves the policy toward the gait that works on the robot. **Fallback:** arm L's recipe (`fallback.job`; the
previous one is `fallback.job.prec74-20261114`).

Tomorrow: on C first, per arm and spread over seeds: R and L lift (stride1 / steps5 robot), dir side L/R, back, x1.5; then
A and B. If none of the three holds on ≥ 2 seeds, the walk-on-the-inset-sole line has run three nights (11-12, 11-13, 11-14)
and rule 4 applies to it too.

**Addendum, same morning (06:20): arm L seed 14, `prec77_walk_si_l3`.** The runner continued after the plan (05:42) and trained
the first teacher **capped at 224M of its 300M** by the 07:00 window (the next teacher did not fit and stays for 22:00), then its
distil. grade.py on main, 8 seeds, SHAPE_HZ=8, A / B / C as above (`/tmp/plan1114b/`); its parent prec72_walk_ppsi from
`/tmp/plan1114/`.

| plant | student | x1.5 | stride1 0.3 robot falls / trips, lift L / R (min) | steps5 0.3 robot lift L / R | tilt max | fwd / back / side L / R / turn L / R |
|---|---|---|---|---|---|---|
| C | prec72_walk_ppsi | 5/5 | 0/0, 3.3 / 1.6 (1.5) | 3.4 / 2.1 | 10.1 | +0.76 −0.73 +0.02 −0.06 +73 −56 |
| C | **prec77_walk_si_l3** | **8/8** | **0/8**, 2.7 / 2.7 (2.6) | 2.7 / 2.7 | 11.8 | +0.86 −0.67(1) +0.02 −0.05 +113 −42 |
| A | prec77_walk_si_l3 | 8/8 | 0/8, 2.8 / 2.6 (2.3) | 2.8 / 2.6 | 11.8 | +0.85 −0.79(3) +0.02 −0.05 +116 −40 |
| B | prec77_walk_si_l3 | 8/8 | 0/8, 2.7 / 2.7 (2.6) | 2.7 / 2.7 | 11.8 | +0.85 −0.72(2) +0.02 −0.05 +118 −46 |

Card (CPU referee): teacher 24/160 (ppsi teacher 21), student 20/160 (ppsi student 24), falls 56 % (38 %). Distil −4.

**Seed 14 does not hold the hypothesis (1 seed of 3, undertrained):** the 3 cm reference evens the two feet (R +1.1 cm, L −0.6)
but neither reaches 3 cm, and it costs margin, as prec22 did on the old plant: x1.5 falls 8/8 on every plant (ppsi 4/4–5/5),
stride1 0.3 robot trips 8/8 (ppsi 0), back falls 1–3/8, torso tilt +1.7 deg. Sidesteps stay lost. March5: stands, as ppsi.
**Queue change:** one pair appended LAST (`1114220019-robot_legs_prec77_walk_si_l3_full` + distil): the same recipe and seed at
the full 300M, so arm L's three seeds compare at equal length with s1 / s2 and the capped run says whether the x1.5 loss is
undertraining. It fits after the 8 queued pairs (~22:00–04:30). Nothing else changes; pre-flight PASS 18/18.

### Night of 2026-11-14 (evaluated 2026-11-15)

**The walk on the robot's sole, three faults, three arms × three seeds. Night 3 of that line, and the last on a warm start:
the line pivots to training from scratch.** Stride only; get-up and the march RL line stay parked. Nothing in this entry needs Tom.

**The runner.** `night_run.sh` 22:00 – 04:27: 9 teachers + 9 distils (8 planned pairs, then the addendum's full-length
`prec77_walk_si_l3_full`), all exit 0, every job on main (43bbfe0, then b6e8a0e from 22:43) with origin verified. Pre-flight
18/18. **Fixers: none.** Collection 04:27 – 04:38, no STALE REFEREE.

**Merged / branched:** nothing. Since the last plan main gained only the cleanup PR #313 (an unused get-up helper and two
comment paths): no plant, env or grade change, so every comparison below stands. Open PRs #293 (stepper), #229, #206, #71 do
not touch training.

**Grading** (`/tmp/plan1115/grade{A,B,C}.*`, grade.py on main, 8 seeds, SHAPE_HZ=8; `summ.py` there): A as is (each run on its
own trained plant, which for this line is play + inset sole), B the play plant, C play + inset sole (14 probes). Control
prec72_walk_ppsi_s128r24 re-graded: identical to 11-13/11-14, episode for episode. Arm L is compared on its three full-length
seeds (`_full` = seed 14 at 300M, `_s1`, `_s2`); the 224M capped seed-14 run is in the 11-14 addendum. Every student is 0/0 on
push 0.4, has 0 falls on every robot probe and trips the `pose` guard at the stop of walk 0.3 → stop 8/8 (the control too:
the known slow-clock stop trip, 11-07). All WALK except prec79_walk_si_slow (s14) and _s1.

| student (plant C) | x1.5 | stride1 0.6 refit falls | fwd / back / side L / side R / turn L / R | stride1 0.3 robot lift L / R (min), trips | steps5 0.3 robot lift L / R, shift L-up / R-up | tilt max |
|---|---|---|---|---|---|---|
| prec72_walk_ppsi (control) | 5/5 | 0 | +0.76 −0.73 +0.02 −0.06 +73 −56 | 3.3 / 1.6 (1.5), 0 | 3.4 / 2.1, −0.49 / +0.51 | 10.1 |
| L prec77_walk_si_l3_full | 8/8 | 1 | +0.87 −0.69(3) +0.02 −0.05 +106 −70 | 3.1 / 2.2 (2.1), 3 | 3.6 / 2.6, −0.43 / +0.62 | 13.4 |
| L prec77_walk_si_l3_s1 | 0/0 | 3 | +0.71 −0.82 +0.03 −0.00 +75 −72 | 3.6 / 2.0 (1.9), 8 | 3.6 / 2.6, −0.34 / +0.62 | 11.8 |
| L prec77_walk_si_l3_s2 | 0/0 | 4 | +0.75 −0.56 +0.02 −0.05 +89 −81 | 3.0 / 2.2 (2.1), 3 | 3.3 / 2.7, −0.34 / +0.56 | 12.6 |
| S prec78_walk_si_side | 5/5 | 0 | +0.73 −0.76(1) +0.02 −0.06 +97 −57 | 3.4 / 1.7 (1.7), 8 | 3.6 / 2.2, −0.44 / +0.51 | 10.6 |
| S prec78_walk_si_side_s1 | 0/0 | 0 | +0.72 −0.72(3) +0.02 −0.07 +80 −51 | 3.3 / 1.8 (1.7), 3 | 3.3 / 2.0, −0.58 / +0.29 | 10.5 |
| S prec78_walk_si_side_s2 | 5/5 | 0 | +0.85 −0.60(2) +0.03 −0.09 +107 −77 | 3.0 / 2.1 (2.0), 0 | 3.2 / 2.1, −0.41 / +0.43 | 11.7 |
| F prec79_walk_si_slow | 0/0 | 1 | +0.55 −0.56 +0.01 −0.02 +93 −45 | 3.5 / 1.6 (1.4), 2 | 3.5 / 1.9, −0.51 / +0.43 | 10.9 |
| F prec79_walk_si_slow_s1 | 0/0 | 0 | +0.45 −0.57 +0.01 −0.05 +86 −25 | 3.1 / 2.1 (2.0), 8 | 3.1 / 2.3, −0.36 / +0.42 | 12.5 |
| F prec79_walk_si_slow_s2 | 0/0 | 0 | +0.64 **−0.11** +0.01 −0.05 +88 −56 | 3.1 / 1.7 (1.6), 4 | 3.1 / 2.2, −0.47 / +0.29 | 12.8 |

(x1.5 as falls/trips of 8; "(n)" after a direction = falls of 8. A and B tell the same story; the differences: on A
prec79_walk_si_slow_s1 x1.5 is 2/2, and stride1 0.6 refit falls on L are 3/1/2 on A and 6/4/1 on B.)

**Hypotheses:**
- **L, the 3 cm reference lift: not held (0 of 3).** The R foot rises on all three seeds (stride1 0.3 robot 2.0–2.2 cm against
  the parent's 1.6; steps5 2.6–2.7 against 2.1) but reaches 3 cm on none. x1.5 is mixed (8/8 on the full-length s14, so the
  11-14 loss was not undertraining, but 0/0 on s1 and s2 against the parent's 5/5). Costs on 3 of 3: stride1 0.6 refit falls
  1–4/8 (parent 0), stride1 0.3 robot pose trips 3–8/8 (parent 0), torso tilt +1.7 to +3.3 deg. Sidesteps stay lost.
- **S, sidestep share 25 → 40 %: not held (0 of 3).** side L / R |dy| 0.02–0.09 for 0.15 asked (parent 0.02 / 0.06). Backward
  now falls on 3 of 3 seeds (1–3/8; parent 0). More practice did not buy the sidestep.
- **F, the slower clock 0.55–0.65 Hz: not held (0 of 3).** The walking shift is no larger (steps5 −0.36..−0.51 / +0.29..+0.43
  against −0.49 / +0.51), the R lift is the parent's (1.6–2.1), sidesteps stay lost, and 2 of 3 seeds fail the walk test
  (forward 0.45–0.64 against 0.76; s2 loses backward). **Held as a side effect, 3 of 3:** x1.5 0/0 on the inset plant (parent
  5/5), the margin the walk line keeps losing.
- **Distil gap** (card seed-passes teacher → student): L 25→24, 21→16, 24→26; S 18→24, 20→26, 18→18; F 18→18, 17→19, 18→20.
  Median +1. Not the limit.

**Ranking:** no walk candidate (no student lifts the R foot 3 cm on stride1 robot, none keeps a sidestep on the inset plant),
no march candidate (none marches; the march line is parked). #259 has not passed. **No robot candidate.** The robot walks
40–50 mm steps at 4 s/step in every direction on the scripted dwell gait + lift gate (#297, 11-13).

**Stop and decide (rule 4): the warm-started walk on the inset sole stops; the line pivots to training from scratch (my
choice, rule 0).** Three nights (11-12 ppsi, 11-13 trim, 11-14 L / S / F), 15 seeds, no hardware-confirmed gain. What it showed:
on the plant closest to the robot's lateral margin, no variable tried (the inset sole itself, the stance trim, a 3 cm reference,
more sidestep practice, a slower clock) moves the three faults that matter: the walking shift stays at 0.3–0.6 of 62 mm (the
robot needs ~1.1–1.3 in single support), the R foot stays at 1.4–2.3 cm, and both sidesteps stay lost (|dy| ≤ 0.10) on every
seed. What it did not show: whether the policy CAN do any of it on this plant. The stated cause I am testing: **the warm
start.** Every walk policy since 10-24 is fine-tuned from the one before (prec72 ← prec16 ← prec13 ← prec6 ← walk21 ← walk18
← …), across plants with a wider sole, stiffer roll joints and a faster clock; the march line already showed that the warm
start picks what the fine-tune keeps (its side, 23 of 23 seeds), and `--init-from`'s own help says objective changes need a
from-scratch start. No walk run has ever trained from scratch on the current plant (prec7_f10_scratch, 11-06, was held and
never ran). If the scratch arms move the shift and the sidesteps, the warm start was the limit; if they do not, the narrow
sole is a plant/reference problem (the reference holds the rolls at the stand pose; #259), and the RL walk parks behind it.

**Tonight (2026-11-15): two arms × three seeds from scratch, 500M each (~70 min a pair, ~7 h), plus a 200M pilot first,
BRANCH=main.** Seeds interleaved (Z3, Z2 per seed). The pilot sorts first so a restart this morning (before 06:45) gives the
addendum an early read of whether a scratch policy walks at all on this recipe; if it does not run this morning it runs
first tonight (~30 min) and everything still fits (the last teacher starts ~04:20; the runner budgets 60k steps/s, so a
600M teacher would have been capped after ~04:00, which is why the arms are 500M).

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| pilot | prec80_walk_si_l3_scratch_p200 (seed 17) | prec77_walk_si_l3 | no `--init-from`, 200M | an early read: does it walk (walk 0.3 → stop) at a third of the length |
| Z3 | prec80_walk_si_l3_scratch, _s1, _s2 (14/15/16) | prec77_walk_si_l3 (3 cm; seeds graded above) | no `--init-from` (from scratch), `--steps` 500M (the parent's chain had several billion) | on C: steps5 0.3 robot \|shift when up\| ≥ 0.6 both feet and R lift ≥ 2.7 cm, side L / R \|dy\| ≥ 0.1, in ≥ 2 of 3 seeds; stride1 0.6 refit falls no worse than the parent |
| Z2 | prec81_walk_si_scratch, _s1, _s2 (14/15/16) | prec72_walk_ppsi (2 cm) | the same | the same cause on the second recipe: shift ≥ 0.6 both feet and \|dy\| ≥ 0.1 on C in ≥ 2 of 3 seeds |

The 500M is part of the variable: a scratch run at the parents' 300M would test the length, not the start. **Fallback:** arm Z3's
recipe (`fallback.job`; the previous one is `fallback.job.prec77-20261115`). Pre-flight PASS 14/14.

Tomorrow: first, does each scratch student walk at all (the .md WALKS line, dir fwd/back); then on C per arm and spread over
seeds: steps5 / stride1 robot shift and R lift, dir side L / R, x1.5, stride1 0.6 refit; then A and B. If neither arm moves the
shift or the sidesteps on ≥ 2 seeds, the RL walk on the inset sole parks (held jobs + a WHY note) until the plant or the
reference changes (#259).

### Night of 2026-11-15 (evaluated 2026-11-16)

**The walk on the robot's sole from scratch: two arms × three seeds + a pilot. Not one student walks; the scratch pivot parks.
The inset-sole walk gets one more night, on the reference (a robot-sized sway).** Stride only; get-up and the march RL line
stay parked. Nothing in this entry needs Tom.

**The runner.** `night_run.sh` 22:00 – 05:02: 7 teachers (the 200M pilot + six 500M) + 7 distils, all exit 0, every job on
main with origin verified (bacc9bb, then ae742bd from 02:49). Pre-flight 14/14. **Fixers: none** (fixer.log has nothing since
11-14). Collection 05:02 – 05:13, no STALE REFEREE.

**Merged / branched:** nothing. Since the last plan main gained only PR #314 (`sim/current_budget.py`, a current budget for the
power-lite branch): no plant, env or grade change, so the comparisons stand. Open PRs #229, #206, #71 do not touch training.

**Grading** (`/tmp/plan1116/grade{A,B,C}.*`, grade.py on main, 8 seeds, SHAPE_HZ=8): A as is (each run's own trained plant =
play + inset sole), B the play plant, C play + inset sole. The control prec72_walk_ppsi_s128r24 re-grades as on 11-15.

| student (plant C) | WALKS | x1.5 | walk 0.3 → stop dx (m) | fwd / back / side L / side R / turn L / R | stride1 0.3 robot lift L / R (min), trips | steps5 0.3 robot lift L / R | tilt max |
|---|---|---|---|---|---|---|---|
| prec72_walk_ppsi (control) | yes | 5/5 | 0.72 | +0.76 −0.73 +0.02 −0.06 +73 −56 | 3.3 / 1.6 (1.5), 0 | 3.4 / 2.1 | 10.1 |
| pilot prec80_..._p200 (200M) | no | 8/8 | 0.03 | +0.03 +0.01 +0.01 −0.02 +44 −41 | 0.2 / 0.6 (0.2), 0 | 0.2 / 0.6 | 9.3 |
| Z3 prec80_walk_si_l3_scratch | no | 1/1 | 0.02 | +0.02 +0.01 +0.18(3) −0.01 +59 −37 | 0.2 / 0.6 (0.1), 6 | 0.2 / 0.7 | 15.4 |
| Z3 prec80_..._s1 | no | 8/8 | 0.06 | +0.06 +0.00 +0.01 −0.06 +54 −37 | 0.1 / 0.4 (0.1), 8 | 0.1 / 0.4 | 12.8 |
| Z3 prec80_..._s2 | no | 8/8 | −0.01 | −0.00 −0.01 +0.01 −0.10 +43 −54 | 0.5 / 0.4 (0.4), 0 | 0.7 / 0.4 | 15.3 |
| Z2 prec81_walk_si_scratch | no | 8/8 | 0.08 | +0.06 +0.00 +0.44(8) −0.02 +48 −45 | 0.2 / 0.3 (0.2), 0 | 0.2 / 0.3 | 14.0 |
| Z2 prec81_..._s1 | no | 8/8 | 0.09 | +0.09 −0.06 +0.03 −0.09 +52 −44 | 0.4 / 0.2 (0.1), 5 | 0.4 / 0.2 | 15.4 |
| Z2 prec81_..._s2 | no | 1/1 | 0.09 | +0.09 −0.02 +0.01 −0.08 +15 −41 | 0.4 / 0.5 (0.3), 8 | 0.4 / 0.5 | 15.6 |

(x1.5 as falls/trips of 8; "(n)" = falls of 8. A and B tell the same story; they differ only in the two s14 seeds' side L
(Z3 +0.18 / +0.23 m with 3 / 4 falls, Z2 +0.29 / +0.44 m with 5 / 8 falls, on A / B). The shift column is empty: no foot rises far enough for grade.py to call a step. Every
student is 0/0 on push 0.4 and has 0 falls on the robot probes; march5: none marches.)

**Hypotheses:**
- **Z3 and Z2, the warm start as the limit: not testable, 0 of 6 seeds walk** (the pilot neither). From scratch, the recipe
  learns to stand with the feet down (lift ≤ 0.7 cm, forward ≤ 0.09 m in 4 s against 0.3 m/s asked), turns in place a little,
  and stops there. The teachers' cards are the same (line_1m 0/8 on all 7; card seed-passes 14–16/160, distil gap 0 to +1),
  and the training curves plateau by ~130M (eval reward ~1200–1400, the warm-started parents' level). So the warm start is
  what makes this recipe walk at all. Whether it also limits the shift and the sidesteps cannot be answered from scratch at
  this length.
- Side note: Z2 s14 sidesteps left 0.44 m but falls 8/8 doing it, and the scratch students tilt more at the stand (12.8–15.6
  deg max against 10.1).

**Ranking:** no walk candidate, no march candidate. #259 has not passed (its latest comment is still 11-11). **No robot
candidate.** The robot walks on the scripted dwell gait + lift gate (#297).

**Stop and decide (rule 4): the from-scratch walk parks (my choice, rule 0)**, as pre-committed on 11-15. Held note:
`queue/held/WHY-1116-scratch-walk-parked.txt`. **The warm-started inset-sole walk gets ONE more night (its 5th), on the other
stated cause from 11-15: the reference.** The reference holds the rolls at the stand pose unless `--mimic-sway` is set, and the
inset-sole recipes (prec72–79) never set it. 11-10's sway test (prec46–51, 35 and 50 mm) ran on the old wide-sole plant, where
the single-support edge sat at ~0.5 × 62 mm, so a 35 mm sway already went past what that plant needed; the policy had no reason
to follow it. On the inset sole the single-support edge sits where the robot's does, at ~1.2–1.3 × 62 mm (the 11-12 dwell runs;
the stepper shifts 1.05–1.32 × 62 mm), and every inset-sole student so far shifts only 0.3–0.6 × 62 mm and lifts R 1.4–2.3 cm.
Tonight's sway is sized from the robot: **75 mm** (12.6 deg of hip roll with the ankle cancelling it, inside the 27.5 deg
ankle-roll stop). **Pre-committed:** if no arm moves the steps5 shift to ≥ 0.6 on both feet in ≥ 2 of 3 seeds, the RL walk on
the inset sole parks entirely behind #259 (the plant must reproduce the robot first), with no new recipe variables.

**Tonight (2026-11-16): one variable, `--mimic-sway 0.075`, on three parents × three seeds (14/15/16), 9 teacher + distil
pairs, 300M each, warm start prec16 as the parents, BRANCH=main.** Seeds interleaved (S, SL, SF per seed), arm S first.

| arm | runs | parent | hypothesis (plant C, ≥ 2 of 3 seeds) |
|---|---|---|---|
| S | prec82_walk_si_sw75, _s1, _s2 | prec72_walk_ppsi (2 cm) | steps5 0.3 robot \|shift when up\| ≥ 0.6 both feet (parent 0.49 / 0.51), R lift ≥ 2.5 cm (2.1), still WALKS, x1.5 no worse than 5/5 |
| SL | prec83_walk_si_l3_sw75, _s1, _s2 | prec77_walk_si_l3 (3 cm reference) | with the weight over the stance foot the 3 cm reference lifts R: stride1 0.3 robot R ≥ 3 cm (parent 2.0–2.2), shift ≥ 0.6 both feet |
| SF | prec84_walk_si_slow_sw75, _s1, _s2 | prec79_walk_si_slow (0.55–0.65 Hz) | the slow clock gives the sway time: shift ≥ 0.6 both feet and side L / R \|dy\| ≥ 0.1 (parent ≤ 0.05), x1.5 kept at 0/0 |

The same variable on three parents is a replicated test of one cause (nine seeds): if the sway works it should show on all
three, and SL / SF say whether it brings the 3 cm lift or the sidesteps with it. ~6.5 h; pre-flight PASS 18/18. **Fallback:**
arm S's recipe (`fallback.job`; the previous one, the from-scratch Z3, is `fallback.job.prec80-20261116`).

Tomorrow: on C per arm, spread over seeds: steps5 / stride1 robot shift and R lift, WALKS, dir side L / R and back, x1.5, torso
tilt (a sway that leans the torso is not the robot's level shift); then A and B.

### Night of 2026-11-16 (evaluated 2026-11-17)

**A robot-sized sway in the reference (`--mimic-sway 0.075`) on three parents × three seeds (+ one extra seed each): the
walking shift does not move on any seed. As pre-committed, the inset-sole walk parks. The walk moves to the new foot-off sag
plant (PR #324), which is a plant change, not a new recipe variable.** Stride only; get-up and the march RL line stay parked.
Nothing in this entry needs Tom. The robot is out of service (a printed hip joint broke at 20:13 on 11-16, #297), so no
hardware comparison is possible this week anyway.

**The runner.** `night_run.sh` started at 17:44 on 11-16 (the hardware session restarted it on the owner's word) and ran to
02:27. It trained 12 teacher + distil pairs: the planned 9, plus a seed-17 replicate of each arm that the hardware session
added (Tom 11-16: "have the planner queue twelve pairs"). All exited 0, every job ran on main with origin verified (52e1a55,
then f1ba66b from 20:38). There was one transient DNS failure on fetch at 19:13, retried OK. The 22:00 cron runner found the
lock held and exited, as designed. **Fixers: none** (fixer.log has nothing since 11-14). Collection 02:27 – 02:43, no STALE
REFEREE.

**Merged / branched:** nothing by me. Since the last plan main gained:
- PR #324 (f1ba66b, the foot-off sag: `--footoff-sag`, grading terms `sag_L` / `sag_R`; opt-in, defaults byte-identical);
- PRs #315 and #317 – #323 (host gait tool, vision tools, arm calibration, the planner prompt's twelve-pair sizing).

None changes grade.py's default plant or the training env defaults, so the C comparisons stand. Open PRs: #325 (host position
hold), #229, #206 and #71. None touches training.

**Grading.** `/tmp/plan1117/grade{A,B,C,D}.*` and `s3grade*` hold the runs; `parD.*` holds the 3 cm parents on D. All on
grade.py on main, 8 seeds, SHAPE_HZ=8. The plants:
- A: as is (each run's trained plant = play + inset sole);
- B: play;
- C: play + inset sole;
- D: **the foot-off sag, `sag_L=6.4,sag_R=2.9`** (new from today; no play, no inset).

The control prec72_walk_ppsi_s128r24 re-grades on C exactly as on 11-15 and 11-16. Every student WALKS (walk 0.3 → stop dx
0.33 – 0.36, fwd ≥ 0.5 m). Every student is 0/0 on push 0.4, has 0 falls on every robot probe, and trips `pose` 8/8 at the
stop of walk 0.3 → stop (the known slow-clock stop trip). None marches.

| student | x1.5 C / D | fwd / back / side L / side R (C; falls) | stride1 0.3 robot R lift (C) | steps5 0.3 robot lift L / R (C) | steps5 shift L-up / R-up, **C** | same, **D** | tilt max |
|---|---|---|---|---|---|---|---|
| prec72_walk_ppsi (control) | 5/5 / 8/8 | +0.76 −0.73 +0.02 −0.06 (D: back 2/8 falls) | 1.6 | 3.4 / 2.1 | −0.49 / +0.51 | −0.61 / +0.42 | 10.1 |
| S prec82_walk_si_sw75 | 7/7 / 8/8 | +0.73 −0.77 +0.03 −0.05 | 1.6 | 3.2 / 1.6 | −0.43 / +0.45 | −0.53 / +0.26 | 10.5 |
| S _s1 | 0/0 / 2/5 | +0.60 **−0.08** +0.02 −0.03 | 1.7 | 3.3 / 1.7 | −0.38 / +0.40 | −0.48 / +0.32 | 9.5 |
| S _s2 | 8/8 / 8/8 | +0.83 **−0.00** +0.01 −0.03 | 2.4 | 3.4 / 2.5 | −0.43 / +0.47 | −0.51 / +0.38 | 15.4 |
| S _s3 (extra) | 0/0 / 0/0 | +0.59 −0.67 +0.03 −0.05 (D: back 6/8) | 1.7 | 3.5 / 1.8 | −0.38 / +0.59 | −0.49 / +0.31 | 11.3 |
| SL prec83_walk_si_l3_sw75 | 1/2 / 1/1 | +0.86 −0.74(4) +0.02 −0.02 | 2.2 | 3.1 / 2.6 | −0.50 / +0.37 | −0.46 / +0.40 | 11.5 |
| SL _s1 | 6/6 / 5/5 | +0.68 −0.78 +0.03 −0.03 | 1.8 | 4.0 / 2.3 | −0.38 / +0.33 | −0.46 / +0.50 | 9.2 |
| SL _s2 | 8/8 / 8/8 | +0.75 −0.98(6) +0.02 −0.01 | 2.2 | 3.7 / 2.6 | −0.34 / +0.67 | −0.41 / +0.44 | 10.4 |
| SL _s3 (extra) | 8/8 / 8/8 | +0.71 −0.70 +0.03 −0.02 | 1.6 | 3.7 / 2.7 | −0.37 / +0.58 | −0.48 / +0.26 | 11.0 |
| SF prec84_walk_si_slow_sw75 | 7/7 / 3/3 | +0.60 −0.54 +0.02 −0.04 | 2.0 | 2.8 / 2.5 | −0.64 / +0.35 | −0.58 / +0.39 | 11.4 |
| SF _s1 | 5/7 / 0/0 | +0.54 **−0.10** +0.01 −0.01 | 1.5 | 3.0 / 2.1 | −0.37 / +0.60 | −0.49 / +0.35 | 11.9 |
| SF _s2 | 0/0 / 8/8 | +0.63 −0.63 +0.03 −0.06 | 1.9 | 2.9 / 2.0 | −0.35 / +0.43 | −0.47 / +0.45 | 13.6 |
| SF _s3 (extra) | 0/0 / 0/0 | +0.50 −0.63 −0.01 −0.04 | 1.6 | 2.9 / 1.9 | −0.38 / +0.38 | −0.45 / +0.65 | 11.2 |

x1.5 is falls/trips of 8. "(n)" is falls of 8. A and B tell the same story. stride1 0.6 refit falls on C: S 4/0/0,
SL 5/7/0, SF 3/1/0 (parent 0). The 3 cm parents prec77_walk_si_l3 (full, s1, s2) on D: x1.5 5/6, 8/8, 0/0; stride1 0.3 robot
R lift 2.5 / 2.2 / 2.4; steps5 R 3.0 / 2.7 / 2.9, shift −0.41 / +0.45, −0.38 / +0.38, −0.42 / +0.33.

**Hypotheses** (pre-committed: plant C, ≥ 2 of seeds 14–16):
- **S (2 cm parent): not held (0 of 3).** steps5 |shift| ≥ 0.6 on both feet: none (0.38 – 0.47 on the weaker foot; parent
  0.49 / 0.51). R lift ≥ 2.5 cm: 1 of 3 on steps5 (s2 2.5), 0 of 3 on stride1. x1.5 was worse than the parent's 5/5 on 2 of 3.
  **Backward is lost on 2 of 3** (−0.08, −0.00 m).
- **SL (3 cm parent): not held (0 of 3).** stride1 R lift is 2.2 / 1.8 / 2.2 cm (the parent's 2.0 – 2.2). Shift: none.
  Backward falls 4/8 and 6/8 on two seeds. stride1 0.6 refit falls 5 and 7/8 on two seeds.
- **SF (slow clock): not held (0 of 3).** Shift: none on both feet (s14 −0.64 on L-up only). side |dy| ≤ 0.06. x1.5 kept at
  0/0 on 1 of 3. Backward lost on s1 (−0.10).
- The seed-17 extras (outside the criterion) agree: no seed reaches 0.6 on both feet.
- **The sway does not move the shift, and it costs backward** on 3 of 9 seeds. The policy keeps its own ~0.4 – 0.5 × 62 mm
  shift and does not follow the reference's 75 mm.
- **Distil gap** (card seed-passes, teacher → student): S 19→17, 20→21, 18→14 (s3 19→21); SL 21→27, 24→20, 14→14 (28→21);
  SF 22→17, 19→18, 17→18 (19→19). Median −1. Not the limit.

**What the sag plant (D) says about today's walk policies.** No student falls on D's stride1 / steps5 robot probes, and the
shift and lift there are those on C (±0.1). D takes margin rather than steps:
- the control's x1.5 goes 5/5 → 8/8;
- backward falls appear (control 2/8, S s3 6/8, SL s2 8/8).

A policy that never shifts more than ~0.5 × 62 mm has no reason to on D either. That is the question tonight asks of
training.

**Ranking:** no walk candidate (none lifts R 3 cm on stride1 robot, none keeps a sidestep), no march candidate. #259 has not
passed (its latest comment is still 11-11). **No robot candidate**, and the robot is down.

**Stop and decide (rule 4): the inset-sole walk parks (as pre-committed on 11-16; my choice, rule 0).** Five nights (11-12
ppsi, 11-13 trim, 11-14 L / S / F, 11-15 from scratch, 11-16 sway), 27 seeds, no hardware-confirmed gain. It showed that no
recipe variable moves the shift (0.3 – 0.6 × 62 mm against the robot's ~1.1 – 1.3), the R lift (1.4 – 2.6 cm) or the sidesteps
on the play + inset plant, and that the warm start is what makes the recipe walk at all. Held note:
`queue/held/WHY-1117-inset-sole-walk-parked.txt`.

**The walk moves to the foot-off sag plant (new line, night 1).** The 11-16 pre-commit said "parks behind #259 until the plant
or the reference changes". The plant changed last evening. The foot-off sag (#324) is the first plant term fitted to the
robot's release at lift-off:
- on left stance it is within 11 % of the robot's sag;
- it replays the robot's three clean 11-16 walks clean;
- it tips the quick-raise walks, which the play and inset plants do not (experiments/roll-balance/README.md, "The foot-off
  sag").

No policy has trained on it. The stated cause: the play + inset plant lets a ~0.5 × 62 mm shift survive single support, so
nothing pushes the policy further. With the stance side yielding toward the lifted foot at every lift-off (6.4 deg L,
2.9 deg R), a policy that does not shift over the stance foot loses balance.

Not verified:
- the Warp path with the flag. I built the jax env from tonight's exact argv on CPU and stepped it, DR range drawn, obs
  finite; R21 parity covers jax vs CPU. `preflight` does not parse `--footoff-sag`.
- the DR centre on the training plant (the fit was replayed on grade.py's plant only).
- the sag's right-stance tips. The plant does not reproduce them.

**Tonight (2026-11-17): three arms × three seeds (14/15/16) + a seed-17 extra replicate each = 12 teacher + distil pairs,
300M, warm start prec16 as the parents, BRANCH=main.** Every arm swaps only the plant: `--roll-play-deg` and `--sole-in-mm`
out, `--footoff-sag` in (exclusive; no inset sole with it). The seeds are interleaved (G, GD, GL per seed), so a run that
starts this morning gives the addendum one seed of each arm.

| arm | runs | parent | variable | hypothesis (plant D, ≥ 2 of seeds 14–16) |
|---|---|---|---|---|
| G | prec85_walk_sag, _s1, _s2 (+ _s3) | prec72_walk_ppsi (2 cm) | plant → `--footoff-sag L=6.4,R=2.9` (the fit, fixed) | steps5 0.3 robot \|shift when up\| ≥ 0.6 on both feet (parent on D 0.61 / 0.42), R lift ≥ 2.5 cm (2.1), still WALKS, backward 0 falls (parent 2/8), x1.5 no worse than the parent on D (8/8) |
| GD | prec86_walk_sagdr, _s1, _s2 (+ _s3) | prec72_walk_ppsi (2 cm) | plant → `--footoff-sag L=3.2:9.6,R=1.45:4.35` (0.5 – 1.5× per side per episode) | as G; against G, DR keeps the gain on C and A too (the robot's right-stance sag varies 1.5 – 3.1 deg with the gait) |
| GL | prec87_walk_l3_sagdr, _s1, _s2 (+ _s3) | prec77_walk_si_l3 (3 cm) | plant → the DR sag | shifted over the stance foot, the 3 cm reference lifts R: stride1 0.3 robot R ≥ 3 cm (parent on D 2.2 – 2.5), steps5 shift ≥ 0.6 on both feet, backward falls no worse than the parent |

About 9 h (43 min a pair). Pre-flight PASS 24/24. **Fallback:** arm GD's recipe (`fallback.job`; the previous one, arm S, is
`fallback.job.prec82-20261117`).

**Pre-committed for tomorrow:** if no arm reaches shift ≥ 0.6 on both feet on D in ≥ 2 of 3 seeds, and R lift does not move
either, the warm-started RL walk of the prec16 lineage parks entirely. I will then decide (rule 0) between two options:
- a reference taken from the host stepper's gait, which the robot does walk (#297; ~450 clean steps on 11-16);
- waiting on #259.

Tomorrow I grade on D first (per arm, spread over seeds: steps5 / stride1 robot shift and R lift, WALKS, back / side, x1.5,
torso tilt), then on C, A and B.

**Addendum, same morning (06:35): one seed of each sag arm, plus G's second seed.** The runner continued after the plan
(03:42 – 06:21, main 8d00638 verified, SYNC ok, all exit 0, no fixers) and trained prec85_walk_sag, prec86_walk_sagdr,
prec87_walk_l3_sagdr (seed 14) and prec85_walk_sag_s1 (seed 15; **capped by the fit rule at 191M of 300M**, so it is a
shorter run than its siblings). Graded on grade.py on main, 8 seeds, SHAPE_HZ=8, `/tmp/plan1117/add/grade{A,B,C,D}.*`.
A (each run's trained plant) is the sag plant here and agrees with D within ±0.05. All four WALK, are 0/0 on push 0.4 on C,
0 falls on every robot probe on every plant, trip `pose` 8/8 at the walk → stop (as every slow-clock student). None marches.

| student | x1.5 D / C | fwd / back / side L / side R, **D** (falls) | same, C | stride1 0.3 robot R lift D | steps5 lift L / R, D | steps5 shift L-up / R-up, **D** | same, C | stride1 0.6 refit falls D / C |
|---|---|---|---|---|---|---|---|---|
| parent prec72_walk_ppsi | 8/8 / 5/5 | +0.78 −0.73(2) +0.02 −0.09 | +0.76 −0.73 +0.02 −0.06 | — | — / 2.1 | −0.61 / +0.42 | −0.49 / +0.51 | — / 0 |
| G prec85_walk_sag | 0/0 / 3/6 | +0.86 −0.76 **+0.44 −0.29** | +0.67 −0.65 +0.02 −0.11 | 1.2 | 2.7 / 2.3 | −0.53 / +0.42 | −0.28 / +0.16 | 0 / 0 |
| G _s1 (191M) | 8/8 / 8/8 | +0.82 −0.87 **+0.40 −0.42** | +0.64 −0.53(5) +0.14 −0.16 | 1.9 | 3.4 / 2.3 | −0.45 / +0.57 | −0.20 / +0.23 | 0 / 0 |
| GD prec86_walk_sagdr | 0/0 / 2/7 | +0.96 −0.79 **+0.48 −0.42** | +0.55 −0.56 +0.14 −0.11 | 1.3 | 3.0 / 3.1 | −0.58 / +0.37 | −0.17 / +0.31 | 7 / 6 |
| GL prec87_walk_l3_sagdr | 1/1 / 7/7 | +0.80 −0.66 **+0.29 −0.45** | +0.57 −0.61(1) +0.13 −0.22 | 2.2 | 3.1 / 2.7 | −0.54 / +0.60 | −0.24 / +0.51 | 0 / 6 |

The 3 cm parents (prec77_walk_si_l3 seeds) on D sidestep +0.01 – +0.02 / −0.02 – −0.05. Turns on D grow too (+101 – +107 /
−103 – −131 deg against the parent's +83 / −85).

- **G is already not held** (0 of 2 seeds on the shift and on R lift ≥ 2.5 cm; the third seed cannot make it 2 of 3).
- **GD and GL, one seed each:** neither reaches shift ≥ 0.6 on both feet on D (GL −0.54 / +0.60 is the nearest any student
  has come). GD lifts R 3.1 cm on steps5; GL's stride1 R lift is 2.2 cm, as its parent. GD falls 7/8 on stride1 0.6 refit.
- **New, and not a pre-committed criterion: the sag plant brings the sidesteps back.** On D every one of the four students
  sidesteps 0.29 – 0.48 m of the 0.6 m ideal in both directions; the 11-16 students on C, and both parents on D, made ≤ 0.09. Backward has 0 falls on D on all four (parent 2/8). On the play + inset plant (C) the gain mostly vanishes
  (±0.02 – 0.22), so it is the sag plant that lets them sidestep, not a policy that sidesteps anywhere. Which plant is right
  is #259's question; the sag is the only one fitted to the robot's lift-off.
- **The weight shift still does not move**, and on C the sag-trained students shift less than the parent (−0.17 – −0.28 on
  L-up against −0.49): they have learned the sag plant, not a bigger shift.
- Distil gap (card seed-passes, teacher → student): 28→36, 28→29, 19→33, 22→24. Not the limit.

**Queue: unchanged in content and order; four extra replicate pairs appended** (GD and GL at seeds 18 and 19,
`_s4` / `_s5`, outside the pre-committed seeds 14 – 16; they do not count toward the criterion). Only 8 of the 12 pairs were left
for tonight after 4 ran this morning, which would have idled the GPU from ~03:45. GD and GL get the extras because G is
already decided and they are the arms with a chance on lift and shift; the extras also give the sidestep finding five seeds
per DR arm. Pre-flight PASS 24/24. Tomorrow's decision rule stands as pre-committed above.

### Night of 2026-11-17 (evaluated 2026-11-18)

**The walk on the foot-off sag plant: three arms × three seeds + extras (16 students in all). The weight shift does not move on
any seed. As pre-committed, the warm-started RL walk of the prec16 lineage parks. The march RL line re-opens for one night on
the sag plant.** Stride only; get-up stays parked. Nothing in this entry needs Tom. The robot is still down (broken printed hip
joint, #297), so no hardware comparison is possible.

**The runner.** `night_run.sh` ran in two segments:
- 22:00 – 23:26 trained the seed-15 runs of GD and GL;
- 23:26 – 06:25 trained the rest: 10 teachers + 10 distils, all exit 0, on main (fff467f, then 36d4494 from 03:02), origin
  verified.

The last teacher, prec87_walk_l3_sagdr_s5, was **capped at 180M of 300M** by the fit rule (06:20 end). Its distil then exited 4.
**Fixer (06:21):** night_distill.sh's 06:45 cutoff, less its 900 s referee reserve, left 544 s, under its 600 s minimum. The
fixer re-queued the distil with a fixed 600 s budget, and it ran. That is a stopgap. **Finished properly this morning:** the
runner caps a teacher to end by ~06:20 (07:00 − 40 min instead of − 15 min) when a distil of that teacher is queued.
Collection 06:25 – 06:40, no STALE REFEREE.

**Merged / branched:** the runner fix above (to main). Since the last plan main gained only the power-board removal docs
(#326 – #328). No plant, env or grade change, so the comparisons stand. Open PRs #325 (host position hold), #229, #206 and #71
do not touch training.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, in `/tmp/plan1118/grade{A,B,C,D}.*` and `s1grade*` (seed 15 of GD and GL).
Seed 14 and G's seed 15 were graded in the 11-17 addendum. The plants:
- D: the foot-off sag, `sag_L=6.4,sag_R=2.9`;
- C: play + inset sole;
- A: as is (each run's own trained plant, the sag; within ±0.05 of D);
- B: play.

Every student WALKS. Every one is 0/0 on push 0.4 and has 0 falls on the robot probes on every plant. Every one trips `pose`
8/8 at the stop of walk 0.3 → stop (the slow-clock stop trip). None marches.

| student (D) | x1.5 D / C | fwd / back / side L / side R, D (falls) | stride1 0.3 robot lift L / R | steps5 0.3 robot lift L / R | steps5 shift L-up / R-up, **D** | same, C | stride1 0.6 refit falls D / C |
|---|---|---|---|---|---|---|---|
| parent prec72_walk_ppsi | 8/8 / 5/5 | +0.78 −0.73(2) +0.02 −0.09 | 4.2 / 1.6 | 4.2 / 2.1 | −0.61 / +0.42 | −0.49 / +0.51 | 0 / 0 |
| G prec85_walk_sag_s2 | 0/0 / 8/8 | +0.88 −0.63 +0.39 −0.46 | 2.8 / 1.5 | 2.9 / 2.4 | −0.52 / +0.39 | −0.32 / +0.27 | 8 / 0 |
| G _s3 (extra) | 7/8 / 3/3 | +0.85 −0.83 +0.42 −0.41 | 2.7 / 1.8 | 2.7 / 2.2 | −0.47 / +0.43 | −0.24 / +0.25 | 0 / 0 |
| GD prec86_walk_sagdr_s1 | 0/0 / 0/0 | +0.91 −0.87 +0.49 −0.42 | 2.8 / 1.3 | 2.8 / 2.7 | −0.50 / +0.33 | −0.17 / +0.33 | 2 / 4 |
| GD _s2 | 0/0 / 0/0 | +0.68 −0.79 +0.50 −0.38 | 2.9 / 1.6 | 2.9 / 2.3 | −0.43 / +0.54 | −0.26 / +0.19 | 0 / 0 |
| GD _s3 (extra) | 0/0 / 8/8 | +0.76 −0.87 +0.42 −0.43 | 2.4 / 1.4 | 2.5 / 2.2 | −0.47 / +0.47 | −0.26 / +0.22 | 0 / 3 |
| GD _s4 (extra) | 7/7 / 4/5 | +0.89 −0.75 +0.45 −0.36 | 3.3 / 1.6 | 3.4 / 2.6 | −0.55 / +0.43 | −0.21 / +0.22 | 0 / 0 |
| GD _s5 (extra) | 6/8 / 0/4 | +0.87 −0.66(1) +0.42 −0.44 | 2.9 / 2.1 | 2.9 / 2.6 | −0.52 / +0.69 | −0.18 / +0.21 | 0 / 0 |
| GL prec87_walk_l3_sagdr_s1 | 0/0 / 8/8 | +0.91 −0.89(8) +0.41 −0.45 | 3.7 / 1.8 | 3.9 / 3.2 | −0.43 / +0.54 | −0.21 / +0.26 | 0 / 1 |
| GL _s2 | 0/0 / 7/8 | +0.83 −0.89 +0.44 −0.43 | 2.9 / 1.8 | 2.9 / 2.4 | −0.54 / +0.22 | −0.39 / +0.22 | 0 / 4 |
| GL _s3 (extra) | 0/0 / 0/0 | +0.92 −0.94 +0.41 −0.44 | 3.6 / 2.0 | 3.6 / 2.9 | −0.52 / +0.65 | −0.41 / +0.28 | 1 / 7 |
| GL _s4 (extra) | 0/0 / 4/5 | +0.85 −0.83 +0.41 −0.37 | 3.9 / 2.5 | 3.9 / 2.7 | −0.58 / +0.48 | −0.43 / +0.63 | 0 / 0 |
| GL _s5 (extra, 180M) | 0/0 / 0/0 | +0.92 −0.83 +0.39 −0.37 | 3.5 / 1.8 | 3.5 / 2.9 | −0.45 / +0.42 | −0.19 / +0.27 | 0 / 5 |

x1.5 is falls/trips of 8. "(n)" is falls of 8. B tells C's story: the sidesteps shrink to +0.00 – +0.25 / −0.04 – −0.26.

**Hypotheses** (pre-committed: plant D, ≥ 2 of seeds 14 – 16; seed 14 from the 11-17 addendum):
- **G, the fixed sag: not held (0 of 3).** Shift on the weaker foot 0.39 – 0.45. R lift 2.3 / 2.3 / 2.4 cm. x1.5 on D
  0/0, 8/8, 0/0 (parent 8/8). Backward has 0 falls on D on all three (parent 2/8).
- **GD, the DR sag: not held on the shift (0 of 3).** Shift on the weaker foot 0.37 / 0.33 / 0.43. The steps5 R lift does
  move: 3.1 / 2.7 / 2.3 cm (2 of 3 ≥ 2.5; parent 2.1). The single-stride R lift does not (1.3 / 1.3 / 1.6; parent 1.6). The
  extras agree (shift ≤ 0.47, R 2.2 – 2.6).
- **GL, the DR sag on the 3 cm reference: not held (0 of 3).** stride1 robot R lift 2.2 / 1.8 / 1.8 cm (parents on D
  2.2 – 2.5). Shift 0 of 3. Seed 15 falls backward 8/8 on D.
- **Across all 16 sag students: no steps5 shift ≥ 0.6 on both feet.** The nearest are GD s5 (−0.52 / +0.69) and GL s3
  (−0.52 / +0.65). The policy keeps a ~0.4 – 0.55 × 62 mm shift on every plant tried (play, inset, sag, sway reference).
- **Sidesteps on D hold on every sag student** (16 of 16: +0.39 – +0.50 / −0.36 – −0.46 m of 0.6; parents ≤ 0.09). On C
  they mostly vanish again (−0.03 – +0.25). Which plant is right is #259's question. So it is evidence about the sag plant, not
  about a sidestep the robot would take.
- **Margin:** x1.5 on D is 0/0 on 10 of 15 students graded there (parent 8/8 there).
- **Distil gap** (card seed-passes, teacher → student, the 12 pairs trained last night): G 46→34, 38→47; GD 35→31, 26→25, 28→36, 25→25, 30→32; GL 28→26, 26→29, 25→28, 24→32, 26→30. Median +2.5, range −12 to +9. Not the limit.

**Ranking:** no walk candidate (none lifts R 3 cm on stride1 robot, none shifts ≥ 0.6), no march candidate. #259 has not passed
(latest comment 11-11). **No robot candidate**, and the robot is down.

**Stop and decide (rule 4): the warm-started RL walk of the prec16 lineage parks (my choice, rule 0, pre-committed 11-17).**
The pre-commit's second clause ("and R lift does not move either") is only partly met: GD's walking R lift rose 0.2 – 1.0 cm.
But no student reaches 3 cm on the single stride, and the shift, the primary criterion, moved on 0 of 16. So I park.

Six nights on the walk shift (11-12 ppsi to 11-17 sag), 43 seeds, no hardware-confirmed gain. Five things have been tried, and
none moves the shift:
- three plants (play + inset, inset + trim, sag);
- a 3 cm reference;
- a robot-sized sway reference.

Held note: `queue/held/WHY-1118-sag-walk-parked.txt`.

**The pre-committed choice between a stepper-gait reference and waiting on #259: I choose the stepper-gait reference (rule 0).**
The robot walks on the host stepper (#297: ~450 clean steps on 11-16, 3.47 s a step). Its gait is quasi-static: shift
1.05 – 1.32 × 62 mm over the stance foot, a dwell, raise, move, lower. Every RL reference so far is a gait-clock sinusoid that
the policy can cut short. The sway reference showed that a bigger shift in the reference alone is ignored. A dwell-phase
reference, with a phase clock that waits for the shift, is the one reference not yet tried.

#259 has had no new comment since 11-11. With the robot down it gets no new data, so waiting on it would idle the walk for an
unknown time.

It is not built: it needs a reference from the stepper's logged joint goals and a phase that dwells. That is a day job. It goes
on a branch with a PR and parity tests, as `--mimic-ref-file`, and it queues when it is on main. Until then no walk RL runs.

**The march re-opens for ONE night on the sag plant (my choice, rule 0).** The march is milestone (a), and it was parked on
11-14 because it was one-sided on 23 of 23 seeds on the play and spring plants. The sag plant changes the condition the march
failed on: at every lift-off the stance side yields toward the lifted foot, so a lift with no shift over the stance foot tips.
It also has no per-side play (11-14's untested cause). The sag walk students lift BOTH feet ≥ 2 cm on D on every seed, which no
play-plant march did.

**Pre-committed:** an arm holds if march5 robot on D lifts both feet ≥ 3 cm on every step, with 0 falls, in ≥ 2 of seeds
14 – 16. If no arm holds, the march parks again behind the stepper reference.

**Tonight (2026-11-18): three arms × three seeds (14/15/16) + a seed-17 extra each = 12 teacher + distil pairs, 300M,
BRANCH=main.** The seeds are interleaved (MB, MU, MW per seed).

| arm | runs | parent | variable | hypothesis (D, ≥ 2 of 3) |
|---|---|---|---|---|
| MB | prec88_march_both_sagdr, _s1, _s2 (+ _s3) | prec74_march_both (init prec16, `--w-march-unload 1.0 --w-march-both 2.0`; one-sided 2 of 3, s1 never marched) | plant: `--roll-play-deg` → `--footoff-sag L=3.2:9.6,R=1.45:4.35` | two-sided march5 robot (parent 0/3) |
| MU | prec89_march_ul_sagdr, _s1, _s2 (+ _s3) | prec73_march_ul (no AND term; R only 3 of 3) | the same plant swap | the same cause on the second recipe (parent 0/3) |
| MW | prec90_march_both_sagdr_i86, _s1, _s2 (+ _s3) | arm MB | warm start robot_legs_prec86_walk_sagdr (GD s14, trained on the sag) instead of prec16 | a policy already balanced on the sag marches two-sided, on more seeds than MB |

Pre-flight PASS 24/24. **Fallback:** arm MB's recipe (`fallback.job`). The previous one, arm GD, is
`fallback.job.prec86-20261118`.

Tomorrow I grade on D first: march5 robot (both feet ≥ 3 cm per step, the torso roll in single support, falls), then
stride1 / steps5 robot and the dir probes. Then C, A and B.

### Night of 2026-11-18 (evaluated 2026-11-19)

**The march on the foot-off sag plant: three arms × three seeds + a seed-17 extra each (12 students). Every one marches on the
RIGHT foot only, on every plant. As pre-committed, the march parks again. Both RL lines now wait on a reference with a
double-support dwell, built today (`--mimic-dwell`).** Stride only; get-up stays parked. Nothing in this entry needs Tom. The
robot is still down (broken printed hip joint, #297), so no hardware comparison is possible.

**The runner.** 12 teachers + 12 distils, all exit 0, on main (1fa5783, then 16ac4fe from 03:00), origin verified. Seed 14 of
each arm ran in the 11-18 morning segment; the rest 23:26 – 06:26. The last teacher (prec90 s17) was capped at 174M of 300M by
the fit rule, and its distil exited 4 at 06:22 (night_distill's 06:45 cutoff, 487 s left < 600). **Fixer (06:22):** re-queued
the distil with a fixed 600 s budget; it ran. **Cause, found this morning:** yesterday's fix (reserve 40 min, not 15, before
07:00 when the teacher's distil is queued) was committed to `infra/night/night_run.sh` (c8c9b54) but never installed in the
runner cron executes, `~/code/robot-mjx/night/night_run.sh` (that copy is not tracked; plan_morning.sh names infra/night/ as
the source of truth). I installed it (backup `/tmp/plan1119/night_run.sh.bak-deployed`); every other script there already
matched the repo. Collection 06:26 – 06:42, no STALE REFEREE.

**Merged / branched:** nothing bears on stride. Main gained only slicing, datasheets, vision requirements and pre-push gate
portability (b9ebe6d – 16ac4fe). No plant, env or grade change, so the comparisons stand. Open PRs #325, #229,
#206, #71 do not touch training.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag `sag_L=6.4,sag_R=2.9`), A (each run's own plant), B (play) and
C (play + inset sole), in `/tmp/plan1119/grade{A,B,C,D}.*`. The control is the parent prec74_march_both, re-graded on all four.

| student | march5 robot on D: lifts ≥ 3 cm / min lift L / R cm / shift on R-up / roll R-up deg | x1.5 D | steps5 robot shift L-up / R-up, D | steps5 lift L / R cm, D | stride1 robot R lift, D | walks |
|---|---|---|---|---|---|---|
| control prec74_march_both | 0/8, 0.8 / 6.3, +0.78, −5.0 (2 rate trips) | 0/0 | −0.38 / +0.24 | 3.1 / 2.0 | 1.5 | yes |
| MB prec88_march_both_sagdr | 0/8, 0.1 / 4.9, +0.69, −5.0 | 8/8 | −0.46 / +0.57 | 3.6 / 1.9 | 1.7 | yes |
| MB _s1 | 0/8, 0.1 / 6.6, +0.64, −7.3 | 0/0 | −0.55 / +0.57 | 3.3 / 2.4 | 1.8 | yes |
| MB _s2 | 0/8, 0.0 / 6.2, +0.72, −5.0 | 0/0 | −0.53 / +0.51 | 2.5 / 3.2 | 2.4 | yes |
| MB _s3 (extra) | 0/8, −0.1 / 5.2, +0.60, −5.2 | 8/8 | −0.62 / +0.49 | 2.8 / 2.2 | 1.7 | yes |
| MU prec89_march_ul_sagdr | 0/8, 0.0 / 5.0, +0.64, −6.9 | 0/0 | −0.57 / +0.47 | 2.7 / 2.3 | 1.6 | yes |
| MU _s1 | 0/8, 0.0 / 5.6, +0.65, −6.1 | 0/0 | −0.45 / +0.57 | 2.7 / 1.9 | 1.8 | yes |
| MU _s2 | 0/8, −0.1 / 6.2, +0.60, −6.0 | 0/0 | −0.49 / +0.35 | 3.0 / 2.5 | 1.8 | yes |
| MU _s3 (extra) | 0/8, 0.0 / 4.5, +0.62, −4.4 | 0/0 | −0.30 / +0.37 | 1.7 / 1.8 | 1.6 | yes |
| MW prec90_march_both_sagdr_i86 | 0/8, 0.0 / 4.9, +0.57, −6.4 | 2/2 | −0.57 / +0.49 | 2.8 / 3.6 | 2.3 | yes |
| MW _s1 | 0/8, 0.2 / 5.9, +0.64, −7.0 | 0/0 | −0.44 / +0.40 | 2.7 / 2.6 | 1.8 | yes |
| MW _s2 | 0/8, 0.0 / 5.3, +0.68, −8.8 | 0/0 | — / +0.32 | 0.9 / 1.6 | 1.6 | **no** (fwd dx 0.32) |
| MW _s3 (extra, 174M) | 0/8, 0.2 / 6.2, +0.61, −9.0 | 0/0 | −0.53 / +0.55 | 2.4 / 2.6 | 1.5 | yes |

x1.5 is falls/trips of 8. Lifts and shifts are means over the 8 grade seeds. On A and B the march is the same (R only, L ≤ 0.2
cm). On C the R lift drops to 2.6 – 5.3 cm and a few L-up shifts appear (−0.02 to −0.35) with L lifts ≤ 0.4 cm.

**Hypotheses** (pre-committed: march5 robot on D lifts BOTH feet ≥ 3 cm on every step, 0 falls, in ≥ 2 of seeds 14 – 16):
- **MB (the AND recipe on the DR sag): not held, 0 of 3.**
- **MU (no AND term): not held, 0 of 3.**
- **MW (warm start from the sag-trained walk prec86): not held, 0 of 3**, and no more two-sided than MB (both zero).
- The extras agree (0 of 3).
- **What is new:** on the play plants the seed picked the side (R for some seeds, L for others, 11-10 – 11-13); on the sag plant
  all 12 seeds pick R. The R lift happens on a LEFT stance, which is the side the robot sags most (6.4 deg against 2.9), and
  the policy leans over the stance foot by 4.4 – 9.0 deg while R is up and shifts 0.57 – 0.72 × 62 mm. So the sag plant does
  make the policy shift and lean over its stance foot before a lift. It still never lifts the other foot.
- **Walking:** 11 of 12 still walk; the march costs nothing on the dir probes (fwd +0.32 – +0.90, back −0.73 – −0.90, side
  ±0.25 – 0.46, turns ±89 – 141 deg; MU s3 lost side L, dy 0.00). The steps5 shift on the weaker foot stays ≤ 0.57 and the
  single-stride R lift ≤ 2.4 cm: the walk has not moved either.
- **Distil gap** (card seed-passes, teacher → student): MB 21→25, 21→29, 30→33, 22→28; MU 26→36, 36→33, 30→19, 20→20; MW
  41→36, 37→39, 20→19, 36→37. Median +1.5, range −11 to +10. Not the limit.

**Ranking:** no march, walk or robot candidate. #259 has not passed (latest comment 11-17, the sag term). The robot is down.

**Stop and decide (rule 4): the march parks again (my choice, rule 0, pre-committed 11-18).** Eight nights on the march
(11-09 – 11-13, 11-18), 47 seeds, every one one-sided, no hardware-confirmed gain. Held note:
`queue/held/WHY-1119-sag-march-parked.txt`.

**What both parked lines share, and the one thing not yet tried.** Every reference so far (`_mimic_ref`, and the
`--w-feet-phase` swing targets) lifts the swing foot from the instant the clock crosses zero: `sw = clip(±sin(phase), 0)`. It
has **no double support at all**, so any weight shift must happen while the other foot is already rising. The sway reference
(`--mimic-sway`) leads the swing by 45 deg, so at lift-off it is at 71 % of its shift. The host stepper, which the robot does
walk on, is the opposite: shift fully over the stance foot with both feet down, dwell, then raise, move, lower. The 11-16
sway test showed that a bigger shift in a no-double-support reference is ignored. The policies' ~0.4 – 0.6 shift is what fits
in the time the reference gives them.

**Decision (rule 0, mine): build the stepper-shaped reference today and give it the night.** It is the stepper-gait reference
chosen on 11-18, built analytically from the stepper's shape rather than replayed from its logged goals. The logged goals carry
the robot's play trims (~11 deg of stance hip roll) and the 25 mm landing offset, which the sim plants do not have, so a
replay would teach the trims to a plant without the play. `--mimic-dwell D` (0 = today's reference, byte-identical):
- each half cycle keeps the swing foot DOWN for its first and last D/2: double support;
- the swing (lift, move, lower) runs in the middle 1 − D, with the same sin-shaped lift;
- with `--mimic-sway`, the torso crosses from one stance foot to the other in the middle half of the double-support band, then
  holds the full shift through the dwell and the whole swing (the lead is not used);
- the `--w-feet-phase` swing-height targets get the same dwell;
- the gait clock, the observation and the firmware are unchanged, so a student deploys exactly as today.

At an unchanged clock the dwell would make the swing faster, against the precision rule. So the arms slow the clock by
1 − D. `--gait-freq` has a 0.5 Hz floor, so D = 0.3 at `--gait-freq 0.5,0.55`. That keeps the parent's swing duration
(0.64 – 0.70 s against its 0.63 – 0.71) and adds 0.27 – 0.30 s of double support per step. **Built and on main the same morning
(151899e, no PR: the ledger push of `HEAD:main` from the planner worktree ran a 35-min pre-push gate, the feature was committed
in that worktree meanwhile, and the push shipped the new HEAD. Both pushes' gates passed on the feature code; the branch
train/mimic-dwell holds the same commit):** walker_env.dwell_swing / BimoMJXEnv._dwell_swing, parity R22 (`parity_test.py --mimic-dwell`: the profile and
the reference CPU vs MJX on 1440 phases, worst 7e-7 rad; airborne walk and march reward parity, worst 6e-8; the dwell is
live, 40-step reward 94.5 against 88.6 without), tests/test_mimic_dwell.py. The three recipes were parsed by train_mjx,
built and stepped on CPU, and pre-flight passed 24/24.

**Tonight (2026-11-19; queued, `--mimic-dwell` on main):** three arms × seeds
14/15/16 + a seed-17 extra each = 12 teacher + distil pairs, 300M, BRANCH=main, plant = the DR sag.

| arm | runs | parent | variable | hypothesis (D, ≥ 2 of 3) |
|---|---|---|---|---|
| DW | prec91_walk_sagdr_dw (+ _s1, _s2; _s3 extra) | GD prec86_walk_sagdr (no sway in its reference) | the stepper-shaped reference: `--mimic-dwell 0.3 --mimic-sway 0.075 --gait-freq 0.5,0.55` | steps5 0.3 robot shift ≥ 0.6 on both feet; WALKS; x1.5 no worse than the parent |
| DS | prec92_walk_sagdr_sw75 (+ …) | GD | `--mimic-sway 0.075` only (no dwell, the parent's clock): the control that separates the dwell from the shift | the shift does NOT reach 0.6 on both feet (as on the inset sole, 11-16); if it does, the sag plant, not the dwell, is the cause |
| DM | prec93_march_both_sagdr_dw (+ …) | MB prec88_march_both_sagdr | the stepper-shaped reference: `--mimic-dwell 0.3 --mimic-sway 0.075 --gait-freq 0.5,0.55` | march5 robot lifts BOTH feet ≥ 3 cm on every step, 0 falls |

**Pre-committed:** if neither DW nor DM holds, the clock-reference RL line is finished for both walk and march. The next step
is then the robot itself (repair, #297) and the #259 gate, not another reference variable. If the build is not on main by 21:00,
tonight runs extra seeds of GD (prec86_walk_sagdr from s6, the fallback) and the dwell arms move to tomorrow.

### Night of 2026-11-19 (evaluated 2026-11-20)

**The stepper-shaped reference (`--mimic-dwell`): neither the walk arm nor the march arm holds. As pre-committed on 11-19, the
clock-reference RL line is finished for walk and march.** No new reference variable goes on the queue until the robot is back
(#297: no hardware session since 11-16) or #259 names a plant. Tonight runs replicates only. Stride only; get-up stays parked.
Nothing in this entry needs Tom.

**The runner.** 11 teacher + distil pairs, all exit 0, on main (1ad5dbc, then dc0bf93 from 05:01), origin verified. Seed 14 of
each arm ran 21:44 – 23:53; the rest ran 23:53 – 05:43. The 40-min reserve installed on 11-19 worked: prec93 s3 was capped at 271M,
and its distil finished at 05:43 with no exit 4 and **no fixer runs**. DS s3 (seed 17) fitted only 131M of 300M (< 50 %), so it
stays queued and runs first tonight. Collection ran 05:43 – 05:58, with no STALE REFEREE.

**Merged / branched:** nothing bears on stride. Main gained only the power-lite firmware and BMS records, battery telemetry
(#109), the vision layer E bake-off (#316) and harness/pre-push plumbing (#329, #330, #333). No plant, env or grade changes, so
the comparisons stand. Open PRs #334, #325, #206 and #71 do not touch training.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag `sag_L=6.4,sag_R=2.9`), A (as trained), B (play) and C (play +
inset sole). Output is in `/tmp/plan1120/grade{A,B,C,D}.*`. The controls are the parents GD prec86_walk_sagdr and MB
prec88_march_both_sagdr, re-graded.

| student | steps5 0.3 robot shift L-up / R-up, D | same, C | steps5 lift L / R cm, D | WALKS | fwd / back / side L / side R, D | x1.5 falls, D |
|---|---|---|---|---|---|---|
| GD prec86_walk_sagdr (parent) | −0.57 / +0.39 | −0.21 / +0.32 | 2.9 / 3.1 | yes | +0.96 −0.80 +0.48 −0.42 | 0/8 |
| DW prec91_walk_sagdr_dw | **−0.64 / +0.73** | −0.39 / +0.27 | 3.1 / 2.4 | **no** | +0.65 −0.60 **−0.01** −0.22 | 6/8 |
| DW _s1 | −0.54 / +0.39 | −0.40 / +0.37 | 3.1 / 1.8 | yes | +0.58 −0.58 +0.21 −0.26 | 0/8 |
| DW _s2 | −0.57 / +0.54 | −0.19 / +0.31 | 2.9 / 2.8 | **no** | +0.63 −0.52 +0.26 −0.23 | 0/8 |
| DW _s3 (extra) | −0.53 / +0.65 | −0.18 / +0.36 | 3.2 / 2.2 | **no** | +0.50 −0.47 **+0.01** −0.18 | 0/8 |
| DS prec92_walk_sagdr_sw75 | −0.53 / +0.29 | −0.32 / +0.14 | 3.3 / 2.0 | yes | +0.49 −0.94 +0.39 −0.45 | 0/8 |
| DS _s1 | −0.44 / +0.53 | −0.28 / +0.20 | 2.7 / 2.4 | yes | +0.91 −0.75 +0.43 −0.32 | 4/8 |
| DS _s2 | −0.49 / +0.35 | −0.24 / +0.29 | 2.8 / 1.6 | yes | +0.75 −0.82 +0.38 −0.29 | 0/8 |
| MB prec88_march_both_sagdr (parent) | march5: R only (L 0.1 / R 4.9 cm) | | | yes | +0.87 −0.73 +0.38 −0.36 | 8/8 |
| DM prec93_march_both_sagdr_dw | march5: R only (L 0.1 / R 5.0), shift R-up 0.68 | | | no | +0.45 −0.61 +0.01 −0.08 | 8/8 |
| DM _s1 | R only (L 0.1 / R 5.9), 0.75 | | | no | +0.62 −0.45 −0.02 −0.02 | 0/8 |
| DM _s2 | R only (L −0.1 / R 5.4), 0.75 | | | no | +0.54 −0.64 −0.01 −0.30 | 0/8 |
| DM _s3 (extra) | R only (L 0.2 / R 8.3), 0.68 | | | no | +0.58 −0.61 −0.01 −0.26 | 8/8 |

Shifts and lifts are means over the 8 grade seeds. "WALKS" is grade.py's walk → stop dx2.5 ≥ 0.3 m. A matches D within 0.06
everywhere. B is like C: every shift ≤ 0.5 on the weaker foot.

**Hypotheses** (pre-committed: plant D, ≥ 2 of seeds 14 – 16):
- **DW: not held (1 of 3).** Only seed 14 reaches 0.6 on both feet. That seed does not walk, loses side L, and falls 6/8 at
  x1.5 (GD: 0/8). Seed 17 (extra) has R-up 0.65 but L-up 0.53. The dwell's slower clock (0.5 – 0.55 Hz) costs speed: fwd travel
  is +0.50 – +0.65 m against GD's +0.96, so 3 of 4 seeds fail the WALKS rule. Two of 4 seeds lose side L.
- **DS (the control): held, 3 of 3.** Sway alone does not reach 0.6 on the weaker foot (R-up 0.29 / 0.53 / 0.35), just as on the
  inset sole on 11-16. All three walk in all six directions.
- **DM: not held (0 of 4).** Every seed lifts R only, on a left stance, leaning 4.9 – 6.8 deg over it, the same as MB on 11-18.
  The dwell does not bring the left foot up, and it costs the walk: no DM seed walks, and all four lose side L.
- **What the dwell did:** it raised the shift over the control on D, by a median of 0.60 vs 0.35 on R-up and 0.56 vs 0.49 on
  L-up (seeds 14 – 17 vs 14 – 16). It was below the bar, and it did not carry to C (DW −0.18 to −0.40 / +0.27 – +0.37 vs DS
  −0.24 to −0.32 / +0.14 – +0.29: a small R-up gain only). That is the one open question, and tonight's replicates answer it
  (below).
- **Distil gap** (card seed-passes, teacher → student): DW 22→19, 18→22, 26→30, 21→20; DS 28→31, 29→35, 32→20; DM 21→17,
  21→23, 20→21, 28→18. The median is +0.5 and the range −12 to +6. The distil is not the limit.

**Ranking:** no march, walk or robot candidate. The walk pool on the sag plant stays GD (prec86_walk_sagdr, six seeds that walk
in six directions, x1.5 0/8 on D). #259 has not passed: its latest comment is still 11-11, and #297 (11-17) has no new plant
term. The robot is down.

**Stop and decide (rule 4; my choice, rule 0, pre-committed 11-19): the clock-reference RL line is finished.** It covered 11
nights of walk-shift and march references (sway sizes, lead, lift, march AND terms, mirror loss, play / inset-sole / sag plants,
and now a double-support dwell), with no hardware-confirmed gain. Seeds pick a side (play plants) or always R (sag plants). The
weaker foot's shift has not passed ~0.6 in ≥ 2 of 3 seeds on any plant. The next useful step needs the robot: the repair
(#297), then #259's gate and the sway ladder (#260) on hardware. Tom's direction since 11-11 is that hardware iteration leads.
So that is not an ask: the robot's return is already on his list.

**Tonight (2026-11-20): replicates only, no new variable.** Arms DW, DS and GD, unchanged recipes, BRANCH=main, the DR sag
plant, 300M + distil each, interleaved per seed (DW → DS → GD):
- DS seed 17 (left from last night) first;
- DW seeds 18 – 22 (prec91_walk_sagdr_dw_s4 – _s8);
- DS seeds 18 – 22 (prec92_walk_sagdr_sw75_s4 – _s8);
- GD seeds 20, 21 (prec86_walk_sagdr_s6, _s7).
That is 13 pairs, and the last (seed 22) may stay queued under the fit rule. Pre-flight passed 26/26.

**Pre-committed (replicates):** across seeds 14 – 21, if DW's median steps5 0.3 robot shift on D exceeds DS's by ≥ 0.10 on
BOTH feet, the dwell effect is real. That is a fact for whatever reference follows the robot's data, not a candidate. Otherwise
it was seed noise. Either way, no new reference variable is queued from it. GD at seeds 14 – 21 is the walk pool and the
control. Fallback: GD (`fallback.job`, seed 23; previous `fallback.job.prec91-20261120`).

### Night of 2026-11-20 (evaluated 2026-11-21)

**Replicates only, as planned. The dwell replicate test does not hold: over seeds 14 – 21 the dwell arm's median shift beats
the sway-only control by 0.10 on L-up and 0.01 on R-up, so the 11-19 R-up gain was seed noise. Tonight starts #263 (the full
vx / vy / wz command volume, on main since this morning) as a sim learnability test on the walk pool GD.** Stride only; get-up
stays parked. Nothing in this entry needs Tom: the robot is still down (#297, no hardware session since 11-16).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (825fa12 → 55a1a03 as main moved; origin verified before every
job). DS seed 17 ran first (left over from 11-19). GD s7 (seed 21) was capped at 185M of 300M by the fit rule. DW s8 (seed 22)
fitted 81M (< 50 %) and stayed queued, with DS s8 behind it. **No fixer runs.** Collection 05:57 – 06:12, no STALE REFEREE.

**Merged / branched.** Main gained #338 (64f7974: opt-in `--cmd-volume`, `--cmd-slew`, grade.py `COMPASS=1` probes; the default
path is bit-identical, so last night's runs and every comparison stand), 55a1a03 (a grade.py reload fix), the #144 PRs that took
the generated policy headers and plant data out of git (613b302, 9aae09d), and power-lite / vision records. Open PR #339 (opt-in
supply sag, #6) does not bear on stride tonight; not merged by me. **Harness fix:** after #144 the planner worktree has no
`build/policy/` and grade.py fails to import (this morning's first grading died on it). plan_morning.sh now runs `make policy
plant-data` in the worktree after the reset (committed to infra/night/ and installed in ~/code/robot-mjx/night/).

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag `sag_L=6.4,sag_R=2.9`), A (as trained), B (play) and C (play + inset
sole), `/tmp/plan1121/grade{A,B,C,D}.*`; seeds 14 – 17 from `/tmp/plan1120/`.

| student (seed) | steps5 0.3 robot shift L-up / R-up, D | same, C | WALKS | fwd / back / side L / side R (m), turn L / R (deg), D | x1.5 falls D / C |
|---|---|---|---|---|---|
| DS prec92_walk_sagdr_sw75_s3 (17) | −0.46 / +0.52 | −0.24 / +0.24 | yes | +0.80 **−0.14** +0.37 −0.34, +113 −82 | 0/8 / 1/8 |
| DW prec91_walk_sagdr_dw_s4 (18) | −0.59 / +0.53 | −0.44 / +0.33 | yes | +0.54 −0.59 +0.21 −0.31, +89 −112 | 0/8 / 7/8 |
| DW _s5 (19) | −0.59 / +0.77 | −0.35 / +0.38 | **no** | +0.68 −0.62 **+0.01 −0.01**, +108 −103 | 8/8 / 8/8 |
| DW _s6 (20) | −0.58 / +0.51 | −0.39 / +0.30 | yes | +0.63 −0.45 **−0.01** −0.31, +108 −81 | 0/8 / 1/8 |
| DW _s7 (21) | −0.44 / +0.52 | −0.22 / +0.13 | **no** | +0.57 −0.46 +0.10 −0.26, +97 −109 | 3/8 / 8/8 |
| DS _s4 (18) | −0.56 / +0.54 | −0.35 / +0.23 | yes | +0.87 −0.74 +0.41 −0.34, +130 −121 | 0/8 / 4/8 |
| DS _s5 (19) | −0.44 / +0.59 | −0.25 / +0.40 | yes | +0.88 −0.68 +0.44 −0.40, +124 −130 | 0/8 / 8/8 |
| DS _s6 (20) | −0.45 / +0.65 | −0.21 / +0.34 | yes | +0.62 −0.82 +0.40 −0.37, +119 −121 | 0/8 / 2/8 |
| DS _s7 (21) | −0.51 / +0.45 | −0.26 / +0.60 | yes | +0.84 −0.86 +0.32 −0.36, +110 −111 | 0/8 / 7/8 |
| GD prec86_walk_sagdr_s6 (20) | −0.60 / +0.61 | −0.29 / +0.33 | yes | +0.81 −0.82 +0.42 −0.34, +107 −122 | 1/8 / 6/8 |
| GD _s7 (21, 185M) | −0.52 / +0.48 | −0.39 / +0.31 | yes | +0.85 −0.88 +0.39 −0.32, +103 −98 | 4/8 / 8/8 |

Shifts are means over the 8 grade seeds. A matches D within 0.03 everywhere. On C every student's weaker-foot shift is ≤ 0.44.

**The replicate test** (pre-committed 11-20: over seeds 14 – 21, DW's median steps5 shift on D beats DS's by ≥ 0.10 on BOTH feet):
- DW medians L-up 0.575, R-up 0.535; DS medians L-up 0.475, R-up 0.525. Difference **+0.10 / +0.01: not held.** The 11-19
  R-up gain (0.60 vs 0.35 on seeds 14 – 17) was seed noise; seeds 18 – 21 reverse it (DS R-up 0.45 – 0.65).
- What the dwell does show across 8 seeds: it costs the walk. 5 of 8 DW seeds do not walk (s0, s2, s3 on 11-19; s5, s7 today),
  4 of 8 lose side L (|dy| ≤ 0.01) and a fifth nearly does (+0.10), and x1.5 on D is 0/8 on 5 of 8 DW seeds against 7 of 8 DS
  seeds. All 8 DS seeds walk, and 7 of 8 keep all six directions (s3 is weak backward, −0.14).
- No candidate. GD stays the walk pool on the sag plant (8 seeds, all walk in six directions).

**Distil gap** (card seed-passes of 160, teacher → student): DS s3 23→34, s4 24→34, s5 28→34, s6 29→30, s7 25→20; DW s4 27→26,
s5 20→22, s6 23→23, s7 18→22; GD s6 30→34, s7 18→24. Median +4, range −5 to +11. The distil is not the limit.

**Decision (rule 0, mine): start #263 tonight as a learnability test.** The stride line has no sim variable left: the
clock-reference line finished on 11-20, #259 names no plant, and the next stride step needs the robot (#297 repair, #259's gate,
#260's sway ladder). #338 put the command volume on main this morning. #263 gates a *deploy* on a walk that passes #259; it does
not stop us learning now whether the student can follow the volume at all, and that costs only GPU nights that would otherwise
run more replicates of a finished line. Milestone order (rule 1) is unchanged: nothing from these arms is a hardware candidate.
The leftover seed-22 replicates went to `queue/held/` (`WHY-1121-replicates-s8-closed.txt`).

**Control:** GD seeds 14 – 21 graded with `COMPASS=only` on D this morning (`/tmp/plan1121/compassD.*`): a probe holds for a student when it holds on >= 6 of 8 grade seeds. GD holds a median of **12 of 18** probes (seeds 14 – 21: 12, 9, 15, 11, 14, 8, 14, 12; seed-holds 78 – 124 of 144, median 107.5). It already walks most straight headings, diagonals included (F, L, BL, BR, R, F>L held by 7 – 8 of 8 seeds); it fails the turn combinations: FR + turn held by 1 of 8 seeds, F>BR 2, BR + turn 3, FL + turn and R + turn 4. That is where the volume has to show.

**Tonight (2026-11-21; queued, BRANCH=main, the DR sag plant, 300M + distil each, interleaved per seed VA → VH → VW):**

| arm | runs (seeds 14 / 15 / 16; 17 extra) | parent | variable | hypothesis |
|---|---|---|---|---|
| VA | prec94_walk_sagdr_vol (+ _s1, _s2; _s3) | GD prec86_walk_sagdr | `--cmd-volume 1.0` | compass holds rise; no cardinal direction lost |
| VH | prec95_walk_sagdr_vol50 (+ …) | GD | `--cmd-volume 0.5` | fewer compass holds than VA; dir probes and x1.5 at GD's level |
| VW | prec96_walk_sagdr_vol_i86 (+ …) | VA | warm start from GD's own sag-trained teacher (prec86_walk_sagdr) instead of prec16 | keeps GD's walk while adding the volume |

12 pairs; seed 17 may stay queued under the fit rule. Pre-flight passed 24/24.

**Pre-committed:** an arm holds if, on plant D with `COMPASS=1`, in ≥ 2 of seeds 14 – 16 the student holds ≥ 16 of the 18
compass probes (GD's median + 4) AND keeps all six dir probes AND WALKS AND x1.5 falls ≤ 2/8. If VA or VW holds, the next night
adds `--cmd-slew` on it (#266, one change per night). If none holds, #263 waits for the imitation reference's diagonal foot
placement (#263 "what remains") before another arm. Fallback unchanged: GD (`fallback.job`, seed 23).

### Night of 2026-11-21 (evaluated 2026-11-22)

**#263, night 1 (the command volume as a sim learnability test). No arm meets the pre-committed bar: VW passes on 1 of
seeds 14 – 16, VA and VH on 0. The volume still widens the follower: median compass probes held, seeds 14 – 16, are GD 12, VA 15,
VH 12, VW 16. Tonight, as pre-committed, the reference's foot placement (`--mimic-volume-ref`, #346) runs on VW, beside the
stand band (#345).** Stride only; get-up stays parked. Nothing here needs Tom: the robot is still down (#297).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (e20cb6b → d3584b2 as main moved; origin verified before every
job). VH s3 (seed 17) was capped at 190M of 300M. VW s3 (seed 17) fitted 82M (< 50 %) and stayed queued. **No fixer runs.**
Collection 05:57 – 06:11, no STALE REFEREE. The runner's `git` logged "commit e4b8a0a … exists in commit-graph but not in the
object database" after five jobs (harmless to the jobs: the tip was verified each time). The cause was stale reflog entries in
`~/code/robot-mjx` (a commit from 10-31 that gc had pruned). I expired reflog entries older than 14 days, rebuilt the
commit-graph and removed `.git/gc.log`. No ref or object was touched.

**Merged / branched.** Nothing by me. Main gained #345 (grade.py and sil_twin apply a run's `cmd_slew`; opt-in
`--cmd-stand-band`), #346 (opt-in `--mimic-volume-ref`), #339 (opt-in `--supply-sag-ohm`) and power-lite / vision records.
All are opt-in with bit-identity proofs, and none of last night's runs used a slew, so every comparison stands.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag), A (as trained) and C (play + inset sole), and with `COMPASS=only`
on D; `/tmp/plan1122/`. A matches D within 0.04 on every shift. A compass probe holds for a student when it holds on ≥ 6 of 8
grade seeds (18 probes). GD's numbers are this time yesterday's compass control (`/tmp/plan1121/compassD.*`).

| student (seed) | compass held / 18, D (seed-holds /144) | GD same seed | steps5 0.3 robot shift L-up / R-up, D | WALKS | fwd / back / side L / side R (m), turn L / R (deg), D | x1.5 falls D / C |
|---|---|---|---|---|---|---|
| VA prec94_walk_sagdr_vol (14) | 15 (117) | 12 (109) | −0.53 / +0.55 | yes | +0.75 −0.78 +0.35 −0.39, +90 −124 | 3/8 / 0/8 |
| VA _s1 (15) | 15 (125) | 9 (80) | −0.50 / +0.51 | yes | +0.76 −0.86 +0.40 −0.46, +120 −107 | **8/8** / 7/8 |
| VA _s2 (16) | 10 (87) | 15 (124) | −0.51 / +0.53 | yes | +0.78 −0.89 +0.47 −0.44, +98 −122 | 0/8 / 2/8 |
| VA _s3 (17, extra) | 16 (127) | 11 (94) | −0.54 / +0.27 | yes | +0.67 −0.87 +0.38 −0.36, +117 −134 | 0/8 / 0/8 |
| VH prec95_walk_sagdr_vol50 (14) | 11 (100) | 12 | −0.56 / +0.45 | yes | +0.77 −0.87 +0.43 −0.40, +96 −149 | 0/8 / 0/8 |
| VH _s1 (15) | 15 (129) | 9 | −0.56 / +0.49 | yes | +0.85 −0.87 (1 fall) +0.45 −0.44, +107 −106 | 0/8 / 1/8 |
| VH _s2 (16) | 12 (107) | 15 | −0.63 / +0.35 | yes | +0.93 −0.75 +0.30 −0.40, +116 −131 | **8/8** / 4/8 |
| VH _s3 (17, 190M, extra) | 12 (98) | 11 | −0.47 / +0.66 | yes | +0.87 −0.80 +0.35 −0.39, +100 −94 | 7/8 / 7/8 |
| VW prec96_walk_sagdr_vol_i86 (14) | 16 (129) | 12 | −0.75 / +0.29 | yes | +0.79 −0.73 +0.42 −0.57, +104 −127 | 5/8 / 1/8 |
| VW _s1 (15) | **17 (140)** | 9 | −0.57 / +0.18 | yes | +0.76 −0.70 +0.47 −0.47, +122 −131 | 0/8 / 8/8 |
| VW _s2 (16) | 13 (108) | 15 | −0.52 / +0.34 | yes | +0.70 −0.70 +0.45 −0.45, +102 −111 | 0/8 / 8/8 |

Every student keeps all six directions on D and WALKS. The probe no arm learns is **F>BR** (a heading change from forward to
back-right): failed by 9 of 11 students (GD: 7 of 8). The next most failed are the turn combinations (FR turn 5, FL turn 5,
F turn 4) and BL / BL turn on VA (3 of 4 VA seeds).

**The pre-committed test** (11-21: an arm holds if in ≥ 2 of seeds 14 – 16 its student holds ≥ 16 compass probes AND keeps six
dirs AND WALKS AND x1.5 ≤ 2/8 on D):
- VA 0 of 3 (15, 15 with x1.5 8/8, 10). VH 0 of 3 (11, 15, 12). VW 1 of 3 (s1: 17, x1.5 0/8; s0 has 16 but x1.5 5/8; s2 13).
  **Not held.** VA's seed 17 (extra) passes, which does not count.
- What does hold (≥ 2 of 3 seeds, paired with GD at the same seed): VW beats GD's compass count on 2 of 3 seeds (+4, +8, −2;
  seed-holds +20, +60, −16), VA on 2 of 3 (+3, +6, −5). VH does not (−1, +6, −3). So the full volume helps and half of it does
  not; the warm start from GD's own teacher (VW) is the best of the three, as hypothesised, but its seed spread is as wide as
  GD's.
- x1.5 on D: 4 of 11 students fall ≥ 5/8 (GD, where graded: 0/8 on seed 14, 1/8 and 4/8 on seeds 20, 21), so the volume may
  cost loop-gain margin on some seeds; the spread is too wide to say more. On C
  (play + inset sole) both VW s1 and s2 fall 8/8: the margin there is no better than GD's (6/8 and 8/8 on seeds 20, 21).
- Weight shift (D): VW's R-up shift is the weakest of the arms (+0.18 – +0.34 against GD's +0.39 – +0.61 on seeds 14, 20, 21). A ranking aid
  only (rule 2), but worth watching: the volume's lateral draws may be teaching a narrower sway.

**Distil gap** (card seed-passes of 160, teacher → student): VA 36→31, 31→30, 28→34, 21→26; VH 23→30, 25→27, 26→21, 20→22;
VW 36→31, 27→24, 28→34. Median +2, range −5 to +7. The distil is not the limit.

**Decision (rule 0, mine).** The 11-21 pre-commitment said that if no arm holds, #263 waits for the reference's foot placement
before another arm. That landed on main this morning (#346, 32dd462): the old reference lands the closing foot on, or across,
the other foot for lateral and diagonal draws from |vy| ≈ 0.04 m/s, which is the likely cause of the diagonal and turn-combo
misses. So tonight runs it on VW, the best parent. The stand band (#345) is a correctness fix the firmware will read, so it
gets its own arm on the same parent rather than riding along. VA and VH are closed: VA is VW's weaker sibling, and VH loses to
GD. This is the line's first night since GD, so rule 4's count does not bite (1 of 3).

**Tonight (2026-11-22; queued, BRANCH=main, VW's recipe, 300M + distil each, interleaved M1 → M2 per seed, most informative first):**

| arm | runs (seeds 14 / 15 / 16; 17, 18 extra) | parent | variable | hypothesis |
|---|---|---|---|---|
| M1 | prec97_walk_sagdr_vol_i86_vref (+ _s1, _s2; _s3, _s4) | VW | `--mimic-volume-ref` | the lateral / diagonal compass probes and F>BR hold on more seeds; no cardinal direction lost |
| M2 | prec98_walk_sagdr_vol_i86_band (+ …) | VW | `--cmd-stand-band 0.0005` | costs nothing: stand_10s, x1.5 and compass at VW's level |
| control | prec96_walk_sagdr_vol_i86_s3, _s4 (seeds 17, 18) | VW | none (extra seeds) | VW's spread for the extra seeds |

12 pairs; the last may stay queued under the fit rule. VW's leftover seed 17 (from last night's queue) was moved to
`queue/held/` and re-queued seventh under the same `--out`, so the two arms' counted seeds run first. Pre-flight passed 24/24.
`fallback.job` is now VW (seed 23); the old GD one is `fallback.job.prec86-20261122`.

**Pre-committed:** an arm holds if in ≥ 2 of seeds 14 – 16 the student meets last night's bar (≥ 16 of 18 compass probes on D,
six dir probes, WALKS, x1.5 ≤ 2/8 on D), i.e. it turns VW's 1 of 3 into ≥ 2 of 3. M2 also must not lose stand_10s (card) against
VW at the same seed. If M1 holds, the next night adds `--cmd-slew` on it (#266). If M1 does not hold but raises the lateral /
diagonal probes on ≥ 2 of 3 seeds, it stays in the recipe and the next variable is the turn (hip-yaw reference, #346 "what
remains"). If neither, the volume line pauses after one more night (rule 4).

### Night of 2026-11-22 (evaluated 2026-11-23)

**#263, night 2. Neither arm meets the pre-committed bar: M1 (`--mimic-volume-ref`) passes on 1 of seeds 14 – 16, the same as
its parent VW, and M2 (stand band) on 1 of 3. M1 holds the most compass probes yet (18 of 18 on two seeds) but its loop-gain
margin is seed-dependent (x1.5 on D 4/8 and 8/8 on the other two). Tonight is the volume line's third night (rule 4), and the
last one with new variables unless an arm meets the bar: the turn reference (`--mimic-turn-ref`) and the command slew
(`--cmd-slew`), each on M1.** Stride only; get-up stays parked. Nothing here needs Tom: the robot is still down (#297).

**The runner.** 11 teacher + distil pairs, all exit 0, on main 3891d6c (origin verified before every job). One fetch failed
at 01:35 (DNS: "Could not resolve host github.com"); the retry a minute later verified the tip, so no job ran stale. M1 s4
(seed 18) was capped at 245M of 300M. M2 s4 (seed 18) fitted 119M (< 50 %) and stayed queued; it goes to `queue/held/` today
(`WHY-1123-band-s4-closed.txt`), because the band test is closed. **No fixer runs.** Collection 05:47 – 06:01, no STALE REFEREE.

**Merged / branched.** Main did not move overnight. The 01:00 nightly-issues run built `--mimic-turn-ref` (#263's "the turn"
item) on local branch `sim/263-turn-ref` (record `docs/design-v6/2026-11-23-volume-reference-turn.md`, test
`tests/test_mimic_turn_ref.py`, parity R27). It never pushed: its log is empty and cron.log has no exit line, so it probably
lost the network at 01:35. The flag is opt-in, needs `--mimic-volume-ref`, and its record shows the default path is
bit-identical (17/17 arrays, CPU and MJX, on VW, M1 and M2). I pushed it through the pre-push gate and merged it, because
tonight's T arm needs it (PR #347, squash 7f4af51).

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag `sag_L=6.4,sag_R=2.9`), A (as trained), B (play) and C (play +
inset sole), and `COMPASS=only` on D; `/tmp/plan1123/`. A matches D within 0.02 on every shift. A compass probe is held when
>= 6 of 8 grade seeds hold it. VW seeds 14 – 16 are yesterday's numbers (`/tmp/plan1122/`, same grade code). "lat/diag" =
seed-holds over the 12 lateral and diagonal probes (FL, L, BL, BR, R, FR, each with and without a turn), of 96.

| student (seed) | compass held /18 (seed-holds /144), D | VW same seed | lat/diag M1 or M2 vs VW | F>BR /8 | steps5 shift L-up / R-up, D | WALKS | fwd / back / side L / side R (m), turn L / R (deg), D | x1.5 falls D / C |
|---|---|---|---|---|---|---|---|---|
| M1 prec97_walk_sagdr_vol_i86_vref (14) | 16 (127) | 16 (129) | 87 vs 86 | 0 | −0.50 / +0.37 | yes | +0.74 −0.85 +0.56 −0.45, +114 −128 | **4/8** / 3/8 |
| M1 _s1 (15) | **18 (140)** | 17 (140) | 94 vs 95 | 8 | −0.45 / +0.38 | yes | +0.75 −0.77 +0.51 −0.41, +127 −120 | 0/8 / 8/8 |
| M1 _s2 (16) | **18 (143)** | 13 (108) | 96 vs 72 | 7 | −0.47 / +0.17 | yes | +0.74 −0.85 +0.51 −0.45, +109 −107 | **8/8** / 8/8 |
| M1 _s3 (17, extra) | 13 (108) | 12 (102) | 76 vs 74 | 8 | −0.51 / +0.33 | **no** | +0.55 −0.93 +0.48 −0.51, +118 −100 | 1/8 / 0/8 |
| M1 _s4 (18, 245M, extra) | 12 (105) | 15 (126) | 81 vs 96 | 0 | −0.62 / +0.39 | yes | +0.77 −0.86 +0.48 −0.45, +97 −103 | 0/8 / 2/8 |
| M2 prec98_walk_sagdr_vol_i86_band (14) | 16 (129) | 16 | 81 vs 86 | 8 | −0.65 / +0.36 | yes | +0.71 −0.75 +0.51 −0.46, +126 −122 | 1/8 / 2/8 |
| M2 _s1 (15) | 15 (118) | 17 | 78 vs 95 | 4 | −0.46 / +0.42 | yes | +0.82 −0.51 +0.40 −0.55, +103 −107 | 0/8 / 6/8 |
| M2 _s2 (16) | 12 (97) | 13 | 54 vs 72 | 8 | −0.57 / +0.36 | yes | +0.85 −0.87 +0.24 −0.40, +108 −126 | 0/8 / 4/8 |
| M2 _s3 (17, extra) | 14 (118) | 12 | 78 vs 74 | 0 | −0.50 / +0.37 | yes | +0.71 −0.85 +0.46 −0.38, +118 −127 | **8/8** / 5/8 |
| VW prec96_walk_sagdr_vol_i86_s3 (17, control) | 12 (102) | – | 74 | 0 | −0.55 / +0.15 | yes | +0.60 (1 fall) −0.77 +0.38 −0.43, +115 −108 | 0/8 / 0/8 |
| VW _s4 (18, control) | 15 (126) | – | 96 | 2 | −0.42 / +0.67 | yes | +0.62 −0.87 (1 fall) +0.49 −0.53, +114 −106 | 0/8 / 3/8 |

Every student keeps all six directions on D; all walk except M1 seed 17. Card `stand_10s` is 8/8 on every student.

**The pre-committed test** (11-22: an arm holds if in >= 2 of seeds 14 – 16 its student holds >= 16 compass probes AND keeps
six dirs AND WALKS AND x1.5 <= 2/8 on D):
- **M1: 1 of 3** (s1: 18, x1.5 0/8). s0 has 16 but x1.5 4/8; s2 has 18 but x1.5 8/8. **Not held.**
- **M2: 1 of 3** (s0: 16, x1.5 1/8). s1 has 15, s2 has 12. **Not held.** Its own bar (stand_10s not lost) holds.
- The fallback clause (M1 raises the lateral / diagonal probes on >= 2 of 3 seeds) is **not met in substance**: lat/diag
  seed-holds against VW at the same seed are +1, −1, +24 (held probes 11 = 11, 12 = 12, 12 vs 9). One seed moves; two are
  ties at or near the ceiling. Seeds 17 and 18 (extras) give +2 and −15.
- What the five M1 seeds do show: median compass 16 (VW 15 over the same five seeds), and **F>BR held on 3 of 5 seeds** (VW
  0 of 5, at most 5/8). M2 also holds F>BR on 2 of 4 seeds, so that gain is not specific to the foot placement; the
  transition is seed-noisy. The turn combinations stay the most failed group: M1's turn-combo seed-holds against VW are
  +3, −3, +21, +7, −8 of 64.
- **The binding limit is x1.5 on D, not the compass.** Over seeds 14 – 18, 2 of 5 M1 students fall >= 4/8 at x1.5 (VW 1 of 5,
  M2 1 of 4). The arms that hold the most probes are not the ones with margin, and the bar needs both on one seed.
- M2 (`--cmd-stand-band 0.0005`) costs nothing beyond the seed spread: compass −0, −2, −1, +2 against VW at seeds 14 – 17,
  x1.5 no worse on the counted seeds. It is how the firmware reads the zero command on a volume run, so it joins the recipe
  when a deploy candidate is cut. It does not ride along on tonight's arms (one change per arm).
- Weight shift (D; a ranking aid only, rule 2): M1's R-up shift is +0.17 – +0.39, VW's +0.15 – +0.67. No change.

**Distil gap** (card seed-passes of 160, teacher → student): M1 25→30, 21→29, 18→34, 32→30, 29→32; M2 36→27, 30→29, 25→30,
30→29; VW s3 28→28, s4 30→24. Median 0, range −9 to +16. The distil is not the limit.

**Decision (rule 0 and rule 4, mine).** The volume line has run three nights (VA/VH/VW, M1/M2, tonight) with no
hardware-confirmed gain, so by rule 4 tonight is its last night of new variables unless an arm meets the bar. The 11-22
pre-commitment said "if neither, the volume line pauses after one more night". I use that night to test the two stated
causes still open on #263, both on M1 (the most compass probes, and both flags build on its reference):
- **T, the turn reference** (`--mimic-turn-ref`): the reference never yaws the body (finding 5 of the 11-22 foot-placement
  record), and the turn combinations are the most failed probes. This is #263's next listed item.
- **S, the command slew** (`--cmd-slew 0.5,0.4,1.5`, #266's rates): the 11-23 record shows every command change is a
  91 – 144 mm jump of the planted foot's target, and the slew is the remedy. It is also what the firmware runs on a
  slew-trained deploy (#266 "what remains"), and grade.py applies it to the compass and dir probes.
The M2 leftover (seed 18) is held. VW and M1 already have five graded seeds, so no new control trains tonight; tomorrow's
grading re-grades M1 at seeds 14 – 18 as the control.

**Tonight (2026-11-23; queued, BRANCH=main, M1's recipe, 300M + distil each, interleaved T → S per seed, most informative first):**

| arm | runs (seeds 14 / 15 / 16; 17 – 19 extra) | parent | variable | hypothesis |
|---|---|---|---|---|
| T | prec99_walk_sagdr_vol_i86_vref_turn (+ _s1 … _s5) | M1 | `--mimic-turn-ref` | the turn-combo probes hold on more seeds than M1 at the same seed; dir turn L / R closer to the command; no cardinal direction lost |
| S | prec100_walk_sagdr_vol_i86_vref_slew (+ …) | M1 | `--cmd-slew 0.5,0.4,1.5` | F>BR and F>L hold on every seed; x1.5 on D no worse than M1's; compass >= M1's at the same seed |

12 pairs; the last one or two may stay queued under the fit rule (about 10.5 pairs fit). Pre-flight passed 24/24.
`fallback.job` is now M1 (seed 23); the VW one is `fallback.job.prec96-20261123`.

**Pre-committed:** an arm holds if in >= 2 of seeds 14 – 16 its student meets the bar (>= 16 of 18 compass probes on D, six
dir probes, WALKS, x1.5 <= 2/8 on D). T also counts as a partial gain if its turn-combo seed-holds beat M1's at the same seed
on >= 2 of 3 seeds; S if F>BR is held on all 3 counted seeds with x1.5 no worse than M1's on >= 2. If an arm holds, the next
night combines it with the other's flag if that one showed its partial gain, else replicates it. **If neither holds, the
volume line pauses** (no new variables on it): the recipe keeps M1 + whatever partial gain held, and the next nights go to the
x1.5 margin on the volume recipe (the limit this table shows), which is a new line with its own count.

### Night of 2026-11-23 (evaluated 2026-11-24)

**#263, night 3: neither arm meets the pre-committed bar, and neither shows its partial gain. T (`--mimic-turn-ref`) passes
on 0 of seeds 14 – 16. It holds fewer turn combinations than M1 at every counted seed, and two of its counted seeds fall 8/8
at x1.5. S (`--cmd-slew 0.5,0.4,1.5`) passes on 1 of 3. Its x1.5 bit passes on D on 5 of 5 seeds, but its cut-off gain g\*
is 1.6 on four of them: no more margin than M1. As pre-committed, the volume line pauses with M1 as its recipe. Tonight is
night 1 of the x1.5 margin line on M1: three arms from the 11-24 diagnosis record.** Stride only; get-up stays parked.
Nothing here needs Tom: the robot is still down (#297).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (039182d → 1f21d3e as main moved; origin verified before every
job). T s5 (seed 19) was capped at 223M of 300M. S s5 (seed 19) fitted 104M (< 50 %) and stayed queued. It goes to
`queue/held/` today (`WHY-1124-slew-s5-held.txt`), because S is closed. **No fixer runs.** Collection 05:51 – 06:07, no STALE
REFEREE.

**Merged / branched.** Nothing by me. Main gained three items:
- #348 `--mimic-volume-cal` (opt-in; it calibrates the volume reference's stride travel to the command).
- #349 `--moving-lift` (opt-in, #297).
- The x1.5 margin diagnosis record (fce0fe2, `docs/design-v6/2026-11-24-volume-x15-margin.md`) and the 11-16 stance-tips
  record.

All are opt-in or records with default-path identity, and no run last night used them, so every comparison stands. grade.py
is unchanged since 11-23, so M1's grades in `/tmp/plan1123/` are the control at the same code.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag), A (as trained), B (play) and C (play + inset sole), plus
`COMPASS=only` on D; outputs in `/tmp/plan1124/`. I also ran a gain ladder at x1.6 and x1.75 on D
(`experiments/policy/x15-margin/run.sh`, 176 episodes, `/tmp/plan1124/ladder/`), because the record shows that x1.5 is one bit
per student. g\* is the lowest gain at which the student falls ≥ 4/8; M1's g\* comes from the record's ladder. A compass probe
is held when ≥ 6 of 8 grade seeds hold it. "turn-combo" counts seed-holds over the 8 compass probes that include a turn (of 64).
A matches D on x1.5 within one fall everywhere.

| student (seed) | compass held /18, D (seed-holds) | M1 same seed | turn-combo vs M1 | F>BR /8 | steps5 shift L-up / R-up, D | walk 0.3→stop dx2.5 (m) | fwd / back / side L / side R (m), turn L / R (deg), D | x1.5 falls D / C | g\* D (M1) |
|---|---|---|---|---|---|---|---|---|---|
| T prec99_…_vref_turn (14) | 10 (84) | 16 (127) | 24 vs 56 | 0 | −0.60 / +0.40 | 0.32 | +0.51 (1 fall) −0.74 +0.45 −0.46, +109 −134 | **8/8** / 0/8 | 1.5 (1.5) |
| T _s1 (15) | 15 (120) | 18 (140) | 48 vs 60 | 8 | −0.56 / +0.30 | 0.41 | +0.81 −0.77 +0.41 −0.52, +136 −131 | **8/8** / 2/8 | 1.5 (1.7) |
| T _s2 (16) | 14 (123) | 18 (143) | 52 vs 64 | 3 | −0.51 / +0.17 | 0.37 | +0.77 −0.60 +0.47 −0.46, +124 −141 | 0/8 / 8/8 | 1.75 (1.5) |
| T _s3 (17, extra) | 17 (140) | 13 (108) | 60 vs 43 | 8 | −0.36 / +0.32 | 0.31 | +0.63 −0.76 +0.53 −0.49, +113 −123 | 0/8 / 8/8 | > 1.75 (1.6) |
| T _s4 (18, extra) | 17 (139) | 12 (105) | 64 vs 44 | 8 | −0.58 / +0.40 | 0.40 | +0.77 −0.90 +0.48 −0.52, +133 −121 | 0/8 / 5/8 | 1.75 (1.7) |
| T _s5 (19, 223M, extra) | 13 (114) | – | 47 | 4 | −0.50 / +0.39 | 0.38 | +0.78 −0.90 +0.48 −0.47, +122 −109 | 0/8 / 8/8 | 1.75 |
| S prec100_…_vref_slew (14) | 17 (136) | 16 | 56 vs 56 | 8 | −0.42 / +0.37 | **0.29** | +0.54 −0.86 +0.50 −0.48, +98 −135 | 0/8 / 0/8 | 1.6 (1.5) |
| S _s1 (15) | 14 (117) | 18 | 51 vs 60 | 0 | −0.56 / +0.31 | **0.30** | +0.51 (1 fall) −0.92 +0.54 −0.48, +122 −137 | 0/8 / 4/8 | 1.6 (1.7) |
| S _s2 (16) | 17 (138) | 18 | 58 vs 64 | 8 | −0.50 / +0.60 | 0.40 | +0.89 −0.92 +0.46 −0.59, +99 −133 | 0/8 / 8/8 | 1.6 (1.5) |
| S _s3 (17, extra) | 16 (128) | 13 | 56 vs 43 | 1 | −0.45 / +0.30 | **0.28** | +0.39 (**4 falls**) −0.85 +0.47 −0.56, +109 −126 | 2/8 / 8/8 | 1.6 (1.6) |
| S _s4 (18, extra) | 15 (126) | 12 | 53 vs 44 | 1 | −0.51 / +0.45 | 0.40 | +0.91 −0.85 +0.48 −0.47, +111 −129 | 0/8 / 6/8 | 1.75 (1.7) |

Every student keeps all six directions on D. Every card has `stand_10s` 8/8. WALKS needs dx2.5 ≥ 0.3 m; the bold entries
fail it.

**The pre-committed test** (11-23: an arm holds if in ≥ 2 of seeds 14 – 16 its student holds ≥ 16 compass probes AND keeps six
dirs AND WALKS AND x1.5 ≤ 2/8 on D):
- **T: 0 of 3.** Its counted seeds hold 10, 15 and 14 compass probes; seeds 14 and 15 fall 8/8 at x1.5. **Partial gain (turn
  combos above M1 on ≥ 2 of 3): not met.** It is 32, 12 and 12 seed-holds below M1 on the counted seeds and +17 and +20 on
  the extras 17 and 18. Paired compass against M1 over seeds 14 – 18: −6, −3, −4, +4, +5. The turn reference makes the seed
  spread wider, not better. **Closed.**
- **S: 1 of 3** (s2: 17, x1.5 0/8, WALKS). s0 has 17 and x1.5 0/8 but walks 0.291 m. s1 has 14 and walks 0.296 m.
  **Partial gain (F>BR on all 3 and x1.5 no worse than M1 on ≥ 2): not met**, because F>BR is held on 2 of 3 seeds.
  - The WALKS misses are by 4 – 9 mm. The slew ramps 0 → 0.3 m/s over 0.6 s, which takes ~0.09 m off dx2.5 before the gait
    does anything. With that correction s0 would pass, and S would be 2 of 3.
  - I am **not** counting that, because the correction comes after the result.
  - Its forward travel is also weaker: dir fwd +0.54 and +0.51 at seeds 14 and 15, against M1's +0.74 and +0.75. Seed 17
    falls 4/8 on dir fwd. The ramp explains ~0.09 m of that, not 0.2 m.
  - The margin gain is one bit only. Every S seed passes x1.5 on D, but g\* is 1.6 on seeds 14 – 17 and 1.75 on 18. That is
    a narrower spread than M1's (1.5 – 1.7) with the same median. On C, S falls 0, 4, 8, 8 and 6 of 8 (M1: 3, 8, 8, 0, 2).
  - S is closed. The slew is still what the firmware will run on a slew-trained deploy (#266), and on this evidence it costs
    little, so it is a candidate for the deploy cut, not for the training recipe.
- Distil gap (card seed-passes of 160, teacher → student): T +6, +4, −9, +5, +3, +10; S 0, −2, +3, 0, +5. The median is +3. The
  distil is not the limit.
- Weight shift (D, a ranking aid only, rule 2): T's R-up shift is +0.17 – +0.40 and S's +0.30 – +0.60, against M1's +0.17 – +0.39.
  No change.

**Decision (rule 0 and rule 4, mine).**
- The volume line has had its three nights with no hardware-confirmed gain and no arm at the bar, so it **pauses**. No new
  variables go on it. M1 (`--mimic-volume-ref` on VW) stays the recipe.
- T and S are closed. `--mimic-volume-cal` (#348) is a volume-line variable and waits too.
- The margin line starts tonight (night 1 of 3 by rule 4). It runs the record's three ranked arms on M1, at M1's seeds:
  - **L1** `--loop-gain-range 1.0,1.6`: the only lever that has moved g\* (prec35).
  - **L2** `--loop-gain-range 1.0,1.3`: a smaller dose, which brackets L1.
  - **L3** `--w-stand-home 0.05`: a stand-gated pull onto home, against the slow yaw/scissor drift.
- I rebuilt the jobs once this morning. The first draft used S as the parent. I moved it back to M1, because S met the bar
  only with a correction made after the result and its g\* is no better.
- M1 already has five graded seeds and a ladder, so no control trains tonight. Its grades are the control.

**Tonight (2026-11-24; queued, BRANCH=main, M1's recipe = warm start prec86, 300M + distil each, interleaved L1 → L2 → L3 per
seed, most informative first):**

| arm | runs (seeds 14 / 15 / 16; 17 extra) | parent | variable | hypothesis |
|---|---|---|---|---|
| L1 | prec101_walk_sagdr_vol_i86_vref_lg16 (+ _s1, _s2; _s3) | M1 | `--loop-gain-range 1.0,1.6` | g\* ≥ 1.75 on ≥ 2 of 3 seeds; x1.5 ≤ 2/8 on D on 3 of 3 and on C on ≥ 2 of 3 |
| L2 | prec102_walk_sagdr_vol_i86_vref_lg13 (+ …) | M1 | `--loop-gain-range 1.0,1.3` | g\* ≥ 1.6 on 3 of 3 (so x1.5 passes on D on 3 of 3) at M1's compass and turn |
| L3 | prec103_walk_sagdr_vol_i86_vref_shome (+ …) | M1 | `--w-stand-home 0.05` | g\* ≥ 1.6 on ≥ 2 of 3 with compass ≥ M1's at the same seed |

The queue holds 12 pairs. About 10.5 fit, so some of the seed-17 extras may stay queued. They do not count toward the
criterion. Pre-flight passed 24/24. `fallback.job` stays M1 (seed 23).

**Pre-committed.** All on D unless stated. Grading is grade.py plus the ladder at x1.5 / 1.6 / 1.75 / 2.0. WALKS uses the plain
0.3 m, since no arm has a slew. An arm holds if its hypothesis is met on the seeds stated AND its cost guard holds: compass
≥ 16 on ≥ 2 of 3 seeds, all six dir probes with no dir fwd falls, WALKS, and dir turn L / R ≥ 90° (prec35 lost ~45 % of its
turn). For L2 the guard is tighter: compass within 1 probe and turn within 10 % of M1 at the same seed.
- **If L1 or L2 holds**, it is the recipe's margin term. Next night it gets the stand band (`--cmd-stand-band 0.0005`, M2's
  cost-free fix), and a deploy candidate is cut from it with a C-plant check.
- **If L1 holds the margin but fails the cost guard while L2 meets both**, L2 is the term.
- **If no arm moves g\* on ≥ 2 of 3 seeds**, the record's levers are spent. The next step is the record's untested guess, a
  longer stand in training (it needs code), and it is stated as a guess.

### Night of 2026-11-24 (evaluated 2026-11-25)

**#263 x1.5 margin line, night 1 of 3. The loop-gain DR moves the margin a long way, and the stand pull does not. L1
(`--loop-gain-range 1.0,1.6`) has g\* 2.0 on all four seeds (M1: 1.5 – 1.7) and is clean at x1.5 on D and C. L2 (1.0,1.3) has
g\* 1.75 – 2.0 and walks. Neither passes its cost guard at loop gain 1.0: L1 never sidesteps right, does not WALK and turns
less, and L2 loses 2 – 5 compass probes and 8 – 32 % of its turn on two of three seeds. A new probe changes the reading,
though: walking under the gain. At gain 1.5, M1 falls on all 56 walking and direction episodes on each of its three seeds,
L2 falls on 38 – 49, and L1 on 0 – 6.** Tonight is night 2. L1's margin is kept, and the arms try to keep side R. Stride
only; get-up stays parked. Nothing here needs Tom: the robot is still down (#297).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (d4c01c9 → 2b086c3 as main moved; origin was verified before
every job). L2 s3 (seed 17) was capped at 202M of 300M. L3 s3 (seed 17) fitted 90M (< 50 %) and stayed queued. It goes to
`queue/held/` today (`WHY-1125-shome-s3-held.txt`), because L3 is closed. **No fixer runs.** Collection ran 05:54 – 06:09, with
no STALE REFEREE.

**Merged / branched.** Nothing by me except this record and `experiments/policy/x15-margin/grade_gain.py` (below). Main gained:
- `--servo-thermal` (#350): opt-in. The nightly run advises using it as a grade term, not a training arm.
- The #259 Round 7 record (#354): the weight-shift snap is a ~115 ms control-loop stall. No plant term or default changed.
- The #297 tip re-read (#352).
- Power-lite docs.

None of these changes a default or grade.py, so every comparison stands. #259's latest item names no plant or grade change, so
there is no new grading plant.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on D (sag), A, B (play) and C (play + inset sole), plus `COMPASS=only` on
D. The ladder ran at x1.6 / 1.75 / 2.0 on D (`experiments/policy/x15-margin/run.sh`, 264 episodes). Outputs are in
`/tmp/plan1125/`. M1's rows are the 11-22/11-23 grades (`/tmp/plan1123/`, same grade code). A compass probe is held at >= 6/8.
**New: the walking probes under the loop gain.** These are the six dir probes plus `walk 0.3 -> stop`, at out_gain 1.3 and 1.5:
the x1.5 probe's own law, applied while walking (`grade_gain.py`, plant D, 56 episodes per student per gain). I added this
probe after reading the results, so no pre-committed criterion uses it. It is reported, and it shapes tonight's pre-commit.

| student (seed) | compass held /18 (seed-holds), D | M1 same seed | fwd / back / side L / side R (m), turn L / R (deg), D, gain 1.0 | walk dx2.5 (m) | x1.5 falls D / B / C | g\* D (M1) | walk+dir falls /56 at gain 1.3 / 1.5 | turn L / R at gain 1.3 |
|---|---|---|---|---|---|---|---|---|
| L1 prec101_…_vref_lg16 (14) | 11 (91) | 16 | +0.50 −0.61 +0.32 **−0.04**, +74 −38 | **0.26** | 0 / 0 / 0 | **2.0** (1.5) | 0 / 3 | +102 −65 |
| L1 _s1 (15) | 9 (72) | 18 | +0.53 −0.53 +0.30 **−0.05**, +54 −92 | **0.26** | 0 / 0 / 0 | **2.0** (1.7) | 0 / 6 | +101 −118 |
| L1 _s2 (16) | 9 (72) | 18 | +0.47 −0.48 +0.29 **−0.08**, +71 −82 | **0.25** | 0 / 0 / 0 | **2.0** (1.5) | 0 / 0 | +108 −65 |
| L1 _s3 (17, extra) | 6 (47) | 13 | +0.29 −0.60 +0.07 **−0.04**, +55 −59 | **0.20** | 0 / 0 / 0 | 2.0 (1.6) | 0 / 3 | +105 −104 |
| L2 prec102_…_vref_lg13 (14) | 17 (140) | 16 | +0.76 −0.56 +0.42 −0.39, +100 −93 | 0.35 | 0 / 2 / 2 | 1.75 (1.5) | 10 / 45 | +138 −101 |
| L2 _s1 (15) | 15 (120) | 18 | +0.61 −0.68 +0.29 −0.40, +86 −111 | 0.35 | 0 / 8 / 8 | 2.0 (1.7) | 3 / 49 | +112 −124 |
| L2 _s2 (16) | 13 (105) | 18 | +0.57 −0.73 +0.40 −0.10, +88 −97 | 0.30 | 0 / 3 / 1 | 2.0 (1.5) | 9 / 38 | +134 −112 |
| L2 _s3 (17, 202M, extra) | 15 (117) | 13 | +0.71 −0.74 +0.44 −0.38, +83 −97 | 0.34 | 0 / 0 / 0 | 1.75 (1.6) | 1 / 46 | +104 −110 |
| L3 prec103_…_vref_shome (14) | 18 (142) | 16 | +0.60 −0.69 +0.51 −0.50, +119 −106 | 0.33 | **8** / 1 / 0 | 1.5 (1.5) | 33 / 56 | +165 −41 |
| L3 _s1 (15) | 14 (115) | 18 | +0.61 −0.89 +0.49 −0.50, +130 −120 | 0.36 | **8** / 0 / 1 | 1.5 (1.7) | 40 / 56 | +116 −54 |
| L3 _s2 (16) | 17 (134) | 18 | +0.62 −0.80 +0.47 −0.44, +124 −131 | 0.38 | 0 / 1 / 1 | 1.75 (1.5) | 47 / 56 | +54 −51 |
| M1 prec97_…_vref (14 / 15 / 16, control) | 16 / 18 / 18 | – | as 11-22 | 0.45 / 0.38 / 0.38 | 4/3/3, 0/8/8, 8/7/8 | 1.5 / 1.7 / 1.5 | **49 / 56, 45 / 56, 27 / 56** | +102 −43, +187 −21, +85 −49 |

The ladder, falls at x1.6 / 1.75 / 2.0: L1 0/0/7, 0/0/8, 0/0/8, 0/1/8; L2 0/7/8, 0/0/8, 0/1/8, 0/8/8; L3 8/8/8, 8/8/8, 0/7/8.
No student falls on a dir probe at gain 1.0, and stand_10s is 8/8 on every card.

**The pre-committed test** (11-24):
- **L1: the margin hypothesis holds, and the cost guard fails.** g\* is 2.0 on 3 of 3 counted seeds (the bar was >= 1.75 on 2 of
  3). x1.5 is 0/8 on D and on C on 3 of 3. But:
  - compass is 11, 9 and 9 (the guard needs >= 16 on 2 of 3);
  - **dir side R is lost on every seed**: dy −0.04 to −0.08 m against an ideal of −0.60. Compass R, BR and FR are 0/8 on all
    four seeds, at gain 1.0, 1.3 and 1.5 alike;
  - it does not WALK (dx2.5 0.25 – 0.26 m);
  - turn L is +54 to +74°.
  **Not held.**
- **L2: the margin hypothesis holds, and its tight cost guard fails.** g\* is 1.75, 2.0 and 2.0, and x1.5 is 0/8 on D on 3 of 3.
  It walks on all four seeds and keeps all six directions (side R −0.10 on seed 16). But compass against M1 is +1, −3 and −5,
  and the guard was within 1. Turn against M1 is −13 / −27 %, −32 / −8 % and −20 / −9 %, and the guard was within 10 %. On the
  general guard (compass >= 16 and turn >= 90°) only seed 14 passes. **Not held.**
- **L3: g\* moved on 1 of 3** (1.5, 1.5, 1.75). It holds the most compass probes (18 / 14 / 17), but two seeds fall 8/8 at x1.5.
  **Closed.**
- The clause "no arm moves g\* → the levers are spent" does not apply: the loop-gain DR moves g\* with the dose.
- Distil gap (card seed-passes of 160, teacher → student): L1 +2, +1, +1, +1; L2 +1, −4, +6, +2; L3 −9, +3, 0. The distil is not
  the limit.
- Weight shift was not re-read. It is a ranking aid only (rule 2), and none of these arms targets it.

**What the walking-under-gain probe shows (a reading added after the result; it uses the same law as x1.5).**
- The gain-1.0 compass and dir probes reward a policy for a stroke sized for gain 1.0.
- M1, the recipe the volume line kept, holds 16 – 18 compass probes at gain 1.0. Under gain 1.3 it falls on 27 – 49 of 56
  walking episodes, and under 1.5 on all of them.
- L1's smaller turn and its non-WALK at gain 1.0 come back under the gain: at 1.3 it turns +101 to +108° on turn L, walks
  dx2.5 0.33 – 0.37 m and falls on 0 of 56; at 1.5 it falls on 0 – 6 of 56.
- The cost of the gain DR at gain 1.0 is mostly the stroke rescaling, not lost ability. **The exception is side R, which L1 loses
  at every gain.**
- The robot's 1.5x was measured on a stand (11-02, before the fast-servo config, power lite and the #297 stall finding). Whether
  it holds while walking is unmeasured.
- It can be estimated by day from the 11-16 flight records (commanded vs achieved goal amplitude while stepping), with no robot
  time. That is open work, not a question for Tom.

**Decision (rule 0 and rule 4, mine).** The margin line has run 1 night, and tonight is night 2. The loop-gain DR is the lever.
L1's dose gives the margin that survives walking at 1.5x, and its one hard loss is side R. Three arms, each against L1's recipe
and each changing one thing, aim to keep side R at L1's margin:
- **D1 `--loop-gain-range 1.0,1.45`** (prec104, parent M1): a dose between L2, which keeps side R and fails at 1.5x walking, and
  L1, which is the reverse.
- **W2 L1 warm-started from the L2 teacher at the same seed** (prec105, parent L1, `--init-from prec102_…_lg13{,_s1,_s2,_s3}`):
  the start already sidesteps right and has half the gain DR.
- **W1 L1 warm-started from the M1 teacher at the same seed** (prec106, parent L1, `--init-from prec97_…_vref{,_s1,_s2,_s3}`):
  the start has the full compass at gain 1, with no gain DR.
- W1 and W2 train 600M from prec86 in total, against L1's 300M. That is a confound of the warm start, and it is stated here.
- M1 and L1 / L2 are the controls, with four graded seeds each. No control trains tonight.
- `fallback.job` is now L2 (seed 23). The M1 one is `fallback.job.prec97-20261125`.

**Tonight (2026-11-25; queued, BRANCH=main, 300M + distil each, interleaved D1 → W2 → W1 per seed, seeds 14 – 16 counted, 17
extra):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| D1 | prec104_walk_sagdr_vol_i86_vref_lg145 (+ _s1, _s2; _s3) | M1 / L1 | `--loop-gain-range 1.0,1.45` | keeps side R, with walk+dir falls at gain 1.5 near L1's |
| W2 | prec105_walk_sagdr_vol_i86_vref_lg16_il2 (+ …) | L1 | `--init-from` L2's teacher, same seed | L1's margin, and side R from the start |
| W1 | prec106_walk_sagdr_vol_i86_vref_lg16_im1 (+ …) | L1 | `--init-from` M1's teacher, same seed | as W2, from a start with no gain DR |

12 pairs; about 10.5 fit, so the last seed-17 extras may stay queued (not counted). Pre-flight passed 24/24.

**Pre-committed** (plant D; grade.py + the ladder + `grade_gain.py` at 1.3 and 1.5). An arm holds if, in >= 2 of seeds 14 – 16,
its student meets all of these:
- (a) dir side R dy <= −0.25 m with 0 falls, at gain 1.0;
- (b) <= 8/56 falls on walk + dir at gain 1.5;
- (c) WALKS at gain 1.0 and 1.3;
- (d) x1.5 stand <= 2/8;
- (e) turn L / R >= 90° at gain 1.3;
- (f) compass >= 14 at gain 1.0.

(f) is two below the volume line's 16 because the gain-1.0 compass favours un-margined strokes (above). Under (a) – (f), L1
fails (a), (c) and (f), L2 fails (b), and M1 fails (b), (d) and (e).
- **If an arm holds:** it is the recipe's margin term. Next night it gets the stand band (`--cmd-stand-band 0.0005`), and a
  deploy candidate is cut from it, with a C-plant check and the gain probes.
- **If two hold:** the one with fewer falls at gain 1.5 wins.
- **If none holds:** night 3 tests a stated cause of the side-R loss. The guess is the asymmetric foot-off sag (L 6.4 vs
  R 2.9°): stepping right loads the left stance, which sags more, and the gain amplifies it. By day I will check that guess
  with L1 graded on a mirrored sag before using the night on it.

### Night of 2026-11-25 (evaluated 2026-11-26)

**#263 x1.5 margin line, night 2 of 3. None of the three arms holds. All three lose the sidestep right: dir side R reaches
<= −0.25 m on 1 of 9 counted seeds. That includes W2, which started from L2's teachers, and those teachers sidestep right. So a
loop-gain DR of 1.45 or more does not just fail to learn side R from prec86; it unlearns it.** All three keep the x1.5 stand
(0/8 on plants D, A, B and C, every seed). W1 is the cleanest under the gain while walking (1 – 2 of 56 falls at G 1.5). Nobody
reaches the compass bar (best 12). Tonight is night 3, the line's last unless its stated cause holds: the mirror loss on L2 and on
L1. Stride only; get-up stays parked. Nothing here needs Tom: the robot is still down (#297; the firmware fix is PR #355, not
flashed).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (66d8627 → b05aa88 as main moved; origin verified before every
job). D1 s3 (seed 17) was capped at 219M of 300M. W1 s3 (seed 17) fitted 100M (< 50 %) and stayed queued. It goes to
`queue/held/` today (`WHY-1126-prec106-s3-held.txt`) because W1 is closed. **No fixer runs.** The collector was still refereeing
the last teacher card (W2 seed 14) at 08:50. Every student card exists, and the grading below does not use the teacher cards.

**Merged / branched.** Nothing by me except this record. Main gained the day's #137 checks (`2026-11-26-x15-line-checks.md`:
not the sag; the loss is in L1's teachers; the left-lead habit), `walk_gain.py` and its record (walking, the robot's joint path
reads G ≈ 1.0 against plant D; bar 1.25, margin 1.5), `track_host --id-wiggle`/`--polls-in-ss` (#297, #259) and pre-push test
fixes. None of these changes a default, train_mjx or grade.py, so every comparison stands. #259's latest item names no new
plant or grade change.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8, on plants D (sag), A, B (play) and C (play + inset sole), plus
`COMPASS=only` on D, `grade_gain.py` at G 1.25, 1.3 and 1.5 on D, and the stand ladder at x1.6 / 1.75 / 2.0 on D. g\* is
defined as on 11-24: the first ladder gain with >= 4/8 falls, and 2.0 if none falls at 1.75. Outputs are in `/tmp/plan1126/`,
with the table script `tab.py`. Controls (L1, L2, M1) are the 11-24 grades (`/tmp/plan1125/`, same grade code).

| student (seed) | fwd / back / side L / **side R** (m), turn L / R (°), G 1.0 | WALKS (dx2.5, G 1.0) | compass held /18 (seed-holds) | x1.5 D/A/B/C | g\* | walk+dir falls /56 at G 1.25 / 1.3 / 1.5 | side R dy at G 1.25 | turn L / R at G 1.3 |
|---|---|---|---|---|---|---|---|---|
| D1 prec104_lg145 (14) | +0.58 −0.56 +0.32 **−0.34**, +81 −99 | yes (0.30) | 12 (96) | 0/0/0/0 | 1.75 | 0 / 0 / 10 | −0.40 | +128 −114 |
| D1 _s1 (15) | +0.56 −0.51 +0.32 **−0.06**, +79 −96 | no (0.29) | 8 (67) | 0/0/0/0 | 2.0 | 0 / 0 / 12 | −0.04 | +118 −107 |
| D1 _s2 (16) | +0.50 −0.51 +0.35 **−0.09**, +71 −96 | no (0.26) | 11 (86) | 0/0/0/0 | 1.75 | 0 / 3 / 20 | −0.10 | +100 −102 |
| D1 _s3 (17, 219M, extra) | +0.47 −0.52 +0.04 **−0.12**, +85 −92 | no (0.24) | 6 (51) | 0/0/0/0 | 2.0 | 6 / 8 / 8 | −0.27 | +125 −99 |
| W2 prec105_lg16_il2 (14) | +0.53 −0.56 +0.32 **−0.05**, +86 −64 | no (0.25) | 8 (66) | 0/0/0/0 | 2.0 | 7 / 7 / 4 | −0.05 | +120 −107 |
| W2 _s1 (15) | +0.41 −0.58 +0.24 **−0.11**, +62 −96 | no (0.25) | 10 (82) | 0/0/0/0 | 2.0 | 0 / 0 / 2 | −0.13 | +111 −98 |
| W2 _s2 (16) | +0.07 −0.69 +0.29 **−0.05**, +73 −46 | no (0.12) | 3 (27) | 0/0/0/0 | 2.0 | 8 / 6 / 11 | −0.06 | +111 −58 |
| W2 _s3 (17, extra) | +0.24 −0.51 +0.33 **−0.04**, +70 −41 | no (0.20) | 8 (63) | 0/0/0/0 | 2.0 | 3 / 6 / 7 | −0.02 | +106 −62 |
| W1 prec106_lg16_im1 (14) | +0.46 −0.54 +0.32 **−0.05**, +71 −98 | no (0.23) | 6 (50) | 0/0/0/0 | 2.0 | 0 / 0 / 2 | −0.02 | +109 −92 |
| W1 _s1 (15) | +0.47 −0.50 +0.23 **−0.22**, +69 −104 | no (0.29) | 9 (69) | 0/0/0/0 | 1.75 | 2 / 2 / 1 | −0.33 | +101 −116 |
| W1 _s2 (16) | +0.46 −0.59 +0.31 **−0.12**, +74 −68 | no (0.24) | 9 (77) | 0/0/0/0 | 2.0 | 0 / 0 / 2 | −0.16 | +116 −95 |
| L1 prec101_lg16 (14 / 15 / 16, control) | side R −0.04 / −0.05 / −0.08 | no | 11 / 9 / 9 | 0/0/0/0 | 2.0 ×3 | – / 0, 0, 0 / 3, 6, 0 | −0.03 / −0.04 / −0.04 | +102 −65, +101 −118, +108 −65 |
| L2 prec102_lg13 (14 / 15 / 16, control) | side R −0.39 / −0.40 / −0.10 | yes ×3 | 17 / 15 / 13 | 0/2/2, 0/8/8, 0/3/1 (D/B/C) | 1.75 / 2.0 / 2.0 | 0, 0, 2 / 10, 3, 9 / 45, 49, 38 | −0.41 / −0.42 / −0.13 | +138 −101, +112 −124, +134 −112 |

No student falls on a dir probe at G 1.0, and stand_10s is 8/8 on every card. Distil gap (card seed-passes of 160, teacher →
student): D1 +5, 0, −3, +1; W2 (s14 teacher card pending), 0, 0, +1; W1 −1, +2, +4. The distil is not the limit.

**The pre-committed test** (11-25; plant D; an arm holds if >= 2 of seeds 14 – 16 meet all of (a) – (f)):

| | (a) side R <= −0.25, 0 falls | (b) <= 8/56 at G 1.5 | (c) WALKS at G 1.0 and 1.3 | (d) x1.5 <= 2/8 | (e) turn >= 90° at G 1.3 | (f) compass >= 14 |
|---|---|---|---|---|---|---|
| D1 (dose 1.45) | 1 of 3 | 0 of 3 | 1 of 3 | 3 of 3 | 3 of 3 | 0 of 3 |
| W2 (L1 warm from L2) | 0 of 3 | 2 of 3 | 0 of 3 | 3 of 3 | 2 of 3 | 0 of 3 |
| W1 (L1 warm from M1) | 0 of 3 | 3 of 3 | 0 of 3 | 3 of 3 | 3 of 3 | 0 of 3 |

**None holds.** The pre-committed branch is "night 3 tests a stated cause of the side-R loss". The cause guessed on 11-25 (the
asymmetric foot-off sag) was ruled out by day: mirroring, removing or symmetrising the sag moves L1's side R by <= 0.05 m
(`2026-11-26-x15-line-checks.md` §1). The day's §4 names the remaining cause.

**What the night adds.**
- **The gain DR unlearns the sidestep right, it does not just miss it.** W2's teachers started from L2's, which step right at
  −0.39 / −0.40 / −0.10, and end at −0.05 / −0.11 / −0.05. W1 starts from M1 (−0.45 / −0.41 / −0.45) and ends at −0.05 /
  −0.22 / −0.12. Under a gain DR up to 1.6, both lose it in 300M steps.
- **The dose threshold sits between 1.3 and 1.45.** D1 (1.45) keeps side R on 1 of 4 seeds, L2 (1.3) on 3 of 4. D1 also
  falls more while walking under G 1.5 (10 – 20 of 56) than L1 (0 – 6), so it is not a useful midpoint.
- **Every arm is clean at G 1.25,** the bar the day's measurement supports. D1 0 / 0 / 0, W1 0 / 2 / 0, W2 7 / 0 / 8, where W2
  falls on `back` only. The G 1.5 differences are about margin, not the bar.
- **Every arm costs compass at G 1.0:** 3 – 12 held, against L2's 13 – 17 and M1's 16 – 18.

**Decision (rule 0 and rule 4, mine).** The margin line has run two nights (11-24, 11-25) and tonight is its third. It has shown:
- the loop-gain DR moves the x1.5 stand margin (g\* 1.75 – 2.0 on every dose, against M1's 1.5 – 1.7);
- any dose of 1.45 or more costs the sidestep right on most seeds, even from a start that has it;
- the robot's measured walking gain (joint path ≈ 1.0, bar 1.25) does not need more than L2's 1.3.

So I stop raising the dose. **L2 (`--loop-gain-range 1.0,1.3`) is the line's margin recipe from today:** clean at G 1.25 on
4/4 seeds, side R on 3/4, x1.5 0/8 on D on 4/4. Its open costs are side R on some seeds and compass at G 1.0. Tonight is the
one more night rule 4 allows, testing the stated cause from §4 of the day's checks: the lineage's left-lead sidestep habit,
which the gain DR exposes. Its fix is a symmetry term.
- **X2 = L2 + `--w-mirror-loss 1.0`** (prec107). This is the candidate arm: it should keep side R on every seed and win back
  compass.
- **X1 = L1 + `--w-mirror-loss 1.0`** (prec108). This is the falsifier: if the habit is the cause, the mirror loss restores side
  R even at dose 1.6.
- Both add `--num-evals 12`, which changes only the evaluation count; pre-flight refuses a mirror-loss job at 16 or more evals
  (fixer history on prec28 and prec71).
- Only two arms, because the night tests one stated cause. Seeds 17 – 19 are extra replicates (not counted). The mirror loss
  has a mixed record: it held on prec20 and prec33, and prec71's march went one-sided.
- From today walking probes are graded at G 1.25 as the bar and G 1.5 as the margin (the day's `walk_gain.py` record). This is
  pre-committed below, before tonight's results, unlike the 11-25 bar.
- `fallback.job` stays L2 (seed 23): it is the line's recipe.

**Tonight (2026-11-26; queued, BRANCH=main, 300M + distil each, interleaved X2 → X1 per seed; seeds 14 – 16 counted, 17 – 19
extra):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| X2 | prec107_walk_sagdr_vol_i86_vref_lg13_mir (+ _s1, _s2; _s3 – _s5) | L2 | `--w-mirror-loss 1.0` (+ `--num-evals 12`) | side R on every seed, compass back toward M1, G 1.25 still clean |
| X1 | prec108_walk_sagdr_vol_i86_vref_lg16_mir (+ …) | L1 | `--w-mirror-loss 1.0` (+ `--num-evals 12`) | the habit is the cause: side R comes back at L1's margin |

12 pairs; about 10.5 fit, so the last extras may stay queued. Pre-flight passed 24/24.

**Pre-committed** (plant D; grade.py, `COMPASS=only`, `grade_gain.py` at 1.25 and 1.5, the stand ladder). An arm holds if, in
>= 2 of seeds 14 – 16, its student meets all of these:
- (a) side R <= −0.25 m and side L >= +0.25 m, 0 falls, at G 1.0;
- (b) <= 4/56 walk + dir falls at G 1.25;
- (c) WALKS at G 1.0;
- (d) x1.5 stand <= 2/8 and g\* >= 1.75;
- (e) turn L / R >= 90° at G 1.25;
- (f) compass >= 14.

Report G 1.5 falls beside them as the margin. **Kill**, for either arm: side R >= −0.10 on 2 or more counted seeds.
- **If X2 holds:** it is the recipe. Next night it gets the stand band (`--cmd-stand-band 0.0005`) and a deploy candidate is cut,
  with the C-plant check and the gain probes, ready for when the robot is back (#297).
- **If only X1 holds:** the mirror loss is the fix. Next night it goes on L2's dose, which is X2's recipe, at more seeds.
- **If neither holds:** the margin line is parked at L2, with its side-R seed variance as a known cost. The next night goes to the
  milestone order (#261 march, then stride) on L2's recipe, not to more margin variables.

### Night of 2026-11-26 (evaluated 2026-11-27)

**#263 x1.5 margin line, night 3 of 3. The stated cause held: the mirror loss brings back the sidestep right on every seed of both
arms (dir side R −0.29 to −0.47 m on 11 of 11 students; −0.04 to −0.11 for L1, W1 and W2). Neither arm meets the pre-committed bar
on 2 of 3 counted seeds, though. X2 (L2 + mirror) misses WALKS by 0.01 m on seeds 14 and 16, and its g\* falls to 1.6 on seeds 15
and 16. X1 (L1 + mirror) keeps L1's margin, holds 0 walk + dir falls at G 1.25, and is better than L1 on every column, but it does not
WALK at G 1.0 and holds 12 – 14 compass probes. As pre-committed, the margin line is parked (rule 4: three nights, no hardware
gain).** I change one part of that branch, and say why below: the recipe it parks at is X2, not L2. Stride only; get-up stays
parked. Nothing here needs Tom: the robot is still down (#297; the firmware fix is PR #355, open, not flashed).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (13e12c9 → 0571d35 as main moved; origin verified before every
job). X2 s5 (seed 19) was capped at 162M of 300M. X1 s5 (seed 19) fitted 61M (< 50 %) and stayed queued. It goes to
`queue/held/` today (`WHY-1127-prec108-s5-held.txt`) because X1 is closed. **No fixer runs.**

**Two harness faults this morning, both fixed on main.**
- **The collector hung for 26 h, so this morning's collection never ran.** Yesterday's collector (started 11-26 05:52) spun at 100 %
  CPU on one teacher referee (`eval_precision.py --run-name robot_legs_prec105_…_il2 --render`) and held the collect lock. The
  06:02 and 07:15 collectors exited on the lock. The process could not be inspected (ptrace is blocked), so the cause of the spin is
  unknown. I killed it. The collector now runs every referee under `timeout` (`REFEREE_TIMEOUT_S`, default 3600 s; a normal
  referee + render is ~3.5 min), and a timeout goes to the fixer like any other failure (d0f3fc1). It was restarted at ~09:00 for
  the 22 runs of 11-26. W2 seed 14's teacher card is lost; the grading never used teacher cards.
- **grade.py had been reading the wrong checkout since 89e89a2 (11-27 01:02).** `rec.MAIN` took "this checkout if it holds
  hw_sessions/", and the planner worktree has a stray `hw_sessions/` (a tool's jsonl recordings). So every recording and every run in
  the main checkout disappeared. Every probe of every student, the control included, "fell" 8/8 with nan. That first grade is in
  `/tmp/plan1127/bad/`. `rec.MAIN` now prefers mira's main checkout when it holds `hw_sessions/` (this commit). The regrade below uses
  the fix. Any grade run in a worktree between 01:02 and this commit should be redone.

**Merged / branched.** Nothing else. Main gained the #259 / #297 records on right-stance snaps and left-hip trim compliance (records
and analysis tools only), plus the gate-path change above. None of them changes a default, train_mjx or the plant. #259's latest
item names no plant or grade change, so there is no new grading plant.

**Grading.** grade.py on main + the `rec.MAIN` fix, 8 seeds, SHAPE_HZ=8, on plants D (sag), A, B (play) and C (play + inset sole),
plus `COMPASS=only` on D, `grade_gain.py` at G 1.25 (the bar) and 1.5 (the margin) on D, and the stand ladder at x1.6 / 1.75 / 2.0
on D. g\* is as defined on 11-24. Outputs are in `/tmp/plan1127/`, with the table script `tab.py`. The L1 and L2 controls are the
11-24 grades (`/tmp/plan1125/`).

| student (seed) | fwd / back / side L / **side R** (m), turn L / R (°), G 1.0 | WALKS (dx2.5) | compass /18 (seed-holds) | x1.5 D/A/B/C | ladder 1.6/1.75/2.0 → g\* | walk+dir falls /56 at G 1.25 / 1.5 | turn L / R at G 1.25 |
|---|---|---|---|---|---|---|---|
| X2 prec107_lg13_mir (14) | +0.58 −0.60 +0.43 **−0.42**, +91 −98 | no (0.29) | 15 (123) | 0/0/0/0 | 0/8/8 → 1.75 | 0 / 48 | +116 −129 |
| X2 _s1 (15) | +0.68 −0.62 +0.38 **−0.39**, +65 −83 | yes (0.31) | 14 (118) | 0/0/0/0 | 8/8/8 → 1.6 | 5 (back) / 42 | +111 −116 |
| X2 _s2 (16) | +0.58 −0.65 +0.44 **−0.43**, +84 −92 | no (0.30) | 16 (128) | **6**/5/0/0 | 8/8/8 → 1.6 | 5 (back) / 47 | +124 −124 |
| X2 _s3 (17, extra) | +0.63 −0.64 +0.46 **−0.47**, +88 −99 | yes (0.32) | 17 (139) | 0/0/0/0 | 1/8/8 → 1.75 | 2 / 29 | +134 −119 |
| X2 _s4 (18, extra) | +0.48 −0.66 +0.44 **−0.43**, +77 −102 | no (0.29) | 15 (118) | 0/0/5/2 | 8/8/8 → 1.6 | 0 / 35 | +113 −144 |
| X2 _s5 (19, 162M, extra) | +0.65 −0.61 +0.36 **−0.38**, +91 −95 | yes (0.30) | 15 (123) | 0/0/1/1 | 8/8/8 → 1.6 | 3 / 53 | +124 −146 |
| X1 prec108_lg16_mir (14) | +0.56 −0.56 +0.31 **−0.35**, +73 −80 | no (0.26) | 13 (108) | 0/0/0/0 | 0/0/8 → 2.0 | 0 / 4 | +106 −110 |
| X1 _s1 (15) | +0.50 −0.59 +0.32 **−0.39**, +61 −81 | no (0.26) | 13 (100) | 0/0/0/0 | 0/0/8 → 2.0 | 0 / 0 | +106 −110 |
| X1 _s2 (16) | +0.37 −0.59 +0.30 **−0.29**, +60 −75 | no (0.20) | 14 (115) | 0/0/0/0 | 0/1/8 → 2.0 | 0 / 0 | +94 −105 |
| X1 _s3 (17, extra) | +0.47 −0.57 +0.32 **−0.37**, +69 −84 | no (0.24) | 12 (109) | 0/0/0/0 | 0/6/8 → 1.75 | 0 / 1 | +96 −109 |
| X1 _s4 (18, extra) | +0.48 −0.63 +0.37 **−0.36**, +57 −83 | no (0.27) | 13 (107) | 0/0/0/0 | 0/6/8 → 1.75 | 0 / 8 | +93 −117 |
| L2 prec102_lg13 (14 / 15 / 16, control) | side R −0.39 / −0.40 / −0.10 | yes ×3 | 17 / 15 / 13 | 0/0/0 on D | g\* 1.75 / 2.0 / 2.0 | 0, 0, 2 / 45, 49, 38 | – |
| L1 prec101_lg16 (14 / 15 / 16, control) | side R −0.04 / −0.05 / −0.08 | no ×3 | 11 / 9 / 9 | 0/0/0 on D | g\* 2.0 ×3 | 0, 0, 0 / 3, 6, 0 | – |

No student falls on a dir probe at G 1.0, and stand_10s is 8/8 on every card. Both arms stay 0 falls on side L and side R at G 1.25.
The stride probes are mixed across seeds, as they were for L1 and L2. On D, stride1 0.6 refit falls are 0 on 5 of 6 X2 students and
on 2 of 5 X1 students (X1 seeds 14, 16 and 18 fall 7 – 8 of 8).

**The pre-committed test** (11-26; plant D; an arm holds if >= 2 of seeds 14 – 16 meet all of (a) – (f)):

| | (a) side L/R, 0 falls | (b) <= 4/56 at G 1.25 | (c) WALKS at G 1.0 | (d) x1.5 <= 2/8 and g\* >= 1.75 | (e) turn >= 90° at G 1.25 | (f) compass >= 14 | seeds meeting all |
|---|---|---|---|---|---|---|---|
| X2 (L2 + mirror) | 3 of 3 | 1 of 3 | 1 of 3 | 1 of 3 | 3 of 3 | 3 of 3 | 0 (seed 14 misses only (c), 0.29 m) |
| X1 (L1 + mirror) | 3 of 3 | 3 of 3 | 0 of 3 | 3 of 3 | 3 of 3 | 1 of 3 | 0 |

**Kill** (side R >= −0.10 on 2 or more counted seeds): not triggered for either arm. **Neither holds.**

**What the night shows.**
- **The left-lead habit was the cause of the lost sidestep right.** With the mirror loss, side R is −0.29 to −0.47 on all 11 students,
  at dose 1.3 and at dose 1.6, and side L stays +0.30 to +0.46. The 11-25 finding ("a gain DR >= 1.45 unlearns side R") was about
  the lineage without the mirror loss.
- **On L1 the mirror loss costs nothing measured.** Side R −0.04 → −0.35, compass 9 – 11 → 13 – 14, g\* 2.0 on all three counted
  seeds, and 0 – 4 of 56 falls at G 1.5. Forward travel is unchanged (dx2.5 0.20 – 0.27). X1 is the cleanest student set under the
  gain so far.
- **On L2 the mirror loss buys side R and costs margin.** g\* is 1.6 on 4 of 6 seeds (L2: 1.75 – 2.0). There are 5 `back` falls at
  G 1.25 on seeds 15 and 16, and seed 16 falls at x1.5 on D (6/8). Compass is unchanged (14 – 17 against L2's 13 – 17).
- WALKS (dx2.5 >= 0.30 m at the 0.3 m/s walk command) is the bit both arms miss, by 0.01 – 0.10 m. The 4 s `dir fwd` travel is
  about the same in both (+0.37 to +0.68).

**Decision (rule 0 and rule 4, mine).** The margin line has run its three nights with no hardware-confirmed gain, so it is parked,
as pre-committed: no more dose or margin variables. The branch said "parked at L2, with its side-R seed variance as a known cost". I
change the recipe it parks at to **X2 = L2 + `--w-mirror-loss 1.0`**. A lost direction vetoes a stride candidate. The mirror loss
removes that variance (side R on 6/6 X2 seeds against 3/4 for L2), while g\* above the 1.5 bar is margin, not a veto. Its cost
(g\* 1.6 on 4/6 seeds, `back` falls at G 1.25 on 2/6) is written here as the recipe's known cost.

The branch's next step was the milestone order (#261 march, then stride). #261 is closed: the robot marches on the scripted gait
(#297). For stride, #259 has named no plant, so rule 2 makes any sim weight-transfer arm a ranking aid only. So tonight takes the
deploy-readiness step that every branch of the last three plans named for the line's recipe, the stand band, plus replicates that
size the candidate pool. That way a student is ready when the robot is back (#355 flashed; Tom's call).
- **B = X2 + `--cmd-stand-band 0.0005`** (prec109), at X2's seeds 14 – 16, so it is paired with graded X2 students (no control has to
  retrain).
- **R = X2 replicates**, seeds 20 – 22 (counted, for X2's spread) and 23 – 25 (extra).
- B seeds 17 – 19 are extras.
- `fallback.job` is now X2 (seed 31). The L2 one is `fallback.job.prec102-20261127`.
- **Today's best candidate in principle is X2 seed 18 (`robot_legs_prec107_…_lg13_mir_s4_s128r24`).** It has all six directions
  at G 1.0 and 1.25, 0/56 at G 1.25, x1.5 0/8 on D and 2/8 on C, compass 15, stride1 0.6 refit 0 falls on D and C, and walk dx
  0.42 at G 1.25 (0.29 at 1.0). It is an extra seed, so it is named, not cut.

**Tonight (2026-11-27; queued, BRANCH=main, 300M + distil each, interleaved B → R; pre-flight passed 24/24):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| B | prec109_walk_sagdr_vol_i86_vref_lg13_mir_band (+ _s1, _s2; _s3 – _s5) | X2, same seed | `--cmd-stand-band 0.0005` | a stiller zero-command stand at no cost to directions, compass, G 1.25 or x1.5 |
| R | prec107_walk_sagdr_vol_i86_vref_lg13_mir_s6 – _s8 (seeds 20 – 22; _s9 – _s11 extra) | X2 | none (seeds) | X2's spread on WALKS, g\* and G 1.25 `back` falls; candidate pool |

**Pre-committed** (plant D unless stated; grade.py, `COMPASS=only`, `grade_gain.py` at 1.25 and 1.5, the stand ladder):
- **B holds** if, on >= 2 of seeds 14 – 16, its student, against X2 at the same seed:
  - has stand_10s 8/8;
  - has stand goal jitter (`goal_rms_mean`, plant A) <= X2's;
  - costs nothing: side L/R |dy| >= 0.25 with 0 falls at G 1.0 and 1.25; compass >= X2 − 2; walk + dir falls at G 1.25 <= X2 + 2;
    x1.5 <= 2/8.
  If B holds, the band joins the recipe. If it does not, the recipe stays X2.
- **R**: X2 "walks" if >= 2 of seeds 20 – 22 WALK at G 1.0. Its margin cost holds if >= 2 of 3 have g\* 1.6. Both are reported
  with the spread.
- **Deploy candidate** (cut by day from every X2, R and B student; the robot is down, so this is only a branch and a record):
  - all six directions at G 1.0 and 1.25, |side| >= 0.25, 0 falls;
  - <= 2/56 walk + dir falls at G 1.25;
  - x1.5 <= 2/8 on D and on C;
  - compass >= 14;
  - stride1 0.6 refit 0 falls on D and C;
  - walk dx2.5 >= 0.30 m at G 1.0 or at G 1.25.
  If two qualify, the one with fewer falls at G 1.5 wins.

### Night of 2026-11-27 (evaluated 2026-11-28)

**Deploy-readiness of X2, night 1. The stand band (B) does NOT hold: its stand goal jitter is at or below X2's on 1 of 3 paired
seeds (15), and seed 15 also falls 5/8 at x1.5 on D. The recipe stays X2. The R replicates: X2 WALKS on 1 of seeds 20–22 (5 of 11
X2 seeds overall), so WALKS stays X2's weak column; its margin cost (g\* 1.6) shows on 0 of seeds 20–22 (6 of 11 overall), and seed
21 loses the sidestep right at G 1.0 (−0.10 m; 10 of 11 X2 seeds keep it). Five students meet the pre-committed deploy-candidate
bar; by its tie-break (fewest falls at G 1.5) the candidate is B seed 14, `robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24`
(15/56 at G 1.5).** A new grading plant from PR #358 (E, the left-side roll spring) shows that every X2 and B student loses
left-going motion there. Tonight tests training on that spring. Nothing here needs Tom: the robot is still down (#297, PR #355
open, not flashed).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (ea0ea76 → 400fe76 as #358 merged at 02:10; origin verified before
every job). B s5 (seed 19) was capped at 173M of 300M. X2 s11 (seed 25) fitted 69M (< 50 %) and stayed queued; it is moved to the
end of tonight (`queue/held/WHY-1127220023-prec107-s11-moved-to-end.txt`). **No fixer runs** overnight (yesterday's daytime fixer
runs on the EGL render crash are recorded on 11-27; the referee now renders on Mesa, PR #357, and the collection ran clean).

**Merged / branched.** Nothing by me. Main gained PR #358 (#6 gear compliance from the flight records): per-side
`--roll-series-k` keys and grade terms (`GRADE_ROLL_SERIES=L_hip=10.3,L_ankle=11.3`). It changes no default. Its record says the
left stance chain gives about twice as much as the right, and that in Round 8's replay of the 11-16 walks only the left pair
(L hip 10.3, L ankle 11.3 N m/rad, right rigid) keeps both sides' snaps. All of it was measured on the original left yoke (broken
11-16), so the values need re-measuring on the repaired robot. **I add it as grading plant E.** Rule 2 still applies: no #259 gate
has passed, so it is a ranking aid.

**Grading.** grade.py on main (400fe76), 8 seeds, SHAPE_HZ=8, on plants A, B, C, D (as on 11-27) and **E** =
`GRADE_ROLL_SERIES=L_hip=10.3,L_ankle=11.3` (no sag term), plus `COMPASS=only`, `grade_gain.py` at G 1.25 / 1.5 and the stand ladder
on D. X2 seeds 14–19 come from `/tmp/plan1127/`; tonight's E grade re-ran X2 seeds 14, 15, 16 and 18 as controls. Outputs, with
`tab.py` and `cand.py`, are in `/tmp/plan1128/`.

| student (seed) | fwd / back / side L / side R (m), turn L / R (°), D, G 1.0 | WALKS (dx2.5) | compass | x1.5 D/A/B/C | ladder 1.6/1.75/2.0 → g\* | G 1.25 / 1.5 falls /56 | stand jitter (A) | side L, turn L on **E** | x1.5 / stride1 0.6 on E |
|---|---|---|---|---|---|---|---|---|---|
| B band (14) | +0.58 −0.55 +0.39 −0.35, +88 −89 | no (0.29) | 17 | 0/0/0/0 | 3/8/8 → 1.6 | 0 / **15** | 0.0569 (X2 0.0465) | +0.23, +42 | 2 / 0 |
| B _s1 (15) | +0.68 −0.73 +0.50 −0.49, +76 −110 | yes (0.32) | 15 | **5**/5/4/0 | 8/8/8 → 1.6 | 0 / 40 | 0.0492 (X2 0.0625) | +0.47, +52 | 6 / 7 |
| B _s2 (16) | +0.58 −0.75 +0.42 −0.45, +68 −87 | yes (0.31) | 16 | 0/0/0/0 | 1/8/8 → 1.6 | 0 / 36 | 0.0605 (X2 0.0463) | +0.20, +59 | 2 / 0 |
| B _s3 (17, extra) | +0.53 −0.63 +0.48 −0.39, +94 −92 | no (0.29) | 14 | 2/2/8/8 | 8/8/8 → 1.6 | 0 / 28 | 0.0587 (X2 0.0439) | +0.21, +60 | 7 / 0 |
| B _s4 (18, extra) | +0.69 −0.60 +0.42 −0.47, +72 −111 | yes (0.32) | 15 | 0/0/8/8 | 8/8/8 → 1.6 | 5 (back) / 41 | 0.0624 (X2 0.0701) | +0.17, +53 | 8 / 0 |
| B _s5 (19, 173M, extra) | +0.36 −0.67 +0.34 −0.31, +86 −93 | yes (0.31) | 12 | 0/0/0/0 | 0/8/8 → 1.75 | 0 / 21 | 0.0574 (X2 0.0469) | +0.24, +81 | 0 / 4 |
| R X2 _s6 (20) | +0.65 −0.61 +0.38 −0.40, +91 −96 | yes (0.33) | 15 | 0/0/0/0 | 0/8/8 → 1.75 | 3 (back) / 45 | 0.0488 | +0.25, +75 | 0 / 2 |
| R X2 _s7 (21) | +0.53 −0.66 +0.34 **−0.10**, +79 −95 | no (0.26) | 14 | 0/0/0/0 | 0/8/8 → 1.75 | 0 / 39 | 0.0490 | −0.01, +59 | 0 / 8 |
| R X2 _s8 (22) | +0.50 −0.63 +0.36 −0.35, +87 −87 | no (0.28) | 14 | 0/0/0/0 | 0/8/8 → 1.75 | 0 / 22 | 0.0465 | +0.11, +70 | 0 / 0 |
| R X2 _s9 (23, extra) | +0.60 −0.77 +0.43 −0.50, +76 −105 | yes (0.31) | 15 | 0/0/0/0 | 8/8/8 → 1.6 | 0 / 33 | 0.0514 | +0.26, +73 | 0 / 0 |
| R X2 _s10 (24, extra) | +0.53 −0.68 +0.41 −0.38, +85 −98 | no (0.27) | 15 | 0/0/0/0 | 5/8/8 → 1.6 | 0 / 33 | 0.0465 | +0.30, +75 | 0 / 6 |
| *X2 controls on E (14 / 15 / 16 / 18)* | | | | | | | | +0.13 / +0.20 / +0.31 / +0.08; +68 / +54 / +67 / +63 | 7 / 5 / 0 / 4; 7 / 0 / 0 / 0 |

No student falls on a dir probe at G 1.0 on D or E. stand is 0 falls on every grade. The `stand jitter` column is `goal_rms_mean` on
plant A (B against X2 at the same seed).

**The pre-committed tests** (11-26 / 11-27):
- **B holds** if, on >= 2 of seeds 14–16, stand_10s 8/8, jitter <= X2, and no cost. Jitter: seed 14 worse, 15 better, 16 worse
  (1 of 3; extras: 1 of 3 better). Seed 15 also breaks the no-cost x1.5 <= 2/8 rule (5/8). **B does not hold. The recipe stays X2.**
- **R:** X2 WALKS on 1 of seeds 20–22 → not held (overall 5 of 11 X2 seeds). The g\* 1.6 cost on 0 of 3 → not held (overall 6 of 11).
- **Deploy candidates** (all six directions at G 1.0 and 1.25, <= 2/56 at G 1.25, x1.5 <= 2/8 on D and C, compass >= 14, stride1 0.6
  refit 0 on D and C, walk dx >= 0.30 at G 1.0 or 1.25): **X2 seed 18 (s4), X2 seed 22 (s8), X2 seed 23 (s9), B seed 14, B seed 16
  (s2)**. G 1.5 falls: 35, 22, 33, **15**, 36. **The candidate is B seed 14.** It was not cut to a deploy branch: the robot is down
  and the planner does not touch the deployed policy. It is named here for when #355 is flashed and Tom calls a session.
  On E it holds side L +0.23 and turn L +42°, x1.5 2/8. X2 seed 23 is the strongest on E (side L +0.26, 0 falls).

**What the night shows.**
- The stand band does not make the zero-command stand stiller in this plant's measure: jitter goes up on 4 of 6 paired seeds.
  Not pre-committed, and seen post hoc: **B has fewer walk + dir falls at G 1.5**: 15 / 40 / 36 / 28 / 41 / 21 against X2's 48 / 42 /
  47 / 29 / 35 / 53 at the same seeds (mean 30 vs 42), with 0 falls at G 1.25 on 5 of 6. Two of the five candidates are B students.
  Tonight's arm B′ tests it at fresh seeds.
- **Plant E (the left spring) takes away left-going motion.** On every X2 and B student, side L falls from +0.34 – +0.50 m (D) to
  −0.01 – +0.47, mostly +0.1 – +0.3, and turn L from 68 – 94° to 42 – 81°. x1.5 on E falls 4 – 8 of 8 on 5 of 15 students that hold
  0 – 2 on D. Right-going motion is barely touched (side R −0.09 to −0.47 on E). A soft left stance chain is what the plant adds, so the
  likely cause is that the policies lean on left-stance roll stiffness to push off to the left. The sag DR (D) does not train for it,
  because the sag is a release at lift-off, not a compliance under load.

**Decision (rule 0, mine).**
- The margin line stays parked (11-27). The deploy-readiness line had its first night. B is out of the recipe, as pre-committed.
- **Arm S (new line, night 1): X2 with the roll-chain model swapped**, `--footoff-sag L=3.2:9.6,R=1.45:4.35` → `--roll-series-k
  L_hip=8:14,L_ankle=8:20` (right rigid). The two flags are exclusive in the envs, so this is one variable: which model of the
  roll chain the policy trains on. The DR brackets the flight-record fit (hip 10.3, CI 8.9–12.3; ankle 11.3, CI 8.4–28.7, clipped at 20)
  and does not sit on E's exact values. Seeds 14–16 are counted, paired with graded X2 students; seeds 17–19 are extras.
- **Arm B′: the stand band at seeds 20–22** (counted), paired with today's R students; seeds 23–24 are extras. It tests the post-hoc
  G 1.5 observation.
- X2 seed 25 (s11) runs last as an extra for the candidate pool. 12 pairs, interleaved S → B′.
- `fallback.job` stays X2 (seed 31).

**Tonight (2026-11-28; queued, BRANCH=main, 300M + distil each; pre-flight passed 24/24):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| S | `prec110_walk_lser_vol_i86_vref_lg13_mir` (+ _s1, _s2; _s3–_s5 extra), seeds 14–16 (17–19) | X2, same seed | `--footoff-sag …` → `--roll-series-k L_hip=8:14,L_ankle=8:20` | side L / turn L come back on E at no cost on D |
| B′ | `prec109_…_mir_band_s6`–`_s8` (seeds 20–22; _s9, _s10 extra) | X2 (R), same seed | `--cmd-stand-band 0.0005` | fewer walk + dir falls at G 1.5, no cost at G 1.25 or in directions |
| (extra) | `prec107_…_mir_s11` (seed 25) | X2 | none | candidate pool |

**Pre-committed** (grade.py as today on A–E, compass, gain 1.25/1.5, ladder on D):
- **S holds** if, on >= 2 of seeds 14–16, against X2 at the same seed:
  - on E: side L dy >= +0.25 and turn L >= 60°, 0 dir falls, and x1.5 <= 2/8;
  - on D (no cost): all six directions with 0 falls and |side| >= 0.25 at G 1.0 and 1.25; x1.5 <= 2/8; walk + dir falls at G 1.25
    <= X2 + 2; compass >= X2 − 2.
  If S holds, the left spring becomes the recipe's roll-chain model, D stays a grading plant, and the values get re-measured when the
  robot is back (they come from the broken yoke). **Kill:** S loses a direction on D (|side| < 0.25 or a dir fall at G 1.0) on >= 2
  counted seeds. Then the spring cannot replace the sag. The next step would be a plant that has both, which needs the env's
  exclusivity lifted (daytime work).
- **B′ holds** (the band joins the recipe as a margin term) if, on >= 2 of seeds 20–22, against R at the same seed (G 1.5: 45 / 39 /
  22), its G 1.5 falls are <= X2 − 8, G 1.25 falls <= X2's, and it keeps all six directions at G 1.0 (seed 21's control has lost side R,
  so for seed 21 the direction rule is B′'s alone).
- The deploy-candidate rule is unchanged; tonight's students join the pool.

### Night of 2026-11-28 (evaluated 2026-11-29)

**Arm S (X2 trained on the left roll spring instead of the sag) does NOT hold. On plant E its side L is +0.20 / +0.21 / +0.29 m on the
counted seeds 14–16 (X2 +0.13 / +0.20 / +0.31), so it misses the +0.25 bar on 2 of 3. Seed 16 then falls 7/8 at x1.5 on E, so 0 of 3
seeds meet the bar. It is not killed: all six directions hold on D. It costs x1.5 on C and stride1. Parked after one night. B′ (the
stand band at seeds 20–22) does NOT hold either: G 1.5 falls 42 / 32 / 31 against X2's 45 / 39 / 22. The band is out for good.
No new deploy candidate. New finding: the most common deploy-candidate miss is a distillation gap, not a teacher gap.** Tonight
tests DART distillation on the existing teachers. Nothing here needs Tom: the robot is still down (#297; PR #355 waits on his
session).

**The runner.** 11 teacher + distil pairs, all exit 0, on main (f552cbe → b34f83e; origin verified before every job). S s5 (seed 19)
was capped at 158M of 300M. X2 s11 (seed 25) fitted 61M (< 50 %) and stayed queued for the second night; it is folded into tonight's
replicate block (below). **No fixer runs** (the last fixer entry is 11-27).

**Merged / branched.** Nothing by me. Main gained #359 (cleanup: two dead v5 sim scripts, stale cad/ references) and #361, the
closed-loop slope record (`docs/design-v6/2026-11-29-closed-loop-slope.md`, #259 / #297). #361 runs the firmware's stance trim in the
loop on the plant's roll. E gets only part of the robot's right-stance slope (+0.18 ± 0.15 against +0.48), and `grade` (D) gets
the same (+0.17), "so whatever the loop adds is not E's". Only the sag plant has the robot's coupling in the loop, and it tips falsely.
Its own words for grading and training: "nothing changes". So there is no new grading plant. It also weakens E as a training
target, and that weighs in parking S.

**Grading.** grade.py on main (b34f83e; grade.py unchanged since 400fe76), 8 seeds, SHAPE_HZ=8, plants A, B, C, D, E as on 11-28;
`COMPASS=only` on D; `grade_gain.py` at G 1.25 / 1.5 on D and **at G 1.25 on E (new)**; the stand ladder on D. The X2 controls
are the 11-27 / 11-28 grades, with the same grade.py and plants. Outputs, `tab.py` and the job generator `mkq.sh` are in `/tmp/plan1129/`.

| student (seed) | fwd / back / side L / side R (m), turn L / R (°), D, G 1.0 | same on **E** | WALKS (dx2.5) | compass | x1.5 D/A/B/C/E | stride1 0.6 refit D/C/E | G 1.25 / 1.5 falls (D) /56 | G 1.25 on E /56 | ladder 1.6/1.75/2.0 |
|---|---|---|---|---|---|---|---|---|---|
| S prec110_lser (14) | +0.57 −0.58 +0.43 −0.38, +55 −78 | +0.50 −0.52 **+0.20** −0.14, +54 −74 | yes (0.30) | 13 | 0/0/0/0/3 | 0/0/0 | 2 / 43 | 4 | 8/8/8 |
| S _s1 (15) | +0.59 −0.63 +0.33 −0.34, +77 −92 | +0.45 −0.61 **+0.21** −0.29, +75 −108 | yes (0.30) | 13 | 0/0/1/2/1 | 7/8/4 | 0 / 32 | 0 | 0/5/8 |
| S _s2 (16) | +0.57 −0.65 +0.31 −0.40, +71 −106 | +0.52 −0.60 +0.29 −0.32, +79 −106 | yes (0.31) | 13 | 0/0/3/4/**7** | 0/2/0 | 0 / 29 | 0 | 8/8/8 |
| S _s3 (17, extra) | +0.54 −0.64 +0.37 −0.40, +98 −82 | +0.45 −0.61 +0.23 −0.29, +82 −87 | no (0.27) | 17 | 6/3/5/4/8 | 8/2/0 | 1 / 36 | 4 | 8/8/8 |
| S _s4 (18, extra) | +0.63 −0.58 +0.33 −0.39, +82 −93 | +0.63 −0.55 +0.32 −0.27, +63 −90 | yes (0.31) | 15 | 0/0/8/8/1 | 1/0/5 | 0 / 53 | 0 | 8/8/8 |
| S _s5 (19, 158M, extra) | +0.55 −0.62 +0.31 −0.43, +57 −103 | +0.71 −0.53 +0.23 −0.17, +46 −87 | yes (0.38) | 13 | 0/0/1/6/6 | 2/2/5 | 1 / 43 | 4 | 5/8/8 |
| B′ band_s6 (20) | +0.56 −0.70 +0.47 −0.47, +92 −95 | +0.38 −0.64 +0.07 −0.42, +82 −88 | no (0.26) | 16 | 0/1/1/2/4 | 0/0/0 | 1 (back) / **42** | 1 | 1/8/8 |
| B′ band_s7 (21) | +0.71 −0.63 +0.45 −0.55, +74 −105 | +0.63 −0.55 +0.41 −0.36, +84 −92 | yes (0.34) | 16 | 0/0/0/0/1 | 0/0/0 | 4 (back) / **32** | 0 | 6/8/8 |
| B′ band_s8 (22) | +0.54 −0.65 +0.44 −0.52, +87 −94 | +0.51 −0.56 +0.34 −0.36, +64 −88 | no (0.28) | 14 | 0/0/0/0/0 | 5/7/5 | 0 / **31** | 0 | 8/8/8 |
| B′ band_s9 (23, extra) | +0.56 −0.63 +0.42 −0.41, +75 −92 | +0.48 −0.50 +0.21 −0.32, +37 −82 | no (0.28) | 16 | 0/0/0/0/0 | 0/4/0 | 0 / 43 | 0 | 1/8/8 |
| B′ band_s10 (24, extra) | +0.74 −0.76 +0.40 −0.44, +97 −98 | +0.63 −0.63 +0.28 −0.31, +68 −94 | yes (0.36) | 16 | 3/5/0/0/4 | 3/8/7 | 0 / 38 | 0 | 8/8/8 |
| *X2 controls (14 / 15 / 16)* | turn L +91 / +65 / +84 | side L +0.13 / +0.20 / +0.31, turn L +68 / +54 / +67 | – | 15 / 14 / 16 | x1.5 E 7 / 5 / 0 | 0/4/7, 0/0/0, 0/0/0 | 0, 5, 5 / 48, 42, 47 | – | 0/8/8, 8/8/8, 8/8/8 |
| *X2 controls (20 / 21 / 22)* | | side L +0.25 / −0.01 / +0.11 | – | 15 / 14 / 14 | x1.5 E 0 / 0 / 0 | 0/3/2, 8/8/8, 0/0/0 | 3, 0, 0 / 45, 39, 22 | – | 0/8/8 ×3 |

No student falls on a dir probe at G 1.0 on D or on E. stand is 0 falls on every grade. B′ stand jitter (`goal_rms_mean`, A) is
0.0669 / 0.0580 / 0.0557 against X2's 0.0488 / 0.0490 / 0.0465 at the same seeds. So the band raises jitter again, as on 11-27.

**The pre-committed tests** (11-28):
- **S holds** if, on >= 2 of seeds 14–16, E has side L >= +0.25, turn L >= 60°, 0 dir falls and x1.5 <= 2/8, and D shows no cost.
  Seed 14 misses everything on E (+0.20, 54°, x1.5 3/8). Seed 15 misses side L (+0.21). Seed 16 meets the directions and misses x1.5
  on E (7/8). That is **0 of 3. S does not hold.** No-cost on D also fails on seeds 14 and 16 (compass 13 against X2 15 / 16).
  **Kill** (a direction lost on D on >= 2 counted seeds): **not triggered**, because sides are +0.31 to +0.43 and −0.34 to −0.40,
  with 0 falls.
- **B′ holds** if, on >= 2 of seeds 20–22, G 1.5 falls <= X2 − 8 (needs 37 / 31 / 14), G 1.25 <= X2's and six directions at G 1.0.
  The G 1.5 falls are 42 / 32 / 31, so the G 1.5 rule meets on 0 of 3; seed 21 misses by one fall, and its G 1.25 is 4 against 0.
  **B′ does not hold.**
- **Deploy candidates:** none of tonight's 11 students qualify. Misses: S on compass, stride, x1.5 or dirs; B′ s6/s7 on `back`
  falls at G 1.25; B′ s8/s9 on stride. The pool stays X2 s4 / s8 / s9, B 14, B 16. **The candidate stays B seed 14.**

**What the night shows.**
- **Training on the left spring narrows E's spread and does not lift it.** Over all 6 S seeds, side L on E is +0.20 to +0.32
  (mean 0.25). Over 9 X2 seeds it is −0.01 to +0.31 (mean ≈ 0.18). Turn L on E is unchanged (46–82° against 54–75°). At G 1.25 the
  S students do move left on E (+0.30 to +0.49), so the left motion is there but weak at G 1.0. The cost: x1.5 on C 4–8/8 on 4 of
  6 S students, against 0–2 for X2, and stride1 0.6 refit falls on more seeds. Together with #361, which says E's in-loop behaviour
  is not the robot's mechanism, the spring is not worth a second night as a training model. E stays a grading plant (ranking aid).
- **The band's post-hoc G 1.5 gain does not replicate.** Over 11 paired seeds, B against X2 at G 1.5 is 15 / 40 / 36 / 28 / 41 / 21 /
  42 / 32 / 31 / 43 / 38 against 48 / 42 / 47 / 29 / 35 / 53 / 45 / 39 / 22 / 33 / 33. Pre-committed seeds 20–22 go 0 of 3.
- **NEW: the stride1 0.6 refit misses are a distillation gap.** This is the most common deploy-candidate miss: 16 of 28 X2 / B / S
  students fail it on D or C. I graded 15 teachers on `stride1 0.6 refit` (D and C), `x1.5` and `stride1 0.3 robot` (`teachD/C.json`).
  **All 10 X2 / B teachers I graded are 0/8 on D and on C.** Their students fall 3–16 of 16 on 7 of them: X2 seeds 14 (C 4), 17, 21; B seeds 15,
  17, 22, 24. The teachers' x1.5 is not better than the students': seeds 18, 15 and 17 have teacher x1.5 on D of 7 / 7 / 6. So the
  gap is specific to the stride onset: the one-cycle 0.6 m/s step, outside the trained 0.05–0.24 band. The teacher generalises to it
  and the (128,128) student does not. The legs line has never distilled with DART (`--act-noise`); the get-up line's deployable
  students were all `an3` (w12k / w19k_s128r24an3). Every distil so far has been the stock one (seed 0, noise 0, 24 rounds).

**Decision (rule 0 and rule 4, mine).**
- **S is parked** after one night: it missed on all three counted seeds, it costs x1.5 on C, and #361 removes its motivation.
  If the robot's re-measured roll chain (#271, the new left yoke) shows a left-side give, revisit it as a plant with both the sag and
  the spring, which needs the env's exclusivity lifted.
- **The band is out** (B 11-27 and B′ 11-28 both fail). The recipe stays **X2**.
- Rule 4 count: the deploy-readiness line on X2 has run 2 nights (11-27, 11-28) with no hardware gain possible (the robot is down).
  Tonight is its third night. It tests a stated cause, the distillation gap, which touches no teacher variable. After tonight the
  line stops adding variables until a robot session.
- **Tonight, arm DA = DART distillation.** Each existing X2 / B / B′ teacher is re-distilled with `--act-noise 0.3`. Everything
  else is the stock distil (seed 0, 24 rounds), so each DART student is paired with the stock student of the same teacher, and no
  teacher retrains. The 7 gap pairs are counted for the effect, and the other 15 pairs for the no-cost rule.
- **Arm DA6 = the dose:** `--act-noise 0.6` on the 7 gap pairs and on 3 candidates (X2 s4, X2 s8, B seed 14).
- **Arm R = X2 teacher replicates**, seeds 25–32 (s11–s18; s11 is last night's leftover). Each gets the stock student AND a DART-0.3
  student. These are extras for the candidate pool, not counted.
- Order: the 32 distils first (~3.5 min each, about 2 h), then the 8 replicate blocks (~50 min each). The last one may stay queued.
- `fallback.job` stays X2, renamed to seed 34 (`_s20`) so it cannot clash with tonight's s17 (the old one is
  `/tmp/plan1129/fallback.prev`).

**Tonight (2026-11-29; queued, BRANCH=main; 56 jobs = 32 distils + 8 × (teacher + 2 distils); pre-flight passed 56/56):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| DA | `<teacher>_s128r24an3` for X2 seeds 14–24, B 14–19, B′ 20–24 (22) | the stock `<teacher>_s128r24` | distil `--act-noise 0.3` | the student keeps the teacher's 0/8 on stride1 0.6 refit, at no cost |
| DA6 | `<teacher>_s128r24an6` on the 7 gap teachers + X2 s4, s8, B 14 (10) | the stock student | distil `--act-noise 0.6` | dose: more noise closes more of the gap; or costs directions/margin |
| R | `prec107_…_mir_s11`–`_s18` (seeds 25–32), each + `_s128r24` + `_s128r24an3` | X2 | none (seeds) | candidate pool; 8 more DART-vs-stock pairs (extra) |

**Pre-committed** (plants as today; grade.py on A–E, compass, gain 1.25 / 1.5 on D, the ladder on D):
- **DA holds** if both of these are true:
  - **Effect:** on >= 5 of the 7 gap pairs, the an3 student's `stride1 0.6 refit` falls on D + C total <= 2 of 16 (stock: 4, 3, 16,
    15, 6, 12, 11).
  - **No cost:** on >= 15 of the 22 pairs, the an3 student against its stock twin keeps all six directions at G 1.0 (|side| >= 0.25,
    0 falls), x1.5 on D and C each <= stock + 2, G 1.25 falls <= stock + 2, and compass >= stock − 2.
  If DA holds, every legs distil job carries `--act-noise 0.3` from tomorrow, and the deploy-candidate pool is re-cut from the
  an3 students. If the effect holds and the no-cost rule does not, the noise is a trade, and DA6 decides the dose. **Kill:** the
  effect holds on <= 2 of 7. Then the gap is not state coverage, and the next step is the student's capacity or command coverage.
- **DA6** reads as the dose. It "beats" an3 if it meets the effect on more gap pairs at the same no-cost count.
- The deploy-candidate rule is unchanged, and it now applies to stock and DART students alike.

### Night of 2026-11-29 (evaluated 2026-11-30)

**DART distillation is KILLED: every one of the 40 DART students (`an3` and `an6`) stops walking. The stride1 0.6 "gap" it was
meant to close was never a deployable command: the firmware clamps each link frame to the run's trained envelope, so a prec
policy on the robot sees at most vx 0.24 m/s. At 0.24 m/s, all 30 X2 / B stock students and all 30 of their teachers are 0/8 on
the refit stride, on D and on C. With that rule the deploy-candidate pool grows from 5 to 12 students. The candidate stays B seed
14; the runner-up is the new X2 seed 28 (`_s14`).** Nothing here needs the robot. The robot is down until the power board is fixed (#362).

**The runner.** 56 jobs, all exit 0, on main (19a8508 → 2cd3249; origin verified before every job). The 32 DART distils ran first,
then 8 X2 teacher blocks (s11–s18, seeds 25–32), each with a stock and an an3 student. s18 was capped at 161M of 300M. Nothing was left
queued. **No fixer runs** (the last fixer entry is 11-27).

**Merged / branched.** Main gained #374 (the opt-in mass-split plant, gate Round 9). Its record says "tonight's training does not
change". It changes grade.py's `shift_when_up` by 0.15–0.45, which is not a candidate criterion, so it adds no grading plant here. Main also gained
#375, #378, #376 (arm deploy, `asbuilt` arms at 2.8×; no legs effect), #368 / #371 (arms and power docs), and the get-up track
player (#84 step 1). I added **`stride1 0.24 refit`** to grade.py, on branch `grade/stride1-envelope` (PR on #137). It is the probe the firmware's
`clampToEnvelope` turns `stride1 0.6` into (`kVFwdMax` = `cmd_v_range[1]` = 0.24, `tools/gen_envelope.py`). grade.py itself does not
clamp. That is why `stride1 0.6` fed every prec policy a command 2.5× outside its band.

**Grading.** grade.py on main 2cd3249 (+ the new probe), 8 seeds, SHAPE_HZ=8: plant D (full SUB), C (`x1.5`, `stride1 0.6 refit`),
`COMPASS=only` on D. `stride1 0.24 refit` was run on D and C for all 30 teachers, 30 stock students, 30 an3 and 10 an6 students. G 1.25 on D
was run for the 8 new stock students, and G 1.5 on D for the 4 new candidates. Outputs, `pair.py`, `cand.py` and `mkq.sh` are in `/tmp/plan1130/`.

| | stock student (30) | an3 student (30) | an6 student (10) |
|---|---|---|---|
| dir side L / side R at G 1.0, D | +0.33 to +0.50 / −0.10 to −0.55 | **−0.00 to +0.09 / −0.03 to −0.08** | −0.02 to +0.03 / ≤ 0.06 |
| dir turn L at G 1.0, D | +65 to +98° | **−5 to +19°** | −27 to +2° |
| WALKS (dx2.5 ≥ 0.30, D) | 16 of 30 | **0 of 30** | 0 of 10 |
| stride1 0.24 refit D / C, falls | 0/0 on 30 of 30 | D 0 on 28 of 30, C 0 on 30 | 0/0 on 10 of 10 |
| distil val_mse, round 23 (X2 s12) | 0.00045 | 0.0063 | 0.0138 (X2 s0) |
| rollout falls per round (X2 s12) | ~450 | ~1400 | ~2300 |

**The pre-committed test** (11-29):
- **DA effect:** an3 `stride1 0.6 refit` D + C ≤ 2/16 on ≥ 5 of the 7 gap pairs. As written, it meets on 3 of 7 (X2 14, s3; B s3). But
  those three students do not walk (side ±0.05 m, dx2.5 0.08–0.12), and a student that passes by not walking does not count
  (the WALKS rule, 11-05). So it meets on **0 of 7**. **No cost:** 0 of 22 pairs (all lose directions). That triggers the **kill** (≤ 2 of 7).
- **DA6** (noise 0.6) is worse on every column.
- **R** (X2 seeds 25–32): stock students keep six directions on 8 of 8 at G 1.0 (side R −0.41 to −0.49). Compass is 13–17. x1.5 on D is 0/8 on 8 of 8 (C 8/8 on s17).
  G 1.25 falls are 0 on 5 of 8 (s13 4, s17 6, s18 5).

**Why DART failed here** (it worked for get-up): at noise 0.3 the noisy rollouts fall about 3× as often. The dataset fills with
recovery states, and the (128,128) student fits the teacher 14× worse (val_mse). What it keeps is the stand. Get-up is quasi-static
and tolerates the noise; a 0.75 Hz gait does not. I am not testing a smaller dose: the stride gap that motivated it is not a
deployable command (below), and the teachers' x1.5 is not better than their students' (11-28).

**What the night shows: the stride1 0.6 misses were a grading artefact, not a distillation gap.** The firmware clamps the link frame to
the trained envelope before the observation (firmware/README.md, "The operator command's path"). For a prec policy, `stride1 0.6`
on the robot is therefore a one-cycle 0.24 m/s stride. On that probe, all 30 teachers and all 30 stock students are 0/8 on D and on C. The 11-28 finding ("16 of 28 students miss") was out-of-envelope extrapolation of the student's command input,
where the (512,256,128) teacher happens to generalise.

**Deploy candidates, re-cut** (the 11-26 rule with `stride1 0.24 refit` D / C 0/8 in place of `stride1 0.6 refit`):

| student (seed) | x1.5 D/C | G 1.25 / 1.5 falls | compass | dx2.5 G1.0/1.25 | stride1 0.6 D/C (info) |
|---|---|---|---|---|---|
| **B 14** (`prec109_…_band`) | 0/0 | 0 / **15** | 17 | 0.29 / 0.37 | 0/0 |
| X2 28 (`prec107_…_s14`, new) | 0/0 | 0 / 18 | 16 | 0.33 / 0.41 | 0/0 |
| X2 22 (`_s8`) | 0/0 | 0 / 22 | 14 | 0.28 / 0.39 | 0/0 |
| X2 29 (`_s15`, new) | 0/0 | 0 / 22 | 14 | 0.29 / 0.38 | 3/0 |
| B 22 (`band_s8`, new under the rule) | 0/0 | 0 / 31 | 14 | 0.28 / 0.37 | 5/7 |
| X2 23, 24 (`_s9`, `_s10`) | 0/0 | 0 / 33 | 15 | 0.31 / 0.41, 0.27 / 0.34 | 0/0, 1/1 |
| X2 18 (`_s4`), 30 (`_s16`) | 0/2, 0/0 | 0 / 35 | 15 | 0.29 / 0.42, 0.27 / 0.31 | 0/0 |
| B 16 (`band_s2`) | 0/0 | 0 / 36 | 16 | 0.31 / 0.35 | 0/0 |
| X2 26 (`_s12`, new) | 0/0 | 0 / 41 | 17 | 0.35 / 0.40 | 0/0 |
| X2 14 (seed 14, new under the rule) | 0/0 | 0 / 48 | 15 | 0.29 / 0.31 | 0/4 |

That is 12 candidates (9 X2, 3 B) of 30 stock students. The other 18 miss on directions / G 1.25 (12), x1.5 (6), compass (4) or WALKS (1); some miss several.

**Decision (rule 0 and rule 4, mine).**
- **DART is killed** on the legs line, as pre-committed. Legs distils stay stock (noise 0, seed 0, 24 rounds).
- **The deploy-candidate rule now uses `stride1 0.24 refit`** (the firmware-clamped command). `stride1 0.6 refit` is still reported,
  as information only. This is a correction of the grader to the firmware, not a new variable.
- **The X2 line adds no variables** (rule 4: its 3 deploy-readiness nights are spent, and the robot is down, #362). Tonight is
  replicates only. The plan sizes how much the **distil seed alone** moves a candidate verdict, and it grows the pool.
- **Get-up stays parked** under Tom's 11-05 rule. #377 and #365 ask for get-up night slots, so I asked Tom on #137 whether the rule
  may lift while stride has no sim variable left.
- `fallback.job` stays X2, at seed 47 (`_s33`; the previous one is `/tmp/plan1130/fallback.prev`).

**Tonight (2026-11-30; queued, BRANCH=main; 32 jobs = 8 distils + 12 × (teacher + distil); pre-flight passed 32/32):**

| arm | runs | parent | variable | purpose |
|---|---|---|---|---|
| DS | `<teacher>_s128r24d1` for B 14, X2 28 / 22 / 29 / 26 (candidates) and X2 17 / 25, B 19 (near misses) | the stock `_s128r24` of the same teacher | none (distil `--seed 1`) | how often the distil seed alone flips a candidate verdict |
| R | `prec107_…_mir_s21`–`_s32` (seeds 35–46), each + `_s128r24` | X2 | none (seeds) | candidate pool, EXTRA; the last block may stay queued |

**Pre-committed:**
- **DS:** if the seed-1 student's candidate verdict differs from the seed-0 student's on ≥ 3 of the 8 teachers, the distil is a
  lottery. Then deploy selection distils each finalist teacher at least twice and takes the student that passes, and future replicate
  blocks carry two distils. If it differs on ≤ 1 of 8, one distil per teacher is enough. On 2 of 8, run one more distil seed
  on the same 8.
- **R:** no test. Each new stock student is graded on the candidate rule above and added to the pool.

### Night of 2026-11-30 (evaluated 2026-12-01)

**The distil seed alone flips the deploy-candidate verdict on 4 of 8 teachers. That is the pre-committed "lottery" branch: from
tonight every finalist teacher is distilled at least twice, and replicate blocks carry two distils. The flips are threshold noise
(1–4 of 8 falls on `dir back` / `dir fwd` at G 1.25, compass 13 against the bar 14). The X2 seeds 35–44 add 6 new candidates.
The candidate stays B seed 14 (seed-0 student, 15/56 at G 1.5).** Simulation only. The robot is down until the power board
arrives (#362, #371).

**The runner.** 28 jobs, all exit 0, on main 136f114 (origin verified before every job): 8 DS distils, then 10 X2 teacher + stock
distil blocks (s21–s30, seeds 35–44). s30 was capped at 247M of 300M. s31 did not fit (106M of 300M) and stayed queued with s32; I
moved both blocks to `queue/held/` and re-queued them under tonight's numbering with two distils each. **No fixer runs** (the last
fixer entry is 11-27). Nothing merged or branched this morning: main has had no stride-relevant change since #384 (no open PR bears
on stride; #383, #355, #360, #325 are firmware / host work for the robot's return).

**Grading.** grade.py on main 136f114, 8 seeds, SHAPE_HZ=8: plant D (full SUB + `stride1 0.24 refit`), C (`x1.5`, `stride1 0.24 /
0.6 refit`), `COMPASS=only` on D, G 1.25 and G 1.5 on D (walk + dir). I re-graded the 8 seed-0 students in the same pass: their
numbers reproduce yesterday's exactly (B 14 G 1.5 15, X2 28 18, X2 22 22, X2 29 22, X2 26 41), so the grader is deterministic and
the d0 / d1 differences below are the distil's. Outputs, `cand.py` and `mkq.sh` are in `/tmp/plan1201/`.

**DS: seed-0 vs seed-1 distil of the same teacher** (candidate rule of 11-29: six directions at G 1.0 and 1.25, G 1.25 ≤ 2 falls,
x1.5 D/C ≤ 2, compass ≥ 14, `stride1 0.24 refit` D/C 0, walk dx2.5 ≥ 0.30):

| teacher | d0 verdict (G 1.25 / G 1.5 falls, compass) | d1 verdict (G 1.25 / G 1.5 falls, compass) | flip |
|---|---|---|---|
| B 14 (`band`) | pass (0 / 15, 17) | miss: dir back 3/8 at G 1.25 (3 / 12, 17) | **yes** |
| X2 28 (`_s14`) | pass (0 / 18, 16) | miss: dir fwd 4/8 at G 1.25 (4 / 34, 15) | **yes** |
| X2 22 (`_s8`) | pass (0 / 22, 14) | miss: dir back 1/8, compass 13, dx2.5 0.29 (1 / 42, 13) | **yes** |
| X2 29 (`_s15`) | pass (0 / 22, 14) | pass (0 / 18, 15) | no |
| X2 26 (`_s12`) | pass (0 / 41, 17) | pass (0 / 36, 15) | no |
| X2 17 (`_s3`) | miss: dir back 2/8 at G 1.25 (2 / 29, 17) | **pass** (0 / 36, 18) | **yes** |
| X2 25 (`_s11`) | miss: compass 13 (0 / 28) | miss: compass 13, dir fwd 2/8 (2 / 22) | no |
| B 19 (`band_s5`) | miss: compass 12 (0 / 21) | miss: compass 12, dir back 4/8 (4 / 32) | no |

All 16 students: x1.5 D/C 0/0, `stride1 0.24 refit` D/C 0/0, six directions at G 1.0 with no falls. The G 1.5 tie-break moves by
3 to 20 falls of 56 between the two distils of one teacher (median 6.5). `stride1 0.6 refit` (information only) moves from 0/0 to 8/8
on X2 28.

**Verdict (pre-committed 11-29: ≥ 3 of 8 flips = the distil is a lottery).** 4 of 8. Every flip is a small fall count on one
dir probe at G 1.25 or a compass point, so the per-student rule sits inside the distillation's noise. Deploy selection now distils
each finalist teacher at least twice and takes the student that passes, and replicate blocks carry two distils.

**R (X2 seeds 35–44, stock students).** Six directions at G 1.0 on 10 of 10 (side R −0.38 to −0.49 m); compass 13–17; x1.5 D 0/8 on
10 of 10, C 0/8 on 9 (X2 38 3/8); `stride1 0.24 refit` D / C 0/0 on 10 of 10; G 1.25 0 falls on 8 of 10 (X2 35 4, X2 43 7; both on
dir back); G 1.5 17–52. **New candidates: 6 of 10**: X2 41 (`_s27`) 21, X2 42 (`_s28`) 29, X2 39 (`_s25`) 31, X2 44 (`_s30`, teacher capped at 247M) 32,
X2 37 (`_s23`) 34, X2 40 (`_s26`) 37. Misses: X2 35 and 43 (`_s21`, `_s29`: dir back at G 1.25), X2 36 (`_s22`: compass 13), X2 38 (`_s24`: x1.5 on C 3/8).

**Deploy candidates** (students that pass; the 7 pool members from 11-29 that have only a seed-0 distil are not re-listed and keep
their 11-29 numbers): B 14 d0 **15**; X2 29 d1 18 and d0 22 (**the only low-G 1.5 teacher with both students passing**); X2 28 d0 18;
X2 41 21; X2 22 d0 22; X2 42 29; X2 39 31; X2 44 32; X2 37 34; X2 26 d1 36 and d0 41; X2 17 d1 36; X2 40 37. Teachers with
at least one passing stock student: 19 of 40.

**Decision (rule 0 and rule 4, mine).**
- **The candidate stays B 14's seed-0 student** (`robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24`). The student is
  the artifact that gets flashed, and its grade is deterministic. But its sibling misses, and picking the best of many noisy students
  favours luck. So I name **X2 29 (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s15_s128r24d1`, 18)** as the runner-up:
  it is the only teacher in the low-G 1.5 group whose two distils both pass.
- **The X2 training line adds no variables** (rule 4; the robot is down). Tonight is the second distils and replicates.
- **Get-up stays parked.** Tom has not answered the 11-30 question on #137 (#377 / #365 night slots). I do not re-ask.
- `fallback.job` is X2 at seed 56 (`_s42`), with a note to distil it twice. The previous one is in `/tmp/plan1201/fallback.prev`.

**Tonight (2026-12-01; queued, BRANCH=main; 50 jobs = 17 distils + 11 × (teacher + 2 distils); pre-flight passed 50/50):**

| arm | runs | parent | variable | purpose |
|---|---|---|---|---|
| DS2 | `<teacher>_s128r24d1` for the 7 pool teachers with one distil (X2 14, 18, 23, 24, 30; B 16, 22), the 6 new candidates (X2 37, 39, 40, 41, 42, 44) and the 4 near misses (X2 35, 36, 38, 43) | the stock `_s128r24` of the same teacher | none (distil `--seed 1`) | every finalist distilled twice; a second sample of the flip rate |
| R | `prec107_…_mir_s31`–`_s41` (seeds 45–55), each + `_s128r24` + `_s128r24d1` | X2 | none (seeds) | candidate pool with two distils per teacher (EXTRA; the last block may stay queued) |

**Pre-committed:**
- **Flip rate**, over all teachers with two distils by tomorrow morning (the 8 above + 17 DS2 + the finished R blocks): if the two
  verdicts agree on **≥ 75 %**, the per-student rule stands and selection takes the best passing student of a twice-distilled teacher.
  If they agree on **< 75 %**, the rule is inside the distil noise. Then a teacher counts as a candidate only if **both** of its
  students pass, ranked by their mean G 1.5 falls. And the next night tests one distillation variable aimed at the variance:
  `--rounds 48` (24 now), two seeds each, on the same teachers.
- **R:** no test. Each new teacher is graded on the candidate rule with both students.

### Night of 2026-12-01 (evaluated 2026-12-02)

**Over 34 teachers that each have two 24-round distils, the two students' deploy verdicts agree on only 20 (59 %). That is below the
pre-committed 75 %, so a teacher now counts as a candidate only when BOTH of its students pass, ranked by their mean G 1.5 falls.
14 teachers pass that way. The candidate becomes X2 29 (`_s15`; students 22 / 18 of 56 at G 1.5). B 14 drops out because its seed-1
student misses. Tonight runs the pre-committed follow-up: `--rounds 48` distils, two seeds each, on the same 34 teachers.** Simulation
only. The robot is down until the power board arrives (#362, #371).

**The runner.** 44 jobs, all exit 0, on main 2e0b04c (origin verified before every job): the 17 DS2 distils, then 9 X2 blocks (s31–s39,
seeds 45–53), each with a seed-0 and a seed-1 distil. s39 was capped at 216M of 300M. s40 did not fit (82M < 50 %), so it stayed queued with
s41. I moved both blocks to `queue/held/` (WHY notes there) and re-queued them under tonight's numbering, after the test. **No fixer runs**
(the last fixer entry is 11-27). **Nothing merged or branched.** Since 136f114, main gained only the #371 power-board bench records and the 12-01
results card. No open PR bears on stride.

**Grading.** grade.py on main 2e0b04c, 8 seeds, SHAPE_HZ=8: plant D (full SUB), C (x1.5, `stride1 0.24 / 0.6 refit`), `COMPASS=only` on D,
G 1.25 and G 1.5 on D (walk + dir). That covers the 35 new students plus the seed-0 students of the 7 pool teachers that had only partial 11-29 grades.
No grader file has changed since 136f114, and those 7 reproduce their 11-29 numbers exactly (e.g. X2 18 x1.5 0/2, G 1.5 35; B 22 31).
So the 12-01 grades of the other 26 students are reused. Outputs, `cand.py` and `pairs.py` are in `/tmp/plan1202/`.

**The flip test** (the 11-29 candidate rule; 34 teachers = the 8 of 11-30 + the 17 DS2 + the 9 new blocks):

| | teachers |
|---|---|
| both students pass | **14** |
| one passes (flip) | **14**: 8 lose it on the seed-1 student, 6 gain it |
| neither passes | 6 (X2 25, 35, 38, 46, 48; B 19) |
| agreement | **20 / 34 = 59 %** (11-30's sample: 4 of 8 flips, 50 %) |

What a flip misses on: a dir probe at G 1.25 (1–7 falls of 56) in 9, x1.5 on D or C (3–6 of 8) in 4, compass 13 in 3 (some miss several).
**x1.5 flips too now** (X2 37 d1 5/0, X2 53 d0 5/3, B 16 d1 0/4, X2 18 d1 6/3), so the x1.5 margin is also inside the distil spread.
Every one of the 68 students keeps six directions at G 1.0 with no falls, is 0/0 on `stride1 0.24 refit` D/C, and walks.
**Their distil fit is the same:** final val_mse 0.00043–0.00054 on all 68. The students are not badly fitted. They differ by a few
falls of 56 on probes whose bar is ≤ 2 falls.

**Is it the grade or the distil? (checked this morning, CPU).** The G 1.25 bar allows no fall on any of the 48 dir episodes. With a
per-episode fall rate of 1–2 %, two students with the same true rate would disagree about 47 % of the time. So I re-graded all 68 students
at G 1.25 (walk + dir) with **16 seeds** (`/tmp/plan1202/gainD_1.25_16.*`, `an16.py`). Seeds 0–7 reproduce the 8-seed grades exactly
(0 mismatches). Comparing seeds 0–7 with seeds 8–15:
- **The same student** keeps its zero-fall verdict on 59 of 68. Its fall count moves by 0.44 on average. Students that fall do so on both halves:
  X2 43 d0 7 + 7, X2 45 d1 3 + 7, X2 51 d0 4 + 3, B 19 d1 4 + 3, X2 28 d1 4 + 2, X2 49 d0 2 + 3.
- **Two siblings** on the same seeds agree on 45 of 68, and their counts differ by 1.03 on average.
- **So the G 1.25 flips are real differences between the two students**, not the grade sampling a marginal rate. The distil seed gives
  students with different margins, and 8 seeds are enough to see them. That supports tonight's test of the distil itself. 16-seed
  grading would not remove these flips (the x1.5 and compass flips were not re-graded).
- 16 seeds, all 68: 50 students have 0 falls of 112, and 57 have ≤ 2.

**New X2 blocks (seeds 45–53).** Both students pass: X2 47 (`_s33`, 38 / 40), X2 50 (`_s36`, 45 / 22), X2 52 (`_s38`, 38 / 38). Flips: X2 45, 49,
51, 53. Neither: X2 46 (`_s32`: d0 side R −0.09 m), X2 48 (`_s34`: x1.5 D 8/8 on both students).

**Deploy candidates under the new rule** (both students pass; mean G 1.5 falls of 56, d0 / d1):

| teacher | mean | d0 / d1 | compass d0 / d1 |
|---|---|---|---|
| **X2 29** (`prec107_…_mir_s15`) | **20.0** | 22 / 18 | 14 / 15 |
| X2 42 (`_s28`) | 20.5 | 29 / 12 | 17 / 16 |
| X2 41 (`_s27`) | 27.5 | 21 / 34 | 16 / 17 |
| X2 39 (`_s25`) | 30.5 | 31 / 30 | 15 / 15 |
| X2 40 (`_s26`) | 31.0 | 37 / 25 | 16 / 15 |
| X2 50 (`_s36`) | 33.5 | 45 / 22 | 18 / 16 |
| X2 23 (`_s9`) | 34.5 | 33 / 36 | 15 / 18 |
| X2 44 (`_s30`), B 22 (`band_s8`) | 35.5 | 32 / 39, 31 / 40 | 15 / 15, 14 / 14 |
| X2 52 (`_s38`) | 38.0 | 38 / 38 | 17 / 18 |
| X2 26 (`_s12`), X2 30 (`_s16`) | 38.5 | 41 / 36, 35 / 42 | 17 / 15, 15 / 16 |
| X2 47 (`_s33`) | 39.0 | 38 / 40 | 18 / 17 |
| X2 14 (`mir`) | 45.0 | 48 / 42 | 15 / 16 |

**Decision (rule 0 and rule 4, mine).**
- **The candidate is X2 29's seed-1 student** (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s15_s128r24d1`, 18 of 56 at G 1.5).
  Of the two passing students of the best teacher, it has fewer G 1.5 falls. **The runner-up is X2 42** (`…_mir_s28_s128r24d1`, 12; mean 20.5).
  B 14 is out: its seed-1 student misses on dir back at G 1.25.
- **Tonight is the pre-committed variable**, D48: `--rounds 48` (the deployed recipe is 24), distil seeds 0 and 1, on all 34 teachers.
  That is 68 CMD jobs (`<teacher>_s128r48`, `_s128r48d1`), ordered both-pass teachers first (by mean G 1.5), then flips, then neither. The
  X2 s40 / s41 blocks follow. The X2 training line adds no variable (rule 4; the robot is down).
- Get-up stays parked under the 11-05 rule. Tom has not answered the 11-30 question on #137, and I do not re-ask it.
- `fallback.job` is unchanged (X2, seed 56, two distils).

**Tonight (2026-12-02; queued, BRANCH=main; 74 jobs = 68 D48 distils + 2 × (X2 teacher + 2 distils); pre-flight passed 74/74):**

| arm | runs | parent | variable | purpose |
|---|---|---|---|---|
| D48 | `<teacher>_s128r48` (`--seed 0`) and `_s128r48d1` (`--seed 1`) for the 34 two-distil teachers | the 24-round student of the same teacher and distil seed | `--rounds 48` | does longer DAgger shrink the distil-seed spread? |
| R | X2 `_s40`, `_s41` (seeds 54, 55), each + `_s128r24` + `_s128r24d1` | X2 | none (seeds) | candidate pool (extra; s41 may stay queued) |

A 48-round distil is estimated at ~6.5 min (24 rounds take ~2.5 min of training plus the referee; past round ~15 the dataset is
capped at 2M and a round is ~6 s). So the 68 distils take ~7.5 h. If they run slower, the R blocks stay queued and nothing in the
test is lost.

**Pre-committed (D48):**
- On the teachers whose two 48-round students both finish: if their verdicts agree on **≥ 75 %**, AND the 48-round students pass at least
  as often as the 24-round ones did on the same teachers (24-round: 42 of 68), the legs distil recipe becomes 48 rounds. Selection
  stays "both students pass".
- If they agree on **< 75 %**, more DAgger rounds do not shrink the spread. Selection then stays "both students pass", and the next
  distil variable aims at the student's capacity or data, not the round count (decided that morning). Grading with more seeds is not the lever: this
  morning's 16-seed check shows the G 1.25 flips are the students', not the grade's.
- Either way, report each 48-round student's G 1.5 falls next to its 24-round sibling's. If 48 rounds lowers the mean, that is a
  margin gain worth keeping even if the spread does not change.

### Night of 2026-12-02 (evaluated 2026-12-03)

**48 DAgger rounds do not shrink the distil-seed spread. The two 48-round students of a teacher agree on 22 of 34 deploy verdicts
(65 %, bar 75 %), and they pass 40 of 68 times (24 rounds: 42 of 68). Their margin is unchanged (mean G 1.5 falls 32.8 vs 32.3 of 56)
and their fit improves only slightly (mean val_mse 0.00048 → 0.00044). Pre-committed consequence: the round count is not the lever,
the legs distil stays at 24 rounds, and selection stays "both students pass". Tonight tests the student's capacity and data as two
arms on the same 34 teachers. With four students per teacher now, nine teachers pass on all four. The candidate stays X2 29's
seed-1 student, and X2 41 becomes the runner-up.** Simulation only. The robot is down until the power board arrives (#362, #371).

**The runner.** 71 jobs, all exit 0, on main a0d7928, with origin verified before every job: the 68 D48 distils (each ran all 48 rounds,
~300 s of training, ~6 min per job), then the X2 s40 block (seed 54) with two 24-round distils. s41 did not fit (137M of 300M < 50 %).
I moved its block to `queue/held/` (WHY note there) and re-queued it unchanged as 1203220137–139, after tonight's test. **No fixer runs**
(the last fixer entry is 11-27). **Nothing merged or branched.** Since 2e0b04c, main gained only the 12-02 ledger and results card. Open PRs
#383, #360, #355 and #325 are firmware and host work for the robot's return, and none of them bears on the sim stride.

**Grading.** grade.py on main a0d7928, 8 seeds, SHAPE_HZ=8: plant D (full SUB), C (x1.5, `stride1 0.24 / 0.6 refit`), `COMPASS=only` on D,
and G 1.25 / G 1.5 on D (walk + dir), for the 68 D48 students and the 2 X2 s40 students. The 24-round grades of 12-01 and 12-02 are
reused (no grader file changed since). Outputs, `cand.py`, `pairs48.py` and `mkq.py` are in `/tmp/plan1203/`.

**D48: 48 vs 24 rounds on the same 34 teachers** (the 11-29 candidate rule):

| | 24 rounds (12-02) | 48 rounds (tonight) |
|---|---|---|
| teachers whose two students agree | 20 / 34 (59 %) | **22 / 34 (65 %)** |
| students that pass | 42 / 68 | **40 / 68** |
| teachers with both students passing | 14 | 14 (9 the same) |
| mean G 1.5 falls (of 56) | 32.3 | 32.8 (31 students lower, 33 higher, 4 equal) |
| mean sibling gap in G 1.5 | 7.5 | 6.8 |
| mean final val_mse | 0.00048 | 0.00044 |

- All 68 48-round students keep six directions at G 1.0 with no falls and are 0/0 on `stride1 0.24 refit` (D and C).
- What the 28 misses miss on: a dir probe at G 1.25 (17, of which 9 also break the G 1.25 fall bar), compass 13 or 12 (12), x1.5 (6),
  walk dx (1).
- X2 53 (`_s39`): both 48-round students fall 8/8 at x1.5 on D (its 24-round students: 5/3 and 0/0).
- **The same distil seed at 24 and at 48 rounds gives the same verdict on only 42 of 68 students (62 %)**, which is no better than
  two siblings agree. For a teacher in the middle of the pool, a student's verdict is close to a coin toss at p ≈ 0.6.

**Verdict (pre-committed 12-02): below 75 %, so more DAgger rounds do not shrink the spread.** The legs distil stays at 24 rounds. The
48-round students do not lower G 1.5 either, so there is no margin gain to keep.

**Four students per teacher.** The 34 teachers now each have two 24-round and two 48-round students. Pass counts per teacher: 4/4 nine,
3/4 nine, 2/4 six, 1/4 seven, 0/4 three. Independent students at p = 0.59 would give about 4, 12, 12, 5 and 1. The excess at both ends
says teachers differ: some are easy to distil within the bar and some are hard. So the teacher's pass rate over several students is
the signal, and one student's verdict is not.

| teacher (4/4 pass) | mean G 1.5 of 4 | r24 d0 / d1, r48 d0 / d1 |
|---|---|---|
| **X2 29** (`_s15`) | **23.0** | 22 / 18, 23 / 29 |
| X2 41 (`_s27`) | 25.5 | 21 / 34, 20 / 27 |
| X2 40 (`_s26`) | 31.8 | 37 / 25, 31 / 34 |
| X2 52 (`_s38`) | 33.8 | 38 / 38, 24 / 35 |
| B 22 (`band_s8`) | 34.8 | 31 / 40, 27 / 41 |
| X2 23 (`_s9`) | 35.8 | 33 / 36, 33 / 41 |
| X2 26 (`_s12`) | 38.8 | 41 / 36, 42 / 36 |
| X2 47 (`_s33`) | 40.8 | 38 / 40, 40 / 45 |
| X2 14 (`mir`) | 43.0 | 48 / 42, 44 / 38 |

The 3/4 group includes the low-G 1.5 teachers X2 42 (`_s28`, mean 18.0: its r48 d0 student misses on dir back at G 1.25 and compass 13)
and B 14 (`band`, 18.0: its r24 d1 student misses on dir back at G 1.25).

**New X2 block (seed 54, `_s40`).** A flip: the seed-0 student misses on compass 13 (G 1.5 26); the seed-1 student passes (G 1.5 42).
Six directions, x1.5 0/0 and `stride1 0.24 refit` 0/0 on both.

**Decision (rule 0 and rule 4, mine).**
- **The candidate stays X2 29's seed-1 student** (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s15_s128r24d1`, 18 of 56 at G 1.5).
  The deploy artifact stays a 24-round student. X2 29 is the only teacher with all four students passing and a mean G 1.5 below 25.
- **The runner-up is X2 41** (`…_mir_s27_s128r24`, 21; mean of four 25.5). X2 42 drops out: one of its four students misses.
- **Selection from now on:** a teacher counts when every one of its distilled students passes the 11-29 rule (two at least), ranked by their
  mean G 1.5. This is the "both pass" rule applied to all the students we have, not a new bar.
- **Tonight: the two pre-committed directions as two arms, on the same 34 teachers, two distil seeds each.** Each arm has one variable
  against the stock 24-round student of the same teacher and seed:
  - **C256** (capacity): `--hidden 256,256`. The student has 2.8× the parameters (114k), and this is the width that the int8 `v6legs256`
    profile already deploys (docs/training.md §9). The SIL referee runs it in float (sil_net.cpp sizes its scratch from the net). A 24-round
    (256,256) distil takes ~2.5 min, like the (128,128) one (walk14_s256r24: 138 s).
  - **B4M** (data): `--buffer 4000000`. The FIFO now drops samples from round ~15 on (2M cap); 24 rounds collect ~3.1M samples, so a 4M
    buffer keeps every DAgger sample. Host RAM, not GPU memory (distill_student.py keeps the buffer in numpy).
  - Order: per teacher, C256 d0, d1, then B4M d0, d1. Teachers go in order of their four-student pass count, then mean G 1.5. If the night
    runs short, both arms lose the same teachers.
- The X2 training line adds no variable (rule 4; the robot is down). Get-up stays parked under the 11-05 rule. The 11-30 question
  (#377 / #365) is still open, and I do not re-ask it.
- `fallback.job` is unchanged (X2, seed 56, two distils).

**Tonight (2026-12-03; queued, BRANCH=main; 139 jobs = 136 test distils + the X2 s41 block; pre-flight passed 139/139):**

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| C256 | `<teacher>_s256r24` (`--seed 0`), `_s256r24d1` (`--seed 1`) for the 34 teachers | the stock `_s128r24` / `_s128r24d1` of the same teacher | `--hidden 256,256` | the two students agree on ≥ 75 % of teachers |
| B4M | `<teacher>_s128r24b4`, `_s128r24b4d1` | the same | `--buffer 4000000` | the same |
| R | X2 `_s41` (seed 55) + `_s128r24` + `_s128r24d1` | X2 | none (seed) | candidate pool (extra; may stay queued) |

At ~3–3.5 min per distil job the 136 take ~7.3 h, so the s41 block ends around 06:15.

**Pre-committed (C256 and B4M, each on its own):**
- **An arm wins** if its two students agree on **≥ 75 %** of the teachers where both finished AND it passes at least as often as the 24-round
  stock students on the same teachers (42 of 68). Each student's G 1.5 is reported next to its stock sibling's.
- **If C256 wins**, the next step is the deploy path, not more distils: grade its best both-pass students as int8 (the q8 GPTQ export, SIL
  with the compiled-in net). A float (256,256) pass does not make it a hardware candidate until its int8 build passes the same rule.
  The (128,128) candidate stays until then.
- **If B4M wins**, the legs distil recipe takes `--buffer 4000000` (no deploy change).
- **If both win**, the one with the higher pass count is adopted, and the next night combines them on the same teachers.
- **If neither wins**, the spread is a property of the teacher, not of the distil recipe. I stop testing distil variables. Selection
  stays "every student passes, at least two", and the remaining nights while the robot is down go to more X2 seeds, each distilled three
  times, so that each teacher's pass rate is measured.

### Night of 2026-12-03 (evaluated 2026-12-04)

**Neither distil variable wins. A (256,256) student (C256) brings the two distil seeds of a teacher into agreement on 25 of 34 deploy
verdicts (74 %, bar 75 %) but passes only 35 of 68 times (stock 24-round students on the same teachers: 42). A 4M buffer (B4M) agrees on
19 of 34 (56 %) and passes 37 of 68. Pre-committed consequence: the spread is a property of the teacher, not of the distil recipe. I stop
testing distil variables; the remaining nights while the robot is down go to more X2 seeds, each distilled three times. With eight
students on each of the 34 teachers, four pass on all eight. X2 41 is one of them and becomes the candidate; X2 29 (7 of 8: one 4M-buffer
student falls once on `stride1 0.24 refit`, plant C) becomes the runner-up.** Simulation only. The robot is down until the power board
arrives (#362, #371).

**The runner.** 136 jobs, all finished, on main f876dc8, origin verified before every job: per teacher C256 d0, d1, B4M d0, d1, in the
order of 12-03. The X2 s41 block did not fit (37.6M of 300M < 50 %) and stays queued (1203220137–139) for tonight. **No fixer runs.**
**Nothing merged or branched:** since a0d7928 main gained only the 12-03 ledger/results card, a cam_relay preset and a Pi design note; no
grader, plant or training file changed. Open PRs #383, #360, #355, #325 are firmware/host work for the robot's return. The collector ended
at 07:47, so this plan started at 07:48 and an early status went to #137 before 08:00.

**Both variables took effect** (distill.jsonl, config.json): C256 students are 165→256→256→24 (val_mse 0.00041 vs stock 0.00048);
B4M students end with 3.13M samples in the buffer instead of 2M (val_mse 0.00046).

**Grading.** grade.py on main f876dc8, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), all 136 students. Stock 24-round grades from
12-01 / 12-02 reused (no grader change). Outputs, `cand.py`, `arms.py`, `mkq.py` are in `/tmp/plan1204/`.

| | stock 24 rounds | 48 rounds (12-02 night) | **C256** `--hidden 256,256` | **B4M** `--buffer 4000000` |
|---|---|---|---|---|
| teachers whose two students agree | 20 / 34 (59 %) | 22 / 34 (65 %) | **25 / 34 (74 %)** | **19 / 34 (56 %)** |
| students that pass | 42 / 68 | 40 / 68 | **35 / 68** | **37 / 68** |
| teachers with both students passing | 14 | 14 | 13 | 11 |
| mean G 1.5 falls (of 56) | 32.3 | 32.8 | 35.4 (22 lower, 42 higher than the stock sibling) | 33.1 (28 lower, 34 higher) |
| mean sibling gap in G 1.5 | 7.5 | 6.8 | 6.4 | 8.1 |
| same verdict as the stock student of the same distil seed | — | 42 / 68 | 39 / 68 | 47 / 68 |
| what the misses miss on | | | dirs 16, x1.5 12, compass 9, G 1.25 6, walk dx 3, stride 1 | dirs 19, compass 12, G 1.25 8, x1.5 5, stride 1, walk dx 1 |

- C256's agreement is the highest of any recipe but comes from agreeing on failures as much as passes: it fails x1.5 on 12 students
  (the 48-round students: 6), and its G 1.5 is worse on 42 of 68 students. A wider student is not a better student here.
- B4M changes little: fit 4 % better, G 1.5 +0.9, agreement lower.

**Verdict (pre-committed 12-02): neither arm wins** (C256: agreement 74 % < 75 % and passes 35 < 42; B4M: 56 % and 37 < 42). The legs
distil recipe stays stock (24 rounds, (128,128), 2M buffer). The C256 int8 deploy path is not opened.

**Eight students per teacher** (r24 d0/d1, r48 d0/d1, C256 d0/d1, B4M d0/d1). Pass counts: 8/8 four, 7/8 three, 6/8 eight, 5/8 two, 4/8
seven, 3/8 two, 2/8 two, 1/8 five, 0/8 one. The two-humped shape (15 teachers at 6 or more of 8, 8 at 2 or fewer) is the
teacher effect of 12-03 again, now on 272 students.

| teacher (all 8 pass) | mean G 1.5 of 8 | stock r24 d0 / d1 |
|---|---|---|
| **X2 41** (`_s27`) | **25.6** | 21 / 34 |
| X2 40 (`_s26`) | 33.1 | 37 / 25 |
| B 22 (`band_s8`) | 36.9 | 31 / 40 |
| X2 47 (`_s33`) | 40.5 | 38 / 40 |

7/8: B 14 (`band`, mean 18.4; its r24 d1 misses on dir back at G 1.25), X2 29 (`_s15`, 25.9; its B4M d1 falls 1/8 on `stride1 0.24 refit`
plant C), X2 26 (`_s12`, 38.8). X2 35 (`_s21`) is 0/8: every student misses the six-direction check at G 1.25 (4–8 falls there).

**Decision (rule 0 and rule 4, mine).**
- **The candidate becomes X2 41's seed-0 stock student** (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r24`, G 1.5 21 of
  56). X2 41 is the only teacher with all eight students passing and a mean G 1.5 below 30. This applies the 12-03 selection rule
  ("a teacher counts when every one of its distilled students passes") to all the students we have. **The runner-up is X2 29**
  (`_s15_s128r24d1`, G 1.5 18; mean of eight 25.9, a one-fall miss on a non-stock student). Robot tests stay Tom's call; with the robot down,
  nothing is flashed.
- **Stop testing distil variables** (pre-committed). Tonight is the pre-committed follow-up: X2 replicate seeds, each distilled three
  times with the stock recipe, so each new teacher's pass rate is measured over three students.
- The X2 training line adds no variable (rule 4; the robot is down). Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.
- `fallback.job` moves to X2 seed 66 (`_s52`), after tonight's s41–s51 (the old one, seed 56, is tonight's `_s42`; saved as
  `fallback.job.x2s42-20261204`).

**Tonight (2026-12-04; queued, BRANCH=main; 44 jobs; pre-flight passed 44/44):**

| jobs | runs | parent | variable | purpose |
|---|---|---|---|---|
| 1203220137–140 | X2 `_s41` (seed 55) + `_s128r24`, `_s128r24d1`, `_s128r24d2` | X2 | none (seed) | candidate pool, 3 distils |
| 1204220001–040 | X2 `_s42` … `_s51` (seeds 56–65), each + `_s128r24`, `d1`, `d2` (distil seeds 0, 1, 2) | X2 | none (seed) | the same |

At ~42 min per teacher and ~3.5 min per distil a block takes ~53 min, so ~10 of the 11 blocks fit before 07:00; the rest stays queued for
the next night. These are extra replicates with no pre-committed test of their own. A new teacher counts for the pool when all three of its
students pass the 11-29 rule; it would displace X2 41 only with a lower mean G 1.5.

### Nights of 2026-12-04, 12-05 and 12-06 (evaluated 2026-12-07)

**Eleven new X2 teachers (seeds 55–65), three stock students each: 17 of 33 students pass the 11-29 rule (52 %; the stock rate on the
34-teacher pool was 42 of 68, 62 %). Only one teacher passes on all three: X2 60 (`_s46`), mean G 1.5 28.0 of 56 (24 / 34 / 26). That is
above X2 41's 25.6, so by the 12-04 rule the candidate stays X2 41's seed-0 student and X2 60 joins the all-pass pool behind X2 29. The
lowest G 1.5 of any student so far, 9 of 56, is X2 65's seed-2 student (`_s51_s128r24d2`), but its seed-0 sibling falls 6/8 at x1.5 on
plant C, so X2 65 does not count.** Simulation only. The robot is still waiting on the power board (#362, #371).

**What ran.** Night of 12-04: X2 `_s41` + three distils, then `_s42`–`_s49` with three distils each. `_s50` did not fit (138M of 300M).
Night of 12-05: `_s50` and `_s51` with their distils (the queue then ran dry at 23:44, because no plan was made that morning). Night of
12-06: only `ensure_queue.sh`'s five fallback teachers (`_s52_fb1206s1`–`s5`, seeds 101–105, ~42 min each), **with no distils**. All jobs
exited 0 on main 841a269, with origin verified before every job. No fixer ran at night.

**Why there were gaps.** The 12-05 morning plans were skipped by `usage-ok` (weekly Claude usage at 98 %), and the 12-06 ones because the
token exporter was down. The collector's 01:37 plan on 12-07 queued tonight and pushed an `ensure_queue` fix, then hit the 5-hour usage
limit at 01:54 before it had graded anything. Its fixer hit the same limit. That plan's grading had also failed: it passed `RUNS`
space-separated, and grade.py splits on commas, so every number in `/tmp/plan1207/` is one broken variant ("FALLS 8" everywhere). I
discarded it and re-graded with commas.

**Merged: `ensure_queue` distils the fallback teachers** (d4e4ec1f, from that plan's `night/ensure-queue-distils`, which is now deleted).
Each fallback `--robot` teacher is now followed by its stock `_s128r24` distil, and an empty queue (no plan at all) is filled with twelve
teacher + distil pairs instead of five bare teachers. I tested it in a temp `NIGHT_DIR`: an empty queue gets 24 jobs, two queued jobs
get six. Nothing else was merged. Open PRs #383, #360, #355 and #325 are firmware and host work for the robot's return. No grader, plant
or training file has changed since a0d7928.

**Grading.** grade.py on main, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6 refit`,
play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for all 33 students. Outputs and `cand.py` are in
`/tmp/plan1207b/`.

| X2 seed (run) | students passing | G 1.5 d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|
| **60 (`_s46`)** | **3 / 3** | **24 / 34 / 26** (mean 28.0) | — |
| 56 (`_s42`) | 2 / 3 | 31 / 42 / 43 | d2: x1.5 5/8 on D |
| 58 (`_s44`) | 2 / 3 | 44 / 34 / 38 | d0: one dir fall at G 1.25 |
| 62 (`_s48`) | 2 / 3 | 50 / 45 / 41 | d1: compass 13 |
| 63 (`_s49`) | 2 / 3 | 18 / 28 / 36 | d1: 6 falls at G 1.25 |
| 65 (`_s51`) | 2 / 3 | 25 / 37 / **9** | d0: x1.5 6/8 on C |
| 59 (`_s45`) | 1 / 3 | 30 / 40 / 34 | d0: side L dy +0.23 (bar 0.25) and x1.5 4/8 on D; d1: 4 dir falls at G 1.25, compass 13 |
| 61 (`_s47`) | 1 / 3 | 51 / 42 / 39 | d0, d2: dir falls at G 1.25 (1, 3) |
| 55 (`_s41`) | 0 / 3 | 40 / 40 / 42 | all three: x1.5 (3/1, 8/0, 6/8 on D/C) |
| 57 (`_s43`) | 0 / 3 | 38 / 38 / 42 | compass 13, 10, 13; d1 also side L dy −0.04, d2 a dir fall at G 1.25 |
| 64 (`_s50`) | 0 / 3 | 34 / 28 / 40 | compass 13 on all three; d1 a dir fall at G 1.25; d2 x1.5 3/8 on C |

- All 33 students are 0/0 on `stride1 0.24 refit` (D and C) and walk `walk 0.3 -> stop` (dx ≥ 0.28 m at G 1.0, ≥ 0.31 at G 1.25).
- Per-teacher pass counts 3/3: 1, 2/3: 5, 1/3: 2, 0/3: 3. Independent students at p = 0.52 would give about 1.5, 4.4, 4.0 and 1.2.
  With only three students per teacher, the teacher effect of 12-03 does not stand out, except that X2 55, 57 and 64 fail the same
  check on every student (x1.5, compass, compass).
- The 12-06 fallback teachers (`_s52_fb1206s1`–`s5`) have no students yet. They are distilled three times each first tonight.

**Decision (rule 0 and rule 4, mine).**
- **The candidate stays X2 41's seed-0 student** (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r24`, G 1.5 21). The
  runner-up stays X2 29. X2 60 (`_s46`) is the third all-pass teacher by mean G 1.5. Robot tests stay Tom's call. With the robot down,
  nothing is flashed.
- **Tonight continues the replicate plan as the 01:40 queue wrote it, plus three more blocks to fill the night.** First the 15 distils of
  the five 12-06 fallback teachers (seeds 0, 1, 2), then X2 `_s53`–`_s61` (seeds 67–75), each with three distils. These are extra
  replicates with no pre-committed test. A teacher enters the pool when all three of its students pass, and it displaces X2 41 only with a
  lower mean G 1.5.
- **Rule 4, stated now so that tomorrow does not drift.** The replicate line adds no variable, so it is not a line "adding variables".
  But 11 teachers bought one all-pass teacher and no new candidate. If tonight's 14 teachers (the five fallback teachers and nine new
  seeds) also produce no teacher that displaces X2 41, the replicates stop. The night after that goes to something that can change the
  pass rate (the teacher recipe), not more seeds of it. The robot's return also ends this line: then the next step is a robot run of the
  candidate (Tom's call).
- `fallback.job` moves to X2 seed 76 (`_s62`). The 01:40 one (seed 73) is tonight's `_s59` (saved as `fallback.job.x2s59-20261207`).
  Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.

**Tonight (2026-12-07; queued, BRANCH=main; 51 jobs; pre-flight passed 51/51):**

| jobs | runs | parent | variable | purpose |
|---|---|---|---|---|
| 1207015901–915 | `_s52_fb1206s1`–`s5` → `_s128r24`, `d1`, `d2` | the 12-06 fallback teachers | none (distil seeds 0, 1, 2) | grade the five teachers |
| 1207015916–939 | X2 `_s53` … `_s58` (seeds 67–72), each + `_s128r24`, `d1`, `d2` | X2 | none (seed) | candidate pool (written at 01:40) |
| 1207015940–951 | X2 `_s59` … `_s61` (seeds 73–75), the same | X2 | none (seed) | fills the night to 07:00 |

About 53 min for the 15 distils, then ~53 min per block: the ninth block ends around 07:00, so the fit rule may leave `_s61` queued for
the next night. If the plan finishes before 06:45, the runner restarts this morning and the fallback distils run first.

#### Addendum 2026-12-07 (07:00): the first four fallback-teacher students

After the morning plan the runner continued the night at 06:25. The first distil (`_s52_fb1206s1_s128r24`) exited 4: `night_distill.sh`
refuses to start after ~06:20 (06:45 minus its 900 s referee reserve). The fixer re-queued it and gave all 15 fallback distils
`DISTILL_BUDGET_S=600 DISTILL_EVAL_RESERVE_S=600`. That cap is a time budget, not a recipe change: all four students ran the stock 24 rounds
(val_mse 0.00044–0.00050, X2 60's 0.00048). Four distils ran before the 06:45 start limit; the other 11 stay queued for tonight, ahead of
the X2 blocks.

Graded the same way as above (plants D and C, compass on D, G 1.25 / G 1.5 on D; outputs and `cand.py` in `/tmp/plan1207c/`):

| fallback teacher (seed) | student | x1.5 D/C | G 1.25 | G 1.5 | compass | verdict |
|---|---|---|---|---|---|---|
| `fb1206s1` (101) | d0 `_s128r24` | 0/0 | 0 | 24 | 14 | pass |
| | d1 | 0/0 | 1 (back −0.25 falls 1/8) | 37 | 15 | miss (dir fall at G 1.25) |
| | d2 | 0/0 | 0 | 31 | 15 | pass |
| `fb1206s2` (102) | d0 `_s128r24` | 0/0 | 0 | **20** | 16 | pass |

All four are 0/0 on `stride1 0.24` and `0.6 refit` (D and C) and walk. Three of four pass (the 12-04–12-06 rate was 17/33).

- **`fb1206s1` is 2 of 3**, so it does not enter the all-pass pool.
- **`fb1206s2`'s seed-0 student has G 1.5 20 of 56**, the lowest of any passing seed-0 stock student so far (X2 41's is 21). Its d1 and
  d2 siblings run first tonight. It displaces X2 41 only if both pass and the three students' mean G 1.5 is below 25.6 (the 12-04 rule).
- No change to tonight's queue or to the candidate (X2 41's seed-0 student).

**Merged (PR #389, 14109e9f):** the fixer's runner fix (`fix/runner-late-distill-stays-queued`, 604fa868): a stock distil that `night_distill.sh` would
refuse is left queued (and the scan stops) instead of being consumed with exit 4. Jobs that set their own `DISTILL_*` budget still launch.
Two new tests; `test_night_runner.py` + `test_night_continue.py` 32 pass. The runner installs it at 22:00.

### Night of 2026-12-07 (evaluated 2026-12-08)

**The 14 replicate teachers of 12-06 and 12-07 (the five fallback teachers and X2 seeds 67–74), three stock students each, pass the
11-29 rule on 21 of 39 students (54 %). Four teachers pass on all three students (the nights before: one of eleven), and one of them
displaces X2 41: the fallback teacher `_s52_fb1206s2` (seed 102), G 1.5 20 / 22 / 26, mean 22.7 of 56 (X2 41: 25.6 over eight). So the
12-07 stop rule ("if none displaces X2 41, the replicates stop") did not fire. The candidate becomes `fb1206s2`'s seed-0 student. Tonight
I start a test of the teacher recipe anyway, with the X2 replicates as its control arm: warm-starting from X2 41 (W), and a loop-gain
range of 1.0–1.45 (LG).** Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 47 jobs, all exit 0, on main 534744d, with origin verified before every job: the 11 remaining fallback distils (22:01 –
22:40), then X2 `_s53` – `_s60` (seeds 67–74), each with three distils (~53 min a block). `_s61` did not fit (127M of 300M < 50 %) and is
re-queued tonight as the control's first seed. **No fixer ran** (the last fixer entry is 12-07 06:33). **Nothing merged or branched.**
Since 3c8133c main gained only power-board docs (#385, #386). Open PRs: #392 (an opencv pin for the camera host) and #383, #360, #355,
#325 (firmware and host work for the robot's return). None of them bears on the sim stride.

**Grading.** grade.py on main 534744d, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for the 35 new students. The four students of
the 12-07 addendum are reused. Outputs and `cand.py` are in `/tmp/plan1208/`.

| teacher (seed) | students passing | G 1.5 d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|
| **`_s52_fb1206s2` (102)** | **3 / 3** | **20 / 22 / 26** (mean 22.7) | — |
| `_s55` (69) | 3 / 3 | 29 / 25 / 27 (mean 27.0) | — |
| `_s56` (70) | 3 / 3 | 19 / 33 / 27 (mean 26.3) | — |
| `_s58` (72) | 3 / 3 | 26 / 24 / 36 (mean 28.7) | — |
| `_s52_fb1206s1` (101) | 2 / 3 | 24 / 37 / 31 | d1: a back fall at G 1.25 (12-07) |
| `_s52_fb1206s4` (104) | 2 / 3 | 42 / 26 / 24 | d2: compass 13 |
| `_s52_fb1206s3` (103) | 1 / 3 | 39 / 26 / 33 | d0, d1: dir falls at G 1.25 (1, 2) |
| `_s52_fb1206s5` (105) | 1 / 3 | 24 / 27 / 30 | d0, d1: one dir fall at G 1.25 |
| `_s54` (68) | 1 / 3 | 51 / 46 / 51 | d0, d2: dir falls at G 1.25 (2, 1) |
| `_s57` (71) | 1 / 3 | 33 / 39 / 36 | d0: compass 13; d1: 6 falls at G 1.25 |
| `_s59` (73) | 1 / 3 | 37 / 43 / 31 | d0, d2: x1.5 on C 4/8, 3/8, compass 13 / 12, side R short (−0.23, −0.15 m) |
| `_s60` (74) | 0 / 3 | 52 / 47 / 49 | d0, d1: x1.5 on C 5/8, 7/8; d0 compass 13; d2: 8 falls at G 1.25 |
| `_s53` (67) | 0 / 3 | 55 / 56 / 55 | all three: side R falls 8/8 (dy −0.06 to −0.11), turn L +24 / +3 / −5°, compass 4–6, `stride1 0.24 refit` 5–8/8 |

- 34 of 35 students are 0/0 on `stride1 0.24 refit` (D and C) and walk; the exception is `_s53`, a broken teacher: it has lost the step
  right and the turn left that the mirror loss brought back on 11-26. It is the first X2 teacher of 25 since 12-04 to lose a direction.
- Over the 25 replicate teachers since 12-04: 38 of 72 students pass (53 %), and 5 teachers pass on all three (20 %).
- What the misses miss on, tonight's 17: dir falls at G 1.25 (11), compass (6), x1.5 on C (4), a lost direction (4, all `_s53` and `_s59`).
  The same three checks as on every night since 11-29.

**All-pass teachers by mean G 1.5:** `fb1206s2` 22.7 (3 students), X2 41 25.6 (8), `_s56` 26.3 (3), `_s55` 27.0 (3), X2 60 28.0 (3),
`_s58` 28.7 (3), then the 12-03 pool (X2 40 33.1, B 22 36.9, X2 47 40.5; 8 each).

**Decision (rule 0 and rule 4, mine).**
- **The candidate becomes `fb1206s2`'s seed-0 student** (`robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s52_fb1206s2_s128r24`,
  G 1.5 20 of 56; x1.5 0/0, six directions at G 1.0 and 1.25, compass 16, `stride1 0.24 / 0.6 refit` 0/0 on D and C). This is the 12-04
  rule (all students pass, lowest mean G 1.5). Its evidence is three students against X2 41's eight, so **the runner-up is X2 41**, and if
  the robot comes back before more students exist, both are graded again side by side. Robot tests stay Tom's call; nothing is flashed.
- **The replicates continue, as the control arm of a teacher-recipe test.** The 12-07 stop rule did not fire. Seeds still find a better
  teacher about once in 14, but they cannot raise the rate: 53 % of students and 20 % of teachers pass, and the misses are the same three
  checks every night. Two teacher changes could raise it, and they share the night with three X2 seeds:
  - **W** (`prec111_…_lg13_mir_w41`): X2 with `--init-from` X2 41's teacher instead of prec86. The question is whether the teacher effect
    (12-03: some teachers distil within the bar on every student) survives 300M more steps at a new seed. X2 41 and not `fb1206s2` is the
    parent, because eight passing students are better evidence of a good teacher than three. The confound is stated: W trains 600M from
    prec86 in total, X2 300M. Warm-start continuations lost x1.5 margin before (11-05, walk19), so x1.5 is the check to watch.
  - **LG** (`prec112_…_lg145_mir`): X2 with `--loop-gain-range 1.0,1.45` (X2: 1.0,1.3). Most misses are falls under gain (dir falls at
    G 1.25, x1.5 on C). X1 (1.0,1.6 + mirror, 11-26) had 0 falls at G 1.25 but lost WALK and compass. 1.45 sits between the two. D1
    (1.45 without the mirror loss, 11-25) lost the step right, which the mirror loss now fixes.
  - **C**: X2 at the same seeds (75–77), which also count for the candidate pool.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.
- `fallback.job` moves to X2 seed 78 (`_s64`). The old one (seed 76) is tonight's C seed (saved as `fallback.job.x2s62-20261208`).

**Tonight (2026-12-08; queued, BRANCH=main; 44 jobs; pre-flight passed 44/44).** Each teacher is 300M and is followed by three stock
distils (seeds 0, 1, 2). The order is W, LG, C per seed:

| jobs | arm | runs (seeds 75 / 76 / 77; 78 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1208002201–244 | W | `prec111_walk_sagdr_vol_i86_vref_lg13_mir_w41` (+ `_s1`, `_s2`; `_s3`) | X2, same seed | `--init-from` X2 41's teacher | the teacher effect is inherited |
| | LG | `prec112_walk_sagdr_vol_i86_vref_lg145_mir` (+ `_s1`, `_s2`; `_s3`) | X2, same seed | `--loop-gain-range 1.0,1.45` | fewer falls under gain at X2's compass and WALK |
| | C | X2 `_s61`, `_s62`, `_s63` | X2 | none (seed) | the control, and three more pool teachers |

At ~53 min a block, the nine counted blocks end around 06:00. W `_s3`'s teacher may fit but its distils will not (they stay queued,
#389), and LG `_s3` stays queued.

**Pre-committed** (plants and checks as above; a student passes by the 11-29 rule):
- **An arm holds** if, on its three counted seeds, at least 7 of its 9 students pass AND at least 2 of its 3 teachers pass on all three
  students. For comparison, the X2 replicates since 12-04 pass on 38 of 72 students (53 %) and 5 of 25 teachers (20 %), and C reports
  tonight's X2 rate at the same seeds.
- LG must also not cost what X1 cost: no more compass misses or WALK misses (walk dx < 0.30 at G 1.0 and 1.25) than C at the same seeds.
- **If W holds**, the pool grows by warm-starting from all-pass teachers (each new teacher from a different all-pass parent), and seed
  replicates from prec86 stop.
- **If LG holds**, `--loop-gain-range 1.0,1.45` replaces 1.0,1.3 in the recipe, and the next night replicates it at three new seeds.
- **If both hold**, the next night combines them (LG's recipe warm-started from an all-pass teacher), with each as its control.
- **If neither holds**, the pass rate is a property of the X2 recipe that these two levers do not move. The night after goes to seed
  replicates as fill, and the plan says what else could move it.
- **Any teacher** in any arm displaces `fb1206s2` when all three of its students pass and their mean G 1.5 is below 22.7.

### Night of 2026-12-08 (evaluated 2026-12-09)

**The teacher-recipe test: neither arm meets its pre-committed bar, but LG (`--loop-gain-range 1.0,1.45`) misses it by one student and
one teacher, against a control that had a bad night. LG: 6 of 9 students pass and 1 of 3 teachers on all three; W (warm start from X2
41): 5 of 9 and 0 of 3; C (X2 at the same seeds): 2 of 9 and 0 of 3. LG's students fall far less under gain: mean G 1.5 9.0 of 56
(W 26.1, C 34.4; every LG student ≤ 12). LG's seed-75 teacher passes on all three students with mean G 1.5 10.7, below `fb1206s2`'s
22.7, so by the 12-08 rule it becomes the candidate teacher. W is dropped; LG gets one more night at three new seeds against C.**
Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main eddafc0, with origin verified before every job: W, LG, C per seed (75, 76, 77), each
teacher followed by three stock distils (~42 min a teacher, ~3 min a distil). C `_s63` was capped to 267M of 300M by the fit rule. The
W and LG seed-78 extras did not fit (96M < 50 %) and stayed queued. **No fixer ran.** **Nothing merged or branched:** main since 534744d
gained only Pi / bipedd / power-board work (#385, #393, #394, #395); no grader, plant or training file changed. Open PRs #383, #360,
#355, #325 are firmware and host work for the robot's return. The variables took effect (config.json: W `init_from` X2 41's teacher
`_s27`; LG `loop_gain_range` [1.0, 1.45]). Students: val_mse 0.00043–0.00052 (stock range).

**Grading.** grade.py on main eddafc0, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for all 27 students. Outputs, `cand.py`,
`mkq.py` and `plan.json` are in `/tmp/plan1209/`.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|
| **LG 75 (`prec112_…_lg145_mir`)** | **3 / 3** | **12 / 9 / 11** (mean 10.7) | — |
| LG 76 (`_s1`) | 2 / 3 | 5 / 12 / 4 | d0: compass 13 |
| LG 77 (`_s2`) | 1 / 3 | 11 / 8 / 9 | d0: compass 13; d1: one dir fall at G 1.25 |
| W 75 (`prec111_…_w41`) | 2 / 3 | 44 / 36 / 29 | d1: side L dy −0.07, compass 13, walk dx 0.25 / 0.27 |
| W 76 (`_w41_s1`) | 1 / 3 | 13 / 25 / 24 | d1, d2: x1.5 6/5 and 5/7 on D/C |
| W 77 (`_w41_s2`) | 2 / 3 | 19 / 29 / 16 | d1: walk dx 0.26 / 0.26 |
| C 75 (X2 `_s61`) | 1 / 3 | 19 / 46 / 26 | d0: compass 13, walk dx 0.27 / 0.26; d1: compass 13 |
| C 76 (X2 `_s62`) | 0 / 3 | 36 / 40 / 46 | compass 11 / 12 / 10; d1 x1.5 8/8 on C; d2 three dir falls at G 1.25 |
| C 77 (X2 `_s63`) | 1 / 3 | 35 / 31 / 31 | d1: x1.5 6/8 on D; d2: one dir fall at G 1.25 |

| arm | students | all-pass teachers | mean G 1.5 | compass misses | WALK misses | x1.5 misses |
|---|---|---|---|---|---|---|
| **LG** | **6 / 9** | 1 / 3 | **9.0** | 2 | 0 | 0 |
| W | 5 / 9 | 0 / 3 | 26.1 | 1 | 2 | 2 |
| C | 2 / 9 | 0 / 3 | 34.4 | 5 | 1 | 2 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C). None lost a direction.
- **C is a low control:** 2 of 9 against the X2 pool's 38 of 72 (53 %) since 12-04. LG's 6 of 9 (67 %) is above both, but by less
  against the pool than against tonight's C.
- **LG's G 1.5 is not fully independent of its training range:** it trains at loop gain up to 1.45, X2 up to 1.3. Still, G 1.25 (inside
  both ranges) is 0 falls on 8 of 9 LG students, and LG has none of X1's costs (11-26: WALK and compass): its compass and WALK misses (2,
  0) are fewer than C's (5, 1), as the 12-08 guard required.
- **W costs x1.5 margin**, as warm-starts did before (11-05, walk19): two of W 76's students fail x1.5. W's students are no better than
  X2's pool. The teacher effect is not inherited by continuing training from a good teacher.

**Verdict (pre-committed 12-08).** An arm held with ≥ 7 of 9 students and ≥ 2 of 3 all-pass teachers. **W: 5, 0 — not held. LG: 6, 1 —
not held** (by one student and one teacher). By the letter, "neither holds". The written consequence ("the night after goes to seed
replicates as fill") would discard the largest difference this line has measured (G 1.5 9.0 vs 34.4 at the same seeds, 6/9 vs 2/9).

**Decision (rule 0 and rule 4, mine).**
- **W is dropped.** Its seed-78 extra goes to `queue/held/` (WHY note there).
- **LG gets one more night** (rule 4: one more night to test a stated cause; the LG line has now run one night): three new seeds
  (79–81) against C at the same seeds. **Pre-committed now:** LG is adopted (1.0,1.45 replaces 1.0,1.3 in the recipe and in
  `fallback.job`, and X2 seed replicates stop) if, over its six counted seeds (75–77 and 79–81), **at least 13 of 18 students and 3 of 6
  teachers pass** the 11-29 rule, **and** LG beats C at the same six seeds on both counts, with no more compass or WALK misses than C. If
  not, LG teachers stay in the candidate pool like any other and the recipe stays X2; the following night then tests the next lever for
  the remaining misses (compass), not more seeds. Seeds 78 and 82 run as extras for both arms and are reported, not counted.
- **The candidate becomes LG seed 75's d1 student** (`robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s128r24d1`): its teacher
  passes on all three students with mean G 1.5 10.7 (below `fb1206s2`'s 22.7, the 12-08 rule), and of the three, d1 is the one with 0
  falls on every stride1 probe (`0.24` and `0.6 refit`, D and C; d0 has 1/1 at 0.6), G 1.5 9 of 56, compass 17, x1.5 0/0, six directions
  at G 1.0 and 1.25. I choose d1 over the seed-0 convention because it misses nothing anywhere. **The runner-up is `fb1206s2`'s seed-0
  student**, then X2 41's. Three students is thin evidence; if the robot returns before tonight's LG seeds are graded, the three are
  graded again side by side. Robot tests stay Tom's call; nothing is flashed.
- `fallback.job` moves to LG seed 83 (`prec112_…_lg145_mir_s8`); the old one (X2 seed 78) is saved as `fallback.job.x2s64-20261209`.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.

**Tonight (2026-12-09; queued, BRANCH=main; 40 jobs; pre-flight passed 40/40).** Each teacher is 300M, recipe byte-identical to last
night's LG or C job except `--out` / `--seed`, followed by three stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seed) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1209002201–224 | LG | `prec112_…_lg145_mir_s4` (79), `_s5` (80), `_s6` (81) | X2, same seed | `--loop-gain-range 1.0,1.45` | ≥ 13/18 students and ≥ 3/6 teachers pass over seeds 75–77 + 79–81, more than C |
| (interleaved) | C | X2 `_s65` (79), `_s66` (80), `_s67` (81) | X2 | none (seed) | the control at the same seeds |
| 1209002225–240 | extras | LG `_s3` (78), C `_s64` (78), LG `_s7` (82), C `_s68` (82) | as above | as above | reported, not counted |

Order LG, C per seed, counted seeds first. At ~53 min a block the six counted blocks end around 03:20 and the ten blocks around 06:50;
the fit rule will leave the last one or two queued.

### Night of 2026-12-09 (evaluated 2026-12-10)

**LG (`--loop-gain-range 1.0,1.45`) is not adopted. On the three new counted seeds it passes as many students as the control (2 of 9
each, 0 of 3 teachers each), so over its six counted seeds it has 8 of 18 students and 1 of 6 teachers against a bar of 13 and 3. The
recipe stays X2. LG keeps its margin under gain (mean G 1.5 3.0 on seeds 79–81, C 39.3), but it loses on the compass, as X2 does. LG's
extra seed 82 passes on all three students with mean G 1.5 8.0, so by the 12-08 rule its teacher becomes the candidate. Tonight tests
the pre-committed next lever for the compass: the compass misses are under-turning, and `--w-heading 0.5` targets exactly that.**
Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main 05879d9 → 042c260 (origin verified before every job; one fetch at 04:57 failed on DNS
and the retry passed). LG `_s7` (seed 82) was capped to 274M of 300M by the fit rule. The X2 extra `_s68` (seed 82) did not fit (104M
< 50 %) and stayed queued; this morning it went to `queue/held/` (WHY note there), because the LG test is decided on its counted seeds.
**No fixer ran.** **Nothing merged or branched:** main since eddafc0 gained bipedd, flight-export and link-twin work for the robot's
return (robo-control #12, #132, #134); no grader, plant or training file changed. Open PRs #383, #360, #355, #325 are firmware and host
work. Config check: LG `loop_gain_range` [1.0, 1.45], C [1.0, 1.3]. Students: val_mse 0.00042–0.00052 (stock range).

**Grading.** grade.py on main 042c260, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for all 27 students. Outputs, `cand.py`,
`wz.py`, `mkq.py` and `plan.json` are in `/tmp/plan1210/`.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|
| LG 79 (`prec112_…_lg145_mir_s4`) | 0 / 3 | 6 / 3 / 3 | all: compass 12 / 12 / 11 and back falls at G 1.25 (8, 5, 6); d0 walk dx 0.23 / 0.30 (just under 0.30) |
| LG 80 (`_s5`) | 1 / 3 | 4 / 0 / 5 | d0: walk dx 0.28 / 0.28; d2: compass 12 |
| LG 81 (`_s6`) | 1 / 3 | 2 / 3 / 1 | d1: one back fall at G 1.25; d2: compass 13, walk dx 0.26 / 0.30 (just under 0.30) |
| C 79 (X2 `_s65`) | 1 / 3 | 43 / 37 / 24 | d1: compass 13, back falls 2 at G 1.25; d2: one back fall at G 1.25 |
| C 80 (X2 `_s66`) | 0 / 3 | 48 / 49 / 45 | all: compass 13 and dir falls at G 1.25 (back 8, 2, 3; d2 also side R 1) |
| C 81 (X2 `_s67`) | 1 / 3 | 35 / 42 / 31 | d0: one back fall at G 1.25; d2: x1.5 5 / 8 on D / C |
| *extra* LG 78 (`_s3`) | 0 / 3 | 9 / 9 / 7 | all: compass 11 / 12 / 10 |
| *extra* C 78 (X2 `_s64`) | 2 / 3 | 30 / 40 / 30 | d0: compass 13, back falls 5 at G 1.25 |
| ***extra* LG 82 (`_s7`, 274M)** | **3 / 3** | **9 / 12 / 3** (mean 8.0) | — |

| arm, counted seeds | students | all-pass teachers | compass misses | WALK misses | x1.5 misses | G 1.25 dir misses |
|---|---|---|---|---|---|---|
| LG 75–77 | 6 / 9 | 1 / 3 | 2 | 0 | 0 | 1 |
| LG 79–81 | 2 / 9 | 0 / 3 | 5 | 3 | 0 | 4 |
| **LG six seeds** | **8 / 18** | **1 / 6** | 7 | 3 | 0 | 5 |
| C 75–77 | 2 / 9 | 0 / 3 | 5 | 1 | 2 | 2 |
| C 79–81 | 2 / 9 | 0 / 3 | 4 | 0 | 1 | 6 |
| **C six seeds** | **4 / 18** | **0 / 6** | 9 | 1 | 3 | 8 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C). None lost a direction at G 1.0. The new G 1.25 miss is `dir back -0.25`:
  every G 1.25 dir fall tonight is on back (one side R), on both arms.
- **LG's margin replicates; its pass rate does not.** Mean G 1.5 over the six counted seeds: LG 6.0, C 36.9. G 1.5 is not a criterion
  of the 11-29 rule, so the margin does not show in the pass count. What fails LG is the compass (7 of 18) and WALK (3), and LG turns
  less at G 1.0 (dir turn L +57 to +76° on seeds 79–81, C +80 to +91°).
- **The control is low again:** X2 at seeds 75–81 passes 4 of 18 students, against the X2 pool's 38 of 72 (53 %) from 12-04 to 12-07.
  Nothing in the code changed. Two nights at 22 % against four at 53 % reads as seed spread across the pool, not a regression, but it
  means the pool's 53 % overstates what a fresh X2 seed gives.

**What the compass misses are.** Over the 54 students of 12-08 and 12-09, the probes most missed are F turn, FL turn, FR turn and R
turn (the turning probes while walking), then FL. On the forward + turn segments the policy turns too slowly: the achieved yaw rate is a
median 0.44 (X2) and 0.45 (LG) of the commanded 0.4 rad/s (`wz.py`), and the probe needs 0.5–1.5. Direction and speed mostly hold
(speed ratio median 0.85–0.95). The training reward's yaw-rate kernel is `exp(-((wz − c)/0.5)²)`: at c = 0.4 a half-rate turn still
earns 85 % of it, so nothing pushes the policy to turn fully while walking. The integrated-heading kernel (`--w-heading`, off in
every prec recipe since prec30) makes the facing error accumulate until it is paid back.
History: prec23 (11-07, `--w-heading 1.0` on prec16) overshot turns and lost x1.5; prec30 (`0.3`) kept x1.5 but moved yaw drift only
+38 → +28°. Both were single seeds on a recipe without the gain DR, the volume reference or the mirror loss.

**Verdict (pre-committed 12-09).** LG adopted if ≥ 13 of 18 students and ≥ 3 of 6 teachers over seeds 75–77 + 79–81 pass, more than C.
**LG: 8 and 1. Not adopted.** By the same commitment, LG teachers stay in the candidate pool and the recipe stays X2; tonight tests the
next lever for the compass, not more seeds.

**Decision (rule 0 and rule 4, mine).**
- **The candidate becomes LG seed 82's d2 student** (`robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s7_s128r24d2`): its teacher
  passes on all three students with mean G 1.5 8.0, below LG 75's 10.7 (the 12-08 rule). Of its three students, d2 has the fewest
  falls at G 1.5 (3 of 56), compass 14, x1.5 0/0, six directions at G 1.0 and 1.25, `stride1 0.24 refit` 0/0 on D and C, and one fall
  of 8 on `stride1 0.6 refit` on D (d1: 0/1, G 1.5 12). Caveats: the teacher trained 274M, not 300M, and compass 14 is at the bar.
  **Runner-up: LG 75's d1**, then `fb1206s2`'s seed-0 student. Robot tests stay Tom's call; nothing is flashed.
- **Lines (rule 4).** The teacher-recipe line (W, LG) has run two nights with no hardware-confirmed gain; it stops here with LG as a
  pool recipe, not the recipe. The compass line starts tonight (night 1).
- **Tonight: `--w-heading 0.5`** on X2 (H) and on LG (HL), against X2 (C) at the same seeds. 0.5 sits between prec30's 0.3, which did
  little, and prec23's 1.0, which overshot. HL is LG + one variable: if the heading kernel brings LG's compass back, LG's margin comes
  with it. C is the control at the same seeds.
- The X2 extra at seed 82 is held (see the runner). `fallback.job` moves to H at seed 87 (`prec113_…_h05_s4`); the old one (LG seed 83)
  is saved as `fallback.job.lg145s8-20261210`.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.

**Tonight (2026-12-10; queued, BRANCH=main; 40 jobs; pre-flight passed 40/40).** Each teacher is 300M, byte-identical to last night's
LG (HL) or C job (H, C) except `--out` / `--seed` and the variable, followed by three stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seeds 83 / 84 / 85; 86 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1210002201–240 | H | `prec113_walk_sagdr_vol_i86_vref_lg13_mir_h05` (+ `_s1`, `_s2`; `_s3`) | X2, same seed | `--w-heading 0.5` | forward + turn segments turn ≥ 0.65 of the command; compass misses ≤ 2 of 9 |
| | HL | `prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05` (+ `_s1`, `_s2`) | LG, same seed | `--w-heading 0.5` | as H, with LG's G 1.5 margin kept |
| | C | X2 `_s69`, `_s70`, `_s71` | X2 | none (seed) | the control at the same seeds |

Order H, HL, C per seed, counted seeds first, then H seed 86. At ~53 min a block the nine counted blocks end around 06:00; the extra
may be capped or stay queued.

**Pre-committed** (plants and checks as above; a student passes by the 11-29 rule):
- **An arm holds** if, on its three counted seeds, (a) the forward + turn compass segments reach a median yaw-rate ratio ≥ 0.65
  (X2 0.44, LG 0.45); (b) at most 2 of its 9 students miss the compass; (c) at least as many students pass as C at the same seeds;
  and (d) no more x1.5 or G 1.25 misses than C, and dir turn L / R at G 1.0 no larger than 150° (the overshoot guard, prec23).
- **If H holds**, `--w-heading 0.5` joins the X2 recipe and `fallback.job`, and the next night replicates it at three new seeds
  against C. **If HL holds**, LG + heading becomes the recipe candidate and is replicated the same way. **If both hold**, the next
  night replicates HL against H.
- **If neither holds**, read (a): if the ratio rose but the students fall or lose other checks, the dose is wrong (one more night at
  another dose, rule 4); if the ratio did not rise, the turn is limited by the reference, not the reward (the volume reference's turn
  differential is 0.028·wz, about 0.011 rad of hip pitch at 0.4 rad/s), and the next lever is the reference.
- **Any teacher** in any arm displaces LG 82 as the candidate when all three of its students pass and their mean G 1.5 is below 8.0.

### Night of 2026-12-10 (evaluated 2026-12-11)

**The heading kernel (`--w-heading 0.5`) does not fix the compass. Neither arm holds. The forward + turn yaw-rate ratio falls on H
(0.35) and stays below the control on HL (0.49; C 0.57); H passes 4 of 9 students, HL 5 of 9, C 4 of 9. The 12-09 fallback ("the
next lever is the reference") points at a lever already closed on 11-23 (`--mimic-turn-ref`), and tonight's data argue against it:
on the same reference C seed 71 turns 0.74–1.00 and HL seed 84 turns 0.71–0.80. HL seed 84 passes on all three students with mean
G 1.5 5.3, below LG 82's 8.0, so its d1 student is the new candidate. LG's margin under gain replicates for the third night (HL mean
G 1.5 5.4, H 35.9, C 34.8). Tonight narrows the yaw-rate kernel itself (`--track-w-sigma 0.25`, new opt-in flag, on main).**
Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main f98c941 (origin verified before every job). All nine teachers trained the full 300M
(~42 min each); each was followed by three stock distils (~3 min). H's seed-86 extra (`prec113_…_h05_s3`) fitted 144M of 300M (< 50 %)
and stayed queued; this morning it went to `queue/held/` (WHY note there), because H is closed. **No fixer ran.** **Merged:** my
`--track-w-sigma` flag (below). Nothing else: main since 042c260 gained only link-twin and power-board docs (#371); no grader, plant or
training file changed. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware / host) do not bear on stride. Config check: H
`w_heading` 0.5 with loop gain [1.0, 1.3]; HL 0.5 with [1.0, 1.45]; C no heading, [1.0, 1.3]. Students: val_mse 0.00042–0.00052
(stock range).

**Grading.** grade.py on main f98c941, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for all 27 students. Outputs, `cand.py`,
`wz.py`, `wzrun.py` (per student) and `mkq.py` are in `/tmp/plan1211/`.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd+turn yaw ratio d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|
| H 83 (`prec113_…_lg13_mir_h05`) | 1 / 3 | 19 / 29 / 37 | 0.48 / 0.27 / 0.50 | d0, d1: compass 13 |
| H 84 (`_h05_s1`) | 0 / 3 | 44 / 37 / 35 | 0.43 / 0.12 / 0.52 | d0: one dir fall at G 1.25; d1: G 1.25 6 falls, compass 12; d2: x1.5 0 / 7 on D / C |
| H 85 (`_h05_s2`) | 3 / 3 | 43 / 34 / 45 | 0.27 / 0.24 / 0.00 | — |
| HL 83 (`prec114_…_lg145_mir_h05`) | 2 / 3 | 6 / 3 / 4 | 0.24 / 0.23 / 0.42 | d0: compass 13 |
| **HL 84 (`_h05_s1`)** | **3 / 3** | **7 / 3 / 6** (mean 5.3) | **0.80 / 0.71 / 0.71** | — |
| HL 85 (`_h05_s2`) | 0 / 3 | 9 / 6 / 5 | 0.48 / 0.47 / 0.40 | all: dir falls at G 1.25 (2, 7, 6); d1 compass 13 |
| C 83 (X2 `_s69`) | 0 / 3 | 39 / 19 / 36 | 0.38 / 0.36 / 0.27 | all: compass 12 / 11 / 13; d1 loses side L at G 1.0 (dy −0.12) |
| C 84 (X2 `_s70`) | 2 / 3 | 50 / 47 / 48 | 0.37 / 0.32 / 0.47 | d0: one dir fall at G 1.25 |
| C 85 (X2 `_s71`) | 2 / 3 | 22 / 27 / 25 | 0.79 / 0.74 / 1.00 | d2: x1.5 0 / 8 on D / C |

| arm | students | all-pass teachers | fwd+turn ratio (median) | compass misses | WALK misses | x1.5 misses | G 1.25 misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|
| H | 4 / 9 | 1 / 3 | 0.35 | 3 | 0 | 1 | 2 | 35.9 |
| HL | 5 / 9 | 1 / 3 | 0.49 | 2 | 0 | 0 | 3 | 5.4 |
| C | 4 / 9 | 0 / 3 | 0.57 | 3 | 0 | 1 | 1 | 34.8 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C). Dir turn L / R at G 1.0 stay under the 150° overshoot guard (largest:
  H, −119°). HL turns less on the 4 s dir probe at G 1.0 (+63 to +84°; C +75 to +88°).
- **The yaw-rate ratio is a property of the teacher, not of the arm.** The three students of a teacher agree to within ~0.2, and the
  teachers of one arm spread from 0.1 to 1.0. The arm medians (0.35–0.57) are inside that spread; C alone moved 0.44 → 0.57 between
  nights with nothing changed.
- **Why the heading kernel did not help (my reading, untested):** the kernel is `exp(-(head_err/0.25)²)`. A policy that under-turns
  by 0.2 rad/s builds 0.5 rad of heading error in 2.5 s, where the kernel pays ~2 % and has almost no gradient. It saturates exactly
  in the chronic case it was meant for. The rate kernel never saturates, but at width 0.5 rad/s a half-rate turn still earns 85 %.

**Verdict (pre-committed 12-10).** An arm holds if (a) its forward + turn ratio ≥ 0.65, (b) ≤ 2 of 9 compass misses, (c) passes ≥ C,
(d) no more x1.5 or G 1.25 misses than C and dir turns ≤ 150°. **H: (a) 0.35 no, (b) 3 no — not held. HL: (a) 0.49 no, (d) 3 G 1.25
misses against C's 1 — not held.** The ratio did not rise, so by the 12-10 text the next lever would be "the reference".

**Decision (rule 0 and rule 4, mine).**
- **I do not follow the 12-10 fallback to the reference.** The turn reference (`--mimic-turn-ref`) was tested on 11-23 (T arm, seeds
  14–18) and closed: it widened the seed spread. The 12-10 entry did not cite that. And two teachers tonight turn fully on the current
  reference, so the reference does not cap the turn.
- **Tonight is the compass line's night 2: the rate kernel's width.** `--track-w-sigma 0.25` (default 0.5) pays a half-rate turn 53 %
  instead of 85 %, with a gradient at every step. This is the cause the 12-09 analysis named. The flag is new: opt-in, default
  bit-exact, MJX env and CPU twin, `tests/test_track_w_sigma.py`, pushed to main this morning. Arms: K = X2 + sigma, KL = LG + sigma
  (LG's margin now replicates three nights: mean G 1.5 9.0, 3.0, 5.4 against 34–39), and C = X2, at seeds 86–88.
- **H is closed** (the heading kernel at 0.5). HL is not adopted either. Its teachers stay in the candidate pool.
- **The candidate becomes HL seed 84's d1 student** (`robot_legs_prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05_s1_s128r24d1`): its
  teacher passes on all three students with mean G 1.5 5.3, below LG 82's 8.0 (the 12-08 rule). d1 has G 1.5 3 of 56, compass 16, yaw
  ratio 0.71, x1.5 0/0, `stride1 0.24` and `0.6 refit` 0/0 on D and C, six directions at G 1.0 and 1.25. **Runner-up: LG 82's d2**, then
  LG 75's d1. Robot tests stay Tom's call; nothing is flashed.
- `fallback.job` moves to K at seed 90 (`prec115_…_tw25_s4`); the old one (H seed 87) is saved as `fallback.job.h05s4-20261211`.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked.

**Tonight (2026-12-11; queued, BRANCH=main; 48 jobs).** Each teacher is 300M, byte-identical to last night's C job (X2) except
`--out` / `--seed`, the loop-gain range (KL: 1.0,1.45) and the variable, followed by three stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seeds 86 / 87 / 88; 89 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1211002201–236 | K | `prec115_walk_sagdr_vol_i86_vref_lg13_mir_tw25` (+ `_s1`, `_s2`; `_s3`) | X2, same seed | `--track-w-sigma 0.25` | forward + turn segments turn ≥ 0.65 of the command; compass misses ≤ 2 of 9 |
| | KL | `prec116_walk_sagdr_vol_i86_vref_lg145_mir_tw25` (+ `_s1`, `_s2`; `_s3`) | LG, same seed | `--track-w-sigma 0.25` | as K, with LG's G 1.5 margin kept |
| | C | X2 `_s72`, `_s73`, `_s74` (`_s75`) | X2 | none (seed) | the control at the same seeds |
| 1211002237–248 | extras | K, KL, C at seed 89 | as above | as above | reported, not counted |

Order K, KL, C per seed, counted seeds first. At ~53 min a block the nine counted blocks end around 06:00; the extras will mostly stay
queued (the fit rule), and run first tomorrow night if no plan replaces them.

**Pre-committed** (plants and checks as above; a student passes by the 11-29 rule; "G 1.25 misses" = students that fail the G 1.25
fall count or lose a direction at G 1.25):
- **An arm holds** if, on its three counted seeds, (a) the forward + turn compass segments reach a median yaw-rate ratio ≥ 0.65 over its
  9 students, **and** at least 2 of its 3 teachers have a student median ≥ 0.65 (the ratio is a teacher property, so the median alone
  can be carried by one seed); (b) at most 2 of its 9 students miss the compass; (c) at least as many students pass as C at the same
  seeds; (d) no more x1.5 misses and no more WALK misses than C, at most one more G 1.25 miss than C, and dir turn L / R at G 1.0 no
  larger than 150° (the overshoot guard). (d) is looser on G 1.25 than on 12-10 by one, because 0–3 misses per arm is within seed
  spread; I set it before the result.
- **If K holds**, `--track-w-sigma 0.25` joins the X2 recipe and `fallback.job`, and the next night replicates it at three new seeds
  against C. **If KL holds**, LG + sigma becomes the recipe candidate and is replicated the same way. **If both hold**, the next night
  replicates KL against K.
- **If neither holds:** if (a) rose (arm median ≥ 0.65) but other checks fail, the dose is wrong, and one more night runs at 0.35
  (the line's night 3, rule 4). If (a) did not rise, reward shaping does not move the turn: the compass line parks after two nights, and
  the night after goes to selection (more seeds of the pool recipe that has the margin, LG, graded for the turn) instead of a new
  reward variable.
- **Any teacher** in any arm displaces HL 84 as the candidate when all three of its students pass and their mean G 1.5 is below 5.3.

### Night of 2026-12-11 (evaluated 2026-12-12)

**Narrowing the yaw-rate kernel (`--track-w-sigma 0.25`) does not raise the turn either. Neither arm holds. Pooled forward + turn
yaw-rate ratio: K 0.49, KL 0.30, C 0.49 (bar 0.65); median of the student medians: K 0.22, KL 0.23, C 0.45. One teacher of nine
in the sigma arms reaches 0.65 (K seed 87, 0.62–0.85). On LG the narrow kernel costs the turn outright: KL misses the compass on 8
of 9 students and passes 1 of 9. K passes 5 of 9 (C 4 of 9) on the other checks. The pre-committed branch applies: (a) did not rise,
so the compass reward line parks after two nights, and tonight is a selection night on LG. LG's margin under gain replicates for the
fourth night (KL mean G 1.5 6.8; K 35.2, C 27.3). HL 84 d1 stays the candidate.** Simulation only. The robot is still waiting on
the power board (#362, #371).

**The runner.** 36 jobs (9 teachers at 300M, ~42 min each, plus three stock distils each), all exit 0, on main 9db6e60 then 322e4dd
(origin verified before every job). 322e4dd is `tools/venv_check.py` only (#409); no grader, plant or training file changed. The
seed-89 extras (12 jobs) did not fit (05:42, 136M of 300M) and went to `queue/held/` this morning (`WHY-1211-extras-seed89.txt`).
**No fixer ran** (last fixer entry 12-07). **Merged / branched:** nothing. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware /
host) do not bear on stride. Config check: K `track_w_sigma` 0.25 with loop gain [1.0, 1.3]; KL 0.25 with [1.0, 1.45]; C default.

**Grading.** grade.py on main 322e4dd, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, and G 1.25 / G 1.5 on D (walk + dir), for all 27 students. Outputs and scripts
(`cand.py`, `wz.py`, `wzrun.py`, `mkq.py`) in `/tmp/plan1212/`. (A first grading pass at 06:10 got a space-separated `RUNS` and
graded nothing; it was rerun at 06:11 with the comma list. Only the rerun is used.)

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd+turn yaw ratio d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|
| K 86 (`prec115_…_lg13_mir_tw25`) | 1 / 3 | 51 / 52 / 45 | 0.09 / 0.12 / 0.34 | d0: G 1.25 4 falls + dir; d1: G 1.25 10 falls, compass 13 |
| K 87 (`_tw25_s1`) | 1 / 3 | 40 / 38 / 42 | 0.85 / 0.77 / 0.62 | d1, d2: G 1.25 6 / 3 falls + dir |
| K 88 (`_tw25_s2`) | 3 / 3 | 12 / 21 / 16 (mean 16.3) | 0.13 / 0.22 / 0.16 | — |
| KL 86 (`prec116_…_lg145_mir_tw25`) | 0 / 3 | 9 / 7 / 7 | 0.15 / 0.08 / 0.21 | all compass (10 / 12 / 10); d0, d2 G 1.25 3 / 5 falls |
| KL 87 (`_tw25_s1`) | 1 / 3 | 2 / 4 / 2 (mean 2.7) | 0.42 / 0.36 / 0.43 | d0, d2: compass 13 |
| KL 88 (`_tw25_s2`) | 0 / 3 | 9 / 11 / 10 | 0.31 / 0.21 / 0.23 | all compass (13 / 12 / 11); d2 G 1.25 3 falls |
| C 86 (X2 `_s72`) | 0 / 3 | 31 / 36 / 32 | 0.34 / 0.45 / 0.43 | d0, d2: G 1.25 3 falls + dir, d2 compass 13; d1: WALK (dx 0.28 / 0.29) |
| C 87 (X2 `_s73`) | 1 / 3 | 29 / 30 / 25 | 0.44 / 0.57 / 0.41 | d0: dir at G 1.25; d1: x1.5 0 / 5 on D / C |
| C 88 (X2 `_s74`) | 3 / 3 | 18 / 23 / 22 (mean 21.0) | 0.61 / 0.52 / 0.62 | — |

| arm | students | all-pass teachers | fwd+turn ratio pooled / student median | teachers ≥ 0.65 | compass misses | WALK misses | x1.5 misses | G 1.25 misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|
| K | 5 / 9 | 1 / 3 | 0.49 / 0.22 | 1 / 3 | 1 | 0 | 0 | 4 | 35.2 |
| KL | 1 / 9 | 0 / 3 | 0.30 / 0.23 | 0 / 3 | 8 | 0 | 0 | 3 | 6.8 |
| C | 4 / 9 | 1 / 3 | 0.49 / 0.45 | 0 / 3 | 1 | 1 | 1 | 3 | 27.3 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C). Dir turn L / R at G 1.0 stay under the 150° guard (largest: K, −111°).
- **The teacher still decides the turn.** Within a teacher the three students agree to ~0.2; K's teachers are bimodal (0.77 vs
  0.1–0.2). Last night's C teachers spread 0.4–0.6, the night before 0.3–1.0.
- **Why the narrower kernel did not help (my reading, untested):** at width 0.25 a policy that does not turn at a 0.4 rad/s command
  earns exp(−(0.4/0.25)²) = 8 % and a gradient of ~1.0 per rad/s; at width 0.5 it earns 53 % with a gradient of ~1.7. The 12-11 entry's
  "a gradient at every step" holds only near the target: far from it the narrow kernel is flatter. That fits K's bimodality: teachers
  that start turning are pulled in (seed 87), those that don't stay put (86, 88).

**Verdict (pre-committed 12-11).** K: (a) no (0.49 pooled, 0.22 student median, 1 of 3 teachers ≥ 0.65); (b) 1 compass miss, yes;
(c) 5 ≥ 4, yes; (d) x1.5 0 vs 1, WALK 0 vs 1, G 1.25 4 vs 3 (within one), turns ≤ 150°, yes. **Not held, on (a) alone.** KL: (a) no,
(b) 8 no, (c) 1 < 4 no. **Not held.** No teacher displaces HL 84 (K 88 and C 88 pass on all three students with mean G 1.5 16.3 and
21.0, above 5.3).

**Decision (rule 0 and rule 4, mine).**
- **The compass reward line parks** (two nights: `--w-heading 0.5` on 12-10, `--track-w-sigma 0.25` on 12-11), by the 12-10
  pre-commit. What it has shown: neither reward reshaping moves the arm-level forward + turn ratio; the ratio is set per teacher
  (0.1–1.0 within every arm); the narrow kernel widens that spread and on LG lowers it. What it has not shown: why a teacher ends up
  turning or not (an initialisation or early-curriculum effect is the obvious guess; untested). Both flags stay on main, opt-in.
  The sigma flag is closed at 0.25; I do not run 0.35 (that branch was for "(a) rose but other checks fail").
- **Tonight is the selection night** the 12-10 pre-commit names: nine more LG teachers (`--loop-gain-range 1.0,1.45`, prec112's job
  byte-identical except `--out` / `--seed`), seeds 89–97, three stock students each. No variable. LG is the pool recipe with the
  margin: over four nights its arms' mean G 1.5 is 9.0, 3.0, 5.4, 6.8 (HL / KL included) against 27–39 for X2. The prior for a hit:
  of the eight LG teachers so far (seeds 75–82, graded 12-09 / 12-10), one turns ≥ 0.65 (seed 75: 0.68–0.79) and one nearly (76:
  0.59–0.73); four are below 0.4.
- **Get-up** stays parked under the 11-05 rule. #377 / #365 are not re-asked. `fallback.job` moves to LG seed 98
  (`prec112_…_lg145_mir_s17`); the old one (K seed 90) is saved as `fallback.job.tw25s4-20261212`.

**Tonight (2026-12-12; queued, BRANCH=main; 36 jobs, preflight PASSED 0 bad of 36).**

| jobs | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| 1212002201–236 | `robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s8` … `_s16` (seeds 89–97), each + `_s128r24`, `d1`, `d2` | LG (prec112) | none (seed draw) | some LG teachers turn ≥ 0.65 with all three students passing |

**Pre-committed** (plants and checks as on 12-11; a student passes by the 11-29 rule):
- **A teacher displaces HL 84 d1 as the candidate** if all three of its students pass, its student median forward + turn ratio is
  ≥ 0.65, and their mean G 1.5 is ≤ 5.3 (HL 84's). If several do, the lowest mean G 1.5 wins; the candidate is its student with the
  fewest G 1.5 falls. A teacher that passes on all three and turns ≥ 0.65 but with mean G 1.5 in 5.3–10 is the runner-up.
- **Report** the LG distribution over all 17 seeds (75–82, 89–97): teachers ≥ 0.65, all-pass teachers, and both together. If
  fewer than 2 of the 9 new teachers turn ≥ 0.65, selection on LG is too slow to be the method, and the next night tests a cause of the
  per-teacher turn (stated in that morning's entry) instead of more seeds.

### Night of 2026-12-12 (evaluated 2026-12-13)

**Selection on LG did not find a teacher that turns: 0 of 9 new teachers reach a forward + turn ratio of 0.65 (best 0.64). But the
ratio itself was the wrong measure.** The compass "turn" probes command only LEFT turns (`COMPASS_W` +0.4), and **every teacher since
prec86 yaws RIGHT when walking straight forward** (−0.05 to −0.41 rad/s; and left, +0.04 to +0.17, walking backward). Commanded to
turn RIGHT while walking forward (`COMPASS_W=-0.4`), the same students reach 0.51–1.12 of the command. Seed 90's students, for
example, turn left at 0.01–0.23 and right at 0.92–1.02. Over tonight's 27 students the straight-forward yaw rate predicts the left
ratio (r = 0.68). With the left and right ratios averaged, the teachers span 0.51–0.77 (left only: 0.16–0.64). **What two nights of
compass work called "the per-teacher turn" is mostly a per-teacher forward yaw bias, always to the right.** Under it the turn itself
is ~0.6 of the command and fairly even across teachers. Re-graded with right turns, the parked reward arms read differently: HL (LG +
`--w-heading 0.5`) has the best symmetric turn of any arm (0.67, 3 of 3 teachers ≥ 0.65), and no arm reduces the bias. The candidate
does not change. Tonight tests whether the asymmetric sag DR causes the bias (on HL) and replicates HL. LG's margin under gain holds for
the fifth night (mean G 1.5 7.0). Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main 82bd900 (origin verified before every job). The last teacher (`_s16`, seed 97) was capped
by the fit rule to 207M of 300M; its students are graded like the others, with that noted. **No fixer ran** (last entry 12-07).
**Merged / branched:** nothing. Main since 322e4dd gained only `tools/venv_check` in the pre-push gate (#409), a dead-code removal
and doc links; no grader, plant or training file changed. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware / host) do not bear on
stride.

**Grading.** grade.py on main 82bd900, 8 seeds, SHAPE_HZ=8: plant D (full SUB, `sag_L=6.4,sag_R=2.9`), C (x1.5, `stride1 0.24 / 0.6
refit`, play + inset sole), `COMPASS=only` on D, G 1.25 / G 1.5 on D (walk + dir), and **new this morning: `COMPASS=only COMPASS_W=-0.4`
on D** (forward headings turning right) for tonight's 27 students and for the 54 students of 12-10 / 12-11 (H, HL, K, KL, C). Outputs and
scripts (`cand.py`, `pool.py`, `armsym.py`, `bias.py`, `mkq.py`) are in `/tmp/plan1213/`. "fwd wz" = median yaw rate (rad/s) over the
straight-forward compass segments; "L" / "R" = median achieved / commanded yaw rate on the forward compass segments turning left / right;
"sym" = (L + R) / 2.

| LG seed (run `prec112_…_lg145_mir_…`) | students passing | G 1.5 d0 / d1 / d2 | fwd wz d0 / d1 / d2 | L d0 / d1 / d2 | R d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|---|
| 89 (`_s8`) | 2 / 3 | 1 / 1 / 1 | −0.08 / −0.05 / −0.02 | 0.51 / 0.60 / 0.91 | 0.61 / 0.58 / 0.55 | d0: compass 13 |
| 90 (`_s9`) | **3 / 3** | 26 / 7 / 4 (mean 12.3) | −0.23 / −0.24 / −0.23 | 0.23 / 0.01 / 0.20 | 1.01 / 1.02 / 0.92 | — |
| 91 (`_s10`) | 1 / 3 | 2 / 7 / 19 | −0.13 / −0.22 / −0.16 | 0.41 / 0.34 / 0.50 | 0.75 / 0.82 / 0.76 | d1: compass 12; d2: one dir fall at G 1.25 |
| 92 (`_s11`) | **3 / 3** | **0 / 1 / 0** (mean 0.3) | −0.06 / −0.09 / −0.10 | 0.62 / 0.43 / 0.43 | 0.51 / 0.62 / 0.61 | — |
| 93 (`_s12`) | 2 / 3 | 6 / 5 / 14 | −0.24 / −0.10 / −0.11 | 0.46 / 0.49 / 0.54 | 0.66 / 0.82 / 0.54 | d1: compass 12 |
| 94 (`_s13`) | 0 / 3 | 7 / 2 / 13 | −0.12 / −0.20 / −0.10 | 0.57 / 0.49 / 0.56 | 0.98 / 0.72 / 0.81 | all compass (9 / 11 / 11); d1, d2 G 1.25 3 / 4 falls |
| 95 (`_s14`) | 0 / 3 | 21 / 22 / 7 | −0.14 / −0.18 / −0.11 | 0.16 / 0.15 / 0.44 | 0.95 / 1.12 / 1.03 | all compass 12; d0 one dir fall at G 1.25 |
| 96 (`_s15`) | 1 / 3 | 3 / 1 / 0 | −0.15 / −0.21 / −0.10 | 0.58 / 0.64 / 0.78 | 0.83 / 0.90 / 0.86 | d0, d2: compass 13 |
| 97 (`_s16`, 207M) | 0 / 3 | 8 / 8 / 3 | −0.23 / −0.25 / −0.21 | 0.35 / 0.22 / 0.28 | 0.65 / 0.80 / 0.79 | all compass 11 |

- 12 of 27 students pass (11-29 rule); 2 of 9 teachers pass on all three (seeds 90, 92). 14 of the 15 misses include the compass (the
  left-turn probes). All 27 are 0/0 on `stride1 0.24 refit` (D and C), x1.5 0/0 on D and C, and none misses WALK. Mean G 1.5 7.0 of 56.
- **Seed 92 (`_s11`) has the best margin under gain measured on this line:** G 1.5 0 / 1 / 0 with all three students passing. Its
  turn is weak both ways (L 0.43–0.62, R 0.51–0.62, sym 0.53) and its forward bias is small (−0.06 to −0.10).
- **Seed 89 (`_s8`) has the smallest bias** (−0.02 to −0.08). Its left and right ratios are equal (0.60 / 0.58): with no bias, a
  forward turn here reaches ~0.6 of the command.

**The bias, checked on six students (seeds 75, 76, 78, 79, 81 and HL 84 d1; compass F / F turn, 8 seeds):**
- It is in the policy, not the grading plant. The straight-forward yaw rate is the same on the nominal plant (no sag terms): seed 79
  −0.37 on both, seed 75 −0.12 / −0.09. It is also unchanged with the L ankle-roll zero error removed (`zoff_La=0`): seed 79 −0.34. The
  mirrored sag (`sag_L=2.9,sag_R=6.4`) roughly halves it (seed 79 −0.20, others −0.01 to −0.07).
- It is long-standing. Every family since prec86 drifts right walking forward (family medians −0.03 to −0.20; prec86 itself −0.09).
  The mirror loss (prec107 on) did not remove it (−0.14 with, −0.03 to −0.19 without).
- It is not inherited from the init. The W arm (12-08: X2 warm-started from X2 41, whose students sit at −0.05 to −0.14) gave teachers
  at −0.20, −0.12 and −0.14.

**The parked reward arms, re-graded with right turns (forward segments, plant D; teacher values in brackets):**

| arm (night) | fwd wz | L | R | sym (teachers) |
|---|---|---|---|---|
| H, X2 + `--w-heading 0.5` (12-10) | −0.25 | 0.27 | 0.98 | 0.62 (0.73, 0.72, 0.45) |
| **HL, LG + `--w-heading 0.5` (12-10)** | −0.23 | 0.47 | 0.84 | **0.67 (0.65, 0.77, 0.66)** |
| C, X2 (12-10) | −0.19 | 0.38 | 0.81 | 0.63 (0.63, 0.52, 0.80) |
| K, X2 + `--track-w-sigma 0.25` (12-11) | −0.18 | 0.22 | 0.68 | 0.49 |
| KL, LG + `--track-w-sigma 0.25` (12-11) | −0.20 | 0.23 | 0.82 | 0.51 |
| C, X2 (12-11) | −0.13 | 0.45 | 0.71 | 0.60 |
| LG (12-12, nine seeds) | −0.14 | 0.46 | 0.80 | 0.58 (0.51–0.77; 2 of 9 ≥ 0.65) |

- The narrow rate kernel lowers the symmetric turn as well (K / KL 0.49 / 0.51 against C 0.60). Its closure stands.
- The heading kernel does not reduce the bias (H −0.25, HL −0.23 against C −0.19). On LG it gives the best symmetric turn so far:
  all three HL teachers are at ≥ 0.65, against 2 of 9 LG teachers tonight. That is one night of three seeds, read after the fact. It
  needs a replicate before it counts.

**Verdict (pre-committed 12-12).** No teacher displaces HL 84 d1: none has a left ratio ≥ 0.65. The two all-pass teachers turn 0.20
(seed 90) and 0.43 (seed 92). On the symmetric measure they are at 0.56 and 0.53, so neither would displace it there either. **The
candidate stays HL seed 84's d1** (`robot_legs_prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05_s1_s128r24d1`: sym 0.77 on its teacher,
fwd wz −0.12 on its own student, G 1.5 3 of 56). LG over all 17 seeds (75–82, 89–97), on the left ratio: 1 teacher ≥ 0.65 (seed 75), 4 all-pass
teachers (75, 82, 90, 92), 1 both. **0 of the 9 new teachers turned ≥ 0.65, below the pre-committed 2, so selection on LG stops and
tonight tests a cause.**

**Decision (rule 0 and rule 4, mine).**
- **The stated cause: a forward yaw bias, always to the right, set per teacher.** The left-turn probes read it as a turn deficit.
  Tonight's test asks whether the asymmetric foot-off sag DR (`--footoff-sag L=3.2:9.6,R=1.45:4.35`, the robot's 11-16 asymmetry)
  trains it. That is the only systematic left/right asymmetry in the training recipe; every other DR term is symmetric. The mirrored
  grading plant halving the bias points the same way. A symmetric sag DR is not the robot's measured plant, so this arm is a cause
  test and not a recipe candidate unless it also passes on D.
- **The test is built on HL, not LG.** The symmetric re-grade makes HL the strongest recipe on turning (0.67, 3 of 3 teachers), and it
  is the candidate's recipe. So the arms are SH = HL + symmetric sag, HL replicated at new seeds (SH's parent, and the replicate the HL
  result needs), and LG as the control.
- **The compass grading changes from this morning on:** every student is graded with right turns too (`COMPASS_W=-0.4`, forward
  headings), and "fwd wz" is reported. The 11-29 pass rule is unchanged tonight so the counts stay comparable. Its compass criterion
  counts left-turn probes and so carries the bias; I note that in the table, and changing the rule is a later decision.
- The compass reward line stays parked for new reward variables. HL is replicated, not extended. `--track-w-sigma` stays closed.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked. `fallback.job` moves to HL at seed 102
  (`prec114_…_h05_s8`); the old one (LG seed 98) is saved as `fallback.job.lg145s17-20261213`.

**Tonight (2026-12-13; queued, BRANCH=main; 48 jobs, preflight PASSED 0 bad of 48).** Each teacher is 300M and byte-identical to LG's
12-12 job except `--out` / `--seed` and the arm's variable; each is followed by three stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seeds 98 / 99 / 100; 101 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1213002201–236 | SH | `prec117_walk_sagsym_vol_i86_vref_lg145_mir_h05` (+ `_s1`, `_s2`; `_s3`) | HL, same seed | `--footoff-sag L=2.3:7.0,R=2.3:7.0` (symmetric, same mean sag) | the straight-forward yaw bias goes to ~0 |
| | HL | `prec114_…_lg145_mir_h05_s4`, `_s5`, `_s6` (`_s7`) | HL | none (seed) | the symmetric turn replicates (≥ 0.65 on 2 of 3 teachers) |
| | C | LG `prec112_…_lg145_mir_s17`, `_s18`, `_s19` (`_s20`) | LG | none (seed) | the control at the same seeds |
| 1213002237–248 | extras | SH, HL, C at seed 101 | as above | as above | reported, not counted |

Order SH, HL, C per seed, counted seeds first. At ~52 min a block the nine counted blocks end around 06:00. The extras will mostly not
fit, and run first tomorrow night if no plan replaces them.

**Pre-committed** (plants and checks as on 12-12 plus the right-turn compass; a student passes by the 11-29 rule):
- **(a) The sag DR is the cause** if SH's 9-student median fwd wz is within ±0.05 rad/s **and** at least 2 of 3 SH teachers (median of
  their students) are within ±0.08, while HL at the same seeds has a median ≤ −0.10. If HL itself is within ±0.05, the test is void
  (no bias to remove), and it is re-run at three new seeds.
- **(b) HL replicates** if at least 2 of its 3 new teachers have sym ≥ 0.65 **and** its 9-student median sym is above C's at the same
  seeds, with no more x1.5 or WALK misses than C and at most one more G 1.25 miss.
- **If (a) holds:** the asymmetric sag DR trains the bias. The next night weighs how to keep the robot's measured asymmetry without
  the yaw cost, and SH is graded as a recipe candidate (it must also pass on D). **If (a) fails:** the sag DR is not the cause, and the
  next candidate is the imitation reference. On a CPU day first, I replay `--mimic-volume-ref` open-loop on the plant and measure its
  forward yaw before any night is spent on it.
- **If (b) holds**, HL replaces LG as the recipe (it is already `fallback.job`). If not, LG stays the recipe and HL teachers stay in
  the pool.
- **A teacher displaces HL 84 d1** if all three of its students pass, their median sym is ≥ 0.65, their median |fwd wz| is ≤ 0.10, and
  their mean G 1.5 is ≤ 5.3. If several do, the lowest mean G 1.5 wins.

### Night of 2026-12-13 (evaluated 2026-12-14)

**A symmetric sag DR does not remove the forward yaw bias (SH −0.17 rad/s, HL −0.16, C −0.15), and HL does not replicate its turn
(1 of 3 teachers at sym ≥ 0.65). Both pre-committed tests fail. The bias also does not come from the imitation reference (#137, the
open-loop check run overnight) or the plant's non-mirrored leg CoMs (re-grade this morning). It does follow the init: the lineage
root prec16 has no bias (+0.00), and the four prec86 seeds trained from it split both ways (−0.21, +0.11, +0.16, −0.06). Every
teacher since 11-17 has warm-started from prec86 seed 0, the −0.21 one. Tonight tests whether the bias is inherited from that init,
with no new code: LG warm-started from the left-biased prec86 seed 2 (IL) and from the least-biased seed 3 (IZ), against LG (C).**
HL 84 d1 stays the candidate. Simulation only. The robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main 8bd43e9 (origin verified before every job). The seed-101 extras (12 jobs) did not fit
(05:52, 100M of 300M). This morning they went to `queue/held/` (`WHY-1213-extras-seed101.txt`), because both tests are decided on
the counted seeds. **No fixer ran** (last entry 12-07). **Merged / branched:** nothing. Since 82bd900, main gained only the 12-13
results card and this ledger; no grader, plant or training file changed. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware /
host) do not bear on stride. Config check: SH `footoff_sag` L = R = [2.3, 7.0] with `w_heading` 0.5; HL the asymmetric sag with
`w_heading` 0.5; C the asymmetric sag, no heading; all loop gain [1.0, 1.45].

**Grading.** grade.py on main 8bd43e9, 8 seeds, SHAPE_HZ=8, on plant D (full SUB, `sag_L=6.4,sag_R=2.9`) and C (x1.5, `stride1 0.24 /
0.6 refit`, play + inset sole). Also `COMPASS=only` (left turns) and `COMPASS=only COMPASS_W=-0.4` (right turns), both on D, and G 1.25
/ G 1.5 on D (walk + dir). That covers all 27 students. Outputs and scripts (`cand.py`, `bias.py`, `mkq.py`, `run.sh`) are in
`/tmp/plan1214/`. "fwd" = median yaw rate (rad/s, + = left) on the straight-forward compass segments; L / R = achieved / commanded
yaw rate turning left / right while walking forward; sym = (L + R) / 2.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd d0 / d1 / d2 | sym d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|
| SH 98 (`prec117_walk_sagsym_vol_i86_vref_lg145_mir_h05`) | 1 / 3 | 3 / 8 / 2 | −0.27 / −0.16 / −0.19 | 0.82 / 0.79 / 0.81 | d0: dir at G 1.25; d2: WALK + dir at G 1.25 |
| SH 99 (`_h05_s1`) | 1 / 3 | 4 / 8 / 0 | −0.09 / −0.17 / −0.19 | 0.29 / 0.50 / 0.50 | d0, d1: compass 13 |
| SH 100 (`_h05_s2`) | **3 / 3** | 3 / 5 / 11 (mean 6.3) | −0.17 / −0.09 / −0.09 | 0.65 / 0.84 / 0.60 | — |
| HL 98 (`prec114_…_lg145_mir_h05_s4`) | 1 / 3 | 9 / 15 / 8 | −0.21 / −0.20 / −0.23 | 0.71 / 0.85 / 0.72 | d0: compass 13; d1: compass 13, side L lost at G 1.0 (dy +0.11) |
| HL 99 (`_h05_s5`) | 2 / 3 | 1 / 2 / 7 | −0.03 / −0.16 / −0.11 | 0.63 / 0.48 / 0.44 | d2: dir at G 1.25 |
| HL 100 (`_h05_s6`) | 2 / 3 | 2 / 2 / 0 | −0.16 / −0.13 / −0.14 | 0.60 / 0.60 / 0.57 | d1: compass 13 |
| C 98 (LG `_s17`) | **3 / 3** | 3 / 12 / 6 (mean 7.0) | −0.21 / −0.20 / −0.11 | 0.70 / 0.68 / 0.80 | — |
| C 99 (LG `_s18`) | 2 / 3 | 2 / 1 / 2 | −0.14 / −0.15 / −0.12 | 0.57 / 0.40 / 0.58 | d0: G 1.25 8 falls + dir |
| C 100 (LG `_s19`) | 2 / 3 | 1 / 0 / 10 | −0.15 / −0.17 / −0.40 | 0.51 / 0.69 / 0.77 | d0: G 1.25 5 falls + dir |

| arm | students | all-pass teachers | fwd (9-student median; teachers) | sym (median; teachers ≥ 0.65) | compass misses | WALK | x1.5 | G 1.25 / dir misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|
| SH | 5 / 9 | 1 / 3 | −0.17 (−0.19, −0.17, −0.09) | 0.65 (2 / 3) | 2 | 1 | 0 | 2 | 4.9 |
| HL | 5 / 9 | 0 / 3 | −0.16 (−0.21, −0.14, −0.14) | 0.60 (1 / 3) | 3 | 0 | 0 | 2 | 5.1 |
| C | 7 / 9 | 1 / 3 | −0.15 (−0.20, −0.15, −0.15) | 0.68 (2 / 3) | 0 | 0 | 0 | 2 | 4.1 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C) and x1.5 0/0 on D and C. Dir turn L / R at G 1.0 stay under the 150°
  guard (largest: SH, −103°). LG's margin under gain holds for the sixth night (all three arms at mean G 1.5 4.1–5.1 of 56).
- Backward walking yaws left in every arm (SH +0.03, HL +0.17, C +0.10 median): the same right-forward / left-backward pattern as on
  12-12. Under the symmetric sag it is smaller backward (+0.00 to +0.10) but unchanged forward.

**Verdict (pre-committed 12-13).**
- **(a) The sag DR is not the cause.** SH's 9-student median is −0.17 (bar ±0.05), and 0 of its 3 teachers are within ±0.08 (−0.19, −0.17,
  −0.09). HL at the same seeds is −0.16 (≤ −0.10), so the test is valid. **Not held.**
- **(b) HL does not replicate.** 1 of 3 new teachers is at sym ≥ 0.65 (bar 2), and its median sym 0.60 is below C's 0.68. **Not held.**
  LG stays the recipe. HL's 12-12 result (3 of 3 teachers) was one night and three seeds, read after the fact; it does not repeat.
- **No teacher displaces HL 84 d1.** SH 100 passes on all three students with sym 0.65 and |fwd| 0.09, but its mean G 1.5 is 6.3 (bar
  5.3). C 98 passes on all three with mean G 1.5 7.0 and fwd −0.20.

**The cause, checked on CPU this morning and overnight (rule 4: what the line has and has not shown).**
- **Not the imitation reference.** The open-loop check (#137 comment, 12-14 ~01:28, `/tmp/ref137/`) found the reference exactly
  mirror-symmetric (≤ 5e-14°) and its open-loop yaw on a symmetric plant ≤ 0.02 rad/s. The asymmetric sag turns the open-loop
  reference LEFT going forward, the opposite sign to the teachers. The 12-13 fallback ("the next candidate is the imitation
  reference") is therefore closed without spending a night.
- **Not the plant's non-mirrored leg CoMs.** That check also found that the as-built leg links are copies, not mirror images (hip
  CoM y = +5.0 mm on both sides, thigh and shin +1.8, ankle block +1.3; torso −1.0). I built a plant with the right leg's CoMs and
  inertia frames mirrored and the torso centred (`build/v6/sim/bimo_biped_v6legs_meas_sole_commir.xml` in the planner worktree, not
  committed). I re-graded six students on it, compass only, plant D otherwise. fwd moved by at most 0.016 (e.g. LG s19 d2 −0.395 →
  −0.379, HL 84 d1 −0.229 → −0.225).
- **It follows the init.** Compass (left turns), on the nominal meas-sole plant (no sag terms), 8 seeds:

  | student | init | fwd | back | L |
  |---|---|---|---|---|
  | prec16 `_s128r24` (root) | — | **+0.00** | −0.04 | 0.88 |
  | prec72 `walk_pp` seeds 0 / 1 / 2 (play plant, no sag) | prec16 line | −0.17 / +0.10 / −0.16 | +0.10 / +0.18 / +0.13 | 0.36 / 0.75 / 0.68 |
  | prec86 `walk_sagdr` seed 0 (seed 14) | prec16 | **−0.21** | +0.14 | 0.53 |
  | prec86 `_s1` (seed 15) | prec16 | +0.11 | +0.05 | 0.92 |
  | prec86 `_s2` (seed 16) | prec16 | **+0.16** | +0.14 | 1.02 |
  | prec86 `_s3` (seed 17) | prec16 | −0.06 | +0.06 | 0.69 |

  The forward yaw is a symmetry break whose sign is set per training seed. Every job since 11-17 has `--init-from
  robot_legs_prec86_walk_sagdr`, i.e. seed 0. That is how one seed's right drift became "every teacher since prec86". The W arm
  (12-08, warm-started from an X2 student at −0.05 to −0.14) gave −0.12 to −0.20, which fits a right-biased basin that warm starts
  do not leave. What this has not shown: that the sign actually transfers through a 300M warm start. Tonight tests that.
- **A grading note.** HL 84 d1 reads fwd −0.23 on today's compass grade (8 seeds, plant D). The 12-13 entry gave it −0.12, from the
  `biasR_D` run. I did not resolve the difference this morning. The candidate rule's |fwd| ≤ 0.10 bar would not hold for it on
  today's number either way. It stays the candidate on its margin and turn.

**Decision (rule 0 and rule 4, mine).**
- **The sag-DR cause is closed** (SH, one night, three seeds: no change). The bias line has run one night (12-13). Tonight is its
  second, testing a stated cause (the init), so rule 4's three-night stop does not bite yet.
- **Tonight: the init test.** Three arms, LG's 12-13 job byte-identical except `--out`, `--seed` and the arm's `--init-from`:
  **IL** = LG warm-started from `robot_legs_prec86_walk_sagdr_s2` (fwd +0.16, left), **IZ** = from `robot_legs_prec86_walk_sagdr_s3`
  (fwd −0.06), **C** = LG (prec86 seed 0). The prec86 seeds share prec86's recipe exactly (only `seed` differs in config.json), so
  the warm starts are drop-in. No new code.
- HL is not adopted (b). The heading kernel stays parked. Its teachers stay in the candidate pool.
- **The compass pass rule** stays the 11-29 one tonight (left-turn probes) so counts stay comparable. If the init test holds, the
  next morning changes it to the symmetric measure, because the left-only probe then reads an artefact of one checkpoint.
- Get-up stays parked under the 11-05 rule. #377 / #365 are not re-asked. `fallback.job` moves to LG at seed 107 (`prec112_…_s25`);
  the old one (HL seed 102) is saved as `fallback.job.h05s8-20261214`.

**Tonight (2026-12-14; queued, BRANCH=main; 48 jobs, preflight PASSED 0 bad of 48).** Each teacher is 300M and is followed by three
stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seeds 103 / 104 / 105; 106 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1214002201–236 | IL | `prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2` (+ `_s1`, `_s2`; `_s3`) | LG | `--init-from robot_legs_prec86_walk_sagdr_s2` | the bias is inherited: fwd flips to > 0 |
| | IZ | `prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3` (+ `_s1`, `_s2`; `_s3`) | LG | `--init-from robot_legs_prec86_walk_sagdr_s3` | an unbiased init keeps \|fwd\| ≤ 0.08 |
| | C | LG `prec112_…_lg145_mir_s21`, `_s22`, `_s23` (`_s24`) | LG | none (seed) | the control at the same seeds (fwd ≤ −0.10) |
| 1214002237–248 | extras | IL, IZ, C at seed 106 | as above | as above | reported, not counted |

Order IL, IZ, C per seed, counted seeds first. At ~52 min a block the nine counted blocks end around 06:00.

**Pre-committed** (plants and checks as on 12-13; a student passes by the 11-29 rule):
- **(i) The bias is inherited** if IL's 9-student median fwd is > +0.05 **and** at least 2 of its 3 teachers (median of their students)
  are > 0, while C's median is ≤ −0.10. If C is within ±0.05, the test is void (no bias to compare), and it is re-run at new seeds.
- **(ii) IZ is a usable unbiased init** if its 9-student median |fwd| is ≤ 0.08, at least 2 of 3 teachers are within ±0.10, and it
  passes at least as many students as C, with no more x1.5 or WALK misses and at most one more G 1.25 miss.
- **If (i) holds:** the bias is the init's. If (ii) also holds, IZ's init becomes the recipe's (LG + `--init-from …_s3`), it is
  replicated the next night at three new seeds against C, and the compass rule changes to the symmetric measure. If (ii) fails, the
  next night tries an init from prec16 (the unbiased root), after a CPU check that the recipe warm-starts from it.
- **If (i) fails** (IL also yaws right): the bias is trained, not inherited. On a CPU day first I mirror-test the MJX env step
  (mirrored state + mirrored action → mirrored next state and reward) before another night is spent. That would be the line's night 3,
  so after it the line stops by default (rule 4).
- **A teacher displaces HL 84 d1** if all three of its students pass, their median sym is ≥ 0.65, their median |fwd| is ≤ 0.10, and
  their mean G 1.5 is ≤ 5.3. If several do, the lowest mean G 1.5 wins.

### Night of 2026-12-14 (evaluated 2026-12-15)

**The forward yaw bias is not inherited from the init. LG warm-started from the left-yawing prec86 seed 2 (IL) still yaws right
(teachers −0.11 / −0.14 / −0.07 rad/s), as does LG from prec86 seed 3 (IZ, −0.12 / −0.17 / −0.27) and LG itself (C, −0.25 / −0.09
/ −0.12). Both pre-committed tests fail: the recipe trains the bias, whatever the start. As pre-committed, the bias line spends no
night until the MJX env step is mirror-tested on CPU (#413, `agent:daytime`). Tonight replicates the three arms at new seeds instead,
with no new variable, because IL passed the most students (6 / 9 vs C 3 / 9).** HL 84 d1 stays the candidate. Simulation only; the
robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main 1541569 (origin verified before every job). The last counted teacher (C `_s23`) was capped
by the fit rule at 260M of 300M. The seed-106 extras (12 jobs, 1214002237–248) did not fit (05:54, 91M of 300M) and stay queued: they
run first tonight and now count (below). **No fixer ran** (last entry 12-07). **Merged / branched:** nothing; main has gained only the
12-14 card and ledger since 8bd43e9, and no grader, plant or training file changed. Open PRs #408 (CAD), #383, #360, #355, #325
(firmware / host) do not bear on stride. Config check: the three arms' job lines are identical except `--out`, `--seed` and
`--init-from` (asserted by `/tmp/plan1215/mkq.py`).

**Grading.** As on 12-14: grade.py on main 1541569, 8 seeds, SHAPE_HZ=8, plant D (full SUB, `sag_L=6.4,sag_R=2.9`) and C (x1.5,
`stride1 0.24 / 0.6 refit`, play + inset sole); `COMPASS=only` (left turns) and `COMPASS=only COMPASS_W=-0.4` (right turns) on D; G 1.25 /
G 1.5 on D (walk + dir). All 27 students. Outputs and scripts in `/tmp/plan1215/`. fwd / L / R / sym as defined on 12-13.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd d0 / d1 / d2 | sym d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|
| IL 103 (`prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2`) | **3 / 3** | 3 / 5 / 5 (mean 4.3) | −0.14 / −0.11 / −0.11 | 0.33 / 0.29 / 0.36 | — |
| IL 104 (`_i86s2_s1`) | 1 / 3 | 8 / 4 / 0 | −0.02 / −0.14 / −0.19 | 0.54 / 0.62 / 0.61 | d0: G 1.25 8 falls + dir; d2: compass 13 |
| IL 105 (`_i86s2_s2`) | 2 / 3 | 10 / 10 / 21 | +0.00 / −0.10 / −0.07 | 0.87 / 0.77 / 0.71 | d2: compass 10, side L short at G 1.0 (dy +0.18) |
| IZ 103 (`prec119_…_lg145_mir_i86s3`) | 1 / 3 | 3 / 5 / 2 | −0.17 / −0.12 / −0.05 | 0.72 / 0.76 / 0.70 | d0: G 1.25 8 falls + dir; d1: G 1.25 3 falls + dir |
| IZ 104 (`_i86s3_s1`) | 2 / 3 | 1 / 4 / 6 | −0.18 / −0.17 / −0.14 | 0.66 / 0.67 / 0.65 | d2: compass 13 |
| IZ 105 (`_i86s3_s2`) | 1 / 3 | 0 / 0 / 0 | −0.27 / −0.27 / −0.23 | 0.56 / 0.60 / 0.47 | d1, d2: compass 12 / 13 |
| C 103 (LG `_s21`) | 0 / 3 | 0 / 14 / 18 | −0.23 / −0.25 / −0.30 | 0.50 / 0.55 / 0.51 | compass 13 / 13 / 12 |
| C 104 (LG `_s22`) | 2 / 3 | 15 / 12 / 3 | −0.20 / −0.04 / −0.09 | 0.54 / 0.40 / 0.35 | d0: G 1.25 6 falls + dir |
| C 105 (LG `_s23`, 260M) | 1 / 3 | 3 / 6 / 8 | −0.18 / −0.06 / −0.12 | 0.64 / 0.66 / 0.63 | d0, d2: compass 13 |

| arm | students | all-pass teachers | fwd (9-student median; teachers) | sym (median; teachers ≥ 0.65) | compass misses | WALK | x1.5 | G 1.25 / dir misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|
| IL | **6 / 9** | 1 / 3 | −0.11 (−0.11, −0.14, −0.07) | 0.61 (1 / 3) | 2 | 0 | 0 | 2 | 7.3 |
| IZ | 4 / 9 | 0 / 3 | −0.17 (−0.12, −0.17, −0.27) | 0.66 (2 / 3) | 3 | 0 | 0 | 2 | **2.3** |
| C | 3 / 9 | 0 / 3 | −0.18 (−0.25, −0.09, −0.12) | 0.54 (0 / 3) | 5 | 0 | 0 | 1 | 8.8 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C) and x1.5 0/0 on D and C. No WALK misses.
- Backward walking yaws left again in every arm (median +0.08 to +0.11), except IL 105, whose three students yaw right backward
  (−0.06 to −0.08) and are the straightest forward (−0.10 to +0.00) with the best turns (sym 0.71–0.87).
- C this night is weaker than C on 12-13 (3 / 9 vs 7 / 9 passing, same recipe, other seeds): the spread between nights of the same arm
  is as large as the spread between arms. IL's 6 / 9 is one night.

**Verdict (pre-committed 12-13).**
- **(i) The bias is inherited: not held.** IL's 9-student median is −0.11 (bar > +0.05), and 0 of its 3 teachers is > 0. C is −0.18
  (≤ −0.10), so the test is valid. A +0.16 start ends at −0.11 after 300M: the recipe trains the bias. What the init did change is the
  spread: IL is the least biased arm, and its seed 105 is nearly straight.
- **(ii) IZ is a usable unbiased init: not held.** Its median |fwd| is 0.17 (bar 0.08) and 1 of 3 teachers is within ±0.10. It passes more
  students than C (4 vs 3) and has the best margin under gain (mean G 1.5 2.3 vs 8.8), which is reported, not acted on.
- **No teacher displaces HL 84 d1.** Only IL 103 passes on all three students, and its median sym is 0.33.

**Decision (rule 0 and rule 4, mine).**
- **The bias line pauses, as pre-committed.** It has run two nights (12-13 sag DR, 12-14 init); both causes are closed. The 12-13 plan said
  that if (i) failed, the MJX env step is mirror-tested on CPU before another night is spent. That is #413, labelled `agent:daytime` (the
  08:15 run): the LG env with nominal DR and symmetric sag, a state and its mirror stepped with mirrored actions, every reward term and
  the reference compared. Why that test: the command sampler is sign-symmetric (checked this morning: `_sample_cmd_ext`, `volume_cmd`),
  and the mirror loss forces an equivariant policy, so an env asymmetry would push every seed the same way, which is what the
  three arms show. If #413 finds an asymmetric term, its fix gets the line's third night. If the env is mirror-exact, the line stops
  (rule 4) and the bias is handled by grading (the symmetric turn measure) rather than training.
- **Tonight: a replicate, not a variable.** IL, IZ and C again, byte-identical to 12-14 except `--out` / `--seed`, at seeds 106 (already
  queued from 12-14), 107 and 108 (counted), and 109 (extra). No new code, no new flag. It checks whether IL's pass count and IZ's
  margin are real; a single night has not been enough to tell (C went 7 / 9 → 3 / 9 between two nights).
- **The compass pass rule** stays the 11-29 one (left turns) so counts stay comparable; the symmetric measure is reported beside it.
- Get-up stays parked under the 11-05 rule. `fallback.job` moves to IL at seed 110 (`prec118_…_i86s2_s7`); the old one (LG seed 107)
  is saved as `fallback.job.lg145s25-20261215`.

**Tonight (2026-12-15; BRANCH=main; 48 jobs = the 12 seed-106 jobs left from 12-14 + 36 new; preflight PASSED 0 bad of 48).** Each teacher
is 300M with three stock distils (seeds 0, 1, 2):

| jobs | arm | runs (seeds 106 / 107 / 108; 109 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1214002237–248 | IL, IZ, C | `…_i86s2_s3`, `…_i86s3_s3`, LG `_s24` (seed 106) | LG | as below | as below |
| 1215002201–224 | IL | `prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s4`, `_s5` (`_s6` extra) | LG | `--init-from robot_legs_prec86_walk_sagdr_s2` | IL passes more students than C |
| | IZ | `prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s4`, `_s5` (`_s6` extra) | LG | `--init-from robot_legs_prec86_walk_sagdr_s3` | IZ has more margin under gain than C |
| | C | LG `prec112_…_lg145_mir_s25`, `_s26` (`_s27` extra) | LG | none (seed) | the control at the same seeds |
| 1215002225–236 | extras | IL, IZ, C at seed 109 | as above | as above | reported, not counted |

At ~52 min a block, the nine counted blocks end around 06:00; the seed-109 extras will mostly wait for the next night.

**Pre-committed** (plants and checks as on 12-14; a student passes by the 11-29 rule; counted seeds 106–108):
- **(P) IL's lead holds** if IL passes at least 2 more of its 9 students than C does, and at least 2 of its 3 teachers have ≥ 2 passing
  students. If it holds, IL's init (`--init-from robot_legs_prec86_walk_sagdr_s2`) becomes the recipe's. If not, LG stays.
- **(Q) IZ's margin holds** if IZ's mean G 1.5 is at least 3 below C's, and at least 2 of its 3 teachers have a mean G 1.5 below C's
  median teacher. If (Q) holds and (P) does not, IZ's init becomes the recipe's; if both hold, the arm with more passing students
  over the two nights.
- **The bias** (fwd per arm) is reported; it decides nothing tonight. The next bias-line step comes from #413.
- **A teacher displaces HL 84 d1** by the 12-13 rule (all three students pass, median sym ≥ 0.65, median |fwd| ≤ 0.10, mean G 1.5 ≤ 5.3).

### Night of 2026-12-15 (evaluated 2026-12-16)

**IL's lead replicates: LG warm-started from prec86 seed 2 passes 7 / 9 students at seeds 106–108, against the control's 2 / 9 (over
the two nights 13 / 18 vs 5 / 18), and all three IL teachers have at least two passing students. Pre-committed test (P) holds, so IL's
init (`--init-from robot_legs_prec86_walk_sagdr_s2`) becomes the recipe's. IZ's margin under gain does not repeat (Q fails: mean G 1.5
10.3 vs C 8.4, it was 2.3 on 12-14). #413 found the MJX env step mirror-exact. It located the trained part of the forward yaw in the
mirror loss's residual (π's own share −0.11 on a symmetric grader). Removing the grader's L ankle-roll zero (−2.12°) moves this
morning's students only 0.00–0.07. Tonight is the bias line's third and last night (rule 4). It tests the trained share on the IL
recipe, `--w-mirror-loss` 10 and 3 against IL's 1.0.** HL 84 d1 stays
the candidate. Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main af85083 (origin verified before every job). The last counted teacher (C `_s26`) was capped
by the fit rule at 270M of 300M. The seed-109 extras (12 jobs, 1215002225–236) did not fit (05:52, 100M of 300M). They are held this
morning (`queue/held/WHY-1215-extras-seed109.txt`): both tests are decided on the counted seeds. **No fixer ran** (last entry 12-07).
**Merged / branched:** nothing by me. Main gained #414 (`sim/mjx/env_mirror.py`, `tests/test_env_mirror.py`, the mirror-image policy
writer and a symmetrized-plant XML writer) on 12-15. It is test and analysis code: no training, plant or grader file changed, so
comparisons with earlier nights hold. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware / host) do not bear on stride.

**Grading.** As on 12-15: grade.py on main af85083, 8 seeds, SHAPE_HZ=8, plant D (full SUB, `sag_L=6.4,sag_R=2.9`) and C (x1.5,
`stride1 0.24 / 0.6 refit`, play + inset sole); `COMPASS=only` (left turns) and `COMPASS=only COMPASS_W=-0.4` (right turns) on D; G 1.25 /
G 1.5 on D (walk + dir). New this morning, reported beside D (#413's caution): the compass on D with `zoff_La=0`, the fit plant's L
ankle-roll zero removed ("fwd z0"). All 27 students. Outputs and scripts in `/tmp/plan1216/`. fwd / L / R / sym as defined on 12-13.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd d0 / d1 / d2 | sym d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|
| IL 106 (`prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s3`) | 2 / 3 | 3 / 1 / 7 | −0.29 / −0.25 / −0.23 | 0.69 / 0.63 / 0.73 | d0: compass 12 |
| IL 107 (`_i86s2_s4`) | **3 / 3** | 2 / 4 / 1 (mean 2.3) | −0.19 / −0.17 / −0.14 | 0.41 / 0.45 / 0.48 | — |
| IL 108 (`_i86s2_s5`) | 2 / 3 | 1 / 0 / 1 | −0.11 / −0.16 / −0.13 | 0.54 / 0.61 / 0.63 | d0: compass 13 |
| IZ 106 (`prec119_…_lg145_mir_i86s3_s3`) | **3 / 3** | 9 / 14 / 11 (mean 11.3) | −0.11 / −0.05 / −0.17 | 0.68 / 0.77 / 0.71 | — |
| IZ 107 (`_i86s3_s4`) | 1 / 3 | 15 / 10 / 9 | −0.03 / −0.15 / −0.11 | 0.84 / 0.83 / 0.85 | d0: dir at G 1.25; d1: G 1.25 4 falls + dir |
| IZ 108 (`_i86s3_s5`) | 1 / 3 | 13 / 0 / 12 | −0.12 / −0.11 / −0.16 | 0.68 / 0.64 / 0.57 | d0: side L short at G 1.0 (dy +0.16), compass 12; d2: compass 13 |
| C 106 (LG `_s24`) | 0 / 3 | 3 / 5 / 13 | −0.24 / −0.23 / −0.29 | 0.60 / 0.49 / 0.47 | compass 11 / 12 / 13 |
| C 107 (LG `_s25`) | 0 / 3 | 12 / 8 / 20 | −0.21 / −0.15 / −0.19 | 0.49 / 0.61 / 0.58 | compass 11 / 12 / 13 |
| C 108 (LG `_s26`, 270M) | 2 / 3 | 4 / 6 / 5 | −0.10 / −0.06 / −0.09 | 0.70 / 0.57 / 0.65 | d2: G 1.25 4 falls + dir |

| arm | students | all-pass teachers | fwd (9-student median; teachers) | fwd z0 (median; teachers) | sym (median; teachers ≥ 0.65) | compass misses | WALK | x1.5 | G 1.25 / dir misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|---|
| IL | **7 / 9** | 1 / 3 | −0.17 (−0.25, −0.17, −0.13) | −0.13 (−0.21, −0.07, −0.12) | 0.61 (1 / 3) | 2 | 0 | 0 | 0 | **2.2** |
| IZ | 5 / 9 | 1 / 3 | −0.11 (−0.11, −0.11, −0.12) | −0.04 (−0.04, −0.09, −0.04) | 0.71 (2 / 3) | 2 | 0 | 0 | 3 | 10.3 |
| C | 2 / 9 | 0 / 3 | −0.19 (−0.24, −0.19, −0.09) | −0.20 (−0.34, −0.20, −0.12) | 0.58 (1 / 3) | 6 | 0 | 0 | 1 | 8.4 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C) and x1.5 0/0 on D (one C student 0/1 on plant C, within the bar). No WALK
  misses.
- C's six compass misses are left turns (L 0.06–0.36 on `_s24` / `_s25`, while their right turns reach 0.82–0.93): the right drift
  eats the left turn, as on 12-13. IL's left turns are 0.30–0.50 and IZ's 0.50–1.01.
- **Over the two nights** (seeds 103–108): IL 13 / 18 students, 5 of 6 teachers with ≥ 2 passing; IZ 9 / 18; C 5 / 18. Mean G 1.5: IL
  7.3 then 2.2, IZ 2.3 then 10.3, C 8.8 then 8.4. The pass count repeats; the margin ranking does not.

**Verdict (pre-committed 12-15).**
- **(P) IL's lead holds.** IL passes 7 of 9 students, C 2 of 9 (bar: at least 2 more), and all 3 IL teachers have ≥ 2 passing students
  (bar: 2 of 3). **Held.** IL's init becomes the recipe's: the recipe is now LG with `--init-from robot_legs_prec86_walk_sagdr_s2`.
  Why it helps is not shown: IL still yaws right (−0.17), so it is not the bias. It is a better start for this recipe, measured on 18
  students over two nights.
- **(Q) IZ's margin holds: not held.** IZ's mean G 1.5 is 10.3 against C's 8.4 (bar: at least 3 below). The 12-14 margin was one night.
- **No teacher displaces HL 84 d1.** IL 107 and IZ 106 pass on all three students. IL 107's median sym is 0.45 (bar 0.65). IZ 106's median
  |fwd| is 0.11 (bar 0.10) and its mean G 1.5 is 11.3 (bar 5.3).

**#413 (CPU, 12-15, merged as #414), what it settles for the bias line.**
- The MJX env step is mirror-exact: state ≤ 1.4e-11 over 50 steps, every reward term ≤ 1.2e-9, reference ≤ 9e-16. The command sampler
  is symmetric (12-15). So no env term pushes every seed the same way.
- On the grading plant D, student π (`…_s21_s128r24`) reads −0.23 and its exact mirror image π_M −0.17. The env share is
  (π + π_M)/2 = −0.20 and the policy's own share is −0.03. Most of the env share is the fit plant's L ankle-roll zero
  (`zoff_La` −2.12°): with it removed the env share is −0.08. With the grader fully symmetric, the policy share is −0.11. That is the
  mirror loss's residual (equivariance error 0.026 rms at w = 1).
- The training zero-offset DR is uniform ±2° per servo (`env_mjx.py`, `zero_offset_deg`), so the grader's −2.12° lies just outside
  anything a teacher has seen.
- This morning's z0 compass (table above) is the same measure without that one term. It moves the arm medians by +0.04 (IL), +0.07
  (IZ) and −0.01 (C); the largest single student moves by 0.13. For these policies the offset is a small share of their own forward
  yaw. A wider zero-offset DR could at most close that share, so I dropped the ZO arm (`--zero-offset-deg 3`) I had drafted, before
  preflight was final. IZ is nearly straight on z0 (−0.04, teachers −0.04 / −0.09 / −0.04, sym 0.75): its students' right drift on D
  comes mostly from the offset. That is reported, not acted on: IZ passes 9 / 18 over two nights.

**Decision (rule 0 and rule 4, mine).**
- **IL's init joins the recipe** (P, pre-committed). Tonight's control is IL.
- **The bias line gets its third and last night.** The 12-13 pre-commit said that if the env was mirror-exact, the line would stop and the
  bias would be left to grading. That was written before #413 located the policy's share in the mirror loss's residual, which one
  existing flag tests. Rule 4 allows one more night to test a stated cause, so I give it that night. After it the line adds no more
  variables whatever the result, and the bias is reported on the symmetric measure and the z0 compass.
- The weight 10 is #413's suggestion. Only w = 1.0 has ever been run (prec20, 11-08, onward), so the second arm is the dose between them
  (w = 3). It tells whether the effect scales, and it is the fallback if 10 costs passes. On 12-15 the teachers' `sym_loss` ended at
  0.003 (pre-tanh MSE, ~0.055 rms) at w = 1.
- Get-up stays parked under the 11-05 rule. `fallback.job` moves to IL at seed 115 (`prec118_…_i86s2_fb1216`); the old one (IL seed 110)
  is saved as `fallback.job.il-s7-20261216`.

**Tonight (2026-12-16; BRANCH=main; 48 jobs; preflight PASSED 0 bad of 48).** Each teacher is 300M with three stock distils (seeds 0,
1, 2). Order MW, M3, C per seed, counted seeds first.

| jobs | arm | runs (seeds 111 / 112 / 113; 114 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1216002201–236 | MW | `prec120_walk_sagdr_vol_i86s2_lg145_mir10` (+ `_s1`, `_s2`; `_s3`) | IL | `--w-mirror-loss 10` (was 1.0) | a tighter equivariance removes the policy's share of the forward yaw and evens the L / R turns, with no loss of passes |
| | M3 | `prec121_walk_sagdr_vol_i86s2_lg145_mir3` (+ `_s1`, `_s2`; `_s3`) | IL | `--w-mirror-loss 3` (was 1.0) | the dose: part of MW's effect, with less risk to the passes |
| | C | IL `prec118_…_i86s2_c111`, `_c112`, `_c113` (`_c114`) | IL | none (seed) | the control at the same seeds |
| 1216002237–248 | extras | MW, M3, C at seed 114 | as above | as above | reported, not counted |

At ~52 min a block the nine counted blocks end around 06:00; the seed-114 extras will mostly wait.

**Pre-committed** (plants and checks as today, including the z0 compass; a student passes by the 11-29 rule; counted seeds 111–113):
- **(M) A stronger mirror loss removes the trained share** for an arm (MW or M3) if all of these hold:
  - its 9-student median fwd z0 is at least 0.05 closer to zero than C's;
  - at least 2 of its 3 teachers (median of their students) are closer to zero than C's median teacher;
  - its median fwd on D is no further from zero than C's;
  - it passes at least as many students as C minus one, with no more x1.5 or WALK misses.
  z0 is the bar because #413 puts the policy's share there (−0.11), while on D an exactly equivariant policy would still read about −0.20.
- **If M holds** for one arm, its weight joins the recipe. If it holds for both, the weight with more passing students joins (on a tie,
  the lower). If neither holds, the line stops (rule 4) and the weight stays 1.0. Either way the line adds no further variable. The
  forward yaw on D is then a matter of the robot's L ankle-roll calibration and the fixed left-first start phase, and it is judged on
  the symmetric measure. Both are items for the next hardware session, not questions now.
- **A teacher displaces HL 84 d1** by the 12-13 rule (all three students pass, median sym ≥ 0.65, median |fwd| ≤ 0.10, mean G 1.5 ≤ 5.3).

### Night of 2026-12-16 (evaluated 2026-12-17)

**A stronger mirror loss does not remove the forward yaw. Neither arm holds (M). At w = 10 (MW) the yaw is larger than the control's
(z0 −0.09 vs −0.03), and the turns become lopsided (left 0.33, right 0.81 on D). At w = 3 (M3) the students are as straight as the
control's (z0 −0.02 vs −0.03) and pass the most of any arm (8 / 9 vs 6 / 9), but by the pre-committed bar that is not a gain. The
control (IL, seeds 111–113) is the straightest arm so far (D −0.06), so across three nights IL's forward yaw ran −0.11, −0.17 and
−0.06: it is seed spread, not a trained constant. The bias line stops here (rule 4, third night). The mirror-loss weight stays 1.0.
Tonight resumes the volume line with its one waiting lever, `--mimic-volume-cal` (#348), against IL.** HL 84 d1 stays the candidate.
Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, all exit 0, on main 294cd8b (origin verified before every job). The last counted teacher (C `_c113`) was capped
by the fit rule at 259M of 300M. The seed-114 extras (12 jobs, 1216002237–248) did not fit (05:53, 96M of 300M). They are held this
morning (`queue/held/WHY-1216-extras-seed114.txt`): (M) is decided on the counted seeds and the line has stopped. **No fixer ran** (last
entry 12-07). **Merged / branched:** nothing. Main since af85083 gained only the 12-16 card and ledger; no grader, plant or training
file changed. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware / host) do not bear on stride.

**Grading.** As on 12-16, on main 294cd8b: grade.py, 8 seeds, SHAPE_HZ=8, plant D (full SUB, `sag_L=6.4,sag_R=2.9`) and C (x1.5,
`stride1 0.24 / 0.6 refit`, play + inset sole); the compass with left turns (`COMPASS=only`) and right turns (`COMPASS_W=-0.4`) on D and
on z0 (D with `zoff_La=0`); G 1.25 / G 1.5 on D (walk + dir). All 27 students. Outputs and scripts in `/tmp/plan1217/` (`speed.py` is
new: the compass segments' median speed ratio, achieved / commanded, per arm). fwd / L / R / sym as defined on 12-13, on D unless
marked z0.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | fwd d0 / d1 / d2 | sym d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|
| MW 111 (`prec120_walk_sagdr_vol_i86s2_lg145_mir10`) | 2 / 3 | 1 / 0 / 5 | −0.12 / −0.15 / −0.16 | 0.58 / 0.52 / 0.60 | d1: compass 13 |
| MW 112 (`_mir10_s1`) | 0 / 3 | 0 / 0 / 5 | −0.16 / −0.12 / −0.09 | 0.57 / 0.53 / 0.48 | compass 13 / 13 / 13 |
| MW 113 (`_mir10_s2`) | **3 / 3** | 0 / 2 / 0 (mean 0.7) | −0.20 / −0.16 / −0.13 | 0.50 / 0.61 / 0.58 | — |
| M3 111 (`prec121_walk_sagdr_vol_i86s2_lg145_mir3`) | **3 / 3** | 1 / 9 / 5 (mean 5.0) | −0.11 / −0.07 / −0.09 | 0.41 / 0.48 / 0.45 | — |
| M3 112 (`_mir3_s1`) | **3 / 3** | 1 / 3 / 2 (mean 2.0) | −0.06 / −0.01 / −0.07 | 0.63 / 0.53 / 0.54 | — |
| M3 113 (`_mir3_s2`) | 2 / 3 | 7 / 2 / 4 | −0.29 / −0.33 / −0.23 | 0.65 / 0.60 / 0.41 | d0: compass 13 |
| C 111 (IL `prec118_…_i86s2_c111`) | **3 / 3** | 1 / 2 / 0 (mean 1.0) | −0.06 / −0.04 / −0.12 | 0.59 / 0.52 / 0.52 | — |
| C 112 (IL `_c112`) | 1 / 3 | 8 / 10 / 4 | −0.02 / −0.05 / −0.12 | 0.55 / 0.50 / 0.67 | d1, d2: side R short at G 1.0 (dy −0.24 / −0.23) |
| C 113 (IL `_c113`, 259M) | 2 / 3 | 6 / 6 / 1 | −0.05 / −0.10 / −0.08 | 0.44 / 0.51 / 0.49 | d1: compass 13 |

| arm | students | all-pass teachers | fwd (9-student median; teachers) | fwd z0 (median; teachers) | sym (median; teachers ≥ 0.65) | L / R on D | compass misses | WALK | x1.5 | G 1.25 / dir misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| MW (w 10) | 5 / 9 | 1 / 3 | −0.15 (−0.15, −0.12, −0.16) | −0.09 (−0.09, −0.06, −0.12) | 0.57 (0 / 3) | 0.33 / 0.81 | 4 | 0 | 0 | 0 | **1.4** |
| M3 (w 3) | **8 / 9** | 2 / 3 | −0.09 (−0.09, −0.06, −0.29) | −0.02 (+0.04, −0.02, −0.27) | 0.53 (0 / 3) | 0.40 / 0.55 | 1 | 0 | 0 | 0 | 3.8 |
| C (IL) | 6 / 9 | 1 / 3 | −0.06 (−0.06, −0.05, −0.08) | −0.03 (−0.03, −0.06, −0.02) | 0.52 (0 / 3) | 0.58 / 0.50 | 1 | 0 | 0 | 2 | 4.2 |

- All 27 students are 0/0 on `stride1 0.24 refit` (D and C) and x1.5 0/0 on D and C. No WALK misses.
- Compass speed ratio (achieved / commanded, median over segments, D): forward 0.93 / 1.00 / 0.96 (MW / M3 / C), backward 0.94 / 1.00 /
  0.99, **sideways 0.77 / 0.78 / 0.72**, diagonal 0.81 / 0.83 / 0.81, turning 0.78 for all three. Within the training band the robot-like
  grader under-travels sideways by about a quarter, while the volume reference over-travels sideways by 1.44x (2026-11-24 record).
- **IL over three nights** (seeds 103–108, 111–113): 19 / 27 students. Its forward yaw on D: −0.11, −0.17, −0.06.

**Verdict (pre-committed 12-16).**
- **(M) MW: not held.** fwd z0 −0.09 against C's −0.03 is further from zero (bar: 0.05 closer); 0 of 3 teachers are closer than C's median
  teacher; fwd on D −0.15 vs −0.06. It passes 5 students (bar ≥ 5). What w = 10 did: the margin under gain is the best of any arm so far
  (mean G 1.5 1.4), and the turns went lopsided (right turns 0.81 of command, left 0.33), the opposite of the hypothesis.
- **(M) M3: not held.** fwd z0 −0.02 against −0.03 (bar 0.05 closer); 1 of 3 teachers closer; fwd on D −0.09 vs −0.06. It passes 8 of 9,
  the most of the three arms, but one night at three seeds; that is reported, not acted on.
- **Neither holds**, so by the pre-commit the line stops and the weight stays 1.0. The test was weak this night because the control itself
  was nearly straight: the forward yaw of a single IL night is as large as the spread between nights. The forward yaw on D is left to the
  robot's L ankle-roll calibration and the fixed left-first start phase (items for the next hardware session, not questions now) and is
  judged on the symmetric measure and z0.
- **No teacher displaces HL 84 d1.** Teachers with all three students passing: MW 113 (sym 0.58, |fwd| 0.16), M3 111 (sym 0.45), M3 112
  (sym 0.54, |fwd| 0.06, mean G 1.5 2.0), C 111 (sym 0.52, |fwd| 0.06, mean G 1.5 1.0). All miss the sym ≥ 0.65 bar.

**Decision (rule 0 and rule 4, mine).**
- **The bias line is closed** after three nights (12-13 sag DR, 12-14 / 12-15 init, 12-16 mirror loss). What it showed: the env is
  mirror-exact (#413); the yaw is a per-seed symmetry break plus the grader's L ankle-roll zero, not a constant the recipe trains; IL's init
  is a better start (19 / 27). What it has not shown: any training change that makes the yaw smaller than seed spread.
- **Tonight resumes the volume line (#263) with its one waiting lever, `--mimic-volume-cal`** (#348, merged 11-24, parity R28, never trained).
  The volume line paused on 11-24 after three nights; rule 4 allows a night to test a stated cause, and this is the cause that record
  left: the reference's stride travel is fixed gains that over-travel the command (1.23x fore-aft, 1.44x lateral). This morning's speed
  ratios put the grader's sideways travel at 0.72–0.78 of the command, so the lateral mismatch between the reference and the velocity
  term is the largest. One variable, no new code. Why not M3, which passed the most students: the pre-commit says it does not join, and
  a single night of passes has not repeated in this campaign (IZ 12-14, HL 12-12).
- **Two arms**, VC (IL + `--mimic-volume-cal`) and C (IL), three counted seeds (116–118) and three extra (119–121). The extras are reported
  and kept as a second check: if V holds on the counted seeds but reverses on the extras that finish, it is not adopted.
- Get-up stays parked under the 11-05 rule. `fallback.job` moves to IL at seed 122 (`prec118_…_i86s2_fb1217`); the old one (IL seed 115)
  is saved as `fallback.job.il-fb1216-20261217`.

**Tonight (2026-12-17; BRANCH=main; 48 jobs; preflight PASSED 0 bad of 48).** Each teacher is 300M with three stock distils (seeds 0,
1, 2). Order VC, C per seed, counted seeds first.

| jobs | arm | runs (seeds 116 / 117 / 118; 119 / 120 / 121 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1217002201–248 | VC | `prec122_walk_sagdr_vol_i86s2_lg145_vcal` (+ `_s1`, `_s2`; `_s3`–`_s5`) | IL | `--mimic-volume-cal` (added) | a reference whose travel matches the command stops the imitation and velocity terms disagreeing, so the sideways / diagonal speed ratio rises toward 1, with no loss of passes |
| | C | IL `prec118_…_i86s2_c116`–`_c118` (`_c119`–`_c121`) | IL | none (seed) | the control at the same seeds |

At ~51 min a block the six counted blocks end around 03:10; about three of the six extra blocks will fit before 07:00.

**Pre-committed** (plants and checks as today; a student passes by the 11-29 rule; counted seeds 116–118):
- **(V) The calibrated reference helps** if all of these hold:
  - VC's 9-student median sideways compass speed ratio (D) is at least 0.05 above C's, and its diagonal ratio is no more than 0.02 below C's;
  - at least 2 of its 3 teachers (median of their students) have a sideways ratio above C's median teacher;
  - it passes at least as many students as C minus one, with no more x1.5, WALK or dir misses than C.
- **If V holds** (and does not reverse on the extras that finish), `--mimic-volume-cal` joins the recipe and `fallback.job`. **If VC's
  sideways ratio is at least 0.05 below C's**, the over-travel was helping and the lever is closed. **Otherwise** it is closed too, with
  no change to the recipe. Either way the volume line adds no further variable without a new stated cause.
- **A teacher displaces HL 84 d1** by the 12-13 rule (all three students pass, median sym ≥ 0.65, median |fwd| ≤ 0.10, mean G 1.5 ≤ 5.3).

### Night of 2026-12-17 (evaluated 2026-12-18)

**Calibrating the volume reference's stride (`--mimic-volume-cal`) does not raise the sideways speed: 0.75 of the command on both arms
(bar: +0.05). (V) is not held and the lever is closed. Both arms pass 4 of 9 students. Pooled over four nights, what the recipe
loses on the compass is almost only walking + turning: the straight headings hold 88–100 % of their probes, the left-turning ones 17–94 %, and
nearly every lost segment turns at less than half the commanded rate. Tonight tests a stated cause of that, the reference that holds
the hip yaws at home: `--mimic-turn-ref` (#347) on the recipe, against the recipe.** HL 84 d1 stays the candidate. Simulation only; the
robot is still waiting on the power board (#362, #371).

**The runner.** 37 job starts, 36 jobs finished with exit 0, on main 1c6b68c and, from 05:08, 1745672 (origin verified before every job).
The first launch of VC 116 crashed at 22:02 with a GPU out-of-memory error. **One fixer ran** (22:02–22:05): the camera-watcher-wichita
describer had loaded qwen2.5vl (4.9 GB) onto the GPU just after the launch. It moved the partial run to `…_vcal_oom0` and re-queued the
job, which then trained in full. `vision_pause.sh` pauses only the classifier, so this can happen again on any night. I did not change
it: pausing a camera service is Tom's call. The extra VC 120 was capped at 222M of 300M. C seed 120 did not fit (05:59, 74M of 300M); the 12
leftover jobs are held (`queue/held/WHY-1217-extras-seeds119-121.txt`).

**Merged / branched.** Nothing by me. Main gained leg odometry (#88, PR #415: host code, a C++ twin not wired into the firmware, docs) and an
ESP-IDF path fix. No grader, plant or training file changed. Open PRs #408 (CAD), #383, #360, #355, #325 (firmware / host) do not bear
on stride.

**Grading.** As on 12-17, on main 1745672: grade.py, 8 seeds, SHAPE_HZ=8, plants D and C, the compass with left and right turns on D and
z0, and G 1.25 / 1.5 on D. All 27 students: VC 116–120, C 116–119. Outputs and scripts in `/tmp/plan1218/` (new: `ana.py` speed ratios and
yaw per teacher, `hold.py` share of turn probes held, `where.py` where the compass is lost). "side" = sideways speed, achieved /
commanded, on D.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | side d0 / d1 / d2 | fwd d0 / d1 / d2 | sym d0 / d1 / d2 | what the misses miss on |
|---|---|---|---|---|---|---|
| VC 116 (`prec122_walk_sagdr_vol_i86s2_lg145_vcal`) | 1 / 3 | 12 / 1 / 0 | 0.69 / 0.72 / 0.66 | −0.03 / −0.11 / −0.13 | 0.54 / 0.45 / 0.46 | d1, d2: compass 12 / 13 |
| VC 117 (`_vcal_s1`) | **3 / 3** | 1 / 11 / 6 (mean 6.0) | 0.82 / 0.83 / 0.84 | −0.04 / −0.05 / −0.01 | 0.59 / 0.56 / 0.58 | — |
| VC 118 (`_vcal_s2`) | 0 / 3 | 10 / 1 / 0 | 0.77 / 0.75 / 0.73 | −0.10 / −0.12 / −0.12 | 0.60 / 0.57 / 0.56 | all: compass 13 |
| *VC 119 (`_vcal_s3`), extra* | 0 / 3 | 0 / 0 / 1 | 0.58 / 0.55 / 0.59 | −0.14 / −0.06 / −0.18 | 0.54 / 0.64 / 0.60 | all: side L lost at G 1.0 (dy −0.07 / −0.19 / −0.16); d0, d2 compass 13 |
| *VC 120 (`_vcal_s4`, 222M), extra* | **3 / 3** | 0 / 0 / 0 (mean 0.0) | 0.59 / 0.64 / 0.65 | −0.01 / −0.02 / −0.14 | 0.56 / 0.64 / 0.51 | — |
| C 116 (IL `prec118_…_i86s2_c116`) | 2 / 3 | 3 / 25 / 0 | 0.75 / 0.78 / 0.82 | −0.07 / −0.13 / −0.10 | 0.71 / 0.57 / 0.70 | d1: compass 13 |
| C 117 (IL `_c117`) | 1 / 3 | 4 / 1 / 5 | 0.75 / 0.73 / 0.77 | −0.22 / −0.19 / −0.27 | 0.62 / 0.60 / 0.65 | d0: compass 13 and one fall at G 1.25; d2: compass 12 |
| C 118 (IL `_c118`) | 1 / 3 | 10 / 11 / 26 | 0.74 / 0.74 / 0.80 | −0.17 / −0.22 / −0.24 | 0.49 / 0.47 / 0.46 | d0, d1: compass 11 / 13 |
| *C 119 (IL `_c119`), extra* | 1 / 3 | 4 / 4 / 0 | 0.68 / 0.69 / 0.71 | −0.14 / −0.14 / −0.16 | 0.61 / 0.68 / 0.67 | d0, d2: compass 13 / 12 |

| arm (counted seeds 116–118) | students | side (9-student median; teachers) | diagonal | turn probes held, L + R | fwd D / z0 | sym | compass misses | WALK | x1.5 | G 1.25 / dir misses | mean G 1.5 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| VC | 4 / 9 | 0.75 (0.69, 0.83, 0.75) | 0.85 | 0.51 (0.36, 0.66, 0.51) | −0.10 / −0.11 | 0.56 | 5 | 0 | 0 | 0 | 4.7 |
| C (IL) | 4 / 9 | 0.75 (0.78, 0.75, 0.74) | 0.83 | 0.66 (0.67, 0.68, 0.62) | −0.19 / −0.12 | 0.60 | 5 | 0 | 0 | 1 | 9.4 |

- All 27 students are 0/0 on `stride1 0.24 refit` and x1.5 on D and C, 0/8 on push 0.4 and `steps5 0.3 robot`. No WALK misses.
- IL over four nights (seeds 103–108, 111–113, 116–118): 23 / 36 students. This was its weakest night (4 / 9).

**Verdict (pre-committed 12-17).**
- **(V) Not held.** VC's median sideways ratio is 0.746 against C's 0.754 (bar +0.05), and 1 of its 3 teachers is above C's median teacher
  (bar 2). Its diagonal ratio (+0.02), its passes (4 vs 4) and its other misses meet their bars. The two extras point the other way
  (0.58, 0.64, against 0.69 for C's extra), and seed 119 lost sidestep left. **`--mimic-volume-cal` is closed, no change to the recipe.**
- What this shows: the reference's 1.44x lateral over-travel is not what limits the sideways speed. With the reference at 1.00x the
  policies step sideways just as short. What it does not show is what does limit it.
- **No teacher displaces HL 84 d1.** VC 117 and VC 120 pass on all three students, at sym 0.58 and 0.56 (bar 0.65).

**Where the recipe loses the compass (read after the result; `where.py`).** All 39 IL students graded 12-15 to 12-18, compass with left
turns on D, 312 episodes per probe:
- turning left while walking L / FL / F / R / FR holds 17 / 27 / 39 / 46 / 56 %; BL / BR / B hold 87 / 94 / 94 %.
- Straight: F, B, BL, BR, FR 100 %, L 98 %, R 95 %, FL 88 %. The heading changes hold 97 and 100 %.
- The lost turn segments are nearly all "turns at less than half the commanded rate". Nobody falls.

**The stated cause, and a check of it on stored students this morning.** The imitation reference holds both hip yaws at home (11-22 record,
finding 5), so `--w-mimic 1.5` pays against the joint that turns the body. `--mimic-turn-ref` yaws the soles with the command. It was closed
on 11-23 (T arm, on M1) because two of three counted seeds fell at x1.5 and the compass count spread widely. The recipe has since gained the
loop-gain DR and the mirror loss, and x1.5 is 0/0 on all 27 students. I re-graded T and its parent M1 at the same seeds (14–18, one student
each) on today's compass with left and right turns on D:

| students | L / R turn, achieved / commanded (all headings) | turn probes held, L + R | straight probes held |
|---|---|---|---|
| M1 (5) | 0.90 / 0.65 | 466 / 640 (73 %) | 356 / 400 (89 %) |
| T = M1 + `--mimic-turn-ref` (5) | 0.87 / 0.79 | 508 / 640 (79 %) | 358 / 400 (90 %) |
| IL, tonight's C 116–119 (12) | 0.50 / 0.68 | 968 / 1536 (63 %) | 944 / 960 (98 %) |

- The turn reference raised M1's turn rate modestly (the left / right mean is higher on 4 of 5 seeds: 0.83 vs 0.77 pooled) and cost no
  straight walking. The share of turn probes held is mixed: lower on seeds 14–16 (0.62 / 0.71 / 0.85 vs 0.71 / 0.90 / 0.89), higher on 17 and
  18 (0.80 / 0.98 vs 0.52 / 0.62).
- The current recipe turns less than M1 did. Three things changed between them (loop-gain DR, mirror loss, init) and the seeds differ, so
  this table does not say which one costs the turn. The 11-25 record points at the loop-gain DR (L1's smaller turn).
- The effect on M1 is inside the teacher spread (0.52–0.90). The check makes the test worth one night; it does not predict that it holds.

**Decision (rule 0 and rule 4, mine).**
- **The calibration lever is closed** and the volume line's waiting list is empty.
- **Tonight re-opens `--mimic-turn-ref` for one night, on the recipe**, for the stated cause above. The flag was closed on another recipe for
  a failure (x1.5) that this recipe does not have. It is one variable, merged and parity-tested (R27). If it does not hold, it is closed for
  good and no further reward or reference variable goes at the turn without robot data.
- **Two arms, four counted seeds each** instead of three. The turn share is a teacher property with a spread of 0.49–0.75 over 13 IL
  teachers, so a fourth seed buys more than a third arm. Eight blocks end by about 05:10.
- `fallback.job` stays IL at seed 122 (unused so far). Get-up stays parked under the 11-05 rule.

**Tonight (2026-12-18; BRANCH=main; 48 jobs; preflight PASSED 0 bad of 48).** Each teacher is 300M with three stock distils (seeds 0,
1, 2). Order TR, C per seed, counted seeds first.

| jobs | arm | runs (seeds 123 / 124 / 125 / 126; 127 / 128 extra) | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1218002201–248 | TR | `prec123_walk_sagdr_vol_i86s2_lg145_turn` (+ `_s1`–`_s3`; `_s4`, `_s5`) | IL | `--mimic-turn-ref` (added) | a reference that turns lets the policy use its hip yaws, so more of the walk + turn probes hold, with no loss of straight walking or margin |
| | C | IL `prec118_…_i86s2_c123`–`_c126` (`_c127`, `_c128`) | IL | none (seed) | the control at the same seeds |

**Pre-committed** (plants and checks as today; a student passes by the 11-29 rule; counted seeds 123–126; "turn share" = the share of the 16
walk + turn compass probes held on D, eight headings turning left and eight turning right, 8 seeds each, from `hold.py`):
- **(T) The turn reference helps** if all of these hold:
  - TR's turn share, pooled over its 12 students, is at least 0.10 above C's;
  - at least 3 of its 4 teachers are above 0.64 (the median of the 13 IL teachers so far);
  - its straight share is no more than 0.03 below C's;
  - it passes at least as many students as C minus one, with no more x1.5 or WALK misses than C, at most one more G 1.25 / dir miss, and a
    mean G 1.5 no more than 5 above C's (T's failure on 11-23 was margin).
- **If (T) holds** and does not reverse on the extras that finish, it is replicated the next night at new seeds before it joins the recipe.
- **If (T) does not hold**, the flag is closed. If the turn share rose by 0.10 but a margin check failed, that is written down as the
  price of the turn and the flag is still closed.
- **If fewer than four counted seeds of either arm finish**, (T) is read on the seeds both arms have, with at least 3, and 2 of 3 teachers.
- **A teacher displaces HL 84 d1** by the 12-13 rule (all three students pass, median sym ≥ 0.65, median |fwd| ≤ 0.10, mean G 1.5 ≤ 5.3).

### Night of 2026-12-18 (evaluated 2026-12-19)

**The turn test is unfinished: the torso-v9 and get-up jobs (#417) used most of the night, so only one full pair of the four ran. On that
pair (seed 123) the turn reference holds 72 % of the walk + turn probes against the recipe's 57 %. One seed decides nothing; the test
continues tonight. On the v9 body, weaker training kicks give the first walking students that pass that line's bar (2 of 3, one teacher
seed); its replicate runs first tonight. Correction: my "0/0 on `stride1 0.24 refit`, D and C" since 12-10 counted falls only. Guard trips
are common there.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 34 jobs launched from 22:02 to 05:58, all with scorecards; the nine teachers exited 0; origin verified before every job. Order:
v9 a1 / a1_lab / a1_labc and get-up x4k (22:02–01:48), then legs and v9 alternating. Three legs teachers finished: TR 123, C 123 and TR 124.
TR 124 was capped at 206M of 300M. Two pre-flight fixers and two referee fixers ran on the afternoon and evening of 12-18
(`night/fixer.log`); their causes are fixed on main (below). No night job needed one.

**Merged / branched.** Nothing by me. Main gained the lab world (#419, PR #420) and three harness fixes: a `BRANCH=` run is refereed on
the code it trained on (#422, #424), and pre-flight checks such a job in its own branch's tree (#423). `walker_env.py` and `env_mjx.py` changed for
the lab world. Control: C 116 d0, re-graded today, is identical to yesterday on the five checks compared (D, C, G 1.5, the compass on D and z0), so the grades are comparable.
Open: #425 (v9 walking) and #421 (v9 get-up) stay branches; tonight's v9 jobs run with `BRANCH=sim/walk-v9`.

**Get-up ran despite the 11-05 rule.** The fixer log records Tom asking for get-up on the new body with GPU time on 12-18 (#417), which is
newer. That work has its own record (#417, PR #421); I neither graded nor queued get-up.

**Legs line, grading** as on 12-18, main 7c9257de, outputs in `/tmp/plan1219/`.

| arm, seed (run) | students passing | G 1.5 d0 / d1 / d2 | turn share | straight | fwd yaw (D) | sym | 0.24 stride trips D / C (of 24) | what the misses miss on |
|---|---|---|---|---|---|---|---|---|
| TR 123 (`prec123_walk_sagdr_vol_i86s2_lg145_turn`) | 1 / 3 | 1 / 6 / 2 | **0.72** | 0.96 | −0.33 | 0.67 | 10 / 16 | d0: one fall at G 1.25; d1: four |
| C 123 (IL `prec118_…_i86s2_c123`) | 2 / 3 | 16 / 15 / 12 | 0.57 | 0.99 | −0.25 | 0.67 | 0 / 0 | d1: compass 13 |
| *TR 124 (`_turn_s1`, 206M of 300M)* | 0 / 3 | 13 / 12 / 8 | 0.45 | 0.86 | −0.18 | 0.41 | 24 / 24 | all: compass 13 / 11 / 10 |

- All nine: 0 falls on `stride1 0.24 refit` (D, C), x1.5 0 falls (D, C), push 0.4 0/8. No WALK misses.
- TR 123 gains on turning left while walking right or front-right (47 / 48 vs 0 / 48) and turning right while walking back or back-right (40 / 48 vs
  0 / 48). It loses turning right while walking right (8 / 24 vs 24 / 24). Turning left while walking forward or left stays lost on both (0 / 48 vs 3 / 48). It walks nearer the commanded speed (forward 1.03 vs 0.82, diagonal 0.86 vs 0.74) and drifts right more.

**Verdict (pre-committed 12-18): (T) cannot be read.** It needs at least three seeds of each arm; there is one full pair.

**Correction: guard trips on `stride1 0.24 refit`.** The entries from 12-10 to 12-18 and my #137 comments say "0/0 (D and C)". That is falls on D /
falls on C. The flail guard's trips were in the files and I did not report them. Re-read from the stored grades (`retrip.py`):

| evaluated | passing students | of them no body-rate trip (D, C) | of them no trip at all |
|---|---|---|---|
| 12-11 | 13 | 8 | 1 |
| 12-12 | 10 | 4 | 2 |
| 12-13 | 12 | 8 | 2 |
| 12-14 | 17 | 12 | 3 |
| 12-15 | 13 | 9 | 3 |
| 12-16 | 14 | 13 | 6 |
| 12-17 | 19 | 15 | 10 |
| 12-18 | 12 | 11 | 6 |

- Most trips are `pose`. The 11-06 note explains those on slow clocks (the closing step outlasts the guard's 0.3 s pose hold); I did not
  re-check that today. Body-rate trips are the ones that stopped the robot in November.
- **HL 84, the candidate since 12-11, trips body rate on plant C on all three students (6, 8 and 6 of 8; d1 is 8 of 8).** On D it has none
  (d2: 4 pose trips). By the standing ranking (first: stride1 without trips) it should not have led.
- Of 17 teachers whose three students all pass, two have no trip on either plant: M3 112 (`prec121_…_mir3_s1`; G 1.5 2.0, fwd −0.06, sym 0.54)
  and VC 117 (`prec122_…_vcal_s1`; G 1.5 6.0, fwd −0.04, sym 0.58).
- **Head-to-head this morning** (`h2h.sh`; M3 112 was picked from the table above, so I re-ran both teachers at 24 episodes, the 8 stored seeds plus 16
  new). Trips over the three students, falls 0 everywhere:

  | probe | M3 112, D | HL 84, D | M3 112, C | HL 84, C |
  |---|---|---|---|---|
  | `stride1 0.24 refit` | 3 / 72 | 13 / 72 | **0 / 72** | **50 / 72** |
  | `stride1 0.3 robot` | 0 / 72 | 5 / 72 | 3 / 72 | 19 / 72 |
  | `steps5 0.3 robot` | **0 / 72** | **72 / 72** (pose) | 71 / 72 | 65 / 72 |
  | `walk 0.3 -> stop robot` | 30 / 72 (pose) | 72 / 72 (pose) | 72 / 72 | 65 / 72 |

- **On plant C neither teacher walks five steps without a body-rate trip** (peak rate about 2, guard 1.5). The five-step robot probes had been
  graded on D only, so this was not visible either. I have not checked the other teachers for it.

**The torso-v9 walking line** (#417, PR #425; record `docs/design-v6/2026-12-18-walk-v9.md` on `sim/walk-v9`). Its session graded it on the CPU
referee against its own bar; I checked the scorecards and did not re-grade. grade.py does not run on the armed plant.
- Cause found there: 86 % of training episodes ended in a fall after a velocity kick, because the recipe's kick carries 66 % more momentum on the
  2.5 kg body. b1 scales it (`--kick-range 0.06,0.6`).
- b1 (seed 84): students d0 and d1 pass the bar, d2 and the teacher miss on `lab_wander` (4/8). The bar allows 2 falls of 8 on the 1 m line and
  d0 / d1 use both. The swing is 1.4 cm, against the 3 cm rule, and the walk about 0.1 m/s.

**Decision (rule 0 and rule 4, mine).**
- **The turn test continues to its pre-committed size.** Pair 124 leaves the counted set because its TR teacher had 206M of 300M steps; pair 127
  takes its place. I decided this at 06:33, before any compass result of TR 124 existed (the job comments carry it). Dropping it happens to favour
  TR, so the verdict is also read with pair 124 in.
- **The v9 replicate (b1r, seed 85) runs first, and I added seed 86 (b1r2)** so that b1 has the three seeds rule 3 asks for.
- **The candidate moves from HL 84 d1 to M3 112 d1** (`robot_legs_prec121_walk_sagdr_vol_i86s2_lg145_mir3_s1_s128r24d1`). This overrides the 12-13
  displacement rule, after seeing the data: M3 112 misses that rule's turn bar (sym 0.54 against 0.65), and HL 84 was chosen for its turn. A
  stride without a guard trip comes first in the standing ranking and in the milestone order, and turning comes later. d1 has the fewest trips of the three. Nothing
  is flashed. The recipe does not change (the mirror weight stays 1.0).
- **Trips are reported beside falls from now on**, and the five-step robot probe is graded on plant C too. The student pass rule stays as it is until (T) is read, for comparability.
- `fallback.job` stays IL at seed 122.

**Tonight (2026-12-19; 44 jobs; preflight PASSED 0 bad of 44).** Each teacher 300M with three stock distils. At last night's pace (about
51 min per legs block, 55 per v9 block) the counted blocks end near 05:00; the extras fill the rest and the last will not fit.

| jobs | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1219220001–004 | v9 b1r | `robot_v9_walk_b1r_labc` | b1 recipe | none (seed 85) | ≥ 2 of 3 students pass the v9 bar again |
| 1219220101–124 | TR and C, alternating | TR `…_turn_s2` / `_s3` / `_s4`; C `…_c125` / `_c126` / `_c127` | IL | `--mimic-turn-ref` / none | as 12-18 |
| 1219220125–128 | v9 b1r2 | `robot_v9_walk_b1r2_labc` | b1 recipe | none (seed 86) | as b1r |
| 1219220129–140 | extras | C 124, TR 128, C 128 | IL | | C 124 completes pair 124; seed 128 reported, not counted |

**Pre-committed.**
- **(T)** as on 12-18, on seeds 123, 125, 126, 127: TR's pooled turn share ≥ C's + 0.10; ≥ 3 of 4 TR teachers above 0.64; straight share no
  more than 0.03 below C's; passes ≥ C's minus one; no more x1.5 or WALK misses; at most one more G 1.25 / dir miss; mean G 1.5 no more than 5 above
  C's. **If including pair 124 reverses any of these, (T) is not held.** If it holds, it is replicated at new seeds before it joins the recipe; if
  not, the flag is closed for good. With fewer than four counted pairs it is read on at least three, and 2 of 3 teachers.
- **(B) b1 replicates** if at least one of b1r and b1r2 has ≥ 2 of 3 students passing the bar written in the b1r job file (two of three seeds
  with b1 itself). Both are reported either way.

### Night of 2026-12-19 (evaluated 2026-12-20)

**The turn reference does not help: over four seeds it holds 64 % of the walk + turn probes against the recipe's 62 % (bar: +10 points), and it
costs straight walking. (T) is not held and `--mimic-turn-ref` is closed for good. The v9 b1 result does not replicate: no student of
its two new seeds passes that line's gate. New: five-step walks trip the body-rate guard on plant C because the robot spins about the
vertical, and that needs the roll play and the inset sole together; the training plant never shows the policy the two together. Tonight
tests two remedies, and a higher step on v9. The candidate moves to IZ seed 106 d2.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 32 jobs from 22:00 to 06:02, all with scorecards; the eight teachers exited 0; origin verified before every job; no fixer ran. v9 b1r2 was capped
at 225M of 300M. The extras (IL 124, TR 128, IL 128) did not fit and are held (`queue/held/WHY-1219-extras-124-128.txt`).

**Merged / branched.** Nothing by me. Main gained the leg odometry (#88), floor friction per zone and 45° cables (#419), `grade.py` on an armed plant (#427) and
test fixes. `grade.py` changed, so I re-graded C 123 d0: identical to yesterday on every probe graded on both days. #425, #421, #418 stay open.

**Grading** as on 12-19, main 38800691, outputs in `/tmp/plan1220/`. New: `steps5 0.3 robot` and `walk 0.3 -> stop robot` on plant C too.

| arm, seed | students passing | turn share | straight | mean G 1.5 | `stride1 0.24 refit` trips D / C (of 24) | misses |
|---|---|---|---|---|---|---|
| TR 123 (12-18) | 1 / 3 | 0.72 | 0.96 | 3.0 | 10 / 16 | G 1.25 / dir ×3 |
| TR 125 (`_turn_s2`) | 0 / 3 | 0.55 | 0.74 | 4.0 | 0 / 4 | compass 13 / 12 / 13; side L short (+0.17 to +0.18) on all three |
| TR 126 (`_turn_s3`) | 2 / 3 | 0.70 | 0.95 | 2.3 | 0 / 0 | d2: compass 10, side L, WALK |
| TR 127 (`_turn_s4`) | 3 / 3 | 0.60 | 1.00 | 8.7 | 0 / 0 | — |
| C 123 (12-18) | 2 / 3 | 0.57 | 0.99 | 14.3 | 0 / 0 | compass ×1 |
| C 125 (IL `_c125`) | 2 / 3 | 0.63 | 1.00 | 2.7 | 0 / 4 | d1: compass 11 |
| C 126 (IL `_c126`) | 1 / 3 | 0.68 | 0.93 | 4.3 | 24 / 23 | d0: WALK; d1: compass 13 |
| C 127 (IL `_c127`) | 2 / 3 | 0.62 | 0.90 | 12.0 | 8 / 14 | d0: compass 11, side L short |
| **TR, counted** | 6 / 12 | **0.643** | 0.912 | 4.5 | 10 / 20 of 96 | compass 4, WALK 1, x1.5 0, G 1.25 / dir 7 |
| **C, counted** | 7 / 12 | **0.624** | 0.956 | 8.3 | 32 / 41 of 96 | compass 4, WALK 1, x1.5 0, G 1.25 / dir 1 |

- No falls at x1.5, push 0.4 or `stride1 0.24 refit` on any of the 18 new students.

**Verdicts (pre-committed 12-18 / 12-19).**
- **(T) Not held.** Turn share +0.02 (bar +0.10); 2 of 4 teachers above 0.64 (bar 3); straight −0.04 (bar −0.03); 7 G 1.25 / dir misses against 1 (bar +1). Passes,
  x1.5, WALK and G 1.5 meet their bars. With TR 124 in, the turn share is 0.605. **The flag is closed for good, and no further reward or
  reference variable goes at the turn without robot data** (12-18 decision).
- **(B) Not held.** The gate of the b1r job file, students only (falls of 8; upright / passes of 8; metres in 10 s at 0.12 / 0.18 / 0.24 m/s):

| student | line_1m | steps L / R | push | lab_wander | lab_route | in range (≥ 0.85 m) | gate |
|---|---|---|---|---|---|---|---|
| b1r d0 | 5 | 1 / 1 | 5 | 4 | 7 | 0.73 / 0.76 / 0.75 | no |
| b1r d1 | 5 | 1 / 1 | 5 | 5 | 6 | 0.85 / 0.92 / 0.96 | no |
| b1r d2 | 2 | 1 / 1 | 2 | 5 | 7 | 0.79 / 0.84 / 0.88 | no |
| b1r2 d0 | 2 | 1 / 1 | 2 | 7 | 7 | 0.75 / 0.81 / 0.82 | no (distance only) |
| b1r2 d1 | 1 | 1 / 1 | 1 | 5 | 7 | 0.63 / 0.71 / 0.76 | no |
| b1r2 d2 | 1 | 1 / 1 | 1 | 4 | 6 | 0.76 / 0.84 / 0.86 | no |

  Stand 8/8 everywhere. The b1 recipe is at 2 passing students of 9. Pooled over the nine: 128 falls in 576 walking episodes, lab_wander upright 47 / 72,
  median swing peak 1.3 cm. The training eval length did replicate (311, 307, 324), so the weaker kicks do what they were meant to do; that is not enough for the gate.

**Why five-step walks trip the guard on plant C** (the open point of 12-19).
- All 243 stored students of 12-11 to 12-20 (81 teachers), `steps5 0.3 robot` + `walk 0.3 -> stop robot` on C, 8 seeds (`c5/ana.py`): **16 have no body-rate
  trip on steps5, 9 on both probes, and 3 of those also pass the student rule.** It is not one arm's fault: rate trips on steps5 run from 46 % (symmetric sag, 9 students) to 100 % (tw25) of walks, IL 62 %.
- The rate is about z. Median peak over last night's students on steps5: 1.5–2.0 rad/s about z and 0.5 about x and y on C; 0.7–0.8 about z on D.
- It takes two causes together. Rate trips of 8, same policies, by plant terms (`fac/`):

| student | D (sag) | play only | inset sole only | sag + inset sole | C (play + inset sole) |
|---|---|---|---|---|---|
| IL 125 d0 | 0 | 0 | 0 | 0 | 6 |
| IL 126 d2 | 0 | 7 | 0 | 0 | 2 |
| IL 127 d0 | 0 | 1 | 3 | 4 | 7 |
| TR 127 d1 | 0 | 0 | 0 | 0 | 0 |
| TR 125 d0 | 0 | 2 | 4 | 4 | 8 |
| M3 112 d1 (the candidate) | 0 | 0 | 0 | 0 | 23 of 24 |

  Four of the six trip mainly or only with both terms. IL 126 d2 is the exception (the play alone is enough) and TR 127 d1 never trips. Six students, picked to
  span the range, so this shows a mechanism and not its frequency.
- Which plant is right is open. D replays the 11-16 robot walks best and the robot's yaw per stride in November was larger than the simulation's. A policy that is clean on both is the safe choice.

**The candidate.** I re-ran the three rule-passing trip-free students and the 12-19 candidate on 24 seeds (`h2h.sh`). The three were picked from 243 on seeds
0–7, so the 16 new seeds are the fair test. Rate trips / any trip, summed over the four probes (64 walks per cell); no falls:

| student | D | C |
|---|---|---|
| **IZ 106 d2** (`robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24d2`) | **0 / 0** | **4 / 4** |
| IZ 106 d0 | 0 / 15 | 0 / 8 |
| MW 113 d0 (`prec120_…_mir10_s2_s128r24`) | 0 / 59 | 2 / 59 |
| M3 112 d1 (candidate since 12-19) | 0 / 1 | 33 / 33 |

- **The candidate is now IZ 106 d2.** Compass 16, x1.5 0/0, G 1.25 0, G 1.5 11 falls of 56 against M3 112 d1's 3: it has less margin at high gain, and that is the price. Its sibling d1 trips 8 of 8 on C, so this is one
  student and not a property of its teacher. Nothing is flashed.

**Decision (rule 0 and rule 4, mine).**
- The turn line ends. `--mimic-volume-cal` and `--mimic-turn-ref` are both closed; the recipe stays IL.
- **New line: the yaw spin on plant C.** Two remedies run side by side, each one variable on IL: train on the plant that spins (PC), or keep the plant and train with yaw kicks (YK; the flag dates from
  11-06, and no finished job carries it).
- PC's known risk: `prec72_walk_ppsi`, an older recipe on this same plant, lost its sidesteps and fell 8/8 at x1.5 on D. The pass rule (graded on D and C) is the guard.
- **v9 gets its third night with one variable, the reference lift 2 → 3 cm (V3).** Its record says the body topples forward from double support with swings of 1 to 1.5 cm and no catch step, and the 3 cm rule
  wants the lift anyway. If V3 is not held, flag changes on b1 stop and the catch step gets an analysis first.
- The control for PC and YK is the 17 stored IL teachers, and for V3 the nine b1 students, so no control night is spent.
- `fallback.job` stays IL at seed 122. Get-up stays out of my queue.

**Tonight (2026-12-20; 48 jobs; preflight PASSED 0 bad of 48).** Each teacher 300M with three stock distils. About 51 min per legs block and 58 per v9 block: the nine counted blocks end
near 06:00, the first extra may fit and the rest will not.

| jobs | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1220220101 + | PC | `prec124_walk_ppsi_vol_i86s2_lg145` (+ `_s1`, `_s2`; seeds 129–131; `_s3` extra) | IL | training plant: `--footoff-sag` → `--roll-play-deg L_hip=4:10,R_hip=6:10,L_ankle=2:3,R_ankle=0:2 --sole-in-mm L=8,R=-12` | a policy that meets the spin in training stops it |
| 1220220105 + | YK | `prec125_walk_sagdr_vol_i86s2_lg145_yk` (+ `_s1`, `_s2`; seeds 129–131; `_s3` extra) | IL | `--yaw-kick-range 0.5,2.5 --yaw-kick-prob 0.03` | a policy that has to catch yaw spins damps them on any plant |
| 1220220109 + | V3 | `robot_v9_walk_c1_labc` (+ `_s1`, `_s2`; seeds 84–86, as b1; `BRANCH=sim/walk-v9`) | v9 b1 | `--mimic-lift 0.02 --swing-height 0.025` → `0.03` / `0.035` | a higher step gives the body its catch step: higher swings, fewer falls |
| 1220220145 + | C | IL `_c129` | IL | none (seed 129) | extra, reported, not counted |

**Pre-committed.** "Rate share" = the share of `steps5 0.3 robot` and `walk 0.3 -> stop robot` walks on plant C with a body-rate trip (16 per student). IL: 0.61 pooled, teachers 0.27–1.00, median 0.54, 1 of 17 at or below 0.30.
- **(P), for PC and YK separately, holds if all of these do:** rate share ≤ 0.40 pooled over its 9 students; ≥ 2 of 3 teachers ≤ 0.30; ≥ 4 of 9 students pass the 11-29 rule (IL 31 of 51); at most one x1.5 miss and one WALK miss;
  straight share ≥ 0.90; body-rate trips on `steps5 0.3 robot` on D ≤ 0.15 of walks (IL seeds 123 and 125–127: 0.08).
- An arm that holds is replicated at new seeds before it joins the recipe. If both hold, the lower rate share goes first, and they are not combined until each has replicated. If neither holds, the next step is the mechanism (which contact turns, at which phase), not another flag.
- **(V3) holds if** the median swing peak is ≥ 2.0 cm on ≥ 2 of 3 teachers' students (b1 1.0–1.5), falls over the eight walking scenarios are ≤ 128 of 576, and ≥ 4 of 9 students pass the b1r gate (b1 2 of 9).
- With fewer than three seeds of an arm, its verdict waits for the missing seed.

### Night of 2026-12-20 (evaluated 2026-12-21)

**Neither remedy for the yaw spin holds, and the higher v9 step does nothing. Training on plant C (PC) makes the recipe stand still: its zero trips
come from a policy that does not walk. Yaw kicks (YK) leave the rate share where it was. The reference lift of 3 cm (V3) does not raise the
swing, not even in the teachers. New this morning: the IL teachers spin on plant C as often as their students do (0.59 against 0.60, 23
teachers), and teacher seeds of one recipe span 0.00 to 1.00. Tonight tests whether the five clean teachers pass that to students distilled
on plant C.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs from 22:00 to 06:08, all with scorecards; the nine teachers exited 0; origin verified before every job; no fixer ran. V3 seed 86
(`robot_v9_walk_c1_labc_s2`) was capped at 200M of 300M. The extras PC 132 and YK 132 did not fit; I moved them to `queue/held/`
(`WHY-1221-pc-yk-s3.txt`) because neither arm continues. IL 129 stays queued.

**Merged / branched.** Main gained the varied lab room per training environment and its CPU midphase fix (#419). Neither touches `grade.py`; the control
C 123 d0 re-grades identically to 12-20 on every C probe (x1.5 0/0, stride1 0.6 3/8, 0.24 0/0, steps5 0/5, walk → stop 0/8). Mine: PR "Distil: --env-set
may set a BimoMJXEnv parameter the teacher's config.json leaves out" (below; tonight's DC jobs need it).

**Grading** as on 12-20, main 13f3e485, outputs in `/tmp/plan1221/` (`run.sh`, `cand.py`, `verdictP.py`, `tch.sh`, `v9gate.py`).

| arm, seed | students passing | rate share on C (of 16 per student) | D steps5 rate trips | straight | fwd / side L / turn L in 4 s (d0) | misses |
|---|---|---|---|---|---|---|
| PC 129 | 0 / 3 | 0 / 0 / 0 | 0 | 0.00 | +0.03 m / +0.00 m / +25° | dirs, compass 0, WALK ×3 |
| PC 130 | 0 / 3 | 0 / 0 / 0 | 0 | 0.00 | +0.02 / +0.03 / +40° | dirs, compass 0, WALK ×3 |
| PC 131 | 0 / 3 | 0 / 0 / 0 | 0 | 0.00 | +0.02 / +0.03 / +38° | dirs, compass 0, WALK ×3, x1.5 ×1 |
| YK 129 | 3 / 3 | 4 / 5 / 6 | 0 | 1.00 | +0.48 / +0.34 / +73° | — |
| YK 130 | 0 / 3 | 16 / 11 / 12 | 0 | 1.00 | +0.59 / +0.36 / +50° | compass 13 ×3 |
| YK 131 | 1 / 3 | 16 / 16 / 16 | 1 of 24 | 1.00 | +0.54 / +0.39 / +55° | compass 13 / 12 |
| C 123 d0 (control) | — | 8 | 0 | — | +0.45 / +0.33 / +62° | — |

- **PC's teachers stand too**: `line_1m` 0/8, `sidestep_L` 0/8, `walk_steps` min peak 0.0 cm, stand 8/8 (scorecards). The training swing clearance falls from 1.1–1.5 to 0.8–1.0
  over the run. Peak yaw rate on C 0.06–0.16 rad/s (IL 1.5). The plant that spins teaches this recipe to stop stepping, not to step without spinning.

**Verdicts (pre-committed 12-20).**
- **(P) PC: not held.** Rate share 0.00 and D trips 0.00 meet their bars, but 0 of 9 students pass (bar 4), 9 WALK misses (bar 1), straight 0.00 (bar 0.90).
- **(P) YK: not held.** Rate share 0.71 (bar 0.40; IL 0.61); teachers 0.31 / 0.81 / 1.00 (bar: 2 of 3 ≤ 0.30); passes 4 of 9, WALK 0, x1.5 0, straight 1.00, D 0.01 meet theirs.
  Seed 129 alone looks like a remedy; 130 and 131 are as bad as the worst IL teachers.
- **(V3): not held.** From the collector's scorecards (8 seeds, 8 walking scenarios, same counting as 12-20; b1 + b1r + b1r2 recount to 128 of 576):

| | median swing peak, students (teachers' 3) | falls, 8 walking scenarios | students passing the b1r gate |
|---|---|---|---|
| b1 (2 cm), seeds 84–86 | 1.0–1.5 cm | 128 / 576 | 2 / 9 |
| **V3 (3 cm)**, seeds 84–86 | 1.42 / 1.15 / 1.24 cm (bar ≥ 2.0 on 2 of 3) | **165 / 576** (bar ≤ 128) | **0 / 9** on the scorecard terms alone (bar 4) |

  The teachers do not lift higher either (median peak 1.42 / 1.38 / 1.28 cm, b1's teacher 1.44); both flags reached their config.json. I did not run the in-range speed probe: the gate already fails on
  the scorecard terms. As pre-committed, **flag changes on v9 b1 stop**; the missing catch step gets an analysis first (#417).

**Mechanism: is the spin in the teacher or in the distil?** The 23 stored IL and IZ teachers, `steps5 0.3 robot` + `walk 0.3 -> stop robot` on C, 8 seeds (`tch.sh`):
- Teachers' rate share 0.59 pooled (median 0.75); their students' 0.60. Teacher vs the mean of its three students: correlation 0.65. **The spin is mostly the teacher's.**
- It is a seed lottery inside one recipe: 0.00 (IL s2), 0.06 (IZ 106, IZ s4), 0.12 (IL c113, IL s5) up to 1.00 (IL base, IL c117).
- Students of the five clean teachers still average 0.45 (15 students; 8 pass the 11-29 rule), from 0.00 to 1.00 under one teacher (IL s5: 0.00 / 0.94 / 0.62).
  So the distil loses part of what a clean teacher has. The distil never sees plant C: its student rollouts run on the teacher's sag plant.

**Decision (rule 0 and rule 4, mine).**
- PC and YK close. The yaw-spin line has had one night; I do not add another teacher flag to it. The pre-committed next step is the mechanism, and this morning's part of
  it (teacher vs student) points to the distil as the cheapest lever to test.
- **DC (distil on C):** re-distil the five clean teachers with the student's rollouts on plant C (`--env-set footoff_sag=null roll_play_deg=… sole_in_mm=…`; the teacher
  labels every state as before). It needs no new training and no teacher flag; each student pairs with a stock student at the same distil seed. distill_student refused keys the
  teacher's config.json leaves out, so I extended `--env-set` to any BimoMJXEnv parameter (opt-in; test in `tests/test_distill_student.py`; merged to main before the queue).
  Caveat: the student's config.json records plant C, so its collector scorecard is on C; grade.py is unaffected (its plant is set by GRADE_PLANT_TERMS).
- **Contrast:** the same for two teachers that trip on C (IL c112, c119: 0.94; their stock students 1.00). If they come out clean, the distil plant matters even for a spinning teacher.
- The rest of the night is IL at new seeds (129–135): candidate pool, controls at new seeds, and each teacher gets three plant-C distils besides its stock three (the DC test out of sample).
- v9: no job tonight. The catch-step analysis is daytime work on #417.
- `fallback.job` stays IL (seed 122). Get-up stays out of my queue.

**Tonight (2026-12-21; 70 jobs; preflight PASSED 0 bad of 70).** About 3.5 min per distil and 63 min per IL block with six distils: DC ends near 23:15, five or six of the seven IL blocks fit.

| jobs | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1220215001–015 | DC | `<teacher>_s128r24pc`, `pcd1`, `pcd2` of IL c113, IL s2, IL s5, IZ 106, IZ s4 | the stored teacher | distil rollouts on plant C (stock: the teacher's sag plant) | a student that sees plant C states keeps its clean teacher's C behaviour |
| 1220215016–021 | DC contrast | same, of IL c112, IL c119 | the stored teacher | as DC | reported, not counted: a spinning teacher's labels should not fix the spin |
| 1220220145 + | C | IL `_c129` with 3 stock + 3 plant-C distils | IL | none (seed 129) | extra; DC out of sample |
| 1220220152 + | C | IL `_c130` … `_c135`, same | IL | none (seeds 130–135) | extra; DC out of sample |

**Pre-committed (DC).** Counted: the 15 plant-C students of the five clean teachers, against their 15 stock students (C rate share 0.45 pooled, 8 of 15 pass the 11-29 rule).
- **(DC) holds if all of these do:** C rate share ≤ 0.20 pooled; ≥ 4 of 5 teachers' plant-C triplets at or below the stock triplet; ≥ 6 of 15 pass the 11-29 rule (graded on D and C as always);
  at most one x1.5 miss; straight share ≥ 0.90; D `steps5 0.3 robot` rate trips ≤ 0.15 of walks.
- If it holds: plant-C distils of C-clean teachers become the candidate pipeline (grade teachers on C first), and the out-of-sample IL 129–135 rows say how often a fresh teacher qualifies.
- If it does not: the distil plant is not the lever; the next step is where the spin starts in the clean teachers' own walks (contact, phase), by day.

### Night of 2026-12-21 (evaluated 2026-12-22)

**Distilling on plant C (DC) is not held: its students spin as often as the stock ones (0.45 against 0.45) and 1 of 15 passes. The spin now has a
cause: on plant C the feet barely leave the floor, and the right foot drags while it swings forward. Make only that foot frictionless in its swing and
the body-rate trips go from 21 of 24 walks to 0. The recipe pays best for a 13 mm swing (computed). Tonight: slow clock, 3 cm reference and both,
three seeds each.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 63 jobs from 22:01 to 05:57: 21 plant-C distils of stored teachers, six new IL teachers (seeds 129–134, all exit 0) and their 36 distils. All have
scorecards; origin verified before every job; no fixer ran. IL 134 was capped at 296M of 300M. IL 135 did not fit and is queued last tonight, without its plant-C distils (`queue/held/WHY-1222-dc-c135.txt`).

**Merged / branched.** Nothing from others touched the legs line. Mine: `experiments/policy/foot-drag/` (the probe below, with a unit test), merged with this entry.
Open and not merged: #432 (v9 catch step, for review) and #433 (centre of mass under randomised masses, #434). **#433 should land after the 12-23 plan**: tonight's arms are compared
with the stored IL teachers, and it changes the slip term of the reward slightly.

**Grading** as on 12-21, main 8ad581da, outputs in `/tmp/plan1222/`. The control C 123 d0 re-grades as before (rate 8 of 16 on C, D 0/8, x1.5 0/0). The compass on z0 and with right turns was not run
(not in the DC rule). The six new teachers' 36 students were graded on C; the full rule was run only on seven of them, the ones with few or no trips.

| teacher (rate share, 12-21) | plant-C students, trips of 16 | stock students | plant-C misses |
|---|---|---|---|
| IL c113 (0.12) | 15 / 4 / 0 | 16 / 3 / 4 | dirs + compass; compass; WALK |
| IL s2 (0.00) | 1 / 0 / 0 | 5 / 8 / 0 | dirs ×3, WALK |
| IL s5 (0.12) | 15 / 16 / 16 | 0 / 15 / 10 | compass ×2; **d2 passes** |
| IZ 106 (0.06) | 2 / 9 / 0 | 4 / 6 / 1 | dirs ×3, G 1.25 ×2 |
| IZ s4 (0.06) | 1 / 14 / 16 | 14 / 13 / 8 | dirs ×3, G 1.25 ×2, compass |
| *contrast: IL c112* | 7 / 16 / 3 | 16 / 16 / 16 | none (3 of 3 pass) |
| *contrast: IL c119* | 16 / 16 / 16 | 16 / 16 / 16 | compass ×3 |

**Verdict (pre-committed 12-21). (DC) Not held.** C rate share 0.454 (bar 0.20; stock 0.446); passes 1 of 15 (bar 6; stock 8). Met: 4 of 5 triplets no worse, x1.5 0 misses, straight 0.93, D trips 0.05.
- Out of sample (IL 129–134, 18 pairs): plant C 0.69, stock 0.62. None of the six new teachers is clean (5–16 of 16 trips). Clean teachers: 5 of 29.
- The distil plant is not the lever. It costs left sidesteps and compass headings.

**The probes command 0.3 m/s and the robot would get 0.24.** The firmware clamps to the trained band (`linkproto` `clampToEnvelope`), the same artefact as `stride1 0.6` on 11-28. I had not
applied it to `steps5 0.3 robot` and `walk 0.3 -> stop robot`. It does not explain the spin: at 0.24 m/s the 18 stock students of IL 129–134 trip on 0.63 of `steps5` walks (0.69 at 0.3), with milder peaks.
The 0.3 rate share stays the pre-committed measure for comparison; the in-band number is reported beside it from now on.

**Where the spin starts** (`foot_drag.py`, `steps5 0.24 robot` on C; six policies that spin: four teachers, two students; 4 seeds).
- The yaw peak falls at one point of the gait: gait phase 4.7–5.1 in 20 of 21 tripping walks, right foot in mid-swing, always turning right.
- **Counterfactual:** the same walks, one foot's pads frictionless in the middle of its swing:

| | body-rate trips | median forward travel |
|---|---|---|
| as is | 21 / 24 | 0.31 m |
| **right foot slippery in its swing** | **0 / 24** | **0.42 m** |
| left foot slippery in its swing | 22 / 24 | 0.28 m |

- **The feet do not clear.** Lowest pad of the right foot at its highest, C against D (three of the spinning teachers): under 2 mm against 8 mm; left 1 against 16 mm. (The clean teacher IL s2 lifts only 4–6 mm on D, so its cleanness is not height alone.) The roll play and the inset sole let the body hang toward the swing foot by about what the swing lifts.
- **A dose response:** over the 18 stock students of IL 129–134, the drag (share of the middle half of the right foot's swing that carries weight) ranks with the rate share: ρ = 0.78; from 0.22 (0 trips of 16) to 0.51 (16 of 16).
- grade.py's `lift_cm` hides this. It is the sole's centre, and it reads 1–2 cm while the tilted edge is on the floor. Over 265 stored students it even ranks the wrong way (R lift against trips: +0.23).
- Limits: a simulated plant and one direction of walking. Whether the robot's right foot drags in the same way is not known; on 11-10 its right foot left the floor tilted.

**Why the feet stay low** (computed with #432's reward ledger on the IL recipe; exact tracking assumed). The best-paid swing peak:

| | clock 0.75 Hz | 0.55 Hz |
|---|---|---|
| 2 cm reference (IL) | **13 mm**, 185 deg/s peak | 18 mm, 160 deg/s |
| 3 cm reference | 17 mm, 211 deg/s | **26 mm, 192 deg/s** |

The joint-speed penalty holds the swing down, and it is what the 11-06 precision verdict asked for. So I leave it alone and slow the clock instead. The 3 cm reference alone was tried on older recipes (prec22, prec77, prec87: not held) and on v9 (V3), always at 0.75 Hz.

**The candidate** stays IZ 106 d2 (`robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24d2`). Two of last night's 57 students pass the rule with 0 trips of 16 on C; both got the 16 new seeds of 12-20
(four probes, 64 walks per cell; body-rate trips / any trip; no falls):

| student | D | C |
|---|---|---|
| IZ 106 d2 (12-20) | 0 / 0 | 4 / 4 |
| IL 134 plant-C d2 | 0 / 11 | 1 / 2 |
| IL 133 plant-C d1 | 1 / 64 | 0 / 48 |

IL 134 plant-C d2 is the runner-up: fewer trips on C, more pose trips on D, compass 14 against 16. Its teacher trips 15 of 16, so this is one student. Nothing is flashed.

**Decision (rule 0 and rule 4, mine).**
- DC closes. The spin line has had two nights; tonight is its third, spent on a stated cause. If no arm holds, the line is parked until the robot can say whether its foot drags.
- The three arms complete a 2×2 with IL, whose teachers are stored. The clearance also serves the 3 cm rule, which IL misses by far (median swing peak about 1 cm).
- v9: no job. #432's day probe comes first, and only then its pre-committed arm V4. `shift_when_up` is not used for any decision here (#434).
- `fallback.job` stays IL (seed 122). Get-up stays out of my queue.

**Tonight (2026-12-22; 44 jobs; preflight PASSED 0 bad of 44).** Each teacher 300M with three stock distils, about 52 min per block: the nine counted blocks end near 05:50. The extras may be capped or left over.

| jobs | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1222220101 + | SL3 | `prec128_walk_sagdr_vol_i86s2_lg145_l3_f055` (+ `_s1`, `_s2`; seeds 136–138; `_s3` extra) | SL (or L3) | SL + the 3 cm reference | the feet clear the floor on plant C and the spin goes |
| 1222220105 + | L3 | `prec127_walk_sagdr_vol_i86s2_lg145_l3` (+ `_s1`, `_s2`; same seeds) | IL | `--mimic-lift 0.02 --swing-height 0.025` → `0.03` / `0.035` | a little more clearance, not enough |
| 1222220109 + | SL | `prec126_walk_sagdr_vol_i86s2_lg145_f055` (+ `_s1`, `_s2`; same seeds) | IL | `--gait-freq 0.7,0.8` → `0.5,0.6` | slower joints, part of the clearance |
| 1222220141 + | C | IL `_c135` | IL | none | extra control |

**Pre-committed**, for each arm over its 9 students. Drag and clear: `foot_drag.py`, 3 seeds, plant C. IL 129–134: drag R 0.38, L 0.36; clear R 2.8 mm, L 1.4 mm; rate share 0.62.
- **(F) the feet clear** if the pooled drag is ≤ 0.20 on both feet and the median clear is ≥ 8 mm on both.
- **(H) the arm holds** if (F) does and: C rate share ≤ 0.30 pooled, and ≤ 0.30 on ≥ 2 of 3 teachers; ≥ 4 of 9 students pass the 11-29 rule; at most one x1.5 miss and one WALK miss; straight share ≥ 0.90; D `steps5` rate trips ≤ 0.15 of walks.
- If (F) holds and the rate share does not fall, the drag is not the whole cause. If (F) fails on all three, the reward arithmetic did not predict training, and no fourth flag follows.
- The slower clock is expected to cost speed (the reference tops out near 0.18 m/s at 0.55 Hz) and to raise `pose` trips. Both are reported. The median swing peak is reported against the 3 cm rule.
- An arm that holds is replicated at new seeds before it joins the recipe. With fewer than three seeds, its verdict waits.

### Night of 2026-12-22 (evaluated 2026-12-23)

**Neither the slower clock nor the 3 cm reference lifts the feet clear of the floor. On plant C the right foot clears by 0.2–0.3 mm (bar 8 mm), against 2.8 mm for the stock IL recipe.
On plant D, the plant they train on, it clears 7–8 mm, the same as IL. The 3 cm reference makes the spin worse (rate share 0.98 against 0.62), and the slow clock leaves it unchanged
(0.60). (F) fails on all three arms. By the pre-commit, no fourth flag follows and the spin line is parked.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** The v9 session's jobs (#417: four teachers + 12 distils, `sim/walk-v9-ref`) ran first, 22:28–02:38. The legs jobs ran from 02:38 to 06:12, so 4 of the 12 planned blocks ran:
SL3 seed 136 (300M), L3 136, SL 136, and SL3 seed 137 (capped at 179M). All exit 0, origin verified before every job. L3 137 did not fit and stays queued.
- **Fixer (22:05).** The day runner had taken `1222220101` (SL3 136) at 21:15 and trained it to 45M (15 %). The fixer renamed that run `_cap45m`, and the full run went ahead at 02:38.
- **The cause is fixed** (`infra/night/day_run.sh`, on main, installed in `night/`; test added). A day run now leaves the planner's `MMDD22…` jobs queued (`DAY_TAKE_NIGHT=1` overrides).
  It also leaves a job queued when its window fits under half of `--steps`, as night_run.sh does.

**Merged / branched.** Nothing from others touched the legs line. #437 (`GRADE_ONE_YIELD`) is opt-in and still open; I graded from its branch.
`train/legs-pin-1222` = main `425e02c6` (the tree the first seeds trained on). Tonight's legs jobs are pinned to it, so #433 (CoM under randomised masses, which changes `w_feet_slip`) cannot change
the reward between seeds if it lands today.

**Grading** on main `425e02c6`, outputs in `/tmp/plan1223/`: the rule probes on D, C, compass and gain; `foot_drag.py` 3 seeds on C, D and one-yield C (`GRADE_ONE_YIELD=1`, #437's branch).
Students only (9 per arm were planned; 6 / 3 / 3 exist). Control: the 18 stock students of IL 129–134 (C 0.62; one-yield C 0.40, from #137 12-23).

| arm (seeds) | drag R / L, C | clear R / L mm, C | clear R / L mm, D | C rate share | one-yield C | passes 11-29 rule | D `steps5` rate |
|---|---|---|---|---|---|---|---|
| IL 129–134 (control) | 0.38 / 0.36 | 2.8 / 1.4 | ~8 / ~16 | 0.62 | 0.40 | – | – |
| SL3 (136, 137 at 179M) | 0.42 / 0.32 | 0.3 / 2.8 | 8.3 / 18.9 | **0.98** (0.98, 0.98) | 0.88 | 1 / 6 | 0.00 |
| L3 (136) | 0.40 / 0.27 | 0.3 / 1.1 | 6.8 / 18.0 | **0.98** | 0.75 | 3 / 3 | 0.00 |
| SL (136) | 0.55 / 0.38 | 0.2 / 6.6 | 8.5 / 22.5 | 0.60 | 0.40 | 1 / 3 | 0.00 |

- x1.5: 0 misses. Straight share 0.97–1.00. Misses: compass headings (4) and `walk` travel (5), the slow clock's expected cost (walk 0.3 → stop travels 0.23–0.30 m).
- On one-yield C the clearance is no better: right foot 0.2–0.6 mm.
- No student passes the rule with 0 body-rate trips on C. On one-yield C, SL d0 has 0 of 16 (it misses `walk`).

**Verdict (pre-committed 12-22).**
- **(F) fails on all three arms**, on every trained seed and on both plant-C variants. Drag 0.40–0.55 against a bar of 0.20, right clearance 0.2–0.3 mm against 8 mm.
- **(H) fails** on all three.
- **The reward arithmetic did not predict training.** It paid a 17–26 mm swing, but even on D the right foot clears no more than IL's ~8 mm. Training kept the low swing and ignored the higher reference.
- The 3 cm reference made plant C worse (0.98). The slow clock is neutral (0.60 / 0.40, equal to the control).
- **Seeds.** SL3 has two seeds and both fail, so it is settled: a third seed cannot make it hold two of three. L3 and SL have one seed each, so formally their verdicts wait for the second seed, which trains tonight. The margins (40× on clearance) leave little room.

**Decision (rule 0 and rule 4, mine).**
- **The spin line is parked**, as pre-committed. It ran three nights (YK, DC, SL3/L3/SL) and got no hardware-confirmed gain. No fourth flag. It comes back only when the robot shows whether its right foot drags (11-10: it left the floor tilted).
- SL3's seeds 138/139 are held (`queue/held/WHY-1223-sl3-replicates.txt`). L3 and SL get their second seed (137), and a third (138) as a fallback.
- **The IL control at the arms' seeds 136–138** comes next. It checks whether seed 136 is unusually spinny, and it adds to the candidate pool. Seeds 139 and 140 are extra control replicates that fill the night and count toward no verdict.
- **Plant C, one yield (#137, 12-23): adopted.** From the 12-24 plan the planner grades plant C with `GRADE_ONE_YIELD=1` as the primary number, and reports the old C beside it until 12-31.
  It needs #437 on main; until then I grade from its branch. The bars on one-yield C are:
  - a remedy arm holds only if its rate share is at least 0.15 below the control at the same seeds;
  - a candidate student has at most 2 body-rate trips of 16 there and passes the 11-29 rule.
  - The double give was a plant bug: about 8.1° of give on the left, where the robot measured 4.65°.
- The candidate stays IZ 106 d2. Nothing is flashed. `fallback.job` stays IL (seed 122). Get-up stays out of my queue. v9 is the #417 session's.

**Tonight (2026-12-23; 40 jobs, 10 teacher blocks of ~52 min; preflight PASSED; all on `train/legs-pin-1222`).**

| order | run | parent | variable | why |
|---|---|---|---|---|
| 1 | IL `_c136` | IL | none | the control at the arms' first seed |
| 2, 3 | L3 `_s1`, SL `_s1` (seed 137) | IL | 3 cm reference / clock 0.5–0.6 Hz | second seed: settles L3 and SL |
| 4 | IL `_c137` | IL | none | control at seed 137 |
| 5, 6 | L3 `_s2`, SL `_s2` (138) | as above | as above | third seed, matters only if seed 137 contradicts seed 136 |
| 7 | IL `_c138` | IL | none | control at seed 138 |
| 8–10 | IL `_c139`, `_c140`, `_c135` | IL | none | extra replicates, candidate pool |

Each teacher gets three stock distils. **Pre-committed for the morning:**
- L3 or SL is *not held* if its seed-137 students repeat (F)'s failure: right clearance under 4 mm on C, drag over 0.30.
- If seed 137 instead meets (F), the line gets its third seed's verdict before anything else.
- The control at 136–138 is reported on C and on one-yield C beside the arms at the same seeds.

### Night of 2026-12-23 (evaluated 2026-12-24)

**L3 and SL are closed: their seed-137 students repeat (F)'s failure on plant C. L3 is the clearer case. Over three seeds it clears more on plant D, but it spins much
more on plant C, both versions: one-yield C rate share 0.81 and 0.92, against 0.06 and 0.23 for the control at the same seeds. So the drag does not explain all of the spin.
The IL control at seeds 136 and 137 spins much less than IL 129–134 did (one-yield C 0.06 and 0.23, against 0.40), which shows how large the seed spread is. Its
students give a new lead candidate on the one-yield plant, IL 136 d2. Tonight: #434's pre-registered `--slip-at-sole` arm, three seeds plus three extras, each with a stored same-seed control.**
Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** The #417 session's v9 jobs ran first (22:03–01:40). Then the legs jobs ran from 01:40 to 06:05: IL c136, L3 `_s1` (seed 137), SL `_s1` (137), IL c137, and L3 `_s2` (138, capped at
201M of 300M), each with three stock distils. All exited 0, and origin was verified before every job (`train/legs-pin-1222`). No fixer ran last night. SL `_s2` did not fit (53M of 300M) and is now held (below).

**Merged / branched.** On main since the last plan, from others: #437 (`GRADE_ONE_YIELD`), #433 (CoM follows randomised masses), #435 (`--slip-at-sole`, off by default), #438 (pre-flight accepts
an `--init-from` that an earlier queued job trains). I merged nothing. Tonight's SS jobs run on `main`, because they need #435. The remaining IL control seeds stay on `train/legs-pin-1222`.

**Grading** on main `e4a6a358`, outputs in `/tmp/plan1224/`: the rule probes on D, on C and on one-yield C (`GRADE_ONE_YIELD=1`, now primary), compass and gain on D, and `foot_drag.py` with 3 seeds on C, one-yield C and D.
Students only, 3 per teacher.

| arm (seed) | drag R / L, one-yield C | clear R / L mm, one-yield C | drag R / L, C | clear R / L mm, C | clear R / L mm, D | rate share one-yield C | rate share C | passes 11-29 rule |
|---|---|---|---|---|---|---|---|---|
| IL c136 (control) | 0.36 / 0.30 | 2.0 / 2.0 | 0.45 / 0.34 | 1.0 / 1.9 | 4.8 / 16.1 | 0.23 | 0.44 | 2 / 3 |
| IL c137 (control) | 0.33 / 0.26 | 2.3 / 1.5 | 0.48 / 0.30 | 1.2 / 0.7 | 3.8 / 14.0 | 0.06 | 0.31 | 2 / 3 |
| L3 `_s1` (137) | 0.25 / 0.26 | 3.8 / 0.7 | 0.39 / 0.34 | 0.3 / 0.9 | 7.5 / 12.6 | **0.81** | 1.00 | 3 / 3 |
| L3 `_s2` (138, 201M) | 0.37 / 0.31 | 3.3 / 0.5 | 0.40 / 0.30 | 2.3 / 0.6 | 7.4 / 12.4 | **0.92** | 0.98 | 0 / 3 (falls walking back on D, 6–8 of 8; G 1.25) |
| SL `_s1` (137) | 0.43 / 0.27 | 1.6 / 2.7 | 0.42 / 0.36 | 0.7 / 0.6 | 8.7 / 17.7 | 0.00 | 0.21 | 0 / 3 (`walk` ×2, compass) |
| *12-23, seed 136: L3 / SL* | | | | | | *0.75 / 0.40* | *0.98 / 0.60* | |

- x1.5: 0 misses on D, C and one-yield C. Straight share 0.98–1.00. D `steps5` rate trips 0 for every arm. The capped L3 `_s2` (201M) falls walking backward. On D, L3 walks farther (steps5 0.50–0.56 m against 0.41–0.44 m).

**Verdict (pre-committed 12-23).**
- **L3 not held.** Seed 137 on C: right clearance 0.3 mm (< 4), drag 0.39 (> 0.30). On one-yield C its drag is 0.25 and its clearance 3.8 mm, which is not a strict repeat of the failure. But its spin
  is far worse than the same-seed control on every seed (one-yield C 0.75 / 0.81 / 0.92 against 0.23 / 0.06), so it misses the 0.15 remedy bar on the harmful side. The effect holds on 3 of 3 seeds.
- **SL not held.** Seed 137 on C: right clearance 0.7 mm, drag 0.42. Rate share against the same-seed control: +0.17 (136) and −0.06 (137) on one-yield C, so neither seed is 0.15 better. It also loses `walk` travel and compass headings.
- **What this says about the cause.** L3 lowers the right foot's drag on D and on one-yield C and still spins more. The 12-22 pre-commit's reading applies: the drag is not the whole cause. L3 also walks faster on D. Whether
  the spin scales with speed is untested. The spin line stays parked (rule 4); this is recorded for when it comes back with robot data.

**Candidate (16 new seeds, 8–23; four probes, 64 walks per cell; body-rate trips / any trip; no falls).** These are the three rule-passing students of last night with at most 2 body-rate trips of 16 on one-yield C,
plus the incumbent:

| student | D | C (old) | one-yield C | x1.5 falls (D / one-yield C) | G 1.5 falls | compass |
|---|---|---|---|---|---|---|
| IZ 106 d2 (candidate since 12-20) | 0 / 0 | 4 / 4 | 0 / 7 | 0 / 4 of 24 (12-23 record) | 11 of 56 | 16 |
| **IL c136 d2** (`robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24d2`) | **0 / 0** | 16 / 16 | **1 / 1** | 0 / 0 | **0** | 14 |
| IL c137 d0 | 0 / 13 | 2 / 14 | 0 / 23 | 0 / 0 | 4 | 15 |
| IL c137 d1 | 0 / 2 | 18 / 24 | 0 / 16 | 0 / 0 | 19 | 15 |

- **The lead candidate is now IL c136 d2 (rule 0, mine).** On one-yield C, the primary plant since 12-23, it trips once in 64 walks, against 7 for IZ 106 d2. It has no x1.5 or G 1.5 falls.
  The price: 16 of 64 on the old C (the plant that counts the roll give twice), compass 14 against 16, and 3 trips on `stride1 0.6` (D), a speed the firmware clamps to 0.24.
  IZ 106 d2 is the runner-up. Its sibling c136 d0 trips 9 of 16, so this is one student and not a property of its teacher. Nothing is flashed.

**Decision (rule 0, mine).**
- **L3 and SL closed.** SL `_s2` (seed 138) and its distils are held (`queue/held/WHY-1224-sl-s2.txt`).
- **Tonight: #434's slip-at-sole arm (SS), exactly as pre-registered** in `docs/design-v6/2026-12-23-slip-at-sole.md`. It is the IL recipe with `--slip-at-sole` and nothing else, at seeds 129–131 (counted), with stored IL teachers 129–131 as the same-seed control.
  Seeds 132–134 run as extras; their controls are also stored. This is not a fourth flag on the parked spin line. It corrects what the reward measures (about 70 % of today's slip charge is not slip). Drag is its measure, and the bars are fixed in that doc:
  - (A) mean drag of both feet over the 9 students is at most 0.27 (control 0.37), and lower than the same-seed control on at least 2 of 3 teachers;
  - (N) foot slip is at most 2.2 cm/s; at least 4 of 9 students pass; at most one x1.5 miss and one WALK miss; straight share at least 0.90; D `steps5` rate trips at most 0.15.
  - The doc's reading table decides. I grade drag on plant C as the doc specifies, and on one-yield C beside it.
- IL seeds 138–140 and 135 stay queued as candidate-pool replicates; they count toward no verdict. `fallback.job` stays IL (seed 122). Get-up stays out of my queue. v9 belongs to the #417 session.

**Tonight (2026-12-24; 40 jobs, 10 teacher blocks of about 52 min; preflight PASSED 0 bad of 40).** The #417 session's jobs, if it queues any, sort first; whatever does not fit carries over.

| order | run | parent | variable | why |
|---|---|---|---|---|
| 1–3 | SS `robot_legs_prec129_walk_sagdr_vol_i86s2_lg145_ss` (+ `_s1`, `_s2`; seeds 129–131), `main` | IL | `--slip-at-sole` | #434's counted arm |
| 4–6 | SS `_s3`, `_s4`, `_s5` (seeds 132–134) | IL | `--slip-at-sole` | extras, paired with stored controls |
| 7–10 | IL `_c138`, `_c139`, `_c140`, `_c135` (`train/legs-pin-1222`) | IL | none | candidate pool |

### Night of 2026-12-24 (evaluated 2026-12-25)

**Reading the slip at the sole (`--slip-at-sole`, SS) does no harm and does not help. Over the nine counted students the drag on plant C is 0.36, against 0.37 for the control and a bar of 0.27.
By #434's pre-registered table the question is closed and the recipe stays as it is. Twelve-second walks, which no check had covered, reverse yesterday's candidate choice: IL c136 d2 spins in 33 of 64 of them on one-yield C. A stored student, IZ 106 d0, spins in 0 of 64 there and 0 of 64 on D, and is the new lead.
Training never holds a command longer than 4.5 s. Tonight's one arm lets it hold up to 9 s (`--cmd-resample-s 2.5,9.0`), nine seeds.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** The #417 session finished its v9 jobs by day, so the legs jobs had the whole night, 22:01–05:50: SS seeds 129–134 and IL c138, c139, c140, each with three stock distils. All 36 jobs exited 0 and
origin was verified before every job. IL c140 was capped at 283M of 300M. IL c135 did not fit (106M) and carries over. No fixer ran on a night job.

**Merged / branched.** Main gained #441 (a test fix) and the leg-odometry link frame (#88, firmware, off by default). Neither touches training or grading. #440, #442–#444 and #446 are the #417 session's v9 stack: not mine to merge, and nothing in them bears on the legs line.
I added two grade.py wrappers, `experiments/policy/long-walk/` and `experiments/policy/cmd-slew/` (below).

**Grading** on main `bd7e067d`, outputs in `/tmp/plan1225*/`: D, C and one-yield C (primary), compass, gain 1.25 / 1.5, and `foot_drag.py` with 3 seeds. The controls IL 129–134 were re-graded on C and one-yield C at the same code (0.62 / 0.42; 0.62 / 0.40 on 12-23).

| arm (seeds) | drag R / L, C (mean) | clear R / L mm, C | drag R / L, one-yield C | foot slip cm/s | rate share one-yield C / C | passes 11-29 rule |
|---|---|---|---|---|---|---|
| **SS 129–131 (counted)** | 0.36 / 0.35 (**0.356**) | 2.6 / 1.4 | 0.31 / 0.30 | 2.03 | 0.53 / 0.74 | 6 / 9 (compass ×3) |
| *IL 129–131 (control)* | *0.38 / 0.37 (0.37)* | *3.1 / 1.8* | | *1.89* | *0.46 / 0.67* | |
| SS 132–134 (extra) | 0.37 / 0.34 (0.354) | 2.4 / 1.7 | 0.35 / 0.31 | 1.54 | 0.31 / 0.60 | 2 / 9 (dirs ×5, compass ×4, G 1.25 ×1) |
| *IL 132–134 (control)* | *(0.36)* | | | *1.79* | *0.38 / 0.57* | |
| IL c138 | 0.37 / 0.46 | 2.8 / 0.4 | 0.33 / 0.39 | 2.2 | 0.85 / 0.98 | 1 / 3 |
| IL c139 | 0.42 / 0.31 | 2.1 / 1.5 | 0.37 / 0.27 | 1.8 | 0.62 / 0.54 | 2 / 3 |
| IL c140 (283M) | 0.51 / 0.44 | 0.4 / 0.6 | 0.49 / 0.42 | 1.8 | 0.42 / 0.17 | 2 / 3 |

- x1.5: 0 misses on D, C and one-yield C. D `steps5` rate trips: 0 for every student. Median swing peak on the family card 0.9–1.2 cm for SS, 0.8–1.0 for IL: the 3 cm rule is still missed by far.

**Verdict on SS (pre-committed 12-23).**
- **(N) holds:** foot slip 2.03 cm/s (≤ 2.2), 6 of 9 pass (≥ 4), no x1.5 miss, no WALK miss, straight share 0.94 (≥ 0.90), D `steps5` trips 0.
- **(A) misses:** drag 0.356 (bar 0.27; control 0.37). By teacher 0.370 / 0.305 / 0.393 against 0.40 / 0.36 / 0.37, so lower on 2 of 3, by 0.03–0.06. The extras agree (0.354 against 0.36).
- The doc's table: *holds / misses* → the reading does not matter at this weight, the recipe stays, #434 is closed. A heavier sole penalty (about 0.8) was never tested; I do not add it, because the spin and drag line is parked.

**The seed spread is larger than our spin bars can see.** On one-yield C the 11 IL teachers read 0.23, 0.31, 0.83, 0.33, 0.00, 0.79, 0.23, 0.06, 0.85, 0.62, 0.42: mean 0.43, SD 0.31.
- Training at the same seed does not pair the arms: over seeds 129–134 SS and IL correlate at −0.32. The "same-seed control" adds no precision for this measure.
- So a three-seed arm has a standard error of about 0.20 against the 11 stored controls (0.25 against three). The 12-23 bar (0.15 better than the same-seed control) could not separate a real gain from luck. **I withdraw it.** A spin claim now needs
  a difference of at least 0.40 against the pooled controls on three seeds, or more seeds.
- What this does to earlier verdicts: L3 (0.75 / 0.81 / 0.92, mean 0.83) is 0.40 worse than the pool, so its closure stands at the edge of that bar. SL (0.40, 0.00) shows nothing either way on spin; it closed on clearance, travel and compass, which stand.

**Two corrections to how I have reported "trips".**
- **A "trip" in these tables is not a firmware stop.** grade.py counts a body rate over 1.5 rad/s. Since 2026-11-05 the firmware's limit while walking is 3.0 (`flailguard.h`, `rate_walk_rad_s`), as this ledger noted on 11-06 and I then dropped. The posts on #137 said the guard
  "would stop the walk"; at the simulated rates it would not (320 long walks on one-yield C: peak 2.48). The count stays as a spin indicator: the robot's rates have run about twice the sim's (3.07 against 1.52, 11-06), and the body does turn away (below).
- **The candidate checks only used short walks** (one stride to 4 s). `experiments/policy/long-walk/grade_long.py` now walks 12 s inside the firmware's clamp: 0.24 and 0.18 m/s straight, and 0.24 with ±0.3 rad/s.

**Long walks: every stored IL and IZ student, one-yield C (102 students of 34 teachers, 8 seeds, four walks each).** Rate over 1.5 on **58 %** of the walks (teacher mean 0.578, SD 0.227, range 0.18–0.92; IL 0.59, IZ 0.52). One fall in 3264 walks.
On D it is 4 % (90 students graded). Mean heading error after 12 s straight: 75 deg on one-yield C (SD 37), about 46 on D. The turns are lopsided: asked for ±206 deg on D, IL turns +31 left and −138 right.
Across 33 students the long measure correlates at 0.75 with the short one, so the short check is related but not a substitute.

**Candidates on fresh seeds (8–23; 64 long walks and 64 short ones per cell; all pass the 11-29 rule; no falls).** Rate over 1.5 on straight 0.24 / straight 0.18 / turn left / turn right, of 16 each:

| student | long, one-yield C | total | long, D total | short, one-yield C |
|---|---|---|---|---|
| **IZ 106 d0** (`robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24`) | 0 / 0 / 0 / 0 | **0** | **0** | **0** |
| IL s2 d1 | 0 / 0 / 0 / 2 | 2 | 0 | 2 |
| IL c111 d0 | 0 / 1 / 6 / 0 | 7 | 2 | 0 |
| IL c126 d2 | 0 / 3 / 0 / 5 | 8 | 0 | 0 |
| IL c133 d0 | 1 / 1 / 7 / 0 | 9 | 18 | 0 |
| IL c133 d1 | 0 / 0 / 10 / 0 | 10 | 15 | 1 |
| IL s3 d2 | 0 / 0 / 12 / 0 | 12 | 15 | 0 |
| IZ 106 d2 (lead 12-20 to 12-23) | 0 / 0 / 2 / 11 | 13 | 5 | 0 |
| *seeds 0–15:* IL c136 d2 (lead 12-24) | 16 / 3 / 1 / 13 | 33 | 0 | 1 |
| *seeds 0–15:* IL c140 d0 | 2 / 0 / 16 / 16 | 34 | 0 | 0 |

- **IL c140 d0 shows why the check had to change.** It was the best new student on the short check (old C 1 of 64, one-yield C 0, D 0) and would have been promoted this morning. It also falls on the family card's forward scenarios at speeds above the clamp (`line_1m` 5 of 8; its peers 0–2).
- **IZ 106 d0, the rule at today's code:** all six directions, compass 15 of 16, x1.5 0 / 0, G 1.25 0, G 1.5 9 of 56, travel 1.3 m in 12 s on one-yield C and 1.5 m on D. Family card: no falls on the forward scenarios except `speed_ladder` and `pursuit`, which command far above the clamp.
  Its weaknesses: 9 of 64 `pose` counts at stops, swings of about 1 cm like the rest, and on one-yield C a left turn that does not turn (+5 deg of +206; +71 on D).
- It was selected as the best of 102 on 8 seeds; the 16 fresh seeds were not used to pick it.

**The likely cause: training never holds a command that long.** The recipe redraws the command every 2.5–4.5 s (`--cmd-resample-s`, the default since July), in episodes of 10 s, and the heading reference is reset at each redraw. On D, where a spin is rare, **101 of 118 spins (86 %) first appear after 4.5 s of held command**. On one-yield C it is 713 of 1885 (38 %). So a long walk is outside what the policy has practised, though the early spins on one-yield C
say this is at most part of it there.

**The command slew (#266) does not need training.** I drafted a slew arm for tonight and tested its premise on CPU first: 15 stock IL students under the firmware's ramp (`experiments/policy/cmd-slew/grade_slew.py`, 0.5 / 0.4 / 1.5). On D: no falls, rate trips unchanged, compass 13.7 of 16 against 13.9, same travel.
The one cost is the `pose` count at a stop (one stride: 1 of 120 → 72 of 120), because the ramp moves the stop to another point of the gait and the closing step outlasts the guard's 0.3 s hold. Where the stop was not aligned to begin with, it barely moves (33 → 41 of 120). That is a guard and deploy question, not a training one. The arm was withdrawn before it was queued; #266 is updated.

**Decision (rule 0, mine).**
- **SS closed, #434 closed.** Recipe unchanged.
- **Lead candidate: IZ 106 d0.** It is a sibling of the 12-20 lead, and the only student with no spin on any of the three checks. Runner-up: IL s2 d1. From now on a candidate needs the short check and the long walks. Nothing is flashed.
- **Tonight: one arm, HO = IL + `--cmd-resample-s 2.5,9.0`, nine seeds.** One variable, an existing flag, no new code. Short holds stay in the draw, so command changes are still practised.
  - *Is this a fourth idea for the parked spin line?* It uses the same measure, so I state it plainly: yes, it reopens that measure for one night. The reason is new evidence (a regime never graded, and a gap in training that is not the foot drag). If HO misses, the line goes back to parked and this cause is closed.
  - *Why nine seeds and not three arms of three?* Because of the spread above. Nine teachers against the stored pool resolve about 0.15 at two standard errors; three do not.
- IL c135 stays queued last (candidate pool). `fallback.job` stays IL (seed 122). Get-up stays parked. The #417 session has said the GPU is mine from 22:00.

**Pre-committed for HO** (students only, all teachers that finish at ≥ 270M; at least six are needed for a verdict; long walks at 8 seeds on one-yield C and D):
- **(H) holds** if the long-walk rate share on one-yield C is at least 0.15 below the pool's teacher mean (at most 0.43; pool 0.578), **and** the mean heading error of the straight walks there is no larger than the pool's 75 deg. The second condition only guards against a slow turn-away that stays under the rate line; its seed spread (SD 37) is too wide for a tighter bar.
- **(N) no harm** if: students pass the 11-29 rule at the pool's rate or better (58 of 112 stored students, 52 %; bar 45 %), x1.5 misses ≤ 2, WALK misses ≤ 2, straight compass share ≥ 0.90, D `steps5` trips ≤ 0.15.
- Holds + no harm: the flag joins the recipe and gets a second night at new seeds. Holds with harm: one night at a smaller dose (2.5,6.5). Misses: closed, and the spin measure is parked again until the robot walks.

**Tonight (2026-12-25; 40 jobs, 10 teacher blocks of about 52 min; preflight PASSED 0 bad of 40; all on `train/legs-pin-1222`, the tree IL c136–c140 trained on).**

| order | run | parent | variable | why |
|---|---|---|---|---|
| 1–9 | HO `robot_legs_prec130_walk_sagdr_vol_i86s2_lg145_hold9` (+ `_s1` … `_s8`; seeds 141–149) | IL | `--cmd-resample-s` 2.5,4.5 → 2.5,9.0 | all nine count |
| 10 | IL `_c135` | IL | none | candidate pool; may be left over |

### Night of 2026-12-25 (evaluated 2026-12-26)

**Holding commands for up to 9 s in training (HO, `--cmd-resample-s 2.5,9.0`) does not reduce the spins: 0.60 of the long walks on one-yield C over seven seeds, against 0.58 for the pool (bar 0.43). Closed, and the spin measure is parked again.
Two gaps in our own grading came out of it. (1) The robot steers its heading (`HeadingHold`, on by default since 11-09) and no grade ever ran that loop. (2) The step height on the family card pools speeds far above the trained band; inside the band
the slow clock with a 3 cm reference (SL3, closed 12-23) steps 2.4–2.8 cm, not 1.3. Tonight goes after the 3 cm rule from there, with a 4 cm reference and with the per-step penalty.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** The #417 session ran its last v9 job first (22:20). HO then ran from 23:19 to 05:40: seeds 141–147, three stock distils each, all exit 0 at 300M, origin verified before every job. HO `_s7`, `_s8` and IL c135 did not fit. The fixer sessions at 06:02–06:09 were for v9 referees (below), none for a legs job.

**Merged / branched.** Nothing merged from others: main has not moved since yesterday's plan. #440, #442–#444 and #446–#448 are the #417 session's stack; nothing in them bears on the legs line. #447 still lacks the `line_rough` range-sensor fix that a fixer left
in a local commit (`b5fa9b74`); I said so on the PR. Mine, on main: `experiments/policy/heading-hold/grade_hold.py`, `experiments/policy/long-walk/step_lift.py`, `tests/test_grade_hold.py`.

**Grading** on main `af37159a`, outputs in `/tmp/plan1226/`; 21 students of 7 teachers, all at 300M.

| | bar | HO | pool (34 teachers) |
|---|---|---|---|
| long-walk rate share, one-yield C (teacher mean, SD) | ≤ 0.43 | **0.597** (0.31; 0.17, 0.20, 0.57, 0.69, 0.70, 0.88, 0.98) | 0.578 (0.23) |
| heading error after 12 s straight, one-yield C | ≤ 75 deg | 74 | 75 |
| the same two on D | – | 0.09, 35 deg | 0.04, 46 deg |
| students that pass the 11-29 rule | ≥ 45 % | 9 of 21 (43 %) | 52 % |
| x1.5 misses / WALK misses / straight share / D `steps5` | ≤ 2 / ≤ 2 / ≥ 0.90 / ≤ 0.15 | 0 / 0 / 0.99 / 0.10 | |

**Verdict on HO (pre-committed 12-25): (H) misses**, by 0.17 on the rate share. (N) misses by one student. Seeds 148 and 149 could not change it (the two would have to average below zero), so they are held (`WHY-1226-ho-s7-s8.txt`). By the pre-commit this cause is closed and the spin measure is parked until the robot walks.

**The heading hold was missing from every grade.** `flailguard::HeadingHold` (PR #247) captures the heading when a walk starts, advances it with the commanded turn and adds up to ±0.5 rad/s of turn command against the error. `grade.py` and the SIL twin do not run it.
`grade_hold.py` puts it around any student (with the gain at 0 it reproduces a stored grade exactly). Twelve-second walks, 8 seeds:

| one-yield C | rate share | heading error, straight | falls | turn L / R (asked ±206 deg) |
|---|---|---|---|---|
| pool, 76 students of 26 teachers, bare | 0.575 | 76 deg | 1 of 2432 | −56 / −90 |
| the same with the hold | **0.671** | **50 deg** | **15** | −52 / −112 |
| HO, bare / with the hold | 0.597 / 0.619 | 74 / 49 deg | 5 / 16 of 672 | |

**D:** HO with the hold keeps its rate share (0.09 → 0.13), its straight drift falls from 35 to 21 deg, and its turns go from +34 / −110 to **+126 / −187**. No falls.

- On one-yield C the loop cuts the drift by about a third, and costs spins, mostly in the turns (left 0.93, right 0.35 → 0.59). There the body turns right whatever is asked, so asking harder does not steer it.
- On D it does what it was built for (candidates below): turns that reached 58–71 deg left now reach 142–192 of 206.
- So the bare long-walk numbers of 12-25 were not of the deployed loop. From now on the long walks are graded **with** the hold (`grade_hold.py`), and the bare number stays beside it for the comparison with stored runs.
- Not modelled: the drift of the fused yaw, and the walk recovery switching the hold off.

**Candidates with the hold** (seeds 8–23, 64 long walks per cell, no falls). Rate over 1.5, bare → with the hold; turns are the mean heading change with the hold:

| student | one-yield C | of which straight | D | turn L / R on D | turn L / R on one-yield C |
|---|---|---|---|---|---|
| **IZ 106 d0 (lead)** | 0 → 18 | 0 → 0 of 32 | 0 → 0 | +142 / −219 | +58 / −98 |
| IL c126 d2 | 8 → 11 | 3 → 1 | 0 → 0 | +192 / −197 | +44 / −143 |
| IL s2 d1 | 2 → 17 | 0 → 0 | 0 → 0 | +157 / −215 | −61 / −198 |
| IL c111 d0 | 7 → 13 | 1 → 2 | 2 → 24 | +89 / −86 | 0 / −171 |

- The lead stays IZ 106 d0: with the hold it is still clean going straight on both plants, and clean everywhere on D. Its 18 spins are all in turns on one-yield C. **IL c126 d2 is the new runner-up** (it turns best on D); 18 against 11 of 64 does not separate them.

**The 3 cm rule was graded outside the band.** The family card's "median peak" pools scenarios that command up to 0.7 m/s; these recipes train at 0.05–0.24. `step_lift.py` takes every step of 10 s walks at 0.10, 0.18 and 0.24 m/s on D
(peak of the sole's centre, the referee's measure; one seed per speed; every stored student of SL, L3 and SL3, d0 of the rest):

| arm (students) | median peak per foot, cm | lowest step, cm | steps ≥ 2 cm | steps ≥ 3 cm | ticks with a joint > 180 deg/s | best-paid peak (computed 12-22) |
|---|---|---|---|---|---|---|
| IL and IZ 106 d0 (8) | 1.3–2.1 | 1.2–1.4 | 0–0.36 | 0 | 0.01–0.15 | 13 mm |
| HO (7) | 1.5–2.3 | 1.2–1.7 | 0–0.47 | 0 | 0.06–0.18 | 13 mm |
| L3, 3 cm (9) | 1.6–2.8 | 1.5–2.1 | 0.47–1.00 | 0–0.03 | 0.16–0.35 | 17 mm |
| SL, slow clock (6) | 1.8–2.6 | 1.7–2.1 | 0.04–1.00 | 0–0.04 | 0.03–0.12 | 18 mm |
| **SL3, both (6)** | **2.4–2.8** | **1.9–2.4** | **0.96–1.00** | **0** | 0.09–0.29 | 26 mm |

- **Correction to 12-23.** I wrote that the reward arithmetic did not predict training. In the band it does: it ranks the arms correctly and SL3 lands on its 26 mm. What misled me was the card's number, and the lowest-corner clearance, which is a different quantity (SL3's right corner still clears only 0.5–1.3 cm).
- No student meets the rule. The same arithmetic, run again this morning at 0.5–0.6 Hz: a 4 cm reference pays best at **33 mm** (217 deg/s peak), the 3 cm reference with `--w-low-swing 10` at 29 mm (203 deg/s), both together at 33 mm with a steeper cost for low steps.
  At 0.75 Hz a 3 cm swing would need about 280 deg/s, above the 222 deg/s servo ceiling, so the slow clock is needed for the rule.

**Decision (rule 0, mine).**
- HO closed. Recipe unchanged. Lead candidate unchanged. `fallback.job` stays IL (seed 122). Get-up stays parked.
- **New line: the 3 cm rule, inside the trained band, on the slow clock.** It is Tom's settled rule (11-10), and no candidate meets it. First night of this line. It is not a remedy for the spin, and I expect it to be worse there: SL3 and L3 spin in 0.93 of the long walks on one-yield C with the hold.
  Whether plant C is right about that only the robot can say, so the spin is reported and does not decide the arm. If the rule is met, a spin on one-yield C still keeps such a student from being a hardware candidate until it is dealt with.

**Tonight (2026-12-26; 44 jobs, 11 blocks of about 52 min; preflight PASSED 0 bad of 44; all on `train/legs-pin-1222`, the tree SL3 trained on).** With stored SL3 the three arms make a 2×2: reference 3 / 4 cm, low-step penalty 0 / 10.

| blocks | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1, 4, 7 | SL4 | `robot_legs_prec131_walk_sagdr_vol_i86s2_lg145_l4_f055` (+ `_s1`, `_s2`; seeds 150–152) | SL3 (`prec128_…_l3_f055`) | reference lift 3 → 4 cm (`--mimic-lift 0.04 --swing-height 0.045`) | median step 27 → about 33 mm; most steps reach 3 cm |
| 2, 5, 8 | SL3L | `robot_legs_prec132_…_l3_f055_ls10` (same seeds) | SL3 | `--w-low-swing` 0 → 10 | the lowest steps come up, the median little |
| 3, 6, 9 | SL4L | `robot_legs_prec133_…_l4_f055_ls10` (same seeds) | SL4 | `--w-low-swing` 0 → 10 | every step reaches 3 cm |
| 10 | SL3 | `prec128_…_l3_f055_s2` (seed 138, held since 12-23) | SL | none | extra: third control seed; counts toward no bar |
| 11 | IL | `_c135` | IL | none | extra: candidate pool; may be left over |

**Pre-committed**, per arm, over its students (9 if all seeds finish; `step_lift.py` on D, 2 seeds; a teacher counts if it finishes at ≥ 270M, and a verdict needs two):
- **(R) the rule is met** if on at least 2 of 3 teachers ≥ 95 % of the steps, pooled over its three students, peak at ≥ 3.0 cm. **(P) progress** if the median peak is ≥ 3.0 cm on both feet on at least 2 of 3 teachers.
- **(S) still slow:** ticks with a joint above 180 deg/s ≤ 0.30, arm mean (SL3 0.09–0.29, IL 0.01–0.15). Tom's 11-06 verdict asks for slow joints, so an arm that only lifts by running at the ceiling does not hold.
- **(N) no harm:** no falls on the six directions at gain 1 for ≥ 7 of 9 students, at most one x1.5 miss (D and C), straight compass share ≥ 0.90. The `walk` travel bar (0.30 m) is not counted, because the slow clock is known to miss it; it is reported, with the speed reached at 0.24.
- (R) + (S) + (N): the arm is replicated at three new seeds and becomes the walking recipe if it repeats. (P) without (R): the next step is the low steps of that arm, one variable. Neither (P) on any arm: the reference is not the lever at this clock, and the line gets a second night only for a slower clock.
- Reported, not counted: long walks with the hold on one-yield C and D, start and stop steps (`walk_steps_L/R`), lowest-corner clearance.

### Night of 2026-12-26 (evaluated 2026-12-27)

**The 4 cm reference with the low-step penalty (SL4L) gives the first students whose in-band steps reach 3 cm: 0.95 of the steps on seed 150. It does not hold: seed 151 reaches 0.56, because its right foot stays at about 2.8 cm, and seed 152 was capped at 188M.
No arm meets the pre-committed bars (R) or (P). Neither variable does it alone. Tonight the line gets its second night on the one step the pre-commit left open, a slower clock (0.4–0.5 Hz).** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, 22:00–06:04, all exit 0, origin verified before every job. SL4L `_s2` was capped at 188M of 300M steps (194M run). SL3 seed 138 and IL c135 did not fit. No fixer ran on a legs job.

**Merged / branched.** Main gained one dead-code cleanup (`cd266055`). Open and not mine: #425–#450 (#417's v9 stack, now with the `line_rough` fix as #450), #355 / #360 (firmware, waiting on the robot). Nothing there bears on the legs line.
Mine, on main: the gait clock may go down to 0.4 Hz (`GAIT_FREQ_MIN`). `_mimic_ref` held the stride at its 0.5 Hz value below that, so `--gait-freq` refused it; the floor is now the run's own slowest draw where that is lower. Bit-exact for every existing run (test added).
The same commit on top of `train/legs-pin-1222` is `train/legs-pin-1227`, where tonight's jobs train.

**Step height in the trained band** (`step_lift.py`, D, 0.10 / 0.18 / 0.24 m/s, 2 seeds; three students per teacher; outputs in `/tmp/plan1227/`)

| arm (reference, penalty) | teacher | median peak L / R, cm | lowest step | steps ≥ 3 cm | ticks with a joint > 180 deg/s |
|---|---|---|---|---|---|
| *SL3 (3 cm, 0), stored* | *136 / 137* | *2.4 / 2.5, 2.7 / 2.7* | *1.9 / 2.2* | *0 / 0* | *0.11 / 0.29* |
| SL3L (3 cm, 10) | 150 | 2.8 / 2.7 | 2.4 | 0.02 | 0.21 |
| | 151 | 2.6 / 2.5 | 2.0 | 0 | 0.18 |
| | 152 | 2.5 / 2.4 | 2.2 | 0 | 0.16 |
| SL4 (4 cm, 0) | 150 | 2.7 / 2.8 | 2.3 | 0.02 | 0.29 |
| | 151 | 2.3 / 3.1 | 2.0 | 0.35 | 0.30 |
| | 152 | 2.8 / 3.1 | 2.6 | 0.46 | 0.36 |
| **SL4L (4 cm, 10)** | **150** | **3.4 / 3.1** | **2.9** | **0.95** | 0.33 |
| | 151 | 3.2 / 2.8 | 2.4 | 0.56 | 0.25 |
| | *152 (194M, not counted)* | *3.1 / 2.9* | *2.6* | *0.46* | *0.36* |


- **(R) not met by any arm, (P) not met by any arm.** SL4L meets both on seed 150 and neither on seed 151 (left 0.99 of its steps, right 0.12). Seed 152 stopped at 194M, under the 270M bar; counting it would not change the verdict (its right foot has a median of 2.9 cm).
- The two variables together do more than either alone: over the arm's steps SL3L 0.01, SL4 0.28, SL4L 0.65 (0.75 on its two counted teachers). The computed best-paid peaks (29 / 33 / 33 mm) match the measured medians (26 / 28 / 31) in order, 2–5 mm high.
- (S) is at its bar: SL4L 0.32 of the ticks (0.29 on the two counted teachers), SL4 0.32 (over it), SL3L 0.18.

**(N) no harm: met by all three arms.**

| | bar | SL3L | SL4 | SL4L |
|---|---|---|---|---|
| students without falls on the six directions, gain 1 | ≥ 7 of 9 | 9 | 9 | 9 |
| x1.5 misses, D and C | ≤ 1 | 0 | 0 | 0 |
| straight compass share, D | ≥ 0.90 | 1.00 | 0.97 | 1.00 |
| *reported:* compass share walk + turn | – | 0.38 | 0.30 | 0.40 |
| *reported:* `walk` travel ≥ 0.30 m (either gain) | – | 0 of 9 | 1 of 9 | 2 of 9 |
| *reported:* `stride1 0.6 refit` falls, D / C (0.6 m/s, which the firmware clamps to 0.24) | – | 10 / 12 of 72 | 4 / 22 | 20 / 28 |
| *reported:* `pose` counts on `walk → stop robot`, D | – | 64 of 72 | 72 | 68 |

**Long walks with the heading hold** (12 s, 8 seeds, 288 walks per cell; reported, not counted)

| arm | rate over 1.5, one-yield C | falls, one-yield C | rate over 1.5, D | falls, D |
|---|---|---|---|---|
| SL3L | 0.88 | 22 | 0.07 | 0 |
| SL4 | 0.76 | 16 | 0.26 | 1 |
| SL4L | 0.93 | 10 | 0.15 | 0 |
| *pool with the hold (12-26)* | *0.67* | *15 of 2432* | | |

- The spins there were expected (12-26). **The falls were not: 3–8 % of the long walks on one-yield C, against 0.6 % for the pool.** None of these students is a hardware candidate.

**Where the height comes from** (`lift_diag.py`, one 8 s walk at 0.2 m/s on D, six students). The joint goals fold the leg by only 15–23 mm in the pelvis frame, against the 30–40 mm of the reference, and the joints follow the goals. The sole still peaks 24–35 mm over the floor.
So on 11 of the 12 feet 25–54 % of the peak comes from the pelvis moving and not from the leg (peaks taken per cycle, not at the same tick). The 3 cm rule is about the foot and is read as before, but a step made by tipping the body is not the level step of the 11-11 hardware notes. How the pelvis moves at the peak (roll, pitch or height) was not separated. I report this split for S45 tomorrow.

**Decision (rule 0, mine).**
- **SL3L and SL4 closed.** Neither variable alone gets the feet there. **SL4L is the parent for tonight.**
- **The line gets its second night, on a slower clock only, as pre-committed.** The pre-commit's wording for this case was "the reference is not the lever at this clock". The data do not support that wording: with the penalty the reference does move the step (0 → 0.95 and 0.56). I keep to the rule it set anyway.
  A penalty that starts above 3 cm (`--low-swing-clear 0.035`, computed best 35 mm at 0.55 Hz) is the obvious other step; it is noted here and not queued.
- *Why the clock could do it:* the reward arithmetic for SL4L (`dose3.py`, the calculation that ranked the arms correctly so far) puts the best-paid peak at 33 mm and 217 deg/s at 0.55 Hz, 38 mm and 191 deg/s at 0.45 Hz. So the step should rise and the joints slow down together.
  The cost is speed: the reference's stride is capped, so its top speed goes with the clock (0.18 → 0.14 m/s). SL4L walks 0.13 m/s at a commanded 0.24 today.
- SL3 seed 138 is held: the 2×2 is read, so a third control changes nothing (`WHY-1227-sl3-s2.txt`). IL c135 stays last. Lead candidate unchanged (IZ 106 d0). `fallback.job` stays IL (seed 122). Get-up stays parked.

**Tonight (2026-12-27; 48 jobs, 12 blocks of about 52 min; preflight PASSED 0 bad of 48; the first 11 blocks on `train/legs-pin-1227`).** One arm with seven seeds and its parent with four new ones, because the two full SL4L seeds differ by 0.4 on the main measure and three seeds could not separate the arms.

| blocks | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1, 2, 4, 6, 8, 9, 11 | **S45** | `robot_legs_prec134_walk_sagdr_vol_i86s2_lg145_l4_f045_ls10` (+ `_s1` … `_s6`; seeds 153–159) | SL4L | `--gait-freq` 0.5,0.6 → 0.4,0.5 | median step 31 → about 36 mm, every step ≥ 3 cm, joints slower |
| 3, 5, 7, 10 | SL4L | `robot_legs_prec133_…_l4_f055_ls10_s3` … `_s6` (seeds 153–156) | SL4 | none (control replicates) | the spread of the parent |
| 12 | IL | `_c135` (`train/legs-pin-1222`) | IL | none | candidate pool; may be left over |

**Pre-committed for S45** (students only; teachers that finish at ≥ 270M; at least three are needed; `step_lift.py` on D, 2 seeds):
- **(R)** at least 95 % of the steps, pooled over a teacher's three students, peak at ≥ 3.0 cm, on at least two thirds of the teachers. **(P)** median peak ≥ 3.0 cm on both feet on at least two thirds.
- **(S)** ticks with a joint above 180 deg/s ≤ 0.30, arm mean.
- **(N)** no falls on the six directions at gain 1 for at least 7 of 9 students (the same share of whatever number runs), x1.5 misses (D and C) on at most 1 student in 9, straight compass share ≥ 0.90.
- (R) + (S) + (N): S45 becomes the walking recipe for the 3 cm rule, and its best student goes through the candidate check (long walks with the heading hold). (P) without (R): a third night, on the penalty's start height. Neither: the line is parked, and I write down what it showed.
- Reported, not counted: walking speed at 0.24, travel in the `walk` probe, `pose` counts at stops, spins on one-yield C and D with the hold, start and stop steps. The same (R) read over all SL4L teachers.

### Night of 2026-12-27 (evaluated 2026-12-28)

**The slower clock (S45, 0.4–0.5 Hz) does not raise the step. None of its six teachers meets (R) or (P): 16–58 % of the steps reach 3 cm. It does slow the joints (0.26 of the ticks above 180 deg/s, against 0.33 at 0.5–0.6 Hz).
It also loses the left sidestep on all 18 students, so it misses (N) as well. S45 is closed. Across both clocks the shortfall is mostly one foot: the other clears 3 cm, and which foot it is changes with the seed.
Tonight is the third and last night of the line, back on the 0.5–0.6 Hz parent (SL4L), on the one cause left untested: the low-step penalty stops paying at exactly the 3 cm the rule asks for.** That is a departure from the pre-commit, which said to park; the reason is under "Decision". Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, 22:00–05:50, all exit 0, origin verified before every job, no fixer. Six S45 teachers (seeds 153–158; the last at 288M of 300M steps) and three SL4L (153–155) count. SL4L seed 156 and S45 seed 159 did not fit and are held (`WHY-1228-sl4l-s6-s45-s6.txt`): both arms are read.

**Merged / branched.** Nothing merged by me. Main gained `make deploy CMD_SLEW` (#266), a stop grace for the flail guard (off by default, #266) and a second table in `grade.py`, the trips the robot's own guard would make (#452). The cells are unchanged. The open PRs (#417's v9 stack, #405, firmware #355 / #360) do not bear on the legs line.

**Step height in the trained band** (`step_lift.py`, D, 0.10 / 0.18 / 0.24 m/s, 2 seeds, three students per teacher; outputs in `/tmp/plan1228/`)

| arm | teacher | median peak L / R, cm | lowest step | steps ≥ 3 cm | of which L / R | ticks with a joint > 180 deg/s |
|---|---|---|---|---|---|---|
| **S45** (0.4–0.5 Hz) | 153 | 2.65 / 3.07 | 2.5 | 0.43 | 0.00 / 0.85 | 0.25 |
| | 154 | 3.44 / 2.85 | 2.6 | 0.52 | 1.00 / 0.04 | 0.24 |
| | 155 | 2.79 / 3.47 | 2.4 | 0.58 | 0.17 / 1.00 | 0.31 |
| | 156 | 2.99 / 3.00 | 2.6 | 0.46 | 0.44 / 0.48 | 0.25 |
| | 157 | 2.86 / 3.25 | 2.5 | 0.55 | 0.09 / 1.00 | 0.29 |
| | 158 | 2.82 / 2.89 | 2.7 | 0.16 | 0.04 / 0.28 | 0.25 |
| SL4L (0.5–0.6 Hz) | *150, 12-26* | *3.37 / 3.13* | *2.9* | *0.95* | *1.00 / 0.90* | *0.33* |
| | *151, 12-26* | *3.17 / 2.75* | *2.4* | *0.56* | *0.99 / 0.12* | *0.25* |
| | 153 | 2.54 / 2.86 | 2.4 | 0.04 | 0.00 / 0.08 | 0.34 |
| | 154 | 2.85 / 3.30 | 2.6 | 0.53 | 0.18 / 0.88 | 0.32 |
| | 155 | 3.23 / 3.29 | 2.9 | 0.92 | 0.99 / 0.85 | 0.40 |

- **S45: (R) 0 of 6, (P) 0 of 6** (seed 156 misses (P) by 0.1 mm on the left foot; it would not change the verdict). **(S) met: 0.26.**
- **SL4L over its five full teachers:** (R) 1 of 5, (P) 2 of 5, steps ≥ 3 cm 0.60 on average with a range of 0.04–0.95, and (S) missed at 0.33. The 12-26 result on seed 150 was a good seed, not the arm.
- **The reward arithmetic failed here.** It ranked the arms correctly on 12-26 and 12-27. For S45 it promised 38 mm at 191 deg/s; the median step is 30 mm, no higher than SL4L's. It does not model the body, and the two feet are the same to it.
- **One foot falls short, not both.** In 7 of the 11 full teachers the feet differ by 0.3 cm or more, with the left lower in five and the right lower in two (`--w-mirror-loss 1.0` is on in all of them). The higher foot has a median ≥ 3.0 cm in 9 of 11.

**(N) no harm: S45 misses it on the compass; SL4L meets it.**

| | bar | S45 | SL4L (153–155) |
|---|---|---|---|
| students without falls on the six directions, gain 1 | ≥ 7 of 9 (14 of 18) | 18 of 18 | 9 of 9 |
| students with an x1.5 miss, D and C | ≤ 1 of 9 | 0 of 18 | 0 of 9 |
| straight compass share, D | ≥ 0.90 | **0.74** (by teacher 0.54–0.88) | 1.00 |
| *reported:* compass share walk + turn | – | 0.26 | 0.41 |
| *reported:* `walk` travel, m | (0.30) | 0.21–0.29 | 0.21–0.25 |
| *reported:* `pose` counts on `walk → stop robot`, D | – | 12 of 144 | 72 of 72 |
| *reported:* `stride1 0.6 refit` falls, D / C | – | 35 / 40 of 144 | 19 / 25 of 72 |
| *reported:* falls on the other walk probes, C | – | 21, all on teacher 154 | 0 |
| *reported:* distance in 10 s at 0.24 commanded, D | – | 1.08 m | 1.17 m |

- **S45 cannot sidestep left.** Heading L holds on 0 of 144 episodes, at 14–41 % of the commanded 0.15 m/s (the bar is 50 %); the direction is within 30 deg on 17 of 18 students. SL4L holds it on all 72, at 61–77 %. Back-left fails on 13 of 18 students, on direction and not on speed, and front-left on the three of teacher 154. To the right S45 keeps up (62–87 %).
  The reference's top speed goes with the clock (0.14 m/s at 0.45 Hz), which explains a slow student but not why only the left side drops under half speed. I did not look further.
- The `pose` counts at the stop drop from every stop to 1 in 12. The stop then comes at another point of the gait cycle, so this may be the timing and not the policy.
- `stride1 0.3 robot` counts a `pose` trip on every S45 episode on D (144 of 144), and the direction probes likewise, as they do for SL4L. In `grade.py`'s new second table the firmware's own guard would trip on nearly all of them too (teacher 156: 5 of 8 on two students).

**Long walks with the heading hold** (12 s, 8 seeds; reported, not counted)

| arm | rate over 1.5, one-yield C | falls, one-yield C | rate over 1.5, D | falls, D |
|---|---|---|---|---|
| S45 | 0.92 | 92 of 576 (16 %) | 0.14 | 0 |
| SL4L (153–155) | 0.78 | 26 of 288 (9 %) | 0.29 | 0 |
| *SL4L (150–152), 12-26* | *0.93* | *10 of 288* | *0.15* | *0* |
| *pool with the hold (12-26)* | *0.67* | *15 of 2432* | | |

- **Falls on one-yield C are rising along this line:** 0.6 % for the pool, 3–8 % for the arms of 12-26, 16 % for S45. By teacher S45 has 22, 52, 3, 15, 0 and 0 of 96; SL4L has 1, 6 and 19, and the 19 belong to seed 155, the one that nearly meets the step rule.
  A higher step is less stable there. On D there are none. None of these students is a hardware candidate.

**Leg or body?** (`lift_diag.py`, one 8 s walk at 0.2 m/s on D, one student of each of S45 153–156 and 158, and of SL4L 155). The joints fold the leg by 15–32 mm against the 40 mm of the reference; the sole peaks at 27–37 mm. On S45 the leg gives 52–76 % of the peak on 9 of 10 feet.
On the tenth (155 L) the leg folds 32 mm and the sole rises only 30, so there the body takes height away. SL4L 155, which nearly meets the rule, does it with the body on the right: 12 mm of leg, 37 mm of sole. So the rule can be met by tipping, and a student that meets it needs this split beside it.

**Decision (rule 0, mine).**
- **S45 closed:** no higher step, and a lost direction. The slower joints do not pay for that.
- **The line gets a third and last night. The pre-commit said to park it at this result, and I am not following that.** Reason: the penalty is `max(0, 3 cm − peak)`, so it pays nothing from exactly the height the rule asks for, and it fades out where the marginal foot of nearly every teacher sits (2.5–3.0 cm).
  I had listed this test on 12-27 for the case that the medians reached 3 cm. It is the one stated cause in this line that has not been tested, and rule 4 allows one night for that. The cost of being wrong is one night with no other live line waiting for the GPU (the spin and the march wait for the robot).
- **The parent is SL4L, not S45,** because an arm on S45 starts with a direction missing. The price: SL4L already misses (S) (0.33 against 0.30), and a higher step will not lower that. So I do not expect a finished recipe tomorrow. The night answers a narrower question: can the 3 cm rule be met on most seeds at all, and at what joint speed?
  (My first queue this morning was on S45; I replaced it when the compass grade came in. Nothing had run.)
- Lead candidate unchanged (IZ 106 d0). `fallback.job` stays IL (seed 122). Get-up stays parked. IL c135 stays last.

**Tonight (2026-12-28; 52 jobs, 13 blocks of about 52 min, of which 9–10 fit; preflight PASSED 0 bad of 52; the first 12 blocks on `train/legs-pin-1227`, the tree SL4L 153–155 trained on).**

| blocks | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1, 3, 5, 7, 9, 11 | **C40** | `robot_legs_prec135_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c40` (+ `_s1` … `_s5`; seeds 160–165) | SL4L | `--low-swing-clear` 0.03 → 0.04 | the lower foot of each teacher passes 3 cm |
| 2, 4, 6, 8, 10, 12 | **C35** | `robot_legs_prec136_…_ls10c35` (same seeds) | SL4L | `--low-swing-clear` 0.03 → 0.035 | the same at a smaller dose, with less joint speed |
| 13 | IL | `_c135` | IL | none | candidate pool; will probably be left over |

The arithmetic at 0.55 Hz puts the best-paid peak at 32–33 mm for SL4L, 35 mm for C35 and 35–36 mm for C40, all at 213–226 deg/s. It was wrong about S45, so I do not lean on it.

**Pre-committed, per arm** (students only; teachers at ≥ 270M; at least three needed; `step_lift.py` on D, 2 seeds; SL4L's five full teachers are the control):
- **(R)** at least 95 % of the steps, pooled over a teacher's three students, peak at ≥ 3.0 cm, on at least two thirds of the teachers. **(S)** ticks with a joint above 180 deg/s ≤ 0.30, arm mean. **(N)** as before, compass included.
- (R) + (S) + (N): the arm is the walking recipe for the 3 cm rule and its best student goes through the candidate check. If both arms hold, C35 is taken.
- (R) + (N) without (S): the rule can be met, at a joint speed I then know. It is written down as that, no student becomes a candidate, and the line stops here; joint speed at that step height would be a new question with its own case to make.
- **(R) missed on both arms, medians included: parked.** A fourth night on step height needs a robot result or a word from Tom, not a new variable.
- Reported, not counted: the leg / body split, the difference between the feet, long walks with the hold, stops.

### Night of 2026-12-28 (evaluated 2026-12-29)

**Starting the low-step penalty above 3 cm does nothing for the step. C40 (from 4 cm) meets the 3 cm rule on 0 of 4 full teachers and C35 (from 3.5 cm) on 1 of 4; the bar was two thirds. The share of steps ≥ 3 cm is 0.58 and 0.62, against 0.60 for the parent SL4L.
The one teacher that meets it (C35 seed 161) has all steps of all three students at ≥ 3.2 cm, gets about half of that height from the body and not the leg, runs its joints over the speed bar, and falls in 64 of 96 long walks on one-yield C.
The step-height line is parked, as pre-committed, after three nights. Tonight has no new variable: twelve teachers of the two usual recipes at fresh seeds, to find a better candidate for the robot's return.** Simulation only; the robot is still waiting on the power board (#362, #371).

**The runner.** 36 jobs, 22:00–05:56, all exit 0, origin verified before every job, no fixer. C40 seeds 160–163 and C35 seeds 160–163 count. C40 seed 164 was capped at 239M (245M run), under the 270M bar. C35 seeds 164 / 165 and C40 seed 165 did not fit and are held (`WHY-1229-c35-c40-s4-s5.txt`): neither arm could still reach its bar.

**Merged / branched.** Nothing merged; main has not moved since yesterday's plan. New on branches: the runbook for the first robot session (`docs/362-session-plan`, local), #417's rebased stack (`land/417-torso-v9-stack`), and #355 / #360 brought up to main. None of them changes the legs plant or the trainer for tonight's jobs, which run on the pinned `train/legs-pin-1222`.

**Step height in the trained band** (`step_lift.py`, D, 0.10 / 0.18 / 0.24 m/s, 2 seeds, three students per teacher; outputs in `/tmp/plan1229/`)

| arm | teacher | median peak L / R, cm | lowest step | steps ≥ 3 cm | of which L / R | ticks with a joint > 180 deg/s |
|---|---|---|---|---|---|---|
| **C40** | 160 | 3.18 / 2.99 | 2.9 | 0.65 | 0.89 / 0.42 | 0.33 |
| | 161 | 2.80 / 3.45 | 2.6 | 0.50 | 0.00 / 1.00 | 0.30 |
| | 162 | 2.99 / 3.35 | 2.7 | 0.74 | 0.47 / 1.00 | 0.37 |
| | 163 | 2.82 / 3.13 | 2.6 | 0.44 | 0.00 / 0.89 | 0.33 |
| | *164 (245M, not counted)* | *2.86 / 2.96* | *2.6* | *0.23* | *0.11 / 0.35* | *0.32* |
| **C35** | 160 | 3.20 / 2.96 | 2.7 | 0.69 | 0.99 / 0.40 | 0.32 |
| | **161** | **3.41 / 3.43** | **3.2** | **1.00** | **1.00 / 1.00** | 0.39 |
| | 162 | 2.74 / 3.31 | 2.4 | 0.55 | 0.10 / 1.00 | 0.34 |
| | 163 | 2.83 / 2.90 | 2.4 | 0.22 | 0.24 / 0.21 | 0.29 |
| *SL4L, five full teachers* | *150, 151, 153–155* | | | *0.60 (0.04–0.95)* | | *0.33* |

- **(R): C40 0 of 4, C35 1 of 4. (S) missed by both:** 0.33 and 0.34 against 0.30.
- **It is the seed, not the penalty.** Over SL4L, C35 and C40, 2 of 13 full teachers meet the rule (seeds 150 and 161). Seed 161 gives 1.00 on C35 and 0.50 on C40, so the seed number does not carry it either. One foot short, the other fine, is again the usual picture (on 5 of the 8 full teachers the medians differ by more than 0.2 cm).
- **The leg does not do what the reference asks** (`lift_diag.py`, one 8 s walk at 0.2 m/s on D, eight students). The reference folds the leg by 40 mm. In every one of these students it folds 13–22 mm, whatever the penalty; the joints follow their goals, so the policy asks for no more. The sole rises 29–37 mm, so 11–21 mm comes from the body.
  C35 seed 161 has no more leg than the others (16–19 mm). What it has more of is roll: on a left step its body rolls 9 deg toward the lifted foot, against 6–7 deg in the five other students. That is the tilted step of the 11-10 robot runs, not the level one we want.

**(N) no harm: met by both arms.**

| | bar | C40 (160–163) | C35 (160–163) |
|---|---|---|---|
| students without falls on the six directions, gain 1 | ≥ 7 of 9 (10 of 12) | 12 of 12 | 12 of 12 |
| students with an x1.5 miss, D and C | ≤ 1 of 9 | 0 of 12 | 0 of 12 |
| straight compass share, D | ≥ 0.90 | 0.97 | 0.99 |
| *reported:* compass share walk + turn | – | 0.64 | 0.29 |
| *reported:* `pose` counts on `walk → stop robot`, D | – | nearly every stop | 96 of 96 |

**Long walks with the heading hold** (12 s, 8 seeds; reported, not counted). New column: body rate over **3.0 rad/s**, the limit the robot's own flail guard uses while walking; the 1.5 of the "rate" column is the ledger's stricter line (#452).

| arm | rate over 1.5, one-yield C | over 3.0, one-yield C | falls, one-yield C | rate over 1.5, D | falls, D |
|---|---|---|---|---|---|
| C40 (160–163) | 1.00 | 0.11 | 117 of 384 (30 %) | 0.22 | 0 |
| C35 (160–163) | 0.89 | 0.14 | 88 of 384 (23 %) | 0.30 | 0 |
| *SL4L (150–155), stored* | *0.86* | *0.16* | *36 of 576* | | *0* |
| *S45, stored* | *0.92* | *0.003* | *92 of 576* | *0.14* | *0* |
| *IL and IZ 106 pool, stored* | *0.67* | *0.010* | *15 of 2496* | | |

- **The higher step falls more on one-yield C:** 23–30 % of the long walks, against 0.6 % for the pool. Both teachers of seed 161 fall most (68 and 64 of 96).
- **Most of what I have called spins in the pool would not trip the robot's guard.** Two thirds of the pool's long walks pass 1.5 rad/s, one in a hundred passes 3.0. The lead IZ 106 d0 passes 3.0 in 0 of 64 on one-yield C (peak 2.27) and 0 of 64 on D. This does not reopen the spin line; it says the 1.5 count overstates how often a walk would be stopped.

**How often does the usual recipe give a student worth checking?** The lead comes from IZ, whose other five teachers had never been graded with the hold. All 18 students of IZ, 8 seeds, beside the stored 76 of IL.
Qualifies = at most 10 of 32 long walks over 1.5 on one-yield C (the lead has 10), none of them going straight, no falls:

| recipe | students (teachers) | rate, one-yield C | qualify | their teachers |
|---|---|---|---|---|
| IL | 76 (26) | 0.68 | 7 | 6 |
| IZ | 18 (6) | 0.62 | 2 | 2 |

- About one student in ten, the same for both within what these counts can tell. The new one is IZ 105 d2 (8 of 32), but it also passes 1.5 on D in 7 of 32, where the lead has 0, and it missed the compass on 12-14 (13 of 16). **The lead stays IZ 106 d0.**

**Decision (rule 0, mine).**
- **C35 and C40 closed. The step-height line is parked**, as pre-committed: three nights (12-26 to 12-28), no hardware-confirmed gain. What it showed: a 4 cm reference with a low-step penalty brings the median step from about 1.7 to about 3 cm. Getting *every* step there happens on 2 of 13 teachers, with the joints over the speed bar, and by rolling the body.
  What it did not show: that any reward setting makes the leg fold more than about 22 mm. It comes back with a robot result or a word from Tom.
- **The 3 cm rule stays unmet by every candidate, the lead included** (IL and IZ 106 d0 step 1.3–2.1 cm in the band). It is Tom's rule and I do not relax it: the lead is the best student for a stand and for reading the sim against the robot, not a stride candidate under that rule.
- **Tonight is a candidate night, with no variable.** Every open legs question I have (spin, turn, step height) is parked until the robot walks. The runbook for the robot's first session names the #137 lead as the policy to fly if Tom says go, so a better lead is the one thing the GPU can still add to that session.
  I considered training with the heading hold in the loop. On D, the training plant, the hold already does its job, and its cost shows only on one-yield C, which is the parked measure. Not queued.
- `fallback.job` stays IL (seed 122). Get-up stays parked.
- **For the next plan, if the robot is still down: do not run a second candidate night by default.** #417's v9 walk uses an analytic gait with a small learned correction, and all 18 of its students over six seeds pass its own gate. That is another body and another gate, so the numbers do not compare directly, but it does not show this seed lottery. Whether that approach carries to the legs-only body is the pivot I would look at first.
  Step one is on CPU: does the analytic gait walk open loop on the legs plant, and how far does the leg fold? The code is on `land/417-torso-v9-stack`, not on main.

**Tonight (2026-12-29; 48 jobs, 12 blocks of about 52 min, of which 9–10 fit; preflight PASSED 0 bad of 48; all on `train/legs-pin-1222`, the tree IL c136–c140 trained on).**

| blocks | arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|---|
| 1 | IL | `robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c135` (seed 135, left over since 12-21) | IL | none | about one student in ten qualifies |
| 2, 4, 6, 8, 10, 12 | IZ | `robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_c170`, `_c172` … `_c180` (even seeds) | IZ | none | the same |
| 3, 5, 7, 9, 11 | IL | `robot_legs_prec118_…_i86s2_c171`, `_c173` … `_c179` (odd seeds) | IL | none | the same |

**Pre-committed** (all students, whatever the teacher's length):
- **Step 1:** a student goes on if it passes the 11-29 rule, qualifies as above on one-yield C with the hold (seeds 0–7), and passes 1.5 on D in at most 2 of 32. About three of 30 are expected before the rule and D are applied.
- **Step 2, fresh seeds 8–23, both plants, beside the lead** (64 long walks per plant): it replaces the lead only with no falls, no straight walk over 1.5 on either plant, at most 1 of 64 on D, and **at most 9 of 64 on one-yield C, half of the lead's 18**. The fresh seeds are there because the best of 30 will look better than it is.
- Otherwise the lead stays. No student is flashed either way, and none is a stride candidate under the 3 cm rule.
- Reported, not counted: the qualifying share of IL and IZ, the count over 3.0 rad/s, step height in the band.

### Night of 2026-12-29 (evaluated 2026-12-30)

**The line changed.** Tom, 2026-12-29: the work moves to the torso v9 body, get-up and walking (#417, #454). The 48 legs-only replicate jobs that were still queued are in `queue/held/` (`WHY-1230-legs-only-replicates.txt`). The runner trained what was put in front of them: R17 on six seeds, the get-up arms x5k_ctl, x5k_sag and x6k_dr. All exit 0, origin verified, all R17 teachers at full length.

**Get-up (torso v9).** Students (`_s128r24an3`) on the forward pair, CPU referee, front / back. C = the body the control trained on. D = the uncertain body of x6k_dr (torso mass ±25 %, CoM, joint zeros ±2°, friction 0.1–0.4, IMU mount ±3°).

| | x4k (parent; firmware profile `v6ar`, not flashed) | x5k_ctl | x5k_sag | x6k_dr |
|---|---|---|---|---|
| variable | – | none | `--supply-sag-ohm 0.06:0.23` (#365) | trains on D |
| C, friction 0.05–0.5, 64 starts each side | 64 / 64 | 64 / 64 | 64 / 64 | 64 / 64 |
| C, pushes to 15 N, of 16 | 15 / 16 | 16 / 16 | 16 / 16 | 16 / 15 |
| **D, of 32** | 26 / 32 | 26 / 32 | **32 / 32** | 24 / 27 |
| D, its own teacher, of 16 | – | 6 / 16 | 15 / 16 | 9 / 15 |
| *the reference replayed with no policy*, D, of 32 | | *32 / 32* | | |
| front, 0.23 Ω: starts of 16 that would trip L / R hip pitch | 7 / 7 | 7 / 6 | 6 / 6 | 7 / 6 |

- **The bare reference is also as good on the other cells I tried** (front, 16 starts): friction 0.05 16; pushes to 15 N 15; pushes to 30 N 5, where the control student stands 1. So far there is no cell where a get-up policy clearly beats replaying its reference.
- **x6k_dr (training on the uncertain body): not held.** It is the worst student on the very body it trained on. Closed at one seed: a mean effect that lifts it above the reference's 32 of 32 is not possible.
- **x5k_sag (#365): stands best, but does not cut the overload.** 32 of 32 against 26 is one teacher seed; not repeated, because the reference does the same without a policy.
- **The reference alone beats three of the four students on D.** Of the parts of D, each added alone, only the joint zeros cost the control a start (31 of 32 at 2°; every other term 32 of 32). At 3° it stands 24 of 32 from the front, x5k_sag 31, the bare reference 31.

**The overload comes from the reference, not from the policy.** An STS3215 held over 80 % load for 2 s drops to 20 % torque; the referee measures that and does not enforce it. With no policy at all, at 0.23 Ω:

- **Front:** a hip pitch trips in 7 of 16, always in "headpike 2", mostly on the weaker draws of the servo. The hips lift the body with the legs straight, and the load stays over 80 % through both headpike keyframes. The policy may move a joint only 0.15 rad off the reference, and every student trips as often as the reference does.
- **Back:** the right shoulder trips in 16 of 16 at 2.0 s, because the idle arms are held pressed on the floor. The students do avoid this one (1–2 of 16).
- Going through the headpike faster makes the hips worse (12 of 16).

**New reference, `getup_ref_v6ar_fwdk_{prone,supine}.npz`** (`fwd_getup_kneel`): the hips fold over bent knees, then the knees straighten; the press takes 1.7 s instead of 4; from the back the arms start along the body. Replayed with no policy:

| | old, front / back | kneel, front / back |
|---|---|---|
| robustness grid, of 216 (old: 12-18, #417) | 216 / – | 216 / 216 |
| C, of 32 | 32 / 32 | 32 / 32 |
| C, front only, of 16: friction 0.05 · 15 N · 30 N | 16 · 15 · 5 | 16 · 15 · 5 |
| joint zeros ±3°, front, of 32 | 31 | 31 |
| D, of 32 | 32 / 32 | 31 / 32 |
| 0.23 Ω, of 16: a hip pitch trips | 7 / 2 | **1 / 0** |
| 0.23 Ω, of 16: a shoulder trips | 2 / 16 | **1 / 0** |

  The one fall on D is after the stand (up at 39 s, down at 46 s), not in the new part. The shins carry at most 10 N each and nothing touches itself (design plant). Not checked: the impact of the knees on a hard floor, and the load on the real servos.

**Walking (torso v9): R17** (`robot_v9_walk_r17_labc`, `_s1` … `_s5`; seeds 84–89, three students each). R7's recipe with the foot-off sag drawn 1.5–9.6° on both sides, because the left value was measured on the yoke that has since been replaced. Graded beside R7's 18 students on the same seeds and the same body (sag 1.5–9.6° both sides), controller v7.

| 18 students each, seeds 84–89 | R17 | R7 |
|---|---|---|
| the gate's card and travel terms, `measured` / `off` chain | 18 / 14 | 18 / 8 |
| walking falls of 64, mean, `measured` / `off` | 1.4 / 1.4 | 2.2 / 2.4 |
| lean, worst (≤ 3°) · heading drift, worst (≤ 15°/m) | 2.5° · 14.3 | 2.3° · 13.7 |
| seeds with more than 1 of 3 students falling at seed 707 | 1 (85) | 1 (89) |
| small-kick probe, falls of 576 | 93 | 77 |
| room falls of 64 per card, 18 students, `measured`: wander / route / cables | 140 / 15 / 191 | 116 / 3 / 199 |
| **room falls per seed (of 576)**, 84 … 89 | 54, 86, 51, 66, 39, 50 = **346** | 45, 64, 41, 54, 55, 59 = **318** |

- The misses on the `off` chain are all travel, 1–4 cm short of the bare reference for R17, up to 12 cm for R7.
- **R17: no harm, no gain.** It falls 4.7 more per seed than R7 in the room, less than R7's spread between seeds (SD 8.6), but on four of six seeds and mostly in the wander and route cards. It is not adopted.
- **R7 does not need the new sag:** its students were trained on the narrow one and walk on the wide one as well as R17 does. The walking candidate stays `robot_v9_walk_r7_labc_s128r24d1` (section 30.14 of the walk-reference document).

**Decision (rule 0, mine).**
- **x6k_dr and R17 closed; x5k_sag not pursued.** #365's question is answered: training with supply sag does not cut the overload, because the reference carries it.
- **An overload price in the reward is built but not queued** (`--w-overload`, off by default, branch `train/w-overload` only). The policy has 0.15 rad to work with and the reference needs a different path.
- **Tonight asks whether a get-up policy can beat its own reference at all**, on the new kneel reference.
- `fallback.job` stays R17 at a fresh seed: it is a valid v9 job and does not matter more than that.

**Queued (2026-12-30; 23 teachers, each with its student; branch `train/w-overload`; preflight PASSED, 0 bad of 46).** 150M steps, about 38 min per pair. The `1230000…` block runs this morning and, on an idle GPU, by day; the `123022…` block at 22:00.

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| KN | `robot_getup_x8k_kneel` (+ `_s1` … `_s5`) | x5k_ctl | the reference: `getup_ref_v6ar_fwdk_supine.npz` | the student keeps the reference's low load: a hip pitch trips in ≤ 2 of 16 from the front at 0.23 Ω |
| KR | `robot_getup_x9k_kneel_r05` (same seeds) | KN | `--rise-ref-residual` 0.15 → 0.05 | with less room to leave the reference it stops losing starts the bare reference stands |
| KZ | `robot_getup_x10k_kneel_z` (same seeds) | KN | starts from a zero policy (`--policy-zero-init --policy-init-std 0.15`) instead of x4k | as in the walk (R7), learning from the reference up ends at or above it |
| control | `robot_getup_x5k_ctl_s1` … `_s5` | x4k | none | – |

Seeds 0–2 decide; seeds 3–5 are replicates.

**Pre-committed.** Each student is graded beside its own reference replayed with no policy, front and back: D and joint zeros ±3° (32 starts each), pushes to 30 N (32), C, and trips at 0.23 Ω (16).
- An arm **holds** if at least 2 of 3 students lose at most 1 start against the bare reference in every cell, trip a hip in at most 2 of 16, and beat the reference at 30 N by at least 6 of 32 starts, the only cell where it leaves room.
- **If no arm holds, get-up training stops.** The plan is then the kneel reference with a zero policy on the robot, once Tom calls the session, and the GPU goes back to walking.
- If an arm only matches the reference, that is not a reason to fly it.

#### Addendum, 2026-12-30 06:30: the first seed of the three kneel arms

`robot_getup_x8k_kneel` (KN), `robot_getup_x9k_kneel_r05` (KR), `robot_getup_x10k_kneel_z` (KZ), seed 0, each with its student, trained 04:18 – 06:14 at full length. All six score 8/8 and 8/8 on the forward scorecard, so the scorecard does not separate them. Students against the kneel reference replayed with no policy, front / back:

| | reference alone | KN | KR (0.05 rad) | KZ (zero start) | x5k_ctl (old motion) |
|---|---|---|---|---|---|
| **pushes to 30 N, of 32** | 9 / 4 | 20 / 26 | **25 / 27** | 17 / 15 | 4 / 10 |
| joint zeros ±3°, of 32 | 31 / 32 | 32 / 32 | 32 / 32 | 32 / 32 | 24 / 32 |
| D, of 32 | 31 / 32 | 32 / 32 | 31 / 32 | 32 / 32 | 26 / 32 |
| C, of 32 | 32 / 32 | 32 / 32 | 32 / 32 | 32 / 32 | 32 / 32 |
| 0.23 Ω, of 16: L / R hip pitch would trip, front | 1 / 1 | **1 / 4** | 0 / 1 | 1 / 0 | 7 / 6 |
| the same, back | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 1 | 2 / 2 |
| 0.23 Ω, of 16: L / R shoulder would trip, front | 1 / 1 | 0 / 0 | 2 / 2 | 0 / 0 | 0 / 3 |
| **pre-committed bar, this seed** | – | misses (hip trips) | **meets** | **meets** | – |

(x5k_ctl on D from the earlier table; its own reference is the old one. Its 0.23 Ω row was run again and repeats.)

- **For the first time on this body get-up policies clearly beat their reference**, and only where the reference left room: at 30 N by 8 – 16 of 32 from the front and 11 – 23 from the back. One teacher seed per arm; the bar needs 2 of 3.
- **KN misses on load:** the right hip pitch would trip in 4 of 16 from the front, and in 3 of 32 even on C, where the reference and the other two arms have none. Its hypothesis (≤ 2 of 16) does not hold on this seed.
- **KR's hypothesis could not show:** KN lost none of the starts that a smaller residual was meant to save. What KR has over KN here is fewer hip trips and no loss at 30 N.
- **The kneel motion is not free of overload off the nominal body:** with joint zeros off by 3° the reference itself would trip a right hip in 7 of 32 and a left one in 3 of 32. That was not in the plan's table.
- Not run: the SIL column. The compiled profile plays the old reference, so the harness refused these runs.

**Decision:** the queue stays as planned (seeds 1 and 2 decide, seeds 3 – 5 are replicates). The `1230000…` block runs by day through `day_run.sh`, from just after the 07:00 stop.

#### Addendum, 2026-12-30 10:30: second seeds; KR and KZ hold, KN does not

Run by day (`day_run.sh`, from 07:06): seed 1 of all three arms and of the control, and seed 2 of KN, each with its student. All at full length, `SYNC=ok`, all students 8/8 and 8/8 on the forward scorecard. Same cells and driver as the 06:30 addendum; students, front / back:

| | reference alone | KN s1 | KN s2 | KR s1 | KZ s1 | x5k_ctl s1 (old motion) |
|---|---|---|---|---|---|---|
| **pushes to 30 N, of 32** | 9 / 4 | 17 / 27 | 23 / 28 | **22 / 25** | **24 / 25** | 1 / 3 |
| joint zeros ±3°, of 32 | 31 / 32 | 30 / 32 | 32 / 32 | 32 / 32 | 32 / 32 | 23 / 23 |
| D, of 32 | 31 / 32 | 31 / 32 | 32 / 32 | 31 / 32 | 32 / 32 | 25 / 23 |
| C, of 32 | 32 / 32 | 32 / 32 | 32 / 32 | 32 / 32 | 32 / 32 | 32 / 32 |
| 0.23 Ω, of 16: L / R hip pitch would trip, front | 1 / 1 | **2 / 4** | **1 / 3** | 1 / 1 | 0 / 0 | 6 / 7 |
| the same, back | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 2 / 2 |
| **pre-committed bar** | – | misses | misses | **meets** | **meets** | – |

- **KR (0.05 rad) and KZ (zero start) hold:** two seeds of two each, so seed 2 cannot undo it. A get-up policy can beat its reference on this body. Get-up training goes on.
- **KN does not hold: 0 of 3 seeds.** It stands as well as the others; the right hip would trip in 4, 4 and 3 of 16. Closed.
- **KR and KZ are not separated.** At 30 N: KR 25 / 27 and 22 / 25, KZ 17 / 15 and 24 / 25. Hip trips with the zeros ±3° off, L / R of 32 from the front: reference 3 / 7; KR 1 / 3 and 1 / 4; KZ 1 / 6 and 1 / 1.
- **The gain has an upper limit.** At pushes to 45 N (not in the pre-committed cells; reference, KR and KZ, seeds 0 and 1) everything stands 0 – 2 of 32, the reference 1 / 0. The policies trained on pushes to 30 N, the size they are graded on; no size between 30 and 45 N was tried.
- Not run: the SIL column, as at 06:30.

**Decision (rule 0, mine): complete the square.** New arm **KRZ**, `robot_getup_x11k_kneel_r05z`: KR with KZ's zero start. Parent KR, one variable.
- Hypothesis: it keeps KR's stands at 30 N and trips a hip less often with the zeros off.
- Seeds 0 – 2 (`1230000210` … `0231`) follow the day block, done about 14:00. Seeds 3 – 5 take KN's slots tonight; KN's seeds 3 – 5 are in `queue/held/` (`WHY-1230-kneel-x8k-seeds.txt`).
- **Pre-committed:** KRZ replaces KR if at least 2 of its seeds 0 – 2 meet the bar above **and** those seeds have fewer hip trips in total than KR's same three seeds at zeros ±3° (L + R, front + back; KR so far 8 and 9). Otherwise the get-up candidate comes from KR or KZ, on all six seeds each.
- KR, KZ and control seeds 3 – 5 stay. Preflight PASSED, 0 bad of 35. **Still to grade tomorrow:** KR s2, KZ s2, x5k_ctl s2, KRZ, and tonight's seeds. Driver: `/tmp/plan1230b/drive_s12.py <arm_seed> …`.

### Night of 2026-12-30 (evaluated 2026-12-31)

**36 jobs since the 10:30 addendum (12 by day, 24 by night), all exit 0, every job on origin's tip** (`train/w-overload` d83b16c8): seeds 2–5 of KR (`x9k_kneel_r05`), KZ (`x10k_kneel_z`) and the control (`x5k_ctl`), and seeds 0–5 of KRZ (`x11k_kneel_r05z`), each with its student. All 24 students of the four arms (six seeds each) score 8/8 and 8/8 on the forward scorecard, which again separates nothing. `fixer.log` has no new entry. The queue ran dry at 05:34.

**Get-up: the pre-committed cells**, all six seeds, students, front / back. The bare reference was run again on today's `main` and repeats 12-30's numbers exactly, so the two days compare. "Hip trips" = starts in which a hip pitch would hit the servo's overload cutoff, L + R, front + back (128 joint-starts).

| student | 30 N, of 32 | zeros ±3°, of 32 | D, of 32 | C, of 32 | 0.23 Ω, L / R hip pitch would trip, of 16: front · back | hip trips, zeros ±3° | hip trips, D | bar |
|---|---|---|---|---|---|---|---|---|
| *reference alone* | 9 / 4 | 31 / 32 | 31 / 32 | 32 / 32 | 1 / 1 · 0 / 0 | 20 | 8 | – |
| KR s0 | 25 / 27 | 32 / 32 | 31 / 32 | 32 / 32 | 0 / 1 · 0 / 0 | 8 | 4 | meets |
| KR s1 | 22 / 25 | 32 / 32 | 31 / 32 | 32 / 32 | 1 / 1 · 0 / 0 | 9 | 5 | meets |
| KR s2 | 25 / 25 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 13 | 6 | meets |
| KR s3 | 22 / 25 | 32 / 32 | 32 / 32 | 32 / 32 | 2 / 1 · 0 / 0 | 17 | 11 | meets |
| KR s4 | 21 / 22 | 31 / 32 | 32 / 32 | 32 / 32 | 1 / 2 · 0 / 0 | 8 | 8 | meets |
| KR s5 | 18 / 15 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 12 | 6 | meets |
| **KR, sum of 6** | **272 of 384** | | | | | **67** | **40** | **6 of 6** |
| KZ s0 | 17 / 15 | 32 / 32 | 32 / 32 | 32 / 32 | 1 / 0 · 0 / 1 | 14 | 7 | meets |
| KZ s1 | 24 / 25 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 4 | 4 | meets |
| KZ s2 | 19 / 18 | 32 / 32 | 32 / 32 | 32 / 32 | 2 / 1 · 0 / 0 | 8 | 9 | meets |
| KZ s3 | 20 / 22 | 31 / 31 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 4 | 4 | meets |
| KZ s4 | 23 / 20 | 32 / 32 | 32 / 32 | 32 / 32 | 1 / 0 · 0 / 0 | 6 | 6 | meets |
| KZ s5 | 24 / 26 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 9 | 6 | meets |
| **KZ, sum of 6** | **253 of 384** | | | | | **45** | **36** | **6 of 6** |
| KRZ s0 | 18 / 22 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 1 | 14 | 6 | meets |
| KRZ s1 | 25 / 26 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 10 | 7 | meets |
| KRZ s2 | 22 / 24 | 32 / 32 | 32 / 32 | 32 / 32 | 0 / 0 · 0 / 0 | 14 | 10 | meets |
| KRZ s3 | 21 / 19 | 32 / 32 | 31 / 31 | 32 / 32 | 0 / 0 · 0 / 0 | 14 | 6 | meets |
| KRZ s4 | 13 / 10 | 32 / 32 | 32 / 32 | 32 / 32 | 1 / 0 · 0 / 0 | 17 | 9 | misses |
| KRZ s5 | 25 / 27 | 32 / 32 | 32 / 32 | 32 / 32 | 1 / 1 · 0 / 0 | 10 | 6 | meets |
| **KRZ, sum of 6** | **252 of 384** | | | | | **79** | **44** | **5 of 6** |
| control (old motion) s0 | 4 / 10 | 24 / 32 | 26 / 32 | 32 / 32 | 7 / 6 · 2 / 2 | 18 | 16 | misses |
| control (old motion) s1 | 1 / 3 | 23 / 23 | 25 / 23 | 32 / 32 | 6 / 7 · 2 / 2 | 17 | 10 | misses |
| control (old motion) s2 | 8 / 4 | 26 / 25 | 27 / 24 | 32 / 32 | 7 / 7 · 2 / 2 | 32 | 25 | misses |
| control (old motion) s3 | 11 / 16 | 29 / 32 | 32 / 32 | 32 / 32 | 7 / 7 · 2 / 2 | 21 | 11 | misses |
| control (old motion) s4 | 11 / 11 | 30 / 30 | 31 / 29 | 32 / 32 | 7 / 6 · 2 / 2 | 23 | 11 | misses |
| control (old motion) s5 | 20 / 21 | 30 / 32 | 30 / 32 | 32 / 32 | 7 / 6 · 2 / 2 | 14 | 7 | misses |
| **control (old motion), sum of 6** | **120 of 384** | | | | | **125** | **80** | **0 of 6** |

**The choice.** Four finalists, the best two students of KR and of KZ, on 64 fresh episodes a side. The rule was fixed before they were seen: most stands under 30 N pushes, and among those within 8 of 128 the fewest hip trips at zeros ±3°.

| student | 30 N, front / back, of 64 | total of 128 | zeros ±3°, of 64 | hip trips there |
|---|---|---|---|---|
| *reference alone* | 19 / 20 | 39 | 61 / 62 | 23 |
| KR s0 | 47 / 48 | 95 | 61 / 64 | 17 |
| KR s2 | 44 / 45 | 89 | 64 / 64 | 13 |
| KZ s1 | 49 / 47 | 96 | 64 / 64 | 12 |
| KZ s5 | 52 / 48 | 100 | 64 / 64 | 16 |

**What the six seeds say.**
- **A get-up policy beats its reference on this motion: 17 of the 18 kneel students meet the bar** (KR 6 of 6, KZ 6 of 6, KRZ 5 of 6), and 0 of 6 controls on the old motion. Every control overloads a hip in 6–7 of 16 starts from the front, whatever its seed.
- **KRZ does not replace KR.** All three deciding seeds meet the bar, but with 38 hip trips at zeros ±3° against KR's 30, where the hypothesis asked for fewer. One replicate (s4) misses the bar at 30 N (13 / 10). Closed.
- **KR and KZ trade two things.** Under pushes KR stands 272 of 384 and KZ 253; the seeds of either arm spread wider (33–52 and 32–50 of 64) than the arms differ. With the zeros off KZ overloads a hip less: 45 trips against 67. The bare reference has 20 per run, so 120 for the same count.
- **The control's seeds spread most:** 4–41 of 64 under pushes. One seed of the old motion says little, and the first two seeds here were its worst.

**Decision (rule 0, mine).**
- **The get-up student for the robot's firmware is `robot_getup_x10k_kneel_z_s1_s128r24an3`** (KZ s1): 96 of 128 pushed get-ups on fresh episodes, within 8 of the best (100), and the fewest hip trips of the four, about half of the bare reference's. The lead over the other three is small; the lead over no policy (39 of 128) is not.
  It already stands 8/8 and 8/8 through the firmware's own goals, and the get-up guard was replayed on it ([record](2026-12-31-kneel-getup-firmware.md)). Its known weak spot is there too: with 1 kg extra on the torso the guard stops 7 of 10 get-ups from the back that would have stood. Next: `make deploy RUN=robot_getup_x10k_kneel_z_s1_s128r24an3 POLICY=v6arkneel` (#454). It is not flashed, and a first get-up on the robot is Tom's call.
- **Get-up training stops here.** The question it was started for is answered on six seeds. What is left open is on the robot: the knees on a hard floor, the real servo load, the zeros. Pushes over 30 N remain beyond every policy.
- **The GPU goes to walking.** The v9 candidate holds 7 of 18 compass probes and needs 16 ([compass](2026-12-31-walk-v9-compass.md), [controller v10](2026-12-31-walk-v10-reach.md)). That record hands over one job, R18; I add its version control and one arm on the cause of the falls.
- `fallback.job` is now R18 at a fresh seed (90).
- Merged or branched: nothing. PRs #355 and #360 are firmware and wait for the robot; #457's work was on `main` already.

**Queued (2026-12-31; 18 teachers, each with its three stock students, 72 jobs; branch `main`; preflight PASSED, 0 bad of 72).** 300M steps, about 58 min per teacher with its students. The `1231000…` block (seeds 84–86) runs by day from 07:05 through `day_run.sh`; the `123122…` block (seeds 87–89) at 22:00.

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| R18 | `robot_v9_walk_r18_labc`, `_s1` … `_s5` | R7, same teacher seed | `--walk-ref analytic3` → `walk_ref_v6ar_v10r.npz` (v10r) | keeps at least 16 of 18 compass probes, and loses the falls among furniture that R7's candidate has on v10r (61 of 640, against 28 on `analytic7`) |
| R19 | `robot_v9_walk_r19_labc` (same seeds) | R7, same teacher seed | `--walk-ref analytic3` → `analytic7` | no gain over R7. It is the control for R18: R7 trained on the older controller and on the body before #453's screws, so without R19 a difference could come from either |
| R20 | `robot_v9_walk_r20_labc` (same seeds) | R18, same teacher seed | `--walk-ref-residual-pitch` 0.05 → 0.075 | v10r's falls are at the furniture. More pitch authority kept the robot up after a wall contact (sections 20.2 and 20.7), so it falls less in the room, and leans more |

**Pre-committed** (students, CPU, measured servos; compass 32 robots a probe, room `lab_route`, `lab_wander`, `lab_cables`, `push_gauntlet`, `line_1m` with 128 episodes each):
- **A seed passes** if one of its three students holds at least 16 of 18 probes, falls no more on the compass than the same seed's R7 students on v10r, and falls at most 28 times in 640. **An arm holds** if at least 2 of seeds 84–86 pass. Seeds 87–89 are replicates, reported and not counted.
- **The student that passes is graded again on fresh episodes (128–255)** beside `robot_v9_walk_r7_labc_s128r24d1` on `analytic7` before it is called the walking candidate: the best of nine looks better than it is.
- **R18 against R19:** mean room falls over the nine students. If R18 has the probes and R19 the lower falls by more than the spread between seeds, the reach has a price that training does not remove. The walk then stays on `analytic7` until the robot can tell what a contact costs.
- **R20 against R18:** the same mean. The lean (`line_1m`, at most 3°) must also hold.
- v10r is not in the firmware. A pass makes porting it worth doing (#454); it does not make a hardware candidate.

#### Addendum, 2026-12-31 11:10: R18 does not hold; training on v10r does not remove the falls among furniture

Graded: R18 seeds 84 and 85 and R19 seed 84, three students each. All jobs ran by day at full length, exit 0, teachers `SYNC=ok`. R20 seed 84's teacher finished at 10:58; its students are not graded here. Pre-committed cells, measured servos: compass 32 robots a probe, room 128 episodes a card. The control is R7's students of the same seeds on v10r, not retrained.

| student | probes held, of 18 | compass falls, of 576 | route | wander | cables | push | line | **falls, of 640** | seed passes |
|---|---|---|---|---|---|---|---|---|---|
| R18 s84 | 15 | 0 | 7 | 42 | 30 | 3 | 4 | **86** | |
| R18 s84 d1 | 15 | 0 | 5 | 34 | 25 | 2 | 2 | **68** | |
| R18 s84 d2 | 15 | 0 | 6 | 38 | 24 | 2 | 2 | **72** | no |
| R18 s85 | 15 | 0 | 3 | 37 | 28 | 1 | 2 | **71** | |
| R18 s85 d1 | 16 | 0 | 4 | 41 | 29 | 0 | 0 | **74** | |
| R18 s85 d2 | 15 | 0 | 6 | 33 | 28 | 0 | 0 | **67** | no |
| *control R7 s84, d1, d2* | 17, 17, 16 | 0, 0, 0 | 6, 1, 2 | 38, 36, 36 | 20, 24, 27 | 0, 0, 0 | 0, 0, 0 | **64, 61, 65** | |
| *control R7 s85, d1, d2* | 14, 14, 15 | 0, 0, 1 | 5, 4, 6 | 34, 35, 39 | 29, 33, 31 | 0, 0, 2 | 0, 0, 1 | **68, 72, 79** | |
| *control R7 s86, d1, d2* | 15, 14, 15 | 0, 0, 0 | 0, 0, 0 | 39, 36, 41 | 22, 24, 16 | 0, 0, 0 | 0, 0, 0 | **61, 60, 57** | |
| R19 s84 (`analytic7`) | 6 | 1 | 1 | 13 | 15 | 0 | 0 | **29** | |
| R19 s84 d1 | 6 | 1 | 2 | 16 | 28 | 3 | 3 | **52** | |
| R19 s84 d2 | 7 | 2 | 1 | 12 | 16 | 4 | 5 | **38** | no |

- **R18's hypothesis is wrong on both halves.** `lab_wander` alone gives every student 33–42 falls, more than the 28 allowed over all five cards. Mean over the six students 73 of 640; the untrained control on the same two seeds 68. Training at the higher speed changed nothing in the room.
- **It does not keep the probes either.** One of six students holds 16; the other five hold 15. All six miss the left sidestep and the left sidestep with a turn, and five miss front-left with a turn. Left is a near miss: it goes at 0.49–0.52 of the asked speed, and 0.5 is the least that counts. On seed 84 the untrained students hold more (17, 17, 16).
- **R18 cannot hold the bar:** two of its three deciding seeds have failed. Seed 86 still runs today and only adds to the means.
- **R19 so far is as expected:** on `analytic7` it falls about half as often (mean 40 of 640) and holds 6–7 probes. It also misses the 28, on one seed. On seed 84 the reach costs 36 falls (75 against 40); R19's own students spread over 23. This is the pre-committed "price that training does not remove", still to be confirmed on seeds 85 and 86.
- **New: falls on the open floor.** The retrained students fall in `line_1m` and `push_gauntlet`: R18 18 of 1536, R19 15 of 768, the control on seeds 84 and 85 3 of 1536. Both controllers show it, so it is not v10r. R7 trained on the body before #453's screws and on `analytic3`; which of the two matters, or neither, was not looked at.

**Decision (rule 0, mine).**
- **R18 is closed as an arm**, and the walk stays on `analytic7` with `robot_v9_walk_r7_labc_s128r24d1` as its candidate. v10r is not ported to the firmware (#454).
- **Tonight's order changes, its content does not:** R20 seeds 87–89 first (the one arm still open), then R19 and R18 alternating, R18's last seed at the end. The R18 seeds are extra replicates that fill the night to 07:00 and do not count toward anything. Today's block runs on unchanged. Preflight PASSED, 0 bad of 59.
- `fallback.job` is now R20 at a fresh seed (90); the R18 one is kept as `fallback.job.r18-20261231`.
- **R20 has to do more than was planned:** the falls it must remove are about 45 of 73, not a remainder. I expect it to miss.
- **For tomorrow's plan, if R20 misses too:** the policy cannot see the furniture, and neither training nor a rule between the two speeds has helped. Controller v9's range reaction did lower them with R7's students (110 to 86 of 1152, section 30.13), and there too training on the new controller added nothing (R16, 102). v10r with that reaction is the next cause worth testing, first with these students on CPU, without training. It needs a new controller file, and the robot has no range sensor today.

**Still to grade:** R20 s84, R18 s86, R19 s85 and s86, R20 s85 and s86 (today's block), then tonight's. Drivers and tables on mira: `/tmp/plan1231d/run.sh`, `room.py`, `sum.py`, `comp.py`; the control's room falls are in `/tmp/plan1231/ctl/`.

### Night of 2026-12-31 (evaluated 2027-01-01)

**The day block (seeds 84–86) and the night (seeds 87–89) ran: 17 of 18 teachers with their three students each, every job exit 0.** R19 seed 89's teacher was cut to 258M of 300M steps by the window. R18 seed 89 did not fit before 07:00 and is now in `queue/held/`. `fixer.log` has no new entry.

**R20 does not hold. No arm trained on a new controller beats R7, and training on v10r stops.** Pre-committed cells, measured servos: compass 32 robots a probe, room 128 episodes a card. Each cell lists the three students (d0, d1, d2). R18, R20 and the control are graded on v10r, R19 on `analytic7`.

| arm, seed | probes held, of 18 | compass falls, of 576 | route | wander | cables | push | line | **falls, of 640** |
|---|---|---|---|---|---|---|---|---|
| R20 s84 | 14, 14, 14 | 1, 1, 1 | 6, 6, 3 | 24, 27, 28 | 35, 41, 29 | 4, 2, 0 | 4, 1, 0 | **73, 77, 60** |
| R20 s85 | 13, 13, 13 | 6, 6, 5 | 2, 3, 5 | 26, 29, 24 | 28, 30, 24 | 0, 1, 0 | 0, 1, 0 | **56, 64, 53** |
| R20 s86 | 13, 14, 13 | 0, 0, 0 | 7, 4, 4 | 36, 36, 33 | 18, 26, 22 | 2, 0, 1 | 2, 0, 1 | **65, 66, 61** |
| *untrained control* R7 s84 | 17, 17, 16 | 0, 0, 0 | 6, 1, 2 | 38, 36, 36 | 20, 24, 27 | 0, 0, 0 | 0, 0, 0 | **64, 61, 65** |
| *untrained control* R7 s85 | 14, 14, 15 | 0, 0, 1 | 5, 4, 6 | 34, 35, 39 | 29, 33, 31 | 0, 0, 2 | 0, 0, 1 | **68, 72, 79** |
| *untrained control* R7 s86 | 15, 14, 15 | 0, 0, 0 | 0, 0, 0 | 39, 36, 41 | 22, 24, 16 | 0, 0, 0 | 0, 0, 0 | **61, 60, 57** |
| R18 s84 | 15, 15, 15 | 0, 0, 0 | 7, 5, 6 | 42, 34, 38 | 30, 25, 24 | 3, 2, 2 | 4, 2, 2 | **86, 68, 72** |
| R18 s85 | 15, 16, 15 | 0, 0, 0 | 3, 4, 6 | 37, 41, 33 | 28, 29, 28 | 1, 0, 0 | 2, 0, 0 | **71, 74, 67** |
| R18 s86 | 14, 14, 15 | 0, 0, 0 | 1, 2, 1 | 43, 31, 30 | 21, 21, 20 | 0, 0, 0 | 0, 0, 0 | **65, 54, 51** |
| R19 s84 | 6, 6, 7 | 1, 1, 2 | 1, 2, 1 | 13, 16, 12 | 15, 28, 16 | 0, 3, 4 | 0, 3, 5 | **29, 52, 38** |
| R19 s85 | 7, 7, 7 | 0, 0, 0 | 0, 0, 1 | 11, 12, 11 | 19, 23, 29 | 0, 1, 0 | 0, 1, 0 | **30, 37, 41** |
| R19 s86 | 6, 6, 6 | 1, 1, 2 | 5, 6, 5 | 11, 11, 12 | 26, 30, 30 | 1, 3, 1 | 2, 3, 1 | **45, 53, 49** |

- **R20: 0 of 3 seeds pass, and no student meets either half of the bar.** The nine students hold 13 or 14 of 18 probes (16 needed) and fall 53–77 times in 640 (28 allowed). The mean is 63.9, against 65.2 for R7's students on v10r with no training on it.
- **R18 and R19 on all three deciding seeds say what 12-31 said.** R18 (trained on v10r) averages 67.6 falls with one of nine students at 16 probes; R19 (trained on `analytic7`) 41.6 with 6 or 7 probes. The reach costs 26 falls of 640 on average (36, 35 and 8 by seed), and training does not remove it.
- **More pitch correction moves the falls, it does not remove them:** while wandering 29 of 128 against the control's 37, on cables 28 against 25, and 6.5 on route, push and line together (of 384) against the control's 3, all per student. It costs probes: 13.4 held against 15.2.
- **Seeds 87–89 of all three arms have only their scorecards.** They were replicates; with the deciding seeds failed they cannot change a verdict, so I did not spend the morning's CPU on them.

**New: R7 depends heavily on well-set joint zeros.** R7's best student of each teacher seed on `analytic7`, `push_gauntlet` (the open floor with shoves), 128 episodes each, every joint's zero drawn within ±z:

| zeros within | s84 d1 (the candidate) | s85 d2 | s86 d1 | s87 d2 | s88 d1 | s89 d0 | falls |
|---|---|---|---|---|---|---|---|
| ±3° | 2 | 7 | 4 | 8 | 3 | 16 | **40 of 768 (5 %)** |
| ±4° | 17 | 29 | 26 | 31 | 25 | 45 | **173 of 768 (23 %)** |

At ±2°, the range it trained on, R7's 18 students fell 5 times in 2304 on the same card ([record](2027-01-01-open-floor-falls.md)). The robot's zeros have moved by 1–4.7° before (2026-09-03, `--zero-offset-deg`'s help text). The candidate is the best of the six at both settings.

**Which joints:** ±4° again with three of these students (s84 d1, s85 d2, s88 d1; same 128 draws), some zeros set to exactly 0 after the draw:

| zeros set to 0 | s84 d1 | s85 d2 | s88 d1 | falls of 384 |
|---|---|---|---|---|
| none | 17 | 29 | 25 | **71** |
| hip roll, ankle roll | 2 | 3 | 3 | **8** |
| hip pitch, knee, ankle pitch | 3 | 17 | 8 | **28** |
| hip yaw, arms, neck | 20 | 28 | 24 | **72** |

The roll zeros carry most of it, as at ±2°, and the pitch chain part; the two add up to more than the whole, so they act together.

**Decision (rule 0, mine).**
- **R20, R19 and R18 are closed.** The walk stays on `analytic7` with `robot_v9_walk_r7_labc_s128r24d1`. v10r is not ported. With the range-sensor variant also short (34 falls of 640), the longer reach has no open route in simulation without a sensor that sees cables.
- **The line is at its stop rule.** R8 and R10–R20 brought no student better than R7, and nothing from the v9 walk has run on the robot. It gets one more round, to test three stated causes, all trained on `analytic3` because that is the one condition R7 has and the later arms lack. If none holds, walking training stops until there is robot data.
- `fallback.job` is R21 at a fresh seed (90); the R20 one is kept as `fallback.job.r20-20270101`.
- Merged or branched: nothing. PRs #355 and #360 wait for the robot; branch `issues/2027-01-01b` (#461) is the daytime run's and changes nothing in training.

**Queued (18 teachers, each with its three stock students, 72 jobs; branch `main`; preflight PASSED, 0 bad of 72).** 300M steps, about 58 min per teacher with its students. `0101070…` (seeds 84–86) runs by day since 07:07 through `day_run.sh`; `0101220…` (seeds 87–89) at 22:00.

| arm | runs | parent | variable | hypothesis |
|---|---|---|---|---|
| R21 | `robot_v9_walk_r21_labc`, `_s1` … `_s5` | R7, same teacher seed | `--kick-range 0.06,0.6` → `0.06,0.9` | falls less when something touches it. Training with no kicks or kicks up to 0.3 m/s was worse (R4, R6K, R13); stronger than 0.6 was never tried. It may walk slower |
| R22 | `robot_v9_walk_r22_labc` (same seeds) | R7, same teacher seed | `--zero-offset-deg 2` → `3` | falls less on the open floor at ±3° and ±4° zeros, and no more in the room |
| R23 | `robot_v9_walk_r23_labc` (same seeds) | R7, same teacher seed | `--cmd-stand-band` 0.05 → 0.0005 | follows commands of 0.02–0.06 m/s and 0.04 rad/s. R7 with only the band changed walks them at 0.24–1.63 of the speed and can turn the wrong way (#263, Next 2) |

**Pre-committed** (students, CPU, measured servos, graded on `analytic7`; the control is R7's students of the same teacher seed on the same episodes). A seed counts by the sum of its three students. An arm holds if at least 2 of seeds 84–86 pass; seeds 87–89 are replicates.
- **R21 passes** if it falls at least 25 % less than R7 on wander + cables + route (128 episodes each), and no more under kicks of 0.03–0.3 m/s. Its students are also graded on v10r: 16 probes and at most 28 falls of 640 there would reopen the longer reach.
- **R22 passes** if it falls at most half as often as R7 on `push_gauntlet` with zeros within ±4°, and no more than 10 % more in the same three room cards. **Grade it with `zero_offset_deg` set by hand to 2, 3 and 4 for both arms:** its `config.json` says 3, so its own scorecards are drawn on harder robots than R7's.
- **R23 passes** if in the compass `follow` line, with the band at 0.0005 for both arms, its mean error in speed and turn rate for the slow commands is at most half of R7's, with no more than 10 % more room falls.
- **The best passing student is graded on fresh episodes (128–255)** beside the candidate before it replaces it.

**Drivers and tables on mira:** `/tmp/plan0101/` (`run.sh`, `room.py`, `z4.py`, `chain.sh`, `mkledger.py`, `mkjobs.py`).
