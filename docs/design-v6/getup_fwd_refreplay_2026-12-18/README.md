# Forward get-up references, zero-action replay through the CPU referee (2026-12-18, #417)

The baseline a residual-RL fine-tune on the forward references has to beat:
`eval_precision.py --ref-replay <npz>` (every action 0, rise_ref_hold on, the
reference replayed through the residual map) on a run directory
`sim/runs/diag_refreplay_fwd` whose config.json is robot_getup_w19k's with
`rise_ref_npz` / `train.rise_ref` set to `getup_ref_v6ar_fwd_supine.npz`,
`train.init_from` null, `train.out` renamed, and `servo_kp_scale` as today's
trainer resolves `--servo-kp-scale asbuilt` (it now covers the neck and arms at
2.8x; w19k's pinned map predates that). Plant `bimo_biped_v6ar_meas.xml`, the
hardware-claim referee (DR, 4 ms latency, 0.7 deg backlash, 5 N @ 1 % shoves),
the run's firmware shaper 10 Hz, quantized goal ticks, seed-chain-at-q and
ctrl-within-stops. 8 seeds per scenario. Each scorecard lists, per failed seed,
the first tick the pelvis is > 10 cm off the reference's height and the
reference keyframe there.

The CPU referee does NOT model the training chain's act-lag cascade, per-type
dead time (`act_delay_types`) or firmware goal speed (`fw_goal_speed`): its
config keys are dropped (BimoWalkerEnv has no such parameters; the referee
pins the lag to 0 unless `--act-lag-hz` / `--act-delay-ticks` is given). The
`lag` cards add the measured 2.65 Hz cascade and 40 ms dead time.

stood n/8, mean time to stand of the seeds that stood, and where the others
left the reference:

| reference | scenario | condition | stood | up in | failures (keyframe at the > 10 cm departure) |
|---|---|---|---|---|---|
| fwd_supine | recover_supine_fwd | fl 0.05 | 1/8 | 45.7 s | rise 1 x5, roll k3 x2 |
| fwd_supine | recover_supine_fwd | fl 0.35 | 3/8 | 45.7 s | rise 1 x3, roll k3, headpike 2 |
| fwd_supine | recover_supine_fwd | fl 0.5 | 4/8 | 45.7 s | roll k3 x2, headpike 2, rise 1 |
| fwd_supine | recover_supine_fwd | push 15 N @ 2 % | 5/8 | 45.7 s | rise 1 x2, roll k3 |
| fwd_supine | recover_supine_fwd | mu 0.45 | 7/8 | 45.7 s | roll k3 |
| fwd_supine | recover_supine_fwd | mu 0.3 | 8/8 | 45.7 s | - |
| fwd_supine | recover_supine_fwd | lag 2.65 Hz + 40 ms | 7/8 | 45.9 s | rise 1 |
| fwd_supine | recover_prone_fwd (phase 10.94 s) | fl 0.05 | 4/8 | 34.8 s | rise 1 x4 |
| fwd_supine | recover_prone_fwd | fl 0.35 | 5/8 | 34.8 s | rise 1 x3 |
| fwd_supine | recover_prone_fwd | fl 0.5 | 6/8 | 34.8 s | rise 1 x2 |
| fwd_supine | recover_prone_fwd | push 15 N @ 2 % | 5/8 | 34.8 s | rise 1 x3 |
| fwd_supine | recover_prone_fwd | mu 0.45 | 6/8 | 34.8 s | rise 1 x2 |
| fwd_supine | recover_prone_fwd | mu 0.3 | 7/8 | 34.8 s | rise 1 |
| fwd_supine | recover_prone_fwd | lag 2.65 Hz + 40 ms | 7/8 | 35.0 s | rise 1 |
| fwd_prone | recover_prone_fwd (phase 0) | fl 0.05 | 2/8 | 36.3 s | rise 1 x6 |
| fwd_prone | recover_prone_fwd | fl 0.35 | 5/8 | 36.3 s | rise 1 x3 |
| fwd_prone | recover_prone_fwd | fl 0.5 | 6/8 | 36.3 s | rise 1 x2 |
| fwd_prone | recover_prone_fwd | push 15 N @ 2 % | 4/8 | 36.3 s | rise 1 x4 |
| fwd_prone | recover_prone_fwd | mu 0.45 | 4/8 | 36.3 s | rise 1 x4 |
| fwd_prone | recover_prone_fwd | mu 0.3 | 8/8 | 36.3 s | - |
| fwd_prone | recover_prone_fwd | lag 2.65 Hz + 40 ms | 6/8 | 36.5 s | rise 1 x2 |

Friction sweep (0.05 / 0.35 / 0.5, both scenarios): fwd_supine **23/48**;
fwd_prone (prone scenario only) 13/24. With `--nominal` (no DR, fl 0.35; a
2-seed check, not carded) both references fail both scenarios at rise 1.

(The analysis below was written before the factor study in the next section,
which corrects it: the rock does finish; the body tips forward when the hands
let go.)

Where it fails. The "rise 1" break (pelvis 10 cm below the reference ~1.9 s
into rise 1) starts earlier: in the failed seeds the rock back never finishes.
At "unload" the torso stays pitched head-down (torso x axis world z -0.5 to
-0.7 where the reference has -1.0, i.e. level) with `head_shell` still on the
floor, so the hip extension of rise 1 pushes the body over instead of up. Lower
sole/floor friction (mu 0.3) lets the head and hands slide back and every
prone seed stands: the rock is friction-bound. The roll failures ("roll k3",
pelvis 10 cm ABOVE the reference) end on the side, propped on the left arm.

Shoulder tracking in "roll k1" (supine reference, fl 0.35, 4 seeds): the
command peaks at 405 deg/s (L) / 302 deg/s (R), the 10 Hz shaper serves
404 / 299 deg/s; the measured shoulders peak at 28-116 deg/s (L) and
64-186 deg/s (R). The left shoulder ends roll k1 206-236 deg short of its
command -- but the recorded reference's own joint lags the same way (its left
shoulder moves at <= 16 deg/s in roll k1: the arm is loaded against the floor
and the command acts as a push), and the replay tracks the RECORDED joint
within 3-24 deg (L) and 15-65 deg (R) at roll k1's end. The roll command's
speed is not what limits it; the load is.

## The prone reference reworked (2026-12-18, later): why the rock-back failed

Scope: the PRONE reference only (`getup_ref_v6ar_fwd_prone.npz`,
recover_prone_fwd at phase 0). The supine reference is NOT re-recorded here
(its roll is being redone separately); `sequences()["supine_fwd"]` already
composes the roll with the new `fwd_getup()`.

### Factor study

The analytic runner (`getup_ref_analytic.make_env`, NOMINAL) stands the old
prone reference; the referee's `--nominal` does not. Both ends were rebuilt as
`BimoWalkerEnv(**kwargs)` + the same open-loop drive (the recorded command
trajectory, one target per tick), and one factor at a time was moved from one
end to the other. What differs between the ends:

| factor | analytic runner | referee `--nominal` |
|---|---|---|
| plant xml | bimo_biped_v6ar.xml (design) | bimo_biped_v6ar_meas.xml: hip pitch stop -124 (design -120), ankle stop +-80 (ctrl +-40 vs +-45), hip yaw/roll, knee, ankle roll stops, thigh/shank capsule r 25 mm (21.9) |
| kp / kd | 12 / 0.25; 48 / 1.0 on hip rolls, ankle rolls, knees | 33.6 / 0.70 (asbuilt 2.8x, arms included); 48 / 1.0 hip rolls |
| stall / no-load | STS3250 4.53 N m / 6.26 rad/s on hip rolls, ankle rolls, knees; STS3215 2.72 / 3.74 elsewhere | STS3250 on hip rolls only |
| armature | 0.008 | 0.028 |
| act lag / dead time / latency | 2 Hz / 4 ticks / 5 ms | 0 / 0 / 0 (pinned) |
| backlash / roll play | 1 deg / 3 deg | 0 / 0 |
| shaper | none | 10 Hz |
| contact friction | every geom 0.7 | floor and pads 1.0, body 0.8 (the pair takes the max: hands and head 1.0 on the floor) |
| start | settled from a drop | the recording's frame 0 + seeded chain |
| solver, timestep, floor solref/solimp, condim, contact set | same | same |

One rollout per variant (deterministic), then 8 DR seeds for the deciding
ones. Columns: torso x axis world z at the end of "unload" (-1 = level,
belly down); hand travel from "flat" to the end of "rock 3" along the foot
axis (mm, - = towards the feet); CoM minus the sole centre along the foot
axis (mm, + = towards the toes; the sole is +-66 mm); the smallest toe margin
between "unload" and the end of "arms back"; joint error (command - actual)
at the end of "rock 3".

| variant | stood | torso x-z, unload end | hand slide | CoM, rock 3 end | CoM, unload end | min toe margin | ankle / hip err, rock 3 end (deg) |
|---|---|---|---|---|---|---|---|
| analytic runner (nominal) | yes | -1.00 | -290 | -6 | +28 | +31 | -2.8 / -0.7 |
| + meas plant xml | **NO** | -0.73 | -290 | -6 | +153 | -174 | -2.8 / -0.6 |
| + meas hip stop only (-124) | **NO** | -0.73 | -290 | -6 | +153 | -174 | -2.8 / -0.6 |
| + meas thigh/shank capsules only | yes | -1.00 | -290 | -6 | +28 | +31 | -2.8 / -0.7 |
| + referee kp/kd | yes | -1.00 | -277 | -20 | +22 | +30 | -1.3 / 0.0 |
| + referee stall/no-load | yes | -1.00 | -290 | -6 | +28 | +31 | -2.8 / -0.7 |
| + referee friction | yes | -1.00 | -282 | +2 | +26 | +20 | -3.1 / -1.8 |
| + referee armature | yes | -1.00 | -290 | -6 | +28 | +31 | -2.8 / -0.6 |
| + 10 Hz shaper | yes | -1.00 | -290 | -7 | +28 | +32 | -2.7 / -0.6 |
| - lag/dead time/latency | yes | -1.00 | -290 | -9 | +27 | +30 | -3.0 / -0.3 |
| - backlash/play | yes | -1.00 | -291 | -15 | +25 | +30 | -2.1 / 0.0 |
| + ctrl-within-stops | yes | -1.00 | -290 | -6 | +28 | +31 | -2.8 / -0.7 |
| + frame-0 start | yes | -1.00 | -289 | -6 | +28 | +31 | -2.8 / -0.6 |
| referee `--nominal` | **NO** | -0.73 | -264 | -28 | +168 | -183 | -0.8 / +0.8 |
| + design plant xml | NO | -0.73 | -261 | -25 | +172 | -187 | -0.8 / 0.0 |
| + design hip stop only (-120) | NO | -0.73 | -261 | -25 | +172 | -187 | -0.8 / 0.0 |
| + analytic friction (all 0.7) | yes | -1.00 | -275 | -29 | +19 | +13 | -0.8 / +0.9 |
| + analytic lag/dead time/latency | yes | -1.00 | -263 | -26 | +19 | +14 | -0.8 / +0.6 |
| + analytic backlash/play | yes | -1.00 | -265 | -22 | +22 | +29 | -1.4 / +0.6 |
| + analytic kp/kd, stall, armature, shaper, stops or start (each) | NO | -0.73 | | | +158..+169 | | |

| variant, 8 DR seeds | stood |
|---|---|
| analytic runner | 8/8 |
| analytic runner + meas plant xml | 0/8 |
| analytic runner + meas hip stop only | 0/8 |
| referee `--nominal` (DR on) | 0/8 |
| referee + analytic friction / + analytic lag / + analytic backlash (each) | 0/8, 0/8, 0/8 |
| referee + design hip stop only | 4/8 |
| referee + design plant xml + analytic lag | 8/8 |

The cause. The rock does finish in every case: at the end of "rock 3" the
CoM is 6-28 mm behind the sole centre and the trunk is level. What fails is
"unload". Through the rock the planted hands push the body back over the
heels (the ankles sit 0.8-3 deg past their command), so when the hands let go
the body springs forward, and the old unload also swung the arms straight to
shoulder 200 / elbow -100, ahead of the head. In the analytic runner the CoM
went from -6 to +28 mm, 31 mm short of the toes. The deciding factor is the
**hip pitch stop**. The design plant stops the hip at -120 deg, exactly the
command, so the folded trunk rests on the joint stop. The measured robot
stops at -124 (bimo_biped_v6ar_meas.xml, measured 2026-11-02), so the hip
servo has to hold the trunk and sags 2-4 deg when the hands let go. That
alone tips the analytic runner over its toes (8/8 -> 0/8 under DR). The
referee's zero lag, its higher hand/head friction and its zero backlash each
take a little more margin: removing any one of them stands the deterministic
rollout but not the DR seeds. Putting the design stop back gives 4/8, and
adding the lag as well gives 8/8.

Which model is more faithful: the referee's. Its hip stop is the robot's
measured one. The analytic runner's design stop at exactly the commanded
-120 deg held the pose up for free. (The referee's pinned act lag of 0 is the
less faithful side on that one factor; it is reported, not changed.) The
reference had no margin for the real stop, so it is fixed in the sequence.

### The fix: in the sequence (`fwd_getup()`), the referee unchanged

| key | old | new |
|---|---|---|
| rock 3 | ankle 30, shoulder 255, elbow 0; 1.5 s + 0.8 s | ankle **36**, shoulder 255, elbow 0; **2.5 s + 1.0 s** |
| unload | ankle 35, shoulder **200**, elbow -100; 1.5 s + 0.5 s | ankle **38**, shoulder **255 (held)**, elbow **-60**; 1.5 s + 0.8 s |
| arms over (new) | - | ankle 38, shoulder 180, elbow -100; 1.5 s + 0.5 s |
| arms back | ankle 37, shoulder 30, elbow 0; 2.0 s + 0.5 s | ankle **38**, shoulder 30, elbow 0; 2.0 s + 0.5 s |

All other keys are unchanged. The reference is 42.6 s long (was 39.1 s) and
stands at 39.8 s in the referee (deadline 46 s).

- The ankles finish the rock while the hands are still down, so the legs hold
  the CoM over the heels and the hands only steady it. The ankle target of
  38 deg is inside the policy's +-40 (and far inside the measured +-80).
- The hands come up by bending the elbows alone (shoulder held at 255). At
  rock 3's pose, elbow -60 lifts the hand about 120 mm, and the CoM moves less
  than 2 mm.
- Only then do the arms swing over the top (shoulder 180, elbow -100) and
  back to 30.

Results on the meas plant, analytic chain: the CoM is +7 mm at the end of
"unload" (was +28) and peaks at +16 mm during the arm swing. The smallest toe
margin goes from 31 to 50 mm, and the smallest heel margin is 33-56 mm over
8 DR seeds.

- With the meas hip stop, the analytic runner stands 8/8 under DR, and so
  does the referee's `--nominal` env with DR.
- The hand slide during the rock is unchanged (about 250-290 mm). The hands
  carry 2-3 N, and the fix does not depend on them.
- Option (c) from the brief (a knee bend) was not needed.
- Two slower variants were also tried: an extra "rock 4" key, and a 2.5 s
  unload. Both also stood 8/8 in every cell; the shortest one was kept.

Checks of the new sequence:
- design-plant grid (`verify --seq prone_fwd`): 216/216;
- `getup_v9_study.py run --keys ... --collisions`: no self-penetration over
  3 mm;
- head load on the floor: 16.7 N peak, at "headpike 2", the same as before (those keys are
  unchanged);
- the new keys' largest torque/stall is 0.48 (shoulder at "rock 3"); the
  sequence peaks are unchanged: hip pitch 0.64 at "headpike 2", shoulder 0.67
  at "press";
- overload study (`getup_ref_overload.py` model, both envelopes, its 10
  conditions, pace x1 and x3): stands 10/10 in every block. No protection
  trips in any full-strength condition. The only timers that fill are in
  "servos 85 %, mass 110 %, mu 1.0" and "servos 65 %", in the unchanged
  headpike, exactly as with the old reference. Full-strength shoulder peak load
  is 54-71 % at 11.1 V, the same as the old reference; the longest
  full-strength stretch above 80 % duty is R_hip_pitch 1.14 s (mu 1.0), as
  before.

### Referee, prone reference, recover_prone_fwd (phase 0), before -> after

Scorecards in `prone_rework/`. "before" is the table above; mu 1.4 (the top
of the referee's floor-friction draw, x(1 +- 0.4) about 1.0) and `--nominal`
are new cells.

| condition | before | after | up in (after) |
|---|---|---|---|
| `--nominal` (1 episode) | 0/1 | **1/1** | 39.8 s |
| fl 0.05 | 2/8 | **8/8** | 39.8 s |
| fl 0.35 | 5/8 | **8/8** | 39.8 s |
| fl 0.5 | 6/8 | **8/8** | 39.8 s |
| mu 0.45 | 4/8 | **8/8** | 39.8 s |
| mu 0.3 | 8/8 | **8/8** | 39.8 s |
| mu 1.4 | (3/8, the old reference via the same pipeline) | **8/8** | 39.8 s |
| push 15 N @ 2 % (not gated) | 4/8 | **8/8** | 39.8 s |
| lag 2.65 Hz + 40 ms | 6/8 | **8/8** | 40.0 s |

## The supine reference reworked (2026-12-18, later): a roll the STS protection allows

The old roll (`sim/getup_ref_fwd_roll.json`, first search) pressed the
straight left arm into the floor from under the body. It held the left
shoulder at stall for 3.4 s (2.0 s trips it), and the J7 lead drew 3.4 A for
2.5 s. Under the referee's randomisation it also ended on its side, propped on
that arm ("roll k3", the failures in the first table). The new roll comes from
`getup_v9_study.py search --score protect`. It is scored on
getup_ref_overload's measured plant and servo set, with the overload and
over-current cutoff enforced. The score also counts the longest stretch above
80 % load, lead currents over 3 A, the torso and head landing forces, a
trapped arm, a flung leg and every proxy self-penetration pair.

How the new roll works: the right forearm folds (elbow -72). The right shoulder
then presses the ELBOW into the floor, a lever about half the straight arm's,
while the right hip flexes (-55 to -109) and crosses over (yaw +20..+30, roll
+15). The body tips onto its LEFT side. The left (under) arm stays along the
body (shoulder -6..+36). The right arm swings over the top (shoulder 158, then
188) and the body lands prone. The roll is 10.5 s including "flatten", and
the reference is 51.5 s.

`getup_ref_v6ar_fwd_supine.npz` is re-recorded with the new roll and the
reworked `fwd_getup()`. Scorecards are in `supine_rework/`; the run directory
recipe is unchanged (`diag_refreplay_fwd`, config.json `rise_ref_npz` the
supine reference).

| condition | recover_supine_fwd before | after | up in | recover_prone_fwd (supine ref.) before | after | up in |
|---|---|---|---|---|---|---|
| `--nominal` (1 episode) | fail (2-seed check) | **1/1** | 48.7 s | fail (2-seed check) | **1/1** | 38.3 s |
| fl 0.05 | 1/8 | **8/8** | 48.7 s | 4/8 | **8/8** | 38.3 s |
| fl 0.35 | 3/8 | **8/8** | 48.7 s | 5/8 | **8/8** | 38.3 s |
| fl 0.5 | 4/8 | **8/8** | 48.7 s | 6/8 | **8/8** | 38.3 s |
| mu 0.45 | 7/8 | **8/8** | 48.7 s | 6/8 | **8/8** | 38.3 s |
| mu 0.3 | 8/8 | **8/8** | 48.7 s | 7/8 | **8/8** | 38.3 s |
| mu 1.4 | - | **8/8** | 48.7 s | - | **8/8** | 38.3 s |
| push 15 N @ 2 % (not gated) | 5/8 | **7/8** | 48.7 s | 5/8 | **8/8** | 38.3 s |
| lag 2.65 Hz + 40 ms | 7/8 | **8/8** | 48.9 s | 7/8 | **8/8** | 38.5 s |

No seed fails in the roll. The single push failure (seed 607) stood at
48.7 s and was then shoved over at "straight" (pelvis 12 cm below the
reference at 59.0 s).
