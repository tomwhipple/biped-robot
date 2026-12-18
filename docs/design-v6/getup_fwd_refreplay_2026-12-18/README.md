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
